import CDragonLink
import Foundation

/// How the app treats obstacles.
public enum ObstacleMode: String, Codable, CaseIterable, Sendable {
    /// Never faster than the sensors can see; no flight without them.
    case careful
    /// The owner declares that nothing is in the way: sensors still help, but do not limit the speed.
    case open
}

/// Distance up to which a sensor sees reliably, m. Daylight blinds laser sensors, also under clouds.
public struct Reach: Equatable, Sendable {
    public var day, dim: Double

    public init(day: Double, dim: Double) { (self.day, self.dim) = (day, dim) }
}

/// Turns what the sensors measured into points for the core, and knows which sensors are alive.
///
/// One entry per sensor type in `sources`: its frame, its reach and how long it may be silent. A new sensor needs a line
/// there, a function that makes points, and its number in `ObstacleSource`.
public struct ObstacleFeed: Sendable {
    public struct Report: Equatable, Sendable {
        public var source: ObstacleSource
        public var frame: ObstacleFrame
        public var time: Double
        public var points: [ObstaclePoint]
    }

    struct Source: Sendable {
        var frame: ObstacleFrame
        /// What the app reckons with until the owner has measured it, and the most that it takes from him, m.
        var reach: Reach, most: Double
        /// Less light than this counts as dim for the sensor, lux.
        var dusk: Double
        /// Silence after which it counts as dead, s.
        var patience: Double
    }

    static let sources: [ObstacleSource: Source] = [
        // VL53L7CX. Its maker (DS13865, page 22) says 0.2 to 0.5 m at 5000 lux, a dull day, and 0.8 to 2 m in the dark. Reckoned:
        // the reach falls with the fourth root of the light, so the second number holds from about 100 lux of daylight down.
        .ring: Source(frame: .body, reach: Reach(day: 0.3, dim: 0.8), most: 3.5, dusk: 100, patience: 1),
        // The phone's LiDAR.
        .depth: Source(frame: .camera, reach: Reach(day: 4, dim: 4), most: 5, dusk: 100, patience: 1),
        // The scanning LiDAR on the link board: shade is dim enough.
        .scan: Source(frame: .body, reach: Reach(day: 6, dim: 10), most: 12, dusk: 10_000, patience: 1),
    ]

    public static func assumed(_ source: ObstacleSource) -> Reach { sources[source]?.reach ?? Reach(day: 0, dim: 0) }
    public static func most(_ source: ObstacleSource) -> Double { sources[source]?.most ?? 0 }

    /// Sensors for which the scene is dim.
    public private(set) var dim: Set<ObstacleSource> = []
    /// Sensors that are fitted and have to report.
    public private(set) var expected: Set<ObstacleSource> = []
    private var last: [ObstacleSource: Double] = [:]
    /// When each sensor of the ring was last heard.
    private var heard: [Int: Double] = [:]
    /// Nearest thing above the drone, and how many directions of the upward sensor could not be measured.
    private var above: (nearest: Double?, blind: Int, time: Double)?
    private(set) var mounts: [SensorMount] = []
    private(set) var lidar: LidarMount?
    private var board = BoardClock()

    public init() {}

    /// The board's description of its sensors, read after connecting.
    public mutating func configure(_ info: LinkInfo) { configure(info.sensors, info.lidar) }

    public mutating func configure(_ sensors: [SensorMount], _ lidar: LidarMount? = nil) {
        (mounts, self.lidar, heard, above) = (sensors, lidar, [:], nil)
        expect(.ring, sensors.contains { $0.enabled && $0.facesObstacles })
        expect(.scan, lidar != nil)
        board = BoardClock()
    }

    public mutating func expect(_ source: ObstacleSource, _ fitted: Bool) {
        if fitted {
            expected.insert(source)
        } else {
            expected.remove(source)
            last[source] = nil
        }
    }

    /// The light on the scene, lux. A sensor's reach changes back only when there is twice as much light as at its limit, so that
    /// a cloud's edge does not make it flicker.
    public mutating func light(_ lux: Double) {
        for (source, s) in Self.sources {
            if lux < s.dusk { dim.insert(source) } else if lux > 2 * s.dusk { dim.remove(source) }
        }
    }

    /// Reach to tell the core, m; 0 = this drone has no such sensor. `measured`: what its owner has found out.
    public func reach(_ source: ObstacleSource, _ measured: Reach? = nil) -> Double {
        guard expected.contains(source) else { return 0 }
        let r = measured ?? Self.assumed(source), reach = dim.contains(source) ? r.dim : r.day
        guard source == .scan, let limit = lidar?.reach, limit > 0 else { return reach }
        return min(reach, limit)
    }

    public func isAlive(_ source: ObstacleSource, _ now: Double) -> Bool {
        guard let s = Self.sources[source] else { return false }
        return age(source, now) <= s.patience
    }

    /// Fitted, but not heard for a while.
    func isSilent(_ source: ObstacleSource, _ now: Double) -> Bool { expected.contains(source) && !isAlive(source, now) }

    /// Seconds since the source was heard. The ring is as old as its most silent sensor: one blind side is enough to hit
    /// something.
    public func age(_ source: ObstacleSource, _ now: Double) -> Double {
        guard source == .ring else { return last[source].map { now - $0 } ?? .infinity }
        let fitted = mounts.indices.filter { mounts[$0].enabled }
        return fitted.map { heard[$0].map { now - $0 } ?? .infinity }.max() ?? .infinity
    }

    public enum Overhead: Equatable, Sendable {
        /// No sensor looks up.
        case unwatched
        /// The one that does is silent.
        case unknown
        /// The sensor cannot measure in most directions, for example because of the sun.
        case blinded
        case clear
        /// Something is this far above the drone, m.
        case blocked(Double)

        var distance: Double? { if case let .blocked(d) = self { return d } else { return nil } }
    }

    /// What the upward sensor sees within `height` metres above the drone.
    public func overhead(_ height: Double, _ now: Double) -> Overhead {
        guard mounts.contains(where: { $0.enabled && $0.looksUp }) else { return .unwatched }
        guard let above, now - above.time <= 0.5 else { return .unknown }
        if let d = above.nearest, d < height { return .blocked(d) }
        return above.blind > Int(DL_ZONE_COUNT) / 2 ? .blinded : .clear
    }

    /// An empty report for every expected sensor. From then on the core notices when one stays silent.
    public func opening(_ now: Double) -> [Report] {
        expected.sorted { $0.rawValue < $1.rawValue }.map { Report(source: $0, frame: Self.sources[$0]?.frame ?? .body, time: now, points: []) }
    }

    /// nil = it comes too late, or bears the time of another clock: then the sensor counts as silent.
    private mutating func report(_ source: ObstacleSource, _ time: Double, _ now: Double, _ points: [ObstaclePoint]) -> Report? {
        guard let time = Stamp.checked(time, now) else { return nil }
        last[source] = now
        return Report(source: source, frame: Self.sources[source]?.frame ?? .body, time: time, points: points)
    }

    /// One 8x8 grid of the ring or of the upward sensor.
    public mutating func ring(_ grid: RangeGrid, _ now: Double) -> Report? {
        guard mounts.indices.contains(grid.sensor) else { return nil }
        let mount = mounts[grid.sensor]
        guard mount.enabled, grid.mm.count == Int(DL_ZONE_COUNT) else { return nil }
        let halfZone = tan(radians(Double(DL_ZONE_PITCH_CDEG) / 200))
        let points = grid.mm.indices.compactMap { zone -> ObstaclePoint? in
            guard let d = grid.distance(zone), d > 0, mount.mask[zone / 8] & (1 << (zone % 8)) == 0 else { return nil }
            return ObstaclePoint(mount.position + mount.ray(zone: zone) * d, radius: max(d * halfZone, 0.03))
        }
        guard let new = report(.ring, board.phoneTime(grid.time, now), now, points) else { return nil }
        heard[grid.sensor] = now
        // One reading alone may be noise.
        if mount.looksUp { above = (points.map { -$0.position.z }.sorted().dropFirst().first, grid.invalidZones, now) }
        return new
    }

    /// One turn of the scanner, cut into quarters: the drone moves while it turns.
    public mutating func scan(_ scan: LinkScan, _ now: Double) -> [Report] {
        let count = scan.bins.count, quarter = count / 4
        guard quarter > 0 else { return [] }
        let arrival = board.phoneTime(scan.time, now), halfBin = Double.pi / Double(count), below = lidar?.position.z ?? 0
        return (0..<4).compactMap { q in
            let bins = (q * quarter)..<(q == 3 ? count : (q + 1) * quarter)
            let points = bins.compactMap { bin -> ObstaclePoint? in
                guard let d = scan.distance(bin) else { return nil }
                let a = scan.direction(bin)
                return ObstaclePoint(Vec3(d * cos(a), d * sin(a), below), radius: max(d * tan(halfBin), 0.05))
            }
            return report(.scan, arrival - scan.time + scan.time((bins.lowerBound + bins.upperBound) / 2), now, points)
        }
    }

    /// The phone's depth picture: the nearest reading of each tile. `depth` is the distance along the optical axis in
    /// metres, row by row in the camera's own picture; `geometry` belongs to a picture of the same size.
    public mutating func depth(_ depth: [Float], columns: Int, rows: Int, _ geometry: CameraGeometry, _ mounting: Mounting, time: Double,
                               _ now: Double) -> Report? {
        guard columns > 0, rows > 0, depth.count >= columns * rows else { return nil }
        let across = 16, down = 12, limit = Float(Self.most(.depth))
        var points: [ObstaclePoint] = []
        for ty in 0..<down {
            for tx in 0..<across {
                var best: (z: Float, x: Int, y: Int)?, second = Float.infinity
                for y in (ty * rows / down)..<((ty + 1) * rows / down) {
                    for x in (tx * columns / across)..<((tx + 1) * columns / across) {
                        let z = depth[y * columns + x]
                        guard z.isFinite, z > 0.15, z < limit else { continue }
                        if z < best?.z ?? .infinity { (second, best) = (best?.z ?? .infinity, (z, x, y)) } else { second = min(second, z) }
                    }
                }
                // A single near pixel with nothing like it around is noise.
                guard let b = best, second < b.z * 1.1 else { continue }
                let t = geometry.tangent(Double(b.x) + 0.5, Double(b.y) + 0.5, mounting), z = Double(b.z)
                let tile = z * Double(columns) / Double(across) / geometry.fx / 2
                points.append(ObstaclePoint(Vec3(t.x * z, t.y * z, z), radius: max(tile, 0.05)))
            }
        }
        return report(.depth, time, now, points)
    }

    /// Distance to a person from the depth picture: the middle value of the upper body, as a straight line.
    public static func range(to d: Detection, _ depth: [Float], columns: Int, rows: Int, _ geometry: CameraGeometry,
                             _ mounting: Mounting) -> (range: Double, error: Double)? {
        guard columns > 0, rows > 0, depth.count >= columns * rows else { return nil }
        let x = d.centre.x, y = d.yMin + 0.35 * d.height
        let a = geometry.pixel(x - 0.15 * d.width, y - 0.12 * d.height, mounting)
        let b = geometry.pixel(x + 0.15 * d.width, y + 0.12 * d.height, mounting)
        guard [a.x, a.y, b.x, b.y].allSatisfy({ $0.isFinite && abs($0) < 1e6 }) else { return nil }
        let left = max(Int(min(a.x, b.x)), 0), right = min(Int(max(a.x, b.x)) + 1, columns)
        let top = max(Int(min(a.y, b.y)), 0), bottom = min(Int(max(a.y, b.y)) + 1, rows)
        guard right > left, bottom > top else { return nil }
        var values: [Float] = []
        for row in top..<bottom { values += depth[(row * columns + left)..<(row * columns + right)] }
        let good = values.filter { $0.isFinite && $0 > 0.2 && $0 < 8 }.sorted()
        guard good.count >= 4, good.count * 2 >= values.count else { return nil }
        let middle = Double(good[good.count / 2]), spread = Double(good[good.count * 3 / 4] - good[good.count / 4])
        // Half the box on something else gives two groups of distances: useless.
        guard spread < 0.25 * middle else { return nil }
        return (middle * (1 + x * x + y * y).squareRoot(), max(0.05 + 0.02 * middle, spread))
    }
}

/// Maps the link board's uptime to phone time. There is no exchange to measure, only arrivals, so the fastest arrival of
/// the last half minute counts; Bluetooth takes about 15 ms at best.
struct BoardClock: Sendable {
    static let fastest = 0.015, window = 30.0
    private var samples: [(at: Double, offset: Double)] = []

    mutating func phoneTime(_ uptime: Double, _ now: Double) -> Double {
        let offset = now - uptime
        if let last = samples.last, abs(last.offset - offset) > 2 { samples.removeAll() }       // the board restarted
        // Keep only what can still become the smallest offset.
        samples.removeAll { $0.offset >= offset || now - $0.at > Self.window }
        samples.append((now, offset))
        return min(uptime + (samples.first?.offset ?? offset) - Self.fastest, now)
    }
}
