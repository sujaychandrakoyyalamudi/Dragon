import CDragonLink
import Foundation

/// How the app treats obstacles.
public enum ObstacleMode: String, Codable, CaseIterable, Sendable {
    /// Never faster than the sensors can see; no flight without them.
    case careful
    /// The owner declares that nothing is in the way: sensors still help, but do not limit the speed.
    case open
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
        /// Distance up to which the sensor sees reliably outdoors, m.
        var reach: Double
        /// Silence after which it counts as dead, s.
        var patience: Double
    }

    static let sources: [ObstacleSource: Source] = [
        .ring: Source(frame: .body, reach: 2.5, patience: 1),       // VL53L7CX in sunlight
        .depth: Source(frame: .camera, reach: 4, patience: 1),      // the phone's LiDAR outdoors
        .scan: Source(frame: .body, reach: 8, patience: 1),         // scanning rangefinder on the link board
    ]

    /// Sensors that are fitted and have to report. A flight in careful mode needs the ring.
    public private(set) var expected: Set<ObstacleSource> = []
    private var last: [ObstacleSource: Double] = [:]
    private var mounts: [SensorMount] = []
    private var board = BoardClock()

    public init() {}

    /// The board's description of its sensors, read after connecting.
    public mutating func configure(_ info: LinkInfo) { configure(info.sensors) }

    public mutating func configure(_ sensors: [SensorMount]) {
        mounts = sensors
        expect(.ring, sensors.contains { $0.enabled && $0.facesObstacles })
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

    /// Reach to tell the core, m; 0 = this drone has no such sensor.
    public func reach(_ source: ObstacleSource) -> Double { expected.contains(source) ? Self.sources[source]?.reach ?? 0 : 0 }

    public func isAlive(_ source: ObstacleSource, _ now: Double) -> Bool {
        guard let t = last[source], let s = Self.sources[source] else { return false }
        return now - t <= s.patience
    }

    /// An empty report for every expected sensor. From then on the core notices when one stays silent.
    public func opening(_ now: Double) -> [Report] {
        expected.sorted { $0.rawValue < $1.rawValue }.map { Report(source: $0, frame: Self.sources[$0]?.frame ?? .body, time: now, points: []) }
    }

    private mutating func report(_ source: ObstacleSource, _ time: Double, _ now: Double, _ points: [ObstaclePoint]) -> Report {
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
        return report(.ring, board.phoneTime(grid.time, now), now, points)
    }

    /// One turn of the scanner: nearest distance per bin in 5 cm steps, clockwise from the nose. 0 = nothing seen,
    /// 255 = farther than it can count.
    public mutating func scan(bins: [UInt8], boardTime: Double, _ now: Double) -> Report? {
        guard !bins.isEmpty else { return nil }
        let step = 2 * .pi / Double(bins.count)
        let points = bins.indices.compactMap { i -> ObstaclePoint? in
            guard bins[i] != 0, bins[i] != 255 else { return nil }
            let d = Double(bins[i]) * 0.05, a = (Double(i) + 0.5) * step
            return ObstaclePoint(Vec3(d * cos(a), d * sin(a), 0), radius: max(d * tan(step / 2), 0.05))
        }
        return report(.scan, board.phoneTime(boardTime, now), now, points)
    }

    /// The phone's depth picture: the nearest reading of each tile. `depth` is the distance along the optical axis in
    /// metres, row by row in the camera's own picture; `geometry` belongs to a picture of the same size.
    public mutating func depth(_ depth: [Float], columns: Int, rows: Int, _ geometry: CameraGeometry, _ mounting: Mounting, time: Double,
                               _ now: Double) -> Report? {
        guard columns > 0, rows > 0, depth.count >= columns * rows else { return nil }
        let across = 16, down = 12, limit = Float(Self.sources[.depth]?.reach ?? 4)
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
