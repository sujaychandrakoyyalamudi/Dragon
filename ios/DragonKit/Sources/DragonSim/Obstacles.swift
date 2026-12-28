import CDragonLink
import DragonKit
import Foundation

/// An upright cylinder: tree trunk, pole, or with a large radius a house corner.
public struct SimObstacle: Sendable {
    public var north, east, radius, height: Double

    public init(north: Double, east: Double, radius: Double, height: Double) {
        (self.north, self.east, self.radius, self.height) = (north, east, radius, height)
    }

    /// Distance along a ray to the surface; nil = misses.
    func hit(_ from: Vec3, _ direction: Vec3) -> Double? {
        let d = (from.x - north, from.y - east), a = direction.x * direction.x + direction.y * direction.y
        guard a > 1e-12 else { return nil }
        let b = d.0 * direction.x + d.1 * direction.y, c = d.0 * d.0 + d.1 * d.1 - radius * radius, root = b * b - a * c
        guard root >= 0 else { return nil }
        let t = (-b - root.squareRoot()) / a
        return t > 0 && -(from.z + direction.z * t) < height ? t : nil
    }

    /// Free space between the drone's centre and the surface, m.
    public func clearance(_ p: Vec3) -> Double {
        -p.z > height ? .infinity : hypot(p.x - north, p.y - east) - radius
    }
}

/// The Dragon Link board with its sensors: grids for the phone, obstacle messages for the flight controller. It picks and
/// delays them the way the real board does (firmware/link/core/dl_ranging.c, dl_link.c; tests/test_latency.c).
public final class SimLinkBoard {
    /// How far the sensors see and what the camera measures, lux.
    public struct Air: Sendable {
        public var light, scanner, ring: Double

        public static let sun = Air(light: 60_000, scanner: 6, ring: 0.3)
        /// A dull day, or the shade of trees.
        public static let shade = Air(light: 5_000, scanner: 10, ring: 0.5)
        public static let dusk = Air(light: 20, scanner: 10, ring: 1.5)
    }

    public var air = Air.shade
    /// Dragon Link always has the scanning LiDAR here; the ring of short-range sensors is an option.
    public var scannerFitted = true, ringFitted = false
    /// Where the sensors sit and look: the firmware's own tables, read the way the app reads them from the real board.
    private let ring: [SensorMount]
    private let scanner: LidarMount?
    public var mounts: [SensorMount] {
        ring.map { m in
            var m = m
            m.enabled = m.enabled && ringFitted
            return m
        }
    }
    public var scannerMount: LidarMount? { scannerFitted ? scanner : nil }
    /// What the board says about their state.
    public var health: SensorHealth { SensorHealth() }
    /// False = the sensors have stopped working.
    public var ringWorks = true, scannerWorks = true
    /// The motors run. Before that the board leaves out what lies below the drone's centre: on its legs the ground is so near
    /// that the flight controller would refuse to start.
    public var armed = false
    /// A flat roof this high above the ground, m. Only the sensors see it: the simulated drone would fly through.
    public var roof: Double?
    private let writer: LinkWriter?
    private var random: SimRandom
    private var next = 0.0, cycle: UInt16 = 0

    /// What the sensors have seen, on its way to the flight controller by wire and to the phone by radio.
    private struct Reading {
        var atFlightController, atPhone: Double
        var ring: [Vec3], above: Double?, grids: [RangeGrid], scan: LinkScan?
    }
    private var wire: [Reading] = [], radio: [Reading] = []

    /// `writer`: how the board's own MAVLink messages reach the flight controller (system 1, component 196).
    public init(_ drone: Drone, writer: LinkWriter?, seed: UInt64) {
        (self.writer, random) = (writer, SimRandom(seed))
        var i = dl_info_t()
        i.version = UInt8(DL_PROTOCOL_VERSION)
        (i.sensors, i.lidar) = drone == .small ? (dl_layout_dragon_s, dl_lidar_dragon_s) : (dl_layout_dragon_l, dl_lidar_dragon_l)
        i.lidar.type = UInt8(DL_LIDAR_STL27L)
        let info = LinkInfo(withUnsafeBytes(of: i) { Array($0) })
        (ring, scanner) = (info?.sensors ?? [], info?.lidar)
    }

    /// Runs the sensors at 10 Hz and returns what reaches the phone now. `time`: the board's clock.
    public func step(_ time: Double, _ m: SimMotion, _ obstacles: [SimObstacle]) -> (grids: [RangeGrid], scan: LinkScan?) {
        if time >= next {
            next = time + 0.1
            cycle &+= 1
            // Counted from the middle of the exposure or of the turn. With the ring the sets of messages are longer.
            let onWire = time + (ringFitted ? random.uniform(0.10, 0.18) : random.uniform(0.07, 0.09))
            var r = Reading(atFlightController: onWire, atPhone: onWire + random.uniform(0.01, 0.04), ring: [], above: nil, grids: [], scan: nil)
            if ringFitted, ringWorks { look(time, m, obstacles, &r) }
            if scannerFitted, scannerWorks { r.scan = scan(time, m, obstacles) }
            wire.append(r)
            radio.append(r)
        }
        while let r = wire.first, r.atFlightController <= time {
            wire.removeFirst()
            if !r.grids.isEmpty || r.scan != nil { report(r, time) }
        }
        guard let r = radio.first, r.atPhone <= time else { return ([], nil) }
        radio.removeFirst()
        return (r.grids, r.scan)
    }

    private func look(_ time: Double, _ m: SimMotion, _ obstacles: [SimObstacle], _ r: inout Reading) {
        for (number, mount) in mounts.enumerated() where mount.enabled {
            var mm = [UInt16](repeating: UInt16(DL_MM_NO_TARGET), count: Int(DL_ZONE_COUNT))
            for zone in mm.indices {
                let ray = mount.ray(zone: zone), from = m.toWorld(mount.position), direction = m.toWorld(mount.position + ray) - from
                var hits = obstacles.compactMap { $0.hit(from, direction) } + (direction.z > 1e-6 && from.z < 0 ? [-from.z / direction.z] : [])
                if let roof, direction.z < -1e-6 { hits.append((-roof - from.z) / direction.z) }
                guard let d = hits.min(), d > 0.05, d < air.ring, random.uniform(0, 1) > 0.02 else { continue }
                let measured = max(d + random.normal(0.01 + 0.01 * d), 0.05), p = mount.position + ray * measured
                mm[zone] = UInt16(measured * 1000)
                if mount.facesObstacles { r.ring.append(p) }
                if mount.looksUp, p.z < 0 { r.above = min(r.above ?? .infinity, -p.z) }
            }
            r.grids.append(RangeGrid(sensor: number, cycle: cycle, time: time + 0.05, mm: mm))
        }
    }

    private func scan(_ time: Double, _ m: SimMotion, _ obstacles: [SimObstacle]) -> LinkScan {
        // Its distances count from the middle of the drone, in the plane in which it turns.
        let height = scanner?.position.z ?? 0, middle = m.toWorld(Vec3(0, 0, height))
        let bins = (0..<180).map { bin -> UInt8 in
            let a = radians(2 * Double(bin)), direction = m.toWorld(Vec3(cos(a), sin(a), height)) - middle
            let hits = obstacles.compactMap { $0.hit(middle, direction) } + (direction.z > 1e-6 ? [-middle.z / direction.z] : [])
            guard let d = hits.min(), d < air.scanner else { return 0 }
            return UInt8(min(max((d + random.normal(0.03)) / 0.05, 1), 255))
        }
        return LinkScan(sequence: cycle, time: time + 0.05, bins: bins)
    }

    // ---------------------------------------------------------------------------- for the flight controller

    /// The nearest point in each of ArduPilot's 40 directions, 8 round and 5 up and down. Where that one lies below the drone,
    /// the nearest one above as well: ArduPilot takes the first for the ground. And the scanner's nearest one all round.
    private func report(_ r: Reading, _ time: Double) {
        var faces: [Int: Vec3] = [:], level: [Int: Vec3] = [:], far: [Int: Vec3] = [:]
        func keep(_ p: Vec3, _ i: Int, _ nearest: inout [Int: Vec3]) { if p.length < nearest[i]?.length ?? .infinity { nearest[i] = p } }
        func sector(_ p: Vec3) -> Int { Int((degrees(atan2(p.y, p.x)) + 382.5) / 45) % 8 }
        for p in r.ring where armed || p.z <= 0 {
            let layer = Int((min(max(degrees(atan2(-p.z, p.horizontal)), -75), 74.9) + 75) / 30)
            keep(p, layer * 8 + sector(p), &faces)
            if layer == 2, p.z <= 0 { keep(p, sector(p), &level) }
        }
        for (s, p) in level {
            guard let nearest = faces[16 + s], p.length < nearest.length + 0.02 else { continue }
            (faces[16 + s], level[s]) = (p, nil)
        }
        if let scan = r.scan, let z = scanner?.position.z, armed || z <= 0 {
            for bin in scan.bins.indices {
                guard let d = scan.distance(bin) else { continue }
                let p = Vec3(d * cos(scan.direction(bin)), d * sin(scan.direction(bin)), z)
                keep(p, sector(p), &far)
            }
        }
        let farthest = max(r.scan == nil ? 0 : air.scanner, 3.5) * 1.3, ms = UInt32(max(time, 0) * 1000)
        func send(_ p: Vec3, _ ms: UInt32) {
            writer?.send(MAV.ObstacleDistance3d(timeBootMs: ms, x: Float(p.x), y: Float(p.y), z: Float(p.z), minDistance: 0.05, maxDistance: Float(farthest),
                                                obstacleId: 65535, sensorType: 0, frame: MAV.Frame.bodyFrd), .obstacles)
        }
        for group in [faces, level, far] { group.sorted { $0.key < $1.key }.forEach { send($0.value, ms) } }
        // The end of the set: out of range, so no obstacle, but a sign of life.
        send(Vec3(2 * farthest, 0, 0), ms + 1)
        guard let up = r.above else { return }
        writer?.send(MAV.DistanceSensor(timeBootMs: ms, minDistance: 5, maxDistance: 350, currentDistance: UInt16(up * 100 + 0.5), type: 0, id: 6, orientation: 24,
                                        covariance: 255), .obstacles)
    }
}
