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

/// The Dragon Link board with its sensors: grids for the phone, obstacle messages for the flight controller.
public final class SimLinkBoard {
    /// Six sensors round the airframe and one looking up, as on the real one.
    public static let mounts: [SensorMount] = (0..<6).map { i -> SensorMount in
        let a = radians(60 * Double(i))
        return SensorMount(position: Vec3(0.09 * cos(a), 0.09 * sin(a), 0), yaw: a)
    } + [SensorMount(position: Vec3(0, 0, -0.05), yaw: 0, pitch: .pi / 2, looksUp: true)]

    /// The ring sees this far; less in bright sunlight.
    public var ringReach = 2.5
    public var scannerReach = 12.0
    public var scannerFitted = false
    /// How the app learns of it: turning above the airframe.
    public var scannerMount: LidarMount? { scannerFitted ? LidarMount(.stl27l, position: Vec3(0, 0, -0.06), yaw: 0, reach: 0) : nil }
    /// False = the sensors have stopped working.
    public var ringWorks = true, scannerWorks = true
    /// A flat roof this high above the ground, m. Only the sensors see it: the simulated drone would fly through.
    public var roof: Double?
    private let writer: LinkWriter?
    private var random: SimRandom
    private var next = 0.0, cycle: UInt16 = 0

    /// `writer`: how the board's own MAVLink messages reach the flight controller (system 1, component 196).
    public init(writer: LinkWriter?, seed: UInt64) { (self.writer, random) = (writer, SimRandom(seed)) }

    /// Runs the sensors at 10 Hz. `time`: the board's clock.
    public func step(_ time: Double, _ m: SimMotion, _ obstacles: [SimObstacle]) -> (grids: [RangeGrid], scan: LinkScan?) {
        guard time >= next else { return ([], nil) }
        next = time + 0.1
        cycle &+= 1
        guard ringWorks else { return ([], nil) }
        var grids: [RangeGrid] = [], sent = 0
        for (number, mount) in Self.mounts.enumerated() {
            var mm = [UInt16](repeating: UInt16(DL_MM_NO_TARGET), count: Int(DL_ZONE_COUNT)), nearest: Vec3?
            for zone in mm.indices {
                let ray = mount.ray(zone: zone), from = m.toWorld(mount.position), direction = m.toWorld(mount.position + ray) - from
                var hits = obstacles.compactMap { $0.hit(from, direction) } + (direction.z > 1e-6 && from.z < 0 ? [-from.z / direction.z] : [])
                if let roof, direction.z < -1e-6 { hits.append((-roof - from.z) / direction.z) }
                guard let d = hits.min(), d > 0.05, d < ringReach, random.uniform(0, 1) > 0.02 else { continue }
                let measured = max(d + random.normal(0.01 + 0.01 * d), 0.05)
                mm[zone] = UInt16(measured * 1000)
                let p = mount.position + ray * measured
                // The board leaves the ground to the phone; it reports what is about level with the drone.
                if abs(p.z) < 0.35 * p.horizontal, p.length < nearest?.length ?? .infinity { nearest = p }
            }
            grids.append(RangeGrid(sensor: number, cycle: cycle, time: time, mm: mm))
            if let p = nearest, !mount.looksUp {
                report(p, time)
                sent += 1
            }
        }
        // Something far away keeps the flight controller's obstacle driver satisfied.
        if sent == 0 { report(Vec3(20, 0, 0), time) }
        return (grids, scannerFitted && scannerWorks ? scan(time, m, obstacles) : nil)
    }

    private func report(_ p: Vec3, _ time: Double) {
        writer?.send(MAV.ObstacleDistance3d(timeBootMs: UInt32(max(time, 0) * 1000), x: Float(p.x), y: Float(p.y), z: Float(p.z), minDistance: 0.2,
                                            maxDistance: 4, obstacleId: 65535, sensorType: 0, frame: MAV.Frame.bodyFrd), .obstacles)
    }

    private func scan(_ time: Double, _ m: SimMotion, _ obstacles: [SimObstacle]) -> LinkScan {
        let bins = (0..<180).map { bin -> UInt8 in
            let a = radians(2 * Double(bin)), direction = m.toWorld(Vec3(cos(a), sin(a), 0)) - m.position
            let hits = obstacles.compactMap { $0.hit(m.position, direction) } + (direction.z > 1e-6 ? [-m.position.z / direction.z] : [])
            guard let d = hits.min(), d < scannerReach else { return 0 }
            return UInt8(min(max((d + random.normal(0.03)) / 0.05, 1), 255))
        }
        return LinkScan(sequence: cycle, time: time, bins: bins)
    }
}
