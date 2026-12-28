import DragonKit
import Foundation

/// Plays the phone's sensors, the person and the obstacle sensors for an app that flies ArduPilot's simulator (SITL). The
/// true motion of the drone comes out of the simulator's own messages; the camera hangs on the angle that the flight
/// controller really sends to its servo.
public final class SimWorld {
    public let phone: SimPhone
    public let board: SimLinkBoard
    public var obstacles: [SimObstacle] = []
    /// True motion, from the place where the drone stood when the simulator started.
    public private(set) var motion = SimMotion(position: .zero)
    /// Seconds since the simulated flight controller started.
    public private(set) var boot = 0.0
    /// The angle that the flight controller sends to the cradle's servo, rad above the nose.
    public private(set) var servo = 0.0

    private let origin: GeoPoint, altitude: Double, range: CradleRange
    private var last: Double?

    /// Messages with the truth, which a real flight controller does not send, and the rate at which the world runs.
    public static let truth: [(message: UInt32, hz: Double)] = [(MAV.SimState.id, 100), (MAV.ServoOutputRaw.id, 100)]

    /// `origin`, `altitude`: the simulator's start, by default that of sim/harness.py. `board`: how the link board reaches the
    /// flight controller.
    public init(_ drone: Drone, _ people: [SimPerson], _ model: SimCameraModel = SimCameraModel(), board: LinkWriter?, seed: UInt64 = 1,
                origin: GeoPoint = GeoPoint(latitude: 40, longitude: -100), altitude: Double = 0) {
        phone = SimPhone(people, model, seed: seed)
        self.board = SimLinkBoard(drone, writer: board, seed: seed)
        (self.origin, self.altitude, range) = (origin, altitude, CradleRange(drone))
    }

    /// Looks at a message of the simulator. True: another hundredth of a second has passed, `step` is due.
    public func receive(_ f: MAVFrame) -> Bool {
        if let m = f.decode(MAV.SimState.self) {
            let frame = LocalFrame(origin: origin), p = GeoPoint(latitude: Double(m.latInt) * 1e-7, longitude: Double(m.lonInt) * 1e-7)
            motion = SimMotion(position: Vec3(frame.north(p), frame.east(p), altitude - Double(m.alt)), velocity: Vec3(Double(m.vn), Double(m.ve), Double(m.vd)),
                               roll: Double(m.roll), pitch: Double(m.pitch), yaw: Double(m.yaw))
        } else if f.component == 1, let m = f.decode(MAV.Heartbeat.self) {
            board.armed = m.baseMode & MAV.ModeFlag.safetyArmed != 0
        } else if let m = f.decode(MAV.ServoOutputRaw.self), m.port == 0 {
            let time = Double(m.timeUsec) * 1e-6
            guard time > boot || time < boot - 1 else { return false }
            boot = time
            if m.servo5Raw > 0 { servo = range.angle(Double(m.servo5Raw)) }
            return true
        }
        return false
    }

    /// Advances person, camera and sensors to `time` (phone clock) and hands what they see to the app.
    public func step(_ time: Double, _ director: Director) {
        let dt = min(max(time - (last ?? time), 0), 0.1)
        last = time
        phone.step(time, dt, motion, tilt: servo, obstacles, director)
        let r = board.step(time, motion, obstacles)
        r.grids.forEach(director.ranges)
        r.scan.map(director.scan)
    }
}

/// How far the flight controller turns the cradle, and with which pulses: as in its settings.
struct CradleRange {
    /// rad above the nose
    let lowest, highest: Double
    private let first, last: Double

    init(_ drone: Drone) {
        let s = ParameterSet(drone: drone, battery: drone.standardPack)
        (lowest, highest) = (radians(s["MNT1_PITCH_MIN"] ?? 0), radians(s["MNT1_PITCH_MAX"] ?? 0))
        (first, last) = (s["SERVO5_MIN"] ?? 1000, s["SERVO5_MAX"] ?? 2000)
    }

    /// The angle that belongs to a pulse, µs.
    func angle(_ pulse: Double) -> Double { lowest + (pulse - first) / (last - first) * (highest - lowest) }
}

/// Bluetooth between the phone and the link board: everything arrives a little later, in order, and some telemetry never.
public struct SimRadio {
    /// Delay of one direction, s, evenly spread; about what a 15 ms connection interval gives.
    public var fastest = 0.010, slowest = 0.040
    /// Share of the fast telemetry that the board has to drop.
    public var loss = 0.01
    private var random: SimRandom
    private var up: [(due: Double, bytes: [UInt8])] = [], down: [(due: Double, frame: MAVFrame)] = []

    public init(seed: UInt64) { random = SimRandom(seed) }

    public mutating func toDrone(_ bytes: [UInt8], _ now: Double) {
        up.append((max(up.last?.due ?? 0, now + random.uniform(fastest, slowest)), bytes))
    }

    public mutating func toPhone(_ frame: MAVFrame, _ now: Double) {
        if [MAV.Attitude.id, MAV.LocalPositionNed.id, MAV.Rangefinder.id].contains(frame.message), random.uniform(0, 1) < loss { return }
        down.append((max(down.last?.due ?? 0, now + random.uniform(fastest, slowest)), frame))
    }

    public mutating func arrivedAtDrone(_ now: Double) -> [[UInt8]] {
        let n = up.prefix { $0.due <= now }.count
        defer { up.removeFirst(n) }
        return up.prefix(n).map(\.bytes)
    }

    public mutating func arrivedAtPhone(_ now: Double) -> [MAVFrame] {
        let n = down.prefix { $0.due <= now }.count
        defer { down.removeFirst(n) }
        return down.prefix(n).map(\.frame)
    }
}
