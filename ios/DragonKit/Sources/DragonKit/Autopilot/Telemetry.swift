import Foundation

/// ArduCopter's flight modes, as far as this app cares.
public enum FlightMode: Equatable, Sendable {
    /// We are in command.
    case guided
    case land, returnToLaunch, smartReturn, brake, loiter
    case other(UInt32)

    public init(_ number: UInt32) {
        switch number {
        case MAV.CopterMode.guided: self = .guided
        case MAV.CopterMode.land: self = .land
        case MAV.CopterMode.rtl: self = .returnToLaunch
        case MAV.CopterMode.smartRtl: self = .smartReturn
        case MAV.CopterMode.brake: self = .brake
        case MAV.CopterMode.loiter: self = .loiter
        default: self = .other(number)
        }
    }

    public var number: UInt32 {
        switch self {
        case .guided: return MAV.CopterMode.guided
        case .land: return MAV.CopterMode.land
        case .returnToLaunch: return MAV.CopterMode.rtl
        case .smartReturn: return MAV.CopterMode.smartRtl
        case .brake: return MAV.CopterMode.brake
        case .loiter: return MAV.CopterMode.loiter
        case let .other(n): return n
        }
    }

    /// Returning or landing: ends on the ground without anybody's help.
    var goesDown: Bool { [.land, .returnToLaunch, .smartReturn].contains(self) }
}

/// Position, velocity and attitude at one moment, ready for the autonomy core.
public struct VehicleState: Equatable, Sendable {
    /// Phone time, s.
    public var time: Double
    /// North, east, down from the datum (the take-off point), m; m/s.
    public var position, velocity: Vec3
    /// Radians.
    public var roll, pitch, yaw: Double
    /// How fast it tips, rad/s.
    public var rollRate, pitchRate: Double
    /// Height above the ground below, m; nil = the downward sensor has no reading.
    public var heightAboveGround: Double?

    public init(time: Double, position: Vec3 = .zero, velocity: Vec3 = .zero, roll: Double = 0, pitch: Double = 0, yaw: Double = 0,
                rollRate: Double = 0, pitchRate: Double = 0, heightAboveGround: Double? = nil) {
        (self.time, self.position, self.velocity) = (time, position, velocity)
        (self.roll, self.pitch, self.yaw, self.heightAboveGround) = (roll, pitch, yaw, heightAboveGround)
        (self.rollRate, self.pitchRate) = (rollRate, pitchRate)
    }

    public var height: Double { -position.z }
}

/// A place in the flight controller's local frame together with its map position.
public struct HomePosition: Equatable, Sendable {
    public var point: GeoPoint
    /// Above mean sea level, m.
    public var altitude: Double
    /// From the flight controller's own origin, m.
    public var local: Vec3
    /// When this was received, phone time.
    public var time: Double

    public init(point: GeoPoint, altitude: Double, local: Vec3, time: Double) {
        (self.point, self.altitude, self.local, self.time) = (point, altitude, local, time)
    }

    /// Map position of a point in the flight controller's local frame.
    public func geo(_ p: Vec3) -> GeoPoint { LocalFrame(origin: point).geo(north: p.x - local.x, east: p.y - local.y) }
}

/// The owner's stop switch, a small radio transmitter in the pocket, as the guard script in the flight controller hears it.
public enum StopSwitch: Int, Sendable {
    /// Nothing has come from it for five seconds.
    case notHeard
    /// It is heard, and both of its switches are off.
    case ready
    /// The drone lands where it is.
    case landNow
    case motorsOff
    /// It is heard, but its two switches are not.
    case notSetUp
    /// The flight controller is set up to fly without one.
    case notFitted

    /// Somebody stops the drone with it.
    public var stops: Bool { self == .landNow || self == .motorsOff }

    /// For the screens.
    public var title: String {
        switch self {
        case .notHeard: return "not heard"
        case .ready: return "ready"
        case .landNow: return "“land now”"
        case .motorsOff: return "“motors off”"
        case .notSetUp: return "its switches are not set up"
        case .notFitted: return "none"
        }
    }
}

/// Everything the app knows about the flight controller, from its telemetry. Times are phone time.
public struct Telemetry: Equatable, Sendable {
    public var lastHeard: Double?
    public var lastHeartbeat: Double?
    public var system: UInt8 = 1
    public var mode: FlightMode?
    public var armed = false
    public var landed: UInt8 = MAV.LandedState.undefined

    public var state: VehicleState?
    /// Position from the flight controller's own origin, and when it was valid.
    public var local: Vec3?
    public var localTime: Double?
    /// Of the drone that stands on the ground, motors off.
    public var wander = PositionWander()
    /// Something covers the sensor that looks down (`HeightSensor`).
    public var heightSensorBlocked = false
    /// Subtracted from `local` to get `state.position`; nil = stands on the ground, position zero.
    public var datum: Vec3?
    public var home: HomePosition?
    public var place: GeoPoint?

    public var gpsFix: UInt8 = 0
    public var satellites = 0
    /// Horizontal dilution of precision; nil = unknown.
    public var hdop: Double?
    public var estimatorFlags: UInt16 = 0
    /// Largest test ratio of the position estimate, 1 = it is rejecting its sensors.
    public var estimatorVariance: Double?

    /// The guard script has said that it uses optical flow, because there are no satellites.
    public var usesFlow = false
    /// The guard script's sign of life: its version number, once a second.
    public var guardVersion: Int?
    public var guardHeard: Double?
    /// What it has last said about the stop switch: once a second and at every change.
    public private(set) var stopSwitch: StopSwitch?
    private var stopSwitchHeard: Double?
    /// When it last said that somebody stops the drone, also if the switch has gone back since then.
    public private(set) var stopSwitchUsed: Double?

    public var prearmOK = false
    public var sensorsHealthy: UInt32 = 0
    public var voltage: Double?
    public var current: Double?
    public var usedMAh: Double?
    public var batteryPercent: Int?
    /// Vibration, m/s², and how often an accelerometer was at its limit.
    public var vibration: Vec3?
    public var clipping = 0
    public var fenceBreached = false
    /// What the last failed arming check said, newest last.
    public var armingProblems: [String] = []
    public var version: String?

    public init() {}

    public var isOnGround: Bool { landed == MAV.LandedState.onGround }
    public var isFlying: Bool { [MAV.LandedState.inAir, MAV.LandedState.takeoff, MAV.LandedState.landing].contains(landed) }

    public enum PositionSource: Sendable {
        case satellites
        /// Only relative: the camera that looks down measures how the ground moves. Good near the ground.
        case opticalFlow
        case none
    }

    /// What the position estimate rests on. The guard script in the flight controller decides which one is used.
    public var positionSource: PositionSource {
        let f = MAV.EKFFlag.self, needed = f.attitude | f.velocityHoriz | f.velocityVert, bad = f.constPosMode | f.uninitialized
        guard estimatorFlags & needed == needed, estimatorFlags & bad == 0 else { return .none }
        let absolute = f.posHorizAbs | f.predPosHorizAbs
        if estimatorFlags & absolute == absolute, !usesFlow { return .satellites }
        return estimatorFlags & (f.posHorizRel | f.predPosHorizRel) != 0 ? .opticalFlow : .none
    }

    /// Position and velocity are good enough to fly.
    public var positionGood: Bool { positionSource != .none }

    /// The guard script inside the flight controller has reported in the last three seconds.
    public func guardIsAlive(_ now: Double) -> Bool { guardHeard.map { now - $0 < 3 } ?? false }

    public mutating func reported(_ s: StopSwitch?, _ now: Double) {
        (stopSwitch, stopSwitchHeard) = (s, now)
        if s?.stops == true { stopSwitchUsed = now }
    }

    /// The stop switch as reported in the last three seconds.
    public func stopSwitchNow(_ now: Double) -> StopSwitch? { stopSwitchHeard.map { now - $0 < 3 } ?? false ? stopSwitch : nil }

    public func age(_ now: Double) -> Double { lastHeard.map { now - $0 } ?? .infinity }
}

public struct StatusText: Equatable, Sendable {
    public var time: Double
    /// 0 emergency ... 7 debug, as in MAVLink.
    public var severity: UInt8
    public var text: String
}
