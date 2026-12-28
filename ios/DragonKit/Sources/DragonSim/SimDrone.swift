import DragonKit
import Foundation

/// A point mass that behaves like ArduCopter as far as the app can tell. For unit tests in no time; what counts as evidence
/// are the sessions of dragon-sitl with the real ArduCopter.
public final class SimDrone: Autopilot {
    public private(set) var telemetry = Telemetry()
    public private(set) var motion: SimMotion
    public private(set) var time = 0.0
    public private(set) var mode = FlightMode.other(5)
    public private(set) var armed = false
    /// Angle that the cradle servo is sent to.
    public private(set) var tilt = 0.0

    // What the test sets
    public var wind = Vec3.zero
    /// Commands that are refused: "guided", "land", "brake", "smartReturn", "returnToLaunch", "arm", "takeOff", "setHome", "homeHere".
    public var refuses: Set<String> = []
    /// Commands that are done, but whose answers get lost, and what the app learns in the end: nothing, or that a repeated one is refused.
    public var lostAnswers: [String: CommandOutcome] = [:]
    /// Nothing comes from the drone any more; it still hears the app. And the other way round.
    public var isMute = false, isDeaf = false
    public var positionSource = Telemetry.PositionSource.satellites
    public var satellites = 17
    /// The guard script inside the flight controller works.
    public var guardRuns = true
    /// The stop switch in the owner's pocket: its radio reaches the drone, its two switches, whether they have been set up in it,
    /// and whether the flight controller expects one at all.
    public struct StopRadio: Equatable {
        public var isOn = true, landNow = false, motorsOff = false, isSetUp = true, isFitted = true

        public init() {}
    }
    public var stopRadio = StopRadio()
    /// Something else that its arming checks do not like.
    public var complaint: String?
    /// False = as in wind: it stands on the ground and does not notice it.
    public var noticesLanding = true
    /// Seconds that it hovers before it goes down, when a failsafe of its own makes it land.
    public var pausesBeforeLanding = 0.0
    /// What the sensor that looks down says while something sits on it; nil = it sees the ground.
    public var blockedHeight: Double?
    /// Something holds it down, however hard its motors pull.
    public var isHeld = false
    /// More wind than it can stand: it carries the drone along while the flight controller tries to stay, m/s.
    public var carriedAway = Vec3.zero
    /// Its failsafe for a silent phone works, and what it does then.
    public var noticesSilence = true, whenSilent = FlightMode.smartReturn
    /// Error of the flight controller's velocity: without satellites it believes that it moves sideways while it stands.
    public var creep = Vec3.zero
    /// False = it has no idea where on the map it is, until somebody tells it.
    public var hasHome = true
    /// Charge now, 0...1. Setting it in flight takes it out of the pack, and the flight controller counts it.
    public var charge: Double {
        get { max(full - used / capacity, 0) }
        set {
            if armed { used = (full - newValue) * capacity } else { (full, used) = (newValue, 0) }
        }
    }
    private var full = 0.95
    public var resistance: Double

    /// Everything that was asked for, with its time.
    public private(set) var requests: [(time: Double, what: String)] = []
    /// Return points that the app has set in flight, from where the drone stood at first, m.
    public private(set) var homes: [Vec3] = []
    public private(set) var lastVelocity: (time: Double, velocity: Vec3, yawRate: Double)?
    public private(set) var landedAt: Vec3?
    /// The app sees to it (AutopilotClient); this drone flies whatever it is told.
    public var speedLimit = SpeedLimit(horizontal: 0, climb: 0, sink: 0)
    public var standingHeight: Double? = 0.1
    public var cameraRange: ClosedRange<Double>

    /// Times what the model says that a hover takes.
    public var power = 1.0

    private let drone: Drone, pack: Pack, type: BatteryType
    private var answers: [(at: Double, run: () -> Void)] = []
    /// Counts how often the app has lost interest in what it had asked for.
    private var forgotten = 0
    private var stopHeard = 0.0, landsFrom = 0.0
    private var climbTo: Double?
    private var home = Vec3.zero
    private var heartbeatHeard = 0.0, elevation = 0.0, used = 0.0, groundTime = 0.0
    private var next: [String: Double] = [:]
    private var datum: Vec3?
    private var heightSensor = HeightSensor()
    static let place = GeoPoint(latitude: 40, longitude: -100)

    public init(_ drone: Drone, _ type: BatteryType, at position: Vec3 = .zero, yaw: Double = 0) {
        (self.drone, self.type, pack) = (drone, type, .of(drone, type))
        let range = CradleRange(drone)
        cameraRange = range.lowest...range.highest
        resistance = pack.resistance
        motion = SimMotion(position: position, yaw: yaw)
        (telemetry.gpsFix, telemetry.satellites, telemetry.hdop) = (4, 17, 0.8)
    }

    // ------------------------------------------------------------------------------------------- commands

    private func ask(_ what: String, _ answered: @escaping (CommandOutcome) -> Void, _ apply: @escaping () -> Bool) {
        requests.append((time, what))
        let asked = forgotten
        func done(_ r: CommandOutcome) { if asked == forgotten { answered(r) } }
        if isDeaf { return answers.append((time + 3.5, { done(.noAnswer) })) }
        answers.append((time + 0.04, { [self] in
            let ok = !refuses.contains(what) && apply()
            // It has heard the command, but nobody learns that: the real client gives up after five attempts.
            if isMute { return answers.append((time + 3.5, { done(.noAnswer) })) }
            if let end = lostAnswers[what] { return answers.append((time + (end == .noAnswer ? 3.5 : 1.4), { done(end) })) }
            done(ok ? .accepted : .refused(4))
        }))
    }

    public func forgetRequests() { forgotten += 1 }

    public func arm(_ done: @escaping (CommandOutcome) -> Void) {
        ask("arm", done) { [self] in
            guard objections.isEmpty, mode == .guided else { return false }
            armed = true
            return true
        }
    }

    public func disarm(_ done: @escaping (CommandOutcome) -> Void) {
        ask("disarm", done) { [self] in
            guard isLanded, noticesLanding || mode == .guided else { return false }
            armed = false
            return true
        }
    }

    public func stopMotorsOnGround(_ done: @escaping (CommandOutcome) -> Void) {
        ask("stopMotors", done) { [self] in
            (armed, landedAt) = (false, motion.position)
            return true
        }
    }

    public func takeOff(to height: Double, _ done: @escaping (CommandOutcome) -> Void) {
        ask("takeOff", done) { [self] in
            guard armed, mode == .guided else { return false }
            climbTo = home.z - height
            return true
        }
    }

    public func setMode(_ m: FlightMode, _ done: @escaping (CommandOutcome) -> Void) {
        ask("\(m)", done) { [self] in
            (mode, climbTo) = (m, nil)
            return true
        }
    }

    public func setHome(_ point: GeoPoint, altitude: Double, _ done: @escaping (CommandOutcome) -> Void) {
        ask("setHome", done) { [self] in
            let f = LocalFrame(origin: Self.place)
            home = Vec3(f.north(point), f.east(point), 100 - altitude)
            homes.append(home)
            return true
        }
    }

    public func setHomeHere(_ done: @escaping (CommandOutcome) -> Void) {
        ask("homeHere", done) { [self] in
            guard !armed else { return false }
            home = motion.position
            return true
        }
    }

    public func setOrigin(_ point: GeoPoint, altitude: Double) {
        requests.append((time, "origin"))
        hasHome = true
    }

    /// All reasons at once, as the real one does it.
    public func runArmingChecks() {
        requests.append((time, "checks"))
        if !isDeaf, !isMute, !armed { telemetry.armingProblems = objections }
    }

    public func tiltCamera(to elevation: Double) { self.elevation = min(max(elevation, cameraRange.lowerBound), cameraRange.upperBound) }
    public func setDatum(_ local: Vec3?) { datum = local }

    public func fly(velocity: Vec3, yawRate: Double) { lastVelocity = (time, velocity, yawRate) }

    /// The app's sign of life.
    public func heartbeat() { if !isDeaf { heartbeatHeard = time } }

    /// One of the flight controller's own failsafes. Before a landing it waits, as ArduCopter does.
    public func failsafe(_ m: FlightMode) { (mode, landsFrom) = (m, time + pausesBeforeLanding) }
    public func stopMotors() { armed = false }

    // ---------------------------------------------------------------------------------------- stop switch

    /// What the guard script makes of it.
    private var stopSwitch: StopSwitch {
        guard stopRadio.isFitted else { return .notFitted }
        guard time - stopHeard <= 5 else { return .notHeard }
        guard stopRadio.isSetUp else { return .notSetUp }
        return stopRadio.motorsOff ? .motorsOff : stopRadio.landNow ? .landNow : .ready
    }

    /// Why it would not start its motors now.
    private var objections: [String] {
        let radio: String?
        switch stopSwitch {
        case _ where !guardRuns: radio = nil
        case .notHeard: radio = "Guard: stop switch radio not heard"
        case .landNow: radio = "Guard: stop switch is at LAND NOW"
        case .motorsOff: radio = "Guard: stop switch is at MOTORS OFF"
        case .notSetUp: radio = "Guard: stop switch not set up (ch 6, 7)"
        case .ready, .notFitted: radio = nil
        }
        return [radio, complaint].compactMap { $0 }
    }

    private func obeyStopSwitch() {
        if stopRadio.isOn { stopHeard = time }
        guard stopRadio.isOn, stopRadio.isFitted, stopRadio.isSetUp else { return }
        if stopRadio.landNow, armed, mode != .land { (mode, climbTo) = (.land, nil) }
        if stopRadio.motorsOff { armed = false }
    }

    // -------------------------------------------------------------------------------------------- physics

    private var onGround: Bool { motion.position.z >= -0.02 }
    /// What the flight controller believes. Once its motors pull with nearly all they have, it is flying for it.
    private var isLanded: Bool { onGround && !(isHeld && climbTo != nil) }
    /// On its way down. A return ends in a landing without a change of the mode, as in ArduCopter.
    private var isLanding: Bool {
        mode == .land || [.smartReturn, .returnToLaunch].contains(mode) && (home - motion.position).horizontal <= 0.5
    }

    /// Advances the drone; returns true when there is a new vehicle state.
    public func step(_ dt: Double) -> Bool {
        time += dt
        while let i = answers.firstIndex(where: { $0.at <= time }) { answers.remove(at: i).run() }
        obeyStopSwitch()
        if noticesSilence, armed, mode == .guided || climbTo != nil, time - heartbeatHeard > 3 { mode = whenSilent }
        let was = motion.velocity
        fly(dt)
        lean((motion.velocity - was) * (1 / dt))
        used += current * dt / 3.6
        tilt = min(max(elevation - motion.pitch, cameraRange.lowerBound), cameraRange.upperBound)
        return isMute ? false : report()
    }

    private var current: Double {
        guard armed else { return 0.6 }
        let hover = pack.hover.watts * power / (telemetry.voltage ?? pack.hover.watts / pack.hover.amps)
        return onGround ? 1.5 : hover * (1 + 0.02 * max((motion.velocity - wind).horizontal - 6, 0))
    }

    private func fly(_ dt: Double) {
        var target = Vec3.zero, yawRate = 0.0
        let p = motion.position
        let climb = min(max((climbTo ?? p.z) - p.z, -1.5), 1.5)
        switch mode {
        case _ where !armed: break
        case .guided:
            if climbTo != nil {
                target = Vec3(0, 0, climb)
                if abs(climb) < 0.05 { climbTo = nil }
            } else if let v = lastVelocity, time - v.time < 1, !onGround {
                (target, yawRate) = (v.velocity, v.yawRate)
            }
        case _ where isLanding: target = Vec3(0, 0, time < landsFrom ? 0 : 0.6)
        case .smartReturn, .returnToLaunch:
            let way = home - p
            target = Vec3(way.x, way.y, 0) * (min(way.horizontal, 2.5) / way.horizontal)
        default: break
        }
        let limit = drone == .small ? 3.5 : 4.0, change = target - motion.velocity
        let wish = Vec3(change.x, change.y, 0) * 2.5, size = wish.horizontal
        let push = size > limit ? wish * (limit / size) : wish
        motion.velocity = motion.velocity + Vec3(push.x, push.y, min(max(change.z * 3, -1.5), 1.5)) * dt
        motion.position = motion.position + (motion.velocity + (onGround ? .zero : carriedAway)) * dt
        motion.yaw = wrapPi(motion.yaw + yawRate * dt)
        if motion.position.z >= 0 || isHeld {
            (motion.position.z, motion.velocity) = (0, .zero)
            groundTime += dt
            if armed, isLanding, groundTime > 1, noticesLanding { (armed, landedAt) = (false, motion.position) }
            if armed, case .guided = mode, climbTo != nil { groundTime = 0 }
        } else {
            groundTime = 0
        }
    }

    private func lean(_ acceleration: Vec3) {
        guard !onGround else { return (motion.roll, motion.pitch) = (0, 0) }
        let through = motion.velocity - wind, speed = through.horizontal, g = 9.80665
        var push = Vec3(acceleration.x, acceleration.y, 0) * (1 / g)
        if speed > 0 { push = push + Vec3(through.x, through.y, 0) * (tan(pack.lean(airspeed: speed)) / speed) }
        let ahead = push.x * cos(motion.yaw) + push.y * sin(motion.yaw), right = push.y * cos(motion.yaw) - push.x * sin(motion.yaw)
        motion.pitch = -atan(ahead)
        motion.roll = atan(right * cos(motion.pitch))
    }

    // ------------------------------------------------------------------------------------------ telemetry

    private func due(_ what: String, _ hz: Double) -> Bool {
        guard time >= next[what] ?? 0 else { return false }
        next[what] = time + 1 / hz - 1e-9
        return true
    }

    private func report() -> Bool {
        /// Where the flight controller's origin is, seen from the origin of this world.
        let origin = Vec3(-3, 2, 0.4)
        if due("heartbeat", 4) {
            (telemetry.lastHeartbeat, telemetry.mode, telemetry.armed) = (time, mode, armed)
        }
        if due("slow", 2) {
            let f = MAV.EKFFlag.self, moving = f.attitude | f.velocityHoriz | f.velocityVert | f.posHorizRel | f.predPosHorizRel
            switch positionSource {
            case .satellites: telemetry.estimatorFlags = moving | f.posHorizAbs | f.predPosHorizAbs
            case .opticalFlow: telemetry.estimatorFlags = moving
            case .none: telemetry.estimatorFlags = f.attitude
            }
            if guardRuns { (telemetry.guardVersion, telemetry.guardHeard) = (3, time) }
            telemetry.gpsFix = satellites > 3 ? 4 : 1
            (telemetry.current, telemetry.usedMAh, telemetry.satellites) = (current, used, satellites)
            telemetry.voltage = cells * BatteryGauge.cellVoltage(type, charge: charge) - current * (resistance + 0.005)
            telemetry.place = LocalFrame(origin: Self.place).geo(north: motion.position.x, east: motion.position.y)
            telemetry.landed = isLanded && noticesLanding || !armed ? MAV.LandedState.onGround : climbTo != nil ? MAV.LandedState.takeoff
                : isLanding ? MAV.LandedState.landing : MAV.LandedState.inAir
            if !hasHome {
                telemetry.home = nil
            } else if telemetry.home?.local != home - origin || due("home", 1) {
                telemetry.home = HomePosition(point: LocalFrame(origin: Self.place).geo(north: home.x, east: home.y), altitude: 100 - home.z,
                                              local: home - origin, time: time)
            }
        }
        // It looks once a second whether it may start, and says why not only when it is asked.
        if due("checks", 1) {
            telemetry.prearmOK = armed || objections.isEmpty
            if telemetry.prearmOK { telemetry.armingProblems = [] }
        }
        // At every change, and once a second.
        if guardRuns, stopSwitch != telemetry.stopSwitch || due("stopSwitch", 1) { telemetry.reported(stopSwitch, time) }
        telemetry.lastHeard = time
        guard due("state", 25) else { return false }
        let local = motion.position - origin, standing = datum == nil && !armed
        telemetry.local = local
        let ground = heightSensor.reading(blockedHeight ?? 0.1 - motion.position.z, height: -local.z, standing: 0.1, armed: armed, time)
        telemetry.heightSensorBlocked = heightSensor.isBlocked
        let base = datum ?? telemetry.home?.local ?? .zero
        telemetry.state = VehicleState(time: time, position: standing ? .zero : local - base, velocity: standing ? .zero : motion.velocity + creep,
                                       roll: motion.roll, pitch: motion.pitch, yaw: motion.yaw, heightAboveGround: ground)
        return true
    }

    private var cells: Double { drone == .small ? 4 : 6 }
    private var capacity: Double { ParameterSet(drone: drone, battery: type)["BATT_CAPACITY"] ?? 3000 }

}
