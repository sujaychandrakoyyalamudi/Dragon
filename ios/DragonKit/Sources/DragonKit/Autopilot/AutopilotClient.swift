import Foundation

public enum CommandOutcome: Equatable, Sendable {
    case accepted
    /// MAV_RESULT code.
    case refused(UInt8)
    case noAnswer
}

/// Highest speeds that leave the app, m/s.
public struct SpeedLimit: Equatable, Sendable {
    public var horizontal, climb, sink: Double

    public init(horizontal: Double, climb: Double, sink: Double) { (self.horizontal, self.climb, self.sink) = (horizontal, climb, sink) }

    func clamp(_ v: Vec3) -> Vec3 {
        let h = v.horizontal, k = h > horizontal ? horizontal / h : 1
        return Vec3(v.x * k, v.y * k, v.z.clamped(-climb, sink))
    }
}

/// What the flight logic needs from a flight controller. `AutopilotClient` is the real one; tests use a fake.
///
/// There are velocity commands and nothing that sends the drone to a position: the flight controller stops for obstacles
/// only while it follows velocities.
public protocol Autopilot: AnyObject {
    var telemetry: Telemetry { get }
    /// Applied to every velocity, whoever asks for it.
    var speedLimit: SpeedLimit { get set }
    /// What the height sensor reads while the drone stands on its legs, m; nil = not known yet.
    var standingHeight: Double? { get }
    /// How far the flight controller turns the camera down and up, rad above the horizon. The core may ask for more when the drone leans.
    var cameraRange: ClosedRange<Double> { get }

    /// The flight logic has just finished a round. Only this makes the client send its heartbeat, about once a second: when
    /// the app hangs, the flight controller has to miss it.
    func heartbeat()

    /// Refused as long as the flight controller has not heard our heartbeats: its lost-phone return starts only after it has
    /// heard the phone once.
    func arm(_ done: @escaping (CommandOutcome) -> Void)
    /// Refused by the flight controller while it believes that it flies.
    func disarm(_ done: @escaping (CommandOutcome) -> Void)
    /// Stops the motors whatever the flight controller believes. Only for a drone that certainly stands on the ground.
    func stopMotorsOnGround(_ done: @escaping (CommandOutcome) -> Void)
    /// Climb straight up to a height above the take-off point, m.
    func takeOff(to height: Double, _ done: @escaping (CommandOutcome) -> Void)
    func setMode(_ mode: FlightMode, _ done: @escaping (CommandOutcome) -> Void)
    /// Move the point that the flight controller's own return goes to.
    func setHome(_ point: GeoPoint, altitude: Double, _ done: @escaping (CommandOutcome) -> Void)
    /// Return to where the drone stands now. Only on the ground: this also forgets the path flown so far.
    func setHomeHere(_ done: @escaping (CommandOutcome) -> Void)
    /// Tells a flight controller without satellites where on the map it is.
    func setOrigin(_ point: GeoPoint, altitude: Double)
    /// Drops every request for a mode, a take-off, a return point or the motors that is still waiting for its answer. It is not
    /// repeated any more, and nobody learns how it ended.
    func forgetRequests()
    /// Ask for the arming checks now; what they find arrives as `telemetry.armingProblems`.
    func runArmingChecks()

    /// North, east, down, m/s; clockwise rad/s. Has to be repeated: after GUID_TIMEOUT (1 s) the vehicle stops.
    func fly(velocity: Vec3, yawRate: Double)
    /// Angle of the camera above the horizon, rad. The flight controller takes out the vehicle's own lean.
    func tiltCamera(to elevation: Double)
    /// The local-frame point that counts as (0, 0, 0) in `telemetry.state` from now on. Nil: the place where the vehicle
    /// stands, as long as it is not armed.
    func setDatum(_ local: Vec3?)
}

/// The MAVLink side of the app: telemetry in, commands out. No threads and no clock of its own; the caller passes
/// received bytes to `receive` and calls `tick` at 10 Hz or faster.
public final class AutopilotClient: Autopilot {
    public private(set) var telemetry = Telemetry()
    public private(set) var clock = TimeSync()
    public private(set) lazy var parameters = ParameterClient(writer: writer)
    public private(set) var parser = MAVLinkParser()

    /// A new vehicle state, at the rate of the ATTITUDE message.
    public var onState: ((VehicleState) -> Void)?
    public var onText: ((StatusText) -> Void)?
    /// Every intact frame, for the flight log and for tests.
    public var onFrame: ((MAVFrame, Double) -> Void)?

    /// The slower drone's until somebody says which one it is.
    public var speedLimit = Drone.small.speedLimit
    public var standingHeight: Double? { parameters.known["RNGFND1_GNDCLR"] }
    public var cameraRange: ClosedRange<Double> {
        let lowest = radians(parameters.known["MNT1_PITCH_MIN"] ?? -90)
        return lowest...max(lowest, radians(parameters.known["MNT1_PITCH_MAX"] ?? 90))
    }

    private let writer: LinkWriter
    private var now = -Double.infinity
    private var heartbeats: (last: Double, count: Int) = (-.infinity, 0)
    private var boot = 0.0
    private var streamsAsked = -Double.infinity
    private var lastAttitude = -Double.infinity
    private var velocity = Vec3.zero
    private var ground: (height: Double, time: Double)?
    private var heightSensor = HeightSensor()
    private var partialText: (id: UInt16, chunks: [UInt8: String], severity: UInt8)?
    private var armingChecked = -Double.infinity

    private struct Command {
        let id: UInt16
        let send: (_ confirmation: UInt8) -> Void
        let done: (CommandOutcome) -> Void
        var tries = 0
        var next = -Double.infinity
    }
    private var commands: [Command] = []

    /// Seconds between repeats and number of attempts of a command.
    static let commandRetry = 0.7, commandTries = 5

    /// Message rates. RANGEFINDER, not DISTANCE_SENSOR: the latter would also bring nine copies of the obstacle ring.
    /// More heartbeats than usual, because they are what tells that the flight controller has changed its mode.
    static let streams: [(message: UInt32, hz: Double)] = [
        (MAV.Heartbeat.id, 4),
        (MAV.Attitude.id, 25), (MAV.LocalPositionNed.id, 12.5), (MAV.Rangefinder.id, 10), (MAV.ExtendedSysState.id, 5),
        (MAV.GlobalPositionInt.id, 2), (MAV.GpsRawInt.id, 2), (MAV.SysStatus.id, 2), (MAV.EkfStatusReport.id, 2), (MAV.BatteryStatus.id, 1),
        (MAV.HomePosition.id, 1), (MAV.Vibration.id, 1), (MAV.FenceStatus.id, 1),
    ]

    public init(writer: LinkWriter) { self.writer = writer }

    /// Forget everything about the last connection.
    public func reset() {
        let failed = commands
        commands.removeAll()
        parameters.reset()
        telemetry = Telemetry()
        clock = TimeSync()
        parser.reset()
        (boot, streamsAsked, lastAttitude, partialText, ground, heartbeats) = (0, -.infinity, -.infinity, nil, nil, (-.infinity, 0))
        heightSensor = HeightSensor()
        failed.forEach { $0.done(.noAnswer) }
    }

    // ------------------------------------------------------------------------------------------- receiving

    public func receive(_ bytes: [UInt8], at time: Double) {
        var frames: [MAVFrame] = []
        parser.feed(bytes) { frames.append($0) }
        for f in frames { receive(f, at: time) }
    }

    /// For callers with a parser of their own.
    public func receive(_ f: MAVFrame, at time: Double) {
        now = max(now, time)
        onFrame?(f, now)
        if let m = f.decode(MAV.Heartbeat.self) {
            // Not another ground station, and not the obstacle board that shares the system id.
            guard f.component == MAV.Component.autopilot1, m.autopilot == MAV.Autopilot.ardupilotmega else { return }
            telemetry.system = f.system
            parameters.system = f.system
            telemetry.lastHeartbeat = now
            telemetry.mode = FlightMode(m.customMode)
            telemetry.armed = m.baseMode & MAV.ModeFlag.safetyArmed != 0
            telemetry.lastHeard = now
            return
        }
        guard f.system == telemetry.system, f.component == MAV.Component.autopilot1 else { return }
        telemetry.lastHeard = now
        switch f.message {
        case MAV.Attitude.id: f.decode().map(attitude)
        case MAV.LocalPositionNed.id: f.decode().map(localPosition)
        case MAV.Timesync.id: f.decode().map { clock.receive($0, now) }
        case MAV.CommandAck.id: f.decode().map(acknowledge)
        case MAV.ParamValue.id: f.decode(MAV.ParamValue.self).map(parameters.receive)
        case MAV.ParamError.id: f.decode(MAV.ParamError.self).map(parameters.receive)
        case MAV.Statustext.id: f.decode().map(text)
        default: slowTelemetry(f)
        }
    }

    private func slowTelemetry(_ f: MAVFrame) {
        if let m = f.decode(MAV.SysStatus.self) {
            telemetry.sensorsHealthy = m.onboardControlSensorsHealth
            telemetry.prearmOK = m.onboardControlSensorsHealth & MAV.SysSensor.prearmCheck != 0
            if telemetry.prearmOK { telemetry.armingProblems.removeAll() }
            telemetry.voltage = m.voltageBattery == .max ? nil : Double(m.voltageBattery) * 0.001
            telemetry.current = m.currentBattery < 0 ? nil : Double(m.currentBattery) * 0.01
            telemetry.batteryPercent = m.batteryRemaining < 0 ? nil : Int(m.batteryRemaining)
        } else if let m = f.decode(MAV.BatteryStatus.self) {
            if m.id == 0, m.currentConsumed >= 0 { telemetry.usedMAh = Double(m.currentConsumed) }
        } else if let m = f.decode(MAV.Rangefinder.self) {
            ground = heightAboveGround(Double(m.distance)).map { ($0, now) }
        } else if let m = f.decode(MAV.NamedValueFloat.self) {
            let value = Int(exactly: m.value.rounded())     // nil for what is no number
            if m.name == "DGUARD" { (telemetry.guardVersion, telemetry.guardHeard) = (value ?? 0, now) }
            if m.name == "DSTOP" { telemetry.reported(value.flatMap(StopSwitch.init), now) }
        } else if let m = f.decode(MAV.ExtendedSysState.self) {
            telemetry.landed = m.landedState
        } else if let m = f.decode(MAV.GlobalPositionInt.self) {
            let p = GeoPoint(latitude: Double(m.lat) * 1e-7, longitude: Double(m.lon) * 1e-7)
            telemetry.place = p.isValid ? p : nil
        } else if let m = f.decode(MAV.GpsRawInt.self) {
            telemetry.gpsFix = m.fixType
            telemetry.satellites = m.satellitesVisible == .max ? 0 : Int(m.satellitesVisible)
            telemetry.hdop = m.eph == .max ? nil : Double(m.eph) * 0.01
        } else if let m = f.decode(MAV.EkfStatusReport.self) {
            telemetry.estimatorFlags = m.flags
            telemetry.estimatorVariance = Double(max(m.velocityVariance, m.posHorizVariance, m.posVertVariance, m.compassVariance))
        } else if let m = f.decode(MAV.HomePosition.self) {
            let local = Vec3(Double(m.x), Double(m.y), Double(m.z))
            let p = GeoPoint(latitude: Double(m.latitude) * 1e-7, longitude: Double(m.longitude) * 1e-7)
            guard local.isFinite, p.isValid else { return }
            telemetry.home = HomePosition(point: p, altitude: Double(m.altitude) * 0.001, local: local, time: now)
        } else if let m = f.decode(MAV.Vibration.self) {
            telemetry.vibration = Vec3(Double(m.vibrationX), Double(m.vibrationY), Double(m.vibrationZ))
            telemetry.clipping = Int(m.clipping0) + Int(m.clipping1) + Int(m.clipping2)
        } else if let m = f.decode(MAV.FenceStatus.self) {
            telemetry.fenceBreached = m.breachStatus != 0
        } else if let m = f.decode(MAV.AutopilotVersion.self) {
            let v = m.flightSwVersion
            telemetry.version = "\(v >> 24 & 255).\(v >> 16 & 255).\(v >> 8 & 255)"
        }
    }

    /// From a reading of the sensor that looks down; nil = it sees nothing, or what it says cannot be true.
    private func heightAboveGround(_ slant: Double) -> Double? {
        // For ArduPilot it is healthy as long as it sends anything. Out of range it reports 0, its limit, or more.
        let healthy = telemetry.sensorsHealthy & MAV.SysSensor.sensorLaserPosition != 0
        let nearest = parameters.known["RNGFND1_MIN"] ?? 0.02, farthest = (parameters.known["RNGFND1_MAX"] ?? 5) * 0.98
        guard healthy, slant >= nearest, slant < farthest, let local = telemetry.local else { return nil }
        let tilt = telemetry.state.map { cos($0.roll) * cos($0.pitch) } ?? 1
        defer { telemetry.heightSensorBlocked = heightSensor.isBlocked }
        return heightSensor.reading(slant * tilt, height: -local.z, standing: standingHeight ?? 0.12, armed: telemetry.armed, now)
    }

    private func attitude(_ m: MAV.Attitude) {
        let time = Double(m.timeBootMs) * 0.001
        if time < boot - 1 {      // it restarted: message rates are back to their defaults
            streamsAsked = -.infinity
            clock = TimeSync()
        }
        boot = time
        lastAttitude = now
        guard let t = clock.phoneTime(boot: time), let stamp = Stamp.checked(t, now), let local = telemetry.local, let at = telemetry.localTime,
              abs(t - at) < 0.5 else { return }
        // Without a datum: standing somewhere on the ground, or (app started in mid-air) above the flight controller's home.
        var position = Vec3.zero, moving = Vec3.zero
        if let datum = telemetry.datum ?? (telemetry.armed ? telemetry.home?.local ?? local : nil) {
            (position, moving) = (local + velocity * (t - at) - datum, velocity)
        }
        let state = VehicleState(time: stamp, position: position, velocity: moving, roll: Double(m.roll), pitch: Double(m.pitch), yaw: Double(m.yaw),
                                 rollRate: Double(m.rollspeed), pitchRate: Double(m.pitchspeed),
                                 heightAboveGround: ground.flatMap { now - $0.time < 0.5 ? $0.height : nil })
        guard state.position.isFinite, state.velocity.isFinite, state.roll.isFinite, state.pitch.isFinite, state.yaw.isFinite,
              state.rollRate.isFinite, state.pitchRate.isFinite else { return }
        telemetry.state = state
        onState?(state)
    }

    private func localPosition(_ m: MAV.LocalPositionNed) {
        telemetry.local = Vec3(Double(m.x), Double(m.y), Double(m.z))
        velocity = Vec3(Double(m.vx), Double(m.vy), Double(m.vz))
        telemetry.localTime = clock.phoneTime(boot: Double(m.timeBootMs) * 0.001)
        guard let p = telemetry.local, p.isFinite, !telemetry.armed, telemetry.positionSource == .satellites else { return telemetry.wander = PositionWander() }
        telemetry.wander.add(p, now)
    }

    private func text(_ m: MAV.Statustext) {
        guard m.id != 0 else { return finish(text: m.text, m.severity) }
        // A long text comes in numbered pieces; the last one is not full.
        if partialText?.id != m.id { partialText = (m.id, [:], m.severity) }
        partialText?.chunks[m.chunkSeq] = m.text
        guard m.text.utf8.count < 50, let p = partialText else { return }
        partialText = nil
        finish(text: p.chunks.sorted { $0.key < $1.key }.map(\.value).joined(), p.severity)
    }

    private func finish(text: String, _ severity: UInt8) {
        for prefix in ["PreArm: ", "Arm: "] where text.hasPrefix(prefix) {
            let reason = String(text.dropFirst(prefix.count))
            // The reasons of one check come together. What an earlier check has found may be over.
            if now - armingChecked > 1 { telemetry.armingProblems.removeAll() }
            armingChecked = now
            if !telemetry.armingProblems.contains(reason) { telemetry.armingProblems.append(reason) }
        }
        // The guard script says so at once; the estimator's own report follows later.
        if text.hasPrefix("Guard: no GPS") { telemetry.usesFlow = true }
        if text.hasPrefix("Guard: GPS in use") || text.hasPrefix("Guard: version") { telemetry.usesFlow = false }
        // Together with the value that says the same, in case one of the two gets lost.
        if text.hasPrefix("Guard: stop switch is at") { telemetry.reported(text.hasSuffix("MOTORS OFF") ? .motorsOff : .landNow, now) }
        onText?(StatusText(time: now, severity: severity, text: text))
    }

    // --------------------------------------------------------------------------------------------- sending

    public func heartbeat() {
        guard now - heartbeats.last >= 0.8 else { return }
        heartbeats = (now, heartbeats.count + 1)
        writer.sendHeartbeat()
    }

    /// Clock, message rates and repeats of unanswered requests.
    public func tick(_ time: Double) {
        now = max(now, time)
        guard telemetry.lastHeartbeat != nil else { return }
        if let request = clock.request(now) { writer.send(request) }
        // Ask at the start, after a restart, and whenever the attitude stops coming.
        if now - streamsAsked > 5, now - lastAttitude > 2 { askForStreams() }
        parameters.tick(now)
        sendCommands()
    }

    private func askForStreams() {
        streamsAsked = now
        guard !commands.contains(where: { $0.id == MAV.Cmd.setMessageInterval }) else { return }
        for (message, hz) in Self.streams { command(MAV.Cmd.setMessageInterval, [Double(message), 1e6 / hz]) { _ in } }
        command(MAV.Cmd.requestMessage, [Double(MAV.AutopilotVersion.id)]) { _ in }
    }

    /// COMMAND_LONG with up to seven parameters, repeated until answered.
    public func command(_ id: UInt16, _ parameters: [Double] = [], _ done: @escaping (CommandOutcome) -> Void) {
        let p = (parameters + Array(repeating: 0, count: 7)).map { Float($0) }
        start(id, done) { [writer, telemetry] confirmation in
            writer.send(MAV.CommandLong(param1: p[0], param2: p[1], param3: p[2], param4: p[3], param5: p[4], param6: p[5], param7: p[6],
                                        command: id, targetSystem: telemetry.system, targetComponent: MAV.Component.autopilot1,
                                        confirmation: confirmation))
        }
    }

    private func start(_ id: UInt16, _ done: @escaping (CommandOutcome) -> Void, _ send: @escaping (UInt8) -> Void) {
        commands.append(Command(id: id, send: send, done: done))
        sendCommands()
    }

    /// An acknowledgement only names the command, so commands of one kind go one after the other.
    private func sendCommands() {
        var busy: Set<UInt16> = [], failed: [Command] = []
        var i = 0
        while i < commands.count {
            let c = commands[i]
            guard busy.insert(c.id).inserted, now >= c.next else {
                i += 1
                continue
            }
            if c.tries >= Self.commandTries {
                failed.append(commands.remove(at: i))
                busy.remove(c.id)
                continue
            }
            commands[i].tries += 1
            commands[i].next = now + Self.commandRetry
            c.send(UInt8(c.tries))
            i += 1
        }
        failed.forEach { $0.done(.noAnswer) }
    }

    private func acknowledge(_ m: MAV.CommandAck) {
        // Answers to another ground station carry its address.
        guard m.targetSystem == 0 || m.targetSystem == 255 else { return }
        guard let i = commands.firstIndex(where: { $0.id == m.command && $0.tries > 0 }) else { return }
        if m.result == MAV.Result.inProgress {
            commands[i].next = now + 5
            return
        }
        let c = commands.remove(at: i)
        c.done(m.result == MAV.Result.accepted ? .accepted : .refused(m.result))
        sendCommands()
    }

    public func arm(_ done: @escaping (CommandOutcome) -> Void) {
        guard heartbeats.count >= 3, now - heartbeats.last < 1.5 else { return done(.refused(MAV.Result.temporarilyRejected)) }
        telemetry.armingProblems.removeAll()
        command(MAV.Cmd.componentArmDisarm, [1], done)
    }

    public func disarm(_ done: @escaping (CommandOutcome) -> Void) { command(MAV.Cmd.componentArmDisarm, [0], done) }

    /// The number is ArduPilot's "yes, really".
    public func stopMotorsOnGround(_ done: @escaping (CommandOutcome) -> Void) { command(MAV.Cmd.componentArmDisarm, [0, 21196], done) }

    public func takeOff(to height: Double, _ done: @escaping (CommandOutcome) -> Void) {
        command(MAV.Cmd.navTakeoff, [0, 0, 0, 0, 0, 0, height], done)
    }

    public func setMode(_ mode: FlightMode, _ done: @escaping (CommandOutcome) -> Void) {
        // The newest wish counts: forget mode changes that still wait.
        commands.removeAll { $0.id == MAV.Cmd.doSetMode }
        command(MAV.Cmd.doSetMode, [Double(MAV.ModeFlag.customModeEnabled), Double(mode.number)], done)
    }

    public func forgetRequests() {
        let moving = [MAV.Cmd.doSetMode, MAV.Cmd.navTakeoff, MAV.Cmd.doSetHome, MAV.Cmd.componentArmDisarm]
        commands.removeAll { moving.contains($0.id) }
    }

    public func setHomeHere(_ done: @escaping (CommandOutcome) -> Void) {
        guard !telemetry.armed else { return done(.refused(MAV.Result.denied)) }
        command(MAV.Cmd.doSetHome, [1], done)
    }

    public func setOrigin(_ p: GeoPoint, altitude: Double) {
        guard p.isValid, altitude.isFinite, abs(altitude) < 9000 else { return }
        writer.send(MAV.SetGpsGlobalOrigin(latitude: Int32((p.latitude * 1e7).rounded()), longitude: Int32((p.longitude * 1e7).rounded()),
                                           altitude: Int32(altitude * 1000), targetSystem: telemetry.system))
    }

    public func setHome(_ point: GeoPoint, altitude: Double, _ done: @escaping (CommandOutcome) -> Void) {
        // The flight controller takes 0, 0 for "here", which also makes it forget the path flown so far.
        guard point.isValid, altitude.isFinite else { return done(.refused(MAV.Result.denied)) }
        // COMMAND_INT: single-precision floats would lose a metre.
        start(MAV.Cmd.doSetHome, done) { [writer, telemetry] _ in
            writer.send(MAV.CommandInt(x: Int32((point.latitude * 1e7).rounded()), y: Int32((point.longitude * 1e7).rounded()), z: Float(altitude),
                                       command: MAV.Cmd.doSetHome, targetSystem: telemetry.system,
                                       targetComponent: MAV.Component.autopilot1, frame: MAV.Frame.global))
        }
    }

    public func runArmingChecks() { command(MAV.Cmd.runPrearmChecks) { _ in } }

    public func reboot(_ done: @escaping (CommandOutcome) -> Void) { command(MAV.Cmd.preflightRebootShutdown, [1], done) }

    /// Turns one motor slowly. Propellers off. 1...4 = clockwise from the front right.
    public func testMotor(_ number: Int, throttlePercent: Double = 8, seconds: Double = 2, _ done: @escaping (CommandOutcome) -> Void) {
        guard !telemetry.armed, (1...4).contains(number) else { return done(.refused(MAV.Result.denied)) }
        // As a pulse length (type 1): given in percent, ArduPilot would ask for the calibration of a remote control.
        command(MAV.Cmd.doMotorTest, [Double(number), 1, 1000 + 10 * throttlePercent.clamped(0, 20), seconds.clamped(0, 5), 1, 0], done)
    }

    public func fly(velocity v: Vec3, yawRate: Double) {
        guard v.isFinite, yawRate.isFinite else { return }
        let v = speedLimit.clamp(v), yawRate = yawRate.clamped(-2, 2), m = MAV.PositionTargetMask.self
        let mask = m.xIgnore | m.yIgnore | m.zIgnore | m.axIgnore | m.ayIgnore | m.azIgnore | m.yawIgnore
        writer.send(MAV.SetPositionTargetLocalNed(timeBootMs: UInt32(truncatingIfNeeded: Int64(max(now, 0) * 1000)),
                                                  vx: Float(v.x), vy: Float(v.y), vz: Float(v.z), yawRate: Float(yawRate), typeMask: mask,
                                                  targetSystem: telemetry.system, targetComponent: MAV.Component.autopilot1,
                                                  coordinateFrame: MAV.Frame.localNed), .velocity)
    }

    public func tiltCamera(to elevation: Double) {
        guard elevation.isFinite else { return }
        // Yaw 0 and no rates: the servo mount has no yaw, and "not a number" there would mean "keep the old target".
        // DO_MOUNT_CONTROL would also steer the whole vehicle's heading, because the mount cannot pan.
        writer.send(MAV.GimbalManagerSetPitchyaw(pitch: Float(elevation), yaw: 0, pitchRate: .nan, yawRate: .nan,
                                                 targetSystem: telemetry.system, targetComponent: MAV.Component.autopilot1), .cradle)
    }

    public func setDatum(_ local: Vec3?) { telemetry.datum = local }
}
