import Foundation

/// The flight logic: decides what happens from the first connection to the landing, feeds the autonomy core, passes its
/// commands on, and looks after everything that can go wrong. Whatever happens in the air ends in one of three things:
/// holding still, coming back, or the flight controller's own return or landing.
///
/// It has no threads and no clock. Call everything from one queue, and `tick` 20 times a second. The rules P1 to P15 that
/// appear in comments are those of ardupilot/README.md, "Rules the app follows".
///
/// This file: connection, checks, start and landing. DirectorFlight.swift: commands and failsafes in the air.
public final class Director {
    let autopilot: Autopilot
    let camera: CameraControl
    private let checker: SettingsChecker
    private let announcer: Announcer
    public let log: FlightLog
    private let clock: () -> Double
    var now: Double { clock() }

    // Chosen by the owner
    public private(set) var settings: FlightSettings
    public var plans: [FlightPlan] = []
    public internal(set) var mission = Mission.shot(ShotRequest(.follow))
    public private(set) var remoteIDConfirmed = false
    /// The simulator lacks some parts whose settings a real flight controller needs.
    public var simulated = false
    /// False only in simulator sessions that measure how the drone films in more wind than it is rated for.
    public var heedsWindRating = true

    // Where we are
    public private(set) var state = FlightState.disconnected
    /// When the present state began.
    private(set) var since = -Double.infinity
    public private(set) var gates: [Gate] = []
    /// What to name first when it cannot start: what somebody has to do, before what only takes time.
    var missing: Gate? { gates.first { $0.state == .blocked } ?? gates.first(where: \.stopsFlight) }
    private var gatesAt = -Double.infinity
    /// False: let the flight controller notice that nobody is in command any more.
    public internal(set) var sendsHeartbeats = true
    /// The app plays dead, and the flight controller has not noticed it yet.
    var silentSince: Double?
    /// The last sentences, newest at the end.
    public private(set) var spoken: [(at: Double, text: String)] = []

    // The core and what goes into it
    let core: Autonomy
    var limits: CoreConfiguration
    public private(set) var feed = ObstacleFeed()
    private var picker = SubjectPicker()
    public private(set) var command = CoreCommand()
    var lastFrame = -Double.infinity, lastAttitude = -Double.infinity
    /// Angle of the camera above the horizon: measured by the phone, and asked for.
    var elevation = 0.0
    private(set) var wantedElevation = 0.0
    private var cradle = CradleCheck()
    /// The cradle's servo was overloaded: for a while the camera is sent this much beside the wanted angle.
    private var backOff = (until: -Double.infinity, angle: 0.0)
    private var stalls: [Double] = []
    public private(set) var phone = PhoneStatus()
    public private(set) var sensors: SensorHealth?
    /// The drone that the link board has been set up for.
    private var boardDrone: Drone?
    public private(set) var gauge: BatteryGauge
    public private(set) var wind = WindGauge()
    public private(set) var swing = SwingGauge()
    /// Part of the wind rating that the pack can still deliver.
    private(set) var windShare = 1.0
    private var parameters: ParameterGuard.Result?
    private var checkDue = 0.0, checking = false, askedForChecks = -Double.infinity, originSent = -Double.infinity

    // The stop switch
    /// It has been used in this flight. From then on the app does nothing that moves the drone until the motors are off (P14).
    public private(set) var stopped: StopSwitch?
    /// The owner has tried it since the drone was switched on: once on, and back again.
    public private(set) var stopSwitchTried = false
    private var stopSwitchIsOn = false, stopSwitchLost = false
    /// The last report of its use that has been dealt with.
    private var stopSwitchSeen: Double?

    // The start
    private struct Start {
        var countdownEnds, givesUp, hintAt: Double
        var goodSince: Double?
    }
    private struct Arming {
        var homeAsked, acceptedAt, refusedAt, climbedAt: Double?
        var reason = ""
        var takeOffSent = false
    }
    private var start: Start?
    private var arming = Arming()
    /// Take-off point and the flight controller's numbers for it.
    public private(set) var takeOffPlace: HomePosition?
    public private(set) var airborneAt: Double?
    private var alarm: (text: String, at: Double)?
    private var question: (until: Double, yes: () -> Void)?
    private var timers: [(at: Double, tag: String, run: () -> Void)] = []

    // In the air
    public internal(set) var shot = ShotRequest(.follow)
    public internal(set) var plan: FlightPlan?
    var planStep: Int?
    var nextPlanPhoto = Double.infinity
    var moveEnds: Double?
    /// What "carry on" goes back to.
    var interrupted: FlightState.Activity?
    /// What the drone was doing when it turned back.
    var beforeReturn: FlightState.Activity?
    public internal(set) var returning: (cause: Cause, land: Bool, arrived: Bool)?
    public private(set) var landingCause = Cause.asked
    var panorama: Panorama?
    var homeMover: HomeMover
    var wayBack: WayBack
    var watches = Stopwatches()
    /// Reasons that the owner has overruled with "stop", and until when.
    var overruled: [Cause: Double] = [:]
    var saidAt: [String: Double] = [:]
    var gaps: [Double] = []
    var closest = Double.infinity
    /// The flight controller cannot remember a longer way back.
    var pathIsFull = false
    /// When the satellites were last too few, and the ceiling above the take-off point that follows from it.
    var weakSatellitesAt = -Double.infinity
    var lowCeiling: Double?
    /// Flight modes that were asked for and not yet confirmed; the first one is on its way.
    private var wishes: [FlightMode] = []
    /// Since when the app is in command.
    private var steeringSince = -Double.infinity
    public private(set) var isFilming = false
    private var logged = -Double.infinity

    /// Fails only if the app was built with a core that does not fit. `core`: only for tests.
    public init?(autopilot: Autopilot, checker: SettingsChecker, camera: CameraControl, announcer: Announcer, settings: FlightSettings,
                 log: FlightLog = FlightLog(), core: Autonomy? = nil, clock: @escaping () -> Double) {
        let limits = settings.configuration(ObstacleFeed())
        guard let core = core ?? DragonCore(limits) else { return nil }
        (self.autopilot, self.checker, self.camera, self.announcer) = (autopilot, checker, camera, announcer)
        (self.settings, self.log, self.clock, self.core, self.limits) = (settings, log, clock, core, limits)
        gauge = BatteryGauge(settings.inFlight, settings.drone, settings.battery)
        homeMover = HomeMover(settings.drone)
        wayBack = WayBack(settings.parameters())
        autopilot.speedLimit = settings.speedLimit
    }

    // ---------------------------------------------------------------------------------------------- basics

    func enter(_ new: FlightState) {
        guard new != state else { return }
        log.write("state", now, ["from": .text(state.name), "to": .text(new.name)])
        (state, since) = (new, now)
    }

    func say(_ text: String, urgent: Bool = false) {
        log.write("say", now, ["text": .text(text)])
        spoken.append((now, text))
        if spoken.count > 50 { spoken.removeFirst() }
        announcer.say(text, urgent: urgent)
    }

    func after(_ seconds: Double, _ tag: String, _ run: @escaping () -> Void) { timers.append((now + seconds, tag, run)) }
    func cancelTimers(_ tag: String) { timers.removeAll { $0.tag == tag } }

    /// Asks before doing something; "Dragon, yes" within ten seconds does it.
    func ask(_ text: String, _ yes: @escaping () -> Void) {
        question = (now + 10, yes)
        say(text)
    }

    /// True if there was a question to answer.
    func answer(_ yes: Bool) -> Bool {
        guard let q = question, now <= q.until else { return false }
        question = nil
        if yes { q.yes() } else { say("All right, no.") }
        return true
    }

    /// A distance in the owner's unit, for speech.
    func length(_ metres: Double) -> String {
        if settings.feet { return "\(Int((metres / 0.3048).rounded())) feet" }
        let x = metres < 9.5 ? (metres * 2).rounded() / 2 : metres.rounded()
        return x == x.rounded() ? "\(Int(x)) metre\(x == 1 ? "" : "s")" : String(format: "%.1f metres", x)
    }

    // -------------------------------------------------------------------------------------- owner's choices

    /// New settings count at once, but only on the ground.
    public func change(_ new: FlightSettings) {
        guard new != settings, mayChange else { return }
        let old = settings
        settings = new
        configureCore()
        autopilot.speedLimit = new.speedLimit
        if new.drone != old.drone { remoteIDConfirmed = false }
        if !new.firstFlights, mission == .hop { mission = .shot(ShotRequest(.follow)) }
        if new.inFlight != old.inFlight { gauge = BatteryGauge(new.inFlight, new.drone, new.battery) }
        if (new.drone, new.battery, new.firstFlights) != (old.drone, old.battery, old.firstFlights) { recheck() }
        if new.obstacles == .careful, old.obstacles != .careful, let v = limits.carefulSpeed() {
            say("Careful mode. I fly no faster than I can see: at most \(speed(v)) here. I see what is level with me, not what is above or below.")
        }
    }

    private var mayChange: Bool { !state.isInAir && state != .arming }

    /// Read the flight controller's settings again, for example after the set-up.
    public func recheck() {
        parameters = nil
        if state == .starting { cancelStart() }
        if [.preflight, .ready, .landed].contains(state) { enter(.checking) }
    }

    public func confirmRemoteID(_ on: Bool) { remoteIDConfirmed = on }

    /// What to fly after take-off.
    public func choose(_ m: Mission) { if mayChange { mission = m } }

    func configureCore() {
        limits = settings.configuration(feed)
        if let low = lowCeiling {
            limits.ceiling = min(limits.ceiling, low)
            limits.maxHeight = min(limits.maxHeight, settings.drone.flowHeight)
        }
        core.configure(limits)
    }

    // --------------------------------------------------------------------------------------------- inputs

    /// The link to the flight controller is there, for the first time or again.
    public func connected() {
        log.write("link", now, ["on": true])
        cradle = CradleCheck()
        if state == .disconnected { enter(.connecting) }
        // Positions go on counting from the take-off point.
        if state.isInAir, let place = takeOffPlace { autopilot.setDatum(place.local) }
    }

    public func disconnected() {
        log.write("link", now, ["on": false])
        if state.isInAir {
            // The flight controller misses the heartbeats, too, and does what it has to.
            letGo("I have lost the connection to the flight controller. \(alone)")
        } else if state != .disconnected {
            stopFilming()
            (parameters, start, gates, question, sensors, boardDrone) = (nil, nil, [], nil, nil, nil)
            (stopSwitchTried, stopSwitchIsOn) = (false, false)
            cancelTimers("start")
            enter(.disconnected)
        }
    }

    public func vehicle(_ s: VehicleState) {
        core.vehicle(s, armed: autopilot.telemetry.armed, guided: state.isSteering && autopilot.telemetry.mode == .guided)
        if state.isInAir {
            wind.update(s, gauge.pack)
            wayBack.passes(s.position)
        }
        swing.update(s, hovers: (state == .takingOff && airborneAt != nil || state == .flying(.hold)) && s.velocity.length < 0.7)
    }

    public func text(_ t: StatusText) {
        log.write("autopilot", now, ["severity": .number(Double(t.severity)), "text": .text(t.text)])
        if t.severity <= 4 { alarm = (t.text, now) }
        if ["SmartRTL Low on space", "SmartRTL deactivated"].contains(where: t.text.hasPrefix) { pathIsFull = true }
    }

    /// What the flight controller complained about in the last ten seconds.
    var recentAlarm: String? { alarm.flatMap { now - $0.at < 10 ? $0.text : nil } }

    public func sensorLayout(_ mounts: [SensorMount], _ lidar: LidarMount?) {
        guard mounts != feed.mounts || lidar != feed.lidar else { return }
        feed.configure(mounts, lidar)
        if !state.isInAir { configureCore() }
    }

    /// The link board says what it is and what is connected to it.
    public func board(_ info: LinkInfo) {
        boardDrone = Drone(rawValue: info.airframe.rawValue)
        sensorLayout(info.sensors, info.lidar)
    }

    public func sensorHealth(_ s: SensorHealth) {
        if let old = sensors, s.cradleOverloads > old.cradleOverloads { cradleStalled() }
        sensors = s
    }

    /// Something blocks the cradle: go back a little from where it was sent, towards where it is.
    private func cradleStalled() {
        let short = elevation - wantedElevation, back = abs(short) > radians(1) ? short : -wantedElevation
        backOff = (now + 3, back < 0 ? radians(-5) : radians(5))
        stalls = stalls.filter { now - $0 < 60 } + [now]
        log.write("cradle", now, ["stalled": .number(degrees(wantedElevation)), "at": .number(degrees(elevation))])
        if stalls.count >= 3 {
            stalls = []
            say("Something blocks the camera's cradle. Look at it after the landing.")
        }
    }

    public func ranges(_ grid: RangeGrid) { feed.ring(grid, now).map(pass) }
    public func scan(_ scan: LinkScan) { feed.scan(scan, now).forEach(pass) }

    public func depth(_ depth: [Float], columns: Int, rows: Int, _ geometry: CameraGeometry, _ mounting: Mounting, time: Double) {
        feed.depth(depth, columns: columns, rows: rows, geometry, mounting, time: time, now).map(pass)
    }

    /// Only in flight: on the ground the sensors see the owner's hands, and the core would remember them.
    private func pass(_ r: ObstacleFeed.Report) {
        if state.isInAir || arming.takeOffSent { core.obstacles(r.time, r.source, r.frame, r.points) }
    }

    public func phone(_ p: PhoneStatus) {
        let old = phone
        phone = p
        if p.mounting != old.mounting { cradle = CradleCheck() }
        if p.hasDepth != old.hasDepth, !state.isInAir { feed.expect(.depth, p.hasDepth) }
        let dim = feed.dim
        feed.light(p.light)
        // In daylight the laser sensors see less far, also when the sun comes out during the flight.
        if feed.dim != dim || (p.hasDepth != old.hasDepth && !state.isInAir) { configureCore() }
    }

    public func attitude(_ a: CameraAttitude) {
        (lastAttitude, elevation) = (now, a.elevation)
        core.camera(a)
        if state == .checking || state == .preflight { cradle.update(a.elevation, now) }
    }

    /// Every picture that was looked at, also those without anybody. `raisedArms`: which of the people holds up both arms,
    /// looked for only while nobody is chosen. Returns which one is the person to film.
    @discardableResult
    public func frame(_ time: Double, _ people: [Detection], raisedArms: Int? = nil) -> Int? {
        lastFrame = now
        if !isLocked, [.preflight, .ready, .starting].contains(state) {
            // Raised arms always count; being the only one in the picture only after "Start".
            if let c = picker.update(people, raisedArms: raisedArms, now), c.raisedArms || state == .starting, core.lock(time, people, c.index) {
                say("I see you.")
                if c.raisedArms, state == .ready { begin(.gesture) }
                return c.index
            }
        }
        return core.frame(time, people)
    }

    /// The person to film was tapped, in a picture that may be a moment old.
    @discardableResult
    public func select(_ index: Int, _ time: Double, _ people: [Detection]) -> Bool {
        guard people.indices.contains(index), core.lock(time, people, index) else { return false }
        log.write("select", now)
        return true
    }

    public func release() {
        guard mayChange else { return }
        core.release()
        picker = SubjectPicker()
    }

    public var subject: SubjectTrack { core.subject }
    public var isLocked: Bool { core.subject.status != .idle }

    /// Horizontal distance from the drone to the person, m; nil = no idea.
    public var distance: Double? {
        guard isLocked, let s = autopilot.telemetry.state else { return nil }
        return (core.subject.position - s.position).horizontal
    }

    /// Nobody may be nearer than this, m.
    public var keepOut: Double { limits.minDistance }

    /// Height of the drone above the person's feet, m.
    public var heightAbovePerson: Double? {
        guard isLocked, let s = autopilot.telemetry.state else { return nil }
        return core.subject.position.z - s.position.z
    }

    /// What the present shot is after: where the person's middle should be in the levelled picture (tangent coordinates) and
    /// how far away, m. For measuring how well it does.
    public var aim: (x: Double, y: Double, distance: Double?) {
        var request = shot
        if state == .flying(.plan), let step = planStep, case let .shot(r)? = plan?.steps[safe: step]?.action { request = r }
        let s = request.shot(settings.drone, limits)
        return (s.frameX, s.frameY, s.distanceRate == 0 && !s.holdPosition ? s.distance : nil)
    }

    // ----------------------------------------------------------------------------------------------- loop

    public func tick() {
        let now = now, t = autopilot.telemetry
        while let i = timers.firstIndex(where: { $0.at <= now }) { timers.remove(at: i).run() }
        gauge.update(t, now)
        command = core.step(now)
        heedStopSwitch(t, now)
        advance(t, now)
        // Any of these may change the state.
        if state.isSteering { react(to: command, now) }
        if state.isSteering { lookAfter(t, now) }
        if state.isSteering, settings.movesHome { moveHome(t, now) }
        if state.isSteering { steer(now) } else if silentSince == nil { lookAtPerson() }
        if now - logged >= 0.2, state.isInAir { record(t, now) }
        // P1: only a finished round makes the phone's sign of life.
        if sendsHeartbeats { autopilot.heartbeat() }
    }

    private func advance(_ t: Telemetry, _ now: Double) {
        if now - gatesAt >= 0.25, !state.isInAir, state != .disconnected { refreshGates(t, now) }
        switch state {
        case .disconnected, .fault: break
        case .connecting:
            guard t.lastHeartbeat != nil, t.voltage != nil || now - since > 8 else { return }
            if t.armed { adopt(t) } else { enter(.checking) }
        case .checking:
            if t.armed { return adopt(t) }
            checkParameters(now)
            switch parameters {
            case .ok, .wrong:
                log.write("settings", now, ["result": .text(parameters.map { "\($0)" } ?? "")])
                enter(.preflight)
            case .unreadable, nil: break
            }
        case .preflight:
            if missing == nil {
                enter(.ready)
                say("\(settings.drone.name) is ready.")
            }
        case .ready:
            if let bad = missing {
                enter(.preflight)
                say("Not ready any more. \(bad.text)")
            }
        case .starting: advanceStart(now)
        case .arming: advanceArming(t, now)
        case .takingOff: advanceTakeOff(t, now)
        case .flying: advanceFlight(t, now)
        case .landing: advanceLanding(t, now)
        // The check also takes back what a flight with a moving return point has changed.
        case .landed: if now - since > 5, !t.armed { recheck() }
        }
    }

    /// The stop switch works past the phone: the flight controller lands or stops its motors by itself.
    private func heedStopSwitch(_ t: Telemetry, _ now: Double) {
        let reported = t.stopSwitchNow(now), used = t.stopSwitchUsed != nil && t.stopSwitchUsed != stopSwitchSeen
        let what = t.stopSwitch == .motorsOff ? StopSwitch.motorsOff : .landNow
        stopSwitchSeen = t.stopSwitchUsed
        switch state {
        case .disconnected, .connecting, .fault: return
        default: break
        }
        if state.isInAir || arming.takeOffSent {
            if used { stop(by: what) }
            guard stopped == nil else { return }
            // Without a word from its handset nothing changes for the drone, and only the app can tell.
            if reported == .notHeard || reported == .notSetUp {
                stopSwitchLost = true
                rarely("stopSwitch", "The stop switch is not heard any more. It could not stop me now.", every: 60)
            } else if reported == .ready, stopSwitchLost {
                stopSwitchLost = false
                say("The stop switch is heard again.")
            }
        } else if used {
            if state == .arming { return abortTakeOff("Somebody has used the stop switch. I am not taking off.") }
            // While the app is ready or counts, the checklist says so.
            if !stopSwitchIsOn, [.checking, .preflight, .landed].contains(state) { say(Preflight.stops(what)) }
            stopSwitchIsOn = true
        } else if stopSwitchIsOn, reported == .ready {
            (stopSwitchIsOn, stopSwitchTried, gatesAt) = (false, true, -.infinity)
            say("Good. The stop switch works.")
        }
    }

    /// P14: somebody has a reason to take the drone out of the app's hands. No velocity, no mode and no return any more, also when the
    /// switch has gone back or nobody says anything for a long time.
    private func stop(by what: StopSwitch) {
        let first = stopped == nil
        stopped = what
        guard first else { return }
        log.write("stopSwitch", now, ["at": .text("\(what)")])
        autopilot.forgetRequests()
        endSilence()
        cancelTimers("photo")
        (wishes, panorama, question, returning, stopSwitchIsOn) = ([], nil, nil, nil, true)
        enter(.flying(.autopilot))
        say(what == .motorsOff ? "Somebody has switched off the motors with the stop switch."
            : "Somebody has used the stop switch. I land where I am, and take no more orders until the motors are off.", urgent: true)
    }

    private func checkParameters(_ now: Double) {
        guard !checking, now >= checkDue else { return }
        checking = true
        checker.check(settings.parameters(simulated: simulated), mayWrite: !autopilot.telemetry.armed) { [weak self] result in
            guard let self else { return }
            (self.checking, self.parameters, self.checkDue, self.gatesAt) = (false, result, self.now + 3, -.infinity)
        }
    }

    private func refreshGates(_ t: Telemetry, _ now: Double) {
        gatesAt = now
        // The flight controller repeats its complaints only every half minute.
        if !t.prearmOK, [.preflight, .checking].contains(state), now - askedForChecks > 3 {
            askedForChecks = now
            autopilot.runArmingChecks()
        }
        // P8: without satellites it has to be told where on the map it is.
        if settings.withoutSatellites, t.home == nil, t.gpsFix < 3, let place = phone.place, now - originSent > 5 {
            originSent = now
            autopilot.setOrigin(place, altitude: phone.altitude)
        }
        gates = Preflight(settings: settings, telemetry: t, silent: t.age(now) > 3, gauge: gauge, needed: neededCharge, parameters: parameters,
                          guardAlive: t.guardIsAlive(now), stopSwitch: t.stopSwitchNow(now), stopSwitchTried: stopSwitchTried, boardDrone: boardDrone,
                          sensors: sensors, ringAlive: hears(.ring, now), scannerAlive: hears(.scan, now), carefulSpeed: limits.carefulSpeed(),
                          overhead: overhead, phone: phone, remoteIDConfirmed: remoteIDConfirmed, cradle: cradle.result,
                          person: mission == .hop ? .notNeeded : person).gates()
    }

    /// P13: heard in the last half second; nil = this drone has none.
    private func hears(_ source: ObstacleSource, _ now: Double) -> Bool? { feed.expected.contains(source) ? feed.age(source, now) <= 0.5 : nil }

    /// Height that the flight controller climbs to by itself at the start, m.
    private var climb: Double { mission == .hop ? Rules.hopHeight : settings.drone == .small ? 2.5 : 5 }
    /// P6: neither the take-off nor the flight controller's own ways look out for obstacles.
    private var overhead: ObstacleFeed.Overhead { feed.overhead(climb + 1.5, now) }

    /// What the flight controller asks for, or what the plan takes: its share of the filming time on top of the reserve.
    private var neededCharge: Double {
        guard case let .plan(p) = mission else { return gauge.leastCharge }
        let reserve = gauge.lowMAh / gauge.capacity
        let share = p.duration(settings.drone) / 60 / (gauge.fullMinutes.still * FlightPlan.usableShare)
        // A full pack rarely reads as exactly 100 percent.
        return max(gauge.leastCharge, min(reserve + (1 - reserve) * share, 0.92))
    }

    private var person: Preflight.PersonCheck {
        let status = core.subject.status
        guard status != .idle else { return .nobody }
        guard status == .tracking || status == .coasting, let d = distance else { return .notSeen }
        if d < limits.closestStation { return .tooClose(d, needed: limits.closestStation) }
        return d > 0.9 * limits.maxDistance ? .tooFar(d, most: 0.9 * limits.maxDistance) : .good(d)
    }

    /// While the app does not steer, the camera looks at the person, or at first where one would stand. For a landing the
    /// phone hangs level (P7), so that nothing sticks out towards the ground.
    private func lookAtPerson() {
        switch state {
        case .disconnected, .connecting, .fault: return
        case .checking, .preflight: if cradle.result != .works { return tilt(to: cradle.angle) }
        case .landing: return tilt(to: 0)
        case .flying(.autopilot):
            let s = autopilot.telemetry.state
            if autopilot.telemetry.mode == .land || s?.heightAboveGround ?? s?.height ?? 0 < 4 { return tilt(to: 0) }
        default: break
        }
        if [.tracking, .coasting].contains(core.subject.status) {
            tilt(to: command.cameraElevation)
        } else if !state.isInAir || state == .takingOff {
            tilt(to: atan2(0.75, 1.3 * limits.closestStation))
        }
    }

    func tilt(to elevation: Double) {
        wantedElevation = elevation + (now < backOff.until ? backOff.angle : 0)
        autopilot.tiltCamera(to: wantedElevation)
    }

    // ------------------------------------------------------------------------------------------- take-off

    /// From the "Start" button. By voice, `command(.takeOff)` asks back first.
    public func begin(_ source: CommandSource = .screen) {
        guard state == .ready else { return say(missing?.text ?? "I am not ready.") }
        if case let .plan(p) = mission, let problem = problems(p).first(where: \.blocks) {
            return say("I cannot fly this plan. \(problem.text)")
        }
        // Whoever speaks or waves stands in the picture already. Before the first hop everybody goes away; who speaks may be far away already.
        let hops = mission == .hop, speaks = source == .voice || source == .language
        let delay = hops ? (speaks ? Rules.hopDelay / 3 : Rules.hopDelay) : source == .screen ? settings.startDelay.clamped(3, 60) : 3
        start = Start(countdownEnds: now + delay, givesUp: now + delay + 60, hintAt: now + delay + 1.5)
        enter(.starting)
        say(hops ? "Starting in \(Int(delay)) seconds. Go \(length(30)) away from me."
            : source == .screen ? "Starting in \(Int(delay)) seconds. Walk into the picture and face me." : "Starting. Stay where you are.")
        for n in [3, 2, 1] where Double(n) < delay { after(delay - Double(n), "start") { [weak self] in self?.say("\(n)") } }
    }

    /// Seconds left of the countdown.
    public var countdown: Int? { start.map { max(Int(($0.countdownEnds - now).rounded(.up)), 0) } }

    public func cancelStart(_ text: String = "Cancelled.") {
        guard state == .starting else { return }
        start = nil
        cancelTimers("start")
        enter(.preflight)
        say(text)
    }

    func problems(_ p: FlightPlan) -> [PlanProblem] {
        p.problems(settings, limits: limits, takeOff: (takeOffPlace ?? autopilot.telemetry.home)?.point)
    }

    private func advanceStart(_ now: Double) {
        guard var s = start else { return enter(.preflight) }
        if let bad = missing { return cancelStart("I am not starting. \(bad.text)") }
        guard now >= s.countdownEnds else { return }
        if mission == .hop { return arm() }
        if case .good = person { s.goodSince = s.goodSince ?? now } else { s.goodSince = nil }
        start = s
        if let good = s.goodSince { return now - good >= 1 ? arm() : () }
        if now > s.givesUp { return cancelStart("I could not find you. Press Start again when you are ready.") }
        guard now >= s.hintAt else { return }
        start?.hintAt = now + 6
        switch person {
        case .nobody: say("I do not see you. Stand alone in front of the camera, or raise both arms.")
        case .notSeen: say("I do not see you. Stand in front of the camera.")
        case let .tooClose(d, need): say("You are \(length(d)) away. Step back to \(length(need.rounded(.up))).")
        case let .tooFar(d, most): say("You are \(length(d)) away. Come closer than \(length(most)).")
        case .good, .notNeeded: break
        }
    }

    private func arm() {
        start = nil
        arming = Arming()
        takeOffPlace = nil
        autopilot.setDatum(nil)
        enter(.arming)
        say("Taking off.")
        typealias Step = (what: (@escaping (CommandOutcome) -> Void) -> Void, refusal: String)
        let steps: [Step] = [
            // P10, P15: how it returns by itself, its fence and its battery level for this flight.
            ({ [checker, settings] done in
                checker.use(settings.flightValues, otherwise: settings.parameters()) { done($0 ? .accepted : .noAnswer) }
            }, "It does not take the settings for this flight."),
            ({ [autopilot] in autopilot.setMode(.guided, $0) }, "It does not accept commands from the phone."),
            // P9: after an earlier flight its return point may still be somewhere else.
            ({ [weak self] done in
                self?.arming.homeAsked = self?.now
                self?.autopilot.setHomeHere(done)
            }, "It does not accept this place as its take-off point."),
            ({ [autopilot] in autopilot.arm($0) }, ""),
        ]
        go(steps[...], since)
    }

    /// One step after the other, as long as this start is still going on.
    private func go(_ steps: ArraySlice<(what: (@escaping (CommandOutcome) -> Void) -> Void, refusal: String)>, _ began: Double) {
        guard let step = steps.first else { return arming.acceptedAt = now }
        step.what { [weak self] r in
            guard let self, self.state == .arming, self.since == began else { return }
            if r == .accepted { self.go(steps.dropFirst(), began) } else { (self.arming.refusedAt, self.arming.reason) = (self.now, step.refusal) }
        }
    }

    private func advanceArming(_ t: Telemetry, _ now: Double) {
        if let at = arming.refusedAt {
            // The reason arrives as a text of its own, a moment before or after the refusal.
            guard now - at > 0.5 else { return }
            let reason = t.armingProblems.last.map { Preflight.plain($0).text } ?? arming.reason
            return abortTakeOff("I cannot start. \(reason)")
        }
        if now - since > 15 { return abortTakeOff("The flight controller did not start the motors in time.") }
        guard let at = arming.acceptedAt, t.armed, !arming.takeOffSent, let local = t.local, let place = t.home else { return }
        // Positions count from the home point: it has to be the new one, and it has to be here.
        guard place.time > arming.homeAsked ?? at, (place.local - local).horizontal < 3, abs(place.local.z - local.z) < 2 else {
            return now - at < 2.5 ? () : abortTakeOff("The take-off point does not match my position. Wait for better reception and try again.")
        }
        if let d = overhead.distance { return abortTakeOff("Something is \(length(d)) above me. I am not taking off.") }
        takeOffPlace = place
        autopilot.setDatum(place.local)
        arming.takeOffSent = true
        // From now on the core expects every one of these sensors to report.
        feed.opening(now).forEach(pass)
        autopilot.takeOff(to: climb) { [weak self] r in
            guard let self, self.state == .arming else { return }
            guard r == .accepted else { return self.abortTakeOff("The flight controller refused to take off.") }
            (self.wind, self.windShare, self.watches) = (WindGauge(), 1, Stopwatches())
            self.wayBack = WayBack(self.settings.parameters())
            self.enter(.takingOff)
        }
    }

    func abortTakeOff(_ text: String) {
        autopilot.forgetRequests()      // or an unanswered one for the motors would be repeated
        autopilot.disarm { _ in }
        autopilot.setDatum(nil)
        arming = Arming()
        enter(.preflight)
        say(text, urgent: true)
        putSettingsBack()
    }

    /// Between the flights the flight controller holds what its files say. If that fails, the next check does it.
    private func putSettingsBack() {
        let files = settings.parameters(), names = settings.flightValues.keys
        checker.use(Dictionary(uniqueKeysWithValues: names.compactMap { n in files[n].map { (n, $0) } }), otherwise: files) { _ in }
    }

    private func advanceTakeOff(_ t: Telemetry, _ now: Double) {
        if !t.armed { return landed("The motors have stopped.") }
        if tookOver(t) { return }
        let height = t.state?.height ?? 0
        if height > 0.5 { gauge.testPack(t, now) }
        // The sensors look farther up from here than from the ground.
        let ceiling = feed.overhead(Rules.ceiling, now).distance
        if watches.time(.ceiling, ceiling != nil, now) > 0.15 {
            return land("Something is \(length(ceiling ?? 0)) above me. I am landing.", .sensors)
        }
        // The first hop: the flight controller holds the drone where the climb has ended, and the app sends nothing but its sign of life.
        if mission == .hop {
            if t.state?.position.horizontal ?? 0 > Rules.hopDrift {
                return land("I cannot hold my place. The wind may be too strong, or I am not steady enough. Landing.", .position)
            }
            if let up = airborneAt { return now - up < Rules.hopTime ? () : endHop() }
        }
        // P6: any velocity command would end the climb early, so nothing is sent until the flight controller calls it complete.
        if t.landed == MAV.LandedState.inAir, now - since > 1, height > 0.8 * climb {
            arming.climbedAt = arming.climbedAt ?? now
            // The pack is judged while the drone still hovers over the place where it started.
            if gauge.resistance != nil || now - (arming.climbedAt ?? now) > 5 { return judgePack() }
        }
        guard now - since > 25 else { return }
        if t.isOnGround || height < 0.4 {
            abortTakeOff("I could not lift off. I have stopped the motors.")
        } else {
            land("The take-off takes too long. I am landing.", .link)
        }
    }

    private func judgePack() {
        if let r = gauge.resistance {
            log.write("pack", now, ["resistance": .number(r), "nominal": .number(gauge.pack.resistance)])
            if r > gauge.pack.badResistance {
                return land("The battery pack is cold or worn out: its voltage drops too far. I am landing. Warm it up or use another one.", .pack)
            }
            if r > gauge.pack.weakResistance {
                windShare = 0.5
                say("The battery pack is weak: cold, or worn. I accept only half the usual wind.")
            }
        }
        airborneAt = now
        if mission == .hop { return }
        homeMover = HomeMover(settings.drone)
        (returning, interrupted, panorama, overruled, saidAt, gaps, stopSwitchLost) = (nil, nil, nil, [:], [:], [], false)
        inCommand()
        if settings.filmsAtOnce { startFilming() }
        switch mission {
        case let .shot(r): fly(r)
        case let .plan(p): fly(p)
        case .hop: break
        }
    }

    /// The flight controller follows the app from now on.
    private func inCommand() {
        steeringSince = now
        endSilence()
        wishes = []
    }

    /// The app was connected to a drone that is flying already.
    private func adopt(_ t: Telemetry) {
        guard let place = t.home else { return }
        takeOffPlace = place
        autopilot.setDatum(place.local)
        airborneAt = airborneAt ?? now
        wayBack = WayBack(settings.parameters())        // what it has flown before, only the flight controller knows
        // The app may have started a moment ago, and its camera is still on its way.
        (lastFrame, lastAttitude) = (max(lastFrame, now + Rules.cameraStart), max(lastAttitude, now + Rules.cameraStart))
        if t.mode == .guided {
            inCommand()
            hold("I am connected again and hold the position.")
        } else {
            enter(.flying(.autopilot))
            say("I am connected again. The flight controller is \(doing(t.mode)) by itself.", urgent: true)
        }
    }

    // -------------------------------------------------------------------------------------------- landing

    /// Straight to the flight controller's own landing.
    func land(_ text: String, _ cause: Cause) {
        guard state.isInAir, state != .landing else { return }
        panorama = nil
        cancelTimers("photo")
        landingCause = cause
        enter(.landing)
        say(text, urgent: true)
        tilt(to: 0)
        request([.land])
    }

    /// Give the command to the flight controller's own return. In the end it lands by itself.
    func handOver(_ text: String) {
        guard state.isInAir, state != .flying(.autopilot) else { return }
        panorama = nil
        enter(.flying(.autopilot))
        say(text, urgent: true)
        returnByItself()
    }

    func returnByItself() {
        switch settings.profile {
        case .retrace: request([.smartReturn, .returnToLaunch, .land])
        case .open: request([.returnToLaunch, .land])
        case .land: request([.land])
        }
    }

    /// Stop steering without asking for anything.
    func letGo(_ text: String) {
        guard state.isInAir, state != .flying(.autopilot) else { return }
        panorama = nil
        wishes = []
        enter(.flying(.autopilot))
        say(text, urgent: true)
    }

    /// Asks for flight modes until one is accepted. If none is, silence makes the flight controller return by itself.
    private func request(_ modes: [FlightMode]) {
        guard stopped == nil else { return }
        wishes = modes
        guard let mode = modes.first else {
            sendsHeartbeats = false
            return say("The flight controller does not obey. I am going silent now. \(alone)", urgent: true)
        }
        autopilot.setMode(mode) { [weak self] r in
            guard let self, self.wishes == modes, self.state.isInAir else { return }
            if r == .accepted { self.wishes = [] } else { self.request(Array(modes.dropFirst())) }
        }
    }

    /// Stops a flight controller that flies by itself, without taking the command from it.
    func brake() {
        guard stopped == nil else { return }
        wishes = []
        autopilot.setMode(.brake) { [weak self] r in
            guard let self, self.state == .flying(.autopilot) else { return }
            self.say(r == .accepted ? "I have stopped." : "The flight controller does not stop. It is \(self.doing(self.autopilot.telemetry.mode)).",
                     urgent: true)
        }
    }

    /// Take the command back from the flight controller. P2: only when the owner has said so.
    func takeBack(_ then: @escaping () -> Void) {
        guard stopped == nil else { return }
        wishes = []
        sendsHeartbeats = true
        autopilot.setMode(.guided) { [weak self] r in
            guard let self, self.state.isInAir else { return }
            guard r == .accepted else { return self.say("The flight controller does not let me take over.", urgent: true) }
            self.inCommand()
            then()
        }
    }

    private func advanceLanding(_ t: Telemetry, _ now: Double) {
        if !t.armed { return landed(nil) }
        stopMotorsOnGround(t, now)
        // It normally stops its motors by itself.
        if watches.time(.onGround, t.isOnGround, now) > 8 {
            watches.restart(.onGround)
            autopilot.disarm { _ in }
        }
        guard wishes.isEmpty, sendsHeartbeats, now - since > 3, let mode = t.mode, mode != .land else { return }
        if mode == .guided { request([.land]) } else { enter(.flying(.autopilot)) }
    }

    /// P7: in wind ArduCopter does not notice that it has landed, because it goes on leaning, and refuses to stop its motors.
    /// Its guard script does it after three seconds; this is the second line. Never in any other situation. Only the vertical speed
    /// counts: without satellites the sideways estimate creeps while the drone stands still.
    private func stopMotorsOnGround(_ t: Telemetry, _ now: Double) {
        guard t.mode?.goesDown == true, t.armed, let legs = autopilot.standingHeight, let s = t.state, let height = s.heightAboveGround else {
            return watches.restart(.standing)
        }
        guard watches.time(.standing, height < legs + 0.08 && abs(s.velocity.z) < 0.25, now) >= 3 else { return }
        watches.restart(.standing)
        log.write("standing", now, ["height": .number(height)])
        autopilot.stopMotorsOnGround { _ in }
    }

    private func landed(_ note: String?) {
        stopFilming()
        let seconds = airborneAt.map { now - $0 } ?? 0
        (plan, planStep, panorama, returning, airborneAt, interrupted, moveEnds) = (nil, nil, nil, nil, nil, nil, nil)
        (wishes, windShare, arming, stopped) = ([], 1, Arming(), nil)
        endSilence()
        settings.testFlights = false
        (pathIsFull, lowCeiling, weakSatellitesAt) = (false, nil, -.infinity)
        putSettingsBack()
        timers.removeAll()
        autopilot.setDatum(nil)
        configureCore()
        core.setTask(.hold)
        enter(.landed)
        let minutes = Int((seconds / 60).rounded(.up))
        say([note, seconds > 20 ? "Landed after \(minutes) minute\(minutes == 1 ? "" : "s")." : "Landed."].compactMap { $0 }.joined(separator: " "))
    }

    private func advanceFlight(_ t: Telemetry, _ now: Double) {
        if !t.armed {
            // It has landed by itself, or something bad has happened. With its motors off the flight controller always says that it is
            // on the ground: only the height tells, that of the start if the sensor that looks down is silent.
            let free = t.state.map { s in s.heightAboveGround.map { $0 - (autopilot.standingHeight ?? 0.1) } ?? s.height - 1.5 } ?? 0
            let high = free > 0.5, alarm = recentAlarm
            if let s = stopped {
                // "Motors off" comes after "land now", and its report may still be on its way.
                let who = "The stop switch has stopped the motors"
                landed(high ? "\(who) in the air." : s == .motorsOff ? "\(who)." : "The stop switch has brought me down.")
                if high { enter(.fault("\(who) in the air. Look at every part of the drone before it flies again.")) }
            } else {
                landed(high ? "The motors have stopped in the air." : nil)
                if high { enter(.fault("The motors stopped in the air. \(alarm ?? "")")) }
            }
            return
        }
        guard state.isSteering else {
            judgeSilence(t, now)
            stopMotorsOnGround(t, now)
            guard wishes.isEmpty, sendsHeartbeats, now - since > 2, t.age(now) < 1, let mode = t.mode else { return }
            guard stopped == nil else {
                if !mode.goesDown { rarely("stopped", "The stop switch was used, but I am not landing. Use it again.", every: 10) }
                return
            }
            if mode == .guided {
                // It has never stopped obeying us, but nobody steers: hold.
                inCommand()
                hold("I am in command again and hold the position.")
            } else {
                waitForOrders(now)
            }
            return
        }
        if tookOver(t) { return }
        if watches.time(.onGround, t.isOnGround, now) > 3 { land("I am on the ground. Stopping the motors.", .link) }
    }

    /// The flight controller has changed its mode without being asked: one of its failsafes.
    private func tookOver(_ t: Telemetry) -> Bool {
        guard let mode = t.mode, mode != .guided, now - max(steeringSince, since) > 1 else { return false }
        let why = recentAlarm?.lowercased() ?? ""
        let reasons = [("battery", "The battery is low. "), ("gcs", "The connection was interrupted. "), ("fence", "I have reached the fence. "),
                       ("ekf", "I have lost my position. "), ("glitch", "I have lost my position. ")]
        let reason = reasons.first { why.contains($0.0) }?.1 ?? ""
        letGo("\(reason)The flight controller has taken over and is \(doing(mode)) by itself.")
        return true
    }

    func doing(_ mode: FlightMode?) -> String {
        switch mode {
        case .land: return "landing"
        case .returnToLaunch, .smartReturn: return "flying back"
        default: return "hovering"
        }
    }

    // -------------------------------------------------------------------------------------------- filming

    func startFilming() {
        guard !isFilming else { return }
        isFilming = true
        camera.startVideo()
        log.write("video", now, ["on": true])
    }

    func stopFilming() {
        guard isFilming else { return }
        isFilming = false
        camera.stopVideo()
        log.write("video", now, ["on": false])
    }

    /// Five lines a second for the flight log.
    private func record(_ t: Telemetry, _ now: Double) {
        logged = now
        guard let s = t.state else { return }
        let c = command, p = core.subject
        log.write("flight", now, [
            "pos": .list([s.position.x, s.position.y, s.position.z]), "vel": .list([s.velocity.x, s.velocity.y, s.velocity.z]),
            "att": .list([degrees(s.roll), degrees(s.pitch), degrees(s.yaw)]), "agl": .number(s.heightAboveGround ?? .nan),
            "cmd": .list([c.velocity.x, c.velocity.y, c.velocity.z, degrees(c.yawRate), degrees(c.cameraElevation)]),
            "limits": .number(Double(c.limits.rawValue)), "track": .number(Double(p.status.rawValue)),
            "person": .list([p.position.x, p.position.y, p.position.z]), "wind": .list([wind.wind.mean, wind.wind.gust, wind.air.mean, wind.air.gust]),
            "battery": .list([gauge.charge ?? .nan, t.voltage ?? .nan, t.current ?? .nan]),
            // Light on the scene, lux, and how far the scanner, the depth camera and the ring count, m.
            "sight": .list([phone.light, limits.scanRange, limits.depthRange, limits.senseRange]),
        ])
    }
}
