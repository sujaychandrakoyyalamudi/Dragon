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
    let announcer: Announcer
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
    private var stopSwitchLost = false
    /// The last report of its use that has been dealt with, and where it was in the last round.
    private var stopSwitchSeen: Double?
    private var stopSwitchBefore: StopSwitch?
    /// The drone has been in the air since its battery was plugged in.
    private var hasFlown = false

    // The start
    private struct Start {
        /// "Land now" has gone off, and nobody has touched the phone since then.
        var clearAt: Double?
        /// The motors start at this time: the sign was given, or before the first hop everything is right.
        var startsAt: Double?
        /// When to say again what is missing.
        var hintAt: Double
        /// The app has said that it waits for the sign.
        var hasInvited = false
    }
    /// Between the sign and the first hover.
    private struct Arming {
        var homeAsked, acceptedAt, refusedAt, climbedAt: Double?
        var reason = ""
        /// When this start was called off, and when the flight controller has said that it has stopped its motors.
        var calledOffAt, stoppedAt: Double?
        /// They did run.
        var ran = false
    }
    private var start: Start?
    private var arming = Arming()
    /// A finger lies on the phone's screen.
    private var isTouched = false
    /// The person to film was cut off by the edge of the last picture that showed them.
    private var isCut = false
    /// How often somebody has been chosen, and whether the camera's part of the app has learned since what they look like.
    public private(set) var locks = 0
    private var knowsLooks = false
    /// In the last picture: how much the person to film looks like themselves, and how much the most similar of the others does.
    public private(set) var alike: (person: Double?, others: Double?)
    private(set) var recognition = Recognition()
    /// This start goes on although the app does not know what the person looks like.
    var withoutLooks = false
    /// The camera's part of the app should compare people as often as it can.
    public var needsLooks: Bool { !recognition.works && (state == .starting || state.isInAir) }
    /// The drone stands on the ground, and the person stands before it and turns round once.
    public var isStarting: Bool { state == .starting }
    /// Take-off point and the flight controller's numbers for it.
    public private(set) var takeOffPlace: HomePosition?
    public private(set) var airborneAt: Double?
    private var alarm: (text: String, at: Double)?
    private var question: (until: Double, yes: () -> Void)?
    private var timers: [(at: Double, tag: String, run: () -> Void)] = []

    // In the air
    public internal(set) var shot = ShotRequest(.follow)
    public internal(set) var plan: FlightPlan?
    public internal(set) var planStep: Int?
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
    /// Where the drone was when it last got somewhere.
    var lingers = Vec3.zero
    /// Where it hovers, and since when something is known to be near it there.
    var hovers: (place: Vec3, near: Double?) = (.zero, nil)
    /// The flight controller cannot remember a longer way back.
    var pathIsFull = false
    /// When the satellites were last too few, and the ceiling above the take-off point that follows from it.
    var weakSatellitesAt = -Double.infinity
    var lowCeiling: Double?
    /// Careful mode: the owner has looked up and called the sky free up to this height above their feet, m. Nil: they have not said anything.
    var freeSky: Double?
    /// The velocity that the app has last asked for. The core may wish for another one; see `steer`.
    var ordered = Vec3.zero
    /// The app is about to give up the drone, and nobody may be in its way.
    var departure: Departure?
    private(set) var bystanders = Bystanders()
    /// Whether somebody else is about, whether the core has been told to stay above their heads, and how long "stay there" may go up for that.
    var company = Company(), staysUp = false, risesUntil: Double?
    /// The last half second.
    private var attitudes: [CameraAttitude] = []
    /// Flight modes that were asked for and not yet confirmed; the first one is on its way.
    private var wishes: [FlightMode] = []
    /// Since when the app is in command.
    private var steeringSince = -Double.infinity
    public private(set) var isFilming = false
    private var logged = -Double.infinity
    /// What the core has told in its last step.
    private var reported: CoreCommand.Events = []
    private var isBesideSomebody = false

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
        if state == .starting {
            (start, question) = (nil, nil)
            cancelTimers("start")
        }
        // What the checklist asks for depends on it.
        (state, since, gatesAt, departure, ordered) = (new, now, -.infinity, nil, .zero)
        cancelTimers("warning")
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
        autopilot.speedLimit = new.speedLimit
        if new.drone != old.drone { remoteIDConfirmed = false }
        if (new.drone, new.mode) != (old.drone, old.mode) { freeSky = nil }
        if !new.firstFlights, mission == .hop { mission = .shot(ShotRequest(.follow)) }
        if new.inFlight != old.inFlight { gauge = BatteryGauge(new.inFlight, new.drone, new.battery) }
        if (new.drone, new.battery, new.firstFlights) != (old.drone, old.battery, old.firstFlights) { recheck() }
        configureCore()
        if new.mode == .careful, old.mode != .careful, let v = limits.carefulSpeed() {
            say("Careful mode. I fly no faster than I can see: at most \(speed(v)) here. I see what is level with me, not what is above or below, "
                + "so I stay below \(length(limits.carefulCeiling)) above you until you allow more.")
        }
    }

    var mayChange: Bool { !state.isInAir && state != .arming }

    /// Read the flight controller's settings again, for example after the set-up.
    public func recheck() {
        parameters = nil
        if state == .starting { cancelStart() }
        if [.preflight, .ready, .landed].contains(state) { enter(.checking) }
    }

    public func confirmRemoteID(_ on: Bool) { remoteIDConfirmed = on }

    /// What to fly after take-off.
    public func choose(_ m: Mission) {
        guard mayChange else { return }
        // Only the first hop starts without a look at where the person is.
        if state == .starting, (m == .hop) != (mission == .hop) { cancelStart() }
        mission = m
    }

    func configureCore() {
        limits = settings.configuration(feed)
        if let freeSky { limits.carefulCeiling = (freeSky - Headroom.margin(freeSky)).clamped(limits.minHeight + 1, limits.maxHeight) }
        // What has been measured on this drone's cradle.
        limits.cameraRange = limits.cameraRange.clamped(to: autopilot.cameraRange)
        if let low = lowCeiling {
            limits.ceiling = min(limits.ceiling, low)
            limits.maxHeight = min(limits.maxHeight, settings.drone.flowHeight)
        }
        if staysUp { limits.minHeight = max(limits.minHeight, ShotRequest.aboveHeads) }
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
            (parameters, gates, sensors, boardDrone) = (nil, [], nil, nil)
            (stopSwitchBefore, hasFlown, isTouched) = (nil, false, false)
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
        if state.isInAir { core.obstacles(r.time, r.source, r.frame, r.points) }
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
        guard let time = Stamp.checked(a.time, now) else { return }
        let a = CameraAttitude(time: time, elevation: a.elevation, roll: a.roll)
        (lastAttitude, elevation) = (now, a.elevation)
        attitudes.removeAll { a.time - $0.time > 0.5 }
        attitudes.append(a)
        core.camera(a)
        if state == .checking || state == .preflight { cradle.update(a.elevation, now) }
    }

    /// Every picture that was looked at, also those without anybody. `raisedArms`: which of the people holds up both arms,
    /// looked for only while nobody is chosen. Returns which one is the person to film.
    @discardableResult
    public func frame(_ taken: Double, _ people: [Detection], raisedArms: Int? = nil) -> Int? {
        guard let time = Stamp.checked(taken, now) else { return nil }
        lastFrame = now
        var found: Int?
        if [.preflight, .ready, .starting].contains(state) {
            // The core does not look any more for somebody it has given up, and here on the ground it need not: choose anew.
            if core.subject.status == .lost { forget() }
            // Raised arms always count; being the only one in the picture only when nobody is at the drone any more.
            if !isLocked, let c = picker.update(people, raisedArms: raisedArms, now), c.raisedArms || start?.clearAt != nil, lock(time, people, c.index) {
                say("I see you.")
                found = c.index
            }
        }
        // The core gets every picture, whatever the drone does and whoever is chosen: it also keeps clear of everybody else.
        let i = found ?? core.frame(time, people), one = i.flatMap { people[safe: $0] }
        if isLocked { company.see(people, subject: i, now) }
        alike = (one?.likeness?.value, people.indices.filter { $0 != i }.compactMap { people[$0].likeness?.value }.max())
        if let one {
            isCut = !one.cut.isEmpty
            if one.likeness != nil, found == nil { knowsLooks = true }
            var counts = state.isInAir
            if case .good = place { counts = true }
            recognition.see(one.likeness.flatMap { $0.time == taken ? $0.value : nil }, others: alike.others, counts: counts, time)
        }
        if state.isInAir, let s = autopilot.telemetry.state {
            // The picture is a moment old, and the cradle is quick.
            let then = attitudes.last { $0.time <= time }?.elevation ?? elevation
            bystanders.see(people, owner: i.map { ($0, core.subject.position) }, elevation: then, from: s, now)
        }
        return i
    }

    /// A finger has touched the phone's screen, or has left it: somebody's hands are at the drone. The start begins anew then.
    public func touch(_ down: Bool) {
        isTouched = down
        let what = "Somebody has touched the phone."
        switch state {
        case .starting where start?.clearAt != nil: cancelStart("\(what) Switch “land now” on. Then we begin again.")
        case .arming: callOff("\(what) I am not taking off.")
        // Once it has lifted off, the quickest way to get the propellers away from a hand is up.
        case .takingOff where !isUp(autopilot.telemetry): land("\(what) I am landing.", .asked)
        default: break
        }
    }

    /// The person to film was tapped, in a picture that may be a moment old. Only on the ground: in the air nobody else is ever chosen.
    @discardableResult
    public func select(_ index: Int, _ time: Double, _ people: [Detection]) -> Bool {
        guard mayChange, people.indices.contains(index), let time = Stamp.checked(time, now), lock(time, people, index) else { return false }
        log.write("select", now)
        return true
    }

    private func lock(_ time: Double, _ people: [Detection], _ index: Int) -> Bool {
        guard core.lock(time, people, index) else { return false }
        (locks, knowsLooks) = (locks + 1, false)
        if !state.isInAir {
            recognition = Recognition()
            watches.restart(.looks)
        }
        return true
    }

    public func release() {
        if mayChange { forget() }
    }

    private func forget() {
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
        if command.events != reported {
            // Also what a newer core may report and this app does not know.
            reported = command.events
            if !reported.isEmpty { log.write("core", now, ["events": .number(Double(reported.rawValue))]) }
        }
        if command.limits.contains(.bystander) != isBesideSomebody {
            isBesideSomebody.toggle()
            log.write("core", now, ["bystander": .flag(isBesideSomebody)])
        }
        heedStopSwitch(t, now)
        advance(t, now)
        heedCompany(now)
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
        // Whatever has gone wrong before: nobody but the app looks after a drone that flies.
        let flies = state.isAtRest && t.armed && t.age(now) < 1 && (t.isFlying || isUp(t, drift: 1.5))
        if watches.time(.flies, flies, now) > 1 { return adopt(t, "I am in the air after all") }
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
        let reported = t.stopSwitchNow(now)
        switch state {
        case .disconnected, .connecting, .fault:
            // What happened before the app was there is over, unless the switch is still on.
            if reported != .landNow, reported != .motorsOff { stopSwitchSeen = t.stopSwitchUsed }
            return
        default: break
        }
        let used = t.stopSwitchUsed != nil && t.stopSwitchUsed != stopSwitchSeen
        let what = t.stopSwitch == .motorsOff ? StopSwitch.motorsOff : .landNow, before = stopSwitchBefore
        (stopSwitchSeen, stopSwitchBefore) = (t.stopSwitchUsed, reported)
        if state.isInAir {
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
        } else if state == .arming {
            if used { callOff("Somebody has used the stop switch. I am not taking off.") }
        } else if state == .starting {
            if start?.clearAt != nil {
                // It may have gone back already. Then the checklist asks for it once more.
                if used { switchIsOnAgain() }
            } else if before == .landNow, reported == .ready {
                handsAreOff()
            }
        } else if reported == .landNow, before != .landNow {
            say(hasFlown ? "“Land now” is on. \(Self.goToIt)" : "I see “land now”. The stop switch works.")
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
        cancelTimers("warning")
        (wishes, panorama, question, returning, departure) = ([], nil, nil, nil, nil)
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
            if self.mayChange { self.configureCore() }
        }
    }

    private func refreshGates(_ t: Telemetry, _ now: Double) {
        gatesAt = now
        // The flight controller repeats its complaints only every half minute. While "land now" is on it always has one.
        if !t.prearmOK, [.checking, .preflight, .ready, .starting].contains(state), now - askedForChecks > 3 {
            askedForChecks = now
            autopilot.runArmingChecks()
        }
        // P8: without satellites it has to be told where on the map it is.
        if settings.withoutSatellites, t.home == nil, t.gpsFix < 3, let place = phone.place, now - originSent > 5 {
            originSent = now
            autopilot.setOrigin(place, altitude: phone.altitude)
        }
        gates = Preflight(settings: settings, telemetry: t, silent: t.age(now) > 3, gauge: gauge, needed: neededCharge, parameters: parameters,
                          guardAlive: t.guardIsAlive(now), stopSwitch: t.stopSwitchNow(now), handsOff: start?.clearAt != nil, boardDrone: boardDrone,
                          sensors: sensors, ringAlive: hears(.ring, now), scannerAlive: hears(.scan, now), carefulSpeed: limits.carefulSpeed(),
                          sky: sky, overhead: overhead, phone: phone, remoteIDConfirmed: remoteIDConfirmed, cradle: cradle.result,
                          person: person).gates()
    }

    /// P13: heard in the last half second; nil = this drone has none.
    private func hears(_ source: ObstacleSource, _ now: Double) -> Bool? { feed.expected.contains(source) ? feed.age(source, now) <= 0.5 : nil }

    /// How high above the person's feet it goes in careful mode, m; nil = open field.
    public var ceiling: Double? { limits.careful ? limits.carefulCeiling : nil }
    /// And up to where nothing may be in its way there. As long as the owner has not said anything, that is what the checklist asks for.
    public var sky: Double? { ceiling.map { freeSky ?? $0 + (settings.drone == .small ? 1 : 2) } }
    /// Height that the flight controller climbs to by itself at the start, m.
    private var climb: Double { mission == .hop ? Rules.hopHeight : min(settings.drone == .small ? 2.5 : 5, ceiling ?? .infinity) }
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
        let place = place
        // Without the looks the core cannot tell a stranger from the person that it has lost.
        guard case .good = place, mission.needsLooks ? !recognition.works : !knowsLooks && !withoutLooks else { return place }
        return .unknown
    }

    /// The same, without a look at whether the app knows them.
    private var place: Preflight.PersonCheck {
        if mission == .hop { return .notNeeded }
        let status = core.subject.status
        guard status != .idle else { return .nobody }
        // Whoever was seen two seconds ago may be at the propellers by now.
        guard status == .tracking, let d = distance else { return .notSeen }
        if d < startDistance { return .tooClose(d, needed: startDistance) }
        // Somebody who does not fit into the picture may be nearer than the core thinks.
        if isCut { return .partly }
        return d > 0.9 * limits.maxDistance ? .tooFar(d, most: 0.9 * limits.maxDistance) : .good(d)
    }

    /// The person has to be at least this far away when the motors start, m: where the drone may film them, and out of reach of its propellers.
    public var startDistance: Double { max(limits.closestStation, elbowRoom) }
    /// Nobody may be nearer than this where it starts, and where it flies or lands without looking, m.
    public var elbowRoom: Double { settings.drone == .small ? 3 : 5 }
    /// From the drone's middle to walls and trees, m.
    public var gap: Double { limits.gap }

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
            tilt(to: atan2(0.75, 1.3 * startDistance))
        }
    }

    func tilt(to elevation: Double) {
        let range = autopilot.cameraRange
        wantedElevation = (elevation + (now < backOff.until ? backOff.angle : 0)).clamped(range.lowerBound, range.upperBound)
        autopilot.tiltCamera(to: wantedElevation)
    }

    // ------------------------------------------------------------------------------------------- take-off

    /// Everything is set: from the button on the screen, or by voice. That starts nothing yet, and no timer either, because the hand that
    /// has touched the phone is at the drone. The motors start only after three more things, in this order: "land now" goes off, the
    /// person is seen far enough away, and gives the sign, by voice or with both arms.
    public func begin() {
        guard state != .starting, state != .arming else { return }
        guard state == .ready else { return say(missing?.text ?? "I am not ready.") }
        if let planProblem { return say(planProblem) }
        start = Start(hintAt: now)
        enter(.starting)
        say("Ready. \(stepBack)")
    }

    /// What to do while "land now" is on.
    private var stepBack: String {
        if mission == .hop {
            return "Take the handset with you and go \(length(30)) away. Switch “land now” off there: then I count \(Int(Rules.hopCount)) seconds and take off."
        }
        // Somebody whom it has seen only from the front looks like a stranger to it from behind.
        let off = mission.needsLooks ? ", switch “land now” off, and turn round once." : " and switch “land now” off."
        return "Step back \(length(startDistance.rounded(.up)))\(off) Then say “Dragon, take off”, or raise both arms."
    }

    /// How far the start has come.
    public var startStep: StartStep? {
        guard state == .starting, let s = start else { return nil }
        guard s.clearAt != nil else { return .stepBack }
        return s.startsAt.map { .count(max(Int(($0 - now).rounded(.up)), 0)) } ?? .waitForSign(missing: notYet)
    }

    public func cancelStart(_ text: String = "Cancelled.") {
        guard state == .starting else { return }
        enter(.preflight)
        say(text)
    }

    private var planProblem: String? {
        guard case let .plan(p) = mission else { return nil }
        if let problem = problems(p).first(where: \.blocks) { return "I cannot fly this plan. \(problem.text)" }
        guard let place = takeOffPlace ?? autopilot.telemetry.home else { return nil }      // that is a line of the checklist
        // It checks the numbers by itself, and what it refuses here it would refuse in the air.
        let error = core.check(p.items(settings.drone, limits, datum: place.point))
        return error == 0 ? nil : "I cannot fly this plan: the flight core refuses it, with error \(-error)."
    }

    func problems(_ p: FlightPlan) -> [PlanProblem] {
        // While others are near the core flies what is too low above their heads. That is no reason to refuse it.
        p.problems(settings, limits: ownLimits, takeOff: (takeOffPlace ?? autopilot.telemetry.home)?.point)
    }

    /// "Land now" has gone from on to off: whoever has the handset says that nobody's hands are at the drone any more.
    private func handsAreOff() {
        guard !isTouched else { return cancelStart("Somebody has a finger on the phone. Switch “land now” on. Then we begin again.") }
        // The flight controller now checks itself once more, and that takes a second or two.
        start = Start(clearAt: now, hintAt: now + 3)
        gatesAt = -.infinity
        // Whether it knows the person well enough shows where they stand now.
        (recognition, withoutLooks) = (Recognition(), false)
        watches.restart(.looks)
    }

    private func switchIsOnAgain() {
        let counted = start?.startsAt != nil
        (start, question, gatesAt) = (Start(hintAt: now), nil, -.infinity)
        cancelTimers("start")
        say("“Land now” is on again\(counted ? ", and I have stopped the count" : ""). \(stepBack)", urgent: true)
    }

    /// Why a sign would not count now; nil = everything is right.
    private var notYet: String? {
        guard start?.clearAt != nil else { return stepBack }
        return planProblem ?? missing?.text ?? Preflight.advice(person, length)
    }

    /// The sign to start. It counts only if everything is right at this moment. `spoken`: words can be misheard, so ask back.
    func sign(spoken: Bool = false) {
        guard state == .starting else { return begin() }
        guard start?.startsAt == nil else { return }
        if mission == .hop { return say("Before the first hop I need no sign. When “land now” goes off, I count \(Int(Rules.hopCount)) seconds.") }
        if let why = notYet { return say(start?.clearAt == nil ? why : "\(why) Then give me the sign again.") }
        guard spoken else { return count(Rules.signCount, "Starting. Stay where you are.") }
        ask("Shall I take off? Say: Dragon, yes.") { [weak self] in self?.sign() }
    }

    private func count(_ seconds: Double, _ text: String) {
        start?.startsAt = now + seconds
        watches.restart(.start)
        say(text)
        let hops = mission == .hop
        for n in 1...Int(seconds) {
            after(seconds - Double(n), "start") { [weak self] in
                if hops { self?.announcer.beep(long: false) }
                if n <= 5, Double(n) < seconds { self?.say("\(n)") }
            }
        }
    }

    private func advanceStart(_ now: Double) {
        guard var s = start else { return enter(.preflight) }
        // What only waits may be over in a moment, but this needs somebody's hands at the drone.
        if let bad = gates.first(where: { $0.state == .blocked }) { return cancelStart("I am not starting. \(bad.text)") }
        guard let clear = s.clearAt else { return }
        if watches.time(.looks, person == .unknown, now) > Recognition.patience { startWithoutLooks() }
        let why = notYet
        if let at = s.startsAt {
            if startIsWrong(why, now) {
                cancelTimers("start")
                start = Start(clearAt: clear, hintAt: now + 6)
                return say("I have stopped the count. \(why ?? "")", urgent: true)
            }
            return now >= at && why == nil ? arm() : ()
        }
        if now - clear > Rules.signPatience { return cancelStart("I have waited long enough. Switch “land now” on. Then we begin again.") }
        if let why {
            guard now >= s.hintAt else { return }
            (s.hintAt, s.hasInvited) = (now + 7, false)
            start = s
            say(why)
        } else if mission == .hop {
            count(Rules.hopCount, "Taking off in \(Int(Rules.hopCount)) seconds. “Land now” stops me.")
        } else if !s.hasInvited {
            s.hasInvited = true
            start = s
            say("I see you, \(length(distance ?? 0)) away. Say “Dragon, take off”, or raise both arms.")
        }
    }

    /// Somebody who turns round may be out of sight for a moment, but too near is too near.
    private func startIsWrong(_ why: String?, _ now: Double) -> Bool {
        let time = watches.time(.start, why != nil, now)
        if case .tooClose = person { return true }
        return time > 0.7
    }

    private func arm() {
        arming = Arming()
        takeOffPlace = nil
        autopilot.setDatum(nil)
        watches.restart(.start)
        enter(.arming)
        if mission == .hop { announcer.beep(long: true) }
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
            guard let self, self.state == .arming, self.since == began, self.arming.calledOffAt == nil else { return }
            if r == .accepted { self.go(steps.dropFirst(), began) } else { (self.arming.refusedAt, self.arming.reason) = (self.now, step.refusal) }
        }
    }

    private func advanceArming(_ t: Telemetry, _ now: Double) {
        if let at = arming.calledOffAt { return waitForTheMotors(t, now, since: at) }
        if let at = arming.refusedAt {
            // The reason arrives as a text of its own, a moment before or after the refusal.
            guard now - at > 0.5 else { return }
            let reason = t.armingProblems.last.map { Preflight.plain($0).text } ?? arming.reason
            return callOff("I cannot start. \(reason)")
        }
        if now - since > 15 { return callOff("The flight controller did not start the motors in time.") }
        let why = Preflight.advice(person, length)
        if startIsWrong(why, now) { return callOff("I am not taking off. \(why ?? "")") }
        guard let at = arming.acceptedAt, t.armed, let local = t.local, let place = t.home else { return }
        // Positions count from the home point: it has to be the new one, and it has to be here.
        guard place.time > arming.homeAsked ?? at, (place.local - local).horizontal < 3, abs(place.local.z - local.z) < 2 else {
            return now - at < 2.5 ? () : callOff("The take-off point does not match my position. Wait for better reception and try again.")
        }
        if let d = overhead.distance { return callOff("Something is \(length(d)) above me. I am not taking off.") }
        takeOffPlace = place
        autopilot.setDatum(place.local)
        arming = Arming()
        forgetLastFlight()
        // The drone may climb as soon as the command has gone out, whatever becomes of the answer.
        enter(.takingOff)
        // From now on the core expects every one of these sensors to report.
        feed.opening(now).forEach(pass)
        autopilot.takeOff(to: climb) { [weak self] r in
            guard let self, self.state == .takingOff else { return }
            switch r {
            case .accepted: break
            case .refused: self.arming.refusedAt = self.now
            case .noAnswer: self.land("The flight controller does not answer. I am landing.", .link)
            }
        }
    }

    private func forgetLastFlight() {
        (wind, windShare, watches, bystanders) = (WindGauge(), 1, Stopwatches(), Bystanders())
        (homeMover, wayBack, hovers) = (HomeMover(settings.drone), WayBack(settings.parameters()), (.zero, nil))
        (returning, interrupted, panorama, overruled, saidAt, gaps, stopSwitchLost) = (nil, nil, nil, [:], [:], [], false)
    }

    /// Ends a start before the app has asked for the take-off. The drone stands on the ground, but its motors may run already.
    func callOff(_ text: String) {
        guard state == .arming, arming.calledOffAt == nil else { return }
        (arming.calledOffAt, arming.ran) = (now, arming.acceptedAt != nil)
        say(text, urgent: true)
        autopilot.forgetRequests()      // or an unanswered one for the motors would be repeated
        autopilot.disarm { [weak self] r in if r == .accepted { self?.arming.stoppedAt = self?.now } }
    }

    /// Only the flight controller's own signs of life tell that the motors stand still.
    private func waitForTheMotors(_ t: Telemetry, _ now: Double, since at: Double) {
        let isLate = now - at > 2
        if t.armed { arming.ran = true }
        if !t.armed, isLate || t.lastHeartbeat ?? 0 > arming.stoppedAt ?? .infinity {
            let ran = arming.ran
            enter(.preflight)
            if ran { say("The motors have stopped.") }
            putSettingsBack()
        } else if isLate {
            land("My motors are still running. Stay away from me.", .link)
        }
    }

    /// Between the flights the flight controller holds what its files say. If that fails, the next check does it.
    private func putSettingsBack() {
        let files = settings.parameters(), names = settings.flightValues.keys
        checker.use(Dictionary(uniqueKeysWithValues: names.compactMap { n in files[n].map { (n, $0) } }), otherwise: files) { _ in }
    }

    private func advanceTakeOff(_ t: Telemetry, _ now: Double) {
        if !t.armed { return motorsStopped(t) }
        if tookOver(t) { return }
        // It also refuses a command that the app has repeated because the first answer got lost. Then it is climbing.
        if let at = arming.refusedAt, now - at > 1 {
            arming.refusedAt = nil
            if !t.isFlying { return land("The flight controller refused to take off.", .link) }
        }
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
        land(isUp(t) ? "The take-off takes too long. I am landing." : "I could not lift off. I am stopping the motors. Stay away until they stand still.", .link)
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

    /// A drone that flies already: the app was connected to it only now, or has believed it on the ground.
    private func adopt(_ t: Telemetry, _ text: String = "I am connected again") {
        guard let place = t.home else { return }
        forgetLastFlight()       // which way this one has come so far, only the flight controller knows
        takeOffPlace = place
        autopilot.setDatum(place.local)
        airborneAt = airborneAt ?? now
        // The app may have started a moment ago, and its camera is still on its way.
        (lastFrame, lastAttitude) = (max(lastFrame, now + Rules.cameraStart), max(lastAttitude, now + Rules.cameraStart))
        if t.mode == .guided {
            inCommand()
            hold("\(text) and hold the position.")
        } else {
            enter(.flying(.autopilot))
            say("\(text). The flight controller is \(doing(t.mode)) by itself.", urgent: true)
        }
    }

    // -------------------------------------------------------------------------------------------- landing

    /// Straight to the flight controller's own landing. On the ground it only stops the motors.
    func land(_ text: String, _ cause: Cause, urgent: Bool = true) {
        let t = autopilot.telemetry
        guard state != .landing, state.isInAir || t.armed else { return }
        if airborneAt == nil, !isUp(t) {
            // An unanswered command to take off would be repeated. The other one is quicker than a landing, and refused as soon as it has lifted off.
            autopilot.forgetRequests()
            autopilot.disarm { _ in }
        }
        panorama = nil
        cancelTimers("photo")
        landingCause = cause
        enter(.landing)
        say(text, urgent: urgent)
        tilt(to: 0)
        request([.land])
    }

    /// The flight controller's own return. In the end it lands by itself.
    func returnByItself() {
        // It reports its new mode a moment later.
        watches.restart(.waiting)
        saidAt["waiting"] = now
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
    func request(_ modes: [FlightMode]) {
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
        (wishes, departure) = ([], nil)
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
        if !t.armed { return motorsStopped(t) }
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
    /// Its guard script does it after three seconds; this is the second line. Never in any other situation, so not on the way home, which is
    /// level flight, either. Only the vertical speed counts: without satellites the sideways estimate creeps while the drone stands still.
    private func stopMotorsOnGround(_ t: Telemetry, _ now: Double) {
        guard t.mode?.goesDown == true, t.armed, t.landed == MAV.LandedState.landing || t.isOnGround, let legs = autopilot.standingHeight,
              let s = t.state, let height = s.heightAboveGround else { return watches.restart(.standing) }
        guard watches.time(.standing, height < legs + 0.08 && abs(s.velocity.z) < 0.25, now) >= 3 else { return }
        watches.restart(.standing)
        log.write("standing", now, ["height": .number(height)])
        autopilot.stopMotorsOnGround { _ in }
    }

    /// It has landed, or something bad has happened. With its motors off the flight controller always says that it is on the ground: only the
    /// height tells.
    private func motorsStopped(_ t: Telemetry) {
        let isHigh = isUp(t, drift: 1.5), alarm = recentAlarm
        // "Motors off" comes after "land now", and its report may still be on its way.
        let switched = stopped.map { isHigh || $0 == .motorsOff ? "The stop switch has stopped the motors" : "The stop switch has brought me down" }
        guard isHigh else { return landed(switched.map { "\($0)." }) }
        landed("\(switched ?? "The motors have stopped") in the air.", isHigh: true)
        enter(.fault(switched.map { "\($0) in the air. Look at every part of the drone before it flies again." } ?? "The motors stopped in the air. \(alarm ?? "")"))
    }

    private func landed(_ note: String?, isHigh: Bool = false) {
        stopFilming()
        let hasFlown = airborneAt != nil, seconds = airborneAt.map { now - $0 } ?? 0
        (plan, planStep, panorama, returning, airborneAt, interrupted, moveEnds) = (nil, nil, nil, nil, nil, nil, nil)
        (wishes, windShare, arming, stopped) = ([], 1, Arming(), nil)
        endSilence()
        settings.testFlights = false
        (pathIsFull, lowCeiling, freeSky, weakSatellitesAt, self.hasFlown, risesUntil) = (false, nil, nil, -.infinity, true, nil)
        putSettingsBack()
        timers.removeAll()
        autopilot.setDatum(nil)
        configureCore()
        core.setTask(.hold)
        enter(.landed)
        let minutes = Int((seconds / 60).rounded(.up))
        let flight = seconds > 20 ? "Landed after \(minutes) minute\(minutes == 1 ? "" : "s")." : "Landed."
        let end = isHigh ? nil : hasFlown ? flight : note == nil ? "The motors have stopped." : nil
        // The first hop has said it already.
        let thirst = gauge.isThirsty && seconds > 20 && mission != .hop ? hoverNote : nil
        let next = stopSwitchBefore == .landNow ? "“Land now” is on. \(Self.goToIt)"
            : "Switch “land now” on before you go to the drone, and unplug its battery before you touch anything else."
        say([note, end, thirst, next].compactMap { $0 }.joined(separator: " "))
    }

    private static let goToIt = "You may go to the drone. Unplug its battery before you touch anything else."

    private func advanceFlight(_ t: Telemetry, _ now: Double) {
        if !t.armed { return motorsStopped(t) }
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

    /// Its legs are more than half a metre above the ground. Without the sensor that looks down only the height above the start tells, and that one
    /// may be off by `drift`, m.
    private func isUp(_ t: Telemetry, drift: Double = 0) -> Bool {
        guard let s = t.state else { return false }
        return s.heightAboveGround.map { $0 - (autopilot.standingHeight ?? 0.1) > 0.5 } ?? (s.height > 0.5 + drift)
    }

    /// The flight controller has changed its mode without being asked: one of its failsafes.
    private func tookOver(_ t: Telemetry) -> Bool {
        guard let mode = t.mode, mode != .guided, now - max(steeringSince, since) > 1 else { return false }
        let why = recentAlarm?.lowercased() ?? ""
        let reasons = [("battery", "The battery is low. "), ("gcs", "The connection was interrupted. "), ("fence", "I have reached the fence. "),
                       ("ekf", "I have lost my position. "), ("glitch", "I have lost my position. ")]
        let reason = reasons.first { why.contains($0.0) }?.1 ?? ""
        letGo("\(reason)The flight controller has taken over and is \(doing(mode)) by itself.")
        if mode == .land { soundWarning(after: 4) }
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
            // What was asked of the flight controller, and what the core wanted.
            "cmd": .list([ordered.x, ordered.y, ordered.z, degrees(c.yawRate), degrees(c.cameraElevation)]), "wish": .list([c.velocity.x, c.velocity.y, c.velocity.z]),
            "limits": .number(Double(c.limits.rawValue)), "track": .number(Double(p.status.rawValue)),
            "person": .list([p.position.x, p.position.y, p.position.z]), "wind": .list([wind.wind.mean, wind.wind.gust, wind.air.mean, wind.air.gust]),
            "battery": .list([gauge.charge ?? .nan, t.voltage ?? .nan, t.current ?? .nan]),
            // Light on the scene, lux; how far the scanner, the depth camera and the ring count, m; how high it goes in careful mode, m.
            "sight": .list([phone.light, limits.scanRange, limits.depthRange, limits.senseRange, ceiling ?? .nan]),
            "nearest": .number(core.mission.nearestObstacle ?? .nan), "alike": .list([alike.person ?? .nan, alike.others ?? .nan]),
        ])
    }
}
