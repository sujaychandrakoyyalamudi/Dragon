import Foundation

/// Limits of the failsafes. Times in seconds.
enum Rules {
    /// Come back when the battery would reach the flight controller's own limit this long after arriving.
    static let batteryReserve = 45.0
    /// And when the flight controller, left alone, would reach home only this long before the battery makes it land on its way.
    static let aloneReserve = 30.0
    /// It has to look like that for so long, because the current goes up and down.
    static let aloneSure = 3.0
    static let phoneReturns = 0.15, phoneLands = 0.05
    /// Nothing from the flight controller although we send.
    static let silence = 5.0
    /// Pauses of more than a second in the telemetry per minute that count as a bad link.
    static let gap = 1.0, gapsPerMinute = 3
    /// Without pictures or motion data, and what the camera may take longer after the app has been started in the air.
    static let blind = 3.0, cameraStart = 5.0
    /// The phone does not point where the cradle was told to, rad and s.
    static let cradleError = radians(12), cradleTime = 4.0
    static let noPosition = 1.5
    /// P5: what the sensors have not seen for so long may be in the way.
    static let blindSensors = 0.5
    /// On top of the second after which a sensor counts as silent.
    static let sensorSilence = 1.0, sensorFault = 3.0
    /// Slower than this, m/s, careful mode is of no use: no start, and no way back that the app flies itself.
    static let crawl = 0.5
    /// The core has nothing to say.
    static let noCommand = 5.0
    /// P8: satellites that were lost may be lost again for so long.
    static let weakSatellites = 60.0
    /// Something above the drone while it climbs at the start, m.
    static let ceiling = 1.5
    /// Hovering because somebody has stopped the drone, before it flies back.
    static let waits = 60.0
    /// Shaking of the phone, m/s² effective above 10 Hz. Provisional: Apple names no number, only that lasting strong
    /// vibration can damage the camera.
    static let vibration = 10.0, vibrationTime = 5.0
    /// Hold without seeing the person.
    static let holdPatience = 60.0
    /// No headway on the direct way back; not on the way at all although asked to be.
    static let noProgress = 25.0, noReturn = 3.0
    /// After "stop" a reason to come back rests for this long.
    static let overruled = 10.0
    /// The first hop: height, m; seconds in the air; seconds to walk away before it; how far it may drift, m.
    static let hopHeight = 1.2, hopTime = 20.0, hopDelay = 30.0, hopDrift = 3.0
    /// The flight controller must notice within this time that the phone is dead; its own limit is three seconds.
    static let noticed = 8.0
    static let fullPhone: Int64 = 300_000_000
}

/// Pictures all round while the drone hovers and turns.
struct Panorama {
    var headings: [Double]
    let start, began: Double
    let before: FlightState.Activity
    var steadySince: Double?

    /// Pictures that overlap by a third and cover 200 degrees.
    init(yaw: Double, picture angle: Double, before: FlightState.Activity, _ now: Double) {
        let step = 0.65 * angle, more = max(Int(((radians(200) - angle) / step).rounded(.up)), 0)
        headings = (0...more).map { wrapPi(yaw + (Double($0) - Double(more) / 2) * step) }
        (start, began, self.before) = (yaw, now, before)
    }
}

/// Keeps the point of the flight controller's own return near the person (profile "open"). P9: it is always a place where
/// the drone itself has been, some metres away from the person, and it moves in small steps. A wrong idea of where the
/// person is can therefore do little harm.
struct HomeMover {
    /// The return point now, from the take-off point, m.
    private(set) var home = Vec3.zero
    private(set) var refusals = 0
    private var path = [Vec3.zero]
    private var asked: Vec3?, askedAt = -Double.infinity
    /// Between the return point and the person, m.
    let space: Double

    /// Longest step, and how far behind it may be before the next one is due at once, m.
    static let step = 9.0, behind = 8.0
    /// Shorter ways count only now and then, m and s.
    static let distance = 5.0, interval = 10.0, hurry = 0.5, afterRefusal = 2.0

    init(_ drone: Drone) { space = drone == .small ? 5 : 9 }

    /// Remembers one point per metre.
    mutating func passes(_ p: Vec3) {
        if let last = path.last, (p - last).horizontal >= 1 { path.append(Vec3(p.x, p.y, 0)) }
    }

    /// The next return point, when it is time for one.
    mutating func next(person: Vec3, _ now: Double) -> Vec3? {
        guard asked == nil, now - askedAt >= (refusals > 0 ? Self.afterRefusal : Self.hurry) else { return nil }
        func isFree(_ p: Vec3) -> Bool { (p - person).horizontal >= space }
        func away(_ p: Vec3) -> Double { (p - home).horizontal }
        guard let goal = path.last(where: isFree), let p = path.last(where: { isFree($0) && away($0) <= Self.step }), away(p) > 1 else { return nil }
        // The person comes near the old point: the drone must not come down on them.
        guard away(goal) > Self.behind || !isFree(home) || (away(goal) > Self.distance && now - askedAt >= Self.interval) else { return nil }
        (asked, askedAt) = (p, now)
        return p
    }

    mutating func answered(_ accepted: Bool) {
        if accepted, let asked { (home, refusals) = (asked, 0) } else { refusals += 1 }
        asked = nil
    }
}

// ----------------------------------------------------------------------------------------------- commands

extension Director {
    /// A wish of the owner, whichever way it came.
    public func command(_ intent: Intent, _ source: CommandSource) {
        log.write("command", now, ["intent": .text("\(intent)"), "source": .text(source.rawValue)])
        switch intent {
        case .yes: _ = answer(true)
        case .no: if !answer(false), state == .starting { cancelStart() }
        case .status: say(report)
        case .photo: photo(source)
        case .burst:
            camera.takeBurst()
            say("Burst.")
        default:
            switch state {
            case .takingOff: whileTakingOff(intent)
            case .landing: whileLanding(intent)
            case .flying(.autopilot): whileTheAutopilotFlies(intent)
            case .flying: inFlight(intent)
            default: onGround(intent, source)
            }
        }
    }

    public func gesture(_ g: Gesture) {
        guard settings.gestures else { return }
        log.write("gesture", now, ["sign": .text(g.rawValue)])
        switch g {
        case .bothArmsUp: state.isInAir ? command(.comeBack(land: nil), .gesture) : begin(.gesture)
        case .oneArmUp: command(.photo, .gesture)
        case .armsOut: if state.isInAir || state == .starting || state == .arming { command(.stop, .gesture) }
        case .armsCrossed: if state.isInAir || state == .starting || state == .arming { command(.land, .gesture) }
        }
    }

    /// Experimental, and only when switched on in the settings.
    public func stem(_ press: StemPress) { if settings.stemPresses { command(press.intent, .airpods) } }

    private func onGround(_ intent: Intent, _ source: CommandSource) {
        switch intent {
        case .takeOff:
            // Speech can be misheard: ask back. `begin` says why it is not possible.
            guard state == .ready, source == .voice || source == .language else { return begin(source) }
            ask("Shall I take off? Say: Dragon, yes.") { [weak self] in self?.begin(source) }
        case .stop, .land, .comeBack:
            switch state {
            case .starting: cancelStart()
            case .arming: abortTakeOff("Cancelled.")
            default: say("I am on the ground.")
            }
        case let .shot(r): choose(first: .shot(r))
        case .showTime: choose(first: .plan(.showTime(settings.drone)))
        case let .flyPlan(name): if let p = plan(named: name) { choose(first: .plan(p)) }
        default: say("I can do that in the air.")
        }
    }

    private func choose(first m: Mission) {
        choose(m)
        say("First: \(m.title).")
    }

    private func plan(named name: String) -> FlightPlan? {
        let found = plans.first { $0.name.caseInsensitiveCompare(name) == .orderedSame }
        if found == nil { say("I have no plan called \(name).") }
        return found
    }

    private func whileTakingOff(_ intent: Intent) {
        switch intent {
        case .stop, .land: land("Landing.", .asked)
        case .comeBack where mission == .hop: land("Landing.", .asked)
        case let .shot(r) where mission != .hop: mission = .shot(r)
        default: say(mission == .hop ? "This is only a hop. I land in a moment." : "One moment, I am still climbing.")
        }
    }

    private func whileLanding(_ intent: Intent) {
        guard intent != .land else { return }
        guard intent == .stop, !landingCause.endsFlight, autopilot.telemetry.state?.height ?? 0 > 1.5 else { return say("I am landing.") }
        takeBack { [weak self] in self?.hold("Holding.") }
    }

    /// P2: the app has lost the command or given it away. It may stop the drone, land it or send it back. It flies again only
    /// when the owner says so, and only from a standstill.
    private func whileTheAutopilotFlies(_ intent: Intent) {
        guard stopped == nil else { return say("The stop switch was used. I land, and take no orders until the motors are off.") }
        switch intent {
        case .stop:
            // Whoever is in command again has to be heard, or a phone that dies now goes unnoticed.
            endSilence()
            brake()
        case .land: land("Landing.", .asked)
        case .comeBack where silentSince != nil:
            endSilence()
            say("Coming back.")
            returnByItself()
        default:
            guard isWaiting else {
                return say("The flight controller is \(doing(autopilot.telemetry.mode)) by itself. Stop it first, then tell me what to do.")
            }
            takeBack { [weak self] in
                self?.hold("I am in command again.")
                self?.inFlight(intent)
            }
        }
    }

    /// The flight controller hovers: somebody has stopped it.
    private var isWaiting: Bool {
        guard let mode = autopilot.telemetry.mode else { return false }
        return mode != .guided && !mode.goesDown
    }

    /// Nobody flies it: remind the owner, and after a minute send it back (P2). Below the drone may be a road or water, but where
    /// the way back ends it has already been. (On a walk among obstacles there is no such way, and it lands.) With a low battery
    /// the app only speaks: the flight controller returns and lands by itself then, and must not be disturbed.
    func waitForOrders(_ now: Double) {
        let left = Rules.waits - watches.time(.waiting, isWaiting, now)
        guard isWaiting else { return }
        if gauge.voltageIsLow(now) || gauge.secondsToLow ?? .infinity < Rules.batteryReserve {
            return rarely("waiting", "I hover, and the battery is low. Tell me to come back or to land.", every: 20)
        }
        guard left <= 0 else {
            return rarely("waiting", "I hover and wait. Tell me to follow you, to come back or to land. In \(Int(left.rounded())) seconds I "
                          + (settings.profile == .land ? "land here." : "fly back."), every: 20)
        }
        // The flight controller reports its new mode a moment later.
        watches.restart(.waiting)
        saidAt["waiting"] = now
        say("Nobody tells me what to do. \(ownReturn)", urgent: true)
        returnByItself()
    }

    private func inFlight(_ intent: Intent) {
        switch intent {
        case .stop: return stop()
        case .land: return land("Landing. Keep your distance.", .asked)
        case let .comeBack(land): return comeBack("Coming back.", .asked, land: land ?? settings.landAfterReturn)
        case .startVideo:
            startFilming()
            return say("Recording.")
        case .stopVideo:
            stopFilming()
            return say("Recording stopped.")
        case .playDead: return playDead()
        default: break
        }
        // Some reasons to come back cannot be talked away.
        if let r = returning, r.cause.endsFlight { return say("I have to land first.") }
        switch intent {
        case let .shot(r): fly(r)
        case .lookAtMe: fly(ShotRequest(.stay))
        case let .adjust(a, metres): adjust(a, metres)
        case let .station(d, h):
            var r = state == .flying(.shot) && !shot.kind.isMove && shot.kind != .stay ? shot : ShotRequest(.keep)
            (r.distance, r.height) = (d ?? r.distance ?? distance, h ?? r.height ?? heightAbovePerson)
            fly(r, announced: "")
            let at = r.station(settings.drone, limits)
            say([d.map { _ in "\(length(at.distance)) away" }, h.map { _ in "\(length(at.height)) high" }].compactMap { $0 }.joined(separator: ", ") + ".")
        case .faster: changePace(1.25)
        case .slower: changePace(0.8)
        case .panorama: beginPanorama()
        case .showTime: fly(.showTime(settings.drone))
        case let .flyPlan(name): if let p = plan(named: name) { fly(p) }
        case .next: if state == .flying(.plan) { core.nextItem() } else { say("No plan is running.") }
        case .carryOn: carryOn()
        default: say("I am flying already.")
        }
    }

    // --------------------------------------------------------------------------------------- test flights

    /// What happens when the phone dies in the air? The app stops talking to the flight controller but goes on listening.
    private func playDead() {
        guard settings.testFlights else { return say("That is only for test flights. Switch them on in the settings before the start.") }
        ask("I stop talking to the flight controller, as if the phone had died. \(alone) Say: Dragon, yes.") { [weak self] in
            guard let self, self.state.isSteering else { return }
            self.letGo("I am silent now.")
            (self.sendsHeartbeats, self.silentSince) = (false, self.now)
        }
    }

    /// The flight controller has to notice. If it does not, the app ends the test.
    func judgeSilence(_ t: Telemetry, _ now: Double) {
        guard let start = silentSince else { return }
        if let mode = t.mode, mode != .guided {
            silentSince = nil       // it stays silent all the same: a dead phone does not come back to life
            log.write("noticed", now, ["after": .number(now - start)])
            say("Good. After \(String(format: "%.0f", now - start)) seconds the flight controller has noticed it, and it is \(doing(mode)).")
        } else if now - start > Rules.noticed {
            endSilence()
            say("The flight controller has not noticed that I am silent. Do not fly again before that is repaired. \(ownReturn)", urgent: true)
            returnByItself()
        }
    }

    func endSilence() { (sendsHeartbeats, silentSince) = (true, nil) }

    /// The end of the first hop, and what it has shown.
    func endHop() {
        var text = "That was the first hop."
        if let s = swing.swing {
            text += " The swing figure is \(Int(s.rounded(.up)))."
                + (s > SwingGauge.most ? " More than \(Int(SwingGauge.most)) is too much. Let somebody look at my tuning before you fly on." : " That is steady.")
        } else {
            text += " There was too much wind to tell whether I hang still."
        }
        land("\(text) Landing.", .plan)
    }

    // -------------------------------------------------------------------------------------------- flying

    func fly(_ r: ShotRequest, announced text: String? = nil) {
        panorama = nil
        if state == .flying(.plan) { interrupted = .plan }
        (shot, returning) = (r, nil)
        core.fly(r.shot(settings.drone, limits), at: now)
        moveEnds = r.duration(settings.drone).map { now + $0 + 1.5 }
        enter(.flying(.shot))
        if text != "" { say(text ?? "\(r.kind.title).") }
    }

    private func adjust(_ a: Adjustment, _ metres: Double?) {
        guard let d = distance, let h = heightAbovePerson, subject.status == .tracking || subject.status == .coasting else {
            return say("I have to see you for that.")
        }
        let from = state == .flying(.shot) ? shot : ShotRequest(.keep)
        guard let new = from.adjusted(a, by: metres, from: (d, h), settings.drone, limits) else {
            switch a {
            case .closer: return say("I may not come closer.")
            case .farther: return say("I may not go farther away.")
            case .higher: return say("I may not go higher.")
            case .lower: return say("I may not go lower.")
            }
        }
        let at = new.station(settings.drone, limits)
        fly(new, announced: a == .closer || a == .farther ? "\(length(at.distance)) away." : "\(length(at.height)) high.")
    }

    private func changePace(_ factor: Double) {
        guard state == .flying(.shot), [.orbitLeft, .orbitRight].contains(shot.kind) else { return say("I can do that only while I circle you.") }
        var new = shot
        new.pace = (shot.pace * factor).clamped(0.4, 2)
        fly(new, announced: factor > 1 ? "Faster." : "Slower.")
    }

    func hold(_ text: String) {
        (panorama, returning, moveEnds) = (nil, nil, nil)
        core.setTask(.hold)
        enter(.flying(.hold))
        say(text, urgent: true)
    }

    private func stop() {
        cancelTimers("photo")
        // Something that needs the drone back is only put off.
        if let r = returning { overruled[r.cause] = now + Rules.overruled }
        if case let .flying(a) = state, a == .shot || a == .plan { interrupted = a }
        hold("Holding.")
    }

    private func carryOn() {
        if interrupted == .plan, plan != nil {
            interrupted = nil
            resume(.plan)
            say("Going on with the plan.")
        } else if state == .flying(.plan) || state == .flying(.shot) {
            say("I am at it.")
        } else {
            resume(.shot)
            say("\(shot.kind.title).")
        }
    }

    /// Go back to what was flown before a pause.
    private func resume(_ a: FlightState.Activity) {
        returning = nil
        switch a {
        case .plan:
            core.setTask(.plan)
            enter(.flying(.plan))
            planStep.map(film)
        case .shot:
            core.setTask(.shot)
            enter(.flying(.shot))
        default:
            core.setTask(.hold)
            enter(.flying(.hold))
        }
    }

    func comeBack(_ text: String, _ cause: Cause, land: Bool) {
        guard state.isSteering else { return }
        if let r = returning {
            if r.arrived, land { return self.land("\(text) Landing.", cause) }
            // On its way already; the more pressing reason counts.
            guard (land && !r.land) || (cause.endsFlight && !r.cause.endsFlight) else {
                if cause == .asked { say("I am on my way.") }
                return
            }
            returning = (cause.endsFlight ? cause : r.cause, r.land || land, false)
            return say(text, urgent: true)
        }
        beforeReturn = nil
        if case let .flying(a) = state, a == .shot || a == .plan { (interrupted, beforeReturn) = (a, a) }
        (panorama, moveEnds, closest) = (nil, nil, .infinity)
        returning = (cause, land, false)
        core.setTask(.comeBack)
        enter(.flying(.returning))
        say(text, urgent: true)
    }

    // --------------------------------------------------------------------------------------------- plans

    func fly(_ p: FlightPlan) {
        if let problem = problems(p).first(where: \.blocks) { return hold("I cannot fly this plan. \(problem.text)") }
        guard let place = takeOffPlace, core.start(p.items(settings.drone, limits, datum: place.point), at: now) else {
            return hold("I cannot fly this plan. I hold the position.")
        }
        (panorama, returning, interrupted, moveEnds, plan, planStep) = (nil, nil, nil, nil, p, 0)
        enter(.flying(.plan))
        say("Plan \(p.name).")
        film(0)
    }

    /// What the camera does in a step of the plan.
    private func film(_ step: Int) {
        guard let p = plan, p.steps.indices.contains(step) else { return }
        nextPlanPhoto = .infinity
        switch p.steps[step].recording {
        case .nothing: stopFilming()
        case .video: startFilming()
        case .photos:
            stopFilming()
            nextPlanPhoto = now + 1
        }
    }

    // ------------------------------------------------------------------------------------------ pictures

    private func photo(_ source: CommandSource) {
        guard source == .gesture else {
            camera.takePhoto()
            return say("Photo.")
        }
        // Time to take the arm down.
        cancelTimers("photo")
        say("3")
        after(1, "photo") { [weak self] in self?.say("2") }
        after(2, "photo") { [weak self] in self?.say("1") }
        after(3, "photo") { [weak self] in self?.camera.takePhoto() }
    }

    private func beginPanorama() {
        guard case let .flying(a) = state, a != .panorama, let yaw = autopilot.telemetry.state?.yaw else { return }
        panorama = Panorama(yaw: yaw, picture: camera.pictureAngle, before: a == .returning ? .hold : a, now)
        returning = nil
        core.setTask(.hold)
        enter(.flying(.panorama))
        say("Panorama. I am turning round once.")
    }

    /// Rate of turn for the panorama, and the pictures when it stands still.
    private func turn(_ now: Double) -> Double? {
        guard var p = panorama, let yaw = autopilot.telemetry.state?.yaw else { return nil }
        let error = wrapPi((p.headings.first ?? p.start) - yaw)
        p.steadySince = abs(error) < radians(2.5) ? p.steadySince ?? now : nil
        if let s = p.steadySince, now - s >= 0.8 {
            p.steadySince = nil
            if p.headings.isEmpty { return endPanorama("Panorama done.") }
            p.headings.removeFirst()
            camera.takePhoto()
        }
        panorama = p
        if now - p.began > 60 { return endPanorama("I could not finish the panorama.") }
        return (1.5 * error).clamped(-0.8, 0.8)
    }

    private func endPanorama(_ text: String) -> Double? {
        let before = panorama?.before ?? .hold
        panorama = nil
        // The camera looked away on purpose: give it time to find the person again.
        overruled[.lost] = now + 8
        resume(before)
        say(text)
        return nil
    }

    // ------------------------------------------------------------------------------------------ the loop

    /// Sends the core's command. Without a valid one nothing is sent, and the flight controller stops within a second.
    func steer(_ now: Double) {
        if state == .flying(.plan), now >= nextPlanPhoto {
            nextPlanPhoto = now + 3
            camera.takePhoto()
        }
        let turning = turn(now)
        // "Stop" means stop, whatever the core has on its mind.
        let mayMove = state != .flying(.hold) && state != .flying(.panorama) || command.task == .hold
        if command.isValid { autopilot.fly(velocity: mayMove && !isBlind(now) ? command.velocity : .zero, yawRate: turning ?? command.yawRate) }
        tilt(to: turning == nil ? command.cameraElevation : radians(-10))
    }

    /// P5: what is round the drone is not known any more. The flight controller's own stop before an obstacle ends then, too, without a
    /// word. So the drone stands still at once, until `lookAfter` decides how it comes home. The way back over an open field is the
    /// only one that it may fly blind, because the owner has promised that nothing is in the way.
    private func isBlind(_ now: Double) -> Bool {
        let scanner = feed.age(.scan, now) > Rules.blindSensors
        switch settings.obstacles {
        case .careful: return scanner && feed.age(.ring, now) > Rules.blindSensors
        case .open: return scanner && feed.expected.contains(.scan) && state != .flying(.returning)
        }
    }

    /// What the core reports.
    func react(to c: CoreCommand, _ now: Double) {
        if c.events.contains(.windLimit) { rarely("wind", "Strong wind. I am flying slower.") }
        // At the edge of its area it finds no way either, and says that below.
        if c.events.contains(.blocked), !c.limits.contains(.geofence) { rarely("blocked", "Something is in my way.") }
        if watches.time(.edge, c.limits.contains(.geofence), now) > 2 {
            rarely("edge", "I am at the edge of my area, \(length(limits.maxRadius)) from the take-off point. I cannot follow you any farther.")
        }
        if c.events.contains(.returnFailed) { return handOver("I cannot find you. \(ownReturn)") }
        if state == .flying(.plan) {
            if c.events.contains(.arrived) {
                interrupted = nil
                return settings.landAfterReturn ? land("I am back. Landing.", .plan) : hold("I am back, and the plan is finished.")
            }
            if c.events.contains(.planDone) {
                interrupted = nil
                return hold("The plan is finished. I am holding the position.")
            }
            if c.task == .comeBack {        // the core gave up the plan because it cannot find the person
                returning = (.lost, false, false)
                (interrupted, beforeReturn) = (.plan, .plan)
                enter(.flying(.returning))
                return say("I have lost you. I am coming to look for you.", urgent: true)
            }
            if c.events.contains(.itemChanged), let i = core.mission.item, i != planStep {
                planStep = i
                film(i)
                if let step = plan?.steps[safe: i] { say("\(step.title).") }
            }
        } else if state == .flying(.returning), let r = returning, !r.arrived, c.events.contains(.arrived) {
            if r.land { return land("I am back. Landing. Keep your distance.", r.cause) }
            if r.cause == .lost {
                say("I have found you.")
                // If that only interrupted the filming, go on with it. After "stop" the drone waits.
                if let before = beforeReturn {
                    interrupted = nil
                    return resume(before)
                }
            } else {
                say("I am back.")
            }
            returning?.arrived = true
        }
        if let end = moveEnds, now >= end, state == .flying(.shot) {
            moveEnds = nil
            say("\(shot.kind.title) done.")
        }
    }

    /// Everything that can go wrong while the app steers, the worst first.
    func lookAfter(_ t: Telemetry, _ now: Double) {
        func lasts(_ item: Stopwatches.Item, _ on: Bool) -> Double { watches.time(item, on, now) }

        // The flight controller and the way to it
        if t.age(now) > Rules.silence {
            // We may still reach it without hearing it. Silence on both sides makes it return by itself.
            sendsHeartbeats = false
            return handOver("I hear nothing from the flight controller. \(alone)")
        }
        if lasts(.position, !t.positionGood) > Rules.noPosition { return land("I do not know my position any more. I am landing.", .position) }
        if lasts(.noCommand, !command.isValid) > Rules.noCommand { return handOver("I do not know where to fly. \(ownReturn)") }
        if lasts(.silence, t.age(now) > Rules.gap) > 0, gaps.last.map({ now - $0 > 2 * Rules.gap }) ?? true { gaps.append(now) }
        gaps.removeAll { now - $0 > 60 }

        // The phone
        if phone.battery <= Rules.phoneLands { return land("The phone is almost empty. I am landing.", .phone) }
        if phone.heat >= .critical { return land("The phone is too hot. I am landing.", .phone) }
        if now - min(lastFrame, lastAttitude) > Rules.blind { return handOver("The camera has stopped. \(ownReturn)") }
        if phone.freeBytes < Rules.fullPhone, isFilming {
            stopFilming()
            say("The phone is full. I have stopped recording.")
        }

        // Reasons to come back and land
        let back = core.mission.returnTime ?? (distance.map { $0 / limits.returnSpeed + 10 } ?? 30)
        let low = gauge.voltageIsLow(now) || gauge.secondsToLow.map { $0 < back + Rules.batteryReserve } ?? false
        let jammed = lasts(.cradle, sensors?.cradleOverload == true || abs(elevation - wantedElevation) > Rules.cradleError) > Rules.cradleTime
        let shaking = lasts(.vibration, phone.vibration ?? 0 > Rules.vibration) > Rules.vibrationTime
        let ringSilent = lasts(.ring, feed.isSilent(.ring, now)) > Rules.sensorSilence, scannerSilent = lasts(.scanner, feed.isSilent(.scan, now)) > Rules.sensorSilence
        let sensorFault = lasts(.sensorFault, sensors?.fault != nil) > Rules.sensorFault
        if ringSilent || scannerSilent, limits.carefulSpeed(ring: !ringSilent, scanner: !scannerSilent) ?? .infinity < Rules.crawl {
            // Nothing but the way it came is known to be free now, and that is what the flight controller flies.
            return handOver("\(scannerSilent ? "The scanner is" : "The obstacle sensors are") silent. I cannot see to my sides or behind. \(ownReturn)")
        }
        if lasts(.battery, low) > 3 { need(.battery, "The battery is low. I am coming back to land.") }
        // The phone may die at any moment, and then the flight controller needs time for its own way back.
        if lasts(.wayBack, secondsToSpare ?? 1 < 0) > Rules.aloneSure {
            switch settings.profile {
            case .retrace: need(.path, "The way back along my path is getting long for this battery. I am coming back to land.")
            case .open: need(.path, "The way back is getting long for this battery. I am coming back to land.")
            case .land: need(.path, "The battery is almost empty. I am coming back to land.")
            }
        }
        if pathIsFull, !settings.movesHome { need(.path, "I cannot remember a longer way back. I am coming back to land.") }     // P11
        if phone.heat >= .hot {
            stopFilming()
            need(.phone, "The phone is too hot. I am coming back to land.")
        }
        if phone.battery <= Rules.phoneReturns { need(.phone, "The phone's battery is low. I am coming back to land.") }
        if shaking { need(.phone, "The phone is shaking too much. I am coming back to land. Check the propellers and the cradle.") }
        if jammed { need(.cradle, "The cradle does not turn the phone any more. I am coming back to land.") }
        if gaps.count >= Rules.gapsPerMinute { need(.link, "The link to the flight controller is unreliable. I am coming back to land.") }
        if ringSilent || scannerSilent || sensorFault {
            if settings.obstacles == .careful {
                need(.sensors, "An obstacle sensor does not work. I am coming back slowly to land.")
            } else if scannerSilent {
                need(.sensors, "The scanner is silent. I am coming back to land.")
            } else {
                rarely("sensors", "An obstacle sensor does not work.", every: 120)
            }
        }
        heedWind()
        stayLowWithoutSatellites(t, now)
        guard state.isSteering else { return }
        followOrFind(now)
        checkProgress(now)
    }

    /// Seconds that the flight controller would need from here until it stands at its return point, if the phone died now.
    public var secondsBackAlone: Double? {
        guard let s = autopilot.telemetry.state else { return nil }
        switch settings.profile {
        case .retrace: return wayBack.alongPath(from: s.position)
        case .open: return wayBack.straight(from: s.position, to: homeMover.home)
        case .land: return wayBack.landing(from: s.heightAboveGround ?? s.height)
        }
    }

    /// So many seconds beyond the reserve would then be left until the battery made it land on its way; nil = unknown.
    public var secondsToSpare: Double? {
        guard let left = gauge.secondsToCritical, let back = secondsBackAlone else { return nil }
        return left - Rules.aloneReserve - back
    }

    /// Seconds that are left for filming; nil = unknown.
    public var secondsLeft: Double? {
        guard let left = gauge.secondsToLow else { return nil }
        return state.isInAir ? max(min(left, secondsToSpare ?? left), 0) : left
    }

    /// P8: without satellites the drone finds its place only near the ground, with the camera that looks down. Higher up, their
    /// loss means that it drifts away with the wind. So it stays low wherever they come and go.
    private func stayLowWithoutSatellites(_ t: Telemetry, _ now: Double) {
        let weak = t.positionSource != .satellites || t.satellites < 7 || t.hdop ?? 99 > 2
        if watches.time(.satellites, weak, now) > 1 { weakSatellitesAt = now }
        guard now - weakSatellitesAt < Rules.weakSatellites else {
            guard lowCeiling != nil else { return }
            lowCeiling = nil
            configureCore()
            // The core has forgotten the height that it was not allowed to fly.
            if state == .flying(.shot), !shot.kind.isMove { core.fly(shot.shot(settings.drone, limits), at: now) }
            return say("The satellites are good again.")
        }
        // Height counts from the ground below; the core's ceiling counts from the take-off point.
        let ground = t.state.flatMap { s in s.heightAboveGround.map { s.height - $0 } }
        let ceiling = ground.map { $0 + settings.drone.flowHeight } ?? lowCeiling ?? settings.drone.flowHeight
        if abs(ceiling - (lowCeiling ?? .infinity)) > 0.5 {
            lowCeiling = ceiling
            configureCore()
        }
        rarely("satellites", "The satellites are weak here. I stay below \(length(settings.drone.flowHeight)).", every: 60)
    }

    /// Come back and land, unless the owner has just said "stop".
    private func need(_ cause: Cause, _ text: String) {
        guard now >= overruled[cause] ?? -.infinity else { return }
        if let r = returning, r.cause.endsFlight { return }
        comeBack(text, cause, land: true)
    }

    /// The rating counts against the air that streams at the drone: its own speed upwind is part of it.
    private func heedWind() {
        let rating = settings.windRating(gauge.pack), air = wind.air
        guard heedsWindRating else { return }
        if wind.isSettled, air.mean > rating.mean * windShare {
            need(.wind, "The wind is too strong for me: \(speed(air.mean)) against the drone. I am coming back to land.")
        } else if air.gust > rating.gust * windShare {
            need(.wind, "The gusts are too strong for me: \(speed(air.gust)) against the drone. I am coming back to land.")
        }
    }

    /// The person: out of sight, or out of earshot.
    private func followOrFind(_ now: Double) {
        let status = subject.status, waits = state == .flying(.hold)
        let gone = watches.time(.lost, status == .lost || status == .idle, now)
        if state == .flying(.shot), gone > 0, now >= overruled[.lost] ?? -.infinity {
            if status == .idle { return hold("I am not following anybody. I hold the position.") }
            return comeBack("I have lost you. I am coming to look for you.", .lost, land: false)
        }
        // Nobody sees or hears the drone fall behind.
        let slowed = watches.time(.sight, command.limits.contains(.obstacle), now) > 3, wanted = shot.station(settings.drone, limits).distance
        if state == .flying(.shot), !shot.kind.isMove, let d = distance, d > 1.4 * wanted, status == .tracking, !command.limits.contains(.geofence),
           slowed || d > 0.8 * limits.maxDistance {
            rarely("behind", "\(slowed ? "I am limited by what I can see." : "You are faster than I can follow.") Please wait for me.", every: 20)
        }
        if waits, gone > Rules.holdPatience {
            return status == .idle ? handOver("Nobody tells me what to do. \(ownReturn)")
                : comeBack("I have not seen you for a while. I am coming to look for you.", .lost, land: false)
        }
        let deaf = watches.time(.voice, !phone.voiceLink, now)
        if deaf > 0 { rarely("voice", "I cannot hear you any more. Use your arms.", every: 60) }
        // A plan may end first: that is what it was made for.
        if deaf > settings.voicePatience, state != .flying(.plan), state != .flying(.panorama), returning == nil,
           distance ?? .infinity > settings.leash, now >= overruled[.voice] ?? -.infinity {
            comeBack("You are far away and I cannot hear you. I am coming closer.", .voice, land: false)
        }
    }

    /// The straight way back has to get shorter.
    private func checkProgress(_ now: Double) {
        let ignored = returning?.arrived == false && [.idle, .failed].contains(core.mission.returnPhase)
        if watches.time(.noReturn, ignored, now) > Rules.noReturn { return handOver("I do not find the way to you. \(ownReturn)") }
        let way = distance.flatMap { d in returning.map { !$0.arrived && core.mission.returnPhase == .direct ? d : nil } ?? nil }
        if let d = way, d < closest - 1 {
            closest = d
            watches.restart(.noProgress)
        }
        guard watches.time(.noProgress, way != nil, now) > Rules.noProgress, let r = returning else { return }
        if r.cause == .wind {
            land("I cannot fly against this wind. I am landing here.", .wind)
        } else {
            handOver("I cannot get to you. \(ownReturn)")
        }
    }

    /// What the flight controller does when the app gives it the command.
    var ownReturn: String {
        switch settings.profile {
        case .retrace: return "I fly back the way I came and land where I started."
        case .open: return "I fly to where I last knew you and land there."
        case .land: return "I land where I am."
        }
    }

    /// What it does when it does not hear the phone any more.
    var alone: String { settings.firstFlights || settings.profile == .land ? "It has to land by itself." : "It has to come back by itself." }

    func rarely(_ key: String, _ text: String, every seconds: Double = 30) {
        guard now - (saidAt[key] ?? -.infinity) >= seconds else { return }
        saidAt[key] = now
        say(text)
    }

    // --------------------------------------------------------------------------------------- moving home

    func moveHome(_ t: Telemetry, _ now: Double) {
        guard let place = takeOffPlace, let s = t.state else { return }
        homeMover.passes(s.position)
        guard [.tracking, .coasting].contains(subject.status), let next = homeMover.next(person: subject.position, now) else { return }
        // The altitude stays that of the take-off point: the phone knows no better one.
        autopilot.setHome(place.geo(next + place.local), altitude: place.altitude) { [weak self] r in
            guard let self else { return }
            self.homeMover.answered(r == .accepted)
            self.log.write("home", self.now, ["point": .list([next.x, next.y]), "accepted": .flag(r == .accepted)])
            if self.homeMover.refusals >= 3 {
                self.need(.link, "The flight controller refuses to move its return point. I am coming back to land.")
            }
        }
    }

    // -------------------------------------------------------------------------------------------- status

    /// What the drone is doing, in a few words for the screen.
    public var activity: String {
        switch state {
        case .flying(.shot): return shot.kind.title
        case .flying(.plan): return "\(plan?.name ?? "Plan"), step \((planStep ?? 0) + 1) of \(plan?.steps.count ?? 0)"
        case .flying(.hold): return "Holding"
        case .flying(.returning): return returning?.arrived == true ? "Back, waiting" : "Coming back"
        case .flying(.panorama): return "Panorama"
        case .flying(.autopilot): return stopped != nil ? "Stop switch used" : "The flight controller is \(doing(autopilot.telemetry.mode))"
        case .landing: return "Landing"
        default: return ""
        }
    }

    func speed(_ v: Double) -> String {
        if settings.feet { return "\(Int((v * 2.237).rounded())) miles per hour" }
        return v < 3 ? String(format: "%.1f metres per second", v) : "\(Int(v.rounded())) metres per second"
    }

    /// The answer to "Dragon, status".
    public var report: String {
        var parts: [String] = []
        switch state {
        case .disconnected, .connecting: return "I am not connected to the flight controller."
        case .checking: return "I am checking the settings of the flight controller."
        case .preflight: return missing?.text ?? "Almost ready."
        case .ready, .starting: parts.append("Ready. First: \(mission.title).")
        case .arming, .takingOff: parts.append("Taking off.")
        case .flying(.shot): parts.append("\(shot.kind.title).")
        case .flying(.plan): parts.append("Plan \(plan?.name ?? ""), step \((planStep ?? 0) + 1) of \(plan?.steps.count ?? 0).")
        case .flying(.hold): parts.append("Holding.")
        case .flying(.returning): parts.append(returning?.arrived == true ? "I am near you." : "Coming back.")
        case .flying(.panorama): parts.append("Taking a panorama.")
        case .flying(.autopilot): parts.append(stopped != nil ? "The stop switch was used." : "The flight controller is flying by itself.")
        case .landing: parts.append("Landing.")
        case .landed: parts.append("Landed.")
        case let .fault(text): return text
        }
        if let c = gauge.charge { parts.append("Battery \(Int((c * 100).rounded())) percent.") }
        guard state.isInAir else { return parts.joined(separator: " ") }
        if let s = secondsLeft { parts.append(s < 90 ? "About a minute left." : "About \(Int(s / 60)) minutes left.") }
        switch subject.status {
        case .tracking, .coasting: if let d = distance, let h = heightAbovePerson { parts.append("\(length(d)) away, \(length(h)) high.") }
        case .searching, .lost: parts.append("I cannot see you.")
        case .idle: break
        }
        if wind.wind.mean > 1.5 { parts.append("Wind about \(speed(wind.wind.mean)).") }
        return parts.joined(separator: " ")
    }
}

extension Array {
    subscript(safe i: Int) -> Element? { indices.contains(i) ? self[i] : nil }
}
