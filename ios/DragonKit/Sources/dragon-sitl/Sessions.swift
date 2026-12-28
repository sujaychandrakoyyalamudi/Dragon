import DragonKit
import DragonSim
import Foundation

/// One rehearsed flight with its pass marks. What only the simulator can do (kill this program, switch the satellites off,
/// make wind, press a button on a laptop) is done by ios/Tools/sitl_sessions.py when it reads the name of a phase.
struct Session {
    let name: String
    var setUp: (inout FlightSettings) -> Void = { _ in }
    /// People besides the owner. The session says where they walk.
    var others: [SimPerson] = []
    let fly: (Flight) throws -> Void
}

/// A rig plus what the sessions have in common, and the list of what has been checked.
final class Flight {
    let rig: Rig
    let small: Bool
    private(set) var checks: [[String: Any]] = []
    var numbers: [String: Any] = [:]
    static let walking = 1.4, running = 3.5
    /// Pass mark for filming: the person's middle this near to its place in 95 % of the pictures. The picture reaches 36° to
    /// either side and 22° up and down.
    static let framing = 8.0

    /// The satellite position moves during this flight. The drone notices it only when the scanner sees the wall come nearer.
    var wanders = false
    /// Once it flies.
    var knowsPeople = true
    /// The owner does what the app asks for, and turns round once before the start.
    var turnsRound = true
    init(_ rig: Rig) { (self.rig, small) = (rig, rig.settings.drone == .small) }

    var director: Director { rig.director }
    var place: Vec3 { rig.world.motion.position }
    /// From the point where the drone started, m.
    var away: Double { place.horizontal }

    func check(_ name: String, _ ok: Bool, _ detail: String) {
        checks.append(["name": name, "ok": ok, "detail": detail])
        emit("check", ["name": name, "ok": ok, "detail": detail])
    }

    /// Tells the program that runs the simulator where we are.
    func phase(_ name: String, _ more: [String: Any] = [:]) {
        emit("phase", more.merging(["name": name, "t": rounded(rig.world.boot, 3)]) { $1 })
    }

    func said(_ part: String) -> Bool { rig.crew.said.contains { $0.contains(part) } }
    func short(_ x: Double) -> String { String(format: "%.2f", x) }
    var blocked: [Gate] { director.gates.filter(\.stopsFlight) }
    /// Why the drone comes back or lands.
    var why: String { director.cause.map { "\($0)" } ?? "no reason" }

    /// From power-on until the first shot. `sky`: what the owner says is free above them, m.
    func takeOff(_ mission: Mission = .shot(ShotRequest(.follow)), sky: Int? = nil) throws {
        try getReady(mission)
        if let sky { try rig.say("dragon ceiling \(sky) metres") }
        try start()
        guard try rig.run(until: 90, { self.director.state.isSteering }) else {
            throw SessionFailure(description: "No take-off: \(director.state.name), \(rig.crew.said.suffix(3)), \(rig.texts.suffix(4).map(\.1))")
        }
        check("takes off", rig.height > (small ? 2 : 4), "height \(short(rig.height)) m, \(said("I see you.") ? "person found" : "nobody found")")
        numbers["pack_mohm"] = rounded((director.gauge.resistance ?? .nan) * 1000, 1)
        rig.world.phone.knowsPeople = knowsPeople
    }

    func getReady(_ mission: Mission = .shot(ShotRequest(.follow))) throws {
        director.choose(mission)
        guard try rig.run(until: 120, { self.director.state == .ready }) else {
            throw SessionFailure(description: "Not ready to start: " + blocked.map { "\($0.id.title): \($0.text)" }.joined(separator: "; "))
        }
        numbers["ready_after_s"] = rounded(rig.world.boot, 1)
    }

    /// Everything on the screen is done, the owner steps back, switches "land now" off (that does the driver), turns round once and gives the sign.
    func start() throws {
        director.begin()
        _ = try rig.run(until: 30) { self.director.startStep != .stepBack }
        let turned = rig.now + (turnsRound ? 3.6 : 0), heading = degrees(rig.person.heading)
        if turnsRound { rig.walk((1...8).map { (0.4 * Double($0), 0, heading + 45 * Double($0)) }) }
        try waitForSign()
        try rig.run(max(turned - rig.now, 0))
        try sign()
    }

    func waitForSign() throws {
        guard try rig.run(until: 30, { self.director.startStep == .waitForSign(missing: nil) }) else {
            throw SessionFailure(description: "Does not wait for the sign: \(director.state.name), \(rig.crew.said.suffix(3))")
        }
    }

    func sign() throws {
        try rig.say("dragon take off")
        try rig.run(1)
        try rig.say("dragon yes")
    }

    /// Lets the wind and the person get going, then measures.
    func measure(settle: Double = 15, _ seconds: Double) throws {
        phase("filming")
        try rig.run(settle)
        rig.resetCounts()
        phase("measuring")
        try rig.run(seconds)
        measured(seconds)
    }

    func measured(_ seconds: Double) {
        phase("measured")
        for (k, v) in rig.filming { numbers[k] = v }
        numbers["measured_s"] = rounded(seconds, 1)
        numbers["state_at_end"] = director.state.name
    }

    /// Pass marks for filming.
    func checkFilming(distance: Double?) {
        let s = rig.world.phone.score, off = SimScore.percentile(s.distance.map(abs), 0.95), angle = SimScore.percentile(s.framing, 0.95)
        check("keeps on filming", director.state == .flying(.shot), "\(director.state.name): \(rig.crew.said.last ?? "")")
        check("person in the picture", s.outside == 0 && s.pictures > 0 && Double(s.cut) < 0.01 * Double(s.pictures),
              "outside in \(s.outside) of \(s.pictures) pictures, partly cut off in \(s.cut)")
        check("framing", angle <= Self.framing, "95 % of the pictures within \(short(angle))° (mark \(short(Self.framing))°)")
        if let distance { check("distance", off <= distance, "95 % within \(short(off)) m (mark \(short(distance)) m)") }
        check("keep-out", s.nearest > director.keepOut, "nearest \(short(s.nearest)) m (keep-out \(short(director.keepOut)) m)")
    }

    /// The person walks to and fro in front of the camera, and wants to be followed. The drone does not move with them.
    func staysInPlace(for seconds: Double) throws {
        let from = place, side = small ? 4.0 : 8
        var farthest = 0.0
        rig.walkSquare(Self.walking, side: side, for: seconds, first: 0)
        rig.resetCounts()
        try rig.say("dragon follow me")
        let refused = rig.crew.said.last == "I cannot tell you apart from others well enough for that."
        _ = try rig.run(until: seconds) {
            farthest = max(farthest, (self.place - from).horizontal)
            return false
        }
        numbers["moved_m"] = rounded(farthest)
        let s = rig.world.phone.score
        check("does not follow", refused && farthest < 1 && director.shot.kind == .stay, "\(short(farthest)) m from its place at the farthest; \(rig.crew.said.last ?? "")")
        check("the camera turns with the person", Double(s.outside) < 0.01 * Double(s.pictures), "outside in \(s.outside) of \(s.pictures) pictures")
    }

    func landByVoice() throws {
        try rig.say("dragon land")
        check("“land” lands at once", director.state == .landing, director.state.name)
        try expectLanding(within: 90)
    }

    func expectLanding(within seconds: Double) throws {
        let done = try rig.run(until: seconds) { self.director.state == .landed }
        check("lands and stops its motors", done && !rig.client.telemetry.armed, "\(director.state.name), \(short(rig.distance)) m from the person, "
            + "\(short(away)) m from the take-off point")
    }

    /// What the app does after a landing without being asked: it writes the files' settings back.
    func putAway() throws { try rig.run(8) }

    /// After every session: rules P3 and P4, and the height up to which the owner has looked.
    func checkAudit() {
        if let over = rig.overSky {
            numbers["above_the_free_sky_m"] = rounded(over)
            check("stays where its owner has called the sky free", over <= 0, "\(short(abs(over))) m \(over > 0 ? "above" : "below") that height at the highest")
        }
        if rig.world.phone.people.count > 1 {
            (numbers["held_for_others_times"], numbers["held_for_others_s"]) = (rig.heldForOthers.times, rounded(rig.heldForOthers.seconds, 1))
        }
        if rig.unattended > 0 { check("never takes a flying drone for one on the ground", false, "for \(short(rig.unattended)) s") }
        let a = rig.audit, most = rig.settings.speedLimit
        check("only velocity commands, none too fast", a.positionCommands == 0 && a.fastest.horizontal <= most.horizontal + 0.01
              && a.fastest.climb <= most.climb + 0.01 && a.fastest.sink <= most.sink + 0.01,
              "\(a.positionCommands) other commands; fastest \(short(a.fastest.horizontal)) m/s, up \(short(a.fastest.climb)), down \(short(a.fastest.sink))")
        numbers["frames_sent"] = Dictionary(uniqueKeysWithValues: a.frames.map { ("\($0.key)", $0.value) })
    }

    var result: [String: Any] {
        numbers["said"] = rig.crew.said
        numbers["autopilot_texts"] = rig.texts.map(\.1).filter { t in ["ailsafe", "rash", "rror", "Guard", "RTL", "PreArm"].contains { t.contains($0) } }
        return ["checks": checks, "numbers": numbers, "passed": !checks.isEmpty && checks.allSatisfy { $0["ok"] as? Bool == true }]
    }
}

/// How near to the wanted distance 95 % of the pictures have to be, m.
private func tolerance(_ f: Flight) -> Double { f.small ? 2 : 3 }

extension FlightSettings {
    /// As far and as high as the flight controller's files allow. Without it a flight stays within 30 m (Dragon-S) or 60 m (Dragon-L).
    mutating func useAllRoom() {
        let widest = Room.widest(parameters())
        (radius, ceiling) = (widest.radius, widest.height)
    }
}

private func wide(_ s: inout FlightSettings) { s.useAllRoom() }

/// Runners are filmed over an open field: in careful mode the drones are slower than they (docs/DESIGN.md, section 6).
private func openField(_ s: inout FlightSettings) {
    s.obstacles = .open
    s.useAllRoom()
}

// ------------------------------------------------------------------------------------------------- filming

private let filming: [Session] = [
    Session(name: "walk") { f in
        try f.takeOff()
        f.rig.walkSquare(Flight.walking, side: 20, for: 200)
        try f.measure(60)
        f.checkFilming(distance: tolerance(f))
        try f.landByVoice()
        try f.putAway()
    },
    // Dragon-S is not fast enough to keep its distance to a runner: that number is reported, not marked.
    Session(name: "run", setUp: openField) { f in
        try f.takeOff()
        f.rig.walkSquare(Flight.running, side: 35, for: 200)
        try f.measure(60)
        f.checkFilming(distance: nil)
        try f.landByVoice()
    },
    Session(name: "orbit") { f in
        try f.takeOff()
        try f.rig.say("dragon orbit right")
        try f.measure(60)
        f.checkFilming(distance: tolerance(f))
        try f.landByVoice()
    },
    Session(name: "dronie") { f in
        try f.takeOff(sky: f.small ? 9 : 32)
        f.phase("filming")
        try f.rig.run(10)
        f.rig.resetCounts()
        f.phase("measuring")
        let began = f.rig.now
        var done = 0
        for _ in 0..<2 {
            try f.rig.say("dragon dronie")
            guard try f.rig.run(until: 40, { f.rig.crew.said.last == "Dronie done." }) else { break }
            done += 1
            try f.rig.run(4)
            f.numbers["farthest_m"] = rounded(f.rig.distance)
            f.numbers["highest_m"] = rounded(f.rig.height)
            try f.rig.say("dragon follow me")
            try f.rig.run(8)
        }
        f.measured(f.rig.now - began)
        f.checkFilming(distance: nil)
        f.check("comes to its end twice", done == 2, "\(done) times")
        try f.landByVoice()
    },
]

// ------------------------------------------------------------------------------------------- whole flights

private let flights: [Session] = [
    // Check, take off by voice, follow a walk for a minute, circle, come back, land.
    Session(name: "flight") { f in
        try f.takeOff()
        f.rig.walkSquare(Flight.walking, side: 20, for: 200)
        try f.measure(60)
        f.checkFilming(distance: tolerance(f))
        f.rig.stand()
        try f.rig.say("dragon orbit left")
        try f.rig.run(25)
        f.check("circles", f.director.state == .flying(.shot) && f.director.shot.kind == .orbitLeft, f.director.state.name)
        try f.rig.say("dragon 9 metres away")
        try f.rig.run(12)
        try f.rig.say("dragon come back")
        try f.comesBack(within: 60)
        try f.putAway()
    },
    // “Come back” from somebody who does not stop walking for it.
    Session(name: "walks on") { f in
        try f.takeOff()
        f.rig.walkSquare(Flight.walking, side: 20, for: 400)
        try f.rig.run(20)
        try f.rig.say("dragon come back")
        let told = f.rig.now
        let there = try f.rig.run(until: 60) { f.director.state != .flying(.returning) }
        f.numbers["back_after_s"] = rounded(f.rig.now - told)
        f.check("reaches them", there && f.director.state == .landing, "after \(f.short(f.rig.now - told)) s")
        try f.comesBack(within: 1)
    },
    // The built-in plan "show time" from the button on the screen to the landing.
    Session(name: "plan") { f in
        let plan = FlightPlan.showTime(f.rig.settings.drone)
        try f.takeOff(.plan(plan), sky: f.small ? 9 : 41)
        f.check("flies the plan", f.director.state == .flying(.plan), f.director.state.name)
        f.rig.resetCounts()
        let began = f.rig.now
        _ = try f.rig.run(until: 400) { f.director.state != .flying(.plan) }
        f.measured(f.rig.now - began)
        let steps = plan.steps.map(\.title).filter { t in f.said("\(t).") }
        f.check("flies every step", steps.count >= plan.steps.count - 1, "\(steps.count) of \(plan.steps.count) announced: \(f.rig.crew.said.suffix(8))")
        try f.expectLanding(within: 90)
        f.check("lands near the person", f.rig.distance > f.director.keepOut - 0.5 && f.rig.distance < (f.small ? 7 : 14), "\(f.short(f.rig.distance)) m away")
    },
    // Follow somebody who walks and rests, round a small square so that the way back stays short, until the app ends the flight because of the battery.
    Session(name: "endurance") { f in
        try f.takeOff()
        var legs: [(after: Double, speed: Double, heading: Double)] = []
        for i in 0..<60 { legs += [(Double(i) * 30, Flight.walking, Double(i % 4) * 90), (Double(i) * 30 + 7, 0, Double(i % 4) * 90)] }
        f.rig.walk(legs)
        let began = f.rig.now
        f.rig.resetCounts()
        let ended = try f.rig.run(until: 1500) { !f.director.state.isSteering || f.director.returning != nil }
        f.measured(f.rig.now - began)
        f.numbers["filming_min"] = rounded((f.rig.now - began) / 60)
        f.numbers["used_mah_when_returning"] = rounded(f.rig.client.telemetry.usedMAh ?? .nan, 0)
        let cause = f.director.cause
        // The way home alone, along the path, gets too long for the battery at about the same time.
        f.check("the app ends the flight because of the battery", ended && (cause == .battery || cause == .path), "\(f.why) after \(f.short((f.rig.now - began) / 60)) min: \(f.rig.crew.said.last ?? "")")
        try f.expectLanding(within: 180)
        f.numbers["used_mah_at_the_end"] = rounded(f.rig.client.telemetry.usedMAh ?? .nan, 0)
        f.check("before the flight controller has to", !f.rig.texts.contains { $0.1.contains("Battery Failsafe") || $0.1.contains("attery is low") },
                "used \(Int(f.rig.client.telemetry.usedMAh ?? 0)) mAh")
    },
]

extension Flight {
    /// Up to a height from which it could come down. There it stays.
    func goHigh() throws {
        try takeOff(sky: small ? 9 : 16)
        try rig.say("dragon \(small ? 5 : 10) metres high")
        try rig.run(20)
        try rig.say("dragon stay there")
    }

    /// The person walks at the drone, wherever it goes, until they are a metre beside it, and stays there. `near` happens just before they
    /// come into its circle, or before the drone has given way so far that they no longer stand where it wants to land.
    func walkUp(stays: Double, near: () -> Void) throws {
        let circle = director.keepOut
        var aimed = -Double.infinity, there: Double?, asked = false
        var began: Double?, lowest = Double.infinity, nearest = Double.infinity, gap = Double.infinity
        _ = try rig.run(until: 60 + stays) {
            let d = self.rig.distance, h = self.rig.height, now = self.rig.now
            if there == nil, d < 1 { there = now }
            if now - aimed > 0.3 {
                aimed = now
                let way = self.place - self.rig.person.position
                self.rig.walk([(0, there == nil ? Flight.walking : 0, degrees(atan2(way.y, way.x)))])
            }
            if !asked, d < circle + 1 || self.away > self.director.elbowRoom - 1 {
                asked = true
                near()
            }
            if d < circle - 0.1 { (began, lowest) = (began ?? h, min(lowest, h)) }
            (nearest, gap) = (min(nearest, d), min(gap, hypot(d, max(h - self.rig.person.height, 0))))
            return there.map { now - $0 > stays } ?? false
        }
        (numbers["height_when_near_m"], numbers["lowest_when_near_m"]) = (rounded(began ?? .nan), rounded(lowest))
        (numbers["nearest_m"], numbers["nearest_to_the_body_m"]) = (rounded(nearest), rounded(gap))
        check("does not come down on the person", there != nil && began.map { lowest > $0 - 0.5 } ?? false,
              "\(short(began ?? .nan)) m high when they came into its circle, then \(short(lowest)) m at the lowest; \(short(nearest)) m beside them, \(short(gap)) m from the body")
    }

    /// The owner wants it 1.2 m high, and stands still. Somebody else stands 6 m from them in the picture, goes away, and comes back when the drone is low.
    func goesLow(stays: Bool) throws {
        let text = "Somebody else is near. I stay above head height.", phone = rig.world.phone, place = rig.person.position + Vec3(5.2, 3, 0)
        var nearest = Double.infinity
        func times() -> Int { rig.crew.said.filter { $0.contains(text) }.count }
        func lowest(_ seconds: Double) throws -> Double {
            var low = Double.infinity
            _ = try rig.run(until: seconds) {
                (low, nearest) = (min(low, self.rig.height), min(nearest, (phone.people[1].position - self.place).horizontal))
                return false
            }
            return low
        }
        try takeOff()
        phone.people[1].position = place
        try rig.run(3)
        let early = times()
        try rig.say("dragon 1.2 metres high")
        let refused = times() == early + 1, answer = rig.crew.said.last ?? "", high = try lowest(15)
        numbers["lowest_beside_somebody_m"] = rounded(high)
        check("stays above head height while somebody else is near", early == 0 && refused && high > 2.2, "\(short(high)) m at the lowest: \(answer)")
        phone.people[1].legs = [.init(rig.now, speed: Flight.running, heading: 90)]
        try rig.run(38)
        try rig.say("dragon 1.2 metres high")
        let granted = rig.crew.said.last ?? "", low = try lowest(small ? 12 : 20)
        check("goes lower when nobody else has been near for half a minute", low < (small ? 1.5 : 2.2) && granted.contains("I do not see who is below me."), "\(short(low)) m: \(granted)")
        if stays {
            try rig.say("dragon stay there")
            try rig.run(2)
        }
        let before = times(), stood = self.place, began = rig.now
        (phone.people[1].position, phone.people[1].legs) = (place, [.init(0, speed: 0, heading: 180)])
        let up = try rig.run(until: 15) { self.rig.height > 2.3 }, after = rig.now - began
        numbers["above_heads_after_s"] = rounded(after, 1)
        check("goes up when they come back", up && times() == before + 1, "above 2.3 m after \(short(after)) s; \(rig.crew.said.last ?? "")")
        // Dragon-L knows the distance to somebody 13 m away only to a metre or so.
        let end = try lowest(15), moved = (self.place - stood).horizontal, isThere = moved < (small ? 1 : 2)
        check("stays there", end > 2.2 && times() == before + 1 && director.shot.kind == (stays ? .stay : .follow) && isThere,
              "\(short(end)) m at the lowest, \(short(moved)) m from its place")
        numbers["nearest_to_the_other_m"] = rounded(nearest)
        try landByVoice()
    }

    /// The person walks away to the side.
    func stepAside() throws {
        let way = place - rig.person.position, heading = degrees(atan2(way.y, way.x)) + 90
        rig.walk([(0, Flight.walking, heading), ((small ? 5 : 9) / Flight.walking, 0, heading + 180)])
    }

    /// On its own way back to the person, and then down.
    func comesBack(within seconds: Double) throws {
        let there = try rig.run(until: seconds) { [.landing, .flying(.autopilot), .landed].contains(self.director.state) }
        let far = rig.distance
        check("comes back to the person", there && director.state == .landing && far > director.keepOut - 0.5 && far < (small ? 6 : 12),
              "\(director.state.name), \(short(far)) m from the person: \(rig.crew.said.last ?? "")")
        try expectLanding(within: 120)
        check("not on them", rig.distance > (small ? 2 : 4), "\(short(rig.distance)) m away")
    }
}

// ---------------------------------------------------------------------------------- when something goes wrong

private let failures: [Session] = [
    Session(name: "stop", setUp: openField) { f in
        try f.takeOff()
        f.rig.walk([(0, Flight.running, 0)])
        try f.rig.run(9)
        let speed = f.rig.speed, from = f.place
        try f.rig.say("dragon stop")
        let began = f.rig.now, stopped = try f.rig.run(until: 8) { f.rig.speed < 0.3 }
        f.numbers["stops_after_s"] = rounded(f.rig.now - began)
        f.numbers["stops_after_m"] = rounded((f.place - from).horizontal)
        f.check("“stop” stops", stopped, "from \(f.short(speed)) m/s within \(f.short((f.place - from).horizontal)) m and \(f.short(f.rig.now - began)) s")
        try f.rig.run(3)
        f.rig.stand()
        let there = f.place
        var moved = 0.0
        _ = try f.rig.run(until: 20) {
            moved = max(moved, (f.place - there).horizontal)
            return false
        }
        f.check("holds its place", moved < 1 && f.director.state == .flying(.hold), "moved at most \(f.short(moved)) m in 20 s")
        try f.rig.say("dragon follow me")
        try f.rig.run(25)
        f.check("follows again", f.director.state == .flying(.shot) && f.rig.distance < (f.small ? 8 : 18), "\(f.director.state.name), \(f.short(f.rig.distance)) m away")
        try f.landByVoice()
    },
    // Velocity commands no longer arrive, but heartbeats do.
    Session(name: "stall") { f in
        try f.takeOff()
        f.rig.walkSquare(Flight.walking, side: 20, for: 200)
        try f.rig.run(15)
        let speed = f.rig.speed
        f.rig.losesVelocities = true
        try f.rig.run(1.5)
        let slow = f.rig.speed
        try f.rig.run(3)
        f.check("stops without velocity commands", f.rig.speed < 0.3 && f.rig.mode == .guided,
                "from \(f.short(speed)) m/s to \(f.short(slow)) after 1.5 s and \(f.short(f.rig.speed)) after 4.5 s")
        f.rig.losesVelocities = false
        try f.rig.run(20)
        f.check("goes on filming", f.director.state == .flying(.shot) && f.rig.distance < (f.small ? 7 : 16), "\(f.director.state.name), \(f.short(f.rig.distance)) m away")
        try f.landByVoice()
    },
    // P1, P2: the flight logic hangs, first for a moment, then for long.
    Session(name: "freeze") { f in
        try f.takeOff()
        f.rig.walkSquare(Flight.walking, side: 20, for: 400)
        try f.rig.run(12)
        f.rig.isStalled = true
        try f.rig.run(1.5)
        f.rig.isStalled = false
        try f.rig.run(5)
        f.check("a short pause does no harm", f.director.state == .flying(.shot) && f.rig.mode == .guided, f.director.state.name)
        f.rig.isStalled = true
        let began = f.rig.now, left = try f.rig.run(until: 12) { f.rig.mode != .guided }
        f.numbers["returns_after_s"] = rounded(f.rig.now - began)
        f.check("the flight controller misses the app and returns", left && f.rig.mode == .smartReturn, "\(f.rig.mode.map { "\($0)" } ?? "?") after \(f.short(f.rig.now - began)) s")
        try f.rig.run(4)
        f.rig.isStalled = false
        let modes = f.rig.audit.modes.count, velocities = f.rig.audit.frames[84] ?? 0
        try f.rig.run(5)
        f.check("back to life, the app does not grab the drone", f.director.state == .flying(.autopilot) && f.rig.audit.modes.count == modes
                && (f.rig.audit.frames[84] ?? 0) - velocities <= 1 && f.said("The flight controller has taken over"), f.rig.crew.said.last ?? "")
        try f.rig.say("dragon stop")
        try f.rig.run(4)
        f.check("“stop” still stops it", f.rig.mode == .brake && f.rig.speed < 0.3, "\(f.rig.mode.map { "\($0)" } ?? "?"), \(f.short(f.rig.speed)) m/s")
        // The person has walked on meanwhile: it may have to look for them first.
        try f.rig.say("dragon follow me")
        let told = f.rig.now
        try f.rig.run(5)
        let again = try f.rig.run(until: 60) { f.director.state == .flying(.shot) && f.rig.distance < (f.small ? 8 : 18) }
        f.check("flies again when told so", again && f.rig.mode == .guided, "\(f.director.state.name), \(f.short(f.rig.distance)) m away after \(f.short(f.rig.now - told)) s")
        try f.landByVoice()
    },
    // The phone dies far from the start: the driver kills this program. On a walk the area goes along, so that the usual one is enough.
    Session(name: "lost phone", setUp: { if !$0.walksOn { $0.useAllRoom() } }) { f in
        try f.takeOff()
        f.rig.walk([(0, Flight.walking, 0)])
        try f.rig.run(f.small ? 30 : 60)
        f.rig.stand()
        try f.rig.run(6)
        f.phase("kill")
        try f.rig.run(60)
    },
    // The worst moment for the phone to die: after a long walk over new ground, just when the app turns back because the battery is no
    // more than enough for the way home. The driver kills this program and measures what is left in the battery.
    Session(name: "last moment", setUp: wide) { f in
        try f.takeOff()
        f.rig.walkSpiral(Flight.walking, step: f.small ? 8 : 20)
        let began = f.rig.now
        var path = 0.0, last = f.place
        let ended = try f.rig.run(until: 1500) {
            (path, last) = (path + (f.place - last).length, f.place)
            return f.director.state != .flying(.shot) || f.director.returning != nil
        }
        let cause = f.director.cause
        f.check("films until the battery is just enough for the way back", ended && (cause == .path || cause == .battery),
                "\(f.director.state.name) after \(Int(f.rig.now - began)) s and \(Int(path)) m, now \(f.short(f.away)) m away: \(f.rig.crew.said.last ?? "")")
        f.phase("kill", ["path_m": rounded(path, 0), "back_s": rounded(f.director.secondsBackAlone ?? .nan, 0), "away_m": rounded(f.away, 0)])
        try f.rig.run(60)
    },
    // P2: somebody at a laptop presses "Brake", later "Land".
    Session(name: "laptop") { f in
        try f.takeOff()
        f.rig.walkSquare(Flight.walking, side: 20, for: 400)
        try f.rig.run(12)
        f.phase("laptop: brake")
        let noticed = try f.rig.run(until: 5) { f.director.state == .flying(.autopilot) }
        let modes = f.rig.audit.modes.count, velocities = f.rig.audit.frames[84] ?? 0
        try f.rig.run(20)
        f.check("a stop from outside ends the session", noticed && f.rig.mode == .brake && f.rig.audit.modes.count == modes && f.rig.audit.frames[84] ?? 0 == velocities,
                "\(f.director.state.name): \(f.rig.crew.said.last ?? "")")
        // The person has walked on meanwhile: it may have to look for them first.
        try f.rig.say("dragon follow me")
        try f.rig.run(5)
        let again = try f.rig.run(until: 60) { f.director.state == .flying(.shot) && f.rig.distance < (f.small ? 8 : 18) }
        f.check("flies again when told so", again && f.rig.mode == .guided, "\(f.director.state.name), \(f.short(f.rig.distance)) m away")
        f.phase("laptop: land")
        let down = try f.rig.run(until: 90) { f.director.state == .landed }
        f.check("a landing from outside is left alone", down && f.rig.audit.modes.last == MAV.CopterMode.guided, "\(f.director.state.name)")
    },
    // P2: ... and then nobody says a word.
    Session(name: "no orders") { f in
        try f.takeOff()
        f.rig.walk([(0, Flight.walking, 0)])
        try f.rig.run(15)
        f.phase("laptop: brake")
        let began = f.rig.now, goes = try f.rig.run(until: 90) { [.smartReturn, .returnToLaunch].contains(f.rig.mode ?? .guided) }
        f.numbers["waits_s"] = rounded(f.rig.now - began, 1)
        f.check("flies back after a minute without orders", goes && abs(f.rig.now - began - 62) < 6, "after \(f.short(f.rig.now - began)) s")
        try f.expectLanding(within: 200)
        f.check("lands where it started", f.away < 2, "\(f.short(f.away)) m from the take-off point")
    },
    // P6: a roof, first so low that the ring's sensor sees it from the ground, then one that it sees only during the climb. By
    // then the drone goes up too fast to stop much below the height where the climb ends, so that is where the roof has to be free.
    Session(name: "roof") { f in
        f.rig.world.board.roof = 1.3
        f.director.choose(.shot(ShotRequest(.follow)))
        _ = try f.rig.run(until: 75) { f.blocked.map(\.id) == [.overhead] }
        f.check("does not get ready below a roof", f.blocked.map(\.id) == [.overhead], f.blocked.map(\.text).joined(separator: " "))
        f.rig.world.board.roof = nil
        try f.getReady()
        let roof = f.small ? 3.2 : 5.8
        f.rig.world.board.roof = roof
        try f.start()
        var highest = 0.0
        let turned = try f.rig.run(until: 40) {
            highest = max(highest, f.rig.height)
            return f.director.state == .landing
        }
        _ = try f.rig.run(until: 60) {
            highest = max(highest, f.rig.height)
            return f.director.state == .landed
        }
        f.check("lands below a roof", turned && f.director.state == .landed && highest < roof - 0.5,
                "highest \(f.short(highest)) m under a roof at \(f.short(roof)) m: \(f.rig.crew.said.first { $0.contains("above me") } ?? "")")
    },
    // P8: the satellites go while the drone films low.
    Session(name: "satellites lost low") { f in
        try f.takeOff()
        f.rig.walkSquare(Flight.walking, side: 15, for: 400)
        try f.rig.run(12)
        f.phase("satellites off")
        let seen = try f.rig.run(until: 15) { f.rig.client.telemetry.positionSource == .opticalFlow }
        f.rig.resetCounts()
        try f.rig.run(40)
        f.measured(40)
        f.check("goes on with optical flow", seen && f.director.state == .flying(.shot) && f.rig.height < (f.small ? 4.6 : 9.6),
                "\(f.director.state.name) at \(f.short(f.rig.height)) m: \(f.said("The satellites are weak here.") ? "told" : "not told")")
        f.checkFilming(distance: tolerance(f))
        f.phase("satellites on")
        let back = try f.rig.run(until: 40) { f.rig.client.telemetry.positionSource == .satellites }
        f.check("uses the satellites again", back, "\(f.rig.client.telemetry.positionSource)")
        try f.landByVoice()
    },
    // P8: ... and while it flies too high for the camera that looks down.
    Session(name: "satellites lost high", setUp: { $0.obstacles = .open }) { f in
        try f.takeOff()
        f.director.command(.station(distance: nil, height: f.small ? 7 : 25), .voice)
        try f.rig.run(f.small ? 12 : 25)
        let height = f.rig.height, from = f.place
        f.check("flies high", height > (f.small ? 6 : 20), "\(f.short(height)) m")
        f.phase("satellites off")
        let down = try f.rig.run(until: 120) { f.director.state == .landed || (f.director.state == .flying(.shot) && f.rig.height < (f.small ? 4.2 : 9.2) && f.rig.now > 0) }
        f.numbers["drifted_m"] = rounded((f.place - from).horizontal)
        f.check("gets down", down, "from \(f.short(height)) m to \(f.short(f.rig.height)) m, \(f.short((f.place - from).horizontal)) m to the side: \(f.rig.crew.said.last ?? "")")
        if f.director.state != .landed { try f.landByVoice() }
        f.check("no crash", !f.rig.texts.contains { $0.1.contains("rash") }, "")
    },
    // P8: indoors, in a ravine: no satellites from the beginning.
    Session(name: "no satellites") { f in
        try f.takeOff()
        f.rig.walkSquare(Flight.walking, side: f.small ? 10 : 25, for: 200)
        try f.measure(30)
        f.checkFilming(distance: tolerance(f))
        f.check("stays low", f.rig.height < (f.small ? 4.2 : 9.2), "\(f.short(f.rig.height)) m")
        try f.landByVoice()
    },
    // P14: the owner flips "land now", soon back again, and then even gives orders: the drone goes on landing.
    Session(name: "land now") { f in
        try f.takeOff()
        f.rig.walkSquare(Flight.walking, side: 20, for: 200)
        try f.rig.run(12)
        let place = f.place
        f.phase("switch on")
        let noticed = try f.rig.run(until: 3) { f.director.stopped == .landNow && f.rig.mode == .land }
        f.check("the drone lands, and the app says why", noticed && f.said("Somebody has used the stop switch."), f.rig.crew.said.last ?? "")
        let modes = f.rig.audit.modes.count, velocities = f.rig.audit.frames[84] ?? 0
        try f.rig.run(2)
        f.phase("switch back")
        try f.rig.run(1)
        try f.rig.say("dragon come back")
        try f.rig.run(0.5)
        try f.rig.say("dragon stop")
        let height = f.rig.height, down = try f.rig.run(until: 90) { f.director.state == .landed }
        f.check("lands where it is, whatever is said then", down && height > 0.3 && (f.place - place).horizontal < 3 && f.rig.mode == .land,
                "\(f.short((f.place - place).horizontal)) m farther on; told to come back at \(f.short(height)) m: \(f.said("The stop switch was used. I land") ? "refuses" : "does not refuse")")
        f.check("sends nothing after that", f.rig.audit.modes.count == modes && f.rig.audit.frames[84] ?? 0 == velocities,
                "\(f.rig.audit.modes.count - modes) flight modes, \((f.rig.audit.frames[84] ?? 0) - velocities) velocities")
    },
    // P14: ... and "motors off", which nobody should do in the air.
    Session(name: "motors off") { f in
        try f.takeOff()
        try f.rig.run(8)
        f.phase("switch on")
        try f.rig.run(1)
        f.phase("motors off")
        let height = f.rig.height, began = f.rig.now, off = try f.rig.run(until: 3) { !f.rig.client.telemetry.armed }
        f.check("the motors stop at once", off, "after \(f.short(f.rig.now - began)) s, \(f.short(height)) m high")
        try f.rig.run(3)
        f.check("the app says what has happened", f.said("The stop switch has stopped the motors in the air.") && f.director.state.name.contains("Look at every part"), f.director.state.name)
    },
    // P14: the handset falls silent in the air. That changes nothing, but the owner has to know.
    Session(name: "stop switch silent") { f in
        try f.takeOff()
        f.rig.walkSquare(Flight.walking, side: 20, for: 200)
        try f.rig.run(5)
        f.phase("silent")
        let began = f.rig.now, noticed = try f.rig.run(until: 12) { f.said("The stop switch is not heard any more.") }
        f.check("says so", noticed, "after \(f.short(f.rig.now - began)) s")
        try f.rig.run(10)
        f.check("goes on filming", f.director.state == .flying(.shot) && f.rig.mode == .guided, f.director.state.name)
        f.phase("back")
        f.check("hears it again", try f.rig.run(until: 5) { f.said("The stop switch is heard again.") }, f.rig.crew.said.last ?? "")
        try f.landByVoice()
    },
    // P7: a landing in as much wind as the drone is allowed to fly in. The flight controller's guard script stops the motors, and if it does
    // not (then the driver has taken it out), the app does.
    Session(name: "landing in wind") { f in
        try f.takeOff()
        try f.rig.run(15)
        try f.rig.say("dragon land")
        let off = try f.rig.run(until: 60) { f.director.state == .landed }
        let seconds = f.rig.texts.last { $0.1.hasPrefix("SIM Hit ground") }.map { f.rig.now - $0.0 } ?? .nan
        let guardDid = f.rig.texts.contains { $0.1.contains("Guard: landed, motors stopped") }, appDid = f.rig.audit.forcedStops > 0
        f.numbers["motors_off_after_s"] = rounded(seconds, 1)
        f.numbers["stopped_by"] = guardDid ? "guard script" : appDid ? "app" : "flight controller"
        f.check("stops its motors on the ground", off && seconds < 10, "\(f.short(seconds)) s after touching it, by the \(f.numbers["stopped_by"] ?? "")")
    },
    // P7: ... but only there. Something sticks to the sensor that looks down, so that it says "almost standing" for the whole way home, which
    // the flight controller flies by itself. The driver blocks the sensor and presses the button for the way home.
    Session(name: "height sensor blocked", setUp: wide) { f in
        try f.takeOff()
        f.rig.walk([(0, Flight.walking, 0)])
        try f.rig.run(f.small ? 25 : 40)
        f.phase("block the height sensor")
        try f.rig.run(2)
        let far = f.away, seen = f.rig.client.telemetry.state?.heightAboveGround
        f.check("does not believe it", seen == nil, "\(seen.map { "\(f.short($0)) m above the ground, it says" } ?? "no height above the ground"), \(f.short(f.rig.height)) m high")
        f.phase("way home")
        let goes = try f.rig.run(until: 5) { f.director.state == .flying(.autopilot) }
        let mode = f.rig.mode
        var level = 0.0, turning = f.rig.height, asked: Double?
        let down = try f.rig.run(until: 240) {
            let h = f.rig.height
            if f.rig.client.telemetry.armed { turning = h }
            if h > 1, abs(f.rig.world.motion.velocity.z) < 0.25, f.rig.client.telemetry.armed { level += 0.01 }
            if asked == nil, f.rig.audit.forcedStops > 0 { asked = h }
            return !f.rig.client.telemetry.armed
        }
        (f.numbers["level_s"], f.numbers["motors_turn_down_to_m"], f.numbers["app_asks_to_stop_them_at_m"]) = (rounded(level, 1), rounded(turning), rounded(asked ?? .nan))
        f.check("the motors turn until it stands", goes && down && turning < 0.3,
                "\(mode.map { "\($0)" } ?? "?") from \(f.short(far)) m away, \(f.short(level)) s of it in level flight; motors on down to \(f.short(turning)) m")
        f.check("the app does not stop them in the air", asked ?? 0 < 0.3, asked.map { "asks for it at \(f.short($0)) m" } ?? "never asks for it")
        f.check("lands where it started", f.away < 2, "\(f.short(f.away)) m from the take-off point")
    },
    // On a drawn path the camera looks at a place, not at the owner, who walks on out of the picture. A stranger walks through it, as far from the
    // owner as those may have gone meanwhile, and stays there. The drone must not go on with the stranger, and it has to find its owner again.
    Session(name: "stranger", setUp: wide, others: [SimPerson(Vec3(-900, -900, 0), [.init(0, speed: 0, heading: 0)])]) { f in
        let height = f.small ? 3.0 : 5, leg = 3.0, speed = f.small ? 1.2 : 2, side = f.small ? 12.0 : 15
        let map = LocalFrame(origin: GeoPoint(latitude: 40, longitude: -100))
        func point(_ north: Double, _ east: Double, _ height: Double) -> PlanPath.Point { .init(map.geo(north: north, east: east), height: height) }
        let path = PlanPath(points: [point(-leg, 0, height), point(-2 * leg, 0, height), point(-leg, 0, height)], speed: speed, aim: .point(point(-leg, 40, 1)))
        let plan = FlightPlan(name: "Look there", steps: [PlanStep(.shot(ShotRequest(.follow)), seconds: 14), PlanStep(.path(path)),
                                                          PlanStep(.shot(ShotRequest(.follow)), seconds: 20), PlanStep(.comeBack)])
        try f.takeOff(.plan(plan))
        // Once round a small square, seen from all sides, then slowly on.
        let start = f.rig.person.position
        f.rig.walk([(0, 1, 90), (3, 1, 180), (6, 1, 270), (9, 1, 0), (12, 0, 180)])
        guard try f.rig.run(until: 40, { f.said("Fly a path") }) else { throw SessionFailure(description: "No path: \(f.rig.crew.said.suffix(3))") }
        f.rig.walk([(0, 0.7, 0)])
        f.rig.world.phone.people[1].position = Vec3(-leg - 8, side, 0)
        f.rig.world.phone.people[1].legs = [.init(f.rig.now, speed: Flight.walking, heading: 0), .init(f.rig.now + 6, speed: 0, heading: 270)]
        let phone = f.rig.world.phone
        var longest = 0.0, nearest = Double.infinity, follows: Double?, ends: Double?
        let circle = f.director.keepOut
        var closest = Double.infinity
        func watch() {
            if f.director.planStep == 2, follows == nil { follows = f.rig.now }
            if f.director.planStep == 3, ends == nil { ends = f.rig.now }
            longest = max(longest, f.director.subject.timeSinceSeen)
            nearest = min(nearest, (phone.people[1].position - f.rig.person.position).horizontal)
            closest = min(closest, (phone.people[1].position - f.place).horizontal)
        }
        _ = try f.rig.run(until: 30) {
            watch()
            return f.rig.crew.said.last == "Follow me."
        }
        f.rig.stand()
        // They hear what the app asks of them, and do it.
        var turns = false
        let back = f.rig.now, found = try f.rig.run(until: 20) {
            watch()
            if !turns, f.said("Turn towards me") {
                turns = true
                let to = f.rig.world.motion.position - f.rig.person.position
                f.rig.walk([(0, 0, degrees(f.rig.person.heading)), (1.5, 0, degrees(atan2(to.y, to.x)))])
            }
            return f.director.subject.status == .tracking
        }
        let after = f.rig.now - back
        _ = try f.rig.run(until: 3) {
            watch()
            return false
        }
        let off = (f.director.subject.position - f.rig.person.position).horizontal
        (f.numbers["owner_unseen_s"], f.numbers["found_after_s"], f.numbers["stranger_from_owner_m"]) = (rounded(longest, 1), rounded(after, 1), rounded(nearest, 1))
        (f.numbers["pictures_with_the_wrong_person"], f.numbers["stranger_looks_like_owner"]) = (phone.mistaken, rounded(phone.closestLikeness))
        f.check("the owner is out of the picture", longest > 4, "for \(f.short(longest)) s, \(f.short((f.rig.person.position - start).horizontal)) m from where they stood")
        f.check("does not take the stranger for its owner", phone.mistaken == 0,
                "in \(phone.mistaken) pictures; \(f.short(nearest)) m from the owner at the nearest, looks like them by \(f.short(phone.closestLikeness)) at the most")
        f.check("finds its owner again", found && off < (f.small ? 1.5 : 2.5),
                "after \(f.short(after)) s\(turns ? ", when they had turned round" : ""), \(f.short(off)) m from where they are; \(f.director.state.name)")
        // Whether it holds back for the stranger or not, every step of the plan is flown, also when it had to look for its owner in between.
        _ = try f.rig.run(until: 60) {
            watch()
            return ends != nil || !f.director.state.isSteering
        }
        let lasted = (ends ?? .nan) - (follows ?? .nan)
        f.check("flies every step of its plan", lasted > 19.9, "followed them for \(f.short(lasted)) s of 20 after the path; held back for the stranger "
            + "\(f.rig.heldForOthers.times) times, for \(f.short(f.rig.heldForOthers.seconds)) s in all; \(f.director.state.name)")
        f.numbers["nearest_to_the_other_m"] = rounded(closest)
        f.check("keeps clear of the stranger", closest > 0.85 * circle, "\(f.short(closest)) m at the nearest (keep-out \(f.short(circle)) m)")
        try f.rig.run(2)
        try f.landByVoice()
    },
    // The owner walks past somebody who stands there, and the drone comes behind the owner. It must keep clear of them as of its owner, and go on.
    Session(name: "somebody in the way", setUp: wide, others: [SimPerson(Vec3(-900, -900, 0), [.init(0, speed: 0, heading: 0)])]) { f in
        let phone = f.rig.world.phone
        try f.takeOff()
        phone.people[1].position = f.rig.person.position + (f.small ? Vec3(12, 0.7, 0) : Vec3(24, 1.2, 0))
        f.rig.walk([(0, Flight.walking, 0)])
        var nearest = Double.infinity, passed: Double?
        _ = try f.rig.run(until: f.small ? 30 : 60) {
            nearest = min(nearest, (phone.people[1].position - f.place).horizontal)
            if passed == nil, f.place.x > phone.people[1].position.x + 2 { passed = f.rig.now }
            return false
        }
        f.rig.walk([(0, Flight.walking, 180)])
        _ = try f.rig.run(until: 15) {
            nearest = min(nearest, (phone.people[1].position - f.place).horizontal)
            return false
        }
        f.numbers["nearest_to_the_other_m"] = rounded(nearest)
        f.check("keeps clear of somebody else", nearest > 0.85 * f.director.keepOut, "\(f.short(nearest)) m at the nearest (keep-out \(f.short(f.director.keepOut)) m); held back "
            + "\(f.rig.heldForOthers.times) times, for \(f.short(f.rig.heldForOthers.seconds)) s in all")
        f.check("says so", f.said("Somebody is in the way. Holding."), "")
        f.check("gets past them", passed != nil, "")
        f.check("films its owner again", phone.mistaken == 0 && f.director.subject.status == .tracking && f.director.state == .flying(.shot),
                "\(f.director.subject.status), \(f.short(f.rig.distance)) m away; \(phone.mistaken) pictures with the wrong person")
        try f.landByVoice()
    },
    // Nothing on the drone sees who is below it, so while others are near it stays above their heads, whatever its owner wants.
    Session(name: "low beside somebody", others: [SimPerson(Vec3(-900, -900, 0), [.init(0, speed: 0, heading: 0)])]) { try $0.goesLow(stays: false) },
    Session(name: "low beside somebody, stay there", others: [SimPerson(Vec3(-900, -900, 0), [.init(0, speed: 0, heading: 0)])]) { try $0.goesLow(stays: true) },
    // The comparison of looks tells nobody apart: the drone keeps its place and only turns its camera, whatever was chosen and whatever it is told.
    Session(name: "nobody recognised", setUp: wide) { f in
        let phone = f.rig.world.phone
        (f.knowsPeople, phone.knowsPeople) = (false, false)
        try f.takeOff()
        f.check("says so before the start", f.said("I cannot tell you apart from others well enough today. I will stay in one place."), "")
        try f.rig.run(5)
        try f.staysInPlace(for: 40)
        try f.landByVoice()
    },
    // ... or does so no more in the middle of a walk.
    Session(name: "looks forgotten", setUp: wide) { f in
        let text = "I cannot tell you apart from others well enough any more. I stay in one place."
        try f.takeOff()
        f.rig.walk([(0, Flight.walking, 0)])
        try f.rig.run(5)
        f.rig.world.phone.knowsPeople = false
        let began = f.rig.now, stops = try f.rig.run(until: 45) { f.said(text) }
        f.numbers["stops_following_after_s"] = rounded(f.rig.now - began, 1)
        f.check("stops following", stops, "after \(f.short(f.rig.now - began)) s: \(f.rig.crew.said.last ?? "")")
        try f.rig.run(5)
        try f.staysInPlace(for: 20)
        f.check("says it once", f.rig.crew.said.filter { $0 == text }.count == 1, "")
        try f.landByVoice()
    },
    // The person leaves the area that the owner has given the drone. The flight controller's fence lies only 2 m farther out (P15).
    Session(name: "edge", setUp: { $0.obstacles = .open }) { f in
        try f.takeOff()
        f.rig.walk([(0, f.small ? Flight.walking : Flight.running, 0)])
        let room = f.rig.settings.room.radius
        var farthest = 0.0
        _ = try f.rig.run(until: room / (f.small ? Flight.walking : Flight.running) + 20) {
            farthest = max(farthest, f.away)
            return false
        }
        f.numbers["farthest_m"] = rounded(farthest)
        f.check("stays inside its area", farthest < room + 1.8 && f.rig.mode == .guided, "farthest \(f.short(farthest)) m of \(Int(room)), \(f.rig.mode.map { "\($0)" } ?? "?")")
        f.check("says so", f.said("I am at the edge of my area"), f.rig.crew.said.last ?? "")
        try f.landByVoice()
    },
    Session(name: "too much wind") { f in
        try f.takeOff()
        f.phase("wind")
        let began = f.rig.now, turned = try f.rig.run(until: 90) { f.director.returning != nil || !f.director.state.isSteering }
        f.numbers["turns_back_after_s"] = rounded(f.rig.now - began, 1)
        let cause = f.director.cause
        f.check("ends the flight because of the wind", turned && cause == .wind, "\(f.why) after \(f.short(f.rig.now - began)) s: \(f.rig.crew.said.last ?? "")")
        try f.expectLanding(within: 200)
    },
    // Nobody can be recognised any more: look for them, then give the drone to the flight controller.
    Session(name: "person gone", setUp: wide) { f in
        try f.takeOff()
        f.rig.walk([(0, Flight.walking, 0), (12, Flight.walking, 60)])
        try f.rig.run(20)
        f.rig.world.phone.seesPeople = false
        try f.rig.run(6)
        f.rig.stand()
        let began = f.rig.now, handed = try f.rig.run(until: 150) { f.director.state == .flying(.autopilot) }
        f.numbers["gives_up_after_s"] = rounded(f.rig.now - began, 1)
        f.check("looks for the person, then flies back", handed && f.said("I am coming to look for you."), "after \(f.short(f.rig.now - began)) s: \(f.rig.crew.said.suffix(2))")
        try f.expectLanding(within: 200)
        f.check("lands where it started", f.away < 2, "\(f.short(f.away)) m from the take-off point")
    },
    // ... and seen again in time.
    Session(name: "person found", setUp: wide) { f in
        try f.takeOff()
        f.rig.walk([(0, Flight.walking, 0), (12, Flight.walking, 60)])
        try f.rig.run(20)
        f.rig.world.phone.seesPeople = false
        try f.rig.run(6)
        f.rig.stand()
        let lost = try f.rig.run(until: 40) { f.said("I am coming to look for you.") }
        try f.rig.run(5)
        f.rig.world.phone.seesPeople = true
        let found = try f.rig.run(until: 40) { f.said("I have found you.") }
        f.check("finds the person again", lost && found, "\(f.rig.crew.said.suffix(2))")
        f.rig.walkSquare(Flight.walking, side: 20, for: 100)
        try f.measure(30)
        f.checkFilming(distance: tolerance(f))
        try f.landByVoice()
    },
]

// ----------------------------------------------------------------------------------------- other ways to start

private let starts: [Session] = [
    // From the screen to the motors. Each of the conditions is missing once: "land now" is still on, the person stands too near, there is no
    // sign, a finger is on the phone. The driver flips the switch when it is told to.
    Session(name: "start") { f in
        func starts(within seconds: Double) throws -> Bool { try f.rig.run(until: seconds) { f.rig.client.telemetry.armed || f.director.state == .arming } }
        func waits() -> Bool { if case .waitForSign? = f.director.startStep { return true } else { return false } }
        let way = f.small ? 2.5 : 5.0
        try f.getReady()
        f.director.begin()
        try f.sign()
        f.director.gesture(.bothArmsUp)
        f.check("“land now” is still on: no start", try !starts(within: 6) && f.director.startStep == .stepBack, f.rig.crew.said.last ?? "")

        f.rig.walk([(0, 1, 180), (way, 0, 180)])
        try f.rig.run(way + 0.5)
        f.phase("land now off")
        f.check("waits for the sign", try f.rig.run(until: 10, waits), f.rig.crew.said.last ?? "")
        try f.rig.run(3)
        try f.sign()
        f.director.gesture(.bothArmsUp)
        f.check("too near: no start", try !starts(within: 6) && waits(), f.rig.crew.said.last ?? "")

        f.rig.walk([(0, 1, 0), (way, 0, 180)])
        try f.waitForSign()
        f.check("no sign: no start", try !starts(within: 15) && waits(), f.rig.crew.said.last ?? "")

        f.director.touch(true)
        f.director.touch(false)
        try f.rig.run(0.5)
        try f.sign()
        f.director.gesture(.bothArmsUp)
        f.check("a finger on the phone: no start", try !starts(within: 6) && f.director.state == .preflight && f.blocked.map(\.id) == [.stopSwitch],
                f.blocked.map(\.text).joined(separator: " "))

        f.phase("land now on")
        try f.getReady()
        f.director.begin()
        try f.rig.run(1)
        f.phase("land now off")
        try f.waitForSign()
        try f.sign()
        try f.rig.run(1)
        f.phase("land now on")
        f.check("“land now” stops the count", try !starts(within: 6) && f.director.startStep == .stepBack, f.rig.crew.said.last ?? "")

        f.phase("land now off")
        try f.waitForSign()
        try f.sign()
        f.check("then it takes off", try f.rig.run(until: 60) { f.director.state == .flying(.shot) }, "\(f.director.state.name): \(f.rig.crew.said.last ?? "")")
        try f.landByVoice()
    },
    // The answers to the command to take off get lost. The drone takes off all the same.
    Session(name: "lost answers") { f in
        var highest = 0.0
        func watch(_ seconds: Double, _ done: @escaping () -> Bool) throws -> Bool {
            try f.rig.run(until: seconds) {
                highest = max(highest, f.rig.height)
                return done()
            }
        }
        func asksForTakeOff(losing answers: Int) throws {
            try f.getReady()
            f.rig.losesTakeOffAnswers = answers
            try f.start()
            highest = 0
            guard try watch(30, { f.director.state == .takingOff }) else {
                throw SessionFailure(description: "No take-off: \(f.director.state.name), \(f.rig.crew.said.suffix(3)), \(f.rig.texts.suffix(4).map(\.1))")
            }
        }
        /// From an order to motors that stand still.
        func ends(_ name: String, _ below: Double, after began: Double) throws {
            let done = try watch(30) { f.director.state == .landed }
            f.check(name, done && !f.rig.client.telemetry.armed && highest < below && f.away < 1,
                    "motors off after \(f.short(f.rig.now - began)) s, \(f.short(highest)) m high; \(f.rig.crew.said.suffix(2).joined(separator: " "))")
        }

        // While the motors idle, and just when the drone lifts off, three seconds after the command.
        for (seconds, below) in [(0.3, 0.2), (3.3, f.small ? 1.5 : 3)] {
            try asksForTakeOff(losing: 99)
            _ = try watch(seconds) { false }
            let began = f.rig.now, height = f.rig.height
            try f.rig.say("dragon stop")
            f.check("“stop” before an answer, after \(seconds) s", f.director.state == .landing, "\(f.director.state.name), \(f.short(height)) m high")
            try ends("stops its motors", below, after: began)
        }

        try asksForTakeOff(losing: 99)
        let began = f.rig.now, gaveUp = try watch(6) { f.director.state == .landing }
        f.check("no answer at all: gives up", gaveUp && f.said("The flight controller does not answer."), "after \(f.short(f.rig.now - began)) s, \(f.short(f.rig.height)) m high")
        try ends("and lands", f.small ? 3 : 5.5, after: began)

        try asksForTakeOff(losing: 3)
        f.check("an answer in the end: flies on", try watch(60) { f.director.state == .flying(.shot) } && !f.said("refused"), "\(f.director.state.name), \(f.short(f.rig.height)) m high")
        try f.landByVoice()
    },
    // Something is wrong before the start; the driver knows what.
    Session(name: "refuses") { f in
        f.director.choose(.shot(ShotRequest(.follow)))
        let ready = try f.rig.run(until: 80) { f.director.state == .ready }
        f.numbers["reasons"] = f.blocked.map { "\($0.id.title): \($0.text)" }
        f.check("does not get ready", !ready, f.blocked.map { "\($0.id.title): \($0.text)" }.joined(separator: "; "))
        f.director.begin()
        try f.rig.run(5)
        f.check("does not start", !f.rig.client.telemetry.armed, f.rig.crew.said.last ?? "")
    },
    // The app was started again while the drone flies.
    Session(name: "resume") { f in
        let there = try f.rig.run(until: 10) { f.director.state.isInAir }
        try f.rig.run(1)
        let place = f.place
        f.check("finds the drone in the air and holds", there && f.director.state == .flying(.hold), "\(f.director.state.name): \(f.rig.crew.said.last ?? "")")
        var moved = 0.0
        _ = try f.rig.run(until: 15) {
            moved = max(moved, (f.place - place).horizontal)
            return false
        }
        f.check("holds its place", moved < 1.5, "moved at most \(f.short(moved)) m in 15 s")
        try f.landByVoice()
    },
    // Limits for the first flights: a walk, then somebody who runs away.
    Session(name: "first flights") { f in
        try f.takeOff()
        f.rig.walkSquare(Flight.walking, side: 12, for: 30)
        var fastest = 0.0, highest = 0.0, farthest = 0.0
        func watch(_ seconds: Double) throws {
            _ = try f.rig.run(until: seconds) {
                (fastest, highest, farthest) = (max(fastest, f.rig.speed), max(highest, f.rig.height), max(farthest, f.away))
                return false
            }
        }
        try watch(30)
        f.director.command(.station(distance: nil, height: 30), .voice)
        try watch(15)
        f.rig.walk([(0, Flight.running, 0)])
        try watch(20)
        f.check("gentle limits", fastest < 2.4 && highest < 8.6 && farthest < 25, "fastest \(f.short(fastest)) m/s, highest \(f.short(highest)) m, farthest \(f.short(farthest)) m")
        try f.landByVoice()
    },
    // The first flight of all: up to one metre, twenty seconds there, and down again. Nobody gives a sign: once "land now" is off, the app
    // counts, and "land now" stops that.
    Session(name: "hop") { f in
        func counts() -> Bool { if case .count? = f.director.startStep { return true } else { return false } }
        try f.getReady(.hop)
        f.director.begin()
        guard try f.rig.run(until: 30, counts) else { throw SessionFailure(description: "Does not count: \(f.director.state.name), \(f.rig.crew.said.suffix(3))") }
        try f.rig.run(6)
        f.phase("land now on")
        try f.rig.run(1)
        f.check("“land now” stops the count", f.director.startStep == .stepBack && f.said("I have stopped the count"), f.rig.crew.said.last ?? "")
        let loud = f.rig.crew.beeps.count
        guard try f.rig.run(until: 60, { f.director.state == .takingOff }) else {
            throw SessionFailure(description: "No take-off: \(f.director.state.name), \(f.rig.crew.said.suffix(3))")
        }
        f.check("counts ten seconds aloud", f.rig.crew.beeps.suffix(from: loud) == Array(repeating: false, count: 10) + [true], "\(f.rig.crew.beeps.count - loud) tones")
        f.phase("hop")
        let start = f.rig.world.boot
        var highest = 0.0
        let done = try f.rig.run(until: 60) {
            highest = max(highest, f.rig.height)
            return f.director.state == .landing
        }
        let swing = f.director.swing.swing ?? .nan
        (f.numbers["swing_deg_s"], f.numbers["pack_mohm"]) = (rounded(swing, 2), rounded((f.director.gauge.resistance ?? .nan) * 1000, 1))
        f.check("hops", done && (0.9...1.8).contains(highest), "\(f.short(highest)) m high, \(f.short(f.rig.world.boot - start)) s until the landing began")
        f.check("is left alone up there", f.rig.audit.frames[84] ?? 0 == 0, "\(f.rig.audit.frames[84] ?? 0) velocity commands")
        f.check("hangs still", swing <= SwingGauge.most, "swing figure \(f.short(swing)) (mark \(Int(SwingGauge.most)))")
        try f.expectLanding(within: 40)
    },
    // A test flight: the app falls silent, and the flight controller has to bring the drone back. During the first flights it lands it.
    Session(name: "play dead", setUp: { $0.testFlights = true }) { f in
        let lands = f.rig.settings.firstFlights
        try f.takeOff()
        f.rig.walk([(0, Flight.walking, 0)])
        try f.rig.run(lands ? 8 : f.small ? 18 : 36)
        try f.rig.say("dragon play dead")
        try f.rig.run(1)
        try f.rig.say("dragon yes")
        let start = f.rig.world.boot, far = f.away
        func sent() -> [Int] { [0, 84, 287].map { f.rig.audit.frames[$0] ?? 0 } }
        try f.rig.run(0.1)
        let before = sent()
        var meanwhile = before
        let noticed = try f.rig.run(until: 8) {
            if f.rig.mode == (lands ? .land : .smartReturn) { return true }
            meanwhile = sent()
            return false
        }
        let from = f.place
        f.check("the flight controller notices", noticed, "\(f.rig.mode.map { "\($0)" } ?? "?") after \(f.short(f.rig.world.boot - start)) s, \(f.short(far)) m away")
        f.check("nothing was sent meanwhile", meanwhile == before, "heartbeats, velocities, camera angles: \(before) before, \(meanwhile) after")
        try f.rig.run(1)
        f.check("the app says so", f.said("has noticed it"), f.rig.crew.said.last ?? "")
        try f.expectLanding(within: 150)
        let off = lands ? (f.place - from).horizontal : f.away
        f.check(lands ? "lands where it was" : "lands where it started", off < 2, "\(f.short(off)) m off")
        f.check("only once", !f.director.settings.testFlights, "test flights are switched off again")
    },
]

// --------------------------------------------------------------------------------------------- obstacles

private let obstacles: [Session] = [
    // Careful mode in full sunshine: the scanner sees only 6 m far, and both drones are slower than a runner. They say so, keep
    // looking, and catch up when the runner waits.
    Session(name: "sunshine", setUp: wide) { f in
        try f.takeOff()
        f.rig.walk([(0, Flight.running, 0), (12, 0, 0)])
        f.rig.resetCounts()
        try f.rig.run(14)
        let behind = f.rig.distance
        let there = try f.rig.run(until: 30) { f.rig.distance < (f.small ? 6 : 14) }
        f.measured(14)
        f.check("catches up", there && f.director.state == .flying(.shot), "\(f.short(behind)) m behind, then \(f.short(f.rig.distance)) m: \(f.director.state.name)")
        f.check("person in the picture", f.rig.world.phone.score.outside == 0, "outside in \(f.rig.world.phone.score.outside) of \(f.rig.world.phone.score.pictures) pictures")
        f.check("says that it falls behind", f.said("Please wait for me."), f.rig.crew.said.first { $0.contains("wait for me") } ?? "")
        f.numbers["fastest_careful_mps"] = rounded(f.rig.audit.fastest.horizontal)
        try f.landByVoice()
    },
    // Nothing on the drone sees what is above it: in careful mode a rocket ends below the height that the owner has called free.
    Session(name: "ceiling", setUp: wide) { f in
        let low = f.small ? 3.0 : 5, high = f.small ? 8.0 : 20, sky = f.small ? 9 : 22
        func rocket() throws -> Double {
            var highest = 0.0
            try f.rig.say("dragon rocket")
            _ = try f.rig.run(until: 30) {
                highest = max(highest, f.rig.height)
                return false
            }
            return highest
        }
        try f.takeOff()
        f.rig.resetCounts()
        let first = try rocket()
        f.check("stays below its ceiling", first > low - 0.6 && first < low + 0.4, "\(f.short(first)) m high, \(Int(low)) m is the most")
        f.check("says so, once", f.rig.crew.said.filter { $0.contains("I am at my ceiling") }.count == 1, f.rig.crew.said.first { $0.contains("my ceiling") } ?? "")
        try f.rig.say("dragon ceiling \(sky) metres")
        let second = try rocket()
        f.check("climbs to the new one", second > high - 1 && second < high + 0.5, "\(f.short(second)) m high, \(sky) m are free")
        f.numbers["highest_m"] = [rounded(first), rounded(second)]
        f.measured(60)
        try f.rig.say("dragon come back")
        try f.comesBack(within: 90)
        try f.putAway()
        f.check("counts for one flight", f.director.ceiling == low, "\(f.short(f.director.ceiling ?? .nan)) m afterwards")
    },
    // The scanner falls silent in careful mode: nobody sees to the sides or behind any more.
    Session(name: "scanner silent", setUp: wide) { f in
        try f.takeOff()
        f.rig.walk([(0, Flight.walking, 0)])
        try f.rig.run(f.small ? 25 : 40)
        f.rig.world.board.scannerWorks = false
        let began = f.rig.now, from = f.place
        let left = try f.rig.run(until: 6) { f.director.state == .flying(.autopilot) && f.rig.mode == .smartReturn }
        f.numbers["leaves_after_s"] = rounded(f.rig.now - began)
        f.check("gives the drone to the flight controller", left && f.said("The scanner is silent. I cannot see to my sides or behind."),
                "after \(f.short(f.rig.now - began)) s and \(f.short((f.place - from).horizontal)) m, \(f.short(f.away)) m from the start: \(f.rig.crew.said.last ?? "")")
        try f.expectLanding(within: 200)
        f.check("lands where it started", f.away < 2, "\(f.short(f.away)) m from the take-off point")
    },
    // The same in an open field, in front of a wall that the drone was told nothing about: the person walks through its door. The
    // flight controller's own stop before the wall is blind now, too, and says nothing (firmware/link/tests/sitl).
    Session(name: "scanner silent at a wall", setUp: { $0.obstacles = .open }) { f in
        try f.takeOff()
        let r = 40.0
        f.rig.world.obstacles = [SimObstacle(north: f.rig.person.position.x + 4 + r, east: f.rig.person.position.y, radius: r, height: 60)]
        f.rig.walk([(0, Flight.walking, 0), (20, 0, 0)])
        f.rig.resetCounts()
        let near = try f.rig.run(until: 30) { f.rig.clearance < (f.small ? 3 : 6) }
        f.rig.world.board.scannerWorks = false
        let from = f.place, failed = f.rig.now
        try f.rig.run(1.9)
        let went = (f.place - from).horizontal
        f.numbers["went_on_m"] = rounded(went)
        f.check("stops", near && went < (f.small ? 1.5 : 2.5), "\(f.short(went)) m farther on, \(f.short(f.rig.clearance)) m from the wall")
        // It may fly back to its person on what it remembers, but not wait in front of the wall for a way.
        let leaves = try f.rig.run(until: 10) { f.director.state == .flying(.autopilot) && f.rig.mode == .smartReturn }
        f.numbers["leaves_after_s"] = rounded(f.rig.now - failed)
        f.check("does not wait in front of the wall", leaves && f.rig.crew.said.contains { $0.hasPrefix("The scanner is silent.") },
                "gives the drone to the flight controller after \(f.short(f.rig.now - failed)) s, \(f.short(f.rig.clearance)) m from the wall: \(f.rig.crew.said.last ?? "")")
        try f.expectLanding(within: 200)
        f.checkObstacles()
    },
    // The person walks up to a drone in a corner, with walls behind it and on both sides. It cannot get out of their way, and it must not come
    // down on them, not even when it is asked to fly lower just then. To land is another matter: that is what they want.
    Session(name: "cornered", setUp: wide) { f in
        try f.goHigh()
        let gap = f.small ? 2.5 : 5.0, r = 40.0, way = f.place - f.rig.person.position, back = way * ((gap + r) / way.horizontal)
        f.rig.world.obstacles = [(back.x, back.y), (-back.y, back.x), (back.y, -back.x)].map {
            SimObstacle(north: f.place.x + $0.0, east: f.place.y + $0.1, radius: r, height: 60)
        }
        try f.rig.run(3)
        try f.walkUp(stays: 60) { f.director.command(.shot(ShotRequest(.follow)), .voice) }
        f.check("asks for room", f.said("You are too close, and I cannot get out of your way."), f.rig.crew.said.last ?? "")
        f.checkObstacles()
        try f.landByVoice()
    },
    // In the open, but without its scanner the drone does not dare to give way. The flight controller would fly home without looking, and the
    // person stands where that is. So the drone waits, and lands when they cross their arms.
    Session(name: "cornered without a scanner", setUp: wide) { f in
        try f.goHigh()
        try f.walkUp(stays: 10) { f.rig.world.board.scannerWorks = false }
        f.check("waits and asks for room", f.director.state == .flying(.hold) && f.said("You are in my way. Step aside"), f.rig.crew.said.last ?? "")
        f.director.gesture(.armsCrossed)
        f.check("crossed arms land it at once", f.director.state == .landing, f.director.state.name)
        try f.expectLanding(within: 90)
    },
    // Beside a wall it has no time for that: without its scanner it may drift against it within 3 s (Dragon-S) or 10 s (Dragon-L).
    Session(name: "beside a wall without a scanner", setUp: wide) { f in
        try f.goHigh()
        // The person walks to where the drone has started, and it gives way.
        let start = Vec3.zero - f.rig.person.position
        f.rig.walk([(0, Flight.walking, degrees(atan2(start.y, start.x))), (start.horizontal / Flight.walking, 0, 180)])
        try f.rig.run(start.horizontal / Flight.walking + 8)
        let r = 40.0, room = f.director.gap + 0.4
        f.rig.world.obstacles = [SimObstacle(north: f.place.x, east: f.place.y + room + r, radius: r, height: 60)]
        try f.rig.run(4)
        f.rig.world.board.scannerWorks = false
        let failed = f.rig.now, lands = try f.rig.run(until: 30) { f.director.state == .landing }, after = f.rig.now - failed
        f.numbers["lands_after_s"] = rounded(after)
        f.check("begins to land in time", lands && after < (f.small ? 3 : 10), "after \(f.short(after)) s, \(f.short(f.rig.distance)) m from the person: \(f.rig.crew.said.last ?? "")")
        try f.expectLanding(within: 90)
        f.check("warns everybody", f.rig.crew.beeps.suffix(3) == [false, false, false] && f.said("Step aside!"), "\(f.rig.crew.beeps.count) tones")
        f.check("not on them", f.rig.distance > f.director.footprint, "\(f.short(f.rig.distance)) m away")
        f.check("does not touch the wall", f.rig.clearance > 0.5, "\(f.short(f.rig.clearance)) m from its middle at the nearest")
        f.numbers["clearance_m"] = rounded(f.rig.clearance)
    },
    // It drifts with its satellite position, and what ends just below it the scanner sees only now and then. So it does not hover beside things for long.
    Session(name: "beside a wall for long", setUp: wide) { f in
        try f.takeOff()
        let r = 40.0, room = f.director.gap + 0.6
        f.rig.world.obstacles = [SimObstacle(north: f.place.x, east: f.place.y + room + r, radius: r, height: 60)]
        try f.rig.say("dragon stay there")
        let began = f.rig.now, warns = try f.rig.run(until: 70) { f.said("Something is close beside me, and I drift a little.") }, warned = f.rig.now - began
        let leaves = try f.rig.run(until: 30) { f.director.returning != nil }, left = f.rig.now - began
        f.numbers["hovers_beside_it_s"] = rounded(left, 1)
        f.check("says so and leaves within about a minute", warns && leaves && left < 65 && f.director.cause == .drift,
                "says so after \(f.short(warned)) s, leaves after \(f.short(left)) s: \(f.rig.crew.said.last ?? "")")
        try f.comesBack(within: 60)
        f.checkObstacles()
    },
    // The same, and the person does what it asks for: then it flies home.
    Session(name: "steps aside", setUp: wide) { f in
        try f.goHigh()
        try f.walkUp(stays: 5) { f.rig.world.board.scannerWorks = false }
        try f.stepAside()
        let free = try f.rig.run(until: 15) { f.said("I see nobody in my way now. I fly back the way I came") }
        f.check("sees that the way is free", free, "\(f.short(f.rig.distance)) m away: \(f.rig.crew.said.last ?? "")")
        try f.expectLanding(within: 120)
        f.check("lands where it started, away from them", f.away < 2 && f.rig.distance > f.director.elbowRoom, "\(f.short(f.away)) m from the take-off point, "
                + "\(f.short(f.rig.distance)) m from the person")
    },
    // On a walk among obstacles (P10) it would land on the spot, and the person stands below. It has to stay up there until they step aside.
    Session(name: "below it", setUp: wide) { f in
        try f.goHigh()
        let before = f.rig.crew.beeps.count
        try f.walkUp(stays: 45) { f.rig.world.board.scannerWorks = false }
        let warned = f.rig.crew.said.filter { $0.contains("You are right below me.") }.count, tones = f.rig.crew.beeps.count - before
        f.check("stays up there and warns", f.director.state == .flying(.hold) && warned >= 3 && tones >= 3 * warned, "\(warned) times with \(tones) tones: \(f.rig.crew.said.last ?? "")")
        try f.stepAside()
        let free = try f.rig.run(until: 15) { f.said("I see nobody below me now. I land where I am.") }, began = f.rig.now
        f.check("sees that the place is free", free, "\(f.short(f.rig.distance)) m away: \(f.rig.crew.said.last ?? "")")
        let lands = try f.rig.run(until: 20) { f.director.state == .landing }, wait = f.rig.now - began
        f.numbers["warning_s"] = rounded(wait)
        f.check("lands after its warning", lands && wait >= 5, "\(f.short(wait)) s")
        try f.expectLanding(within: 90)
        f.check("not on them", f.rig.distance > f.director.footprint, "\(f.short(f.rig.distance)) m away")
    },
    // The person walks round a tree that stands in the drone's way.
    Session(name: "tree", setUp: wide) { f in
        try f.takeOff()
        let a = f.rig.person.position, side = 2.5
        f.rig.world.obstacles = [SimObstacle(north: a.x + 14, east: a.y, radius: 0.3, height: f.small ? 9 : 15)]
        // Straight on, a step to the side before the tree, and back behind it.
        f.rig.walk([(0, Flight.walking, 0), (8, Flight.walking, 60), (8 + 2 * side / Flight.walking, Flight.walking, 0), (17, Flight.walking, -60), (18.5, Flight.walking, 0), (30, 0, 0)])
        f.rig.resetCounts()
        try f.rig.run(45)
        f.measured(45)
        f.checkObstacles()
        f.check("follows again", f.director.state == .flying(.shot) && f.rig.distance < (f.small ? 8 : 18), "\(f.director.state.name), \(f.short(f.rig.distance)) m away")
        try f.landByVoice()
    },
    // A circle that a big building cuts.
    Session(name: "house") { f in
        try f.takeOff()
        let p = f.rig.person.position, r = 20.0
        f.rig.world.obstacles = [SimObstacle(north: p.x + r + (f.small ? 3 : 9), east: p.y, radius: r, height: 40)]
        try f.rig.say("dragon orbit right")
        f.rig.resetCounts()
        try f.rig.run(70)
        f.measured(70)
        f.checkObstacles()
        f.check("the app still flies it", f.director.state.isSteering, "\(f.director.state.name): \(f.rig.crew.said.suffix(2))")
        try f.landByVoice()
    },
]

extension Flight {
    /// The gap that the core keeps to everything, less what the drone may be off.
    func checkObstacles() {
        numbers["clearance_m"] = rounded(rig.clearance)
        let gap = director.gap, off = wanders ? 0.5 : 0.1
        check("keeps its gap to walls and trees", rig.clearance > gap - off, "nearest \(short(rig.clearance)) m from the drone's middle (gap \(short(gap)) m, may be off by \(short(off)) m)")
    }
}

let sessions = filming + flights + failures + starts + obstacles
