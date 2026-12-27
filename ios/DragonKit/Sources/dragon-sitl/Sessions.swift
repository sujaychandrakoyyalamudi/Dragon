import DragonKit
import DragonSim
import Foundation

/// One rehearsed flight with its pass marks. What only the simulator can do (kill this program, switch the satellites off,
/// make wind, press a button on a laptop) is done by ios/Tools/sitl_sessions.py when it reads the name of a phase.
struct Session {
    let name: String
    var setUp: (inout FlightSettings) -> Void = { _ in }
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

    /// From power-on until the first shot.
    func takeOff(_ mission: Mission = .shot(ShotRequest(.follow))) throws {
        try getReady(mission)
        try start()
        guard try rig.run(until: 90, { self.director.state.isSteering }) else {
            throw SessionFailure(description: "No take-off: \(director.state.name), \(rig.crew.said.suffix(3)), \(rig.texts.suffix(4).map(\.1))")
        }
        check("takes off", rig.height > (small ? 2 : 4), "height \(short(rig.height)) m, \(said("I see you.") ? "person found" : "nobody found")")
        numbers["pack_mohm"] = rounded((director.gauge.resistance ?? .nan) * 1000, 1)
    }

    func getReady(_ mission: Mission = .shot(ShotRequest(.follow))) throws {
        director.choose(mission)
        guard try rig.run(until: 120, { self.director.state == .ready }) else {
            throw SessionFailure(description: "Not ready to start: " + blocked.map { "\($0.id.title): \($0.text)" }.joined(separator: "; "))
        }
        numbers["ready_after_s"] = rounded(rig.world.boot, 1)
    }

    func start() throws {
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

    /// After every session: rules P3 and P4.
    func checkAudit() {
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
        try f.takeOff()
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
    // The built-in plan "show time" from the button on the screen to the landing.
    Session(name: "plan") { f in
        let plan = FlightPlan.showTime(f.rig.settings.drone)
        try f.takeOff(.plan(plan))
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
    // Follow somebody who walks and rests, until the app ends the flight because of the battery.
    Session(name: "endurance") { f in
        try f.takeOff()
        var legs: [(after: Double, speed: Double, heading: Double)] = []
        for i in 0..<60 { legs += [(Double(i) * 30, Flight.walking, Double(i % 4) * 90), (Double(i) * 30 + 14, 0, Double(i % 4) * 90)] }
        f.rig.walk(legs)
        let began = f.rig.now
        f.rig.resetCounts()
        let ended = try f.rig.run(until: 1500) { !f.director.state.isSteering || f.director.returning != nil }
        f.measured(f.rig.now - began)
        f.numbers["filming_min"] = rounded((f.rig.now - began) / 60)
        f.numbers["used_mah_when_returning"] = rounded(f.rig.client.telemetry.usedMAh ?? .nan, 0)
        let cause = f.director.returning?.cause ?? f.director.landingCause
        f.check("the app ends the flight because of the battery", ended && cause == .battery, "\(cause) after \(f.short((f.rig.now - began) / 60)) min: \(f.rig.crew.said.last ?? "")")
        try f.expectLanding(within: 180)
        f.numbers["used_mah_at_the_end"] = rounded(f.rig.client.telemetry.usedMAh ?? .nan, 0)
        f.check("before the flight controller has to", !f.rig.texts.contains { $0.1.contains("Battery Failsafe") || $0.1.contains("attery is low") },
                "used \(Int(f.rig.client.telemetry.usedMAh ?? 0)) mAh")
    },
]

extension Flight {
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
        try f.rig.say("dragon follow me")
        try f.rig.run(20)
        f.check("flies again when told so", f.director.state == .flying(.shot) && f.rig.mode == .guided && f.rig.distance < (f.small ? 7 : 16),
                "\(f.director.state.name), \(f.short(f.rig.distance)) m away")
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
    // The worst moment for the phone to die: after a long walk over new ground, a second before the app would turn back for the
    // sake of the flight controller's way home. The driver kills this program and measures what is left in the battery.
    Session(name: "last moment", setUp: wide) { f in
        try f.takeOff()
        f.rig.walkSpiral(Flight.walking, step: f.small ? 8 : 20)
        let began = f.rig.now
        var since: Double?, path = 0.0, last = f.place
        let there = try f.rig.run(until: 1500) {
            (path, last) = (path + (f.place - last).length, f.place)
            since = f.director.secondsToSpare ?? 1 < 0 ? since ?? f.rig.now : nil
            return since.map { f.rig.now - $0 >= 2 } ?? false || f.director.state != .flying(.shot) || f.director.returning != nil
        }
        f.check("films until a second before the way back gets too long", there && f.director.state == .flying(.shot) && f.director.returning == nil,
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
    // P7: a landing in as much wind as the drone is allowed to fly in.
    Session(name: "landing in wind") { f in
        try f.takeOff()
        try f.rig.run(15)
        try f.rig.say("dragon land")
        let off = try f.rig.run(until: 60) { f.director.state == .landed }
        let seconds = f.rig.texts.last { $0.1.hasPrefix("SIM Hit ground") }.map { f.rig.now - $0.0 } ?? .nan
        f.numbers["motors_off_after_s"] = rounded(seconds, 1)
        f.check("stops its motors on the ground", off && seconds < 10, "\(f.short(seconds)) s after touching it")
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
        let cause = f.director.returning?.cause ?? f.director.landingCause
        f.check("ends the flight because of the wind", turned && cause == .wind, "\(cause) after \(f.short(f.rig.now - began)) s: \(f.rig.crew.said.last ?? "")")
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
    // The first flight of all: up to one metre, twenty seconds there, and down again.
    Session(name: "hop") { f in
        try f.getReady(.hop)
        try f.start()
        guard try f.rig.run(until: 60, { f.director.state == .takingOff }) else {
            throw SessionFailure(description: "No take-off: \(f.director.state.name), \(f.rig.crew.said.suffix(3))")
        }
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
        let from = f.place
        try f.rig.run(1.9)
        let went = (f.place - from).horizontal
        f.numbers["went_on_m"] = rounded(went)
        f.check("stops", near && went < (f.small ? 1.5 : 2.5), "\(f.short(went)) m farther on, \(f.short(f.rig.clearance)) m from the wall")
        let comes = try f.rig.run(until: 5) { f.said("The scanner is silent. I am coming back to land.") }
        f.check("says why it comes back", comes, f.rig.crew.said.last ?? "")
        try f.expectLanding(within: 200)
        f.checkObstacles()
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
        f.check("ends in a safe place", f.director.state.isSteering, "\(f.director.state.name): \(f.rig.crew.said.suffix(2))")
        try f.landByVoice()
    },
]

extension Flight {
    func checkObstacles() {
        numbers["clearance_m"] = rounded(rig.clearance)
        let least = small ? 0.35 : 0.5
        check("touches nothing", rig.clearance > least, "\(short(rig.clearance)) m between the drone's middle and the nearest surface (mark \(short(least)) m)")
    }
}

let sessions = filming + flights + failures + starts + obstacles
