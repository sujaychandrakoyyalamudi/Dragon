import DragonKit
import DragonSim
import Foundation

/// One rehearsed flight with its pass marks.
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
    /// Speed and side of the square that the person walks.
    static let walking = 1.4, running = 3.5

    init(_ rig: Rig) { (self.rig, small) = (rig, rig.settings.drone == .small) }

    var director: Director { rig.director }

    func check(_ name: String, _ ok: Bool, _ detail: String) {
        checks.append(["name": name, "ok": ok, "detail": detail])
        emit("check", ["name": name, "ok": ok, "detail": detail])
    }

    /// Tells the program that runs the weather where we are.
    func phase(_ name: String) { emit("phase", ["name": name, "t": rounded(rig.world.boot, 3)]) }

    /// From power-on to the first shot.
    func takeOff(_ mission: Mission = .shot(ShotRequest(.follow))) throws {
        director.choose(mission)
        guard try rig.run(until: 120, { self.director.state == .ready }) else {
            throw SessionFailure(description: "Not ready to start: " + director.gates.filter(\.stopsFlight).map { "\($0.id.title): \($0.text)" }.joined(separator: "; "))
        }
        numbers["ready_after_s"] = rounded(rig.world.boot, 1)
        try rig.say("dragon take off")
        try rig.run(1)
        try rig.say("dragon yes")
        guard try rig.run(until: 90, { self.director.state.isSteering }) else {
            throw SessionFailure(description: "No take-off: \(director.state.name), \(rig.crew.said.suffix(3)), \(rig.texts.suffix(4).map(\.1))")
        }
        check("takes off", rig.height > 1.5, "height \(short(rig.height)) m, \(rig.crew.said.contains("I see you.") ? "person found" : "nobody found")")
        numbers["pack_mohm"] = rounded((director.gauge.resistance ?? .nan) * 1000, 1)
    }

    func short(_ x: Double) -> String { String(format: "%.2f", x) }

    /// Lets the wind and the person get going, then measures.
    func measure(settle: Double = 15, _ seconds: Double) throws {
        phase("filming")
        try rig.run(settle)
        rig.resetCounts()
        phase("measuring")
        try rig.run(seconds)
        phase("measured")
        for (k, v) in rig.filming { numbers[k] = v }
        numbers["measured_s"] = seconds
        numbers["state_at_end"] = director.state.name
    }

    /// Pass marks for filming.
    func checkFilming(framing: Double, distance: Double?) {
        let s = rig.world.phone.score, off = SimScore.percentile(s.distance.map(abs), 0.95), angle = SimScore.percentile(s.framing, 0.95)
        check("keeps on filming", director.state == .flying(.shot), "\(director.state.name): \(rig.crew.said.last ?? "")")
        check("person in the picture", s.outside == 0 && s.pictures > 0, "outside in \(s.outside) of \(s.pictures) pictures, partly cut off in \(s.cut)")
        check("framing", angle <= framing, "95 % of the pictures within \(short(angle))° (mark \(short(framing))°)")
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
        check("lands and stops its motors", done && !rig.client.telemetry.armed, "\(director.state.name), \(short(rig.distance)) m from the person")
    }

    var result: [String: Any] {
        numbers["said"] = rig.crew.said
        numbers["autopilot_texts"] = rig.texts.filter { $0.1.contains("ailsafe") || $0.1.contains("rash") || $0.1.contains("rror") }.map(\.1)
        return ["checks": checks, "numbers": numbers, "passed": !checks.isEmpty && checks.allSatisfy { $0["ok"] as? Bool == true }]
    }
}

let sessions: [Session] = [
    Session(name: "walk") { f in
        try f.takeOff()
        f.rig.walkSquare(Flight.walking, side: 20, for: 200)
        try f.measure(60)
        f.checkFilming(framing: f.small ? 4 : 4, distance: f.small ? 2 : 3)
        try f.landByVoice()
    },
    Session(name: "run") { f in
        try f.takeOff()
        f.rig.walkSquare(Flight.running, side: 35, for: 200)
        try f.measure(60)
        f.checkFilming(framing: 6, distance: f.small ? 4 : 5)
        try f.landByVoice()
    },
    Session(name: "orbit") { f in
        try f.takeOff()
        try f.rig.say("dragon orbit right")
        try f.measure(60)
        f.checkFilming(framing: 4, distance: f.small ? 2 : 3)
        try f.landByVoice()
    },
    Session(name: "dronie") { f in
        try f.takeOff()
        f.phase("filming")
        try f.rig.run(10)
        f.rig.resetCounts()
        f.phase("measuring")
        for _ in 0..<2 {
            try f.rig.say("dragon dronie")
            guard try f.rig.run(until: 40, { f.rig.crew.said.last == "Dronie done." }) else { break }
            try f.rig.run(4)
            f.numbers["farthest_m"] = rounded(f.rig.distance)
            f.numbers["highest_m"] = rounded(f.rig.height)
            try f.rig.say("dragon follow me")
            try f.rig.run(8)
        }
        f.phase("measured")
        for (k, v) in f.rig.filming { f.numbers[k] = v }
        f.checkFilming(framing: 6, distance: nil)
        f.check("dronie comes to its end twice", f.rig.crew.said.filter { $0 == "Dronie done." }.count == 2, "")
        try f.landByVoice()
    },
]
