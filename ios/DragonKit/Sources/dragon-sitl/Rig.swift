import DragonKit
import DragonSim
import Foundation

struct SessionFailure: Error, CustomStringConvertible {
    let description: String
}

/// Lines for the program that started us: one JSON object each. Flushed at once, because it waits for some of them.
func emit(_ kind: String, _ fields: [String: Any] = [:]) {
    var line = fields
    line["kind"] = kind
    guard let data = try? JSONSerialization.data(withJSONObject: line, options: [.sortedKeys]) else { return }
    FileHandle.standardOutput.write(data + [10])
}

func rounded(_ x: Double, _ digits: Int = 2) -> Any {
    guard x.isFinite else { return NSNull() }
    let k = pow(10, Double(digits))
    return (x * k).rounded() / k
}

/// The app's flight logic, connected to ArduCopter in the simulator, in step with the simulator's clock.
///
/// The app's parts are the real ones: MAVLink client, parameter guard, core and Director. What stands in for hardware is in
/// DragonSim: person, camera, cradle, obstacle board and Bluetooth delay.
final class Rig {
    let settings: FlightSettings
    let client: AutopilotClient
    let world: SimWorld
    let crew = SimCrew()
    let director: Director
    let grammar = VoiceGrammar()

    /// Phone time. The phone's clock differs from the flight controller's.
    private(set) var now = 1000.0
    private static let clockOffset = 1000.0
    /// The app hangs: Bluetooth and everything else around it go on, but the flight logic does not get its turn.
    var isStalled = false

    private let link: TCPTransport
    private var radio: SimRadio
    private var parser = MAVLinkParser()
    private var frames: ArraySlice<MAVFrame> = []
    private var nextTick = 0.0, nextReport = 0.0, nextClock = 0.0
    private(set) var limits: [String: Double] = [:]
    private(set) var texts: [(Double, String)] = []
    /// Round trips of the clock messages, s: what a command really takes to the flight controller and back.
    private(set) var roundTrip: Double?
    /// Counted from the first moment in the air.
    private(set) var airborne: Double?

    init(_ settings: FlightSettings, host: String, port: Int, people: [SimPerson], obstacles: [SimObstacle] = [], model: SimCameraModel, seed: UInt64,
         plans: [FlightPlan] = [], log: FlightLog) throws {
        self.settings = settings
        let link = try TCPTransport.connect(host: host, port: port, timeout: 10)
        self.link = link
        let outbox = Outbox()
        client = AutopilotClient(writer: LinkWriter { bytes, _ in outbox.waiting.append(bytes) })
        self.outbox = outbox
        // The link board is wired to the flight controller: no radio in between.
        world = SimWorld(people, model, board: LinkWriter(system: 1, component: 196) { bytes, _ in try? link.send(bytes) }, seed: seed)
        world.obstacles = obstacles
        radio = SimRadio(seed: seed)
        let clock = ClockBox()
        self.clock = clock
        guard let d = Director(autopilot: client, checker: ParameterGuard(client.parameters), camera: crew, announcer: crew, settings: settings, log: log,
                               clock: { clock.now }) else { throw SessionFailure(description: "The core does not fit this build.") }
        director = d
        d.simulated = true
        d.plans = plans
        client.onState = { [unowned d] in d.vehicle($0) }
        client.onText = { [weak self, unowned d] t in
            self?.texts.append((clock.now, t.text))
            d.text(t)
        }
        d.sensorLayout(SimLinkBoard.mounts, nil)
        d.sensorHealth(SensorHealth(fitted: 7))
        d.confirmRemoteID(true)
        d.phone(PhoneStatus())
        d.connected()
    }

    private final class Outbox { var waiting: [[UInt8]] = [] }
    private final class ClockBox { var now = 1000.0 }
    private let outbox: Outbox, clock: ClockBox

    // ----------------------------------------------------------------------------------------------- time

    /// One hundredth of a second of simulated time.
    func step() throws {
        while true {
            while let f = frames.popFirst() { if world.receive(f) { return try advance(f) } else { arrived(f) } }
            let bytes = try link.receive(timeout: 20)
            guard !bytes.isEmpty else { throw SessionFailure(description: "The simulator has stopped at \(now - Self.clockOffset) s.") }
            var new: [MAVFrame] = []
            parser.feed(bytes) { new.append($0) }
            frames = new[...]
        }
    }

    private func arrived(_ f: MAVFrame) {
        if f.message == MAV.SimState.id { return }      // the truth is not for the app
        radio.toPhone(f, now)
    }

    private func advance(_ f: MAVFrame) throws {
        now = Self.clockOffset + world.boot
        clock.now = now
        radio.arrivedAtPhone(now).forEach { client.receive($0, at: now) }
        world.step(now, director)
        if now >= nextTick {
            nextTick = max(nextTick + 0.05, now)
            client.tick(now)
            if !isStalled {
                director.tick()
                count()
            }
        }
        for bytes in outbox.waiting { radio.toDrone(bytes, now) }
        outbox.waiting.removeAll()
        for bytes in radio.arrivedAtDrone(now) { try link.send(bytes) }
        if now >= nextClock {
            nextClock = now + 0.05
            print("T \(world.boot)")
            fflush(stdout)
        }
        if now >= nextReport { report() }
        if airborne == nil, director.state.isInAir { airborne = now }
    }

    /// Nothing tells the time before the simulator has been asked for the truth.
    func start() throws {
        let ask = LinkWriter { [link] bytes, _ in try? link.send(bytes) }
        for (message, hz) in SimWorld.truth {
            ask.send(MAV.CommandLong(param1: Float(message), param2: Float(1e6 / hz), command: MAV.Cmd.setMessageInterval, targetSystem: 1, targetComponent: 1))
        }
        try step()
        (nextTick, nextReport, nextClock) = (now, now, now)
    }

    func run(_ seconds: Double) throws {
        let end = now + seconds
        while now < end { try step() }
    }

    @discardableResult
    func run(until seconds: Double, _ done: () -> Bool) throws -> Bool {
        let end = now + seconds
        while now < end {
            try step()
            if done() { return true }
        }
        return false
    }

    // --------------------------------------------------------------------------------------------- what for

    var person: SimPerson { world.phone.people[world.phone.subject] }
    var distance: Double { (world.motion.position - person.position).horizontal }
    var height: Double { -world.motion.position.z }
    var speed: Double { world.motion.velocity.horizontal }

    /// Words as the speech recogniser would hand them over.
    func say(_ words: String) throws {
        guard case let .command(intent)? = grammar.read(words) else { throw SessionFailure(description: "“\(words)” was not understood.") }
        director.command(intent, .voice)
    }

    /// Makes the person walk from now on.
    func walk(_ legs: [(after: Double, speed: Double, heading: Double)]) {
        world.phone.people[world.phone.subject].legs = legs.map { .init(now + $0.after, speed: $0.speed, heading: $0.heading) }
    }

    /// Rounds of a square, so that the person stays inside the drone's area.
    func walkSquare(_ speed: Double, side: Double, for seconds: Double, first heading: Double = 90) {
        var legs: [(after: Double, speed: Double, heading: Double)] = [], t = 0.0, h = heading
        while t < seconds {
            legs.append((t, speed, h))
            t += side / speed
            h += 90
        }
        walk(legs)
    }

    private func count() {
        guard director.state.isSteering else { return }
        for (flag, name) in [(CoreCommand.Limits.minDistance, "keep-out"), (.maxDistance, "largest distance"), (.height, "height"), (.ceiling, "ceiling"),
                             (.geofence, "area"), (.speed, "speed"), (.ground, "ground"), (.obstacle, "obstacle"), (.tilt, "wind")]
        where director.command.limits.contains(flag) { limits[name, default: 0] += 0.05 }
    }

    func resetCounts() {
        world.phone.resetScore()
        limits = [:]
    }

    /// Twice a second, for whoever watches from outside: also the last known truth when this process is killed.
    private func report() {
        nextReport = now + 0.5
        let p = person.position, m = world.motion.position, w = director.wind
        roundTrip = client.clock.uncertainty.map { 2 * $0 }
        emit("world", ["t": rounded(world.boot, 3), "state": director.state.name, "person": [p.x, p.y, p.z].map { rounded($0) }, "drone": [m.x, m.y, m.z].map { rounded($0) },
                       "wind": [w.wind.mean, w.wind.gust, w.air.mean, w.air.gust, degrees(w.direction)].map { rounded($0) }, "settled": w.isSettled])
    }

    /// How well the person was filmed since the last reset.
    var filming: [String: Any] {
        let s = world.phone.score, off = s.distance.map(abs), fps = world.phone.model.framesPerSecond
        func p(_ v: [Double], _ share: Double) -> Any { rounded(SimScore.percentile(v, share)) }
        return ["pictures": s.pictures, "framing_deg": [p(s.framing, 0.5), p(s.framing, 0.95), rounded(s.framing.max() ?? .nan)],
                "distance_m": [p(off, 0.5), p(off, 0.95), rounded(off.max() ?? .nan)], "outside_s": rounded(Double(s.outside) / fps), "cut_s": rounded(Double(s.cut) / fps),
                "lean_deg": [p(s.lean, 0.5), p(s.lean, 0.95), rounded(s.lean.max() ?? .nan)], "nearest_m": rounded(s.nearest),
                "limits_s": limits.mapValues { rounded($0, 1) }, "wind_estimate": [rounded(director.wind.wind.mean), rounded(director.wind.wind.gust)],
                "round_trip_ms": rounded((roundTrip ?? .nan) * 1000, 0)]
    }
}
