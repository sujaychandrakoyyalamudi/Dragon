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

extension StartStep {
    /// For the program that plays the owner's hand at the stop switch.
    var name: String {
        switch self {
        case .stepBack: return "stepBack"
        case .waitForSign: return "waitForSign"
        case .count: return "count"
        }
    }
}

func rounded(_ x: Double, _ digits: Int = 2) -> Any {
    guard x.isFinite else { return NSNull() }
    let k = pow(10, Double(digits))
    return (x * k).rounded() / k
}

/// The app's own check of the flight controller's settings, but for some that this rehearsal has changed on purpose.
private final class CheckerWithExceptions: SettingsChecker {
    private let real: ParameterGuard, differ: [String: Double]

    init(_ real: ParameterGuard, _ differ: [String: Double]) { (self.real, self.differ) = (real, differ) }

    func check(_ wanted: ParameterSet, mayWrite: Bool, _ done: @escaping (ParameterGuard.Result) -> Void) {
        real.check(wanted.with(differ), mayWrite: mayWrite, done)
    }
    func use(_ values: [String: Double], otherwise files: ParameterSet, _ done: @escaping (Bool) -> Void) { real.use(values, otherwise: files, done) }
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
    /// Velocity commands get lost on the way; everything else arrives.
    var losesVelocities = false
    /// So many answers to the command to take off still get lost on their way to the phone.
    var losesTakeOffAnswers = 0
    /// Seconds for which the drone flew and the app took it for one on the ground.
    private(set) var unattended = 0.0
    /// What the app has sent, for rules P3 and P4.
    private(set) var audit = Audit()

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

    /// `scanner`, `ring`, `depth`: the drone has these sensors, and the phone a depth camera. `air`: how far they see in this light.
    /// `differ`: settings that the flight controller has on purpose for this rehearsal.
    init(_ settings: FlightSettings, scanner: Bool, ring: Bool, depth: Bool, air: SimLinkBoard.Air, host: String, port: Int, people: [SimPerson],
         obstacles: [SimObstacle] = [], model: SimCameraModel, seed: UInt64, plans: [FlightPlan] = [], differ: [String: Double] = [:], log: FlightLog) throws {
        self.settings = settings
        let link = try TCPTransport.connect(host: host, port: port, timeout: 10)
        self.link = link
        let outbox = Outbox()
        client = AutopilotClient(writer: LinkWriter { bytes, kind in outbox.waiting.append((bytes, kind)) })
        self.outbox = outbox
        // The link board is wired to the flight controller: no radio in between.
        world = SimWorld(settings.drone, people, model, board: LinkWriter(system: 1, component: 196) { bytes, _ in try? link.send(bytes) }, seed: seed)
        world.obstacles = obstacles
        (world.board.scannerFitted, world.board.ringFitted, world.board.air) = (scanner, ring, air)
        world.phone.depthReach = depth ? 5 : nil
        radio = SimRadio(seed: seed)
        let clock = ClockBox()
        self.clock = clock
        let checker = CheckerWithExceptions(ParameterGuard(client.parameters), differ)
        guard let d = Director(autopilot: client, checker: checker, camera: crew, announcer: crew, settings: settings, log: log,
                               clock: { clock.now }) else { throw SessionFailure(description: "The core does not fit this build.") }
        director = d
        d.simulated = true
        d.plans = plans
        client.onState = { [unowned d] in d.vehicle($0) }
        client.onText = { [weak self, unowned d] t in
            self?.texts.append((clock.now, t.text))
            d.text(t)
        }
        d.sensorLayout(world.board.mounts, world.board.scannerMount)
        d.sensorHealth(world.board.health)
        d.confirmRemoteID(true)
        (phone.place, phone.altitude, phone.light, phone.hasDepth) = (GeoPoint(latitude: 40, longitude: -100), 0, air.light, depth)
        d.phone(phone)
        d.connected()
    }

    /// What the app is told about the phone.
    var phone = PhoneStatus() { didSet { director.phone(phone) } }

    private final class Outbox { var waiting: [(bytes: [UInt8], kind: FrameKind)] = [] }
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
        if losesTakeOffAnswers > 0, f.decode(MAV.CommandAck.self)?.command == MAV.Cmd.navTakeoff { return losesTakeOffAnswers -= 1 }
        radio.toPhone(f, now)
    }

    private func advance(_ f: MAVFrame) throws {
        now = Self.clockOffset + world.boot
        clock.now = now
        radio.arrivedAtPhone(now).forEach { client.receive($0, at: now) }
        world.step(now, director)
        clearance = world.obstacles.map { $0.clearance(world.motion.position) }.min().map { min($0, clearance) } ?? clearance
        if now >= nextTick {
            nextTick = max(nextTick + 0.05, now)
            client.tick(now)
            if !isStalled {
                director.tick()
                count()
            }
        }
        for (bytes, kind) in outbox.waiting {
            audit.add(bytes)
            if !losesVelocities || kind != .velocity { radio.toDrone(bytes, now) }
        }
        outbox.waiting.removeAll()
        for bytes in radio.arrivedAtDrone(now) { try link.send(bytes) }
        if now >= nextClock {
            nextClock = now + 0.05
            print("T \(world.boot)")
            fflush(stdout)
        }
        if now >= nextReport { report() }
        if airborne == nil, director.state.isInAir { airborne = now }
        if height > 0.3, client.telemetry.armed, director.state.isAtRest || director.state == .arming { unattended += 0.01 }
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

    /// The heartbeats of the flight controller name its mode.
    var mode: FlightMode? { client.telemetry.mode }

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

    func stand() { walk([(0, 0, degrees(person.heading))]) }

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

    /// Rounds that grow, always over new ground.
    func walkSpiral(_ speed: Double, step: Double, legs: Int = 40) {
        world.phone.people[world.phone.subject].legs = SimPerson.spiral(from: now, speed: speed, step: step, legs: legs)
    }

    /// How often the core has held back because of somebody else, and for how long in all, s. Less than a second in between is the same time.
    private(set) var heldForOthers = (times: 0, seconds: 0.0)
    private var heldAt = -Double.infinity

    private func count() {
        guard director.state.isSteering else { return }
        if director.command.limits.contains(.bystander) {
            if now - heldAt > 1 { heldForOthers.times += 1 }
            heldForOthers.seconds += 0.05
            heldAt = now
        }
        if let sky = director.sky { overSky = max(overSky ?? -.infinity, height + person.position.z - sky) }
        for (flag, name) in [(CoreCommand.Limits.minDistance, "keep-out"), (.maxDistance, "largest distance"), (.height, "height"), (.ceiling, "ceiling"),
                             (.geofence, "area"), (.speed, "speed"), (.ground, "ground"), (.obstacle, "obstacle"), (.tilt, "wind")]
        where director.command.limits.contains(flag) { limits[name, default: 0] += 0.05 }
    }

    func resetCounts() {
        world.phone.resetScore()
        limits = [:]
        clearance = .infinity
    }

    /// In careful mode: how far the drone has been above the height up to which its owner has looked (counted from the person's feet), m; below 0 = never.
    private(set) var overSky: Double?

    /// Smallest distance between the middle of the drone and the surface of an obstacle, m.
    private(set) var clearance = Double.infinity

    /// Twice a second, for whoever watches from outside: also the last known truth when this process is killed.
    private func report() {
        nextReport = now + 0.5
        let p = person.position, m = world.motion.position, w = director.wind
        roundTrip = client.clock.uncertainty.map { 2 * $0 }
        emit("world", ["t": rounded(world.boot, 3), "state": director.state.name, "step": director.startStep?.name ?? "", "person": [p.x, p.y, p.z].map { rounded($0) }, "drone": [m.x, m.y, m.z].map { rounded($0) },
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

/// What has left the app for the flight controller.
struct Audit {
    private var parser = MAVLinkParser()
    /// Frames per message number.
    private(set) var frames: [UInt32: Int] = [:]
    private(set) var fastest = SpeedLimit(horizontal: 0, climb: 0, sink: 0)
    /// Commands that send the drone to a position, or fly it in any other way than by velocity.
    private(set) var positionCommands = 0
    /// The flight modes that were asked for.
    private(set) var modes: [UInt32] = []
    /// How often the motors were to stop whatever the flight controller thinks of it (rule P7).
    private(set) var forcedStops = 0

    mutating func add(_ bytes: [UInt8]) {
        var new: [MAVFrame] = []
        parser.feed(bytes) { new.append($0) }
        for f in new {
            frames[f.message, default: 0] += 1
            if let m = f.decode(MAV.SetPositionTargetLocalNed.self) {
                let mask = MAV.PositionTargetMask.self, noPosition = mask.xIgnore | mask.yIgnore | mask.zIgnore
                if m.typeMask & noPosition != noPosition { positionCommands += 1 }
                fastest.horizontal = max(fastest.horizontal, Double(hypot(m.vx, m.vy)))
                fastest.climb = max(fastest.climb, -Double(m.vz))
                fastest.sink = max(fastest.sink, Double(m.vz))
            } else if [UInt32(82), 84, 86, 70].contains(f.message) {      // attitude and position targets, stick positions
                if f.message != MAV.SetPositionTargetLocalNed.id { positionCommands += 1 }
            } else if let m = f.decode(MAV.CommandLong.self) {
                if m.command == MAV.Cmd.doSetMode { modes.append(UInt32(m.param2)) }
                if m.command == MAV.Cmd.componentArmDisarm, m.param1 == 0, m.param2 == 21196 { forcedStops += 1 }
            }
        }
    }
}
