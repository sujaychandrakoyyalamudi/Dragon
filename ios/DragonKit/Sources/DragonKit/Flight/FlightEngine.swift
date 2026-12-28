import Foundation

/// A copy of everything the screens show, made a few times a second.
public struct FlightStatus: Sendable {
    public enum Connection: Equatable, Sendable {
        case off
        /// Not connected yet, or not any more, and why.
        case searching(String)
        case on
    }

    public var connection = Connection.off
    public var state = FlightState.disconnected
    public var gates: [Gate] = []
    /// How far the start has come; nil = the owner has not stepped back yet, or the drone flies.
    public var startStep: StartStep?
    /// How far away the person has to be when the motors start, m.
    public var startDistance = 0.0
    public var mission = Mission.shot(ShotRequest(.follow))
    /// What the drone is doing, in a few words.
    public var activity = ""
    public var telemetry = Telemetry()
    /// 0...1; minutes until the drone has to come back.
    public var charge, minutesLeft: Double?
    /// From the drone to the person, m.
    public var distance: Double?
    public var tracking = TrackStatus.idle
    /// nil on the ground.
    public var wind: WindGauge.Strength?
    /// How fast the drone swung in its last hover, degrees per second; see `SwingGauge`.
    public var swing: Double?
    /// What its last hover took, as the current of a half-used pack, A; see `Pack.hover` for the model's.
    public var hoverCurrent: Double?
    public var isFilming = false
    /// What the drone hears from the stop switch; nil = the flight controller has not reported it lately.
    public var stopSwitch: StopSwitch?
    /// It has been used in this flight.
    public var stopped: StopSwitch?
    /// Careful mode: how high above the person's feet the drone goes, and up to where the sky has to be free there, m; nil = open field.
    public var ceiling, sky: Double?
    /// The last sentences, newest at the end.
    public var spoken: [String] = []
    public var remoteIDConfirmed = false

    // The link board
    public var info: LinkInfo?
    public var board: LinkStatus?
    public var boardProblem: String?

    /// The tools are open: the flight logic rests.
    public var maintenance = false
    public var setUp: FlightControllerSetup.Step?
    /// Last text of the flight controller.
    public var text: StatusText?
    /// Longest time without a word from the flight controller since the connection was made, s.
    public var longestSilence = 0.0

    public init() {}
}

/// Runs the flight logic in real time: everything on one queue, twenty rounds a second. It owns the connection to the drone,
/// the flight controller's client and the Director; camera, voice and screens reach them through `perform`.
public final class FlightEngine: @unchecked Sendable {
    /// Everything about the flight happens here, never on the main thread: a busy screen must not hold up the drone.
    public let queue = DispatchQueue(label: "dragon.flight", qos: .userInteractive)
    /// Called on the queue, five times a second.
    public var onStatus: ((FlightStatus) -> Void)?

    private let clock: () -> Double
    private let client: AutopilotClient
    private let director: Director
    private let radio: Radio
    private var timer: DispatchSourceTimer?
    private var status = FlightStatus()
    private var published = -Double.infinity
    private var setup: FlightControllerSetup?
    /// Counts the connections: what an old one still has to say does not matter.
    private var connection = 0
    /// When the link board last sent its status, or the connection was made.
    private var boardHeard = Double.infinity
    private var heard: Double?
    /// What the link board has been told about the ring of small sensors since the connection was made.
    private var toldRing: Bool?
    /// The board reports twice a second.
    static let boardPatience = 5.0

    /// Where the frames go; changes with the connection.
    private final class Radio { var transport: Transport? }

    /// Seconds as in `CACurrentMediaTime()`, the clock of the camera and of the motion sensors.
    public static var uptime: Double { ProcessInfo.processInfo.systemUptime }

    /// Nil only if the app was built with a core that does not fit.
    public init?(_ settings: FlightSettings, camera: CameraControl, announcer: Announcer, log: FlightLog = FlightLog(),
                 clock: @escaping () -> Double = { FlightEngine.uptime }) {
        let radio = Radio(), client = AutopilotClient(writer: LinkWriter { bytes, kind in radio.transport?.send(bytes, kind) })
        guard let d = Director(autopilot: client, checker: ParameterGuard(client.parameters), camera: camera, announcer: announcer, settings: settings,
                               log: log, clock: clock) else { return nil }
        (self.radio, self.client, director, self.clock) = (radio, client, d, clock)
        client.onState = { [weak d] in d?.vehicle($0) }
        client.onText = { [weak self] t in
            self?.status.text = t
            self?.director.text(t)
        }
    }

    deinit {
        timer?.cancel()
        radio.transport?.stop()
    }

    // --------------------------------------------------------------------------------------- the connection

    /// Connects to the drone and stays connected. `simulated`: the flight controller is a simulator, which lacks some parts.
    public func connect(_ transport: Transport, simulated: Bool = false) {
        queue.async { [self] in
            drop()
            director.simulated = simulated
            radio.transport = transport
            status.connection = .searching("Searching for the drone …")
            let mine = connection
            transport.start(on: queue) { [weak self] e in if self?.connection == mine { self?.receive(e) } }
            guard timer == nil else { return }
            let t = DispatchSource.makeTimerSource(flags: .strict, queue: queue)
            t.schedule(deadline: .now(), repeating: .milliseconds(50), leeway: .milliseconds(1))
            t.setEventHandler { [weak self] in self?.tick() }
            t.resume()
            timer = t
        }
    }

    /// Only for a drone on the ground: one in the air would lose its pilot.
    public func disconnect() {
        queue.async { [self] in
            guard !director.state.isInAir else { return }
            drop()
            status.connection = .off
        }
    }

    private func drop() {
        connection += 1
        radio.transport?.stop()
        radio.transport = nil
        lost()
    }

    private func lost() {
        client.reset()
        (status.board, status.info, status.boardProblem, status.text, boardHeard) = (nil, nil, nil, nil, .infinity)
        director.disconnected()
    }

    private func receive(_ e: LinkEvent) {
        let now = clock()
        switch e {
        case .connected:
            client.reset()
            // Together with a simulator there is no link board.
            (status.connection, boardHeard) = (.on, director.simulated ? .infinity : now)
            (status.longestSilence, heard, toldRing) = (0, nil, nil)
            director.connected()
        case let .disconnected(why):
            if status.connection == .on { lost() }
            status.connection = .searching(why)
        case let .received(bytes):
            status.longestSilence = max(status.longestSilence, now - (heard ?? now))
            heard = now
            client.receive(bytes, at: now)
        case let .info(bytes):
            status.info = LinkInfo(bytes)
            if let i = status.info {
                director.board(i)
            } else if let v = LinkInfo.version(of: bytes) {
                status.boardProblem = v == LinkInfo.knownVersion ? "The link board sends an incomplete description. Update its software."
                    : "The link board speaks version \(v) of its protocol, this app version \(LinkInfo.knownVersion). "
                    + "Update \(v < LinkInfo.knownVersion ? "the board" : "the app")."
            }
        case let .status(bytes):
            guard let s = LinkStatus(bytes) else { return }
            (status.board, boardHeard) = (s, now)
            tellAboutRing(s)
            director.sensorHealth(status.boardProblem.map { SensorHealth(fault: $0) } ?? SensorHealth(s, hasRing: director.settings.hasRing))
        case let .ranges(bytes): RangeGrid(bytes).map(director.ranges)
        case let .scan(bytes): LinkScan(bytes).map(director.scan)
        }
    }

    /// The link board has to know whether there is a ring of small sensors, or it takes the missing ones for broken and keeps the
    /// drone on the ground. What the owner has said goes to it when it thinks otherwise.
    private func tellAboutRing(_ s: LinkStatus) {
        guard let has = director.settings.hasRing, has != (s.sensorsFitted != 0), has != toldRing, !s.flightControllerArmed else { return }
        toldRing = has
        let mine = connection
        configureBoard(.ring(fitted: has), save: true) { [weak self] r in
            guard let self, self.connection == mine, r != .ok else { return }
            // Without an answer, or while the motors are armed: once more with the next status.
            if r == nil || r == .armed {
                self.toldRing = nil
            } else {
                self.status.boardProblem = r == .unknownCommand ? "The link board does not know a drone without the ring of small sensors. Update its software." : r?.text
            }
        }
    }

    // ----------------------------------------------------------------------------------------------- rounds

    private func tick() {
        let now = clock()
        client.tick(now)
        if now - boardHeard > Self.boardPatience {
            boardHeard = now
            director.sensorHealth(SensorHealth(fault: "The link board does not report its sensors."))
        }
        // While the tools are open, the flight logic rests: a turning motor would look like a flight to it.
        if status.maintenance { setup?.tick(now) } else { director.tick() }
        if now - published >= 0.2 {
            published = now
            publish()
        }
    }

    private func publish() {
        let d = director
        (status.state, status.gates, status.startStep, status.startDistance, status.mission) = (d.state, d.gates, d.startStep, d.startDistance, d.mission)
        (status.telemetry, status.charge, status.minutesLeft) = (client.telemetry, d.gauge.charge, d.secondsLeft.map { $0 / 60 })
        (status.distance, status.tracking, status.isFilming) = (d.distance, d.subject.status, d.isFilming)
        (status.wind, status.swing, status.hoverCurrent) = (d.state.isInAir ? d.wind.wind : nil, d.swing.swing, d.gauge.hoverCurrent)
        (status.stopSwitch, status.stopped) = (client.telemetry.stopSwitchNow(clock()), d.stopped)
        (status.ceiling, status.sky) = (d.ceiling, d.sky)
        status.activity = d.activity
        status.spoken = d.spoken.suffix(20).map(\.text)
        status.remoteIDConfirmed = d.remoteIDConfirmed
        status.setUp = setup?.step
        onStatus?(status)
    }

    /// For everything that camera, voice and screens have to tell the flight logic, or want to know from it.
    public func perform(_ work: @escaping (Director) -> Void) { queue.async { [director] in work(director) } }

    // ------------------------------------------------------------------------------------------------ tools

    /// Opens or closes the tools. They stay closed while the drone flies or starts; `done` says whether they are open now.
    public func useTools(_ on: Bool, _ done: @escaping (Bool) -> Void = { _ in }) {
        queue.async { [self] in
            if on, director.state.isInAir || director.state == .arming { return done(false) }
            if on == status.maintenance { return done(on) }
            if on { director.cancelStart() } else { setup = nil }
            status.maintenance = on
            if !on { director.recheck() }
            done(on)
        }
    }

    /// Writes all settings into the flight controller; `FlightStatus.setUp` shows how far it is. `keepTuning`: leave alone what was
    /// adjusted on the real drone.
    public func setUpFlightController(_ settings: ParameterSet, keepTuning: Bool) {
        queue.async { [self] in
            guard status.maintenance, setup?.isFinished ?? true else { return }
            setup = FlightControllerSetup(client, settings, keepTuning: keepTuning)
            setup?.start(clock())
        }
    }

    /// Turns one motor for two seconds. Propellers off! Only while the tools are open.
    public func testMotor(_ number: Int, _ done: @escaping (CommandOutcome) -> Void) {
        queue.async { [self] in
            guard status.maintenance, setup?.isFinished ?? true else { return done(.refused(MAV.Result.temporarilyRejected)) }
            client.testMotor(number, done)
        }
    }

    /// Points the camera's cradle somewhere, rad above the horizon. Only while the tools are open.
    public func testCradle(_ elevation: Double) {
        queue.async { [self] in if status.maintenance { client.tiltCamera(to: elevation) } }
    }

    /// Settings of the link board. It refuses them while the motors are armed. `done` runs on the queue.
    public func configureBoard(_ command: LinkCommand, save: Bool = false, _ done: @escaping (LinkResult?) -> Void) {
        queue.async { [self] in
            guard let t = radio.transport else { return done(nil) }
            t.configure(command, save: save, done)
        }
    }
}
