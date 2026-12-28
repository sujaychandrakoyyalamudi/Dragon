import DragonKit
import Foundation

/// Camera and voice of the app, written down instead of done.
public final class SimCrew: CameraControl, Announcer {
    public private(set) var photos = 0, bursts = 0
    public private(set) var filming = false
    public private(set) var said: [String] = []
    /// The loud tones of a count or a warning; true = the long one at the end of a count.
    public private(set) var beeps: [Bool] = []
    public var pictureAngle = 2 * atan(SimCameraModel().halfWidth)

    public init() {}

    public func takePhoto() { photos += 1 }
    public func takeBurst() { bursts += 1 }
    public func startVideo() { filming = true }
    public func stopVideo() { filming = false }
    public func say(_ text: String, urgent: Bool) { said.append(text) }
    public func beep(long: Bool) { beeps.append(long) }
}

/// A settings check that says what the test wants.
public final class SimChecker: SettingsChecker {
    public var result = ParameterGuard.Result.ok
    /// Whether the settings for one flight can be written, and whether that takes too long.
    public var takesValues = true, isSlow = false
    public private(set) var checks = 0
    /// Settings that differ from the files.
    public private(set) var values: [String: Double] = [:]
    /// What the flight controller does by itself.
    public var profile: ReturnProfile { ReturnProfile.allCases.first { $0.parameters["FS_GCS_ENABLE"] == values["FS_GCS_ENABLE"] } ?? .retrace }

    public init() {}

    public func check(_ wanted: ParameterSet, mayWrite: Bool, _ done: @escaping (ParameterGuard.Result) -> Void) {
        checks += 1
        if mayWrite { values = [:] }
        done(result)
    }

    public func use(_ new: [String: Double], otherwise files: ParameterSet, _ done: @escaping (Bool) -> Void) {
        if isSlow { return }
        values = takesValues ? new.filter { files[$0.key] != $0.value } : [:]
        done(takesValues)
    }
}

/// The whole app logic in the synthetic world: Director, simple drone, phone, person, obstacles and link board on one clock.
public final class SimFlight {
    public private(set) var director: Director
    public let drone: SimDrone
    public let phone: SimPhone
    public let board: SimLinkBoard
    public let crew = SimCrew()
    public let checker = SimChecker()
    public var obstacles: [SimObstacle] = []
    public private(set) var time = 0.0
    /// The app runs. False = it has crashed.
    public var appRuns = true
    /// Bluetooth between phone and drone.
    public var link = true {
        didSet {
            guard link != oldValue else { return }
            (drone.isMute, drone.isDeaf) = (!link, !link)
            link ? director.connected() : director.disconnected()
        }
    }
    /// For tests that watch every step.
    public var eachStep: (() -> Void)?
    /// The owner plays along: "land now" is on while they are at the drone, goes off when they have stepped back, and then both arms go up.
    public var ownerHelps = true { didSet { waitsSince = time } }
    private var lastStep: StartStep?
    private var waitsSince = 0.0

    private var nextTick = 0.0
    private let settings: FlightSettings

    /// The drone stands at the origin, nose north; the first person is the one to film.
    public init?(_ settings: FlightSettings, people: [SimPerson]? = nil, model: SimCameraModel = SimCameraModel(), ring: Bool = false, scanner: Bool = true,
                 seed: UInt64 = 1, core: Autonomy? = nil) {
        let away = settings.drone == .small ? 5.0 : 11.0
        drone = SimDrone(settings.drone, settings.battery)
        phone = SimPhone(people ?? [SimPerson(Vec3(away, 0, 0), [SimPerson.Leg(0, speed: 0, heading: 180)])], model, seed: seed)
        board = SimLinkBoard(settings.drone, writer: nil, seed: seed)
        (board.ringFitted, board.scannerFitted) = (ring, scanner)
        drone.stopRadio.landNow = true
        self.settings = settings
        let lines = Lines()
        guard let d = Self.makeDirector(drone, checker, crew, board, settings, core, FlightLog { lines.all.append($0) }) else { return nil }
        (director, self.lines) = (d, lines)
    }

    private final class Lines { var all: [String] = [] }
    private let lines: Lines
    /// What the app has written into the flight log.
    public var log: [String] { lines.all }

    private static func makeDirector(_ drone: SimDrone, _ checker: SimChecker, _ crew: SimCrew, _ board: SimLinkBoard, _ settings: FlightSettings,
                                     _ core: Autonomy?, _ log: FlightLog) -> Director? {
        let d = Director(autopilot: drone, checker: checker, camera: crew, announcer: crew, settings: settings, log: log, core: core, clock: { drone.time })
        d?.sensorLayout(board.mounts, board.scannerMount)
        d?.sensorHealth(board.health)
        d?.confirmRemoteID(true)
        d?.connected()
        return d
    }

    /// The app starts anew and knows nothing of what was before.
    public func restartApp() {
        guard let d = Self.makeDirector(drone, checker, crew, board, settings, nil, director.log) else { return }
        crew.stopVideo()        // the recording died with the app
        (director, appRuns) = (d, true)
    }

    private func playOwner() {
        guard ownerHelps else { return }
        let step = director.startStep
        if step != lastStep { (lastStep, waitsSince) = (step, time) }
        switch step {
        case .stepBack: if time - waitsSince > 1 { drone.stopRadio.landNow = false }
        case .waitForSign(nil) where time - waitsSince > 1.5:
            waitsSince = time
            director.gesture(.bothArmsUp)
        case .waitForSign: break
        case .count: break
        case nil: if [.checking, .preflight, .landed].contains(director.state) { drone.stopRadio.landNow = true }
        }
    }

    public func step() {
        playOwner()
        drone.whenSilent = settings.firstFlights || checker.profile == .land ? .land : checker.profile == .open ? .returnToLaunch : .smartReturn
        let dt = 0.01, news = drone.step(dt)
        time = drone.time
        defer { eachStep?() }
        guard appRuns else { return }
        if news, let s = drone.telemetry.state { director.vehicle(s) }
        board.armed = drone.armed
        let r = board.step(time, drone.motion, obstacles)
        r.grids.forEach(director.ranges)
        r.scan.map(director.scan)
        phone.step(time, dt, drone.motion, tilt: drone.tilt, obstacles, director)
        if time >= nextTick - 1e-9 {
            nextTick = time + 0.05
            director.tick()
        }
    }

    public func run(_ seconds: Double) {
        let end = time + seconds
        while time < end - 1e-9 { step() }
    }

    /// Runs until something is true; false = it did not happen in time.
    @discardableResult
    public func run(until seconds: Double, _ done: () -> Bool) -> Bool {
        let end = time + seconds
        while time < end {
            step()
            if done() { return true }
        }
        return false
    }

    /// From switching on to flying the mission. False = it did not come to that.
    public func takeOff(_ mission: Mission = .shot(ShotRequest(.follow))) -> Bool {
        director.choose(mission)
        guard run(until: 20, { self.director.state == .ready }) else { return false }
        director.begin()
        return run(until: 60) { self.director.state.isSteering }
    }
}
