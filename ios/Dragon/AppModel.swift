import DragonKit
import DragonSim
import SwiftUI

/// Connects camera, motion sensors, voice, Bluetooth and screens with the flight logic. All decisions about the flight are made in
/// DragonKit, on the engine's own queue; this class only carries things back and forth.
@MainActor final class AppModel: ObservableObject {
    /// Comes from the engine; only the tests of the screens put something in themselves.
    @Published var status = FlightStatus()
    /// The people in the last picture, for the screen.
    @Published private(set) var scene = PeopleInView()
    @Published private(set) var plans: [FlightPlan] = []
    @Published var settings: FlightSettings { didSet { settingsChanged(oldValue) } }
    @Published var lens = Camera.Lens(rawValue: UserDefaults.standard.string(forKey: "Lens") ?? "") ?? .wide { didSet { if lens != oldValue { lensChanged() } } }
    @Published private(set) var isRehearsing = false
    @Published private(set) var vibration: Double?
    @Published private(set) var load = PeopleFinder.Load()
    /// On what the camera looks at, lux.
    @Published private(set) var light: Double?
    /// Something to tell in a window.
    @Published var message: String?

    let engine: FlightEngine, log: FlightLog
    let camera = Camera(), motion = MotionSensor(), voice = Voice(), media = MediaStore(), phone = PhoneMonitor()
    private let finder = PeopleFinder(), bluetooth = BluetoothLink(), planStore = PlanStore(folder: Folders.plans)
    private let depth = LatestDepth(), real = Switch()
    private var timer: Timer?
    private var brightnessBefore: CGFloat?
    private var focusAt = 0.0
    private let isTesting = NSClassFromString("XCTestCase") != nil

    /// What the camera, or the rehearsal, saw last.
    struct PeopleInView: Sendable {
        var time = 0.0
        var people: [Detection] = []
        /// The person to film.
        var subject: Int?
        var geometry = CameraGeometry(width: 1920, height: 1080, fx: 1321, fy: 1321, cx: 960, cy: 540)
        var roll = 0.0, elevation = 0.0
    }

    init() {
        let stored = UserDefaults.standard.data(forKey: "Settings").flatMap(FlightSettings.stored) ?? FlightSettings(.small)
        settings = stored
        Folders.tidyLogs()
        log = (try? FlightLog(folder: Folders.logs)) ?? FlightLog()
        guard let e = FlightEngine(stored, camera: camera, announcer: voice, log: log) else { fatalError("This app was built with a core that does not fit it.") }
        engine = e
        plans = planStore.load()
        connectParts()
    }

    // ------------------------------------------------------------------------------------------- the wiring

    private func connectParts() {
        let engine = engine, finder = finder, motion = motion, depth = depth, camera = camera, real = real
        engine.onStatus = { [weak self] s in DispatchQueue.main.async { [weak self] in self?.show(s) } }
        engine.perform { [plans] in $0.plans = plans }

        // In a rehearsal all this comes from the simulated person instead.
        motion.onAttitude = { a in if real.isOn { engine.perform { $0.attitude(a) } } }
        camera.attitude = { motion.attitude(at: $0) }
        camera.onPicture = { p in
            if real.isOn, let m = motion.mounting { finder.look(at: p, m, roll: motion.attitude(at: p.time)?.roll ?? 0, gestures: true) }
        }
        camera.onDepth = { values, columns, rows, geometry, time in
            depth.set((values, columns, rows, geometry, time))
            guard real.isOn, let m = motion.mounting else { return }
            engine.perform { $0.depth(values, columns: columns, rows: rows, geometry, m, time: time) }
        }
        finder.depth = { depth.get() }
        finder.onPeople = { [weak self] time, people, arms, geometry in
            engine.perform { [weak self] d in
                let i = d.frame(time, people, raisedArms: arms), c = d.command
                finder.learn(.init(time: time, subject: i, height: i.map { people[$0].height }, status: d.subject.status, lock: d.locks,
                                   expected: d.isLocked ? (c.predictedX, c.predictedY) : nil, isUrgent: d.needsLooks, isStill: d.isStarting))
                DispatchQueue.main.async { [weak self] in self?.show(people, i, geometry, time) }
            }
        }
        finder.onGesture = { g in engine.perform { $0.gesture(g) } }

        camera.newClip = { Folders.name("Film", "mov", in: Folders.media) }
        camera.onClip = { [weak self] url, problem in DispatchQueue.main.async { [weak self] in
            self?.media.reload()
            if url == nil { self?.message = problem }
        } }
        camera.onPhoto = { [weak self] file, time in
            let good = MediaStore.store(photo: file, motion.attitude(at: time), drone: camera.drone, motion.mounting ?? .upright)
            DispatchQueue.main.async { [weak self] in
                self?.media.reload()
                if !good { self?.message = "The photo could not be stored. Is the iPhone full?" }
            }
        }
        voice.onCommand = { i in engine.perform { $0.command(i, .voice) } }
        voice.onStem = { p in engine.perform { $0.stem(p) } }
        updateVoice()
    }

    /// Called once the screen is there. Asks for the permissions one after the other.
    func start() {
        guard timer == nil, !isTesting else { return }
        motion.start()
        camera.start(lens)
        voice.start()
        phone.start()
        engine.connect(bluetooth)
        let t = Timer(timeInterval: 1, repeats: true) { [weak self] _ in MainActor.assumeIsolated { self?.everySecond() } }
        RunLoop.main.add(t, forMode: .common)
        timer = t
    }

    private func show(_ s: FlightStatus) {
        let wasInAir = status.state.isInAir
        status = s
        motion.isFlying = s.state.isInAir
        camera.note(drone: settings.drone.name, s.tracking, shot: s.state.isInAir ? s.activity : nil)
        // The phone hangs in the cradle before the drone gets its battery. It must not lock itself there: nobody should have to touch it then.
        UIApplication.shared.isIdleTimerDisabled = s.connection == .on || motion.mounting != nil
        if s.state.isInAir != wasInAir { dim(s.state.isInAir) }
        if wasInAir, !s.state.isInAir { settings.testFlights = false }
    }

    /// Nobody can read the screen in the air, and it warms the phone.
    private func dim(_ on: Bool) {
        if on {
            brightnessBefore = UIScreen.main.brightness
            UIScreen.main.brightness = 0.1
        } else if let b = brightnessBefore {
            UIScreen.main.brightness = b
            brightnessBefore = nil
        }
    }

    private func show(_ people: [Detection], _ subject: Int?, _ geometry: CameraGeometry, _ time: Double) {
        if let i = subject, time - focusAt > 1 {
            focusAt = time
            let p = geometry.pixel(people[i].centre.x, people[i].centre.y, motion.mounting ?? .upright)
            camera.expose(for: CGPoint(x: min(max(p.x / geometry.width, 0), 1), y: min(max(p.y / geometry.height, 0), 1)))
        }
        // In the air nobody looks: a few times a second is enough.
        guard !status.state.isInAir || time - scene.time > 0.3 else { return }
        let a = motion.attitude(at: time)
        scene = PeopleInView(time: time, people: people, subject: subject, geometry: geometry, roll: a?.roll ?? 0, elevation: a?.elevation ?? 0)
    }

    private func everySecond() {
        guard !isRehearsing else { return }
        var s = phone.status
        (s.mounting, s.cameraRunning, s.hasDepth) = (motion.mounting, camera.isRunning, camera.hasDepth)
        (s.vibration, s.voiceLink) = (motion.vibration, voice.headset != nil)
        if let light { s.light = light }
        if let m = s.mounting { camera.setMounting(m) }
        (vibration, load) = (s.vibration, finder.load)
        engine.perform { [s] in $0.phone(s) }
        camera.slowDown(s.heat >= .hot)
        // How far the laser sensors see depends on it.
        camera.light { [weak self] lux in
            guard let lux else { return }
            DispatchQueue.main.async { [weak self] in self?.light = lux }
        }
    }

    // -------------------------------------------------------------------------------------------- the owner

    var mayChange: Bool { !status.state.isInAir && status.state != .arming && status.state != .starting }

    private func settingsChanged(_ old: FlightSettings) {
        guard settings != old else { return }
        UserDefaults.standard.set(try? JSONEncoder().encode(settings), forKey: "Settings")
        engine.perform { [settings] in $0.change(settings) }
        updateVoice()
    }

    private func updateVoice() {
        voice.grammar = VoiceGrammar(planNames: plans.map(\.name), feet: settings.feet)
        voice.usesStem = settings.stemPresses
    }

    private func lensChanged() {
        UserDefaults.standard.set(lens.rawValue, forKey: "Lens")
        camera.start(lens)
    }

    func choose(_ m: Mission) { engine.perform { $0.choose(m) } }
    func begin() { engine.perform { $0.begin() } }
    func cancel() { engine.perform { $0.cancelStart() } }
    func touch(_ down: Bool) { engine.perform { $0.touch(down) } }
    func command(_ i: DragonKit.Intent) { engine.perform { $0.command(i, .screen) } }
    func confirmRemoteID(_ on: Bool) { engine.perform { $0.confirmRemoteID(on) } }

    /// The person at this place of the last picture is the one to film. Coordinates: tangents, as everywhere.
    func select(_ i: Int) {
        let s = scene
        engine.perform { $0.select(i, s.time, s.people) }
    }

    func release() { engine.perform { $0.release() } }

    // ----------------------------------------------------------------------------------------------- plans

    func save(_ plan: FlightPlan) {
        do { try planStore.save(plan) } catch { message = "The plan could not be stored: \(error.localizedDescription)" }
        plansChanged()
    }

    func delete(_ plan: FlightPlan) {
        try? planStore.delete(plan)
        plansChanged()
    }

    private func plansChanged() {
        plans = planStore.load()
        engine.perform { [plans] in $0.plans = plans }
        updateVoice()
    }

    /// What is wrong with a plan, as far as that is known at home.
    func problems(_ plan: FlightPlan) -> [PlanProblem] {
        plan.problems(settings, limits: settings.configuration(ObstacleFeed()), takeOff: status.telemetry.home?.point)
    }

    // ------------------------------------------------------------------------------------------ connections

    func connectDrone() {
        if isRehearsing { camera.start(lens) }
        (isRehearsing, real.isOn) = (false, true)
        engine.connect(bluetooth)
    }

    /// The simulator on a computer takes the place of the drone, and a simulated person that of the camera's pictures.
    func rehearse(host: String, port: Int) {
        let link = RehearsalLink(settings.drone, host: host, port: port)
        let geometry = PeopleInView().geometry
        link.onPicture = { [weak self] people, subject in
            let now = FlightEngine.uptime
            DispatchQueue.main.async { [weak self] in
                guard let self, self.isRehearsing else { return }
                self.scene = PeopleInView(time: now, people: people, subject: subject, geometry: geometry)
            }
        }
        (isRehearsing, real.isOn) = (true, false)
        camera.stop()
        engine.perform { link.attach($0) }
        engine.connect(link, simulated: true)
    }

    func forgetDrone() {
        engine.disconnect()
        BluetoothLink.forget()
    }
}

/// Something that several threads ask.
final class Switch: @unchecked Sendable {
    private let lock = NSLock()
    private var value = true

    var isOn: Bool {
        get {
            lock.lock()
            defer { lock.unlock() }
            return value
        }
        set {
            lock.lock()
            value = newValue
            lock.unlock()
        }
    }
}

/// The last picture of the LiDAR, for the thread that looks for people.
final class LatestDepth: @unchecked Sendable {
    typealias Map = (values: [Float], columns: Int, rows: Int, geometry: CameraGeometry, time: Double)
    private let lock = NSLock()
    private var map: Map?

    func set(_ m: Map) {
        lock.lock()
        map = m
        lock.unlock()
    }

    func get() -> Map? {
        lock.lock()
        defer { lock.unlock() }
        return map
    }
}
