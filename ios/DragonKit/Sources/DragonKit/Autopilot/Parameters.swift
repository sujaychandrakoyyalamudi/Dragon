import Foundation

/// Which of the two drones.
public enum Drone: String, Codable, CaseIterable, Sendable {
    case small = "S", large = "L"

    public var name: String { self == .small ? "Dragon-S" : "Dragon-L" }
}

/// Which pack is in the drone.
public enum BatteryType: String, Codable, CaseIterable, Sendable {
    case liion, lipo

    public func name(for drone: Drone) -> String {
        switch (drone, self) {
        case (.small, .liion): return "Li-ion 3000 mAh (long flights)"
        case (.small, .lipo): return "LiPo 1300 mAh (short, more power)"
        case (.large, .liion): return "Li-ion 4500 mAh (long flights)"
        case (.large, .lipo): return "LiPo 2200 mAh (wind, altitude)"
        }
    }
}

/// What the flight controller does by itself when the phone goes quiet, the battery runs low or a fence is broken.
public enum ReturnProfile: String, Codable, CaseIterable, Sendable {
    /// Fly back along its own path to the take-off point and land there.
    case retrace
    /// Fly straight to a home point that the app keeps near the person, and land there. For walks in open country.
    case open

    public var parameters: [String: Double] {
        switch self {
        case .retrace: return ["FS_GCS_ENABLE": 4, "BATT_FS_LOW_ACT": 4, "FENCE_ACTION": 5]
        case .open: return ["FS_GCS_ENABLE": 1, "BATT_FS_LOW_ACT": 2, "FENCE_ACTION": 1]
        }
    }
}

/// The settings a flight controller must have, for one drone, battery and return profile.
public struct ParameterSet: Equatable, Sendable {
    public struct Item: Equatable, Sendable {
        public var name: String
        public var value: Double
        public var tuned: Bool
    }

    /// In file order, each name once.
    public private(set) var items: [Item] = []

    public init(drone: Drone, battery: BatteryType, profile: ReturnProfile, simulated: Bool = false) {
        let f = ParameterFiles.self
        let files: [[ParameterLine]]
        switch (drone, battery) {
        case (.small, .liion): files = [f.common, f.dragonS, f.tuneS, f.batterySLiion]
        case (.small, .lipo): files = [f.common, f.dragonS, f.tuneS, f.batterySLipo]
        case (.large, .liion): files = [f.common, f.dragonL, f.tuneL, f.batteryLLiion]
        case (.large, .lipo): files = [f.common, f.dragonL, f.tuneL, f.batteryLLipo]
        }
        for line in files.joined() where !(simulated && Self.hardwareOnly.contains { line.name.hasPrefix($0) }) {
            set(line.name, line.value, tuned: line.tuned)       // later files override earlier ones
        }
        for (name, value) in profile.parameters.sorted(by: { $0.key < $1.key }) { set(name, value, tuned: false) }
    }

    private mutating func set(_ name: String, _ value: Double, tuned: Bool) {
        if let i = items.firstIndex(where: { $0.name == name }) {
            items[i].value = value
            items[i].tuned = items[i].tuned || tuned
        } else {
            items.append(Item(name: name, value: value, tuned: tuned))
        }
    }

    public subscript(_ name: String) -> Double? { items.first { $0.name == name }?.value }

    /// Settings of parts that the simulator does not have; the same list as in ardupilot/tests/test_config_sitl.py.
    static let hardwareOnly = ["FRAME_", "MOT_PWM_TYPE", "SERVO_BLH_", "SERVO_DSHOT_ESC", "BRD_", "NTF_", "SERIAL", "BATT_MONITOR",
                               "BATT_AMP_PERVLT", "FLOW_TYPE", "RNGFND1_TYPE"]

    /// Settings that the app itself changes between flights: written back without asking.
    static let managed = ["FS_GCS_ENABLE", "BATT_FS_LOW_ACT", "FENCE_ACTION", "BATT_CAPACITY", "BATT_LOW_MAH", "BATT_CRT_MAH", "BATT_LOW_VOLT",
                          "BATT_CRT_VOLT", "BATT_ARM_VOLT", "MOT_BAT_VOLT_MAX", "MOT_BAT_VOLT_MIN", "MOT_BAT_CURR_MAX"]

    /// Settings that decide what happens when something goes wrong. Read back before every flight.
    static let critical = managed + [
        "BATT_FS_CRT_ACT", "BATT_FS_VOLTSRC", "BATT_MONITOR", "BATT_AMP_PERVLT",
        "MAV_GCS_SYSID", "GUID_TIMEOUT", "FS_GCS_TIMEOUT", "FS_OPTIONS", "FS_THR_ENABLE", "FS_EKF_ACTION", "FS_EKF_THRESH", "FS_VIBE_ENABLE",
        "FS_CRASH_CHECK", "RC_OPTIONS", "FLTMODE_CH", "ARMING_RUDDER", "RC_OVERRIDE_TIME",
        "FENCE_ENABLE", "FENCE_TYPE", "FENCE_ALT_MAX", "FENCE_RADIUS", "FENCE_MARGIN",
        "RTL_ALT_M", "RTL_CLIMB_MIN_M", "RTL_ALT_FINAL_M", "RTL_ALT_TYPE", "RTL_SPEED_MS", "LAND_SPD_MS", "SRTL_POINTS", "SRTL_ACCURACY",
        "PRX1_TYPE", "PRX_IGN_GND", "PRX_FILT", "AVOID_ENABLE", "AVOID_BEHAVE", "AVOID_MARGIN", "AVOID_ACCEL_MAX", "AVOID_BACKUP_SPD", "OA_TYPE",
        "ATC_ANGLE_MAX", "PSC_ANGLE_MAX", "WP_SPD", "WP_SPD_UP", "WP_SPD_DN", "WP_ACC", "WP_ACC_Z",
        "FRAME_CLASS", "SERIAL8_PROTOCOL", "MNT1_TYPE", "MNT1_DEFLT_MODE", "MNT1_PITCH_MIN", "MNT1_PITCH_MAX", "SERVO5_FUNCTION",
        "RNGFND1_ORIENT", "RNGFND1_MAX", "EK3_SRC1_POSXY", "EK3_SRC1_VELXY", "EK3_SRC1_YAW",
    ]

    public var criticalItems: [Item] { items.filter { Self.critical.contains($0.name) && !$0.tuned } }
}

public struct ParameterMismatch: Equatable, Sendable {
    public var name: String
    /// nil: the flight controller did not answer or has no such setting.
    public var found: Double?
    public var wanted: Double
}

/// Before every flight: reads the safety settings back, corrects the few that the app manages, reports the rest.
/// It never writes while the motors are armed.
public final class ParameterGuard {
    public enum Result: Equatable, Sendable {
        case ok
        case wrong([ParameterMismatch])
        /// Settings could not be read: a link problem, not a wrong configuration.
        case unreadable(Int)
    }

    private let parameters: ParameterClient
    public private(set) var isRunning = false

    public init(_ parameters: ParameterClient) { self.parameters = parameters }

    public func check(_ wanted: ParameterSet, mayWrite: Bool, _ done: @escaping (Result) -> Void) {
        isRunning = true
        let items = wanted.criticalItems
        readAll(items) { [self] answers in
            var wrong: [ParameterMismatch] = [], unread = 0, fix: [ParameterSet.Item] = []
            for (item, answer) in zip(items, answers) {
                switch answer {
                case let .value(v) where ParameterClient.same(v, item.value): continue
                case .noAnswer: unread += 1
                case .value where mayWrite && ParameterSet.managed.contains(item.name): fix.append(item)
                case let .value(v): wrong.append(ParameterMismatch(name: item.name, found: v, wanted: item.value))
                case .unknown: wrong.append(ParameterMismatch(name: item.name, found: nil, wanted: item.value))
                }
            }
            writeAll(fix) { [self] failed in
                isRunning = false
                wrong += failed
                done(!wrong.isEmpty ? .wrong(wrong) : unread > 0 ? .unreadable(unread) : .ok)
            }
        }
    }

    private func readAll(_ items: [ParameterSet.Item], _ done: @escaping ([ParameterClient.Answer]) -> Void) {
        collect(items, { [parameters] item, finish in parameters.read(item.name, finish) }, done)
    }

    private func writeAll(_ items: [ParameterSet.Item], _ done: @escaping ([ParameterMismatch]) -> Void) {
        collect(items, { [parameters] item, finish in parameters.write(item.name, item.value, finish) }) { answers in
            done(zip(items, answers).compactMap { item, answer in
                if case let .value(v) = answer {
                    return ParameterClient.same(v, item.value) ? nil : ParameterMismatch(name: item.name, found: v, wanted: item.value)
                }
                return ParameterMismatch(name: item.name, found: nil, wanted: item.value)
            })
        }
    }
}

/// Starts `work` for every item and hands over all answers, in order, once the last one is in.
func collect<T, A>(_ items: [T], _ work: (T, @escaping (A) -> Void) -> Void, _ done: @escaping ([A]) -> Void) {
    guard !items.isEmpty else { return done([]) }
    let box = Collected<A>(items.count)
    for (i, item) in items.enumerated() {
        work(item) { answer in
            guard box.answers[i] == nil else { return }
            box.answers[i] = answer
            box.left -= 1
            if box.left == 0 { done(box.answers.compactMap { $0 }) }
        }
    }
}

private final class Collected<A> {
    var answers: [A?]
    var left: Int

    init(_ count: Int) { (answers, left) = (Array(repeating: nil, count: count), count) }
}

/// First-time set-up: writes every setting, restarts, writes again (some groups of settings appear only after a
/// restart), and reads everything back. The same procedure as ardupilot/tools/load_params.py.
public final class FlightControllerSetup {
    public enum Step: Equatable, Sendable {
        case writing(pass: Int, done: Int, of: Int)
        case restarting
        case verifying(done: Int, of: Int)
        case finished(written: Int)
        case failed(String, [ParameterMismatch])
    }

    public private(set) var step: Step { didSet { if step != oldValue { onStep?(step) } } }
    public var onStep: ((Step) -> Void)?

    private let client: AutopilotClient
    private let items: [ParameterSet.Item]
    private var pass = 0, written = 0, changedInPass = 0, missingInPass = 0, count = 0
    private var restart: (since: Double, silent: Bool)?
    private var now = -Double.infinity
    static let passes = 3

    /// `keepTuning`: leave alone what is adjusted on the real drone (rate gains, hover throttle, servo end points).
    /// False only for a new flight controller.
    public init(_ client: AutopilotClient, _ set: ParameterSet, keepTuning: Bool) {
        self.client = client
        items = set.items.filter { !(keepTuning && $0.tuned) }
        step = .writing(pass: 1, done: 0, of: items.count)
    }

    public var isFinished: Bool {
        switch step {
        case .finished, .failed: return true
        default: return false
        }
    }

    public func start(_ time: Double) {
        now = time
        guard !client.telemetry.armed else { return step = .failed("The motors are armed. Nothing was changed.", []) }
        write()
    }

    /// Call with every tick of the client.
    public func tick(_ time: Double) {
        now = time
        if client.telemetry.armed, !isFinished { return step = .failed("The motors were armed during the set-up.", []) }
        guard let r = restart else { return }
        let age = now - (client.telemetry.lastHeartbeat ?? -.infinity)
        if age > 2 { restart?.silent = true }
        if now - r.since > 90 {
            restart = nil
            step = .failed("The flight controller did not come back after its restart. Unplug the battery, plug it in again and repeat the set-up.", [])
        } else if now - r.since > 4, age < 1.5, r.silent || now - r.since > 12 {
            restart = nil
            write()
        }
    }

    private func write() {
        pass += 1
        (changedInPass, missingInPass, count) = (0, 0, 0)
        step = .writing(pass: pass, done: 0, of: items.count)
        collect(items, { item, finish in
            client.parameters.read(item.name) { [weak self] answer in
                guard let self else { return }
                switch answer {
                case let .value(v) where ParameterClient.same(v, item.value): self.advance(finish)
                case .value:
                    self.client.parameters.write(item.name, item.value) { _ in
                        self.changedInPass += 1
                        self.advance(finish)
                    }
                case .unknown, .noAnswer:
                    self.missingInPass += 1
                    self.advance(finish)
                }
            }
        }, { [weak self] (_: [Bool]) in self?.passDone() })
    }

    private func advance(_ finish: (Bool) -> Void) {
        count += 1
        if !isFinished { step = .writing(pass: pass, done: count, of: items.count) }
        finish(true)
    }

    private func passDone() {
        guard !isFinished else { return }
        written += changedInPass
        // Restart after every change, so that the settings are also in force and not only stored.
        if changedInPass + missingInPass > 0, pass < Self.passes {
            step = .restarting
            restart = (now, false)
            client.reboot { _ in }
        } else {
            verify()
        }
    }

    private func verify() {
        count = 0
        step = .verifying(done: 0, of: items.count)
        collect(items, { item, finish in
            client.parameters.read(item.name) { [weak self] answer in
                guard let self else { return }
                self.count += 1
                if !self.isFinished { self.step = .verifying(done: self.count, of: self.items.count) }
                if case let .value(v) = answer {
                    finish(ParameterClient.same(v, item.value) ? nil : ParameterMismatch(name: item.name, found: v, wanted: item.value))
                } else {
                    finish(ParameterMismatch(name: item.name, found: nil, wanted: item.value))
                }
            }
        }, { [weak self] (answers: [ParameterMismatch?]) in
            guard let self, !self.isFinished else { return }
            let wrong = answers.compactMap { $0 }
            self.step = wrong.isEmpty ? .finished(written: self.written)
                : .failed("\(wrong.count) settings are not as they should be.", wrong)
        })
    }
}
