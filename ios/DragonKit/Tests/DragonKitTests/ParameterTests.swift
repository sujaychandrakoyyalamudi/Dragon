import XCTest
@testable import DragonKit

/// A flight controller that only knows heartbeats and settings, and loses some messages.
final class FakeParameterBoard {
    var values: [String: Double]
    /// Settings that show up only after a restart, once their "type" setting is stored.
    var hidden: [String: Double] = [:]
    var loss = 0.0
    var frozen: Set<String> = []
    private(set) var writes: [String] = []
    private(set) var restarts = 0
    private(set) lazy var client = AutopilotClient(writer: LinkWriter { [unowned self] frame, _ in parser.feed(frame) { inbox.append($0) } })

    private var parser = MAVLinkParser(), inbox: [MAVFrame] = [], encoder = MAVLinkEncoder(system: 1, component: 1), dice = Dice(5)
    private var now = 100.0, lastBeat = 0.0, silentUntil = 0.0
    var armed = false

    init(_ values: [String: Double]) { self.values = values }

    func run(_ seconds: Double, until done: () -> Bool = { false }, step: (Double) -> Void = { _ in }) {
        let end = now + seconds
        while now < end, !done() {
            now += 0.05
            client.tick(now)
            step(now)
            let frames = inbox
            inbox.removeAll()
            guard now > silentUntil else { continue }
            if now - lastBeat >= 1 {
                lastBeat = now
                send(MAV.Heartbeat(customMode: 4, type: 2, autopilot: 3, baseMode: armed ? 128 : 0), always: true)
            }
            frames.forEach(answer)
        }
    }

    private func send<M: MAVLinkMessage>(_ m: M, always: Bool = false) {
        guard always || Double.random(in: 0..<1, using: &dice) >= loss else { return }
        client.receive(encoder.encode(m), at: now)
    }

    private func answer(_ f: MAVFrame) {
        guard Double.random(in: 0..<1, using: &dice) >= loss else { return }
        if let m = f.decode(MAV.ParamRequestRead.self) {
            XCTAssertEqual(m.paramIndex, -1)
            if let v = values[m.paramId] {
                send(MAV.ParamValue(paramValue: Float(v), paramId: m.paramId))
            } else {
                send(MAV.ParamError(targetSystem: 255, targetComponent: 190, paramId: m.paramId, error: MAV.ParamErrorCode.doesNotExist))
            }
        } else if let m = f.decode(MAV.ParamSet.self) {
            writes.append(m.paramId)
            guard let old = values[m.paramId] else { return }
            if !frozen.contains(m.paramId) { values[m.paramId] = Double(m.paramValue) }
            send(MAV.ParamValue(paramValue: Float(values[m.paramId] ?? old), paramId: m.paramId))
        } else if let m = f.decode(MAV.CommandLong.self) {
            send(MAV.CommandAck(command: m.command, result: 0))
            if m.command == MAV.Cmd.preflightRebootShutdown {
                restarts += 1
                values.merge(hidden) { old, _ in old }
                silentUntil = now + 5
            }
        }
    }
}

final class ParameterTests: XCTestCase {
    private func set(_ drone: Drone = .small, _ battery: BatteryType = .liion, _ profile: ReturnProfile = .retrace) -> ParameterSet {
        ParameterSet(drone: drone, battery: battery, profile: profile)
    }

    private func matching(_ s: ParameterSet) -> [String: Double] { Dictionary(uniqueKeysWithValues: s.items.map { ($0.name, $0.value) }) }

    /// Reads the files the same way as ardupilot/tools/load_params.py.
    func testTablesAreUpToDate() throws {
        let files: [(Drone, BatteryType, [String])] = [
            (.small, .liion, ["00_common", "10_dragon_s", "15_dragon_s_tune", "20_batt_s_liion_3000"]),
            (.small, .lipo, ["00_common", "10_dragon_s", "15_dragon_s_tune", "20_batt_s_lipo_1800"]),
            (.large, .liion, ["00_common", "10_dragon_l", "15_dragon_l_tune", "20_batt_l_liion_4500"]),
            (.large, .lipo, ["00_common", "10_dragon_l", "15_dragon_l_tune", "20_batt_l_lipo_2200"]),
        ]
        for (drone, battery, names) in files {
            var want: [String: Double] = [:]
            for name in names {
                let text = try String(contentsOf: repository.appendingPathComponent("ardupilot/params/\(name).parm"), encoding: .utf8)
                for line in text.split(separator: "\n", omittingEmptySubsequences: true) {
                    let fields = line.prefix { $0 != "#" }.split { $0 == "," || $0 == " " || $0 == "\t" }
                    if fields.count == 2, let value = Double(fields[1]) { want[String(fields[0])] = value }
                }
            }
            XCTAssertGreaterThan(want.count, 100)
            // The files hold the "retrace" profile.
            XCTAssertEqual(matching(set(drone, battery)), want, "Run python3 ios/Tools/gen_tables.py")
        }
    }

    func testCriticalSettingsAreAllInTheFiles() {
        for drone in Drone.allCases {
            let s = set(drone)
            // The big drone's current sensor uses the firmware's own scale.
            for name in ParameterSet.critical where !(drone == .large && name == "BATT_AMP_PERVLT") { XCTAssertNotNil(s[name], name) }
        }
    }

    func testReturnProfiles() {
        XCTAssertEqual(set()["FS_GCS_ENABLE"], 4)
        let open = set(.large, .lipo, .open)
        XCTAssertEqual([open["FS_GCS_ENABLE"], open["BATT_FS_LOW_ACT"], open["FENCE_ACTION"]], [1, 2, 1])
        XCTAssertEqual(open["BATT_FS_CRT_ACT"], 1, "critical battery always lands")
    }

    private func check(_ board: FakeParameterBoard, _ s: ParameterSet, mayWrite: Bool = true) -> ParameterGuard.Result? {
        var result: ParameterGuard.Result?
        let guardian = ParameterGuard(board.client.parameters)
        board.run(1.5)
        guardian.check(s, mayWrite: mayWrite) { result = $0 }
        board.run(90, until: { result != nil })
        return result
    }

    func testGuardAcceptsAMatchingBoardThroughALossyLink() {
        let board = FakeParameterBoard(matching(set()))
        board.loss = 0.3
        XCTAssertEqual(check(board, set()), .ok)
        XCTAssertEqual(board.writes, [])
    }

    func testGuardRefusesAWrongSafetySetting() {
        let board = FakeParameterBoard(matching(set()))
        board.values["GUID_TIMEOUT"] = 3
        board.values["FENCE_ENABLE"] = nil
        guard case let .wrong(list)? = check(board, set()) else { return XCTFail("not refused") }
        XCTAssertEqual(Set(list.map(\.name)), ["GUID_TIMEOUT", "FENCE_ENABLE"])
        XCTAssertEqual(list.first { $0.name == "GUID_TIMEOUT" }, .init(name: "GUID_TIMEOUT", found: 3, wanted: 1))
        XCTAssertEqual(board.writes, [], "only the app's own settings are corrected without asking")
    }

    func testGuardSwitchesProfileAndBattery() {
        let board = FakeParameterBoard(matching(set()))
        XCTAssertEqual(check(board, set(.small, .lipo, .open)), .ok)
        XCTAssertEqual(board.values["FS_GCS_ENABLE"], 1)
        XCTAssertEqual(board.values["BATT_LOW_MAH"], 450)
    }

    func testGuardDoesNotWriteWhenItMayNot() {
        let board = FakeParameterBoard(matching(set()))
        guard case let .wrong(list)? = check(board, set(.small, .liion, .open), mayWrite: false) else { return XCTFail("not refused") }
        XCTAssertEqual(Set(list.map(\.name)), ["FS_GCS_ENABLE", "BATT_FS_LOW_ACT", "FENCE_ACTION"])
        XCTAssertEqual(board.writes, [])
    }

    func testGuardReportsASettingThatWillNotChange() {
        let board = FakeParameterBoard(matching(set()))
        board.frozen = ["FENCE_ACTION"]
        XCTAssertEqual(check(board, set(.small, .liion, .open)), .wrong([.init(name: "FENCE_ACTION", found: 5, wanted: 1)]))
    }

    func testGuardTellsADeadLinkFromAWrongSetting() {
        let board = FakeParameterBoard(matching(set()))
        board.run(2)
        board.loss = 1
        guard case .unreadable? = check(board, set()) else { return XCTFail("dead link not recognised") }
    }

    private func setUp(_ board: FakeParameterBoard, _ s: ParameterSet, keepTuning: Bool) -> FlightControllerSetup {
        board.run(1.5)
        let setup = FlightControllerSetup(board.client, s, keepTuning: keepTuning)
        var started = false
        board.run(600, until: { setup.isFinished }) { now in
            if !started { setup.start(now) }
            started = true
            setup.tick(now)
        }
        return setup
    }

    func testSetupOfABlankBoard() {
        let s = set(), all = matching(s)
        let board = FakeParameterBoard(all.mapValues { _ in 0 })
        // The mount's settings exist only after MNT1_TYPE is stored and the board restarted.
        for name in all.keys where name.hasPrefix("MNT1_") && name != "MNT1_TYPE" {
            board.values[name] = nil
            board.hidden[name] = 0
        }
        board.loss = 0.1
        let setup = setUp(board, s, keepTuning: false)
        guard case let .finished(written) = setup.step else { return XCTFail("\(setup.step)") }
        XCTAssertGreaterThan(written, 80)
        XCTAssertGreaterThanOrEqual(board.restarts, 1)
        for (name, value) in all { XCTAssert(ParameterClient.same(board.values[name] ?? .nan, value), name) }
    }

    func testSetupKeepsWhatWasTunedInFlight() {
        let s = set(), board = FakeParameterBoard(matching(s))
        board.values["ATC_RAT_RLL_P"] = 0.123
        board.values["MOT_THST_HOVER"] = 0.31
        board.values["GUID_TIMEOUT"] = 3
        let setup = setUp(board, s, keepTuning: true)
        XCTAssertEqual(setup.step, .finished(written: 1))
        XCTAssertEqual(board.values["ATC_RAT_RLL_P"], 0.123)
        XCTAssertEqual(board.values["GUID_TIMEOUT"], 1)
    }

    func testSetupReportsWhatItCouldNotDo() {
        let s = set(), board = FakeParameterBoard(matching(s))
        board.values["FENCE_ENABLE"] = 0
        board.frozen = ["FENCE_ENABLE"]
        guard case let .failed(_, list) = setUp(board, s, keepTuning: true).step else { return XCTFail("not reported") }
        XCTAssertEqual(list, [.init(name: "FENCE_ENABLE", found: 0, wanted: 1)])
    }

    func testSetupRefusesWhileArmed() {
        let board = FakeParameterBoard(matching(set()))
        board.values["GUID_TIMEOUT"] = 3
        board.armed = true
        guard case .failed = setUp(board, set(), keepTuning: true).step else { return XCTFail("not refused") }
        XCTAssertEqual(board.writes, [])
    }
}
