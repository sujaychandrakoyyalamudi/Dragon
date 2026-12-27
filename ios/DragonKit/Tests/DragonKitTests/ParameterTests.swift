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
    private func set(_ drone: Drone = .small, _ battery: BatteryType = .liion, first: Bool = false) -> ParameterSet {
        ParameterSet(drone: drone, battery: battery, firstFlights: first)
    }

    private func matching(_ s: ParameterSet) -> [String: Double] { Dictionary(uniqueKeysWithValues: s.items.map { ($0.name, $0.value) }) }

    /// Reads the files the same way as ardupilot/tools/load_params.py.
    func testTablesAreUpToDate() throws {
        let files: [(Drone, BatteryType, Bool, [String])] = [
            (.small, .liion, false, ["00_common", "10_dragon_s", "15_dragon_s_tune", "20_batt_s_liion_3000"]),
            (.small, .lipo, false, ["00_common", "10_dragon_s", "15_dragon_s_tune", "20_batt_s_lipo_1800"]),
            (.large, .liion, false, ["00_common", "10_dragon_l", "15_dragon_l_tune", "20_batt_l_liion_4500"]),
            (.large, .lipo, false, ["00_common", "10_dragon_l", "15_dragon_l_tune", "20_batt_l_lipo_2200"]),
            (.large, .liion, true, ["00_common", "10_dragon_l", "15_dragon_l_tune", "20_batt_l_liion_4500", "30_first_flights"]),
        ]
        for (drone, battery, first, names) in files {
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
            XCTAssertEqual(matching(set(drone, battery, first: first)), want, "Run python3 ios/Tools/gen_tables.py")
        }
    }

    func testCriticalSettingsAreAllInTheFiles() {
        for drone in Drone.allCases {
            let s = set(drone)
            // The big drone's current sensor uses the firmware's own scale.
            for name in ParameterSet.critical where !(drone == .large && name == "BATT_AMP_PERVLT") { XCTAssertNotNil(s[name], name) }
        }
    }

    func testTheFilesHoldTheSafeProfile() {
        for (name, value) in ReturnProfile.retrace.parameters { XCTAssertEqual(set()[name], value, name) }
        XCTAssertEqual(set()["BATT_FS_CRT_ACT"], 1, "critical battery always lands")
    }

    func testFirstFlights() {
        for drone in Drone.allCases {
            let gentle = set(drone, first: true), usual = set(drone)
            for name in ["ATC_ANGLE_MAX", "RTL_SPEED_MS", "RTL_ALT_M", "FENCE_ALT_MAX", "FENCE_RADIUS"] {
                XCTAssertLessThan(gentle[name] ?? .infinity, usual[name] ?? 0, "\(drone) \(name)")
            }
            // The app stays inside the fence, which acts two metres before its edge.
            XCTAssertLessThan(FirstFlights.ceiling, (gentle["FENCE_ALT_MAX"] ?? 0) - 2)
            XCTAssertLessThan(FirstFlights.radius, (gentle["FENCE_RADIUS"] ?? 0) - 2)
            XCTAssertLessThan(drone.ceiling, (usual["FENCE_ALT_MAX"] ?? 0) - 2)
            assertClose(FirstFlights.lean, radians(gentle["ATC_ANGLE_MAX"] ?? 0))
        }
        // The app writes them, and takes them back, without a complete set-up.
        let board = FakeParameterBoard(matching(set()))
        XCTAssertEqual(check(board, set(first: true)), .ok)
        XCTAssertEqual(board.values["ATC_ANGLE_MAX"], 25)
        XCTAssertEqual(check(board, set()), .ok)
        XCTAssertEqual(board.values, matching(set()))
    }

    /// P15: what `python3 ardupilot/tools/reserve.py` prints, and no more than the files hold for the whole fence.
    func testBatteryLevelFollowsTheFence() {
        let table: [(Drone, BatteryType, whole: Double, usual: Double)] = [(.small, .liion, 1000, 700), (.small, .lipo, 800, 550),
                                                                          (.large, .liion, 1400, 1000), (.large, .lipo, 1100, 700)]
        for (drone, battery, whole, usual) in table {
            let files = set(drone, battery), pack = Pack.of(drone, battery), widest = Room.widest(files)
            XCTAssertEqual(widest, drone == .small ? Room(radius: 58, height: 55) : Room(radius: 148, height: 105))
            XCTAssertEqual(widest.level(files, pack), whole, pack.name)
            XCTAssertEqual(Room.usual(drone).level(files, pack), usual, pack.name)

            var s = FlightSettings(drone)
            (s.battery, s.firstFlights) = (battery, false)
            let fence = drone == .small ? (radius: 32.0, height: 20.0) : (radius: 62, height: 45)
            XCTAssertEqual(s.flightValues, ["FENCE_RADIUS": fence.radius, "FENCE_ALT_MAX": fence.height, "BATT_LOW_MAH": usual])
            // As wide as possible: just what the files say.
            s.useAllRoom()
            for (name, value) in s.flightValues { XCTAssertEqual(value, files[name], name) }
            XCTAssertEqual(s.inFlight, files)
            // Wider than the fence is not possible, and the limits of the core are those of the flight.
            (s.radius, s.ceiling) = (1000, 1000)
            XCTAssertEqual(s.room, widest)
            let own = drone == .small ? Room(radius: 45, height: 30) : Room(radius: 100, height: 60)
            (s.radius, s.ceiling) = (own.radius, own.height)
            let c = s.configuration(ObstacleFeed()), v = s.flightValues
            XCTAssertEqual([c.maxRadius, c.ceiling, v["FENCE_RADIUS"], v["FENCE_ALT_MAX"]], [own.radius, own.height, own.radius + 2, own.height + 5])
            XCTAssert((usual + 50..<whole).contains(v["BATT_LOW_MAH"] ?? 0), "\(v)")
        }
    }

    /// P10 and P15: on a walk the fence goes along, and its height keeps the files' value, because the ground rises. A drone that lands
    /// where it is needs no charge for a way home.
    func testSettingsOfEveryKindOfFlight() {
        func values(_ drone: Drone, _ battery: BatteryType, _ change: (inout FlightSettings) -> Void) -> [String: Double] {
            var s = FlightSettings(drone)
            s.battery = battery
            change(&s)
            return s.flightValues
        }
        let open = values(.small, .liion) { $0.use(.open) }, land = values(.small, .lipo) { $0.use(.land) }, first = values(.small, .lipo) { _ in }
        XCTAssertEqual(open, ["FS_GCS_ENABLE": 1, "BATT_FS_LOW_ACT": 2, "FENCE_ACTION": 1, "FENCE_RADIUS": 32, "FENCE_ALT_MAX": 60, "BATT_LOW_MAH": 700])
        XCTAssertEqual(land, ["FS_GCS_ENABLE": 5, "BATT_FS_LOW_ACT": 1, "FENCE_ACTION": 2, "FENCE_RADIUS": 32, "FENCE_ALT_MAX": 60, "BATT_LOW_MAH": 400])
        XCTAssertEqual(first, ["FENCE_RADIUS": 30, "FENCE_ALT_MAX": 12, "BATT_LOW_MAH": 550], "their own small fence, and they sink slowly")
        for drone in Drone.allCases {
            for battery in BatteryType.allCases {
                let files = set(drone, battery), capacity = files["BATT_CAPACITY"] ?? 0, low = files["BATT_LOW_MAH"] ?? 0
                for change: (inout FlightSettings) -> Void in [{ _ in }, { $0.use(.retrace) }, { $0.use(.open) }, { $0.use(.land) }] {
                    let level = values(drone, battery, change)["BATT_LOW_MAH"] ?? 0
                    XCTAssert(level >= 0.22 * capacity && level <= low && level > files["BATT_CRT_MAH"] ?? .infinity, "\(level)")
                }
            }
        }
    }

    func testReserveTableIsUpToDate() throws {
        let text = try String(contentsOf: repository.appendingPathComponent("ardupilot/tools/reserve.py"), encoding: .utf8), t = ReserveTable.self
        for line in ["SECONDS_PER_METRE = \(t.secondsPerMetre)", "LAND_SPEED = \(t.landSpeed) ", "FIXED_S = \(t.fixed)", "FLOOR = \(t.floor)",
                     "CEILING_BELOW_FENCE = \(t.belowFence)", "(\"s\", \"liion\"): \(t.sLiion),", "(\"s\", \"lipo\"): \(t.sLipo),", "(\"l\", \"liion\"): \(t.lLiion),",
                     "(\"l\", \"lipo\"): \(t.lLipo)}", "\"s\": (\(t.small.radius), \(t.small.height))", "\"l\": (\(t.large.radius), \(t.large.height))"] {
            XCTAssert(text.contains(line), "\(line): run python3 ios/Tools/gen_tables.py")
        }
    }

    /// P10: all three settings, or none.
    func testMovingReturnPoint() {
        func use(_ board: FakeParameterBoard, _ profile: ReturnProfile = .open) -> Bool? {
            var result: Bool?
            let guardian = ParameterGuard(board.client.parameters)
            board.run(1.5)
            guardian.use(profile.parameters, otherwise: set()) { result = $0 }
            board.run(90, until: { result != nil })
            return result
        }
        let names = ["BATT_FS_LOW_ACT", "FENCE_ACTION", "FS_GCS_ENABLE"]
        let board = FakeParameterBoard(matching(set()))
        board.loss = 0.2
        XCTAssertEqual(use(board, .land), true)
        XCTAssertEqual(names.map { board.values[$0] }, [1, 2, 5])
        XCTAssertEqual(use(board), true)
        XCTAssertEqual(names.map { board.values[$0] }, [2, 1, 1])
        // The next check on the ground puts them back.
        XCTAssertEqual(check(board, set()), .ok)
        XCTAssertEqual(names.map { board.values[$0] }, [4, 5, 4])
        // One of them does not change.
        board.frozen = ["FENCE_ACTION"]
        XCTAssertEqual(use(board), false)
        XCTAssertEqual(names.map { board.values[$0] }, [4, 5, 4])
    }

    /// A checksum of seven digits is another one if the last digit differs.
    func testWholeNumbersAreExact() {
        XCTAssert(ParameterClient.same(6_900_053, 6_900_053) && !ParameterClient.same(6_900_053, 6_900_052))
        XCTAssert(ParameterClient.same(0.1, Double(Float(0.1))) && ParameterClient.same(3.3, Double(Float(3.3))) && !ParameterClient.same(0.1, 0.1001))
        XCTAssert(!ParameterClient.same(3, 3.0001))
        for drone in Drone.allCases {
            for i in set(drone).items { XCTAssert(ParameterClient.same(i.value, Double(Float(i.value))), i.name) }
        }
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

    func testGuardSwitchesTheBattery() {
        let board = FakeParameterBoard(matching(set()))
        XCTAssertEqual(check(board, set(.small, .lipo)), .ok)
        XCTAssertEqual(board.values["BATT_LOW_MAH"], 800)
        assertClose(board.client.parameters.known["RNGFND1_GNDCLR"], 0.1, 1e-6)     // needed to know when it stands
    }

    func testGuardDoesNotWriteWhenItMayNot() {
        let board = FakeParameterBoard(matching(set()).merging(ReturnProfile.open.parameters) { $1 })
        guard case let .wrong(list)? = check(board, set(), mayWrite: false) else { return XCTFail("not refused") }
        XCTAssertEqual(Set(list.map(\.name)), ["FS_GCS_ENABLE", "BATT_FS_LOW_ACT", "FENCE_ACTION"])
        XCTAssertEqual(board.writes, [])
    }

    func testGuardReportsASettingThatWillNotChange() {
        let board = FakeParameterBoard(matching(set()).merging(ReturnProfile.open.parameters) { $1 })
        board.frozen = ["FENCE_ACTION"]
        XCTAssertEqual(check(board, set()), .wrong([.init(name: "FENCE_ACTION", found: 1, wanted: 5)]))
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
