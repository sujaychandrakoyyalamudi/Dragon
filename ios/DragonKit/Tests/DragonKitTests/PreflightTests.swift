import XCTest
@testable import DragonKit

final class PreflightTests: XCTestCase {
    /// Everything as it should be.
    private var good: Preflight {
        var t = Telemetry()
        let f = MAV.EKFFlag.self
        (t.prearmOK, t.gpsFix, t.satellites, t.hdop) = (true, 4, 15, 0.8)
        t.estimatorFlags = f.attitude | f.velocityHoriz | f.velocityVert | f.posHorizAbs | f.predPosHorizAbs
        t.state = VehicleState(time: 0)
        t.home = HomePosition(point: GeoPoint(latitude: 47, longitude: 8), altitude: 400, local: .zero, time: 0)
        (t.voltage, t.current, t.usedMAh) = (16.6, 0.5, 0)
        var settings = FlightSettings(.small)
        var gauge = BatteryGauge(settings.parameters(), .small, settings.battery)
        gauge.update(t, 0)
        settings.firstFlights = false
        var phone = PhoneStatus()
        phone.hasDepth = true
        return Preflight(settings: settings, telemetry: t, gauge: gauge, needed: 0.6, parameters: .ok, guardAlive: true, stopSwitch: .landNow,
                         sensors: SensorHealth(), ringAlive: nil, scannerAlive: true, carefulSpeed: 3.3, overhead: .unwatched, phone: phone, remoteIDConfirmed: true,
                         cradle: .works, person: .good(5))
    }

    private func gate(_ kind: Gate.Kind, _ change: (inout Preflight) -> Void) -> Gate? {
        var p = good
        change(&p)
        return p.gates().first { $0.id == kind }
    }

    func testAllGood() {
        let gates = good.gates()
        XCTAssertEqual(gates.map(\.id), Gate.Kind.allCases, "every kind has its line")
        XCTAssert(!gates.contains(where: \.stopsFlight))
        // Always there: how much wind it can take, and to look up.
        XCTAssertEqual(gates.filter { $0.state == .hint }.map(\.id), [.wind, .overhead])
        XCTAssert(gates.allSatisfy { !$0.text.isEmpty })
        let minutes = String(format: "about %.0f minutes in the air", good.gauge.minutesLeft?.still ?? 0)
        XCTAssertEqual(gates.first { $0.id == .battery }?.text.contains(minutes), true)
    }

    /// What needs a hand is shown before what goes away by itself, and the stop switch only in its own line.
    func testReasonOfTheFlightController() {
        func text(_ problems: [String]) -> String? { gate(.flightController) { ($0.telemetry.prearmOK, $0.telemetry.armingProblems) = (false, problems) }?.text }
        XCTAssertEqual(text(["Accels inconsistent", "Compass not calibrated"])?.contains("compass"), true)
        XCTAssertEqual(text(["Accels inconsistent", "Guard: stop switch radio not heard"])?.contains("motion sensors"), true)
        XCTAssertEqual(text([]), "It is still checking itself.")
        // While hands are at the drone, "land now" is the only objection that it may have. After that it may have none.
        XCTAssertEqual(text(["Guard: stop switch is at LAND NOW"]), "Its only objection is the stop switch.")
        XCTAssertEqual(text(["Disarm Switch on", "Guard: stop switch is at MOTORS OFF"]), "Its only objection is the stop switch.")
        for (problems, handsOff, state) in [(["Guard: stop switch is at LAND NOW"], false, Gate.State.good), (["Guard: stop switch is at LAND NOW"], true, .waiting),
                                            ([], false, .waiting), ([], true, .waiting), (["Guard: stop switch is at LAND NOW", "Compass not calibrated"], false, .blocked)] {
            XCTAssertEqual(gate(.flightController) { ($0.telemetry.prearmOK, $0.telemetry.armingProblems, $0.handsOff) = (false, problems, handsOff) }?.state, state, "\(problems)")
        }
    }

    /// "Land now" is on while hands are at the drone, and off for the start. Everything else keeps it on the ground.
    func testStopSwitch() {
        for s in [StopSwitch.notHeard, .ready, .landNow, .motorsOff, .notSetUp, .notFitted] {
            for handsOff in [false, true] {
                let g = gate(.stopSwitch) { ($0.stopSwitch, $0.handsOff) = (s, handsOff) }
                XCTAssertEqual(g?.state, s == (handsOff ? .ready : .landNow) ? .good : .blocked, "\(s) \(handsOff)")
            }
        }
    }

    func testEachReasonStopsTheFlight() {
        let reasons: [(Gate.Kind, Gate.State, (inout Preflight) -> Void)] = [
            (.flightController, .waiting, { $0.telemetry.prearmOK = false }),
            (.flightController, .blocked, { $0.telemetry.armed = true }),
            (.flightController, .blocked, { $0.telemetry.prearmOK = false; $0.telemetry.armingProblems = ["Compass not calibrated"] }),
            (.flightController, .blocked, { $0.telemetry.prearmOK = false; $0.sensors = SensorHealth(fault: "Sensor 2.", blocksArming: true) }),
            (.guardScript, .blocked, { $0.guardAlive = false }),
            (.stopSwitch, .waiting, { $0.stopSwitch = nil }),
            (.stopSwitch, .blocked, { $0.stopSwitch = .notHeard }),
            (.stopSwitch, .blocked, { $0.stopSwitch = .ready }),
            (.stopSwitch, .blocked, { $0.handsOff = true }),
            (.stopSwitch, .blocked, { $0.stopSwitch = .motorsOff }),
            (.stopSwitch, .blocked, { $0.stopSwitch = .notSetUp }),
            (.stopSwitch, .blocked, { $0.stopSwitch = .notFitted }),
            (.settings, .waiting, { $0.parameters = nil }),
            (.settings, .waiting, { $0.parameters = .unreadable(3) }),
            (.position, .waiting, { $0.telemetry.estimatorFlags |= MAV.EKFFlag.constPosMode }),
            (.position, .waiting, { $0.telemetry.state = nil }),
            (.position, .waiting, { $0.telemetry.usesFlow = true; $0.telemetry.estimatorFlags |= MAV.EKFFlag.posHorizRel }),
            (.gps, .waiting, { $0.telemetry.gpsFix = 2 }),
            (.gps, .waiting, { $0.telemetry.satellites = 7 }),
            (.gps, .waiting, { $0.telemetry.hdop = nil }),
            (.home, .waiting, { $0.telemetry.home = nil }),
            (.battery, .blocked, { $0.needed = 1.01 }),
            (.sensors, .waiting, { $0.sensors = nil }),
            (.sensors, .blocked, { $0.sensors = SensorHealth(fault: "Sensor 2.") }),
            (.sensors, .waiting, { $0.ringAlive = false }),
            (.sensors, .waiting, { $0.carefulSpeed = nil; $0.scannerAlive = false }),
            (.sensors, .blocked, { $0.carefulSpeed = nil; $0.scannerAlive = nil }),
            (.sensors, .blocked, { ($0.ringAlive, $0.scannerAlive, $0.carefulSpeed) = (true, nil, 0) }),       // the ring alone, by day
            (.sensors, .waiting, { $0.scannerAlive = false }),
            (.overhead, .blocked, { $0.overhead = .blocked(2.1) }),
            (.overhead, .waiting, { $0.overhead = .unknown }),
            (.phoneFails, .blocked, { $0.settings.use(.open); $0.scannerAlive = nil }),
            (.phoneFails, .waiting, { $0.settings.use(.open); $0.scannerAlive = false }),
            (.camera, .blocked, { $0.phone.mounting = nil }),
            (.camera, .waiting, { $0.phone.cameraRunning = false }),
            (.camera, .waiting, { $0.cradle = .running }),
            (.camera, .blocked, { $0.cradle = .fails }),
            (.camera, .blocked, { $0.sensors = SensorHealth(cradleOverload: true) }),
            (.phoneBattery, .blocked, { $0.phone.battery = 0.29 }),
            (.phoneStorage, .blocked, { $0.phone.freeBytes = 3_000_000_000 }),
            (.phoneHeat, .blocked, { $0.phone.heat = .hot }),
            (.remoteID, .blocked, { $0.remoteIDConfirmed = false }),
        ]
        for (kind, state, change) in reasons {
            let g = gate(kind, change)
            XCTAssertEqual(g?.state, state, "\(kind): \(g?.text ?? "")")
            XCTAssertEqual(g?.stopsFlight, true)
        }
    }

    func testHintsDoNotStopTheFlight() {
        XCTAssertEqual(gate(.person) { $0.person = .nobody }?.state, .hint)
        XCTAssertEqual(gate(.person) { $0.person = .tooClose(2, needed: 3.45) }?.text, "You are 2 metres away. Step back to 4 metres.")
        XCTAssertEqual(gate(.person) { $0.person = .partly }?.state, .hint)
        XCTAssertEqual(gate(.person) { $0.person = .notNeeded }?.text.contains("the only flight that starts without a look at where you are"), true)
        XCTAssertEqual(gate(.voice) { $0.phone.voiceLink = false }?.state, .hint)
        // Open field: the screen says what that means, and what a drone without the scanner does not see.
        let g = gate(.sensors) { $0.carefulSpeed = nil }
        XCTAssertEqual(g?.state, .hint)
        XCTAssertEqual(g?.text.contains("nothing is in the way"), true)
        XCTAssertEqual(g?.text.contains("to its sides or behind"), false)
        XCTAssertEqual(gate(.sensors) { ($0.carefulSpeed, $0.ringAlive, $0.scannerAlive) = (nil, true, nil) }?.text.contains("to its sides or behind"), true)
        XCTAssertEqual(gate(.sensors) { $0.carefulSpeed = 1.6 }?.text.contains("1.6 metres per second"), true)
        XCTAssertEqual(gate(.sensors) { ($0.carefulSpeed, $0.ringAlive, $0.scannerAlive) = (1.2, true, nil) }?.state, .good, "a ring that sees far enough at dusk")
        // The 0.5x lens has no depth.
        XCTAssertEqual(gate(.sensors) { $0.phone.hasDepth = false }?.state, .hint)
        XCTAssertEqual(gate(.sensors) { $0.phone.hasDepth = false }?.text.contains("Then use the 1x lens."), true)
        XCTAssertEqual(gate(.sensors) { ($0.phone.hasDepth, $0.carefulSpeed) = (false, nil) }?.text.contains("1x lens"), false, "an open field")
        // No sensor sees far enough for the climb: whatever it says, the owner has to look up.
        for o in [ObstacleFeed.Overhead.clear, .blinded, .unwatched] { XCTAssertEqual(gate(.overhead) { $0.overhead = o }?.state, .hint) }
        // As high as the owner has said.
        for (drone, sky, metres) in [(Drone.small, 4.0, 4), (.small, 7.5, 8), (.small, 3, 3), (.large, 7, 7), (.large, 22, 22)] {
            let g = gate(.overhead) { ($0.settings.drone, $0.sky) = (drone, sky) }
            XCTAssertEqual(g?.text, "Look up yourself: \(metres) metres above the drone must be free, also where it follows you. Nothing on it sees that.")
        }
        XCTAssertEqual(gate(.overhead) { _ in }?.text, "Look up yourself: 4 metres above the drone must be free. Nothing on it sees that.")
        XCTAssertEqual(gate(.sensors) { ($0.carefulSpeed, $0.settings.firstFlights) = (nil, true) }?.text.contains("an open, empty place"), true)
        XCTAssertEqual(gate(.wind) { $0.settings.firstFlights = true }?.text.contains("less than 4 metres per second"), true)
    }

    /// P10: before the start the owner reads what happens if the phone fails.
    func testWhatHappensWithoutThePhone() {
        func line(_ change: (inout Preflight) -> Void) -> (Gate.State?, String) { let g = gate(.phoneFails, change); return (g?.state, g?.text ?? "") }
        let usual = line { _ in }, first = line { ($0.settings.walksOn, $0.settings.firstFlights) = (true, true) }
        XCTAssert(usual.0 == .good && usual.1.contains("set to fly back the way it came and to land where it started"), usual.1)
        XCTAssert(first.0 == .good && first.1.contains("set to land where it is"), first.1)
        let open = line { $0.settings.use(.open) }, careful = line { $0.settings.use(.land) }
        XCTAssert(open.0 == .hint && open.1.contains("where the sky is free"), open.1)
        XCTAssert(careful.0 == .hint && careful.1.contains("over water, a drop or thick brush"), careful.1)
    }

    /// P8: only if the owner has chosen so.
    func testStartWithoutSatellites() {
        func change(_ p: inout Preflight) {
            let f = MAV.EKFFlag.self
            p.settings.withoutSatellites = true
            (p.telemetry.gpsFix, p.telemetry.satellites, p.telemetry.hdop) = (1, 0, nil)
            p.telemetry.estimatorFlags = f.attitude | f.velocityHoriz | f.velocityVert | f.predPosHorizRel
        }
        XCTAssertEqual(gate(.gps, change)?.state, .hint)
        XCTAssertEqual(gate(.position, change)?.state, .good)
        XCTAssertEqual(gate(.position) { change(&$0); $0.settings.withoutSatellites = false }?.state, .waiting)
        XCTAssertEqual(gate(.gps) { change(&$0); $0.settings.withoutSatellites = false }?.state, .waiting)
        XCTAssertEqual(gate(.position) { change(&$0); $0.telemetry.estimatorFlags = 1 }?.state, .waiting)
    }

    /// Settings that an older version of the app has stored keep what they have; what is new gets its usual value.
    func testStoredSettings() throws {
        var s = FlightSettings(.large)
        (s.battery, s.maxDistance, s.gestures, s.leash, s.testFlights) = (.lipo, 33, false, 55, true)
        let now = try JSONEncoder().encode(s)
        s.testFlights = false       // nobody finds them switched on by accident
        XCTAssertEqual(FlightSettings.stored(now), s)
        var old = try XCTUnwrap(JSONSerialization.jsonObject(with: now) as? [String: Any])
        for k in ["testFlights", "filmsAtOnce", "leash"] { old[k] = nil }
        s.leash = FlightSettings().leash
        XCTAssertEqual(FlightSettings.stored(try JSONSerialization.data(withJSONObject: old)), s)
        XCTAssertNil(FlightSettings.stored(Data("no".utf8)))
        // A pack that the drone does not have any more.
        for drone in Drone.allCases {
            for battery in BatteryType.allCases {
                s = FlightSettings(drone)
                s.battery = battery
                XCTAssertEqual(FlightSettings.stored(try JSONEncoder().encode(s))?.battery, drone.packs.contains(battery) ? battery : drone.standardPack)
            }
        }
    }

    /// Li-ion cells must not be cold.
    func testBatteryPacks() {
        for p in Pack.all {
            let g = gate(.pack) {
                ($0.settings.drone, $0.settings.battery) = (p.drone, p.type)
                $0.gauge = BatteryGauge($0.settings.parameters(), p.drone, p.type)
            }
            XCTAssertEqual(g?.state, p.type == .liion ? .hint : .good)
            XCTAssertEqual(g?.text == Pack.coldAdvice, p.type == .liion)
        }
    }

    func testStandardPack() {
        var s = FlightSettings()
        XCTAssertEqual([s.drone.rawValue, s.battery.rawValue], ["S", "lipo"])
        s.change(to: .large)
        XCTAssertEqual(s.battery, .liion)
        XCTAssertEqual(s.leash, FlightSettings(.large).leash)
        s.battery = .lipo
        s.change(to: .large)
        XCTAssertEqual(s.battery, .lipo, "nothing has changed")
        s.change(to: .small)
        XCTAssertEqual(s.battery, .lipo)
    }

    func testMessagesInPlainWords() {
        // Texts as ArduCopter 4.7 sends them.
        for (message, word, waits) in [
            ("Compass not healthy", "compass", false), ("GPS 1: Bad fix", "sky", true), ("Need Position Estimate", "position", true),
            ("AHRS: EKF3 waiting for GPS config data", "sky", true), ("Battery 1 below minimum arming voltage", "battery", false),
            ("Battery 1 low voltage failsafe", "battery", false), ("Proximity 45 deg, 0.4m (want > 0.6m)", "too close", true),
            ("PRX1: No Data", "sensors", false), ("Gyros inconsistent", "still", true), ("Compass calibrated requires reboot", "restart", false),
            ("Leaning", "level", false), ("Something new", "Something new", false),
            ("Scripting: loaded CRC incorrect want: 0x694955", "guard script", false),
        ] {
            let p = Preflight.plain(message)
            XCTAssert(p.text.lowercased().contains(word.lowercased()), "\(message): \(p.text)")
            XCTAssertEqual(p.waits, waits, message)
        }
    }

    func testWrongSettingsAreNamed() {
        let g = gate(.settings) { $0.parameters = .wrong([.init(name: "FS_GCS_ENABLE", found: 0, wanted: 4)]) }
        XCTAssertEqual(g?.state, .blocked)
        XCTAssertEqual(g?.text.contains("FS_GCS_ENABLE"), true)
    }
}

/// Rule P9: where the flight controller returns to by itself.
final class HomeMoverTests: XCTestCase {
    /// Person and drone wander about; the return point must always be a place where the drone has been, never near the
    /// person when it is set, and never jump.
    func testRandomWalks() {
        for drone in Drone.allCases {
            for seed in 0..<40 {
                var dice = Dice(UInt64(seed)), mover = HomeMover(drone), t = 0.0, worst = 0.0
                let far = drone == .small ? 5.5 : 13.0, fastest = drone == .small ? 3.5 : 6.0
                var person = Vec3(far, 0, 0), copter = Vec3.zero, trail = [copter], heading = 0.0, speed = 0.0, side = 0.0, homes = [Vec3.zero]
                while t < 240 {
                    t += 0.05
                    if Double.random(in: 0..<1, using: &dice) < 0.005 { heading = .random(in: -3...3, using: &dice) }
                    if Double.random(in: 0..<1, using: &dice) < 0.005 { speed = .random(in: 0...fastest, using: &dice) }
                    if Double.random(in: 0..<1, using: &dice) < 0.005 { side = .random(in: -3...3, using: &dice) }
                    person = person + Vec3(cos(heading), sin(heading), 0) * (speed * 0.05)
                    // The drone flies towards its place beside the person, no faster than it can.
                    let way = person + Vec3(cos(side), sin(side), 0) * far - copter, step = min(way.horizontal, 1.2 * fastest * 0.05)
                    copter = copter + way * (step / max(way.horizontal, 1e-9))
                    trail.append(copter)
                    mover.passes(copter)
                    if let p = mover.next(person: person, t) {
                        XCTAssertGreaterThanOrEqual((p - person).horizontal, mover.space)
                        XCTAssertLessThanOrEqual((p - homes[homes.count - 1]).horizontal, 10)
                        XCTAssertLessThan(trail.map { ($0 - p).horizontal }.min() ?? 99, 0.01)
                        XCTAssertNil(mover.next(person: person, t + 5), "one at a time")
                        let accepted = Double.random(in: 0..<1, using: &dice) < 0.95
                        mover.answered(accepted)
                        if accepted { homes.append(p) }
                    }
                    if t > 20 { worst = max(worst, (mover.home - person).horizontal) }
                }
                XCTAssertGreaterThan(homes.count, 5, "seed \(seed)")
                // It may fall behind for a moment, but it ends near the person.
                XCTAssertLessThan(worst, drone == .small ? 30 : 45, "seed \(seed)")
            }
        }
    }

    func testItWaitsWhereThePersonStands() {
        var m = HomeMover(.small)
        // Nothing to do near the take-off point.
        m.passes(Vec3(1.5, 0, 0))
        XCTAssertNil(m.next(person: Vec3(6, 0, 0), 1))
        // The person walks to the take-off point: the return point goes away from them, as soon as the drone has been somewhere else.
        XCTAssertNil(m.next(person: Vec3(0.5, 0, 0), 2))
        for i in 2...8 { m.passes(Vec3(Double(i), 0, 0)) }
        let p = m.next(person: Vec3(0.5, 0, 0), 3)
        XCTAssertEqual(p, Vec3(8, 0, 0))
        // Refused: once more, two seconds later.
        m.answered(false)
        XCTAssertNil(m.next(person: Vec3(0.5, 0, 0), 4))
        XCTAssertEqual(m.next(person: Vec3(0.5, 0, 0), 5.1), Vec3(8, 0, 0))
        m.answered(true)
        XCTAssertEqual(m.home, Vec3(8, 0, 0))
        XCTAssertEqual(m.refusals, 0)
    }
}

final class SmallPartsTests: XCTestCase {
    func testCradleNods() {
        /// A cradle with a servo that follows with some delay.
        func result(_ seconds: Double, _ servo: (Double) -> Double) -> CradleCheck.Result {
            var c = CradleCheck(), tilt = 0.0
            for i in 0..<Int(seconds * 50) {
                tilt += (servo(c.angle) - tilt) * 0.2
                c.update(tilt, Double(i) / 50)
            }
            return c.result
        }
        XCTAssertEqual(result(0.4) { $0 }, .running)
        XCTAssertEqual(result(4) { $0 }, .works)
        XCTAssertEqual(result(4) { $0 + radians(4) }, .works, "a little off")
        XCTAssertEqual(result(20) { _ in radians(5) }, .fails, "stuck where it happens to be right at first")
        XCTAssertEqual(result(20) { -$0 }, .fails, "turns the wrong way")
        XCTAssertEqual(result(20) { $0 + radians(10) }, .fails, "badly adjusted")
        // It gets another chance.
        var c = CradleCheck()
        for i in 0..<500 { c.update(0.6, Double(i) / 50) }
        XCTAssertEqual(c.result, .fails)
        for i in 500..<700 { c.update(c.angle, Double(i) / 50) }
        XCTAssertEqual(c.result, .works)
    }

    private func person(_ x: Double, height: Double = 0.4) -> Detection { Detection(xMin: x - 0.06, yMin: -0.2, xMax: x + 0.06, yMax: height - 0.2) }

    func testPickerTakesTheOnlyOne() {
        var p = SubjectPicker(), found: Double?
        for i in 0..<40 where found == nil {
            let t = Double(i) / 15
            if p.update([person(0.01 * Double(i))], raisedArms: nil, t) == .only(0) { found = t }
        }
        assertClose(found, 1, 0.07)
        // Two people: nobody, unless one raises both arms.
        p = SubjectPicker()
        for i in 0..<60 { XCTAssertNil(p.update([person(0), person(0.5)], raisedArms: nil, Double(i) / 15)) }
        var arms: SubjectPicker.Choice?
        for i in 60..<90 where arms == nil { arms = p.update([person(0), person(0.5)], raisedArms: 1, Double(i) / 15) }
        XCTAssertEqual(arms, .raisedArms(1))
        // Somebody else each time, or a tiny figure far away, does not count.
        p = SubjectPicker()
        for i in 0..<60 { XCTAssertNil(p.update([person(i % 2 == 0 ? -0.5 : 0.5)], raisedArms: nil, Double(i) / 15)) }
        p = SubjectPicker()
        for i in 0..<60 { XCTAssertNil(p.update([person(0, height: 0.05)], raisedArms: nil, Double(i) / 15)) }
    }

    func testLog() throws {
        var lines: [String] = []
        let log = FlightLog { lines.append($0) }
        log.write("state", 1.23456, ["to": "ready", "ok": true, "x": .list([1, .nan, 2.00049]), "bad": .number(.infinity)])
        XCTAssertEqual(lines, [#"{"bad":null,"kind":"state","ok":true,"t":1.235,"to":"ready","x":[1,null,2]}"#])
        // On disk: one object per line, readable at any moment.
        let folder = FileManager.default.temporaryDirectory.appendingPathComponent("dragon-\(UUID().uuidString)")
        defer { try? FileManager.default.removeItem(at: folder) }
        let file = try FlightLog(folder: folder, date: Date(timeIntervalSince1970: 0))
        for i in 0..<3 { file.write("n", Double(i)) }
        let text = try String(contentsOf: XCTUnwrap(file.url), encoding: .utf8)
        XCTAssertEqual(text.split(separator: "\n").count, 3)
        XCTAssertEqual(file.url?.pathExtension, "jsonl")
    }
}
