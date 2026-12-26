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
        (t.voltage, t.current, t.usedMAh, t.altitude) = (16.6, 0.5, 0, 400)
        var gauge = BatteryGauge(ParameterSet(drone: .small, battery: .liion, profile: .retrace), .small, .liion)
        gauge.update(t, 0)
        return Preflight(settings: FlightSettings(.small), telemetry: t, gauge: gauge, needed: 0.6, parameters: .ok, sensors: SensorHealth(fitted: 7),
                         ringAlive: true, phone: PhoneStatus(), remoteIDConfirmed: true, cradle: .works, person: .good(5))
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
        // The reminder about cold packs is always there for Li-ion.
        XCTAssertEqual(gates.filter { $0.state == .hint }.map(\.id), [.pack])
        XCTAssert(gates.allSatisfy { !$0.text.isEmpty })
        XCTAssertEqual(gates.first { $0.id == .battery }?.text.contains("8 minutes"), true)
    }

    func testEachReasonStopsTheFlight() {
        let reasons: [(Gate.Kind, Gate.State, (inout Preflight) -> Void)] = [
            (.flightController, .waiting, { $0.telemetry.prearmOK = false }),
            (.flightController, .blocked, { $0.telemetry.armed = true }),
            (.flightController, .blocked, { $0.telemetry.prearmOK = false; $0.telemetry.armingProblems = ["Compass not calibrated"] }),
            (.flightController, .blocked, { $0.telemetry.prearmOK = false; $0.sensors = SensorHealth(fitted: 7, fault: "Sensor 2.", blocksArming: true) }),
            (.settings, .waiting, { $0.parameters = nil }),
            (.settings, .waiting, { $0.parameters = .unreadable(3) }),
            (.position, .waiting, { $0.telemetry.estimatorFlags |= MAV.EKFFlag.constPosMode }),
            (.position, .waiting, { $0.telemetry.state = nil }),
            (.gps, .waiting, { $0.telemetry.gpsFix = 2 }),
            (.gps, .waiting, { $0.telemetry.satellites = 7 }),
            (.gps, .waiting, { $0.telemetry.hdop = nil }),
            (.home, .waiting, { $0.telemetry.home = nil }),
            (.battery, .blocked, { $0.needed = 1.01 }),
            (.sensors, .blocked, { $0.sensors = nil }),
            (.sensors, .blocked, { $0.sensors = SensorHealth(fitted: 7, fault: "Sensor 2.") }),
            (.sensors, .waiting, { $0.ringAlive = false }),
            (.camera, .blocked, { $0.phone.mounting = nil }),
            (.camera, .waiting, { $0.phone.cameraRunning = false }),
            (.camera, .waiting, { $0.cradle = .running }),
            (.camera, .blocked, { $0.cradle = .fails }),
            (.camera, .blocked, { $0.sensors = SensorHealth(fitted: 7, cradleOverload: true) }),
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
        XCTAssertEqual(gate(.person) { $0.person = .tooClose(2, needed: 3.45) }?.text, "2 metres away. Step back to at least 4 metres.")
        XCTAssertEqual(gate(.voice) { $0.phone.voiceLink = false }?.state, .hint)
        // Open field: no sensors needed, but the screen says what that means.
        let g = gate(.sensors) { $0.settings.obstacles = .open; $0.sensors = nil }
        XCTAssertEqual(g?.state, .hint)
        XCTAssertEqual(g?.text.contains("nothing is in the way"), true)
    }

    func testBatteryPacks() {
        XCTAssertEqual(gate(.pack) { $0.settings.battery = .lipo }?.state, .good)
        XCTAssertEqual(gate(.pack) { _ in }?.text, Pack.coldAdvice)
        // 1800 m: density altitude passes 2000 m a few degrees above the standard temperature there.
        assertClose(Pack.thinAirTemperature(altitude: 1800), 8.9, 0.1)
        XCTAssertEqual(gate(.pack) { $0.telemetry.altitude = 1800 }?.text.contains("warmer than 9 °C"), true)
        XCTAssertEqual(gate(.pack) { $0.telemetry.altitude = 2500 }?.text.contains("use the LiPo pack"), true)
        XCTAssertEqual(gate(.pack) { $0.settings.drone = .large; $0.telemetry.altitude = 2500 }?.text, Pack.coldAdvice)
    }

    func testMessagesInPlainWords() {
        // Texts as ArduCopter 4.7 sends them.
        for (message, word, waits) in [
            ("Compass not healthy", "compass", false), ("GPS 1: Bad fix", "sky", true), ("Need Position Estimate", "position", true),
            ("AHRS: EKF3 waiting for GPS config data", "sky", true), ("Battery 1 below minimum arming voltage", "battery", false),
            ("Battery 1 low voltage failsafe", "battery", false), ("Proximity 45 deg, 0.4m (want > 0.6m)", "too close", true),
            ("PRX1: No Data", "sensors", false), ("Gyros inconsistent", "still", true), ("Compass calibrated requires reboot", "restart", false),
            ("Leaning", "level", false), ("Something new", "Something new", false),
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

    func testHeartbeatsComeByThemselves() {
        let lock = NSLock()
        var parser = MAVLinkParser(), times: [Double] = []
        let writer = LinkWriter { bytes, _ in
            lock.lock()
            parser.feed(bytes) { if $0.message == MAV.Heartbeat.id, $0.system == 255 { times.append(ProcessInfo.processInfo.systemUptime) } }
            lock.unlock()
        }
        func count() -> Int {
            lock.lock()
            defer { lock.unlock() }
            return times.count
        }
        let pump = HeartbeatPump(writer, interval: 0.05, patience: 0.5)
        // Nobody else does anything; the main thread is blocked.
        pump.loopIsAlive()
        Thread.sleep(forTimeInterval: 0.4)
        XCTAssertGreaterThan(count(), 4)
        // The flight logic wants silence.
        pump.loopIsAlive(sending: false)
        Thread.sleep(forTimeInterval: 0.1)
        let quiet = count()
        Thread.sleep(forTimeInterval: 0.3)
        XCTAssertEqual(count(), quiet)
        pump.loopIsAlive()
        Thread.sleep(forTimeInterval: 0.2)
        XCTAssertGreaterThan(count(), quiet)
        // The flight logic has died: no more signs of life.
        Thread.sleep(forTimeInterval: 0.6)
        let dead = count()
        Thread.sleep(forTimeInterval: 0.3)
        XCTAssertEqual(count(), dead)
    }
}
