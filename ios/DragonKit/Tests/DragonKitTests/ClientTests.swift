import XCTest
@testable import DragonKit

/// The MAVLink client against a flight controller that is played by the test.
final class ClientTests: XCTestCase {
    /// Both ends of a link and one clock.
    private final class Bench {
        var now = 100.0
        /// The flight controller's clock is behind the phone's by this.
        let offset = 60.0
        var sent: [MAVFrame] = []
        private(set) var client: AutopilotClient!
        private var parser = MAVLinkParser(), sequence: UInt8 = 0

        init() {
            client = AutopilotClient(writer: LinkWriter { [unowned self] bytes, _ in parser.feed(bytes) { self.sent.append($0) } })
        }

        /// What the flight logic does before a flight.
        func beat() {
            for _ in 0..<60 {
                tick()
                client.heartbeat()
            }
            sent.removeAll()
        }

        func receive<M: MAVLinkMessage>(_ m: M, system: UInt8 = 1, component: UInt8 = 1) {
            sequence &+= 1
            client.receive(MAVLinkEncoder.frame(m, sequence: sequence, system: system, component: component), at: now)
        }

        func heartbeat(_ mode: UInt32 = 4, armed: Bool = false, system: UInt8 = 1, component: UInt8 = 1) {
            receive(MAV.Heartbeat(customMode: mode, type: 2, autopilot: MAV.Autopilot.ardupilotmega, baseMode: armed ? 0x80 | 1 : 1), system: system, component: component)
        }

        /// The flight controller answers clock requests as ArduPilot does.
        func answerClock() {
            for f in sent { if let r = f.decode(MAV.Timesync.self), r.tc1 == 0 { receive(MAV.Timesync(tc1: Int64((now - offset) * 1e9), ts1: r.ts1)) } }
            sent.removeAll { $0.message == MAV.Timesync.id }
        }

        func tick(_ seconds: Double = 0.05) {
            now += seconds
            client.tick(now)
        }

        func commands(_ id: UInt16) -> [MAV.CommandLong] { sent.compactMap { $0.decode(MAV.CommandLong.self) }.filter { $0.command == id } }
    }

    func testCommandsAreRepeatedUntilAnswered() {
        let b = Bench()
        b.heartbeat()
        b.beat()
        var outcome: CommandOutcome?
        b.client.arm { outcome = $0 }
        XCTAssertEqual(b.commands(400).count, 1)
        for _ in 0..<16 { b.tick(0.1) }
        XCTAssertEqual(b.commands(400).map(\.confirmation), [0, 1, 2])
        XCTAssertNil(outcome)
        // Answers for another command, or to another ground station, do not count.
        b.receive(MAV.CommandAck(command: 176, result: 0))
        b.receive(MAV.CommandAck(command: 400, result: 0, targetSystem: 42))
        XCTAssertNil(outcome)
        b.receive(MAV.CommandAck(command: 400, result: 4, targetSystem: 255))
        XCTAssertEqual(outcome, .refused(4))
        // No answer at all: five attempts.
        outcome = nil
        b.sent.removeAll()
        b.client.disarm { outcome = $0 }
        for _ in 0..<50 { b.tick(0.1) }
        XCTAssertEqual(b.commands(400).count, 5)
        XCTAssertEqual(outcome, .noAnswer)
        // "In progress" buys time.
        outcome = nil
        b.sent.removeAll()
        b.client.takeOff(to: 3) { outcome = $0 }
        b.receive(MAV.CommandAck(command: 22, result: 5))
        for _ in 0..<30 { b.tick(0.1) }
        XCTAssertEqual(b.commands(22).count, 1)
        b.receive(MAV.CommandAck(command: 22, result: 0))
        XCTAssertEqual(outcome, .accepted)
    }

    func testOneCommandOfAKindAtATime() {
        let b = Bench()
        b.heartbeat()
        var order: [String] = []
        b.client.command(511, [30]) { _ in order.append("first") }
        b.client.command(511, [32]) { _ in order.append("second") }
        XCTAssertEqual(b.commands(511).map(\.param1), [30])
        b.receive(MAV.CommandAck(command: 511, result: 0))
        XCTAssertEqual(b.commands(511).map(\.param1), [30, 32])
        b.receive(MAV.CommandAck(command: 511, result: 0))
        XCTAssertEqual(order, ["first", "second"])
        // Only the newest wish for a flight mode counts.
        var old = 0, new = 0
        b.client.setMode(.guided) { _ in old += 1 }
        b.client.setMode(.land) { _ in new += 1 }
        b.receive(MAV.CommandAck(command: 176, result: 0))
        XCTAssertEqual([old, new], [0, 1])
        XCTAssertEqual(b.commands(176).last?.param2, 9)
    }

    /// "Almost standing" counts only where the drone can be that low by its own height.
    func testBlockedHeightSensor() {
        /// What gets through while the drone climbs or sinks by `rate` m/s from `height` for 6 s. `sees`: the sensor's reading at a height.
        func through(_ s: inout HeightSensor, from height: Double, _ rate: Double, at start: Double, armed: Bool = true, sees: (Double) -> Double) -> [Double?] {
            (0..<60).map { i in
                let h = height + rate * Double(i) / 10
                return s.reading(sees(h), height: h, standing: 0.12, armed: armed, start + Double(i) / 10)
            }
        }
        // Blocked from the start: found out when the drone is a metre up, and a second later nothing gets through any more.
        var s = HeightSensor()
        XCTAssertEqual(through(&s, from: 0, 0, at: 0, armed: false) { _ in 0.12 }.last, 0.12)
        let climb = through(&s, from: 0, 0.5, at: 10) { _ in 0.12 }
        XCTAssertEqual(climb.firstIndex(of: nil), 31, "a metre at 0.5 m/s takes 2 s")
        XCTAssert(climb[31...].allSatisfy { $0 == nil })
        // It works again.
        assertClose(s.reading(3, height: 3, standing: 0.12, armed: true, 20), 3)
        // A leaf in level flight, 5 m up; the drone sinks with it on the sensor, and lands.
        s = HeightSensor()
        _ = through(&s, from: 5.12, 0, at: 0) { $0 }
        let leaf = through(&s, from: 5.12, 0, at: 10) { _ in 0.15 }
        XCTAssertEqual(leaf.firstIndex(of: nil), 10)
        XCTAssert(leaf[10...].allSatisfy { $0 == nil })
        XCTAssertEqual(through(&s, from: 1.1, 0, at: 20) { _ in 0.15 }.last, 0.15, "by its own height it may stand now")
        // The top of a hedge passes by below: that is a real height.
        s = HeightSensor()
        _ = through(&s, from: 2.5, 0, at: 0) { $0 }
        XCTAssertEqual(s.reading(0.3, height: 2.5, standing: 0.12, armed: true, 6), 0.3)
        XCTAssertEqual(s.reading(0.35, height: 2.5, standing: 0.12, armed: true, 6.8), 0.35)
        assertClose(s.reading(2.5, height: 2.5, standing: 0.12, armed: true, 7.1), 2.5)
        // Down to a place 4 m above the start: the readings came down with the drone, so it stands.
        s = HeightSensor()
        _ = through(&s, from: 0.12, 0, at: 0, armed: false) { $0 }
        _ = through(&s, from: 7, 0, at: 10) { $0 - 4 }
        let hill = through(&s, from: 7, -0.5, at: 20) { max($0 - 4, 0.12) }
        XCTAssert(hill.allSatisfy { $0 != nil })
        assertClose(hill.last ?? nil, 0.12)
        // The app has started in mid-air: it cannot know.
        s = HeightSensor()
        XCTAssertNil(s.reading(0.12, height: 4, standing: 0.12, armed: true, 0))
        assertClose(s.reading(2, height: 4, standing: 0.12, armed: true, 0.1), 2)
    }

    /// The core forgets the person after a step whose time was wrong. So no stamp may lie ahead of the present or far behind it.
    func testStampsAreNeverInTheFuture() throws {
        let b = Bench()
        var states: [VehicleState] = []
        b.client.onState = { states.append($0) }
        b.heartbeat()
        for _ in 0..<5 {
            b.tick(0.1)
            b.answerClock()
        }
        b.client.setDatum(.zero)
        b.heartbeat(armed: true)
        b.tick()
        /// A state whose stamp differs from now by `ahead`, s. The drone flies north at 10 m/s, 1 m from the start 0.1 s earlier.
        func state(_ ahead: Double) -> VehicleState? {
            let boot = b.now - b.offset + ahead, before = states.count
            b.receive(MAV.LocalPositionNed(timeBootMs: UInt32(((boot - 0.1) * 1000).rounded()), x: 1, y: 0, z: -3, vx: 10, vy: 0, vz: 0))
            b.receive(MAV.Attitude(timeBootMs: UInt32((boot * 1000).rounded()), roll: 0, pitch: 0, yaw: 0))
            return states.count > before ? states.last : nil
        }
        assertClose(try XCTUnwrap(state(-0.03)).time, b.now - 0.03, 0.003)
        // The clocks agree to a quarter of a second at worst. The stamp is cut, the place stays right.
        let early = try XCTUnwrap(state(0.25))
        XCTAssertEqual(early.time, b.now)
        assertClose(early.position.x, 2, 0.02)
        // Two seconds on its way over a bad link: nothing is better than that.
        b.tick(2)
        XCTAssertNil(state(-2))
        XCTAssertEqual(b.client.telemetry.state, early)
        XCTAssertNotNil(state(-0.9))
        // Two seconds ahead is another clock. The next message shows that, and the clocks are compared anew.
        XCTAssertNil(state(2))
        XCTAssertNil(state(-0.03))
        b.tick(0.1)
        b.answerClock()
        assertClose(try XCTUnwrap(state(-0.03)).time, b.now - 0.03, 0.003)
    }

    func testStateFromTelemetry() throws {
        let b = Bench()
        var states: [VehicleState] = []
        b.client.onState = { states.append($0) }
        b.heartbeat()
        for _ in 0..<5 {
            b.tick(0.1)
            b.answerClock()
        }
        assertClose(b.client.clock.offset, b.offset, 0.002)
        func fly(_ x: Float, _ vx: Float) {
            let boot = UInt32(((b.now - b.offset) * 1000).rounded())
            b.receive(MAV.LocalPositionNed(timeBootMs: boot - 40, x: x, y: 2, z: -3, vx: vx, vy: 0, vz: 0))
            b.receive(MAV.Attitude(timeBootMs: boot, roll: 0.1, pitch: -0.2, yaw: 1.5))
        }
        // Disarmed: it stands at zero.
        fly(7, 0.3)
        XCTAssertEqual(states.last?.position, .zero)
        XCTAssertEqual(states.last?.velocity, .zero)
        // With a take-off point: relative to it, and carried on to the moment of the attitude.
        b.client.setDatum(Vec3(5, 2, 0))
        b.heartbeat(armed: true)
        b.tick()
        fly(8, 2)
        let s = try XCTUnwrap(states.last)
        assertClose(s.position, Vec3(3.08, 0, -3), 1e-3)
        assertClose(s.time, b.now, 0.003)
        assertClose(s.pitch, -0.2, 1e-6)
        // Height above ground only when the sensor is healthy and in its range.
        b.receive(MAV.SysStatus(onboardControlSensorsHealth: MAV.SysSensor.sensorLaserPosition | MAV.SysSensor.prearmCheck, voltageBattery: 15400, currentBattery: 1520, batteryRemaining: 80))
        b.receive(MAV.Rangefinder(distance: 3))
        fly(8, 2)
        assertClose(b.client.telemetry.state?.heightAboveGround, 3 * cos(0.1) * cos(0.2), 1e-6)
        b.receive(MAV.Rangefinder(distance: 5))
        fly(8, 2)
        XCTAssertNil(b.client.telemetry.state?.heightAboveGround)
        // Nothing below: 0, less than it can measure, its limit, more than that, or no number at all. For ArduPilot the sensor is healthy then.
        for nothing in [0, -1, 0.01, 4.95, 12, .infinity, .nan] as [Float] {
            b.receive(MAV.Rangefinder(distance: 3))
            b.receive(MAV.Rangefinder(distance: nothing))
            fly(8, 2)
            XCTAssertNil(b.client.telemetry.state?.heightAboveGround, "\(nothing)")
        }
        // Dead, says the flight controller.
        b.receive(MAV.SysStatus(onboardControlSensorsHealth: MAV.SysSensor.prearmCheck))
        b.receive(MAV.Rangefinder(distance: 3))
        fly(8, 2)
        XCTAssertNil(b.client.telemetry.state?.heightAboveGround)
        b.receive(MAV.SysStatus(onboardControlSensorsHealth: MAV.SysSensor.sensorLaserPosition | MAV.SysSensor.prearmCheck, voltageBattery: 15400, currentBattery: 1520, batteryRemaining: 80))
        b.receive(MAV.Rangefinder(distance: 3))
        fly(8, 2)
        XCTAssertNotNil(b.client.telemetry.state?.heightAboveGround)
        // An old reading says nothing: the motors may be stopped because of it.
        b.receive(MAV.Rangefinder(distance: 0.12))
        b.tick(0.3)
        fly(8, 2)
        XCTAssertNotNil(b.client.telemetry.state?.heightAboveGround)
        b.tick(0.3)
        fly(8, 2)
        XCTAssertNil(b.client.telemetry.state?.heightAboveGround)
        XCTAssert(b.client.telemetry.prearmOK)
        assertClose(b.client.telemetry.voltage, 15.4)
        assertClose(b.client.telemetry.current, 15.2)
        // Garbage in the numbers never gets through.
        let count = states.count
        b.receive(MAV.LocalPositionNed(timeBootMs: UInt32((b.now - b.offset) * 1000), x: .nan, y: 0, z: 0, vx: 0, vy: 0, vz: 0))
        b.receive(MAV.Attitude(timeBootMs: UInt32((b.now - b.offset) * 1000), roll: 0, pitch: 0, yaw: 0))
        XCTAssertEqual(states.count, count)
    }

    /// Stage 1 of the test plan: how far the satellite position moves while the drone stands still.
    func testPositionWander() throws {
        let b = Bench()
        b.heartbeat()
        func stand(_ seconds: Int, _ place: (Double) -> (Double, Double)) {
            for i in 0..<seconds * 5 {
                b.now += 0.2
                let (x, y) = place(Double(i) / 5)
                b.receive(MAV.LocalPositionNed(timeBootMs: UInt32((b.now - b.offset) * 1000), x: Float(x), y: Float(y)))
            }
        }
        var wander: PositionWander { b.client.telemetry.wander }
        // Without a position there is nothing to see.
        stand(70) { _ in (0, 0) }
        XCTAssertNil(wander.lastMinute)
        b.receive(MAV.EkfStatusReport(flags: 831))
        XCTAssertEqual(b.client.telemetry.positionSource, .satellites)
        // Somebody puts the drone down, 30 m farther on.
        stand(59) { t in (t < 10 ? 3 * t : 30, 0) }
        XCTAssertNil(wander.most)
        stand(3) { _ in (30, 0) }
        XCTAssertGreaterThan(try XCTUnwrap(wander.lastMinute), 25)
        // Then the position goes to and fro, 2 m within four minutes, and slowly away to the east.
        func wanders(_ t: Double) -> (Double, Double) { (30 + sin(2 * .pi * t / 240), 0.01 * t) }
        stand(600, wanders)
        XCTAssertGreaterThan(try XCTUnwrap(wander.most), 25, "it is not forgotten yet")
        stand(70) { wanders(600 + $0) }
        // The steepest minute of the sine: 2 sin(pi / 4).
        XCTAssertEqual(try XCTUnwrap(wander.most), 2 * sin(.pi / 4), accuracy: 0.05)
        XCTAssertLessThan(try XCTUnwrap(wander.lastMinute), try XCTUnwrap(wander.most) + 0.001)
        // In the air it moves for other reasons.
        b.heartbeat(armed: true)
        stand(1) { _ in (30, 0) }
        XCTAssertNil(wander.most)
    }

    func testOthersOnTheLinkAreIgnored() {
        let b = Bench()
        b.heartbeat(4)
        // The obstacle board shares the system id; another ground station has its own.
        b.receive(MAV.Heartbeat(customMode: 9, type: 18, autopilot: 8, baseMode: 0), component: 196)
        b.receive(MAV.Heartbeat(customMode: 0, type: 6, autopilot: 8, baseMode: 0x80), system: 254, component: 190)
        XCTAssertEqual(b.client.telemetry.mode, .guided)
        XCTAssert(!b.client.telemetry.armed)
        b.receive(MAV.SysStatus(voltageBattery: 11000), component: 196)
        XCTAssertNil(b.client.telemetry.voltage)
    }

    func testMessageRatesAreAskedForAgainAfterARestart() {
        let b = Bench()
        b.heartbeat()
        func answerAll(_ seconds: Double) {
            var done = 0
            for _ in 0..<Int(seconds / 0.05) {
                b.tick()
                b.answerClock()
                let asked = b.commands(511).count + b.commands(512).count
                while done < asked {
                    done += 1
                    b.receive(MAV.CommandAck(command: 511, result: 0))
                    b.receive(MAV.CommandAck(command: 512, result: 0))
                }
                let boot = UInt32(max(b.now - b.offset, 0) * 1000)
                b.receive(MAV.LocalPositionNed(timeBootMs: boot))
                b.receive(MAV.Attitude(timeBootMs: boot))
            }
        }
        answerAll(4)
        XCTAssertEqual(Set(b.commands(511).map { UInt32($0.param1) }), Set(AutopilotClient.streams.map(\.message)))
        b.sent.removeAll()
        answerAll(10)
        XCTAssertEqual(b.commands(511).count, 0, "asked once, not all the time")
        // Its clock starts again at zero.
        b.receive(MAV.Attitude(timeBootMs: 500))
        b.tick(2.5)
        b.tick()
        XCTAssertGreaterThan(b.commands(511).count, 0)
    }

    func testTextsAndArmingProblems() {
        let b = Bench()
        var texts: [String] = []
        b.client.onText = { texts.append($0.text) }
        b.heartbeat()
        b.receive(MAV.Statustext(severity: 2, text: "PreArm: Compass not calibrated"))
        b.receive(MAV.Statustext(severity: 2, text: "PreArm: Compass not calibrated"))
        // A long one comes in pieces, here in the wrong order.
        let long = "PreArm: Proximity 45 deg, 0.35m (want > 0.60m) and some more words"
        b.receive(MAV.Statustext(severity: 2, text: String(long.prefix(50)), id: 7, chunkSeq: 0))
        b.receive(MAV.Statustext(severity: 2, text: String(long.dropFirst(50)), id: 7, chunkSeq: 1))
        XCTAssertEqual(texts.last, long)
        XCTAssertEqual(b.client.telemetry.armingProblems, ["Compass not calibrated", String(long.dropFirst(8))])
        // The next check finds something else: what was wrong before is over.
        b.now += 3
        b.receive(MAV.Statustext(severity: 2, text: "PreArm: Battery 1 low voltage"))
        XCTAssertEqual(b.client.telemetry.armingProblems, ["Battery 1 low voltage"])
        b.receive(MAV.SysStatus(onboardControlSensorsHealth: MAV.SysSensor.prearmCheck))
        XCTAssertEqual(b.client.telemetry.armingProblems, [])
    }

    /// P1 and P12: the sign of life comes from the flight logic, and without it nothing starts.
    func testHeartbeats() {
        let b = Bench()
        b.heartbeat()
        func beats() -> Int { b.sent.filter { $0.message == MAV.Heartbeat.id }.count }
        for _ in 0..<100 { b.tick() }
        XCTAssertEqual(beats(), 0, "the client does not invent one")
        var outcome: CommandOutcome?
        b.client.arm { outcome = $0 }
        XCTAssertNotNil(outcome)
        XCTAssertEqual(b.commands(400).count, 0)
        // Twenty rounds a second, one heartbeat about every second.
        for _ in 0..<200 {
            b.tick()
            b.client.heartbeat()
        }
        XCTAssertEqual(beats(), 12, accuracy: 1)
        b.client.arm { _ in }
        XCTAssertEqual(b.commands(400).count, 1)
        b.receive(MAV.CommandAck(command: 400, result: 0))
        // The flight logic hangs.
        let n = beats()
        for _ in 0..<40 { b.tick() }
        XCTAssertEqual(beats(), n)
        b.sent.removeAll()
        b.client.arm { _ in }
        XCTAssertEqual(b.commands(400).count, 0)
    }

    /// P4: the flight controller flies as fast as it is told, so nothing faster may leave the app.
    func testSpeedLimit() throws {
        let b = Bench()
        b.heartbeat()
        func sent(_ v: Vec3, _ yaw: Double = 0) throws -> (Vec3, Double) {
            b.client.fly(velocity: v, yawRate: yaw)
            let m = try XCTUnwrap(b.sent.last?.decode(MAV.SetPositionTargetLocalNed.self))
            return (Vec3(Double(m.vx), Double(m.vy), Double(m.vz)), Double(m.yawRate))
        }
        // The small drone's until somebody has said which one it is.
        for (drone, h, up, down) in [(Drone?.none, 4.0, 2.0, 1.5), (.small, 4, 2, 1.5), (.large, 12, 3, 2)] {
            if let drone { b.client.speedLimit = drone.speedLimit }
            assertClose(try sent(Vec3(-18, 24, 0)).0, Vec3(-0.6 * h, 0.8 * h, 0), 1e-5)
            assertClose(try sent(Vec3(1, 1, -9)).0, Vec3(1, 1, -up), 1e-5)
            assertClose(try sent(Vec3(0, 0, 9)).0, Vec3(0, 0, down), 1e-5)
            assertClose(try sent(Vec3(0.5, -1, 0.3), 1).0, Vec3(0.5, -1, 0.3), 1e-6)
            assertClose(try sent(.zero, 40).1, 2, 1e-6)
        }
    }

    /// P13 and P8: what the guard script inside the flight controller says.
    func testGuardScript() {
        let b = Bench()
        let f = MAV.EKFFlag.self, flying = f.attitude | f.velocityHoriz | f.velocityVert
        b.heartbeat()
        XCTAssert(!b.client.telemetry.guardIsAlive(b.now))
        b.receive(MAV.NamedValueFloat(value: 7, name: "OTHER"))
        XCTAssert(!b.client.telemetry.guardIsAlive(b.now))
        b.receive(MAV.NamedValueFloat(value: 3, name: "DGUARD"))
        XCTAssertEqual(b.client.telemetry.guardVersion, 3)
        b.now += 2.9
        XCTAssert(b.client.telemetry.guardIsAlive(b.now))
        b.now += 0.2
        XCTAssert(!b.client.telemetry.guardIsAlive(b.now))

        b.receive(MAV.EkfStatusReport(flags: flying | f.posHorizRel | f.posHorizAbs | f.predPosHorizRel | f.predPosHorizAbs))
        XCTAssertEqual(b.client.telemetry.positionSource, .satellites)
        b.receive(MAV.Statustext(severity: 2, text: "Guard: no GPS, optical flow in use"))
        XCTAssertEqual(b.client.telemetry.positionSource, .opticalFlow, "at once, before the estimator says so")
        b.receive(MAV.EkfStatusReport(flags: flying | f.posHorizRel | f.predPosHorizRel))
        XCTAssertEqual(b.client.telemetry.positionSource, .opticalFlow)
        b.receive(MAV.EkfStatusReport(flags: flying))
        XCTAssertEqual(b.client.telemetry.positionSource, .none)
        b.receive(MAV.EkfStatusReport(flags: flying | f.posHorizRel | f.posHorizAbs | f.predPosHorizRel | f.predPosHorizAbs))
        b.receive(MAV.Statustext(severity: 5, text: "Guard: GPS in use"))
        XCTAssertEqual(b.client.telemetry.positionSource, .satellites)
        b.receive(MAV.EkfStatusReport(flags: flying | f.posHorizAbs | f.predPosHorizAbs | f.constPosMode))
        XCTAssertEqual(b.client.telemetry.positionSource, .none)
    }

    /// P13 and P14: what it says about the stop switch.
    func testStopSwitchReports() {
        let b = Bench()
        func now() -> StopSwitch? { b.client.telemetry.stopSwitchNow(b.now) }
        b.heartbeat()
        XCTAssertNil(now())
        for (value, state) in [(Float(0), StopSwitch.notHeard), (1, .ready), (2, .landNow), (3, .motorsOff), (4, .notSetUp), (5, .notFitted)] {
            b.receive(MAV.NamedValueFloat(value: value, name: "DSTOP"))
            XCTAssertEqual(now(), state)
        }
        // What this app does not know counts as nothing, and neither does what is no number.
        for value in [Float(6), -1, .nan, .infinity, 1e30] {
            b.receive(MAV.NamedValueFloat(value: 1, name: "DSTOP"))
            XCTAssertEqual(now(), .ready)
            b.receive(MAV.NamedValueFloat(value: value, name: "DSTOP"))
            XCTAssertNil(now(), "\(value)")
            b.receive(MAV.NamedValueFloat(value: value, name: "DGUARD"))
        }
        // A short flip that is over before anybody looks.
        b.now += 1
        b.receive(MAV.NamedValueFloat(value: 2, name: "DSTOP"))
        b.receive(MAV.NamedValueFloat(value: 1, name: "DSTOP"))
        XCTAssertEqual(now(), .ready)
        XCTAssertEqual(b.client.telemetry.stopSwitchUsed, b.now)
        b.now += 2.9
        XCTAssertEqual(now(), .ready)
        b.now += 0.2
        XCTAssertNil(now(), "too old")
        // The text that comes with it says the same.
        for (text, state) in [("LAND NOW", StopSwitch.landNow), ("MOTORS OFF", .motorsOff)] {
            b.now += 1
            b.receive(MAV.Statustext(severity: 2, text: "Guard: stop switch is at \(text)"))
            XCTAssertEqual(now(), state)
            XCTAssertEqual(b.client.telemetry.stopSwitchUsed, b.now)
        }
        // On the ground it gives the same reason for not starting.
        b.now += 1
        b.receive(MAV.Statustext(severity: 2, text: "PreArm: Guard: stop switch is at LAND NOW"))
        XCTAssertNotEqual(b.client.telemetry.stopSwitchUsed, b.now)
        XCTAssertEqual(b.client.telemetry.armingProblems, ["Guard: stop switch is at LAND NOW"])
    }

    /// P14: what has not been answered yet must not be repeated after somebody has used the stop switch.
    func testForgottenRequests() {
        let b = Bench()
        b.heartbeat()
        var answers = 0
        let started = b.sent.count
        b.client.setMode(.guided) { _ in answers += 1 }
        b.client.takeOff(to: 2) { _ in answers += 1 }
        b.client.setHome(GeoPoint(latitude: 47, longitude: 8), altitude: 400) { _ in answers += 1 }
        b.client.disarm { _ in answers += 1 }
        XCTAssertEqual(b.sent.count, started + 4)
        b.client.forgetRequests()
        for _ in 0..<100 {
            b.now += 0.1
            b.client.tick(b.now)
        }
        func isRequest(_ f: MAVFrame) -> Bool {
            let ids = [MAV.Cmd.doSetMode, MAV.Cmd.navTakeoff, MAV.Cmd.doSetHome, MAV.Cmd.componentArmDisarm]
            return f.decode(MAV.CommandLong.self).map { ids.contains($0.command) } ?? f.decode(MAV.CommandInt.self).map { ids.contains($0.command) } ?? false
        }
        XCTAssertEqual(b.sent.dropFirst(started).filter(isRequest).count, 4, "each only once")
        XCTAssertEqual(answers, 0)
    }

    /// P7 and P9: the exact numbers matter.
    func testRareCommandsOnTheWire() throws {
        let b = Bench()
        b.heartbeat()
        b.client.stopMotorsOnGround { _ in }
        XCTAssertEqual(b.commands(400).map { [$0.param1, $0.param2] }, [[0, 21196]])
        b.receive(MAV.CommandAck(command: 400, result: 0))
        b.client.setHomeHere { _ in }
        XCTAssertEqual(b.commands(179).map(\.param1), [1])
        b.receive(MAV.CommandAck(command: 179, result: 0))
        b.client.setOrigin(GeoPoint(latitude: 47.1, longitude: 8.5), altitude: 431.5)
        let o = try XCTUnwrap(b.sent.last?.decode(MAV.SetGpsGlobalOrigin.self))
        XCTAssertEqual([o.latitude, o.longitude, o.altitude], [471_000_000, 85_000_000, 431_500])
        let n = b.sent.count
        b.client.setOrigin(GeoPoint(latitude: 0, longitude: 0), altitude: 0)
        XCTAssertEqual(b.sent.count, n)
        // In the air this would make it forget its way back.
        b.heartbeat(armed: true)
        var outcome: CommandOutcome?
        b.client.setHomeHere { outcome = $0 }
        XCTAssertNotNil(outcome)
        XCTAssertEqual(b.sent.count, n)
    }

    func testFlightCommandsOnTheWire() throws {
        let b = Bench()
        b.heartbeat()
        b.beat()
        b.client.fly(velocity: Vec3(1, -2, 0.5), yawRate: 0.3)
        let v = try XCTUnwrap(b.sent.last?.decode(MAV.SetPositionTargetLocalNed.self))
        XCTAssertEqual(v.typeMask, 0b0101_1100_0111, "velocity and yaw rate only")
        XCTAssertEqual([v.vx, v.vy, v.vz, v.yawRate], [1, -2, 0.5, 0.3])
        XCTAssertEqual(v.coordinateFrame, 1)
        b.client.tiltCamera(to: radians(-20))
        let g = try XCTUnwrap(b.sent.last?.decode(MAV.GimbalManagerSetPitchyaw.self))
        assertClose(Double(g.pitch), radians(-20), 1e-6)
        b.client.setHome(GeoPoint(latitude: 47.123456789, longitude: -8.5), altitude: 431.5) { _ in }
        let h = try XCTUnwrap(b.sent.last?.decode(MAV.CommandInt.self))
        XCTAssertEqual([h.x, h.y], [471_234_568, -85_000_000])
        XCTAssertEqual(h.z, 431.5)
        XCTAssertEqual(h.frame, 0, "above mean sea level")
        // Nonsense is not sent.
        let n = b.sent.count
        b.client.fly(velocity: Vec3(.nan, 0, 0), yawRate: 0)
        b.client.tiltCamera(to: .infinity)
        var refused: CommandOutcome?
        b.client.setHome(GeoPoint(latitude: 0, longitude: 0), altitude: 0) { refused = $0 }
        XCTAssertEqual(b.sent.count, n)
        XCTAssertNotNil(refused)
        // The mission is over: whoever waits for an answer hears about it.
        var outcome: CommandOutcome?
        b.client.arm { outcome = $0 }
        b.client.reset()
        XCTAssertEqual(outcome, .noAnswer)
        XCTAssertNil(b.client.telemetry.lastHeartbeat)
    }

    func testNoiseOnTheLine() {
        let b = Bench()
        var dice = Dice(5)
        for _ in 0..<3000 {
            b.now += 0.01
            b.client.receive((0..<Int.random(in: 0...60, using: &dice)).map { _ in UInt8.random(in: 0...255, using: &dice) }, at: b.now)
            b.client.tick(b.now)
        }
        XCTAssertNil(b.client.telemetry.lastHeartbeat)
        // Right frame, random content: every message with every value must be survived.
        b.heartbeat()
        for id in [30, 32, 74, 111, 77, 22, 253, 1, 147, 173, 245, 33, 24, 193, 242, 241, 162, 36, 148, 251] as [UInt32] {
            for _ in 0..<200 {
                let payload = (0..<Int.random(in: 1...60, using: &dice)).map { _ in UInt8.random(in: 0...255, using: &dice) }
                b.now += 0.001
                b.client.receive(MAVFrame(sequence: 0, system: 1, component: 1, message: id, payload: payload), at: b.now)
            }
        }
        if let s = b.client.telemetry.state { XCTAssert(s.position.isFinite && s.velocity.isFinite && s.roll.isFinite) }
    }
}
