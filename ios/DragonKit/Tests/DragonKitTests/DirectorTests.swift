import DragonSim
import XCTest
@testable import DragonKit

/// Whole flights in the synthetic world: real core (coming back, holding and plans imitated), simple drone, noisy camera.
final class DirectorTests: XCTestCase {
    /// A flight, with the core that the test can play with.
    private struct Rig {
        let f: SimFlight, core: StandInCore

        var d: Director { f.director }
        var drone: SimDrone { f.drone }
        var state: FlightState { d.state }
        var said: [String] { f.crew.said }
        func says(_ text: String) -> Bool { said.contains { $0.contains(text) } }
        func asked(_ what: String) -> Bool { drone.requests.contains { $0.what == what } }
        var distance: Double { (drone.motion.position - f.phone.people[0].position).horizontal }
        var height: Double { -drone.motion.position.z }

        func run(_ seconds: Double) { f.run(seconds) }
        func run(until seconds: Double, _ done: @escaping () -> Bool) -> Bool { f.run(until: seconds, done) }
        func say(_ intent: Intent) { d.command(intent, .voice) }
    }

    /// Person: stands still, then walks east with `speed` from second 40 on.
    private func rig(_ drone: Drone = .small, walks speed: Double = 0, ring: Bool = false, scanner: Bool = true,
                     _ change: (inout FlightSettings) -> Void = { _ in }) throws -> Rig {
        var settings = FlightSettings(drone)
        (settings.startDelay, settings.firstFlights) = (3, false)
        change(&settings)
        let core = try XCTUnwrap(StandInCore(settings))
        let person = SimPerson(Vec3(drone == .small ? 5 : 11, 0, 0), [.init(0, speed: 0, heading: 180), .init(40, speed: speed, heading: 90)])
        let f = try XCTUnwrap(SimFlight(settings, people: [person], ring: ring, scanner: scanner, core: core))
        f.eachStep = { [weak f] in core.seesDrone(f?.drone.telemetry.state) }
        return Rig(f: f, core: core)
    }

    private func flying(_ drone: Drone = .small, walks speed: Double = 0, ring: Bool = false, mission: Mission = .shot(ShotRequest(.follow)),
                        file: StaticString = #filePath, line: UInt = #line, _ change: (inout FlightSettings) -> Void = { _ in }) throws -> Rig {
        let r = try rig(drone, walks: speed, ring: ring, change)
        XCTAssert(r.f.takeOff(mission), "\(r.state) \(r.said)", file: file, line: line)
        r.run(3)
        return r
    }

    private func assertLands(_ r: Rig, within seconds: Double = 90, file: StaticString = #filePath, line: UInt = #line) {
        XCTAssert(r.run(until: seconds) { r.state == .landed }, "\(r.state) \(r.said.suffix(4))", file: file, line: line)
        XCTAssert(!r.drone.armed && !r.f.crew.filming, file: file, line: line)
    }

    // -------------------------------------------------------------------------------------- normal flights

    func testTakeOffFollowAndLand() throws {
        for drone in Drone.allCases {
            let r = try rig(drone, walks: 1.4) { $0.useAllRoom() }
            var states: [String] = []
            r.f.eachStep = { [f = r.f, core = r.core] in
                core.seesDrone(f.drone.telemetry.state)
                if states.last != f.director.state.name { states.append(f.director.state.name) }
            }
            XCTAssert(r.f.takeOff())
            XCTAssert(r.f.crew.filming)
            // Measured while the person walks, and before Dragon-S comes to the edge of its area.
            XCTAssert(r.run(until: 60) { r.f.time > 50 })
            r.f.phone.resetScore()
            r.run(20)
            XCTAssertLessThan(r.drone.motion.position.horizontal, 48)
            let s = r.f.phone.score
            XCTAssertLessThan(SimScore.percentile(s.framing, 0.95), 3, "\(drone)")
            // The core keeps Dragon-S a little farther out while it closes in at walking speed.
            XCTAssertLessThan(SimScore.percentile(s.distance.map(abs), 0.95), drone == .small ? 1.8 : 2.5, "\(drone)")
            XCTAssertEqual(s.outside + s.cut, 0)
            XCTAssertGreaterThan(s.nearest, r.d.limits.minDistance)
            XCTAssertLessThan(r.d.wind.wind.mean, 0.5, "\(drone)")
            assertClose(r.d.gauge.resistance, r.d.gauge.pack.resistance + 0.005, 0.003)
            r.say(.land)
            XCTAssertEqual(r.state, .landing)
            assertLands(r)
            // Every flight needs a full pack.
            r.run(7)
            if drone == .small { XCTAssertEqual(r.d.gates.filter(\.stopsFlight).map(\.id), [.battery]) }
            r.drone.charge = 0.95
            r.run(1)
            XCTAssertEqual(states, ["checking", "preflight", "ready", "starting", "arming", "takingOff", "shot", "landing", "landed", "checking", "preflight", "ready"])
        }
    }

    func testComeBackAndLand() throws {
        for land in [true, false] {
            let r = try flying { $0.landAfterReturn = land }
            r.say(.shot(ShotRequest(.follow, distance: 10, height: 6)))
            r.run(15)
            XCTAssertGreaterThan(r.distance, 8)
            r.say(.comeBack(land: nil))
            XCTAssertEqual(r.state, .flying(.returning))
            if land {
                XCTAssert(r.run(until: 30) { r.state == .landing })
                XCTAssert(r.says("I am back. Landing."))
                assertLands(r)
                XCTAssertGreaterThan(r.distance, r.d.limits.minDistance)
            } else {
                r.run(30)
                XCTAssertEqual(r.state, .flying(.returning))
                XCTAssert(r.says("I am back."))
                assertClose(r.distance, r.d.limits.returnDistance, 1.2)
                r.say(.shot(ShotRequest(.lead)))
                XCTAssertEqual(r.state, .flying(.shot))
            }
        }
    }

    func testStopHoldsWhateverTheCoreDoes() throws {
        for disobedient in [false, true] {
            let r = try flying(walks: 1.4) { $0.useAllRoom() }
            r.run(35)
            XCTAssertGreaterThan(r.drone.motion.velocity.horizontal, 0.8)
            r.core.ignoresTasks = disobedient
            r.say(.stop)
            XCTAssertEqual(r.state, .flying(.hold))
            r.run(3)
            let there = r.drone.motion.position
            r.run(5)
            XCTAssertLessThan((r.drone.motion.position - there).length, 0.3)
            r.core.ignoresTasks = false
            r.say(.carryOn)
            XCTAssertEqual(r.state, .flying(.shot))
            r.run(8)
            XCTAssertGreaterThan(r.drone.motion.velocity.horizontal, 0.8)
        }
    }

    func testStationCommands() throws {
        let r = try flying()
        r.say(.station(distance: 8, height: 4))
        XCTAssert(r.says("8 metres away, 4 metres high."))
        r.run(15)
        assertClose(r.distance, 8, 0.8)
        assertClose(r.height, 4, 0.7)
        r.say(.adjust(.closer, 2))
        r.run(10)
        assertClose(r.distance, 6, 0.8)
        r.say(.adjust(.higher, nil))
        r.run(8)
        assertClose(r.height, 5, 0.7)
        r.say(.adjust(.closer, 50))
        r.run(15)
        XCTAssertGreaterThan(r.distance, r.d.limits.minDistance)
        r.say(.adjust(.closer, nil))
        XCTAssertEqual(r.said.last, "I may not come closer.")
        // Pace means something only on a circle.
        r.say(.faster)
        XCTAssertEqual(r.said.last, "I can do that only while I circle you.")
        r.say(.shot(ShotRequest(.orbitRight)))
        r.say(.faster)
        assertClose(r.d.shot.pace, 1.25)
    }

    func testMovesAnnounceTheirEnd() throws {
        let r = try flying()
        r.say(.shot(ShotRequest(.dronie)))
        r.run(14)
        XCTAssert(r.says("Dronie done."))
        XCTAssertGreaterThan(r.distance, 9)
        XCTAssertEqual(r.state, .flying(.shot))
    }

    func testPlan() throws {
        let plan = FlightPlan(name: "Test", steps: [
            PlanStep(.shot(ShotRequest(.lead)), seconds: 8, recording: .video),
            PlanStep(.shot(ShotRequest(.orbitLeft)), seconds: 10, recording: .photos),
            PlanStep(.wait, seconds: 4, recording: .nothing),
            PlanStep(.comeBack),
        ])
        let r = try flying(mission: .plan(plan))
        XCTAssertEqual(r.state, .flying(.plan))
        XCTAssert(r.f.crew.filming)
        r.run(8)
        XCTAssert(r.says("Orbit left.") && !r.f.crew.filming)
        // An interruption, and back again.
        r.say(.stop)
        r.run(4)
        let photos = r.f.crew.photos
        r.say(.carryOn)
        XCTAssertEqual(r.state, .flying(.plan))
        r.run(7)
        XCTAssertGreaterThan(r.f.crew.photos, photos + 1)
        r.say(.next)
        r.run(0.2)
        XCTAssertEqual(r.d.planStep, 2)
        XCTAssert(r.run(until: 60) { r.state == .landing })
        XCTAssert(r.says("I am back. Landing."))
        assertLands(r)
    }

    func testPlanThatCannotBeFlown() throws {
        let plan = FlightPlan(name: "Too long", steps: [PlanStep(.shot(ShotRequest(.follow)), seconds: 590)])
        let r = try rig()
        r.d.choose(.plan(plan))
        XCTAssert(r.run(until: 10) { r.state == .ready || r.state == .preflight })
        r.run(3)
        r.d.begin()
        XCTAssert(!r.state.isInAir && r.state != .starting, "\(r.state)")
        // In the air a refused plan ends in a hold.
        let q = try flying()
        q.core.refusesPlans = true
        q.say(.showTime)
        XCTAssertEqual(q.state, .flying(.hold))
    }

    func testPanorama() throws {
        let r = try flying()
        let heading = r.drone.motion.yaw
        r.say(.panorama)
        XCTAssertEqual(r.state, .flying(.panorama))
        XCTAssert(r.run(until: 60) { r.says("Panorama done.") })
        XCTAssertEqual(r.f.crew.photos, 4)
        assertClose(wrapPi(r.drone.motion.yaw - heading), 0, radians(4))
        XCTAssertEqual(r.state, .flying(.shot))
        r.run(10)
        XCTAssertEqual(r.state, .flying(.shot))
        XCTAssertEqual(r.d.subject.status, .tracking)
    }

    // --------------------------------------------------------------------------------------------- start

    func testVoiceTakeOffAsksBack() throws {
        let r = try rig()
        r.say(.takeOff)
        XCTAssertNotEqual(r.state, .starting)
        XCTAssert(r.run(until: 10) { r.state == .ready })
        r.say(.yes)
        XCTAssertEqual(r.state, .ready)
        r.say(.takeOff)
        XCTAssertEqual(r.state, .ready)
        r.run(11)
        r.say(.yes)
        XCTAssertEqual(r.state, .ready, "the question was too long ago")
        r.say(.takeOff)
        r.say(.no)
        r.say(.yes)
        XCTAssertEqual(r.state, .ready)
        r.say(.takeOff)
        r.say(.yes)
        XCTAssertEqual(r.state, .starting)
        r.say(.stop)
        XCTAssertEqual(r.state, .preflight)
        r.run(6)
        XCTAssert(!r.asked("arm"))
    }

    func testRaisedArmsStart() throws {
        let r = try rig()
        XCTAssert(r.run(until: 10) { r.state == .ready })
        r.d.gesture(.armsOut)
        XCTAssertEqual(r.state, .ready)
        r.d.gesture(.bothArmsUp)
        XCTAssertEqual(r.state, .starting)
        XCTAssert(r.run(until: 60) { r.state.isSteering })
        r.d.gesture(.oneArmUp)
        XCTAssertEqual(r.f.crew.photos, 0)
        r.run(3.2)
        XCTAssertEqual(r.f.crew.photos, 1)
        r.d.gesture(.armsOut)
        XCTAssertEqual(r.state, .flying(.hold))
        r.d.gesture(.bothArmsUp)
        XCTAssertEqual(r.state, .flying(.returning))
        r.d.gesture(.armsCrossed)
        XCTAssertEqual(r.state, .landing)
        assertLands(r)
    }

    func testNobodyThere() throws {
        let r = try rig()
        r.f.phone.people[0].position = Vec3(-20, 0, 0)
        XCTAssert(r.run(until: 10) { r.state == .ready })
        r.d.begin()
        r.run(20)
        XCTAssertEqual(r.state, .starting)
        XCTAssert(r.says("I do not see you."))
        r.run(50)
        XCTAssertEqual(r.state, .ready)
        XCTAssert(!r.asked("arm"))
    }

    func testTooCloseToStart() throws {
        let r = try rig()
        r.f.phone.people[0].position = Vec3(2.6, 0, 0)
        XCTAssert(r.run(until: 10) { r.state == .ready })
        r.d.begin()
        r.run(8)
        XCTAssertEqual(r.state, .starting)
        XCTAssert(r.says("Step back"), "\(r.said)")
        r.f.phone.people[0].legs = [.init(0, speed: 1, heading: 0)]
        r.run(3)
        r.f.phone.people[0].legs = [.init(0, speed: 0, heading: 0)]
        XCTAssert(r.run(until: 20) { r.state == .takingOff })
    }

    func testRefusals() throws {
        // The reason comes from the flight controller.
        var r = try rig()
        XCTAssert(r.run(until: 10) { r.state == .ready })
        r.drone.refuses = ["arm"]
        r.d.begin()
        XCTAssert(r.run(until: 10) { r.says("I cannot start.") })
        XCTAssert(r.state == .preflight || r.state == .ready)
        // It arms, but does not take off: motors off again.
        r = try rig()
        XCTAssert(r.run(until: 10) { r.state == .ready })
        r.drone.refuses = ["takeOff"]
        r.d.begin()
        XCTAssert(r.run(until: 15) { r.says("refused to take off") })
        r.run(1)
        XCTAssert(!r.drone.armed)
        // No answer at all.
        r = try rig()
        XCTAssert(r.run(until: 10) { r.state == .ready })
        r.d.begin()
        XCTAssert(r.run(until: 10) { r.state == .arming })
        r.drone.isMute = true
        XCTAssert(r.run(until: 20) { r.state != .arming })
        XCTAssert(!r.state.isInAir)
    }

    func testLandDuringTakeOff() throws {
        for intent in [Intent.land, .stop] {
            let r = try rig()
            XCTAssert(r.run(until: 10) { r.state == .ready })
            r.d.begin()
            XCTAssert(r.run(until: 20) { r.state == .takingOff })
            r.run(1)
            r.say(intent)
            XCTAssertEqual(r.state, .landing)
            assertLands(r)
        }
    }

    // ----------------------------------------------------------------------------------- the battery pack

    func testColdPackLandsAtOnce() throws {
        for (drone, battery) in [(Drone.small, BatteryType.liion), (.small, .lipo), (.large, .liion), (.large, .lipo)] {
            let r = try rig(drone) { $0.battery = battery }
            r.drone.resistance *= 1.7
            XCTAssert(r.run(until: 10) { r.state == .ready })
            r.d.begin()
            XCTAssert(r.run(until: 30) { r.state == .landing }, "\(drone) \(battery) \(r.state)")
            XCTAssert(r.says("cold or worn"))
            XCTAssertEqual(r.d.landingCause, .pack)
            r.say(.stop)
            XCTAssertEqual(r.state, .landing, "nothing to discuss")
            assertLands(r)
        }
    }

    func testWeakPackHalvesTheWind() throws {
        let r = try rig()
        r.drone.resistance *= 1.4
        XCTAssert(r.f.takeOff())
        XCTAssert(r.says("only half the usual wind"))
        r.run(15)
        XCTAssertEqual(r.state, .flying(.shot))
        r.drone.wind = Vec3(0, 5, 0)
        XCTAssert(r.run(until: 25) { r.state == .flying(.returning) || r.state == .landing }, "\(r.d.wind)")
        XCTAssertEqual(r.d.landingCause == .wind || r.d.returning?.cause == .wind, true)
        assertLands(r)
    }

    // ----------------------------------------------------------------------------------------- failsafes

    /// Something happens, the drone comes back to the person and lands there.
    private func assertComesBack(_ cause: Cause, within seconds: Double, _ r: Rig, file: StaticString = #filePath, line: UInt = #line,
                                 _ happens: (Rig) -> Void) {
        let before = r.said.count
        happens(r)
        XCTAssert(r.run(until: seconds) { r.state != .flying(.shot) && r.state != .flying(.plan) }, "nothing happened: \(r.state)", file: file, line: line)
        XCTAssert(r.d.returning?.cause == cause || r.d.landingCause == cause, "\(r.state) \(r.said.suffix(3))", file: file, line: line)
        XCTAssert(r.said.count > before, "it says why", file: file, line: line)
        assertLands(r, file: file, line: line)
    }

    func testWind() throws {
        for (drone, battery, steady, gust) in [(Drone.small, BatteryType.liion, 9.5, 14.0), (.large, .liion, 13.5, 19.5), (.large, .lipo, 17, 23)] {
            assertComesBack(.wind, within: 25, try flying(drone) { $0.battery = battery }) { $0.drone.wind = Vec3(0, steady, 0) }
            // One gust of two seconds.
            let r = try flying(drone) { $0.battery = battery }
            r.run(8)
            r.drone.wind = Vec3(0, gust, 0)
            r.run(2.5)
            r.drone.wind = .zero
            r.run(1)
            XCTAssertEqual(r.d.returning?.cause, .wind, "\(drone) \(battery) \(r.d.wind.air)")
            assertLands(r)
        }
        // Below the rating it goes on filming.
        let calm = try flying()
        calm.drone.wind = Vec3(0, 6, 0)
        calm.run(40)
        XCTAssertEqual(calm.state, .flying(.shot))
        assertClose(calm.d.wind.wind.mean, 6, 1)
        assertClose(wrapPi(calm.d.wind.direction - radians(-90)), 0, radians(15))
        // Sessions that measure the filming in more wind.
        let brave = try flying()
        brave.d.heedsWindRating = false
        brave.drone.wind = Vec3(0, 10, 0)
        brave.run(30)
        XCTAssertEqual(brave.state, .flying(.shot))
    }

    func testLowBattery() throws {
        let r = try flying()
        assertComesBack(.battery, within: 15, r) { $0.drone.charge = $0.d.gauge.lowMAh / $0.d.gauge.capacity + 0.08 }
        XCTAssertGreaterThan(r.drone.charge * r.d.gauge.capacity, r.d.gauge.lowMAh, "before the flight controller's own limit")
    }

    /// The person walks a spiral. Before the battery is low, the flight controller alone would need too long for this way back.
    func testLongWayBack() throws {
        func fly(_ profile: ReturnProfile, _ legs: (Double) -> [SimPerson.Leg]) throws -> Rig {
            let r = try flying {
                $0.use(profile)
                ($0.battery, $0.obstacles) = (.lipo, .open)
            }
            r.f.phone.people[0].legs = legs(r.f.time)
            XCTAssert(r.run(until: 400) { r.state != .flying(.shot) }, "\(r.state)")
            return r
        }
        func spiral(_ now: Double) -> [SimPerson.Leg] { SimPerson.spiral(from: now, speed: 3, step: 8, legs: 16) }

        let long = try fly(.retrace, spiral)
        XCTAssertEqual(long.d.returning?.cause, .path, "\(long.said.suffix(3))")
        XCTAssert(long.says("The way back along my path is getting long for this battery. I am coming back to land."))
        XCTAssertGreaterThan(try XCTUnwrap(long.d.gauge.secondsToLow), 45, "the battery alone would have allowed more")
        long.say(.stop)
        XCTAssertEqual(long.state, .flying(.hold))
        XCTAssert(long.run(until: 15) { long.state == .flying(.returning) }, "the reason has not gone away")
        assertLands(long)
        // Up and down the same path, or with a return point that follows the person, only the battery counts.
        let short = try fly(.retrace) { now in (0..<40).map { .init(now + 10 * Double($0), speed: 3, heading: $0 % 2 == 0 ? 90 : 270) } }
        XCTAssertEqual(short.d.returning?.cause, .battery, "\(short.said.suffix(3))")
        let open = try fly(.open, spiral)
        XCTAssertEqual(open.d.returning?.cause, .battery, "\(open.said.suffix(3))")
    }

    func testPhoneFailsafes() throws {
        assertComesBack(.phone, within: 1, try flying()) { $0.d.phone(PhoneStatus(battery: 0.14)) }
        assertComesBack(.phone, within: 1, try flying()) { $0.d.phone(PhoneStatus(heat: .hot)) }
        assertComesBack(.phone, within: 8, try flying()) { $0.d.phone(PhoneStatus(vibration: 14)) }
        for status in [PhoneStatus(battery: 0.04), PhoneStatus(heat: .critical)] {
            let r = try flying()
            r.d.phone(status)
            r.run(0.2)
            XCTAssertEqual(r.state, .landing)
            assertLands(r)
        }
        let r = try flying()
        r.d.phone(PhoneStatus(freeBytes: 100_000_000))
        r.run(1)
        XCTAssert(!r.f.crew.filming && r.state == .flying(.shot))
        // Too hot to film, but it still can bring the drone back.
        let hot = try flying()
        hot.d.phone(PhoneStatus(heat: .hot))
        hot.run(0.2)
        XCTAssert(!hot.f.crew.filming)
    }

    func testObstacleSensors() throws {
        // P5: silent for half a second: stop. For longer: the flight controller retraces the way, which is known to be free.
        let blind = try flying(walks: 1.4)
        blind.run(35)
        XCTAssertGreaterThan(blind.drone.motion.velocity.horizontal, 0.8)
        blind.f.board.scannerWorks = false
        blind.run(0.9)
        XCTAssertEqual(blind.state, .flying(.shot))
        XCTAssertEqual(blind.drone.lastVelocity?.velocity, .zero)
        blind.f.board.scannerWorks = true
        blind.run(3)
        XCTAssertGreaterThan(blind.drone.motion.velocity.horizontal, 0.8)
        blind.f.board.scannerWorks = false
        blind.run(2.7)
        XCTAssertEqual(blind.state, .flying(.autopilot))
        XCTAssert(blind.says("The scanner is silent. I cannot see to my sides or behind.") && blind.asked("smartReturn"))
        assertLands(blind)
        // The ring, an option, is not needed for the way back.
        let ring = try flying(ring: true)
        assertComesBack(.sensors, within: 5, ring) { $0.f.board.ringWorks = false }
        assertComesBack(.sensors, within: 5, try flying()) { $0.d.sensorHealth(SensorHealth(fault: "Obstacle sensor 3 is not working.")) }
        // In open field, too, it stops at once: the flight controller's own stop before a wall has gone blind as well. Then it comes home
        // on the owner's word.
        let open = try flying(walks: 1.4) { $0.obstacles = .open }
        open.run(35)
        XCTAssertGreaterThan(open.drone.motion.velocity.horizontal, 0.8)
        open.f.board.scannerWorks = false
        open.run(0.9)
        XCTAssertEqual(open.state, .flying(.shot))
        XCTAssertEqual(open.drone.lastVelocity?.velocity, .zero)
        assertComesBack(.sensors, within: 2, open) { _ in }
        XCTAssert(open.says("The scanner is silent. I am coming back to land."))
        // A drone that never had one may fly there.
        let without = try rig(walks: 1.4, ring: true, scanner: false) { $0.obstacles = .open }
        XCTAssert(without.f.takeOff(), "\(without.said)")
        without.run(38)
        XCTAssertEqual(without.state, .flying(.shot))
        XCTAssertGreaterThan(without.drone.motion.velocity.horizontal, 0.8)
        // On the ground the sensors see the owner's hands: the core hears nothing of that, but knows in the air what to expect.
        let r = try rig()
        XCTAssert(r.run(until: 10) { r.state == .ready })
        r.run(3)
        XCTAssertEqual(r.core.reports, [:])
        XCTAssert(r.f.takeOff())
        XCTAssertGreaterThan(r.core.reports[.scan] ?? 0, 10)
        XCTAssertNil(r.core.reports[.ring])
    }

    /// The ring without the scanner: by day it sees too little for careful mode, so the app does not offer that.
    func testWithoutScanner() throws {
        let r = try rig(ring: true, scanner: false)
        r.run(12)
        XCTAssertEqual(r.state, .preflight)
        let g = try XCTUnwrap(r.d.gates.first { $0.id == .sensors })
        XCTAssert(g.state == .blocked && g.text.contains("cannot see to its sides or behind") && g.text.contains("Open field"), g.text)
        let open = try rig(ring: true, scanner: false) { $0.obstacles = .open }
        XCTAssert(open.f.takeOff(), "\(open.said)")
        let bare = try rig(scanner: false) { $0.obstacles = .open }
        bare.run(12)
        XCTAssertEqual(bare.d.gates.first { $0.id == .sensors }?.state, .blocked, "P13: not without any sensor")
    }

    func testSunComesOut() throws {
        let r = try rig()
        var p = PhoneStatus()
        p.light = 5_000
        r.d.phone(p)
        XCTAssert(r.f.takeOff())
        let dim = r.core.limits.scanRange
        r.d.phone(PhoneStatus())
        XCTAssertLessThan(r.core.limits.scanRange, dim)
        XCTAssertEqual(r.state, .flying(.shot))
    }

    func testPersonIsTooFast() throws {
        let slow = try flying(walks: 3) { $0.useAllRoom() }
        slow.core.sightLimit = 1.3
        XCTAssert(slow.run(until: 60) { slow.says("I am limited by what I can see.") }, "\(slow.said)")
        let open = try flying(walks: 5) {
            $0.obstacles = .open
            $0.useAllRoom()
        }
        XCTAssert(open.run(until: 60) { open.says("You are faster than I can follow.") }, "\(open.said)")
    }

    func testCradleIsStuck() throws {
        // On the ground: no flight.
        let r = try rig()
        r.f.phone.cradleWorks = false
        r.run(12)
        XCTAssertEqual(r.state, .preflight)
        XCTAssertEqual(r.d.gates.first { $0.id == .camera }?.state, .blocked)
        r.f.phone.cradleWorks = true
        XCTAssert(r.run(until: 15) { r.state == .ready })
        // In the air it shows as soon as the camera has to look somewhere else.
        assertComesBack(.cradle, within: 40, try flying(walks: 1.4)) {
            $0.f.phone.cradleWorks = false
            $0.say(.station(distance: nil, height: 7))
        }
        assertComesBack(.cradle, within: 6, try flying()) { $0.d.sensorHealth(SensorHealth(cradleOverload: true)) }
    }

    func testPositionLost() throws {
        let r = try flying()
        r.drone.positionSource = .none
        r.run(4)
        XCTAssertEqual(r.state, .landing)
        XCTAssertEqual(r.d.landingCause, .position)
        assertLands(r)
    }

    func testCameraStops() throws {
        let r = try flying(walks: 1.4)
        r.run(30)
        r.f.phone.works = false
        r.run(4)
        XCTAssertEqual(r.state, .flying(.autopilot))
        XCTAssert(r.asked("smartReturn"))
        assertLands(r)
        XCTAssertLessThan(r.drone.landedAt?.horizontal ?? 99, 1.5, "where it started")
    }

    func testFlightControllerFallsSilent() throws {
        let r = try flying(walks: 1.4)
        r.run(20)
        r.drone.isMute = true
        r.run(5.5)
        XCTAssertEqual(r.state, .flying(.autopilot))
        XCTAssert(!r.d.sendsHeartbeats)
        r.run(8)
        XCTAssertNotEqual(r.drone.mode, .guided, "it returns by itself")
        XCTAssert(!r.d.sendsHeartbeats)
        r.drone.isMute = false
        assertLands(r)
        XCTAssert(r.d.sendsHeartbeats)
    }

    func testShakyLink() throws {
        let r = try flying()
        for _ in 0..<3 {
            r.drone.isMute = true
            r.run(1.6)
            r.drone.isMute = false
            r.run(4)
        }
        XCTAssertEqual(r.d.returning?.cause ?? r.d.landingCause, .link, "\(r.state) \(r.said)")
        assertLands(r)
    }

    func testBluetoothIsGone() throws {
        // Back within the three seconds of the flight controller's patience: hold.
        var r = try flying(walks: 1.4)
        r.f.link = false
        XCTAssertEqual(r.state, .flying(.autopilot))
        r.run(1.5)
        r.f.link = true
        r.run(3)
        XCTAssertEqual(r.state, .flying(.hold))
        r.say(.carryOn)
        r.run(10)
        XCTAssertEqual(r.state, .flying(.shot))
        assertClose(r.distance, 5, 1.5, "positions still count from the take-off point")
        // Longer: it returns by itself, and goes on with that when the link is there again.
        r = try flying(walks: 1.4)
        r.run(20)
        r.f.link = false
        r.run(5)
        XCTAssertEqual(r.drone.mode, .smartReturn)
        r.f.link = true
        r.run(3)
        XCTAssertEqual(r.state, .flying(.autopilot))
        assertLands(r)
    }

    /// P2: after a change of mode that the app has not asked for, it may only stop the drone or land it, until the owner says
    /// something else. And it takes the command only from a standstill.
    func testOnlyTheOwnerGivesTheCommandBack() throws {
        let r = try flying(walks: 1.4)
        r.run(45)
        r.drone.failsafe(.returnToLaunch)
        r.run(1)
        XCTAssertEqual(r.state, .flying(.autopilot))
        XCTAssert(r.says("The flight controller has taken over and is flying back by itself."))
        let before = r.drone.requests.count
        for intent in [Intent.shot(ShotRequest(.follow)), .comeBack(land: nil), .carryOn, .panorama] { r.say(intent) }
        r.d.gesture(.bothArmsUp)
        r.run(2)
        XCTAssertEqual(r.drone.requests.count, before, "it goes on returning")
        XCTAssertEqual(r.drone.mode, .returnToLaunch)
        XCTAssert(r.says("Stop it first, then tell me what to do."))
        // It stops, but nobody flies it yet.
        r.say(.stop)
        r.run(5)
        XCTAssertEqual(r.drone.mode, .brake)
        XCTAssertEqual(r.state, .flying(.autopilot))
        XCTAssertLessThan(r.drone.motion.velocity.length, 0.1)
        r.say(.shot(ShotRequest(.follow)))
        r.run(1)
        XCTAssertEqual(r.state, .flying(.shot))
        XCTAssertEqual(r.drone.mode, .guided)
        // Gestures alone can do the same, and land.
        r.drone.failsafe(.smartReturn)
        r.run(1.5)
        r.d.gesture(.armsOut)
        r.run(1)
        XCTAssertEqual(r.drone.mode, .brake)
        r.d.gesture(.armsCrossed)
        assertLands(r)
    }

    /// Somebody stops it from outside, for example from a laptop, and nobody says anything: it lands in the end.
    func testStoppedFromOutside() throws {
        for profile in ReturnProfile.allCases {
            let r = try flying { $0.use(profile) }
            r.drone.failsafe(.brake)
            r.run(57)
            XCTAssertEqual(r.state, .flying(.autopilot), "\(r.said)")
            XCTAssertEqual(r.drone.mode, .brake)
            XCTAssertEqual(r.drone.requests.filter { $0.what == "guided" }.count, 1, "it does not take over")
            XCTAssert(r.says("I hover and wait."))
            XCTAssertEqual(r.says("seconds I land here."), profile == .land)
            // Back to where it has been, not down on whatever is below. On a walk among obstacles there is no such way.
            let mode: FlightMode = profile == .open ? .returnToLaunch : profile == .land ? .land : .smartReturn
            XCTAssert(r.run(until: 10) { r.drone.mode == mode }, "\(r.drone.mode)")
            r.run(3)
            XCTAssertEqual(r.said.filter { $0.contains("Nobody tells me") }.count, 1)
            assertLands(r)
            XCTAssertEqual(r.asked("land"), profile == .land)
            XCTAssertEqual(r.asked("smartReturn"), profile == .retrace)
        }
        // The flight controller looks after a low battery by itself.
        let low = try flying()
        low.drone.charge = 0.27
        low.drone.failsafe(.brake)
        let before = low.drone.requests.count
        low.run(90)
        XCTAssertEqual(low.drone.mode, .brake)
        XCTAssertEqual(low.drone.requests.dropFirst(before).map(\.what), [])
        XCTAssert(low.says("the battery is low"))
        low.drone.failsafe(.land)
        assertLands(low)
    }

    func testAppCrash() throws {
        let r = try flying(walks: 1.4)
        r.run(30)
        r.f.appRuns = false
        r.run(60)
        XCTAssert(!r.drone.armed)
        XCTAssertLessThan(r.drone.landedAt?.horizontal ?? 99, 1.5)
    }

    func testAppStartsAgainInTheAir() throws {
        // Within the three seconds: it finds the drone waiting, and holds. Nobody says anything: it goes home.
        var r = try flying(walks: 1.4)
        r.run(10)
        r.f.appRuns = false
        r.run(1)
        r.f.restartApp()
        r.run(2)
        XCTAssertEqual(r.state, .flying(.hold))
        r.run(62)
        XCTAssertEqual(r.state, .flying(.autopilot))
        assertLands(r)
        // The camera takes its time after such a start, or does not start at all.
        for starts in [true, false] {
            r = try flying(walks: 1.4)
            r.f.appRuns = false
            r.run(1)
            r.f.phone.works = false
            r.f.restartApp()
            r.run(6)
            XCTAssertEqual(r.state, .flying(.hold))
            r.f.phone.works = starts
            r.run(6)
            XCTAssertEqual(r.state, .flying(starts ? .hold : .autopilot))
        }
        // Later: the flight controller is on its way home, and stays in command until told otherwise.
        r = try flying(walks: 1.4)
        r.run(35)
        r.f.appRuns = false
        r.run(4)
        r.f.restartApp()
        r.run(3)
        XCTAssertEqual(r.state, .flying(.autopilot))
        XCTAssert(r.says("The flight controller is flying back by itself."))
        assertLands(r)
    }

    func testMotorsStopInTheAir() throws {
        let r = try flying()
        r.drone.stopMotors()
        r.run(1)
        guard case .fault = r.state else { return XCTFail("\(r.state)") }
        XCTAssert(r.says("The motors have stopped in the air."))
    }

    func testFlightControllerRefusesModes() throws {
        // No smart return: the plain one.
        var r = try flying()
        r.drone.refuses = ["smartReturn"]
        r.f.phone.works = false
        r.run(4)
        XCTAssertEqual(r.drone.mode, .returnToLaunch)
        assertLands(r)
        // Nothing at all: silence makes it return by itself.
        r = try flying()
        r.drone.refuses = ["smartReturn", "returnToLaunch", "land"]
        r.say(.land)
        r.run(5)
        XCTAssert(!r.d.sendsHeartbeats)
        XCTAssertNotEqual(r.drone.mode, .guided)
        assertLands(r)
    }

    // -------------------------------------------------------------------------------------- the stop switch

    /// P13: no start before the drone hears the stop switch, and the owner has tried it.
    func testStartNeedsTheStopSwitch() throws {
        let r = try rig { $0.startDelay = 10 }
        r.f.triesStopSwitch = false
        r.run(12)
        XCTAssertEqual(r.state, .preflight)
        XCTAssertEqual(r.d.gates.filter(\.stopsFlight).map(\.id), [.stopSwitch])
        r.drone.stopRadio.landNow = true
        r.run(1)
        XCTAssert(r.says("I see “land now”. Put the switch back."))
        XCTAssertEqual(r.state, .preflight)
        r.drone.stopRadio.landNow = false
        XCTAssert(r.run(until: 0.5) { r.state == .ready })
        XCTAssert(r.says("Good. The stop switch works."))
        XCTAssertEqual(r.d.gates.first { $0.id == .stopSwitch }?.state, .good)

        // Whatever happens to it later keeps the drone on the ground, also in the last seconds of the countdown.
        let faults: [(String, (inout SimDrone.StopRadio) -> Void)] = [
            ("does not hear", { $0.isOn = false }), ("I see “land now”", { $0.landNow = true }), ("I see “motors off”", { $0.motorsOff = true }),
            ("not its two switches", { $0.isSetUp = false }), ("without its stop switch", { $0.isFitted = false }),
        ]
        for (text, breaks) in faults {
            breaks(&r.drone.stopRadio)
            XCTAssert(r.run(until: 6) { r.state == .preflight }, text)
            XCTAssert(r.said.last?.contains(text) ?? false, "\(text): \(r.said.suffix(2))")
            r.drone.stopRadio = .init()
            XCTAssert(r.run(until: 6) { r.state == .ready }, text)
            r.d.begin()
            breaks(&r.drone.stopRadio)
            XCTAssert(r.run(until: 6) { r.state == .preflight || r.drone.armed }, text)
            XCTAssert(!r.drone.armed && !r.asked("arm"), text)
            r.drone.stopRadio = .init()
            XCTAssert(r.run(until: 6) { r.state == .ready }, text)
        }

        // A new battery, and the switch has to be tried again.
        r.f.link = false
        r.run(1)
        r.f.link = true
        r.run(6)
        XCTAssertEqual(r.d.gates.first { $0.id == .stopSwitch }?.state, .blocked)
    }

    /// Used while the motors start: whatever is on its way is not repeated, and the drone does not lift off.
    func testStopSwitchDuringTheStart() throws {
        for moment in ["guided", "homeHere", "arm", "takeOff"] {
            let r = try rig()
            XCTAssert(r.run(until: 20) { r.state == .ready })
            r.d.begin()
            XCTAssert(r.run(until: 20) { r.asked(moment) })
            XCTAssertEqual(r.state, .arming)
            r.drone.stopRadio.landNow = true
            r.run(1)
            r.drone.stopRadio.landNow = false
            r.run(20)
            XCTAssert(r.says("used the stop switch") || r.says("refused to take off"), "\(moment): \(r.said)")
            XCTAssert(!r.drone.armed && !r.state.isInAir && r.height < 0.3, "\(moment): \(r.state)")
            XCTAssertNil(r.drone.lastVelocity)
        }
    }

    /// P14: whatever the app was doing, once somebody has used the stop switch it sends no velocity, no mode and no return until the
    /// motors are off, also when the switch goes back.
    func testNothingIsSentAfterTheStopSwitch() throws {
        typealias Moment = (name: String, start: () throws -> Rig)
        let moments: [Moment] = [
            ("take-off", { [self] in
                let r = try rig()
                XCTAssert(r.run(until: 20) { r.state == .ready })
                r.d.begin()
                XCTAssert(r.run(until: 20) { r.height > 1 })
                return r
            }),
            ("shot", { [self] in try flying(walks: 1.4) }),
            ("plan", { [self] in try flying(mission: .plan(.showTime(.small))) }),
            ("hold", { [self] in
                let r = try flying()
                r.say(.stop)
                return r
            }),
            ("coming back", { [self] in
                let r = try flying { $0.landAfterReturn = false }
                r.say(.comeBack(land: nil))
                return r
            }),
            ("panorama", { [self] in
                let r = try flying()
                r.say(.panorama)
                return r
            }),
            ("landing", { [self] in
                let r = try flying()
                r.say(.land)
                return r
            }),
            ("own return", { [self] in
                let r = try flying(walks: 1.4)
                r.run(45)
                r.drone.failsafe(.smartReturn)
                r.run(1.5)
                return r
            }),
            ("stopped", { [self] in
                let r = try flying()
                r.drone.failsafe(.brake)
                r.run(30)
                return r
            }),
            ("play dead", { [self] in
                let r = try flying { $0.testFlights = true }
                r.say(.playDead)
                r.say(.yes)
                r.run(1)
                return r
            }),
        ]
        for (name, start) in moments {
            for landsAtOnce in [true, false] {
                let r = try start()
                r.drone.stopRadio.landNow = true
                r.run(0.3)
                XCTAssertEqual(r.d.stopped, .landNow, name)
                XCTAssertEqual(r.state, .flying(.autopilot), name)
                XCTAssert(r.says("Somebody has used the stop switch. I land where I am"), name)
                r.drone.stopRadio.landNow = false
                let asked = r.drone.requests.count, last = r.drone.lastVelocity?.time
                if !landsAtOnce {
                    // The worst case: something stops the landing, and nobody says anything for a long time.
                    r.drone.failsafe(.brake)
                    r.run(80)
                    XCTAssert(r.says("I am not landing. Use it again."), name)
                }
                for wish in [Intent.stop, .shot(ShotRequest(.follow)), .comeBack(land: nil), .land, .carryOn, .playDead] { r.say(wish) }
                r.d.gesture(.bothArmsUp)
                r.run(0.5)
                XCTAssertEqual(r.said.filter { $0.contains("take no orders") }.count, 7, name)
                XCTAssertEqual(r.drone.requests.count, asked, "\(name): \(r.drone.requests.suffix(3))")
                XCTAssertEqual(r.drone.lastVelocity?.time, last, name)
                XCTAssert(r.d.sendsHeartbeats, name)
                if !landsAtOnce { r.drone.stopRadio.landNow = true }
                assertLands(r)
                XCTAssert(r.says("The stop switch has brought me down."), name)
                XCTAssertEqual(r.drone.requests.dropFirst(asked).filter { !["checks", "stopMotors"].contains($0.what) }.map(\.what), [], name)
                XCTAssertNil(r.d.stopped, name)
            }
        }
    }

    func testMotorsOffInTheAir() throws {
        for warning in [true, false] {
            let r = try flying()
            r.drone.stopRadio.landNow = warning
            r.run(warning ? 0.5 : 0)
            r.drone.stopRadio.motorsOff = true
            r.run(1)
            guard case let .fault(text) = r.state else { return XCTFail("\(r.state)") }
            XCTAssert(text.contains("Look at every part of the drone"), text)
            XCTAssert(r.says("The stop switch has stopped the motors in the air."), "\(r.said)")
            r.drone.stopRadio = .init()
            r.run(3)
            XCTAssertEqual(r.said.filter { $0.contains("The stop switch works.") }.count, 1, "not what the owner wants to hear now")
        }
    }

    /// In flight the drone goes on without a word from the handset. Only the app can tell the owner.
    func testStopSwitchFallsSilentInTheAir() throws {
        let r = try flying(walks: 1.4)
        r.run(10)
        r.drone.stopRadio.isOn = false
        r.run(30)
        XCTAssertEqual(r.state, .flying(.shot))
        XCTAssertEqual(r.said.filter { $0.contains("The stop switch is not heard any more.") }.count, 1)
        r.drone.stopRadio.isOn = true
        r.run(1)
        XCTAssert(r.says("The stop switch is heard again."))
        XCTAssertEqual(r.state, .flying(.shot))
        // Used while it was out of reach: it acts as soon as it is heard.
        r.drone.stopRadio.isOn = false
        r.run(8)
        (r.drone.stopRadio.isOn, r.drone.stopRadio.landNow) = (true, true)
        r.run(0.3)
        XCTAssertEqual(r.d.stopped, .landNow)
        assertLands(r)
    }

    // ------------------------------------------------------------------ rules of ardupilot/README.md, P1 to P15

    /// P1: the sign of life comes out of the control loop, so a hanging app is noticed.
    func testHangingAppIsNoticed() throws {
        let r = try flying(walks: 1.4)
        r.run(45)
        r.f.appRuns = false
        r.run(3.5)
        XCTAssertEqual(r.drone.mode, .smartReturn)
    }

    /// P6: nothing is sent while the flight controller climbs, and nothing may be above the drone.
    func testTakeOffIsLeftAlone() throws {
        for drone in Drone.allCases {
            let r = try rig(drone)
            var sent = 0
            r.f.eachStep = { [f = r.f, core = r.core] in
                core.seesDrone(f.drone.telemetry.state)
                if f.director.state == .takingOff, let v = f.drone.lastVelocity, v.time >= f.time - 0.011 { sent += 1 }
            }
            XCTAssert(r.f.takeOff())
            XCTAssertEqual(sent, 0)
            XCTAssertGreaterThan(r.height, drone == .small ? 2.2 : 4.5)
        }
    }

    /// Nobody is near, one metre up, and down again after twenty seconds. The app sends no velocity at all.
    func testFirstHop() throws {
        for drone in Drone.allCases {
            let r = try rig(drone) { $0.firstFlights = true }
            r.f.phone.people = [SimPerson(Vec3(0, 40, 0), [])]
            r.d.choose(.hop)
            XCTAssert(r.run(until: 20) { r.state == .ready }, "\(r.d.gates.filter(\.stopsFlight))")
            XCTAssertEqual(r.d.gates.first { $0.id == .person }?.state, .hint)
            r.d.begin()
            XCTAssertEqual(r.d.countdown, 30)
            XCTAssert(r.says("Go 30 metres away"))
            var highest = 0.0
            r.f.eachStep = { [f = r.f, core = r.core] in
                core.seesDrone(f.drone.telemetry.state)
                highest = max(highest, -f.drone.motion.position.z)
            }
            XCTAssert(r.run(until: 45) { r.state == .takingOff }, "\(r.state) \(r.said)")
            let start = r.f.time
            XCTAssert(r.run(until: 45) { r.state == .landing })
            XCTAssertGreaterThan(r.f.time - start, 20)
            XCTAssertLessThan(r.f.time - start, 32)
            XCTAssert(r.says("That was the first hop. The swing figure is") && r.says("That is steady. Landing."), "\(r.said)")
            assertLands(r)
            XCTAssertNil(r.drone.lastVelocity)
            XCTAssert((1.0...1.5).contains(highest), "\(highest)")
        }
    }

    func testFirstHopIsStopped() throws {
        for word in [Intent.stop, .land, .comeBack(land: nil)] {
            let r = try rig { $0.firstFlights = true }
            r.d.choose(.hop)
            XCTAssert(r.run(until: 20) { r.state == .ready })
            r.say(.takeOff)
            r.say(.yes)
            XCTAssertEqual(r.d.countdown, 10)
            XCTAssert(r.run(until: 30) { r.height > 1 })
            r.run(5)
            r.say(.shot(ShotRequest(.follow)))
            XCTAssertEqual(r.state, .takingOff)
            r.say(word)
            XCTAssertEqual(r.state, .landing)
            assertLands(r)
        }
    }

    func testFirstHopIsBlownAway() throws {
        let r = try rig { $0.firstFlights = true }
        r.d.choose(.hop)
        XCTAssert(r.run(until: 20) { r.state == .ready })
        r.d.begin()
        XCTAssert(r.run(until: 60) { r.height > 1 })
        r.drone.carriedAway = Vec3(0, 1.5, 0)
        XCTAssert(r.run(until: 10) { r.state == .landing }, "\(r.state)")
        XCTAssert(r.says("I cannot hold my place."))
        XCTAssertLessThan(r.drone.motion.position.horizontal, 3.5)
        assertLands(r)
    }

    /// The app falls silent, the flight controller has to bring the drone back, and the app says whether it does.
    func testPlayDead() throws {
        let off = try flying()
        off.say(.playDead)
        off.say(.yes)
        off.run(5)
        XCTAssert(off.says("only for test flights"))
        XCTAssertEqual(off.state, .flying(.shot))

        let r = try flying(walks: 1.4) { $0.testFlights = true }
        r.run(45)
        r.say(.playDead)
        r.run(2)
        XCTAssertEqual(r.state, .flying(.shot), "it asks first")
        r.say(.yes)
        XCTAssertEqual(r.state, .flying(.autopilot))
        let commands = r.drone.requests.count, last = r.drone.lastVelocity?.time
        r.run(2.5)
        XCTAssertEqual(r.drone.mode, .guided)
        r.run(2)
        XCTAssertEqual(r.drone.mode, .smartReturn)
        XCTAssert(r.says("the flight controller has noticed it, and it is flying back."), "\(r.said.suffix(3))")
        XCTAssertEqual(r.drone.requests.count, commands)
        XCTAssertEqual(r.drone.lastVelocity?.time, last)
        XCTAssertFalse(r.d.sendsHeartbeats)
        assertLands(r)
        XCTAssertLessThan(r.drone.motion.position.horizontal, 1.5)
        XCTAssert(r.d.sendsHeartbeats)
        XCTAssertFalse(r.d.settings.testFlights, "once")
    }

    func testPlayDeadUnnoticed() throws {
        // The failsafe of the flight controller does not work: the app sends it back.
        let r = try flying { $0.testFlights = true }
        r.drone.noticesSilence = false
        r.say(.playDead)
        r.say(.yes)
        r.run(7)
        XCTAssertEqual(r.drone.mode, .guided)
        r.run(2)
        XCTAssert(r.says("has not noticed that I am silent"))
        XCTAssertEqual(r.drone.mode, .smartReturn)
        XCTAssert(r.d.sendsHeartbeats)
        assertLands(r)

        // The owner does not have to wait for that.
        for (word, mode) in [(Intent.land, FlightMode.land), (.comeBack(land: nil), .smartReturn), (.stop, .brake)] {
            let r = try flying { $0.testFlights = true }
            r.drone.noticesSilence = false
            r.say(.playDead)
            r.say(.yes)
            r.run(1)
            r.say(word)
            r.run(1)
            XCTAssertEqual(r.drone.mode, mode)
            XCTAssertEqual(r.d.sendsHeartbeats, word != .land)
            if word == .stop { r.say(.land) }
            assertLands(r)
            XCTAssert(r.d.sendsHeartbeats)
        }
    }

    /// Only the ring has a sensor that looks up, and only at dusk it sees far enough to be of use.
    func testRoofAboveTheDrone() throws {
        let r = try rig(ring: true)
        r.f.board.air = .dusk
        r.f.board.roof = 1.3
        r.run(10)
        XCTAssertEqual(r.state, .preflight)
        XCTAssertEqual(r.d.gates.first { $0.id == .overhead }?.state, .blocked)
        r.f.board.roof = nil
        XCTAssert(r.run(until: 5) { r.state == .ready })
        // One that the sensor cannot see from the ground.
        r.f.board.roof = 3.3
        r.d.begin()
        XCTAssert(r.run(until: 20) { r.state == .takingOff })
        XCTAssert(r.run(until: 10) { r.state == .landing }, "\(r.state)")
        XCTAssert(r.says("above me. I am landing."))
        XCTAssertLessThan(r.height, 2.6)
        assertLands(r)
    }

    /// P7: after a landing in wind the flight controller does not notice that it stands. The app is the second line behind the
    /// guard script.
    func testMotorsAreStoppedOnTheGround() throws {
        let r = try flying()
        r.drone.noticesLanding = false
        r.say(.land)
        XCTAssert(r.run(until: 20) { r.height < 0.01 })
        let down = r.f.time
        XCTAssert(!r.asked("stopMotors"), "not in the air")
        XCTAssert(r.run(until: 6) { !r.drone.armed })
        XCTAssertGreaterThan(r.f.time - down, 2.9)
        r.run(1)
        XCTAssertEqual(r.state, .landed)
        // During the flight controller's own return as well.
        let own = try flying()
        own.drone.noticesLanding = false
        own.drone.failsafe(.land)
        XCTAssert(own.run(until: 20) { !own.drone.armed })
        XCTAssert(own.asked("stopMotors"))
        // The sideways estimate says nothing about standing.
        let creeping = try flying()
        (creeping.drone.noticesLanding, creeping.drone.creep) = (false, Vec3(0.5, 0.3, 0))
        creeping.say(.land)
        XCTAssert(creeping.run(until: 25) { !creeping.drone.armed })
        // Never without a height reading, never while it moves up or down, and never while the app flies it.
        let sinking = try flying()
        (sinking.drone.noticesLanding, sinking.drone.creep) = (false, Vec3(0, 0, 0.3))
        sinking.say(.land)
        sinking.run(25)
        XCTAssert(sinking.drone.armed && !sinking.asked("stopMotors"))
        let blind = try flying()
        (blind.drone.noticesLanding, blind.drone.standingHeight) = (false, nil)
        blind.say(.land)
        blind.run(25)
        XCTAssert(blind.drone.armed && !blind.asked("stopMotors"))
    }

    /// P7: the phone hangs level before the drone comes down.
    func testCradleIsLevelForTheLanding() throws {
        let r = try flying()
        r.say(.station(distance: nil, height: 7))
        r.run(10)
        XCTAssertLessThan(degrees(r.d.wantedElevation), -25)
        r.say(.land)
        XCTAssertEqual(r.d.wantedElevation, 0)
        r.run(1)
        assertClose(degrees(r.f.phone.pose.elevation), 0, 1.5)
        // The flight controller returns by itself: it looks at the person until it is low.
        let own = try flying(walks: 1.4)
        own.run(45)
        own.drone.failsafe(.returnToLaunch)
        own.run(1)
        XCTAssertLessThan(own.height, 4)
        XCTAssertEqual(own.d.wantedElevation, 0)
    }

    /// P8: near the ground the drone finds its place without satellites, so it goes there while they are weak.
    func testLowWithoutSatellites() throws {
        for (drone, low) in [(Drone.small, 4.0), (.large, 9)] {
            let r = try flying(drone)
            r.say(.station(distance: nil, height: drone == .small ? 7 : 20))
            r.run(20)
            XCTAssertGreaterThan(r.height, drone == .small ? 6.5 : 18)
            r.drone.positionSource = .opticalFlow
            r.run(20)
            XCTAssertEqual(r.state, .flying(.shot))
            XCTAssertLessThan(r.height, low + 0.5)
            XCTAssert(r.says("The satellites are weak here."))
            // They come back, but may be lost again.
            r.drone.positionSource = .satellites
            r.run(50)
            XCTAssertLessThan(r.height, low + 0.5)
            r.run(35)
            XCTAssertGreaterThan(r.height, drone == .small ? 6.5 : 18)
            // Few satellites are a warning before they are lost.
            r.drone.satellites = 6
            r.run(20)
            XCTAssertLessThan(r.height, low + 0.5)
        }
    }

    /// P8: indoors or in a ravine, and only if the owner has said so.
    func testStartWithoutSatellites() throws {
        for chosen in [false, true] {
            let r = try rig { $0.withoutSatellites = chosen }
            r.drone.satellites = 0
            r.drone.positionSource = .opticalFlow
            r.drone.hasHome = false
            var p = PhoneStatus()
            (p.place, p.altitude) = (GeoPoint(latitude: 47, longitude: 8), 431)
            r.d.phone(p)
            r.run(12)
            XCTAssertEqual(r.asked("origin"), chosen)
            XCTAssertEqual(r.state == .ready, chosen, "\(r.d.gates.filter(\.stopsFlight))")
            guard chosen else { continue }
            r.d.begin()
            XCTAssert(r.run(until: 30) { r.state.isSteering }, "\(r.said)")
            r.say(.station(distance: nil, height: 7))
            r.run(15)
            XCTAssertLessThan(r.height, 4.5)
        }
    }

    /// P9: home is where the drone starts, also when an earlier flight has moved it.
    func testReturnPointIsSetBeforeEveryStart() throws {
        let r = try rig()
        XCTAssert(r.f.takeOff())
        let order = r.drone.requests.map(\.what).filter { ["guided", "homeHere", "arm", "takeOff"].contains($0) }
        XCTAssertEqual(order, ["guided", "homeHere", "arm", "takeOff"])
        let refused = try rig()
        XCTAssert(refused.run(until: 10) { refused.state == .ready })
        refused.drone.refuses = ["homeHere"]
        refused.d.begin()
        XCTAssert(refused.run(until: 10) { refused.says("It does not accept this place as its take-off point.") })
        XCTAssert(!refused.asked("arm"))
    }

    /// P11: a longer way back would not fit into the flight controller's memory.
    func testPathMemoryIsFull() throws {
        assertComesBack(.path, within: 1, try flying()) { $0.d.text(StatusText(time: 0, severity: 6, text: "SmartRTL Low on space!")) }
        // On a walk it does not fly back that way.
        for profile in [ReturnProfile.open, .land] {
            let walk = try flying { $0.use(profile) }
            walk.d.text(StatusText(time: 0, severity: 6, text: "SmartRTL Low on space!"))
            walk.run(3)
            XCTAssertEqual(walk.state, .flying(.shot))
        }
    }

    /// P13: no guard script, no start.
    func testGuardScriptIsMissing() throws {
        let r = try rig()
        r.drone.guardRuns = false
        r.run(12)
        XCTAssertEqual(r.state, .preflight)
        XCTAssertEqual(r.d.gates.filter(\.stopsFlight).map(\.id), [.guardScript, .stopSwitch])
        r.drone.guardRuns = true
        XCTAssert(r.run(until: 5) { r.state == .ready })
        r.drone.guardRuns = false
        XCTAssert(r.run(until: 5) { r.state == .preflight })
    }

    func testFirstFlightsAreGentle() throws {
        for drone in Drone.allCases {
            let r = try flying(drone, walks: 1.4) { $0.firstFlights = true }
            XCTAssertEqual(r.drone.speedLimit, SpeedLimit(horizontal: 2, climb: 1, sink: 0.7))
            r.say(.station(distance: nil, height: 30))
            var fastest = 0.0
            r.f.eachStep = { [f = r.f, core = r.core] in
                core.seesDrone(f.drone.telemetry.state)
                if let v = f.drone.lastVelocity { fastest = max(fastest, v.velocity.horizontal) }
            }
            r.run(60)
            XCTAssertLessThan(fastest, 2.001)
            XCTAssertLessThan(r.height, 8.3)
            XCTAssertLessThan(r.drone.motion.position.horizontal, 24)
            r.drone.wind = Vec3(0, 7.5, 0)
            XCTAssert(r.run(until: 30) { r.d.returning?.cause == .wind || r.d.landingCause == .wind }, "\(drone) \(r.d.wind)")
            assertLands(r)
        }
    }

    /// The cradle's supply cuts off when something blocks the servo: give way for a moment, and tell after three times.
    func testCradleGivesWay() throws {
        let r = try flying()
        func overload(_ times: Int) { r.d.sensorHealth(SensorHealth(cradleOverloads: times)) }
        /// Between the angle that is sent and the one that the picture needs, degrees.
        var beside: Double { degrees(r.d.wantedElevation - r.d.command.cameraElevation) }
        overload(1)
        r.run(0.1)
        assertClose(abs(beside), 5, 0.01)
        r.run(4)
        assertClose(beside, 0, 0.01)
        // The board repeats its count; only an increase means something.
        overload(1)
        r.run(0.1)
        assertClose(beside, 0, 0.01)
        overload(2)
        r.run(4)
        XCTAssert(!r.says("Something blocks the camera's cradle."))
        overload(3)
        r.run(4)
        XCTAssert(r.says("Something blocks the camera's cradle."))
        XCTAssertEqual(r.state, .flying(.shot))
    }

    func testCoreHasNothingToSay() throws {
        let r = try flying(walks: 1.4)
        r.run(20)
        r.core.isDumb = true
        r.run(4)
        XCTAssertEqual(r.state, .flying(.shot))
        XCTAssertLessThan(r.drone.motion.velocity.horizontal, 0.2, "the flight controller stops")
        r.run(2)
        XCTAssertEqual(r.state, .flying(.autopilot))
        assertLands(r)
    }

    // ------------------------------------------------------------------------------- the person, the voice

    func testLostPersonIsFoundAgain() throws {
        let r = try flying()
        r.core.status = .lost
        r.run(0.2)
        XCTAssertEqual(r.d.returning?.cause, .lost)
        XCTAssert(r.says("I have lost you."))
        r.run(5)
        r.core.status = nil
        XCTAssert(r.run(until: 40) { r.says("I have found you.") })
        XCTAssertEqual(r.state, .flying(.shot), "that was only an interruption")
        // Lost while it only holds: it comes near and waits.
        r.say(.stop)
        r.core.status = .lost
        XCTAssert(r.run(until: 70) { r.state == .flying(.returning) })
        r.core.status = nil
        XCTAssert(r.run(until: 40) { r.d.returning?.arrived == true })
        r.run(10)
        XCTAssertEqual(r.state, .flying(.returning), "lands only when told to")
        r.say(.shot(ShotRequest(.follow)))
        XCTAssertEqual(r.state, .flying(.shot))
    }

    func testLostPersonIsNotFound() throws {
        for profile in ReturnProfile.allCases {
            let r = try flying { $0.use(profile) }
            r.core.status = .lost
            r.run(30)
            XCTAssertEqual(r.state, .flying(.autopilot))
            XCTAssert(r.says("I cannot find you."))
            XCTAssertEqual(r.asked("smartReturn"), profile == .retrace)
            assertLands(r)
        }
    }

    func testPersonLostInAPlan() throws {
        let r = try flying(mission: .plan(.showTime(.small)))
        r.core.status = .lost
        r.run(0.3)
        XCTAssertEqual(r.state, .flying(.returning))
        XCTAssertEqual(r.d.returning?.cause, .lost)
        r.core.status = nil
        XCTAssert(r.run(until: 20) { r.state == .flying(.plan) }, "\(r.said)")
        r.say(.carryOn)
        XCTAssertEqual(r.state, .flying(.plan))
        // Interrupted by the owner, it goes on only when told to.
        r.say(.shot(ShotRequest(.follow)))
        r.run(5)
        XCTAssertEqual(r.state, .flying(.shot))
        r.say(.carryOn)
        XCTAssertEqual(r.state, .flying(.plan))
    }

    func testNoWayBack() throws {
        // Against the wind: down, here.
        var r = try flying { $0.landAfterReturn = false }
        r.say(.station(distance: 11, height: 4))
        r.run(12)
        r.core.isStuck = true
        r.drone.wind = Vec3(0, 9.5, 0)
        XCTAssert(r.run(until: 60) { r.state == .landing })
        XCTAssert(r.says("I cannot fly against this wind."))
        assertLands(r)
        // Something in the way: the flight controller retraces its own path.
        r = try flying()
        r.say(.station(distance: 11, height: 4))
        r.run(12)
        r.core.isStuck = true
        r.say(.comeBack(land: nil))
        XCTAssert(r.run(until: 40) { r.state == .flying(.autopilot) })
        XCTAssert(r.says("I cannot get to you."))
        assertLands(r)
    }

    func testVoiceLinkLost() throws {
        let r = try flying { $0.leash = 7 }
        r.say(.station(distance: 10, height: 4))
        r.run(12)
        r.d.phone(PhoneStatus(voiceLink: false))
        r.run(5)
        XCTAssertEqual(r.state, .flying(.shot), "patience")
        XCTAssert(r.run(until: 10) { r.state == .flying(.returning) })
        XCTAssertEqual(r.d.returning?.cause, .voice)
        r.run(20)
        XCTAssertEqual(r.state, .flying(.returning), "waits near the person")
        assertClose(r.distance, r.d.limits.returnDistance, 1.2)
        // Near the person it just goes on.
        let near = try flying()
        near.d.phone(PhoneStatus(voiceLink: false))
        near.run(20)
        XCTAssertEqual(near.state, .flying(.shot))
        // A plan may end first.
        let plan = try flying(mission: .plan(.showTime(.small))) { $0.leash = 3 }
        plan.d.phone(PhoneStatus(voiceLink: false))
        plan.run(20)
        XCTAssertEqual(plan.state, .flying(.plan))
    }

    func testStopOnlyPutsOffAnEmergency() throws {
        let r = try flying()
        r.say(.station(distance: 11, height: 4))
        r.run(12)
        r.d.phone(PhoneStatus(battery: 0.14))
        r.run(0.5)
        XCTAssertEqual(r.state, .flying(.returning))
        r.say(.shot(ShotRequest(.follow)))
        XCTAssertEqual(r.state, .flying(.returning))
        XCTAssertEqual(r.said.last, "I have to land first.")
        r.say(.stop)
        XCTAssertEqual(r.state, .flying(.hold))
        r.run(9)
        XCTAssertEqual(r.state, .flying(.hold))
        r.run(2)
        XCTAssertEqual(r.state, .flying(.returning))
        assertLands(r)
    }

    func testStopDuringLanding() throws {
        let r = try flying()
        r.say(.land)
        r.run(0.5)
        r.say(.stop)
        r.run(0.5)
        XCTAssertEqual(r.state, .flying(.hold))
        XCTAssertEqual(r.drone.mode, .guided)
        r.run(5)
        XCTAssertEqual(r.state, .flying(.hold))
    }

    // --------------------------------------------------------------------------------------- moving home

    func testReturnPointFollowsThePerson() throws {
        for drone in Drone.allCases {
            let r = try flying(drone, walks: 1.4) { $0.use(.open) }
            XCTAssertEqual(r.f.checker.profile, .open)
            r.run(60)
            XCTAssertGreaterThan(r.drone.homes.count, 5)
            // P9: small steps, always at the height of the take-off point.
            XCTAssert(zip([.zero] + r.drone.homes, r.drone.homes).allSatisfy { ($1 - $0).horizontal <= 9.3 }, "\(r.drone.homes)")
            XCTAssert(r.drone.homes.allSatisfy { abs($0.z) < 1e-6 })
            // The app dies: the flight controller comes down near the person, not on them.
            let person = r.f.phone.people[0].position
            XCTAssertGreaterThan(person.horizontal, 40)
            r.f.appRuns = false
            r.run(60)
            XCTAssert(!r.drone.armed)
            let there = try XCTUnwrap(r.drone.landedAt)
            XCTAssertLessThan((there - person).horizontal, drone == .small ? 5 + 11 : 9 + 11)
            XCTAssertGreaterThan((there - person).horizontal, drone == .small ? 5 - 1.5 : 9 - 1.5, "the person may have come a step nearer since")
        }
    }

    /// P10: three settings together, before the motors start; and back as soon as it stands.
    func testSettingsOfTheMovingReturnPoint() throws {
        for profile in [ReturnProfile.open, .land] {
            let r = try flying { $0.use(profile) }
            XCTAssertEqual(r.f.checker.profile, profile)
            r.say(.land)
            assertLands(r)
            XCTAssertEqual(r.f.checker.profile, .retrace)
        }
        // They cannot be written: no flight.
        var r = try rig { $0.use(.open) }
        r.f.checker.takesValues = false
        XCTAssert(r.run(until: 10) { r.state == .ready })
        r.d.begin()
        XCTAssert(r.run(until: 10) { r.says("It does not take the settings for this flight.") })
        XCTAssert(!r.asked("arm"))
        // Refused later: they go back.
        r = try rig { $0.use(.land) }
        XCTAssert(r.run(until: 10) { r.state == .ready })
        r.drone.refuses = ["arm"]
        r.d.begin()
        XCTAssert(r.run(until: 10) { r.says("I cannot start.") })
        r.run(1)
        XCTAssertEqual(r.f.checker.values, [:])
        // The first flights always end where they began.
        r = try flying { ($0.walksOn, $0.firstFlights) = (true, true) }
        XCTAssertEqual(r.f.checker.profile, .retrace)
    }

    /// P15: every flight has its own fence and battery level, before the motors start. Between the flights the files count.
    func testFenceAndBatteryLevelOfTheFlight() throws {
        for drone in Drone.allCases {
            var r = try rig(drone)
            let want = r.d.settings.flightValues
            XCTAssertEqual(want.count, 3)
            XCTAssert(r.run(until: 20) { r.state == .ready })
            XCTAssertEqual(r.f.checker.values, [:])
            r.d.begin()
            XCTAssert(r.run(until: 20) { r.drone.armed }, "\(r.said)")
            XCTAssertEqual(r.f.checker.values, want)
            XCTAssert(r.run(until: 20) { r.state.isSteering }, "\(r.said)")
            XCTAssertEqual(r.d.gauge.lowMAh, want["BATT_LOW_MAH"])
            XCTAssertEqual(r.d.limits.maxRadius, Room.usual(drone).radius)
            r.say(.land)
            assertLands(r)
            XCTAssertEqual(r.f.checker.values, [:])
            // More room: less time for filming.
            let close = r.d.gauge.fullMinutes.still
            r = try rig(drone) { $0.useAllRoom() }
            XCTAssertLessThan(r.d.gauge.fullMinutes.still, close - 0.7)
            XCTAssert(r.f.takeOff(), "\(r.said)")
            XCTAssertEqual(r.f.checker.values, [:], "the files' own values")
            // Changed on the ground, it counts at once.
            r = try rig(drone)
            var s = r.d.settings
            s.useAllRoom()
            r.d.change(s)
            XCTAssertEqual(r.d.gauge.lowMAh, r.d.settings.parameters()["BATT_LOW_MAH"])
        }
    }

    /// P10, a walk among obstacles: nothing but a landing on the spot, because nothing sees what is above the drone when it climbs,
    /// and the way it came is long. The app's own return to the person stays as it is.
    func testWalkAmongObstacles() throws {
        func walk(_ happens: (Rig) -> Void) throws -> Rig {
            let r = try flying(walks: 1.4) { $0.use(.land) }
            r.run(45)
            XCTAssertGreaterThan(r.drone.homes.count, 2, "the fence comes along")
            XCTAssertLessThan(try XCTUnwrap(r.d.secondsBackAlone), 20, "only a landing")
            happens(r)
            return r
        }
        // The app has died, or the link is gone.
        for dies in [true, false] {
            var there = Vec3.zero
            let r = try walk {
                there = $0.drone.motion.position
                if dies { $0.f.appRuns = false } else { $0.f.link = false }
            }
            if !dies { XCTAssert(r.says("I have lost the connection to the flight controller. It has to land by itself.")) }
            r.run(40)
            XCTAssert(!r.drone.armed)
            XCTAssertLessThan((try XCTUnwrap(r.drone.landedAt) - there).horizontal, 6, "it goes on for the three seconds until it notices")
        }
        // The app gives the command away.
        for (happens, text) in [({ $0.f.board.scannerWorks = false }, "I cannot see to my sides or behind. I land where I am."),
                                ({ $0.f.phone.works = false }, "The camera has stopped. I land where I am.")] as [((Rig) -> Void, String)] {
            let r = try walk(happens)
            let asked = r.drone.requests.count
            XCTAssert(r.run(until: 10) { r.state == .flying(.autopilot) })
            XCTAssert(r.says(text), "\(r.said.suffix(2))")
            assertLands(r)
            XCTAssertEqual(r.drone.requests.dropFirst(asked).filter { !["setHome", "checks"].contains($0.what) }.map(\.what), ["land"])
        }
        // What needs the drone back while the app works: to the person, as always.
        assertComesBack(.phone, within: 3, try walk { _ in }) { $0.d.phone(PhoneStatus(battery: 0.14)) }
    }

    /// P10, a walk in open country: its way back is new to the drone, so it needs the scanner, before the start and on the way.
    func testWalkInOpenCountryNeedsTheScanner() throws {
        let without = try rig(ring: true, scanner: false) { $0.use(.open) }
        without.run(12)
        XCTAssertEqual(without.d.gates.filter(\.stopsFlight).map(\.id), [.phoneFails])
        let r = try flying(walks: 1.4) { $0.use(.open) }
        r.run(20)
        assertComesBack(.sensors, within: 5, r) { $0.f.board.scannerWorks = false }
    }

    func testEdgeOfTheArea() throws {
        let r = try flying(walks: 1.4)
        r.run(70)
        XCTAssert(r.says("I am at the edge of my area, 30 metres from the take-off point."), "\(r.said)")
        XCTAssertLessThan(r.drone.motion.position.horizontal, 51)
    }

    func testReturnPointRefused() throws {
        let r = try flying(walks: 1.4) { $0.use(.open) }
        r.drone.refuses = ["setHome"]
        XCTAssert(r.run(until: 60) { r.state != .flying(.shot) })
        XCTAssert(r.says("refuses to move its return point"))
        assertLands(r)
    }

    // ---------------------------------------------------------------------------------------- everything at once

    /// Flights in which commands, faults and gusts come at random. Whatever happens, somebody is in command: the app sends
    /// velocities, or the flight controller flies by itself; and in the end the drone stands on the ground with its motors off.
    func testAnythingGoes() throws {
        for seed in 0..<30 {
            var dice = Dice(UInt64(1000 + seed))
            let drone = Bool.random(using: &dice) ? Drone.small : .large
            let r = try rig(drone, walks: Double.random(in: 0...2, using: &dice)) {
                $0.walksOn = Bool.random(using: &dice)
                $0.obstacles = Bool.random(using: &dice) ? .open : .careful
                $0.leash = 10
            }
            var unsteered = 0.0, worst = 0.0, note = "", asked: Int?
            r.f.eachStep = { [f = r.f, core = r.core] in
                core.seesDrone(f.drone.telemetry.state)
                let flying = f.drone.armed && f.drone.motion.position.z < -0.5 && f.drone.mode == .guided && f.appRuns && f.link && !f.drone.isMute
                let steered = f.drone.lastVelocity.map { f.time - $0.time < 0.3 } ?? false
                let climbing = f.director.state == .takingOff
                unsteered = flying && !steered && !climbing ? unsteered + 0.01 : 0
                if unsteered > worst { (worst, note) = (unsteered, "\(f.director.state) at \(f.time)") }
                // P14: nothing more after the stop switch.
                asked = f.director.stopped == nil ? nil : asked ?? f.drone.requests.count
                if let n = asked, let r = f.drone.requests.dropFirst(n).first(where: { $0.what != "stopMotors" }) { XCTFail("seed \(seed): \(r) after the stop switch") }
            }
            guard r.f.takeOff() else { return XCTFail("seed \(seed): \(r.state) \(r.said)") }
            var history: [String] = []
            for _ in 0..<12 {
                r.run(Double.random(in: 0.2...9, using: &dice))
                guard r.state.isInAir else { break }
                let intents: [Intent] = [.stop, .comeBack(land: nil), .comeBack(land: false), .shot(ShotRequest(.orbitLeft)), .shot(ShotRequest(.dronie)), .shot(ShotRequest(.stay)),
                                         .panorama, .showTime, .next, .carryOn, .adjust(.closer, 3), .adjust(.higher, 2), .station(distance: 9, height: nil), .land, .lookAtMe, .photo]
                switch Int.random(in: 0..<17, using: &dice) {
                case 0..<8:
                    let i = intents.randomElement(using: &dice) ?? .stop
                    history.append("\(i)")
                    r.say(i)
                case 8:
                    history.append("wind")
                    r.drone.wind = Vec3(Double.random(in: -9...9, using: &dice), Double.random(in: -9...9, using: &dice), 0)
                case 9:
                    history.append("lost")
                    r.core.status = r.core.status == nil ? .lost : nil
                case 10:
                    history.append("mute")
                    r.drone.isMute = true
                    r.run(Double.random(in: 0.5...7, using: &dice))
                    r.drone.isMute = false
                case 11:
                    history.append("link")
                    r.f.link = false
                    r.run(Double.random(in: 0.5...7, using: &dice))
                    r.f.link = true
                case 12:
                    history.append("failsafe")
                    r.drone.failsafe([.returnToLaunch, .smartReturn, .land, .brake].randomElement(using: &dice) ?? .land)
                case 13:
                    history.append("camera")
                    r.f.phone.works.toggle()
                case 14:
                    history.append("refuses")
                    r.drone.refuses = [["smartReturn"], ["guided"], ["land"], ["setHome"], ["brake"], []].randomElement(using: &dice) ?? []
                case 15:
                    history.append("stop switch")
                    if Bool.random(using: &dice) { r.drone.stopRadio.isOn.toggle() } else { r.drone.stopRadio.landNow.toggle() }
                default:
                    history.append("phone")
                    r.d.phone(PhoneStatus(battery: Double.random(in: 0.02...0.4, using: &dice), voiceLink: Bool.random(using: &dice)))
                }
            }
            XCTAssertLessThan(worst, 2.6, "seed \(seed), \(note): \(history)")
            // In the end: land, or if that does not work, let the flight controller do it.
            if r.state.isInAir { r.say(.land) }
            if r.d.stopped != nil { (r.drone.stopRadio.isOn, r.drone.stopRadio.landNow) = (true, true) }
            XCTAssert(r.run(until: 240) { !r.drone.armed }, "seed \(seed) \(r.state) \(r.drone.mode): \(history) \(r.said.suffix(5))")
            r.run(1)
            XCTAssert(!r.state.isInAir, "seed \(seed) \(r.state)")
        }
    }
}
