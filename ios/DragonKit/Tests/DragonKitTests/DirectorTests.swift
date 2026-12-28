import DragonSim
import XCTest
@testable import DragonKit

/// Whole flights in the synthetic world: real core (coming back, holding and plans imitated), simple drone, noisy camera.
final class DirectorTests: FlightTestCase {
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
            // The core keeps Dragon-S a little farther out while it closes in at walking speed, and Dragon-L while the person sets off.
            XCTAssertLessThan(SimScore.percentile(s.distance.map(abs), 0.95), drone == .small ? 1.8 : 2.7, "\(drone)")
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
        r.say(.ceiling(8))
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
        // Lower than people's heads only where nobody else is: it does not see who walks under it.
        let warning = " Nobody else may be near. I do not see who is below me."
        r.say(.station(distance: nil, height: 3))
        XCTAssertEqual(r.said.last, "3 metres high.")
        r.say(.adjust(.lower, nil))
        XCTAssertEqual(r.said.last, "2 metres high." + warning)
        r.say(.station(distance: nil, height: 2))
        XCTAssertEqual(r.said.last, "2 metres high." + warning)
        // Pace means something only on a circle.
        r.say(.faster)
        XCTAssertEqual(r.said.last, "I can do that only while I circle you.")
        r.say(.shot(ShotRequest(.orbitRight)))
        r.say(.faster)
        assertClose(r.d.shot.pace, 1.25)
    }

    func testMovesAnnounceTheirEnd() throws {
        let r = try flying()
        r.say(.ceiling(8))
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
        // The app finds nothing wrong, but the core refuses it: that keeps it on the ground, too.
        let p = try rig()
        p.d.choose(.plan(.showTime(.small)))
        XCTAssert(p.run(until: 20) { p.state == .ready })
        p.core.refusesPlans = true
        p.d.begin()
        XCTAssertEqual(p.state, .ready)
        XCTAssertEqual(p.said.last, "I cannot fly this plan: the flight core refuses it, with error 6.")
        p.core.refusesPlans = false
        XCTAssert(p.waitForSign())
        p.core.refusesPlans = true
        p.sign()
        p.run(6)
        XCTAssert(!p.state.isInAir && !p.drone.armed && !p.asked("arm"), "\(p.state)")
        XCTAssert(p.says("the flight core refuses it"))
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

    /// The three things that have to come together, in this order: "land now" goes off, the person is seen far enough away, and gives the sign.
    func testStartStepByStep() throws {
        for drone in Drone.allCases {
            let r = try rig(drone)
            r.f.ownerHelps = false
            XCTAssert(r.run(until: 20) { r.state == .ready })
            r.d.begin()
            XCTAssertEqual(r.d.startStep, .stepBack)
            let distance = drone == .small ? "4 metres" : "9 metres"
            XCTAssert(r.says("Ready. Step back \(distance), switch “land now” off, and turn round once. Then say “Dragon, take off”"), "\(r.said)")
            r.run(60)
            XCTAssertEqual(r.d.startStep, .stepBack, "no timer runs from the touch")
            r.drone.stopRadio.landNow = false
            XCTAssert(r.run(until: 10) { r.d.startStep == .waitForSign(missing: nil) }, "\(r.said)")
            r.run(0.1)
            XCTAssert(r.says("away. Say “Dragon, take off”, or raise both arms."))
            r.run(60)
            XCTAssertEqual(r.d.startStep, .waitForSign(missing: nil))
            XCTAssertEqual(r.said.filter { $0.contains("away. Say “Dragon, take off”") }.count, 1)
            r.d.gesture(.bothArmsUp)
            XCTAssertEqual(r.d.startStep, .count(3))
            XCTAssert(!r.run(until: 2.9) { r.asked("guided") || r.asked("arm") })
            XCTAssert(r.run(until: 20) { r.state.isSteering }, "\(r.said)")
            XCTAssertEqual(r.f.crew.beeps, [], "the person has the voice in their ear")
        }
    }

    /// Behind a tree for longer than the core looks for somebody, and then back again.
    func testGoneForAWhileBeforeTheStart() throws {
        let r = try rig()
        XCTAssert(r.waitForSign())
        r.f.phone.seesPeople = false
        r.run(r.d.limits.lostTime + 8)
        XCTAssertEqual(r.d.startStep, .waitForSign(missing: "I do not see you. Stand alone in front of the camera, or raise both arms."), "\(r.said)")
        r.d.gesture(.bothArmsUp)
        r.f.phone.seesPeople = true
        XCTAssert(r.run(until: 5) { r.d.startStep == .waitForSign(missing: nil) }, "\(r.said)")
        XCTAssertEqual(r.said.filter { $0 == "I see you." }.count, 2)
        r.sign()
        XCTAssert(r.run(until: 20) { r.state.isSteering }, "\(r.said)")
    }

    func testVoiceTakeOffAsksBack() throws {
        let r = try rig()
        r.f.ownerHelps = false
        r.say(.takeOff)
        XCTAssertNotEqual(r.state, .starting)
        XCTAssert(r.run(until: 10) { r.state == .ready })
        r.say(.yes)
        XCTAssertEqual(r.state, .ready)
        // Like the button: that starts nothing yet.
        r.say(.takeOff)
        XCTAssertEqual(r.d.startStep, .stepBack)
        r.say(.stop)
        XCTAssertEqual(r.state, .preflight)
        XCTAssert(r.waitForSign())
        r.say(.takeOff)
        XCTAssertEqual(r.said.last, "Shall I take off? Say: Dragon, yes.")
        r.run(11)
        r.say(.yes)
        XCTAssertEqual(r.d.startStep, .waitForSign(missing: nil), "the question was too long ago")
        r.say(.takeOff)
        r.say(.no)
        r.say(.yes)
        XCTAssertEqual(r.d.startStep, .waitForSign(missing: nil))
        // The answer counts only if everything is still right.
        r.say(.takeOff)
        r.f.phone.people[0].legs = [.init(r.f.time, speed: 1, heading: 180)]
        r.run(3)
        r.say(.yes)
        guard case .waitForSign(missing: .some) = r.d.startStep else { return XCTFail("\(r.said)") }
        r.f.phone.people[0].legs = [.init(r.f.time, speed: 1, heading: 0)]
        r.run(4)
        r.say(.takeOff)
        r.say(.yes)
        XCTAssertEqual(r.d.startStep, .count(3))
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
        XCTAssertEqual(r.d.startStep, .stepBack)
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

    /// While "land now" is on, no sign counts, and it has to go off by itself: a handset that was silent, or stood at "motors off", says nothing
    /// about where the owner is.
    func testNoStartWhileLandNowIsOn() throws {
        let r = try rig()
        r.f.ownerHelps = false
        XCTAssert(r.run(until: 10) { r.state == .ready })
        r.d.begin()
        for _ in 0..<5 {
            r.sign()
            r.run(4)
            XCTAssertEqual(r.d.startStep, .stepBack)
        }
        let faults: [(name: String, change: (inout SimDrone.StopRadio) -> Void)] = [
            ("The drone does not hear the stop switch.", { $0.isOn = false }), ("“Motors off” is on.", { $0.motorsOff = true }),
        ]
        for (text, change) in faults {
            change(&r.drone.stopRadio)
            XCTAssert(r.run(until: 7) { r.state == .preflight }, text)
            XCTAssert(r.says("I am not starting. \(text)"), "\(r.said.suffix(3))")
            r.drone.stopRadio = .init()
            r.run(6)
            r.sign()
            r.run(4)
            XCTAssertEqual(r.d.gates.filter(\.stopsFlight).map(\.id), [.stopSwitch])
            XCTAssertEqual(r.d.gates.first { $0.id == .stopSwitch }?.text.contains("“Land now” is off. Switch it on"), true)
            r.drone.stopRadio.landNow = true
            XCTAssert(r.run(until: 5) { r.state == .ready }, text)
            r.d.begin()
        }
        // Silent for so long that nobody knows what has happened meanwhile.
        r.drone.isMute = true
        r.run(2.5)
        r.drone.stopRadio.landNow = false
        r.run(2)
        r.drone.isMute = false
        r.run(1)
        XCTAssertEqual(r.state, .preflight)
        XCTAssert(!r.asked("arm") && !r.asked("guided"))
    }

    func testNobodyThere() throws {
        let r = try rig()
        r.f.ownerHelps = false
        r.f.phone.people[0].position = Vec3(-20, 0, 0)
        XCTAssert(r.run(until: 10) { r.state == .ready })
        r.d.begin()
        r.drone.stopRadio.landNow = false
        for _ in 0..<8 {
            r.run(10)
            r.sign()
            guard case .waitForSign(missing: .some) = r.d.startStep else { return XCTFail("\(r.said)") }
        }
        XCTAssert(r.says("I do not see you."))
        XCTAssert(r.run(until: 60) { r.state == .preflight })
        XCTAssert(r.says("I have waited long enough."))
        XCTAssert(!r.asked("arm"))
    }

    func testTooCloseToStart() throws {
        let r = try rig()
        r.f.ownerHelps = false
        r.f.phone.people[0].position = Vec3(2.6, 0, 0)
        XCTAssert(r.run(until: 10) { r.state == .ready })
        r.d.begin()
        r.drone.stopRadio.landNow = false
        r.run(8)
        r.sign()
        guard case .waitForSign(missing: .some) = r.d.startStep else { return XCTFail("\(r.said)") }
        XCTAssert(r.says("metres away. Step back to 4 metres. Then give me the sign again."), "\(r.said)")
        r.f.phone.people[0].legs = [.init(0, speed: 1, heading: 0)]
        r.run(3)
        r.f.phone.people[0].legs = [.init(0, speed: 0, heading: 0)]
        r.run(5)
        XCTAssertEqual(r.d.startStep, .waitForSign(missing: nil), "the sign from before does not count")
        r.d.gesture(.bothArmsUp)
        XCTAssert(r.run(until: 20) { r.state == .takingOff })
        // However near the core may film them.
        for drone in Drone.allCases { XCTAssertGreaterThanOrEqual(try rig(drone).d.startDistance, drone == .small ? 3 : 5) }
    }

    /// Somebody comes near again after the sign, or goes out of sight: the count stops, and so does a start that has begun.
    func testPersonIsWatchedUntilTheMotorsStart() throws {
        for (comesNear, text) in [(true, "metres away. Step back to 4 metres."), (false, "I do not see you.")] {
            for isArming in [false, true] {
                let r = try rig(), name = "\(comesNear) \(isArming)"
                XCTAssert(r.waitForSign())
                r.f.checker.isSlow = isArming       // the flight controller takes its time
                r.d.gesture(.bothArmsUp)
                if isArming { XCTAssert(r.run(until: 10) { r.state == .arming }) }
                if comesNear {
                    r.f.phone.people[0].legs = [.init(r.f.time, speed: 2, heading: 180), .init(r.f.time + 1.5, speed: 0, heading: 180)]
                } else {
                    r.f.phone.seesPeople = false
                }
                let stopped = r.run(until: 2.5) { isArming ? r.state == .preflight : r.says("I have stopped the count.") }
                XCTAssert(stopped && r.said.last?.contains(text) ?? false, "\(name): \(r.state) \(r.said.suffix(3))")
                r.run(8)
                XCTAssert(!r.drone.armed && !r.asked("arm"), name)
            }
        }
    }

    /// Only a part of somebody is in the picture: they may be much nearer than the core thinks.
    func testCutOffByThePicture() throws {
        let r = try rig()
        XCTAssert(r.waitForSign())
        for (heading, side) in [(90.0, "right"), (270, "back"), (270, "left"), (90, "back")] {
            r.f.phone.people[0].legs = [.init(0, speed: 0.5, heading: heading)]
            let middle = side == "back"
            XCTAssert(r.run(until: 14) { r.d.startStep == .waitForSign(missing: middle ? nil : "I see only a part of you. Step back, and stand in the middle of the picture.") },
                      "\(side): \(r.said.suffix(2)) \(r.f.phone.people[0].position)")
            if !middle {
                r.sign()
                guard case .waitForSign = r.d.startStep else { return XCTFail("\(r.said)") }
            }
        }
    }

    /// A hand at the phone is a hand at the drone: then everything begins anew, with "land now" on.
    func testTouchBeginsAnew() throws {
        let r = try rig()
        r.f.ownerHelps = false
        XCTAssert(r.run(until: 10) { r.state == .ready })
        r.d.touch(true)
        r.d.begin()
        r.d.touch(false)
        r.run(2)
        r.d.touch(true)
        r.d.touch(false)
        XCTAssertEqual(r.d.startStep, .stepBack, "harmless as long as “land now” is on")
        r.d.cancelStart()
        // At every later moment: while it waits for the sign, while it counts, while the motors are about to start.
        for moment in ["sign", "count", "arming"] {
            XCTAssert(r.waitForSign(), "\(moment): \(r.said.suffix(3))")
            if moment != "sign" { r.d.gesture(.bothArmsUp) }
            if moment == "count" { r.run(2) }
            if moment == "arming" { XCTAssert(r.run(until: 10) { r.state == .arming }) }
            r.d.touch(true)
            XCTAssert(r.said.last?.contains("Somebody has touched the phone.") ?? false, moment)
            r.d.touch(false)
            // Until the flight controller has confirmed that it does not start the motors any more.
            XCTAssert(r.run(until: moment == "arming" ? 0.5 : 0.01) { r.state == .preflight }, "\(moment): \(r.state)")
            r.run(2)
            r.sign()
            r.run(10)
            XCTAssertEqual(r.state, .preflight)
            XCTAssertEqual(r.d.gates.filter(\.stopsFlight).map(\.id), [.stopSwitch], moment)
            XCTAssert(!r.drone.armed, moment)
        }
        XCTAssert(!r.asked("takeOff"))
        // The finger still lies on the screen when "land now" goes off.
        r.drone.stopRadio.landNow = true
        XCTAssert(r.run(until: 10) { r.state == .ready })
        r.d.begin()
        r.d.touch(true)
        r.run(1)
        r.drone.stopRadio.landNow = false
        r.run(1)
        XCTAssertEqual(r.state, .preflight)
        XCTAssert(r.says("Somebody has a finger on the phone."))
    }

    func testRefusals() throws {
        // The reason comes from the flight controller.
        var r = try rig()
        XCTAssert(r.run(until: 10) { r.state == .ready })
        r.drone.refuses = ["arm"]
        r.d.begin()
        XCTAssert(r.run(until: 20) { r.says("I cannot start.") })
        XCTAssert(r.run(until: 0.5) { r.state == .preflight })
        // It arms, but does not take off: motors off again.
        r = try rig()
        XCTAssert(r.run(until: 10) { r.state == .ready })
        r.drone.refuses = ["takeOff"]
        r.d.begin()
        XCTAssert(r.run(until: 20) { r.says("refused to take off") })
        XCTAssert(r.run(until: 0.2) { !r.drone.armed })
        assertLands(r, within: 1)
        // No answer at all.
        r = try rig()
        XCTAssert(r.run(until: 10) { r.state == .ready })
        r.d.begin()
        XCTAssert(r.run(until: 20) { r.state == .arming })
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
        for pack in Pack.all {
            let r = try rig(pack.drone) { $0.battery = pack.type }
            r.drone.resistance *= 1.7
            XCTAssert(r.run(until: 10) { r.state == .ready })
            r.d.begin()
            XCTAssert(r.run(until: 30) { r.state == .landing }, "\(pack.name) \(r.state)")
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
        r.drone.wind = Vec3(0, 0.5 * r.d.gauge.pack.wind + 1.5, 0)
        XCTAssert(r.run(until: 25) { r.d.cause == .wind }, "\(r.d.wind)")
        assertLands(r)
    }

    // ----------------------------------------------------------------------------------------- failsafes

    /// Something happens, the drone comes back to the person and lands there.
    private func assertComesBack(_ cause: Cause, within seconds: Double, _ r: Rig, file: StaticString = #filePath, line: UInt = #line,
                                 _ happens: (Rig) -> Void) {
        let before = r.said.count
        happens(r)
        XCTAssert(r.run(until: seconds) { r.state != .flying(.shot) && r.state != .flying(.plan) }, "nothing happened: \(r.state)", file: file, line: line)
        XCTAssertEqual(r.d.cause, cause, "\(r.state) \(r.said.suffix(3))", file: file, line: line)
        XCTAssert(r.said.count > before, "it says why", file: file, line: line)
        assertLands(r, file: file, line: line)
    }

    func testWind() throws {
        for pack in Pack.all {
            assertComesBack(.wind, within: 25, try flying(pack.drone) { $0.battery = pack.type }) { $0.drone.wind = Vec3(0, pack.wind + 2.5, 0) }
            // One gust of two seconds.
            let r = try flying(pack.drone) { $0.battery = pack.type }
            r.run(8)
            r.drone.wind = Vec3(0, 1.4 * pack.gust, 0)
            r.run(2.5)
            r.drone.wind = .zero
            r.run(1)
            XCTAssertEqual(r.d.cause, .wind, "\(pack.name) \(r.d.wind.air)")
            assertLands(r)
        }
        // Below the rating it goes on filming.
        let calm = try flying(), fresh = calm.d.gauge.pack.wind - 1
        calm.drone.wind = Vec3(0, fresh, 0)
        calm.run(40)
        XCTAssertEqual(calm.state, .flying(.shot))
        assertClose(calm.d.wind.wind.mean, fresh, 1)
        assertClose(wrapPi(calm.d.wind.direction - radians(-90)), 0, radians(15))
        // Sessions that measure the filming in more wind.
        let brave = try flying()
        brave.d.heedsWindRating = false
        brave.drone.wind = Vec3(0, fresh + 4, 0)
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
        XCTAssertEqual(long.d.cause, .path, "\(long.said.suffix(3))")
        XCTAssert(long.says("The way back along my path is getting long for this battery. I am coming back to land."))
        XCTAssertGreaterThan(try XCTUnwrap(long.d.gauge.secondsToLow), 45, "the battery alone would have allowed more")
        long.say(.stop)
        XCTAssertEqual(long.state, .flying(.hold))
        XCTAssert(long.run(until: 15) { long.state == .flying(.returning) }, "the reason has not gone away")
        assertLands(long)
        // Up and down the same path, or with a return point that follows the person, only the battery counts.
        let short = try fly(.retrace) { now in (0..<40).map { .init(now + 10 * Double($0), speed: 3, heading: $0 % 2 == 0 ? 90 : 270) } }
        XCTAssertEqual(short.d.cause, .battery, "\(short.said.suffix(3))")
        let open = try fly(.open, spiral)
        XCTAssertEqual(open.d.cause, .battery, "\(open.said.suffix(3))")
    }

    func testPhoneFailsafes() throws {
        assertComesBack(.phone, within: 1, try flying()) { $0.d.phone(PhoneStatus(battery: 0.14)) }
        assertComesBack(.phone, within: 1, try flying()) { $0.d.phone(PhoneStatus(heat: .hot)) }
        assertComesBack(.phone, within: 8, try flying()) { $0.d.phone(PhoneStatus(vibration: 14)) }
        for status in [PhoneStatus(battery: 0.04), PhoneStatus(heat: .critical)] {
            let r = try flying()
            r.d.phone(status)
            XCTAssert(r.run(until: 10) { r.state == .landing })
            XCTAssertEqual(r.d.landingCause, .phone)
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
        // Unless something stands so near that it could drift on to it: then as in careful mode, also when it is on its way back already.
        for returns in [false, true] {
            let wall = try flying(walks: 1.4) { $0.obstacles = .open }
            wall.run(35)
            if returns {
                wall.core.neverSettles = true
                wall.say(.comeBack(land: nil))
                wall.run(0.5)
                XCTAssertEqual(wall.state, .flying(.returning))
            }
            wall.core.nearest = 2.2
            wall.f.board.scannerWorks = false
            wall.run(0.9)
            XCTAssert(wall.state.isSteering)
            XCTAssertEqual(wall.drone.lastVelocity?.velocity, .zero, "\(returns)")
            wall.run(1.8)
            XCTAssertEqual(wall.state, .flying(.autopilot), "\(wall.said)")
            XCTAssert(wall.says("The scanner is silent. I cannot see to my sides or behind.") && wall.asked("smartReturn"))
            assertLands(wall)
        }
        // Nor does it wait for a way to its person, or look round for them: it drifts, and nothing shows it where to.
        for isLost in [false, true] {
            let stuck = try flying { $0.obstacles = .open }
            stuck.say(.station(distance: 11, height: 4))
            stuck.run(12)
            if isLost { stuck.core.status = .searching } else { stuck.core.isStuck = true }
            stuck.f.board.scannerWorks = false
            XCTAssert(stuck.run(until: 9) { stuck.state == .flying(.autopilot) }, "\(isLost) \(stuck.said)")
            XCTAssert(stuck.says("The scanner is silent. I am coming back to land.") && stuck.says("I cannot get to you."))
            assertLands(stuck)
        }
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

    /// It drifts with its satellite position, and what ends just below it the scanner sees only now and then.
    func testDoesNotHoverBesideThings() throws {
        let soon = "Something is close beside me, and I drift a little. Send me somewhere else, or I come back and land soon."
        let late = "I have hovered beside something for a minute, and I drift a little. I am coming back to land."
        let waits: [(name: String, begin: (Rig) -> Void)] = [
            ("follow", { _ in }), ("stay", { $0.say(.lookAtMe) }), ("hold", { $0.say(.stop) }),
            ("back", { r in
                r.say(.comeBack(land: false))
                XCTAssert(r.run(until: 20) { r.says("I am back.") })
            }),
        ]
        for drone in Drone.allCases {
            for (name, begin) in waits {
                let r = try flying(drone) { $0.landAfterReturn = false }
                begin(r)
                r.run(8)
                r.core.nearest = r.d.limits.gap + 0.9
                let began = r.f.time
                // It is seen only now and then.
                r.run(1)
                r.core.nearest = nil
                XCTAssert(r.run(until: 50) { r.says(soon) }, "\(drone) \(name)")
                assertClose(r.f.time - began, 45, 0.2, name)
                XCTAssert(r.run(until: 20) { r.says(late) }, "\(drone) \(name)")
                assertClose(r.f.time - began, 60, 0.2, name)
                XCTAssertEqual(r.d.cause, .drift, name)
                assertLands(r)
                XCTAssertEqual(r.said.filter { $0 == soon }.count, 1, name)
            }
        }
        // Nothing is near enough.
        let free = try flying { $0.landAfterReturn = false }
        free.core.nearest = free.d.limits.gap + 1.1
        free.run(100)
        XCTAssertFalse(free.says(soon))
        // It flies somewhere else in time.
        let r = try flying { $0.landAfterReturn = false }
        r.core.nearest = r.d.limits.gap + 0.9
        r.run(50)
        XCTAssert(r.says(soon))
        r.core.nearest = nil
        r.say(.adjust(.farther, 2))
        r.run(60)
        XCTAssertFalse(r.says(late))
        XCTAssertEqual(r.state, .flying(.shot))
        // "Stop" puts it off, but not for long.
        let stops = try flying { $0.landAfterReturn = false }
        stops.core.nearest = stops.d.limits.gap
        XCTAssert(stops.run(until: 62) { stops.says(late) })
        stops.say(.stop)
        stops.run(9)
        XCTAssertEqual(stops.state, .flying(.hold))
        XCTAssert(stops.run(until: 3) { stops.state == .flying(.returning) })
        // On the way it does not count.
        let far = try flying { $0.landAfterReturn = false }
        far.core.nearest = far.d.limits.gap
        far.core.isStuck = true
        far.say(.comeBack(land: false))
        far.run(20)
        XCTAssertFalse(far.says(soon))
    }

    /// By day the ring sees 0.3 m far. That does not replace the scanner. A ring that has been measured to see far enough does.
    func testScannerFailsWithRing() throws {
        for drone in Drone.allCases {
            var r = try flying(drone, walks: 1.4, ring: true) { $0.useAllRoom() }
            r.run(35)
            XCTAssertGreaterThan(r.drone.motion.velocity.horizontal, 0.8)
            r.f.board.scannerWorks = false
            r.run(0.9)
            XCTAssertEqual(r.state, .flying(.shot))
            XCTAssertEqual(r.drone.lastVelocity?.velocity, .zero, "\(drone)")
            r.run(1.8)
            XCTAssertEqual(r.state, .flying(.autopilot), "\(r.said)")
            XCTAssert(r.says("The scanner is silent. I cannot see to my sides or behind.") && r.asked("smartReturn"))
            assertLands(r)
            r = try flying(drone, walks: 1.4, ring: true) {
                $0.useAllRoom()
                $0.ringByDay = 3.5
            }
            r.run(35)
            r.f.board.scannerWorks = false
            r.run(0.9)
            XCTAssertNotEqual(r.drone.lastVelocity?.velocity, .zero, "\(drone)")
            r.run(1.8)
            XCTAssertEqual(r.d.cause, .sensors, "\(r.said)")
            XCTAssert(r.says("An obstacle sensor does not work. I am coming back slowly to land."), "\(r.said)")
            assertLands(r)
        }
    }

    /// The phone's depth camera sees what the camera looks at: a post, 3 m ahead and 1.2 m to the right.
    func testDepthCamera() throws {
        let r = try rig()
        var p = PhoneStatus()
        p.hasDepth = true
        r.d.phone(p)
        r.f.phone.depthReach = 5
        r.f.obstacles = [SimObstacle(north: 3, east: 1.2, radius: 0.1, height: 10)]
        XCTAssert(r.f.takeOff(), "\(r.said)")
        XCTAssertEqual(r.core.limits.depthRange, 4)
        XCTAssertGreaterThan(r.core.reports[.depth] ?? 0, 20)
        let post = (r.core.seen[.depth] ?? []).filter { $0.position.x > 0.7 && $0.position.z < 3.3 }        // not the ground
        XCTAssertGreaterThan(post.count, 3)
        for q in post {
            XCTAssertEqual(q.position.x, 1.2, accuracy: 0.4)
            XCTAssertEqual(q.position.z, 2.9, accuracy: 0.4)
        }
    }

    /// P6: nothing on the drone sees what is above it. In careful mode the owner says how much of the sky is free.
    func testCeiling() throws {
        for (drone, low, wanted) in [(Drone.small, 3.0, 6.0), (.large, 5, 15)] {
            // It stays a metre below the height that its owner calls free, so it has to ask for a metre more than it needs.
            let r = try flying(drone), more = "If the sky is free, say: Dragon, ceiling \(Int(wanted) + 1) metres."
            XCTAssertEqual(r.d.ceiling, low)
            XCTAssertEqual(r.d.sky, drone == .small ? 4 : 7)
            r.say(.station(distance: nil, height: wanted))
            r.run(75)
            assertClose(r.height, low, 0.4)
            XCTAssertEqual(r.said.filter { $0.contains("ceiling") }, ["I am at my ceiling, \(Int(low)) metres above you. \(more)"], "once is enough")
            r.core.events.insert(.blocked)
            r.run(0.1)
            XCTAssertEqual(r.said.last, "Something is in my way. With more height I could try to fly over it. \(more)")
            r.say(.ceiling(wanted + 1))
            XCTAssertEqual(r.said.last, "Ceiling \(Int(wanted) + 1) metres. I stay 1 metre below it, because my own height can be off.")
            r.run(35)
            assertClose(r.height, wanted, 0.5)
            XCTAssertFalse(r.says("I am at my ceiling, \(Int(wanted))"), "it is where it should be")
            r.say(.ceiling(500))
            XCTAssertEqual(r.d.ceiling, r.d.limits.maxHeight)
            XCTAssertEqual(r.said.last, "I fly up to \(Int(r.d.limits.maxHeight)) metres above you, not higher.")
            r.core.events.insert(.blocked)
            r.run(0.1)
            XCTAssertEqual(r.said.last, "Something is in my way.")
            r.say(.land)
            assertLands(r)
            XCTAssertEqual(r.d.ceiling, low, "it belongs to this place")
            XCTAssertEqual(r.d.sky, drone == .small ? 4 : 7)
        }
        // Before the start, from the screen, which shows it. The climb goes no higher.
        let r = try rig()
        XCTAssert(r.run(until: 10) { r.state == .ready })
        r.d.command(.ceiling(3), .screen)
        XCTAssertEqual(r.d.ceiling, 2.5, "no lower than the drone flies")
        XCTAssertFalse(r.says("Ceiling"))
        r.run(0.5)
        XCTAssertEqual(r.d.gates.first { $0.id == .overhead }?.text.contains("Look up yourself: 4 metres above the drone must be free"), true)
        var highest = 0.0
        r.f.eachStep = { [f = r.f, core = r.core] in
            core.seesDrone(f.drone.telemetry.state)
            highest = max(highest, -f.drone.motion.position.z)
        }
        XCTAssert(r.f.takeOff())
        r.run(10)
        XCTAssertLessThan(highest, 2.8)
        XCTAssertGreaterThan(highest, 2.3)
        // Open field: the owner has said more than that.
        let open = try flying { $0.obstacles = .open }
        XCTAssertNil(open.d.ceiling)
        open.say(.ceiling(6))
        XCTAssertEqual(open.said.last, "A ceiling counts only in careful mode.")
        open.say(.station(distance: nil, height: 6))
        open.run(15)
        assertClose(open.height, 6, 0.5)
    }

    /// Its own height can be off. So the app keeps away from the height that the owner has called free, and says so.
    func testStaysBelowTheFreeHeight() throws {
        let stays = { (free: Int, metre: String) in "Ceiling \(free) metres. I stay \(metre) below it, because my own height can be off." }
        for (drone, free, ceiling, says) in [
            (Drone.small, 4.0, 3.0, stays(4, "1 metre")), (.small, 6, 5, stays(6, "1 metre")), (.small, 9, 8, stays(9, "1 metre")),
            (.small, 10, 8, "I fly up to 8 metres above you, not higher."), (.small, 3, 2.5, "I need 3.5 metres of free sky above you. I cannot fly lower than that allows."),
            (.small, 1, 2.5, "I need 3.5 metres of free sky above you. I cannot fly lower than that allows."),
            (.large, 4, 3, stays(4, "1 metre")), (.large, 19, 18, stays(19, "1 metre")), (.large, 20, 18, stays(20, "2 metres")), (.large, 42, 40, stays(42, "2 metres")),
            (.large, 3.5, 3, "I need 4 metres of free sky above you. I cannot fly lower than that allows."),
        ] {
            let r = try rig(drone) { $0.useAllRoom() }
            XCTAssert(r.run(until: 10) { r.state == .ready })
            r.say(.ceiling(free))
            XCTAssertEqual(r.d.ceiling, ceiling, "\(drone) \(free)")
            XCTAssertEqual(r.core.limits.carefulCeiling, ceiling)
            XCTAssertEqual(r.said.last, says)
            XCTAssertGreaterThanOrEqual(r.d.sky ?? 0, ceiling + 1)
        }
        // What it asks for is enough, and not more than it needs.
        for height in stride(from: 1.0, through: 60, by: 0.25) {
            let free = Headroom.needed(for: height)
            XCTAssertGreaterThanOrEqual(free - Headroom.margin(free), height)
            XCTAssertLessThan(free - 1 - Headroom.margin(free - 1), height)
        }
    }

    /// The first flights go over an open, empty place, whatever has been chosen for later.
    func testFirstFlightsAreForTheOpenField() throws {
        let r = try flying { ($0.firstFlights, $0.obstacles) = (true, .careful) }
        XCTAssertNil(r.d.ceiling)
        XCTAssertEqual(r.core.limits.careful, false)
        XCTAssertEqual(r.d.gates.first { $0.id == .sensors }?.text.contains("First flights: only over an open, empty place."), true)
        assertComesBack(.sensors, within: 4, r) { $0.f.board.scannerWorks = false }
        XCTAssert(r.says("The scanner is silent. I am coming back to land."))
        assertLands(r)
        r.run(7)
        var settings = r.d.settings
        settings.firstFlights = false
        r.d.change(settings)
        XCTAssertEqual(r.core.limits.careful, true)
        XCTAssertEqual(r.d.ceiling, 3)
        XCTAssert(r.said.last?.hasPrefix("Careful mode.") == true, "\(r.said.suffix(2))")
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
            $0.say(.ceiling(8))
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

    /// Without the person's looks the core would take the next stranger for them. So the app learns them before it takes off.
    func testLearnsLooksBeforeTheStart() throws {
        let r = try rig(), learning = "Stay in the picture for a moment. I am learning what you look like."
        var last: [Detection] = [], at = 0.0
        r.f.phone.onFrame = { people, _ in (last, at) = (people, r.f.time) }
        (r.f.phone.knowsPeople, r.f.ownerHelps, r.drone.stopRadio.landNow) = (false, false, true)
        XCTAssert(r.run(until: 20) { r.state == .ready })
        r.d.begin()
        r.run(1)
        r.drone.stopRadio.landNow = false
        r.run(6)
        XCTAssertTrue(r.d.isLocked)
        XCTAssertEqual(r.d.startStep, .waitForSign(missing: learning))
        XCTAssertTrue(r.says(learning))
        r.d.gesture(.bothArmsUp)
        XCTAssertEqual(r.d.startStep, .waitForSign(missing: learning))
        r.f.phone.knowsPeople = true
        // Three pictures to learn from, and ten comparisons after them.
        XCTAssertFalse(r.run(until: 1.5) { r.d.startStep == .waitForSign(missing: nil) })
        XCTAssert(r.run(until: 1.5) { r.d.startStep == .waitForSign(missing: nil) })
        // Tapped once more: what was known about somebody else must not count.
        XCTAssertTrue(r.d.select(0, at, last))
        XCTAssertEqual(r.d.startStep, .waitForSign(missing: learning))
        XCTAssert(r.run(until: 3.5) { r.d.startStep == .waitForSign(missing: nil) })
        r.d.gesture(.bothArmsUp)
        XCTAssert(r.run(until: 20) { r.state.isInAir })
        XCTAssertEqual(r.d.mission, .shot(ShotRequest(.follow)))
        XCTAssertFalse(r.says(cannotTell))
        // In the air nobody is chosen any more.
        let locks = r.d.locks
        XCTAssertFalse(r.d.select(0, at, last))
        r.run(20)
        XCTAssertEqual(r.d.locks, locks)
    }

    private let cannotTell = "I cannot tell you apart from others well enough today. I will stay in one place."
    private let notForThat = "I cannot tell you apart from others well enough for that."
    private let noLonger = "I cannot tell you apart from others well enough any more. I stay in one place."

    /// The looks cannot be compared, or everybody looks the same: the drone moves with nobody, whatever was chosen and whatever it is told.
    func testStaysInPlaceWhenItCannotTellPeopleApart() throws {
        for (drone, alike, mission) in [(Drone.small, false, Mission.shot(ShotRequest(.follow))), (.large, false, .plan(.showTime(.large))),
                                        (.small, true, .shot(ShotRequest(.orbitLeft))), (.small, false, .shot(ShotRequest(.stay)))] {
            let r = try rig(drone, walks: drone == .small ? 0.7 : 1.4, others: [SimPerson(Vec3(-900, 0, 0), [.init(0, speed: 0, heading: 180)])])
            (r.f.phone.knowsPeople, r.f.phone.difference, r.f.ownerHelps, r.drone.stopRadio.landNow) = (alike, alike ? 0 : 1, false, true)
            r.d.choose(mission)
            XCTAssert(r.run(until: 20) { r.state == .ready })
            r.d.begin()
            r.run(1)
            r.drone.stopRadio.landNow = false
            XCTAssert(r.run(until: 5) { r.d.isLocked })
            if alike { r.f.phone.people[1].position = Vec3(6, 2.5, 0) }
            XCTAssertFalse(r.run(until: 8) { r.says(self.cannotTell) }, "\(r.said)")
            XCTAssert(r.run(until: 6) { r.says(self.cannotTell) }, "\(r.said)")
            XCTAssertEqual(r.d.mission, .shot(ShotRequest(.stay)))
            // Asked for once more it gets another chance, and no more than that.
            r.say(.shot(ShotRequest(.lead)))
            XCTAssertNotEqual(r.d.startStep, .waitForSign(missing: nil))
            r.sign()
            XCTAssertNotEqual(r.d.startStep, .count(3))
            XCTAssert(r.run(until: 12) { r.d.startStep == .waitForSign(missing: nil) }, "\(r.said)")
            XCTAssertEqual(r.said.filter { $0 == self.cannotTell }.count, 2)
            r.d.gesture(.bothArmsUp)
            XCTAssert(r.run(until: 25) { r.state.isSteering }, "\(r.said.suffix(3))")
            let place = r.drone.motion.position
            r.run(10)
            for intent in [Intent.shot(ShotRequest(.follow)), .adjust(.higher, nil), .station(distance: 6, height: nil), .showTime, .carryOn] {
                let before = r.said.count
                r.say(intent)
                XCTAssertEqual(r.said.dropFirst(before), intent == .carryOn ? ["I am at it."] : [notForThat], "\(intent)")
                XCTAssertEqual(r.state, .flying(.shot))
                XCTAssertEqual(r.d.shot.kind, .stay)
            }
            r.say(.photo)
            XCTAssertEqual(r.f.crew.photos, 1)
            r.run(20)
            XCTAssertLessThan((r.drone.motion.position - place).horizontal, 1, "\(drone) \(r.said.suffix(3))")
            XCTAssertEqual(r.d.subject.status, .tracking, "the camera turns with them")
            XCTAssertFalse(r.says(noLonger))
            r.f.phone.people[0].legs.append(.init(r.f.time, speed: 0, heading: 180))
            r.say(.panorama)
            XCTAssertEqual(r.state, .flying(.panorama))
            r.say(.comeBack(land: true))
            XCTAssertEqual(r.state, .flying(.returning))
            assertLands(r)
        }
    }

    /// In the air: for some time no comparison says that it is still them. The drone stops moving with them, but not while it gives way to something.
    func testStopsMovingAlongWhenItKnowsThePersonNoMore() throws {
        for (mission, busy) in [(Mission.shot(ShotRequest(.follow)), 0.0), (.shot(ShotRequest(.follow)), 5), (.shot(ShotRequest(.follow)), 60),
                                (.plan(FlightPlan(name: "Long", steps: [PlanStep(.shot(ShotRequest(.orbitLeft)), seconds: 60)])), 0)] {
            let r = try flying(mission: mission)
            r.run(5)
            r.f.phone.knowsPeople = false
            let began = r.f.time
            r.run(19)
            XCTAssertFalse(r.says(noLonger))
            if busy > 0 { r.core.flags = .bystander }
            XCTAssert(r.run(until: 30) {
                if r.f.time - began > 19 + busy { r.core.flags = [] }
                return r.says(self.noLonger)
            }, "\(r.said.suffix(3))")
            assertClose(r.f.time - began, busy == 0 ? 20.6 : busy == 5 ? 25.1 : 29.9, 0.8)
            XCTAssertEqual(r.state, .flying(.shot))
            XCTAssertEqual(r.d.shot.kind, .stay)
            r.run(3)
            let place = r.drone.motion.position
            r.run(20)
            XCTAssertLessThan((r.drone.motion.position - place).horizontal, 0.5)
            XCTAssertEqual(r.said.filter { $0 == self.noLonger }.count, 1, "said once")
            r.say(.carryOn)
            XCTAssertEqual(r.said.last, mission == .shot(ShotRequest(.follow)) ? "I am at it." : notForThat)
            r.say(.shot(ShotRequest(.follow)))
            XCTAssertEqual(r.said.last, notForThat)
            // It knows them again.
            r.f.phone.knowsPeople = true
            r.run(4)
            r.say(.shot(ShotRequest(.follow)))
            XCTAssertEqual(r.said.last, "Follow me.")
            r.run(25)
            XCTAssertEqual(r.d.shot.kind, .follow)
        }
        // A bad comparison now and then is no reason.
        let r = try flying()
        for _ in 0..<12 {
            r.f.phone.knowsPeople = false
            r.run(4)
            r.f.phone.knowsPeople = true
            r.run(1)
        }
        XCTAssertFalse(r.says(noLonger))
    }

    /// The core keeps clear of everybody whom it knows from the pictures. So it has to get every one of them, whatever the drone does.
    func testCoreSeesEveryPicture() throws {
        let beside = Vec3(8, 2, 0), r = try rig(others: [SimPerson(beside, [.init(0, speed: 0, heading: 180)])])
        var taken: [Int] = [], seen: [String: Int] = [:], stage = ""
        r.f.phone.onFrame = { people, _ in
            taken.append(people.count)
            if people.count == 2 { seen["\(r.state.name) \(stage) \(r.d.subject.status)", default: 0] += 1 }
        }
        func go(_ name: String, _ seconds: Double) {
            stage = name
            r.run(seconds)
        }
        XCTAssert(r.run(until: 20) { r.state == .ready })
        go("", 1)
        // For a moment the person is alone in the picture, and so chosen.
        r.f.phone.people[1].position.x = -900
        r.d.begin()
        XCTAssert(r.run(until: 10) { r.d.isLocked })
        r.f.phone.people[1].position = beside
        XCTAssert(r.run(until: 30) { r.state.isSteering }, "\(r.said)")
        go("", 5)
        r.say(.lookAtMe)
        go("stay", 5)
        r.say(.stop)
        go("", 5)
        r.say(.showTime)
        go("", 5)
        r.core.status = .lost
        go("lost", 5)
        r.core.status = nil
        r.say(.comeBack(land: true))
        XCTAssert(r.run(until: 60) { r.state == .landed })
        XCTAssertEqual(r.core.pictures, taken)
        for name in ["preflight  idle", "ready  idle", "starting  tracking", "arming  tracking", "takingOff  tracking", "shot  tracking", "shot stay tracking",
                     "hold  tracking", "plan  tracking", "returning lost lost", "returning lost tracking", "landing lost tracking"] {
            XCTAssertGreaterThan(seen[name] ?? 0, 3, "\(name): \(seen)")
        }
    }

    func testSomebodyIsInTheWay() throws {
        let r = try flying(), text = "Somebody is in the way. Holding.", before = r.f.log.count
        func times() -> Int { r.said.filter { $0 == text }.count }
        r.core.flags = .bystander
        r.run(0.3)
        r.core.flags = []
        r.run(1)
        XCTAssertEqual(times(), 0, "a moment")
        r.core.flags = .bystander
        r.run(9.5)
        XCTAssertEqual(times(), 1)
        r.run(20)
        XCTAssertEqual(times(), 3)
        r.core.flags = []
        r.run(1)
        XCTAssertEqual(r.f.log.dropFirst(before).filter { $0.contains("\"bystander\":true") }.count, 2)
        XCTAssertEqual(r.f.log.dropFirst(before).filter { $0.contains("\"bystander\":false") }.count, 2)
        XCTAssertEqual(r.state, .flying(.shot))
        // One reason is enough: neither what it sees nor the way is to blame then.
        let far = try flying(walks: 3) { $0.useAllRoom() }
        (far.core.sightLimit, far.core.flags) = (1.3, .bystander)
        far.run(45)
        far.core.events = .blocked
        far.run(1)
        XCTAssertGreaterThan(far.distance, 10)
        XCTAssert(far.says(text))
        XCTAssertFalse(far.says("Please wait for me.") || far.says("Something is in my way."), "\(far.said)")
        far.core.flags = []
        far.run(1)
        XCTAssert(far.says("I am limited by what I can see. Please wait for me."))
    }

    func testCameraStops() throws {
        let r = try flying(walks: 1.4)
        r.run(30)
        // Whoever walks on when the camera stops is soon somewhere else, but the app has to keep away from where it has seen them last.
        r.f.phone.people[0].legs.append(.init(r.f.time, speed: 0, heading: 90))
        r.run(5)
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
        XCTAssertEqual(r.d.cause, .link, "\(r.state) \(r.said)")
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
            XCTAssert(r.run(until: 15) { r.drone.mode == mode }, "\(r.drone.mode)")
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

    /// P13: no start before the drone hears the stop switch. "Land now" is on from the moment when the battery is plugged in: that also shows that
    /// the switch works.
    func testStartNeedsTheStopSwitch() throws {
        let r = try rig()
        r.f.ownerHelps = false
        r.drone.stopRadio.landNow = false
        r.run(12)
        XCTAssertEqual(r.state, .preflight)
        XCTAssertEqual(r.d.gates.filter(\.stopsFlight).map(\.id), [.stopSwitch])
        r.d.begin()
        XCTAssertEqual(r.said.last, "“Land now” is off. Switch it on, and leave it on as long as your hands are at the drone.")
        r.drone.stopRadio.landNow = true
        XCTAssert(r.run(until: 5) { r.state == .ready })
        XCTAssert(r.says("I see “land now”. The stop switch works."))
        XCTAssert(r.d.gates.first { $0.id == .stopSwitch }?.text.contains("is set to refuse to start the motors") ?? false)
        XCTAssertEqual(r.d.gates.first { $0.id == .flightController }?.state, .good, "it has no other objection")
        // Another one comes up while the flight controller refuses anyway.
        r.drone.complaint = "Compass not calibrated"
        XCTAssert(r.run(until: 5) { r.state == .preflight })
        XCTAssert(r.says("Not ready any more. The compass is disturbed"), "\(r.said.suffix(2))")
        r.drone.complaint = nil
        XCTAssert(r.run(until: 5) { r.state == .ready })

        // Whatever happens to the switch keeps the drone on the ground: before the button, before the sign, and in the last second of the count.
        let faults: [(String, (inout SimDrone.StopRadio) -> Void)] = [
            ("does not hear", { $0.isOn = false }), ("“Motors off” is on", { $0.motorsOff = true }),
            ("not its two switches", { $0.isSetUp = false }), ("without its stop switch", { $0.isFitted = false }),
        ]
        for (text, breaks) in faults {
            r.drone.stopRadio.landNow = true
            XCTAssert(r.run(until: 6) { r.state == .ready }, text)
            breaks(&r.drone.stopRadio)
            XCTAssert(r.run(until: 6) { r.state == .preflight }, text)
            XCTAssert(r.said.last?.contains(text) ?? false, "\(text): \(r.said.suffix(2))")
            r.drone.stopRadio = .init()
            XCTAssert(r.waitForSign(), text)
            breaks(&r.drone.stopRadio)
            XCTAssert(r.run(until: 6) { r.state == .preflight }, text)
            r.drone.stopRadio = .init()
            XCTAssert(r.waitForSign(), text)
            // The flight controller itself needs five seconds to notice that the handset is silent: then the app says it in flight.
            if text == "does not hear" { r.d.cancelStart(); continue }
            r.d.gesture(.bothArmsUp)
            r.run(2.8)
            breaks(&r.drone.stopRadio)
            XCTAssert(!r.run(until: 6) { r.drone.armed }, text)
            XCTAssertEqual(r.state, .preflight, text)
            r.drone.stopRadio = .init()
        }

        // "Land now" on again: the flight stays ready, and it only has to go off once more.
        XCTAssert(r.waitForSign())
        for counts in [false, true] {
            if counts { r.d.gesture(.bothArmsUp) }
            r.run(1)
            r.drone.stopRadio.landNow = true
            r.run(5)
            XCTAssertEqual(r.d.startStep, .stepBack)
            XCTAssert(r.said.last?.contains(counts ? "and I have stopped the count" : "“Land now” is on again. Step back") ?? false, "\(r.said.suffix(2))")
            r.drone.stopRadio.landNow = false
            XCTAssert(r.run(until: 5) { r.d.startStep == .waitForSign(missing: nil) })
        }
        XCTAssert(!r.asked("takeOff"))

        // A new battery, with the switch forgotten.
        r.f.link = false
        r.run(1)
        r.f.link = true
        r.run(6)
        XCTAssertEqual(r.d.gates.first { $0.id == .stopSwitch }?.state, .blocked)
    }

    /// After the landing the app says what to do before anybody touches the drone.
    func testLandNowBeforeGoingToTheDrone() throws {
        let r = try flying()
        r.f.ownerHelps = false
        r.say(.land)
        assertLands(r)
        XCTAssert(r.said.last?.contains("Switch “land now” on before you go to the drone, and unplug its battery before you touch anything else.") ?? false, "\(r.said.suffix(2))")
        r.run(3)
        r.drone.stopRadio.landNow = true
        r.run(0.5)
        XCTAssertEqual(r.said.last, "“Land now” is on. You may go to the drone. Unplug its battery before you touch anything else.")
        // It has come down because of the switch, which is still on.
        let q = try flying()
        q.f.ownerHelps = false
        q.drone.stopRadio.landNow = true
        assertLands(q)
        XCTAssert(q.said.last?.contains("“Land now” is on. You may go to the drone.") ?? false, "\(q.said.suffix(2))")
    }

    /// Used while the motors start: whatever is on its way is not repeated, and the drone does not lift off.
    func testStopSwitchDuringTheStart() throws {
        for moment in ["guided", "homeHere", "arm", "takeOff"] {
            let r = try rig()
            XCTAssert(r.run(until: 20) { r.state == .ready })
            r.d.begin()
            XCTAssert(r.run(until: 20) { r.asked(moment) })
            XCTAssertEqual(r.state, moment == "takeOff" ? .takingOff : .arming)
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
            r.f.ownerHelps = false
            r.d.begin()
            XCTAssertEqual(r.d.startStep, .stepBack)
            XCTAssert(r.says("Take the handset with you and go 30 metres away. Switch “land now” off there: then I count 10 seconds and take off."))
            r.run(60)
            XCTAssertEqual(r.d.startStep, .stepBack, "no timer runs from the touch")
            // The one start without a look at the person. "Land now" stops it, as often as it takes.
            for stops in [true, true, false] {
                let loud = r.f.crew.beeps.count
                r.drone.stopRadio.landNow = false
                XCTAssert(r.run(until: 5) { r.d.startStep == .count(10) }, "\(r.said.suffix(2))")
                r.d.gesture(.bothArmsUp)
                XCTAssert(!r.run(until: stops ? 8.5 : 9.9) { r.asked("guided") || r.asked("arm") })
                XCTAssertEqual(r.f.crew.beeps.count - loud, stops ? 9 : 10)
                r.drone.stopRadio.landNow = stops
                if stops {
                    r.run(6)
                    XCTAssertEqual(r.d.startStep, .stepBack)
                    XCTAssertEqual(r.f.crew.beeps.count - loud, 9)
                }
            }
            var highest = 0.0
            r.f.eachStep = { [f = r.f, core = r.core] in
                core.seesDrone(f.drone.telemetry.state)
                highest = max(highest, -f.drone.motion.position.z)
            }
            XCTAssert(r.run(until: 45) { r.state == .takingOff }, "\(r.state) \(r.said)")
            XCTAssertEqual(r.f.crew.beeps.last, true, "a long tone for the motors")
            let start = r.f.time
            XCTAssert(r.run(until: 45) { r.state == .landing })
            XCTAssertGreaterThan(r.f.time - start, 20)
            XCTAssertLessThan(r.f.time - start, 32)
            let amps = String(format: "%.1f", r.d.gauge.pack.hover.amps), hover = " Hovering takes \(amps) amperes, calculated are \(amps)."
            XCTAssert(r.says("That was the first hop. The swing figure is") && r.says("That is steady.\(hover) Landing."), "\(r.said)")
            assertLands(r)
            XCTAssertNil(r.drone.lastVelocity)
            XCTAssert((1.0...1.5).contains(highest), "\(highest)")
        }
    }

    /// A drone that needs more power than the model says.
    func testHoverCurrent() throws {
        for (power, tooMuch) in [(1.08, false), (1.16, true)] {
            for mission in [Mission.hop, .shot(ShotRequest(.follow))] {
                let r = try rig { $0.firstFlights = mission == .hop }
                r.drone.power = power
                r.d.choose(mission)
                XCTAssert(r.run(until: 20) { r.state == .ready })
                r.d.begin()
                XCTAssert(r.run(until: 90) { r.state == (mission == .hop ? .landing : .flying(.shot)) }, "\(r.said)")
                assertClose(try XCTUnwrap(r.d.gauge.hoverCurrent), r.d.gauge.pack.hover.amps * power, 0.2)
                if mission != .hop { r.run(25) }
                r.say(.land)
                assertLands(r)
                XCTAssertEqual(r.says(Pack.tooMuch), tooMuch, "\(r.said)")
                XCTAssertEqual(r.says("calculated are"), tooMuch || mission == .hop)
            }
        }
    }

    func testFirstHopIsStopped() throws {
        for word in [Intent.stop, .land, .comeBack(land: nil)] {
            let r = try rig { $0.firstFlights = true }
            r.d.choose(.hop)
            XCTAssert(r.run(until: 20) { r.state == .ready })
            r.say(.takeOff)
            XCTAssertEqual(r.d.startStep, .stepBack)
            XCTAssert(r.run(until: 5) { r.d.startStep == .count(10) })
            r.say(.takeOff)
            XCTAssert(r.run(until: 30) { r.height > 1 })
            r.run(5)
            r.say(.shot(ShotRequest(.follow)))
            XCTAssertEqual(r.state, .takingOff)
            r.say(word)
            XCTAssertEqual(r.state, .landing)
            assertLands(r)
        }
    }

    /// What has been chosen for the start without a look at the person does not turn into something else on the way.
    func testFirstHopStaysAHop() throws {
        let r = try rig { $0.firstFlights = true }
        r.f.phone.people = [SimPerson(Vec3(0, 40, 0), [])]
        r.d.choose(.hop)
        XCTAssert(r.run(until: 20) { r.state == .ready })
        r.d.begin()
        XCTAssert(r.run(until: 10) { r.d.startStep == .count(8) })
        r.say(.shot(ShotRequest(.follow)))
        XCTAssertEqual(r.state, .preflight)
        r.run(20)
        XCTAssert(!r.asked("arm"))
        // A finger on the phone and a fault stop the count, too; a moment without satellites makes it begin anew.
        r.f.ownerHelps = false
        r.d.choose(.hop)
        r.drone.stopRadio.landNow = true
        XCTAssert(r.run(until: 5) { r.state == .ready })
        r.d.begin()
        r.run(0.5)
        r.drone.stopRadio.landNow = false
        XCTAssert(r.run(until: 5) { r.d.startStep == .count(5) || r.d.startStep == .count(9) })
        r.drone.satellites = 0
        r.run(3)
        XCTAssertEqual(r.d.startStep, .waitForSign(missing: "No satellite position yet."))
        r.drone.satellites = 17
        XCTAssert(r.run(until: 3) { r.d.startStep == .count(10) })
        r.d.touch(true)
        XCTAssertEqual(r.state, .preflight)
        r.run(20)
        XCTAssert(!r.asked("arm"))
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
        XCTAssert(r.says("It has to come back by itself. Keep away from where I started. Say: Dragon, yes."), "\(r.said.suffix(1))")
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

    /// With mud or a leaf on it, the sensor that looks down says that the drone stands on its legs, high up in the air too.
    func testBlockedHeightSensor() throws {
        // Level flight on the flight controller's own way home, and the pause before its landing.
        for (mode, wanders) in [(FlightMode.returnToLaunch, 1.4), (.smartReturn, 1.4), (.land, 0)] {
            let r = try flying(walks: wanders)
            r.run(45)
            (r.drone.blockedHeight, r.drone.pausesBeforeLanding) = (0.15, 4)
            r.drone.failsafe(mode)
            r.run(5)
            XCTAssertGreaterThan(r.height, 1.5, "\(mode)")
            XCTAssert(r.drone.armed && !r.asked("stopMotors"), "\(mode)")
            // It lands all the same, and nobody takes it for a drone whose motors have stopped in the air.
            assertLands(r)
        }
    }

    /// P7: the phone hangs level before the drone comes down.
    func testCradleIsLevelForTheLanding() throws {
        let r = try flying()
        r.say(.ceiling(8))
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

    /// From far above, the person may be lower than the cradle can look: that is no fault. What has been measured on the cradle counts.
    func testLooksDownAsFarAsTheCradleGoes() throws {
        for lowest in [-70.0, -55] {
            let r = try rig(.large) {
                $0.obstacles = .open
                $0.useAllRoom()
            }
            r.drone.cameraRange = radians(lowest)...radians(30)
            XCTAssert(r.f.takeOff(.shot(ShotRequest(.rocket))))
            assertClose(degrees(r.core.limits.cameraRange.lowerBound), lowest, 1e-6)
            assertClose(degrees(r.core.limits.cameraRange.upperBound), 30, 1e-6)
            var least = 0.0
            XCTAssertFalse(r.run(until: 20) {
                least = min(least, degrees(r.d.wantedElevation))
                return r.state != .flying(.shot)
            }, "\(r.said.suffix(2))")
            XCTAssertGreaterThan(r.height, 35)
            assertClose(least, lowest, 0.1)
        }
    }

    /// P8: near the ground the drone finds its place without satellites, so it goes there while they are weak.
    func testLowWithoutSatellites() throws {
        for (drone, low) in [(Drone.small, 4.0), (.large, 9)] {
            let r = try flying(drone)
            r.say(.ceiling(30))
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
        XCTAssert(refused.run(until: 20) { refused.says("It does not accept this place as its take-off point.") })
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
        // "Nothing heard yet" is not "on".
        XCTAssertNil(r.drone.telemetry.stopSwitchNow(r.f.time))
        r.d.begin()
        XCTAssertEqual(r.state, .preflight)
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
            XCTAssert(r.run(until: 30) { r.d.cause == .wind }, "\(drone) \(r.d.wind)")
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

    /// One step without a command is no lost core: nothing is sent for it, and the flight goes on.
    func testCoreMissesAStep() throws {
        let r = try flying(walks: 1.4)
        r.run(32)
        let said = r.said.count
        var sent: [Double] = []
        r.f.eachStep = { [weak core = r.core] in
            core?.seesDrone(r.drone.telemetry.state)
            if let t = r.drone.lastVelocity?.time, t != sent.last { sent.append(t) }
        }
        r.run(1)
        r.core.blanks = 1
        r.run(1)
        assertClose(zip(sent, sent.dropFirst()).map { $1 - $0 }.max() ?? 0, 0.1, 0.011)     // instead of 0.05
        XCTAssertEqual(r.state, .flying(.shot))
        XCTAssertEqual(r.said.count, said, "\(r.said.suffix(3))")
        XCTAssertGreaterThan(r.drone.motion.velocity.horizontal, 0.8)
    }

    /// The core, or the app itself, does not believe the sensor that looks down. The flight goes on.
    func testHeightSensorIsDoubted() throws {
        let text = "The height sensor is not working. Please land and clean it."
        let r = try flying()
        r.core.events = .heightDoubted
        r.run(1)
        r.core.events = .heightDoubted
        r.run(1)
        XCTAssertEqual(r.said.filter { $0 == text }.count, 1)
        XCTAssertEqual(r.state, .flying(.shot))
        let q = try flying()
        q.run(2)
        XCTAssert(!q.says(text))
        q.drone.blockedHeight = 0.15
        q.run(0.8)
        XCTAssert(!q.says(text), "it may be the top of a hedge")
        q.run(1)
        XCTAssert(q.says(text))
        XCTAssertNil(q.drone.telemetry.state?.heightAboveGround)
        XCTAssertEqual(q.state, .flying(.shot))
        q.say(.land)
        assertLands(q)
    }

    /// A newer core may tell something that this app does not know.
    func testUnknownEventsAreLogged() throws {
        let r = try flying()
        let before = r.f.log.count
        (r.core.events, r.core.seesNoWay) = (CoreCommand.Events(rawValue: 1 << 30 | 1 << 9), false)
        r.run(1)
        XCTAssertEqual(r.f.log.dropFirst(before).filter { $0.contains("\"core\"") }.count, 1, "\(r.f.log.suffix(8))")
        XCTAssert(r.f.log.contains { $0.contains("\"events\":\(1 << 30 | 1 << 9)") })
        XCTAssertEqual(r.state, .flying(.shot))
    }

    // ------------------------------------------------------------------------------- the person, the voice

    func testLostPersonIsFoundAgain() throws {
        let r = try flying()
        r.core.status = .lost
        r.run(0.2)
        XCTAssertEqual(r.d.cause, .lost)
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
            XCTAssertEqual(r.state, profile == .land ? .flying(.hold) : .flying(.autopilot))
            XCTAssert(r.says("I cannot find you."))
            XCTAssertEqual(r.asked("smartReturn"), profile == .retrace)
            assertLands(r)
        }
    }

    /// Out of sight for the whole path: the core gives the plan up as soon as the next step needs the person. Found again, the plan goes on with
    /// that step, not with the path.
    func testPersonLostOnAPath() throws {
        let path = PlanStep(.path(PlanPath(points: [.init(GeoPoint(latitude: 40.00005, longitude: -100), height: 3)], speed: 1, aim: .ahead)))
        let r = try flying(mission: .plan(FlightPlan(name: "Look", steps: [
            PlanStep(.shot(ShotRequest(.follow)), seconds: 5), path, PlanStep(.shot(ShotRequest(.orbitLeft)), seconds: 8, recording: .photos),
        ])))
        XCTAssert(r.run(until: 20) { r.d.planStep == 1 }, "\(r.said)")
        let photos = r.f.crew.photos
        r.core.status = .lost
        XCTAssert(r.run(until: 20) { r.state == .flying(.returning) }, "\(r.said)")
        XCTAssertFalse(r.says("Orbit left."))
        r.run(3)
        r.core.status = nil
        XCTAssert(r.run(until: 20) { r.state == .flying(.plan) }, "\(r.said)")
        r.run(0.3)
        XCTAssertEqual(r.d.planStep, 2)
        XCTAssertEqual(r.said.last, "Orbit left.")
        XCTAssert(r.run(until: 12) { r.says("The plan is finished.") })
        XCTAssertGreaterThan(r.f.crew.photos, photos)
        XCTAssertEqual(r.said.filter { $0 == "Orbit left." }.count, 1)
    }

    func testPersonLostInAPlan() throws {
        let r = try flying(mission: .plan(.showTime(.small)))
        r.core.status = .lost
        r.run(0.3)
        XCTAssertEqual(r.state, .flying(.returning))
        XCTAssertEqual(r.d.cause, .lost)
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

    /// The person is in the picture, but the core's sensors do not show it a way.
    func testNoWayInSight() throws {
        let r = try flying(mission: .plan(.showTime(.small)))
        r.core.seesNoWay = true
        r.run(0.2)
        XCTAssertEqual(r.d.cause, .plan)
        XCTAssert(r.says("I do not see how to go on with the plan. I am coming back to you."))
        XCTAssert(r.run(until: 5) { r.says("I do not see a way to you.") }, "\(r.said)")
        XCTAssertEqual(r.state, .flying(.autopilot))
        XCTAssert(!r.says("I cannot find you.") && !r.says("I have lost you."))
        assertLands(r)
        // It opens again: back to the person, and down.
        let short = try flying(mission: .plan(.showTime(.small)))
        short.core.seesNoWay = true
        XCTAssert(short.run(until: 1) { short.state == .flying(.returning) })
        short.core.seesNoWay = false
        assertLands(short)
        XCTAssert(short.says("I am back. Landing."), "\(short.said)")
    }

    /// From high up most of the way back leads down, and in careful mode slowly, because only the height sensor looks there.
    func testComesDownFromHighUp() throws {
        let r = try flying(.large) { $0.useAllRoom() }
        r.say(.ceiling(42))
        r.say(.station(distance: 18, height: 40))
        XCTAssert(r.run(until: 60) { r.height > 39 }, "\(r.said)")
        r.say(.comeBack(land: true))
        XCTAssert(r.run(until: 120) { r.state == .landing }, "\(r.said)")
        XCTAssertEqual(r.d.landingCause, .asked)
        XCTAssert(!r.says("I cannot get to you."), "\(r.said)")
    }

    /// Somebody walks on while the drone comes back. The core may never call that an arrival, but it is one.
    func testComesBackToSomebodyWhoWalksOn() throws {
        for drone in Drone.allCases {
            var r = try flying(drone, walks: 1.4) { $0.useAllRoom() }
            r.core.neverSettles = true
            r.run(30)
            r.say(.comeBack(land: nil))
            XCTAssert(r.run(until: 60) { r.state == .landing }, "\(r.said)")
            XCTAssertEqual(r.d.landingCause, .asked, "\(r.said)")
            XCTAssert(r.says("I am back. Landing. Keep your distance."))
            assertLands(r)
            // Lost for a while: beside them again it goes on filming.
            r = try flying(drone, walks: 1.4) { $0.useAllRoom() }
            r.core.neverSettles = true
            r.run(30)
            r.core.status = .lost
            XCTAssert(r.run(until: 5) { r.state == .flying(.returning) }, "\(r.said)")
            r.core.status = nil
            XCTAssert(r.run(until: 60) { r.state != .flying(.returning) }, "\(r.said)")
            XCTAssertEqual(r.state, .flying(.shot), "\(r.said)")
            XCTAssert(r.says("I have found you."))
        }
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
        XCTAssertEqual(r.d.cause, .voice)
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
            XCTAssertGreaterThan(r.drone.homes.count, 3)
            // P9: small steps, always at the height of the take-off point.
            XCTAssert(zip([.zero] + r.drone.homes, r.drone.homes).allSatisfy { ($1 - $0).horizontal <= 9.3 }, "\(r.drone.homes)")
            XCTAssert(r.drone.homes.allSatisfy { abs($0.z) < 1e-6 })
            // The app dies: the flight controller comes down near the person, not on them.
            let person = r.f.phone.people[0].position, behind = r.distance
            XCTAssertGreaterThan(person.horizontal, 40)
            r.f.appRuns = false
            r.run(60)
            XCTAssert(!r.drone.armed)
            let there = try XCTUnwrap(r.drone.landedAt)
            // The return point lies on the drone's own path, and moves on before it is much farther back than the drone.
            XCTAssertLessThan((there - person).horizontal, behind + HomeMover.behind + 2)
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
        XCTAssert(r.run(until: 20) { r.says("It does not take the settings for this flight.") })
        XCTAssert(!r.asked("arm"))
        // Refused later: they go back.
        r = try rig { $0.use(.land) }
        XCTAssert(r.run(until: 10) { r.state == .ready })
        r.drone.refuses = ["arm"]
        r.d.begin()
        XCTAssert(r.run(until: 20) { r.says("I cannot start.") })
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
            // Without a camera the drone flies on for some seconds, and may then be where it has seen the person last.
            r.f.phone.people[0].legs.append(.init(r.f.time, speed: 0, heading: 90))
            r.run(5)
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
        for (happens, text) in [({ $0.f.board.scannerWorks = false }, "I cannot see to my sides or behind. I land where I am. Step aside!"),
                                ({ $0.f.phone.works = false }, "The camera has stopped. I land where I am. Step aside!")] as [((Rig) -> Void, String)] {
            let r = try walk(happens)
            let asked = r.drone.requests.count
            XCTAssert(r.run(until: 15) { r.state == .landing })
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
                                         .panorama, .showTime, .next, .carryOn, .adjust(.closer, 3), .adjust(.higher, 2), .station(distance: 9, height: nil), .land, .lookAtMe, .photo, .ceiling(7)]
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
