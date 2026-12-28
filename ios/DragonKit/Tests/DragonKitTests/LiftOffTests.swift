import DragonSim
import XCTest
@testable import DragonKit

/// From the start of the motors until the drone hovers. Once the app has asked for the take-off it has a drone that may be in the air, whatever
/// becomes of the answer, and the flight controller stops the motors on request only as long as it has not lifted off.
final class LiftOffTests: FlightTestCase {
    private final class Count { var seconds = 0.0 }

    /// From now on: for how long the motors run while the app believes that it is on the ground, or has put the settings of the flight away.
    private func leftAlone(_ r: Rig) -> Count {
        let count = Count()
        r.f.eachStep = { [f = r.f, core = r.core] in
            core.seesDrone(f.drone.telemetry.state)
            if f.drone.armed, !f.director.state.isInAir || f.checker.values.isEmpty { count.seconds += 0.01 }
        }
        return count
    }

    /// The app has just asked for the take-off.
    private func asksForTakeOff(_ drone: Drone = .small, _ prepare: (SimDrone) -> Void) throws -> Rig {
        let r = try rig(drone)
        XCTAssert(r.run(until: 10) { r.state == .ready })
        prepare(r.drone)
        r.d.begin()
        XCTAssert(r.run(until: 20) { r.asked("takeOff") }, "\(r.said)")
        return r
    }

    /// The answer to the take-off is late, and somebody calls it off meanwhile, on the ground or in the air.
    func testCalledOffBeforeTheAnswer() throws {
        let ways: [(name: String, act: (Rig) -> Void)] = [
            ("stop", { $0.say(.stop) }), ("land", { $0.say(.land) }), ("arms crossed", { $0.d.gesture(.armsCrossed) }), ("arms out", { $0.d.gesture(.armsOut) }),
            ("touch", { $0.d.touch(true) }),
        ]
        for drone in Drone.allCases {
            for (name, act) in ways {
                for (seconds, isUp) in [(0.1, false), (2.0, true)] {
                    let r = try asksForTakeOff(drone) { $0.lostAnswers["takeOff"] = .noAnswer }, count = leftAlone(r), what = "\(drone) \(name) after \(seconds) s"
                    r.run(seconds)
                    XCTAssertEqual(r.height > 0.5, isUp, what)
                    act(r)
                    if name == "touch", isUp {
                        // The quickest way to get the propellers away from a hand is up.
                        XCTAssertEqual(r.state, .takingOff, what)
                    } else {
                        XCTAssertEqual(r.state, .landing, "\(what): \(r.said.suffix(2))")
                        if !isUp { XCTAssert(r.run(until: 0.2) { !r.drone.armed } && r.height < 0.1, "\(what): \(r.height) m") }
                    }
                    assertLands(r, within: 30)
                    XCTAssertEqual(count.seconds, 0, accuracy: 0.001, what)
                    XCTAssertEqual(r.drone.requests.filter { $0.what == "takeOff" }.count, 1)
                    r.run(10)
                    XCTAssertEqual(r.f.checker.values, [:], what)
                }
            }
        }
    }

    /// It climbs, but nobody has told the app: with such a link it had better not fly.
    func testTakeOffIsNotAnswered() throws {
        for drone in Drone.allCases {
            let r = try asksForTakeOff(drone) { $0.lostAnswers["takeOff"] = .noAnswer }, count = leftAlone(r)
            XCTAssert(r.run(until: 5) { r.state == .landing }, "\(r.state) \(r.said.suffix(2))")
            XCTAssertGreaterThan(r.height, 1)
            XCTAssert(r.says("The flight controller does not answer. I am landing."), "\(r.said)")
            assertLands(r, within: 30)
            XCTAssertEqual(count.seconds, 0, accuracy: 0.001)
        }
    }

    /// Only the first answers were lost. The flight controller refuses the command that the app has repeated, because it is climbing.
    func testRepeatedTakeOffIsRefused() throws {
        for drone in Drone.allCases {
            let r = try asksForTakeOff(drone) { $0.lostAnswers["takeOff"] = .refused(4) }, count = leftAlone(r)
            XCTAssert(r.run(until: 20) { r.state == .flying(.shot) }, "\(r.state) \(r.said.suffix(2))")
            XCTAssert(!r.says("refused"))
            r.say(.land)
            assertLands(r)
            XCTAssertEqual(count.seconds, 0, accuracy: 0.001)
        }
    }

    /// Its motors pull, but something holds it. The flight controller believes that it flies then, and whoever goes to the drone must not hear that the
    /// motors stand still before they do.
    func testHeldOnTheGround() throws {
        for noticesLanding in [true, false] {
            let r = try asksForTakeOff { $0.isHeld = true }, count = leftAlone(r)
            r.drone.noticesLanding = noticesLanding
            XCTAssert(r.run(until: 30) { r.says("I could not lift off.") }, "\(r.state)")
            XCTAssert(r.drone.armed && !r.says("motors have stopped"))
            XCTAssertEqual(r.state, .landing)
            XCTAssert(r.run(until: 6) { !r.drone.armed })
            XCTAssert(!r.says("motors have stopped"))
            assertLands(r, within: 2)
            XCTAssert(r.said.last?.hasPrefix("The motors have stopped. Switch “land now” on") ?? false, "\(r.said.suffix(2))")
            XCTAssertEqual(count.seconds, 0, accuracy: 0.001)
        }
    }

    /// Motors that stop in the climb, or on the way down, are no landing.
    func testMotorsStopInTheAir() throws {
        for isLanding in [false, true] {
            let r = try asksForTakeOff { _ in }
            XCTAssert(r.run(until: 5) { r.height > 1.5 })
            if isLanding { r.say(.land) }
            r.drone.stopMotors()
            XCTAssert(r.run(until: 1) { r.state.name.hasPrefix("fault") }, "\(r.state)")
            XCTAssert(r.said.last?.hasPrefix("The motors have stopped in the air. Switch “land now” on") ?? false, "\(r.said.suffix(2))")
        }
    }

    /// The command has arrived, and the link breaks before its answer.
    func testLinkIsLostAtTheTakeOff() throws {
        for drone in Drone.allCases {
            let r = try asksForTakeOff(drone) { $0.lostAnswers["takeOff"] = .noAnswer }
            r.run(0.1)
            r.f.link = false
            XCTAssertEqual(r.state, .flying(.autopilot))
            XCTAssert(r.said.last?.hasPrefix("I have lost the connection to the flight controller.") ?? false, "\(r.said.suffix(2))")
            r.run(2)
            r.f.link = true
            XCTAssertGreaterThan(r.height, 1)
            XCTAssert(r.run(until: 5) { r.state.isSteering }, "\(r.state) \(r.said.suffix(2))")
            r.say(.land)
            assertLands(r)
        }
    }

    /// Before that command the drone stands on the ground, but its motors may run already. The start is over when they stand still.
    func testMotorsStopBeforeTheTakeOff() throws {
        for (name, lands) in [("obeys", false), ("answer lost", false), ("refuses", true)] {
            let r = try rig()
            XCTAssert(r.waitForSign())
            r.d.gesture(.bothArmsUp)
            XCTAssert(r.run(until: 20) { r.drone.armed })
            if name == "answer lost" { r.drone.lostAnswers["disarm"] = .noAnswer }
            if name == "refuses" { r.drone.refuses = ["disarm"] }
            XCTAssertEqual(r.state, .arming)
            r.d.touch(true)
            XCTAssertEqual(r.said.last, "Somebody has touched the phone. I am not taking off.")
            XCTAssertEqual(r.state, .arming, "the motors may still run")
            let heard = r.said.count
            r.say(.stop)
            r.d.touch(false)
            XCTAssertEqual(r.said.count, heard, "it is at it")
            XCTAssert(r.run(until: 2.5) { r.state == (lands ? .landing : .preflight) }, "\(name): \(r.state)")
            XCTAssertEqual(r.drone.armed, lands, name)
            XCTAssertEqual(r.said.last, lands ? "My motors are still running. Stay away from me." : "The motors have stopped.", name)
            XCTAssertEqual(r.asked("land"), lands, name)
            if lands { assertLands(r, within: 5) }
            r.run(10)
            XCTAssertEqual(r.f.checker.values, [:], name)
            XCTAssert(!r.asked("takeOff"), name)
        }
    }

    /// However it has come about: a drone that flies is not left to an app that believes it on the ground.
    func testFlyingDroneIsNoticed() throws {
        for name in ["preflight", "starting", "landed", "fault"] {
            let r = try rig()
            switch name {
            case "preflight":
                r.d.confirmRemoteID(false)
                r.run(10)
            case "starting": XCTAssert(r.waitForSign())
            default:
                XCTAssert(r.f.takeOff())
                if name == "fault" { r.drone.stopMotors() } else { r.say(.land) }
                XCTAssert(r.run(until: 30) { !r.state.isInAir })
            }
            r.f.ownerHelps = false
            XCTAssert(r.state.name.hasPrefix(name), r.state.name)
            // Somebody else starts it, for example with a laptop.
            r.drone.stopRadio.landNow = false
            r.run(0.5)
            r.drone.setMode(.guided) { _ in }
            r.drone.arm { _ in }
            r.run(1.5)
            XCTAssert(r.drone.armed, name)
            if name != "fault" {
                XCTAssert(!r.state.isInAir, "\(name): the motors run, but on the ground: \(r.state)")
                r.drone.takeOff(to: 3) { _ in }
            }
            XCTAssert(r.run(until: 3) { r.state == .flying(.hold) }, "\(name): \(r.state)")
            XCTAssertEqual(r.said.last, "I am in the air after all and hold the position.", name)
            r.run(5)
            XCTAssertEqual(r.state, .flying(.hold), "\(name): \(r.said.suffix(2))")
            r.say(.land)
            assertLands(r)
        }
    }

    /// "Land" and "stop" count for motors that run on the ground, whoever has started them.
    func testLandStopsRunningMotors() throws {
        for word in [Intent.land, .stop] {
            let r = try rig()
            XCTAssert(r.run(until: 10) { r.state == .ready })
            r.say(word)
            XCTAssertEqual(r.said.last, "I am on the ground.")
            r.f.ownerHelps = false
            r.drone.stopRadio.landNow = false
            r.run(0.5)
            r.drone.setMode(.guided) { _ in }
            r.drone.arm { _ in }
            r.run(1.5)
            XCTAssert(r.drone.armed)
            r.say(word)
            assertLands(r, within: 3)
        }
    }
}
