import DragonSim
import XCTest
@testable import DragonKit

/// Flights that end without anybody having asked for it: everybody is warned first, and the drone comes down on nobody whom it sees.
final class DepartureTests: FlightTestCase {
    private let warning = "I land where I am. Step aside!", below = "You are right below me. Step aside, or tell me to land."
    private let inTheWay = "You are in my way. Step aside, and away from where I started."

    /// A walk among obstacles, on which the drone lands where it is when it cannot come back. The scanner fails, and the person walks up to it until
    /// they stand below.
    private func standsBelow(_ drone: Drone = .small, _ profile: ReturnProfile = .land) throws -> Rig {
        let r = try flying(drone) { $0.use(profile) }
        r.f.board.scannerWorks = false
        walk(r, to: r.drone.motion.position + Vec3(0.3, 0.2, 0))
        return r
    }

    /// The person walks to the place where the drone has started, and it gives way to the other side. Then its scanner fails.
    private func standsAtTheStart(_ drone: Drone) throws -> Rig {
        let r = try flying(drone)
        walk(r, to: .zero)
        XCTAssert(r.run(until: 15) { r.f.phone.people[0].position.horizontal < 0.3 })
        r.run(3)
        // Not so near that there would be no time to wait.
        r.core.nearest = r.d.limits.gap + 2.1
        r.f.board.scannerWorks = false
        XCTAssert(r.run(until: 4) { r.says(self.inTheWay) }, "\(r.distance) \(r.said.suffix(2))")
        XCTAssert(r.says("The scanner is silent. I cannot see to my sides or behind. \(inTheWay)"))
        return r
    }

    /// The person walks somewhere and stays there.
    private func walk(_ r: Rig, to place: Vec3) {
        let way = place - r.f.phone.people[0].position, heading = degrees(atan2(way.y, way.x))
        r.f.phone.people[0].legs = [.init(r.f.time, speed: 1.4, heading: heading), .init(r.f.time + way.horizontal / 1.4, speed: 0, heading: heading)]
    }

    private func count(_ r: Rig, _ text: String) -> Int { r.said.filter { $0.contains(text) }.count }

    func testWarningBeforeEveryLandingThatNobodyHasAskedFor() throws {
        let causes: [(says: String, cause: Cause, happens: (Rig) -> Void)] = [
            ("The phone is almost empty.", .phone, { $0.d.phone(PhoneStatus(battery: 0.04)) }),
            ("The phone is too hot.", .phone, { $0.d.phone(PhoneStatus(heat: .critical)) }),
            ("The scanner is silent.", .sensors, { $0.f.board.scannerWorks = false }),
            ("The camera has stopped.", .phone, { $0.f.phone.works = false }),
            ("I cannot find you.", .lost, { $0.core.status = .lost }),
            ("I do not know where to fly.", .link, { $0.core.isDumb = true }),
        ]
        for (text, cause, happens) in causes {
            let r = try flying { $0.use(.land) }
            happens(r)
            XCTAssert(r.run(until: 40) { r.says(self.warning) }, "\(text) \(r.said.suffix(2))")
            XCTAssert(r.said.last?.contains(text) == true, "\(r.said.suffix(2))")
            let began = r.f.time, place = r.drone.motion.position
            XCTAssertEqual(r.state, .flying(.hold), text)
            XCTAssertFalse(r.asked("land"), text)
            XCTAssert(r.run(until: 12) { r.state == .landing }, "\(text) \(r.state)")
            XCTAssertGreaterThanOrEqual(r.f.time - began, 5, text)
            XCTAssertEqual(r.f.crew.beeps, [false, false, false], text)
            XCTAssertLessThan((r.drone.motion.position - place).length, 0.5, "\(text) It stands still meanwhile.")
            XCTAssertEqual(r.d.cause, cause, text)
            assertLands(r)
            XCTAssertEqual(count(r, warning), 1, text)
        }
        // The flight controller has it, and nobody has said a word for a minute.
        let r = try flying { $0.use(.land) }
        r.drone.failsafe(.brake)
        XCTAssert(r.run(until: 70) { r.says("Nobody tells me what to do. \(self.warning)") })
        r.run(4.9)
        XCTAssertEqual(r.drone.mode, .brake)
        assertLands(r)
        XCTAssertEqual(r.f.crew.beeps.count, 3)
    }

    /// Whoever asks for it knows where the drone is.
    func testLandAtOnceWhenAsked() throws {
        let orders: [(Director) -> Void] = [{ $0.command(.land, .voice) }, { $0.gesture(.armsCrossed) }]
        for order in orders {
            for isBelow in [false, true] {
                let r = isBelow ? try standsBelow() : try flying { $0.use(.land) }
                r.f.board.scannerWorks = false
                XCTAssert(r.run(until: 20) { r.says(isBelow ? self.below : self.warning) })
                r.run(isBelow ? 20 : 1)
                XCTAssertEqual(r.state, .flying(.hold))
                order(r.d)
                XCTAssertEqual(r.state, .landing)
                XCTAssertEqual(r.d.landingCause, .asked)
                let tones = r.f.crew.beeps.count
                assertLands(r)
                XCTAssertEqual(r.f.crew.beeps.count, tones, "no warning any more")
            }
        }
    }

    func testStaysUpWhileSomebodyIsBelow() throws {
        for drone in Drone.allCases {
            let r = try standsBelow(drone)
            XCTAssert(r.run(until: 20) { r.says(self.below) }, "\(r.said.suffix(2))")
            let height = r.height
            r.run(60)
            XCTAssertEqual(r.state, .flying(.hold))
            XCTAssertFalse(r.asked("land"))
            XCTAssertEqual(r.d.activity, "Waiting for you to step aside")
            assertClose(r.height, height, 0.3)
            XCTAssert((5...6).contains(count(r, below)), "\(count(r, below)) times")
            XCTAssertGreaterThanOrEqual(r.f.crew.beeps.count, 3 * count(r, below) - 3)
            // They step aside.
            walk(r, to: r.drone.motion.position + Vec3(0, r.d.footprint + 2, 0))
            let free = "I see nobody below me now. \(warning)"
            XCTAssert(r.run(until: 10) { r.says(free) }, "\(r.said.suffix(2))")
            XCTAssertGreaterThan(r.distance, r.d.footprint - 0.3)
            r.run(4.9)
            XCTAssertEqual(r.state, .flying(.hold))
            XCTAssertEqual(r.d.activity, "Landing in a moment")
            assertLands(r)
            XCTAssertGreaterThan(r.distance, r.d.footprint)
        }
    }

    func testSomebodyComesBelowDuringTheWarning() throws {
        let r = try flying { $0.use(.land) }
        r.d.phone(PhoneStatus(battery: 0.04))
        r.run(0.2)
        XCTAssert(r.says("The phone is almost empty. \(warning)"))
        r.f.board.scannerWorks = false      // or it would give way
        walk(r, to: r.drone.motion.position)
        XCTAssert(r.run(until: 5) { r.says(self.below) })
        r.run(30)
        XCTAssertEqual(r.state, .flying(.hold))
        r.say(.land)
        assertLands(r)
    }

    /// Without its scanner the drone drifts on to what is beside it. Dragon-S has three seconds to go down and Dragon-L ten, whoever is in the way home.
    func testDoesNotWaitBesideWhatItDoesNotSee() throws {
        for (drone, limit) in [(Drone.small, 3.0), (.large, 10.0)] {
            for isWalk in [true, false] {
                let r = try flying(drone) { $0.use(isWalk ? .land : .retrace) }
                if !isWalk {
                    walk(r, to: .zero)
                    r.run(12)
                }
                r.core.nearest = r.d.limits.gap + 1.9
                r.run(1)
                r.f.board.scannerWorks = false
                let failed = r.f.time, name = "\(drone) \(isWalk)"
                XCTAssert(r.run(until: 20) { r.asked("land") }, "\(name) \(r.said.suffix(2))")
                XCTAssertLessThan(r.f.time - failed, limit, name)
                XCTAssertEqual(r.said.filter { $0.contains(warning) }, ["The scanner is silent. \(warning)"], name)
                XCTAssertFalse(r.asked("smartReturn") || r.says(inTheWay), name)
                XCTAssertEqual(r.d.cause, .sensors)
                // Dragon-S warns while it comes down, and is no nearer than 1.5 metres to anybody.
                XCTAssertEqual(r.f.crew.beeps.count, drone == .small ? 0 : 3, name)
                assertLands(r)
                XCTAssertEqual(r.f.crew.beeps, [false, false, false], name)
                XCTAssertGreaterThan(r.distance, r.d.footprint)
            }
            // Even then it does not come down on anybody. (It could not get out of their way.)
            let r = try flying(drone) { $0.use(.land) }
            (r.core.isStuck, r.core.nearest) = (true, r.d.limits.gap)
            walk(r, to: r.drone.motion.position + Vec3(0.3, 0.2, 0))
            r.run(10)
            r.f.board.scannerWorks = false
            r.run(20)
            XCTAssertEqual(r.said.filter { $0.contains("The scanner is silent.") }, ["The scanner is silent. \(below)"])
            XCTAssertFalse(r.asked("land"), "\(drone)")
        }
    }

    /// Out of the picture is not out of the way.
    func testSomebodyBelowGoesOutOfSight() throws {
        let r = try standsBelow()
        XCTAssert(r.run(until: 20) { r.says(self.below) })
        r.run(3)
        r.f.phone.seesPeople = false
        let free = "I see nobody below me now. \(warning)"
        r.run(29)
        XCTAssertFalse(r.says(free) || r.asked("land"))
        XCTAssert(r.run(until: 3) { r.says(free) })
        r.run(4.9)
        XCTAssertEqual(r.state, .flying(.hold))
        assertLands(r)
    }

    /// The stop switch and the flight controller's own landing do not wait for anybody.
    func testWhatEndsTheWaitingWithoutTheApp() throws {
        let stop = try standsBelow()
        XCTAssert(stop.run(until: 20) { stop.says(self.below) })
        stop.drone.stopRadio.landNow = true
        stop.run(1)
        XCTAssertEqual(stop.drone.mode, .land)
        assertLands(stop)
        XCTAssertFalse(stop.asked("land"))

        let battery = try standsBelow()
        XCTAssert(battery.run(until: 20) { battery.says(self.below) })
        battery.run(5)
        let tones = battery.f.crew.beeps.count
        battery.drone.failsafe(.land)
        battery.run(1)
        XCTAssertEqual(battery.state, .flying(.autopilot))
        XCTAssert(battery.says("The flight controller has taken over and is landing by itself."))
        assertLands(battery)
        XCTAssertGreaterThanOrEqual(battery.f.crew.beeps.count, tones + 3, "it warns all the same")
        XCTAssertFalse(battery.asked("land"))
    }

    /// The way back to the person ends in a landing, too. When they have asked for it there is no second warning.
    func testLandingAfterTheWayBack() throws {
        for asked in [true, false] {
            let r = try flying()
            r.say(.station(distance: 9, height: 4))
            r.run(12)
            asked ? r.say(.comeBack(land: true)) : r.d.phone(PhoneStatus(battery: 0.14))
            XCTAssert(r.run(until: 30) { r.says("I am back.") })
            XCTAssertEqual(r.state, asked ? .landing : .flying(.hold))
            XCTAssertEqual(r.said.last, "I am back. \(asked ? "Landing. Keep your distance." : warning)")
            r.run(4.9)
            XCTAssertEqual(r.asked("land"), asked)
            assertLands(r)
            XCTAssertEqual(r.f.crew.beeps.count, asked ? 0 : 3)
            XCTAssertGreaterThan(r.distance, r.d.limits.minDistance)
        }
        // It is back and waits. Then the phone's battery becomes empty.
        let waits = try flying { $0.landAfterReturn = false }
        waits.say(.comeBack(land: nil))
        XCTAssert(waits.run(until: 30) { waits.says("I am back.") })
        waits.d.phone(PhoneStatus(battery: 0.14))
        waits.run(0.2)
        XCTAssertEqual(waits.state, .flying(.hold))
        XCTAssert(waits.said.last?.hasSuffix(warning) == true, "\(waits.said.suffix(2))")
        assertLands(waits)
    }

    /// Without an idea of its position the drone cannot wait for anybody.
    func testPositionLostLandsAtOnce() throws {
        let r = try flying()
        r.drone.positionSource = .none
        XCTAssert(r.run(until: 6) { r.state == .landing })
        XCTAssert(r.says("I am landing. Step aside!"))
        r.run(6)
        XCTAssertEqual(r.f.crew.beeps.count, 3)
        assertLands(r)
    }

    // ------------------------------------------------------------------------------------------ the way home

    /// The flight controller flies home without looking. It is sent there when the person is out of its way.
    func testWaitsUntilTheWayHomeIsFree() throws {
        for drone in Drone.allCases {
            let r = try standsAtTheStart(drone)
            r.run(3)
            XCTAssertEqual(r.state, .flying(.hold))
            XCTAssertFalse(r.asked("smartReturn"))
            // On to the other side.
            let p = r.drone.motion.position
            walk(r, to: Vec3(-p.x, -p.y, 0) * ((r.d.elbowRoom + 3) / p.horizontal))
            XCTAssert(r.run(until: 12) { r.says("I see nobody in my way now. I fly back the way I came and land where I started.") }, "\(r.said.suffix(2))")
            XCTAssertGreaterThan(r.f.phone.people[0].position.horizontal, r.d.elbowRoom)
            XCTAssert(r.asked("smartReturn"))
            assertLands(r)
            XCTAssertLessThan(try XCTUnwrap(r.drone.landedAt).horizontal, 1.5)
            XCTAssertFalse(r.asked("land"))
            XCTAssertEqual(r.f.crew.beeps, [])
        }
    }

    /// They stay: it lands where it is, beside them.
    func testWayHomeStaysBlocked() throws {
        for drone in Drone.allCases {
            let r = try standsAtTheStart(drone)
            r.run(14.5)
            XCTAssertEqual(r.state, .flying(.hold))
            XCTAssertEqual(count(r, inTheWay), 3)
            XCTAssertFalse(r.says(warning))
            XCTAssert(r.run(until: 2) { r.said.last == self.warning }, "\(r.said.suffix(2))")
            r.run(4.9)
            XCTAssertEqual(r.state, .flying(.hold))
            assertLands(r)
            XCTAssertGreaterThan(r.distance, r.d.footprint)
            XCTAssertFalse(r.asked("smartReturn"))
        }
    }

    /// The flight controller is on its way home already when the person walks there.
    func testStopsOnTheWayHome() throws {
        for batteryIsLow in [false, true] {
            let r = try flying(.large, walks: 1.4, mission: .shot(ShotRequest(.lead)))
            r.run(48)
            r.f.phone.people[0].legs = [.init(r.f.time, speed: 0, heading: 90)]
            r.run(6)
            if batteryIsLow { r.drone.charge = 0.2 }
            r.drone.failsafe(.smartReturn)
            let there = r.f.phone.people[0].position
            walk(r, to: there + Vec3(r.drone.motion.position.x - there.x, 0, 0))
            r.run(2)
            XCTAssertEqual(r.state, .flying(.autopilot))
            XCTAssertEqual(r.drone.mode, .smartReturn, "it would pass the person far enough away")
            XCTAssertEqual(r.run(until: 4) { r.drone.mode == .brake }, !batteryIsLow, "\(r.distance) \(r.said.suffix(2))")
            guard !batteryIsLow else {
                assertLands(r)
                XCTAssertLessThan(try XCTUnwrap(r.drone.landedAt).horizontal, 1.5)
                continue
            }
            XCTAssertEqual(r.said.last, inTheWay)
            // While it hovers so the nose does not follow the person. They leave the picture, and nobody can tell whether the way is free.
            walk(r, to: there)
            r.run(14)
            XCTAssertEqual(r.drone.mode, .brake)
            XCTAssert(r.run(until: 3) { r.said.last == self.warning }, "\(r.said.suffix(2))")
            r.run(4.9)
            XCTAssertEqual(r.drone.mode, .brake)
            assertLands(r)
            XCTAssertGreaterThan(r.distance, r.d.footprint)
            XCTAssertFalse(r.asked("smartReturn"))
        }
    }

    // ------------------------------------------------------------------------------------- who stands where

    /// The line of sight, against the camera of the synthetic world.
    func testDirectionInThePicture() {
        var random = SimRandom(5)
        for _ in 0..<500 {
            let m = SimMotion(position: Vec3(3, -7, -9), roll: random.uniform(-0.6, 0.6), pitch: random.uniform(-0.6, 0.6), yaw: random.uniform(-3, 3))
            let pose = SimPose(m, tilt: random.uniform(-1.6, 0.4)), x = random.uniform(-0.7, 0.7), y = random.uniform(-0.4, 0.4)
            guard abs(pose.elevation) < radians(88) else { continue }
            // Beyond straight down the angle above the horizon does not tell on which side.
            guard pose.down.z > 0.02 else { continue }
            let s = VehicleState(time: 0, position: m.position, roll: m.roll, pitch: m.pitch, yaw: m.yaw)
            let way = s.direction(x, y, elevation: pose.elevation), truth = pose.forward + pose.right * x + pose.down * y
            XCTAssertLessThan((way - truth).length, 1e-6)
        }
    }

    func testBystanders() throws {
        let s = VehicleState(time: 0, position: Vec3(10, 20, -5), yaw: radians(90), heightAboveGround: 5)
        /// Somebody seen so far ahead of the drone, that is in the east, and to its right.
        func box(_ ahead: Double, _ right: Double = 0) -> Detection {
            let pose = SimPose(SimMotion(position: s.position - Vec3(0, 0.1, 0), yaw: s.yaw), tilt: radians(-70))
            let at = pose.project(Vec3(10 - right, 20 + ahead, -Bystanders.middle))!
            return Detection(xMin: at.x - 0.05, yMin: at.y - 0.1, xMax: at.x + 0.05, yMax: at.y + 0.1)
        }
        var b = Bystanders()
        func see(_ boxes: [Detection], owner: (Int, Vec3)? = nil, _ now: Double) { b.see(boxes, owner: owner, elevation: radians(-70), from: s, now) }

        // Whatever the core believes about the owner, who is right below.
        see([box(3, 1), box(0.5)], owner: (1, Vec3(40, 50, 21)), 1)
        XCTAssertEqual(b.people.count, 2)
        let owner = b.people.first(where: \.isOwner)
        assertClose(owner?.place.x, 10, 0.05)
        assertClose(owner?.place.y, 20.5, 0.05)
        assertClose(owner?.place.z, 0, 0.05)
        // The other one goes on, and the owner is not seen any more: they still count at their old place.
        for i in 1...40 { see([box(3 - 0.05 * Double(i), 1)], 1 + 0.1 * Double(i)) }
        XCTAssertEqual(b.people.count, 2)
        XCTAssertEqual(b.people.first(where: \.isOwner)?.at, 1)
        // The owner appears somewhere else. There is only one of them.
        see([box(3, -1.5)], owner: (0, .zero), 6)
        XCTAssertEqual(b.people.filter(\.isOwner).count, 1)
        assertClose(b.people.first(where: \.isOwner)?.place.x, 11.5, 0.05)
        XCTAssertNotNil(b.first(35) { _ in true })
        XCTAssertNil(b.first(36.1) { _ in true })
        // Nearer to the horizon the core knows better where the owner is, and still nearer nobody knows it of the others.
        b = Bystanders()
        b.see([box(3), box(3, 1)], owner: (0, Vec3(1, 2, 3)), elevation: radians(-34), from: s, 50)
        XCTAssertEqual(b.people.count, 2)
        XCTAssertEqual(b.people.first(where: \.isOwner)?.place, Vec3(1, 2, 3))
        b = Bystanders()
        b.see([box(3), box(3, 1)], owner: (0, Vec3(1, 2, 3)), elevation: radians(-10), from: s, 50)
        XCTAssertEqual(b.people.map(\.place), [Vec3(1, 2, 3)])
        // The height sensor sees the head of whoever is below.
        b = Bystanders()
        b.see([box(0.4)], owner: nil, elevation: radians(-70), from: VehicleState(time: 0, position: s.position, yaw: s.yaw, heightAboveGround: 0.7), 60)
        XCTAssertLessThan(try XCTUnwrap(b.people.first.map { ($0.place - s.position).horizontal }), 0.1)
    }
}
