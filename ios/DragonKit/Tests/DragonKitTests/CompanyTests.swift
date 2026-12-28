import DragonSim
import XCTest
@testable import DragonKit

/// Nothing on the drone sees who walks under it. So it stays above people's heads while somebody else is about, as far as its camera has seen them.
final class CompanyTests: FlightTestCase {
    private let staysHigh = "Somebody else is near. I stay above head height."
    private let alone = " Nobody else may be near. I do not see who is below me."

    /// Somebody else stands 6 m from the person, in the picture; or nowhere near.
    private func others(_ r: Rig, _ here: Bool) { r.f.phone.people[1].position = here ? r.f.phone.people[0].position + Vec3(5.2, 3, 0) : Vec3(-900, 0, 0) }

    private func pair(_ drone: Drone) throws -> Rig {
        let r = try rig(drone, others: [SimPerson(Vec3(-900, 0, 0), [.init(0, speed: 0, heading: 180)])])
        XCTAssert(r.f.takeOff(), "\(r.said)")
        r.run(3)
        return r
    }

    private func lowest(_ r: Rig, _ seconds: Double) -> Double {
        var low = Double.infinity
        _ = r.run(until: seconds) {
            low = min(low, r.height)
            return false
        }
        return low
    }

    private func times(_ r: Rig) -> Int { r.said.filter { $0.contains(staysHigh) }.count }

    func testNoLowerWhileOthersAreNear() throws {
        for (drone, low) in [(Drone.small, 1.2), (.large, 2.0)] {
            let r = try pair(drone)
            others(r, true)
            r.run(2)
            XCTAssertEqual(times(r), 0, "it is high enough")
            // Every way to ask for it.
            r.say(.station(distance: nil, height: low))
            XCTAssertEqual(r.said.last, "2.5 metres high. " + staysHigh)
            XCTAssertGreaterThan(lowest(r, 12), 2.25, drone.name)
            r.say(.adjust(.lower, nil))
            XCTAssertEqual(r.said.last, staysHigh)
            r.say(.station(distance: nil, height: 4))
            r.run(5)
            r.say(.adjust(.lower, 3))
            XCTAssertEqual(r.said.last, "2.5 metres high. " + staysHigh)
            r.say(.station(distance: nil, height: 4))
            r.run(5)
            r.say(.adjust(.lower, 1))
            XCTAssertEqual(r.said.last, "3 metres high.")
            let start = try XCTUnwrap(r.d.takeOffPlace), path = PlanPath(points: [-3.0, 3].map { .init(start.geo(Vec3(0, $0, 0)), height: 2) }, speed: 1)
            for step in [PlanStep(.shot(ShotRequest(.follow, height: low)), seconds: 15), PlanStep(.path(path))] {
                let before = times(r)
                r.d.command(.stop, .voice)
                r.d.plans = [FlightPlan(name: "Low", steps: [step, PlanStep(.wait, seconds: 5)])]
                r.say(.flyPlan("Low"))
                XCTAssertEqual(r.state, .flying(.plan), "\(r.said.suffix(2))")
                r.run(1)
                XCTAssertEqual(times(r), before + 1, "\(r.said.suffix(3))")
                if case .shot = step.action { XCTAssertGreaterThan(lowest(r, 12), 2.25, drone.name) }
            }
            // They have gone. Nobody knows where to, for half a minute.
            r.say(.shot(ShotRequest(.follow)))
            others(r, false)
            r.run(28)
            r.say(.station(distance: nil, height: low))
            XCTAssertEqual(r.said.last, "2.5 metres high. " + staysHigh)
            r.run(3)
            XCTAssertGreaterThan(lowest(r, 5), 2.25, "what it was asked for then does not count later")
            r.say(.station(distance: nil, height: low))
            XCTAssertEqual(r.said.last, "\(drone == .small ? "1" : "2") metre\(drone == .small ? "" : "s") high." + alone)
            r.run(10)
            assertClose(r.height, low, 0.3)
        }
    }

    func testSomebodyComesWhileItIsLow() throws {
        for (drone, low) in [(Drone.small, 1.2), (.large, 2.0)] {
            for stays in [false, true] {
                let r = try pair(drone)
                r.say(.station(distance: nil, height: low))
                r.run(20)
                assertClose(r.height, low, 0.15)
                if stays { r.say(.lookAtMe) }
                r.run(2)
                // The detector takes a bush for a person, in two pictures.
                others(r, true)
                r.run(0.12)
                others(r, false)
                r.run(3)
                XCTAssertEqual(times(r), 0)
                others(r, true)
                r.run(1)
                XCTAssertEqual(times(r), 1, "\(drone) \(stays) \(r.said.suffix(3))")
                r.run(8)
                XCTAssertGreaterThan(r.height, 2.25, "\(drone) \(stays)")
                XCTAssertEqual(times(r), 1, "once")
                // It does not come down again by itself when they are out of sight.
                others(r, false)
                XCTAssertGreaterThan(lowest(r, 45), 2.25, "\(drone) \(stays)")
            }
        }
    }

    /// The core keeps clear of somebody whom the camera does not see any more.
    func testSomebodyInTheWay() throws {
        let r = try pair(.small)
        r.say(.station(distance: nil, height: 1.2))
        r.run(12)
        r.core.flags = .bystander
        r.run(1)
        r.core.flags = []
        XCTAssertEqual(times(r), 1)
        r.run(8)
        XCTAssertGreaterThan(r.height, 2.25)
        // "Stop" means stop. Then it only says what is the matter.
        let other = try pair(.small)
        other.say(.station(distance: nil, height: 1.2))
        other.run(12)
        other.say(.stop)
        others(other, true)
        other.run(5)
        XCTAssert(other.says("Somebody else is near, and I am lower than their head. Say “Dragon, higher”, or let me land."))
        XCTAssertLessThan(other.height, 1.6)
        other.say(.adjust(.higher, nil))
        other.run(8)
        XCTAssertGreaterThan(other.height, 2.25)
    }

    /// Somebody stands close beside the person, then walks to and fro past them, before, beside and behind them. The core, which follows the people here,
    /// takes nobody else for the person, not in a single picture: it hears in every one of them what everybody looks like.
    func testSomebodyPassesCloseBy() throws {
        for drone in Drone.allCases {
            for (seed, nearer) in [0.5, 0, -0.6].enumerated() {
                let x = drone == .small ? 5.0 : 11.0
                var settings = FlightSettings(drone)
                settings.firstFlights = false
                let people = [SimPerson(Vec3(x, 0, 0), [.init(0, speed: 0, heading: 180)]), SimPerson(Vec3(x - nearer, 9, 0), [.init(0, speed: 0, heading: 270)])]
                let f = try XCTUnwrap(SimFlight(settings, people: people, seed: UInt64(seed)))
                XCTAssert(f.takeOff(), "\(f.crew.said)")
                let start = f.time, there = start + 8.4 / 1.2, passes = there + 10
                var legs = [SimPerson.Leg(start, speed: 1.2, heading: 270), SimPerson.Leg(there, speed: 0, heading: 180)]
                for i in 0..<8 { legs.append(SimPerson.Leg(passes + 3 * Double(i), speed: 1, heading: i % 2 == 0 ? 270 : 90)) }
                f.phone.people[1].legs = legs
                var pictures = 0
                f.phone.onFrame = { people, _ in pictures += people.count == 2 ? 1 : 0 }
                f.run(passes + 24 - start)
                XCTAssertEqual(f.phone.mistaken, 0, "\(drone.name), \(nearer) m nearer")
                XCTAssertGreaterThan(pictures, 400)
            }
        }
    }

    /// Seen on the ground just before the start: a first shot that is too low begins higher.
    func testBeforeTheStart() throws {
        let r = try rig(.small, others: [SimPerson(Vec3(-900, 0, 0), [.init(0, speed: 0, heading: 180)])])
        XCTAssert(r.run(until: 20) { r.state == .ready })
        r.d.choose(.shot(ShotRequest(.follow, height: 1.2)))
        r.f.ownerHelps = false
        r.drone.stopRadio.landNow = true
        r.d.begin()
        r.run(1)
        r.drone.stopRadio.landNow = false
        XCTAssert(r.run(until: 10) { r.d.isLocked })
        others(r, true)
        r.run(2)
        r.f.ownerHelps = true
        XCTAssert(r.run(until: 40) { r.state == .flying(.shot) }, "\(r.said)")
        XCTAssertGreaterThan(lowest(r, 12), 2.25)
        XCTAssertEqual(times(r), 1, "\(r.said)")
    }
}
