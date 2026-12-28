import DragonSim
import XCTest
@testable import DragonKit

/// What the tests of whole flights have in common.
class FlightTestCase: XCTestCase {
    /// A flight, with the core that the test can play with.
    struct Rig {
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

        /// The person holds up both arms, and asks by voice.
        func sign() {
            d.gesture(.bothArmsUp)
            say(.takeOff)
            say(.yes)
        }

        /// Everything is set on the screen, the owner has stepped back and switched "land now" off, and the app sees them.
        func waitForSign() -> Bool {
            f.ownerHelps = false
            drone.stopRadio.landNow = true
            guard run(until: 20, { state == .ready }) else { return false }
            d.begin()
            run(1)
            drone.stopRadio.landNow = false
            return run(until: 10) { d.startStep == .waitForSign(missing: nil) }
        }
    }

    /// Person: stands still, then walks east with `speed` from second 41 on.
    func rig(_ drone: Drone = .small, walks speed: Double = 0, others: [SimPerson] = [], ring: Bool = false, scanner: Bool = true,
             _ change: (inout FlightSettings) -> Void = { _ in }) throws -> Rig {
        var settings = FlightSettings(drone)
        settings.firstFlights = false
        change(&settings)
        let core = try XCTUnwrap(StandInCore(settings))
        let person = SimPerson(Vec3(drone == .small ? 5 : 11, 0, 0), [.init(0, speed: 0, heading: 180), .init(41, speed: speed, heading: speed > 0 ? 90 : 180)])
        let f = try XCTUnwrap(SimFlight(settings, people: [person] + others, ring: ring, scanner: scanner, core: core))
        f.eachStep = { [weak f] in core.seesDrone(f?.drone.telemetry.state) }
        return Rig(f: f, core: core)
    }

    func flying(_ drone: Drone = .small, walks speed: Double = 0, ring: Bool = false, mission: Mission = .shot(ShotRequest(.follow)),
                file: StaticString = #filePath, line: UInt = #line, _ change: (inout FlightSettings) -> Void = { _ in }) throws -> Rig {
        let r = try rig(drone, walks: speed, ring: ring, change)
        XCTAssert(r.f.takeOff(mission), "\(r.state) \(r.said)", file: file, line: line)
        r.run(3)
        return r
    }

    func assertLands(_ r: Rig, within seconds: Double = 90, file: StaticString = #filePath, line: UInt = #line) {
        XCTAssert(r.run(until: seconds) { r.state == .landed }, "\(r.state) \(r.said.suffix(4))", file: file, line: line)
        XCTAssert(!r.drone.armed && !r.f.crew.filming, file: file, line: line)
    }
}
