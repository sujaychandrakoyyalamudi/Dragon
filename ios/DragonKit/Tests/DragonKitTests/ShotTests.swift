import XCTest
@testable import DragonKit

final class ShotTests: XCTestCase {
    func testEveryShotStaysInsideTheLimits() {
        for drone in Drone.allCases {
            let limits = CoreConfiguration(drone)
            for kind in ShotKind.allCases {
                for request in [ShotRequest(kind), ShotRequest(kind, distance: 0.5, height: 0), ShotRequest(kind, distance: 1e6, height: 1e6), ShotRequest(kind, pace: 100)] {
                    let s = request.shot(drone, limits), name = "\(drone.name) \(kind)"
                    guard kind != .stay else { XCTAssertEqual(s, .tripod); continue }
                    if let d = s.distance {
                        XCTAssertGreaterThanOrEqual(d, limits.closestStation, name)
                        XCTAssertLessThanOrEqual(d, limits.maxDistance, name)
                    }
                    if let h = s.height {
                        XCTAssertGreaterThanOrEqual(h, limits.minHeight, name)
                        XCTAssertLessThanOrEqual(h, limits.maxHeight, name)
                    }
                    XCTAssertLessThanOrEqual(abs(s.azimuthRate), 0.5, name)
                }
                // A move as it comes out of the library ends inside the limits and is slow enough for the drone.
                let r = ShotRequest(kind), s = r.shot(drone, limits)
                if kind.isMove, let d = s.distance, let h = s.height, let seconds = r.duration(drone) {
                    XCTAssertLessThanOrEqual(d + s.distanceRate * seconds, limits.maxDistance, "\(drone.name) \(kind)")
                    XCTAssertLessThanOrEqual(h + s.heightRate * seconds, limits.maxHeight, "\(drone.name) \(kind)")
                    XCTAssertLessThanOrEqual(s.heightRate, limits.maxClimb, "\(drone.name) \(kind)")
                }
                XCTAssertLessThanOrEqual(r.speed(drone, limits), limits.maxSpeed, "\(drone.name) \(kind)")
            }
        }
    }

    /// Nothing on the drone sees who is below it. So it begins every shot, and ends every return, above everybody's head.
    func testAboveEverybodysHead() {
        for drone in Drone.allCases {
            let limits = FlightSettings(drone).configuration(ObstacleFeed())
            for kind in ShotKind.allCases { XCTAssertGreaterThanOrEqual(ShotRequest(kind).station(drone, limits).height, 2.5, "\(drone.name) \(kind)") }
            XCTAssertGreaterThanOrEqual(limits.returnHeight, 2.5, drone.name)
        }
    }

    func testSidesAreThePersonsOwn() {
        let limits = CoreConfiguration(.small)
        XCTAssertEqual(ShotRequest(.sideRight).shot(.small, limits).azimuth, .pi / 2)      // clockwise from the direction of travel
        XCTAssertEqual(ShotRequest(.sideLeft).shot(.small, limits).azimuth, -.pi / 2)
        XCTAssertEqual(ShotRequest(.follow).shot(.small, limits).azimuth, .pi)
        XCTAssertGreaterThan(ShotRequest(.orbitRight).shot(.small, limits).azimuthRate, 0)
    }

    func testPaceKeepsTheMoveTheSame() {
        for drone in Drone.allCases {
            let limits = CoreConfiguration(drone)
            let slow = ShotRequest(.dronie, pace: 0.5).shot(drone, limits), normal = ShotRequest(.dronie).shot(drone, limits)
            assertClose(slow.distanceRate * slow.duration, normal.distanceRate * normal.duration, 1e-9)
            assertClose(slow.duration, 2 * normal.duration, 1e-9)
        }
    }

    func testAdjusting() {
        let limits = CoreConfiguration(.small), now = (distance: 6.0, height: 3.0)
        let follow = ShotRequest(.follow)
        let far = follow.adjusted(.farther, by: 2, from: now, .small, limits)
        XCTAssertEqual(far?.kind, .follow)
        assertClose(far?.distance ?? 0, 7, 1e-9)
        assertClose(follow.adjusted(.higher, by: nil, from: now, .small, limits)?.height ?? 0, 3.5, 1e-9)
        // At the limit there is nothing to change, and the app says so.
        XCTAssertNil(ShotRequest(.follow, distance: limits.closestStation).adjusted(.closer, by: 1, from: now, .small, limits))
        assertClose(ShotRequest(.follow, distance: 4).adjusted(.closer, by: 50, from: now, .small, limits)?.distance ?? 0, limits.closestStation, 1e-9)
        // Moves have no station: continue from where the drone is.
        let after = ShotRequest(.dronie).adjusted(.closer, by: 1, from: now, .small, limits)
        XCTAssertEqual(after?.kind, .keep)
        assertClose(after?.distance ?? 0, 5, 1e-9)
        assertClose(after?.height ?? 0, 3, 1e-9)
    }
}

final class PlanTests: XCTestCase {
    private let home = GeoPoint(latitude: 47.5, longitude: 11.1)
    private func plan(_ steps: PlanStep...) -> FlightPlan { FlightPlan(name: "Test", steps: steps) }
    private func at(_ north: Double, _ east: Double, _ height: Double) -> PlanPath.Point {
        PlanPath.Point(LocalFrame(origin: home).geo(north: north, east: east), height: height)
    }

    /// `wide`: with all the room that the flight controller's files allow.
    private func problems(_ p: FlightPlan, _ drone: Drone = .small, _ battery: BatteryType? = nil, wide: Bool = true, retraces: Bool = true) -> [PlanProblem] {
        var s = FlightSettings(drone)
        (s.battery, s.firstFlights, s.walksOn) = (battery ?? s.battery, false, !retraces)
        if wide { s.useAllRoom() }
        return p.problems(s, limits: s.configuration(ObstacleFeed()), takeOff: home)
    }

    private func blocking(_ p: FlightPlan, _ drone: Drone = .small, wide: Bool = true) -> [PlanProblem] { problems(p, drone, wide: wide).filter(\.blocks) }

    func testShowTimeIsFine() {
        for drone in Drone.allCases {
            let p = FlightPlan.showTime(drone)
            for battery in drone.packs {
                for wide in [false, true] { XCTAssertEqual(problems(p, drone, battery, wide: wide).filter(\.blocks), [], drone.name) }
            }
            XCTAssertEqual(p.items(drone, CoreConfiguration(drone), datum: home).count, p.steps.count)
            // It needs more sky than careful mode allows by itself.
            let hints = problems(p, drone).map(\.text).filter { $0.contains("ceiling") }
            XCTAssertEqual(hints.count, 1)
            XCTAssert(hints[0].contains(drone == .small ? "“Dragon, ceiling 9 metres”" : "“Dragon, ceiling 41 metres”"), hints[0])
        }
        XCTAssertNotEqual(FlightPlan.showTime(.small).id, FlightPlan.showTime(.large).id)
    }

    func testMistakesAreNamedInPlainWords() {
        func text(_ p: FlightPlan, _ drone: Drone = .small, wide: Bool = true) -> String { blocking(p, drone, wide: wide).map(\.text).joined(separator: "|") }
        XCTAssert(text(FlightPlan(name: " ", steps: [])).contains("name"))
        XCTAssert(text(plan()).contains("no steps"))
        XCTAssert(text(plan(PlanStep(.shot(ShotRequest(.follow))))).contains("needs a time"))
        XCTAssert(text(plan(PlanStep(.wait))).contains("needs a time"))
        XCTAssert(text(plan(PlanStep(.shot(ShotRequest(.follow, distance: 2)), seconds: 10))).contains("between 3.5 m and 12 m"))
        XCTAssert(text(plan(PlanStep(.shot(ShotRequest(.follow, height: 20)), seconds: 10))).contains("height must be between"))
        XCTAssert(text(plan(PlanStep(.comeBack), PlanStep(.wait, seconds: 5))).contains("last step"))
        XCTAssert(text(plan(PlanStep(.wait, seconds: 5000))).contains("10 minutes"))
        XCTAssert(text(plan(PlanStep(.wait, seconds: .nan))).contains("10 minutes"))
        XCTAssert(text(plan(PlanStep(.wait, seconds: 580), PlanStep(.wait, seconds: 580))).contains("battery"))
        XCTAssert(text(plan(PlanStep(.path(PlanPath(points: [], speed: 2))))).contains("no points"))
        XCTAssert(text(plan(PlanStep(.path(PlanPath(points: [at(10, 0, 1)], speed: 2))))).contains("at least 2 m"))
        XCTAssert(text(plan(PlanStep(.path(PlanPath(points: [at(10, 0, 130)], speed: 2))))).contains("limit is 55 m"))
        XCTAssert(text(plan(PlanStep(.path(PlanPath(points: [at(80, 0, 10)], speed: 2))))).contains("80 m from the take-off point"))
        XCTAssert(text(plan(PlanStep(.path(PlanPath(points: [at(10, 0, 10)], speed: 30))))).contains("speed"))
        XCTAssert(text(plan(PlanStep(.path(PlanPath(points: [at(10, 0, .nan)], speed: 3))))).contains("not a place"))
        XCTAssert(text(plan(PlanStep(.path(PlanPath(points: [.init(GeoPoint(latitude: 0, longitude: 0), height: 5)], speed: 3))))).contains("not a place"))
        // The core takes no number above 10,000.
        XCTAssertEqual(text(plan(PlanStep(.path(PlanPath(points: [at(10, 0, 5)], speed: 2, aim: .point(at(0, 4900, 5))))))), "")
        XCTAssert(text(plan(PlanStep(.path(PlanPath(points: [at(10, 0, 5)], speed: 2, aim: .point(at(0, 5100, 5))))))).contains("more than 5 km away"))
        // Beyond S's radius, fine for L.
        XCTAssertEqual(text(plan(PlanStep(.path(PlanPath(points: [at(80, 0, 10)], speed: 2)))), .large), "")
        // Close and low, as the app starts: there is more, up to the flight controller's fence.
        XCTAssertEqual(text(plan(PlanStep(.path(PlanPath(points: [at(40, 0, 10)], speed: 2)))), wide: false),
                       "A point is 40 m from the take-off point; the limit is 30 m. The settings can allow more.")
        XCTAssert(text(plan(PlanStep(.path(PlanPath(points: [at(10, 0, 20)], speed: 2)))), wide: false).hasSuffix("the limit is 15 m. The settings can allow more."))
        XCTAssert(text(plan(PlanStep(.path(PlanPath(points: [at(80, 0, 10)], speed: 2)))), wide: false).hasSuffix("the limit is 30 m."))
    }

    /// The core keeps the drone below its greatest height above the person and above its least height over the ground, on a drawn path as well.
    func testPathsOutsideTheHeights() {
        func path(_ height: Double) -> FlightPlan { plan(PlanStep(.path(PlanPath(points: [at(10, 0, 5), at(10, 9, height)], speed: 2)))) }
        for (drone, high, most, least) in [(Drone.small, 20.0, "8 m", "1 m"), (.large, 70, "60 m", "2 m")] {
            let texts = problems(path(high), drone).map(\.text)
            XCTAssertEqual(blocking(path(high), drone), [])
            XCTAssert(texts.contains("A point is \(Int(high)) m high, but \(drone.name) is set to stay below \(most) above you or the ground, whichever is higher. "
                + "On level ground it will fly there at \(most)."), "\(texts)")
            // More sky than it uses need not be free.
            XCTAssert(texts.contains { $0.contains("This plan goes up to \(most), but in careful mode") }, "\(texts)")
            let low = problems(path(6), drone).map(\.text)
            XCTAssert(!low.contains { $0.contains("On level ground") }, "\(low)")
            XCTAssert(low.contains { $0.contains("the drone is set not to fly lower than \(least) above the ground") }, "\(low)")
        }
    }

    /// Lower than everybody's head is possible, and the plan says what that means.
    func testLowPlans() {
        let text = "Lower than 2.5 m: nobody else may be there. The drone does not see who is below it."
        for (height, isLow) in [(2.4, true), (2.5, false)] {
            for step in [PlanStep(.shot(ShotRequest(.follow, height: height)), seconds: 20), PlanStep(.path(PlanPath(points: [at(10, 0, 5), at(10, 9, height)], speed: 2)))] {
                let all = problems(plan(step))
                XCTAssertEqual(all.contains { $0.text == text }, isLow, "\(height) \(all.map(\.text))")
                XCTAssert(all.allSatisfy { !$0.blocks })
            }
        }
    }

    /// A path that the flight controller could not fly back alone is announced at home, not first in the air.
    func testLongPathsTurnBack() throws {
        func zigzag(_ legs: Int) -> FlightPlan {
            var points: [PlanPath.Point] = []
            for i in 0..<legs {
                let north = Double(i) * 8 - 24, east: Double = i % 2 == 0 ? -40 : 40
                points += [at(north, east, 10), at(north, -east, 10)]
            }
            return plan(PlanStep(.wait, seconds: 5), PlanStep(.path(PlanPath(points: points, speed: 4))), PlanStep(.comeBack))
        }
        for drone in Drone.allCases {
            // How long is too long depends on the pack; the plan itself has to be possible until then.
            let legs = try XCTUnwrap((1...14).first { problems(zigzag($0), drone).contains { $0.text.contains("will turn back") } }, drone.name)
            let long = problems(zigzag(legs), drone)
            XCTAssertEqual(long.filter { $0.text.contains("will turn back") }.map(\.step), [1], "\(long)")
            XCTAssertEqual(long.filter(\.blocks), [])
            XCTAssertGreaterThan(legs, 2, drone.name)
            XCTAssertFalse(problems(zigzag(legs), drone, retraces: false).contains { $0.text.contains("will turn back") })
        }
        // The built-in plan never does that.
        for drone in Drone.allCases {
            for battery in drone.packs {
                XCTAssertFalse(problems(.showTime(drone), drone, battery, wide: false).contains { $0.text.contains("will turn back") })
            }
        }
    }

    func testConversion() {
        let limits = CoreConfiguration(.large)
        let p = plan(PlanStep(.shot(ShotRequest(.dronie))),
                     PlanStep(.path(PlanPath(points: [at(20, 0, 10), at(20, 30, 15)], speed: 4, aim: .point(at(0, 0, 2))))),
                     PlanStep(.wait, seconds: 7), PlanStep(.comeBack))
        let items = p.items(.large, limits, datum: home)
        XCTAssertEqual(items.map(\.tag), [0, 1, 2, 3])
        guard case let .shot(shot, seconds) = items[0].action, case let .path(points, relative, speed, aim) = items[1].action else { return XCTFail("wrong kinds") }
        XCTAssertEqual(shot.distanceRate, 3)
        XCTAssertEqual(seconds, 12)
        XCTAssertFalse(relative)
        XCTAssertEqual(speed, 4)
        XCTAssertLessThan((points[1] - Vec3(20, 30, -15)).length, 0.02)
        guard case let .point(target) = aim else { return XCTFail("aim lost") }
        XCTAssertLessThan((target - Vec3(0, 0, -2)).length, 0.02)
        XCTAssertEqual(items[2].action, .wait(7))
        XCTAssertEqual(items[3].action, .comeBack)
        assertClose(p.duration(.large), 16 + 10 + 30.4 / 4 + 7 + 15, 0.5)
    }

    func testTheCoreTakesEveryBuiltInPlan() throws {
        for drone in Drone.allCases {
            let limits = CoreConfiguration(drone), core = try XCTUnwrap(DragonCore(limits))
            XCTAssertTrue(core.start(FlightPlan.showTime(drone).items(drone, limits, datum: home), at: 1))
        }
    }

    func testStore() throws {
        let folder = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
        defer { try? FileManager.default.removeItem(at: folder) }
        let store = PlanStore(folder: folder)
        XCTAssertEqual(store.load(), [])
        var a = plan(PlanStep(.shot(ShotRequest(.orbitLeft, distance: 7, pace: 0.8)), seconds: 20),
                     PlanStep(.path(PlanPath(points: [at(1, 2, 3)], speed: 2, aim: .ahead)), recording: .photos))
        a.name = "b plan"
        var b = FlightPlan.showTime(.small)
        b.name = "A plan"
        try store.save(a)
        try store.save(b)
        try Data("not json".utf8).write(to: folder.appendingPathComponent("broken.json"))
        XCTAssertEqual(store.load(), [b, a], "sorted by name; a broken file is skipped")
        a.name = "renamed"
        try store.save(a)
        XCTAssertEqual(store.load().map(\.name), ["A plan", "renamed"])
        try store.delete(b)
        XCTAssertEqual(store.load(), [a])
    }

    func testLocalFrame() {
        for origin in [home, GeoPoint(latitude: -33.9, longitude: 179.9999), GeoPoint(latitude: 64, longitude: -21)] {
            let frame = LocalFrame(origin: origin)
            for (n, e) in [(0.0, 0.0), (150, -80), (-900, 1200)] {
                let p = frame.geo(north: n, east: e)
                assertClose(frame.north(p), n, 1e-6)
                assertClose(frame.east(p), e, 1e-4)
                XCTAssertLessThanOrEqual(abs(p.longitude), 180)
            }
        }
    }
}
