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
        assertClose(follow.adjusted(.higher, by: nil, from: now, .small, limits)?.height ?? 0, 3.4, 1e-9)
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

    private func blocking(_ p: FlightPlan, _ drone: Drone = .small) -> [PlanProblem] {
        p.problems(drone: drone, battery: .liion, limits: CoreConfiguration(drone), takeOff: home).filter(\.blocks)
    }

    func testShowTimeIsFine() {
        for drone in Drone.allCases {
            let p = FlightPlan.showTime(drone)
            for battery in BatteryType.allCases {
                let problems = p.problems(drone: drone, battery: battery, limits: CoreConfiguration(drone), takeOff: home)
                XCTAssertEqual(problems.filter(\.blocks), [], drone.name)
            }
            XCTAssertEqual(p.items(drone, CoreConfiguration(drone), datum: home).count, p.steps.count)
        }
        XCTAssertNotEqual(FlightPlan.showTime(.small).id, FlightPlan.showTime(.large).id)
    }

    func testMistakesAreNamedInPlainWords() {
        func text(_ p: FlightPlan, _ drone: Drone = .small) -> String { blocking(p, drone).map(\.text).joined(separator: "|") }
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
        // Beyond S's radius, fine for L.
        XCTAssertEqual(text(plan(PlanStep(.path(PlanPath(points: [at(80, 0, 10)], speed: 2)))), .large), "")
    }

    /// A path that the flight controller could not fly back alone is announced at home, not first in the air.
    func testLongPathsTurnBack() {
        func zigzag(_ legs: Int) -> FlightPlan {
            var points: [PlanPath.Point] = []
            for i in 0..<legs {
                let north = Double(i) * 8 - 24, east: Double = i % 2 == 0 ? -40 : 40
                points += [at(north, east, 10), at(north, -east, 10)]
            }
            return plan(PlanStep(.wait, seconds: 5), PlanStep(.path(PlanPath(points: points, speed: 4))), PlanStep(.comeBack))
        }
        func problems(_ p: FlightPlan, _ battery: BatteryType, retraces: Bool = true) -> [PlanProblem] {
            p.problems(drone: .small, battery: battery, limits: CoreConfiguration(.small), takeOff: home, retrace: retraces ? ParameterSet(drone: .small, battery: battery) : nil)
        }
        let long = problems(zigzag(7), .lipo)
        XCTAssertEqual(long.filter { $0.text.contains("will turn back") }.map(\.step), [1], "\(long)")
        XCTAssertEqual(long.filter(\.blocks), [])
        XCTAssertFalse(problems(zigzag(2), .lipo).contains { $0.text.contains("will turn back") })
        XCTAssertFalse(problems(zigzag(7), .lipo, retraces: false).contains { $0.text.contains("will turn back") })
        // The built-in plan never does that.
        for drone in Drone.allCases {
            for battery in BatteryType.allCases {
                let p = FlightPlan.showTime(drone).problems(drone: drone, battery: battery, limits: CoreConfiguration(drone), takeOff: home,
                                                           retrace: ParameterSet(drone: drone, battery: battery))
                XCTAssertFalse(p.contains { $0.text.contains("will turn back") })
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
