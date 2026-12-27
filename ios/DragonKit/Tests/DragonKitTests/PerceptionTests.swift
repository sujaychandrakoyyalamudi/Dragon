import XCTest
@testable import DragonKit

final class CameraTests: XCTestCase {
    private let main = CameraGeometry(width: 3840, height: 2160, fx: 2700, fy: 2700, cx: 1920, cy: 1080)

    /// Gravity in the phone's axes for a camera with this elevation and roll.
    private func gravity(_ elevation: Double, _ roll: Double, _ mounting: Mounting) -> Vec3 {
        let side = mounting == .upright ? -1.0 : 1.0
        return Vec3(side * cos(elevation) * cos(roll), side * cos(elevation) * sin(roll), sin(elevation))
    }

    func testMounting() {
        XCTAssertEqual(Mounting(gravity: Vec3(-1, 0.05, 0.1)), .upright)
        XCTAssertEqual(Mounting(gravity: Vec3(0.97, -0.1, -0.2)), .upsideDown)
        XCTAssertNil(Mounting(gravity: Vec3(0, -1, 0)), "portrait")
        XCTAssertNil(Mounting(gravity: Vec3(0, 0, -1)), "flat on the table")
    }

    func testAttitude() throws {
        for mounting in [Mounting.upright, .upsideDown] {
            for (e, r) in [(0.0, 0.0), (-0.6, 0.2), (0.3, -0.35), (-1.3, 0.1)] {
                let a = try XCTUnwrap(CameraAttitude(time: 3, gravity: gravity(e, r, mounting), mounting))
                assertClose(a.elevation, e, 1e-9)
                assertClose(a.roll, r, 1e-9)
            }
            XCTAssertNil(CameraAttitude(time: 0, gravity: .zero, mounting))
        }
        // Looking steeply down: the camera's axis (-z) points down, gravity has a negative z part in the phone's axes.
        XCTAssertLessThan(try XCTUnwrap(CameraAttitude(time: 0, gravity: Vec3(-0.3, 0, -0.95), .upright)).elevation, -1)
    }

    /// The camera's own picture is turned by half a turn when the phone hangs the other way up. Both ways, the same person
    /// must give the same detection.
    func testBoxesDoNotDependOnTheMounting() throws {
        let geometry = CameraGeometry(width: 1920, height: 1080, fx: 1400, fy: 1410, cx: 980, cy: 530)
        for mounting in [Mounting.upright, .upsideDown] {
            // A person whose tangent box is known, projected to the camera's pixels and turned upright for Vision.
            let truth = Detection(xMin: -0.1, yMin: -0.2, xMax: 0.05, yMax: 0.3)
            let box = geometry.visionBox(truth, mounting)
            let d = try XCTUnwrap(geometry.detection(x: box.x, y: box.y, width: box.width, height: box.height, confidence: 0.9, mounting))
            assertClose(d.xMin, truth.xMin, 1e-9)
            assertClose(d.yMin, truth.yMin, 1e-9)
            assertClose(d.xMax, truth.xMax, 1e-9)
            assertClose(d.yMax, truth.yMax, 1e-9)
            XCTAssertEqual(d.cut, [])
            // Vision's boxes count from the bottom: a person in the lower half has a small y.
            let low = try XCTUnwrap(geometry.detection(x: 0.4, y: 0.1, width: 0.1, height: 0.3, confidence: 1, mounting))
            XCTAssertGreaterThan(low.yMin, 0)
        }
    }

    func testCutEdges() throws {
        for mounting in [Mounting.upright, .upsideDown] {
            func cut(_ x: Double, _ y: Double, _ w: Double, _ h: Double) -> Detection.Edges? {
                main.detection(x: x, y: y, width: w, height: h, confidence: 1, mounting)?.cut
            }
            XCTAssertEqual(cut(0, 0.3, 0.1, 0.3), .left)
            XCTAssertEqual(cut(0.9, 0.3, 0.1, 0.3), .right)
            XCTAssertEqual(cut(0.4, 0.7, 0.1, 0.3), .top)
            XCTAssertEqual(cut(0.4, 0, 0.1, 0.3), .bottom)
            XCTAssertEqual(cut(-0.1, -0.1, 2, 2), [.left, .right, .top, .bottom])
            XCTAssertNil(cut(1.2, 0.3, 0.1, 0.3))
            XCTAssertNil(cut(.nan, 0.3, 0.1, 0.3))
        }
    }

    func testScaling() {
        let half = main.scaled(toWidth: 1920), a = main.tangent(1000, 500, .upright), b = half.tangent(500, 250, .upright)
        assertClose(a.x, b.x, 1e-12)
        assertClose(a.y, b.y, 1e-12)
    }
}

final class HorizonTests: XCTestCase {
    /// Corners of a crop, turned back into the source picture, lie inside it.
    private func fits(_ scale: Double, _ w: Double, _ h: Double, _ roll: Double) -> Bool {
        for side in [1.0, -1.0] {
            let x = scale * w / 2, y = side * scale * h / 2
            let u = x * cos(roll) - y * sin(roll), v = x * sin(roll) + y * cos(roll)
            if abs(u) > w / 2 + 1e-6 || abs(v) > h / 2 + 1e-6 { return false }
        }
        return true
    }

    func testCropFits() {
        for (w, h) in [(3840.0, 2160.0), (4032, 3024)] {
            for degrees in stride(from: -45.0, through: 45, by: 5) {
                let roll = radians(degrees), k = HorizonLevel.scale(width: w, height: h, roll: roll)
                XCTAssertTrue(fits(k, w, h, roll))
                XCTAssertFalse(fits(k * 1.01, w, h, roll), "larger was possible")
            }
        }
        XCTAssertEqual(HorizonLevel.scale(width: 3840, height: 2160, roll: 0), 1)
    }

    func testOneCropPerClip() {
        let calm = HorizonLevel.scale(width: 3840, height: 2160, rolls: Array(repeating: radians(5), count: 1000))
        assertClose(calm.limit, radians(5), 1e-9)
        XCTAssertEqual(HorizonLevel.outputHeight(source: 2160, scale: calm.scale), 1440)
        // One short jolt does not cost picture for the whole clip; its frames keep a rest of tilt.
        let jolt = HorizonLevel.scale(width: 3840, height: 2160, rolls: Array(repeating: radians(5), count: 995) + Array(repeating: radians(30), count: 5))
        assertClose(jolt.limit, radians(5.2), 1e-9)
        assertClose(HorizonLevel.applied(radians(30), limit: jolt.limit), radians(5.2), 1e-9)
        assertClose(HorizonLevel.applied(-radians(3), limit: jolt.limit), -radians(3), 1e-9)
        XCTAssertEqual(HorizonLevel.scale(width: 10, height: 10, rolls: []).scale, 1)
        XCTAssertEqual(HorizonLevel.outputHeight(source: 2160, scale: HorizonLevel.scale(width: 3840, height: 2160, roll: radians(25))), 1080)
        XCTAssertEqual(HorizonLevel.outputHeight(source: 1080, scale: 0.3), 720)
    }

    func testSidecar() throws {
        var s = ClipSidecar(drone: "S", mounting: .upsideDown)
        XCTAssertEqual(s.roll(at: 1), 0)
        s.frames = (0..<100).map { ClipSidecar.Frame(time: Double($0) / 30, roll: 0.01 * Double($0), elevation: -0.2) }
        assertClose(s.roll(at: 1.05), 0.315, 1e-9)
        assertClose(s.roll(at: -5), 0, 1e-9)
        assertClose(s.roll(at: 500), 0.99, 1e-9)
        XCTAssertEqual(try JSONDecoder().decode(ClipSidecar.self, from: JSONEncoder().encode(s)), s)
    }
}

final class AppearanceTests: XCTestCase {
    /// Feature prints: a person is a point, every crop of them lies around it.
    private func prints(_ centre: [Float], _ spread: Double, _ dice: inout Dice) -> [Float] { centre.map { $0 + Float(spread * dice.normal()) } }

    func testTellsPeopleApart() {
        var dice = Dice(3), model = AppearanceModel()
        let me = (0..<128).map { _ in Float(dice.normal()) }, other = (0..<128).map { _ in Float(dice.normal()) }
        XCTAssertEqual(model.score(me), 0.5, "nothing known yet")
        for _ in 0..<5 { model.learn(prints(me, 0.2, &dice)) }
        XCTAssertTrue(model.isReady)
        for _ in 0..<50 {
            XCTAssertGreaterThan(model.score(prints(me, 0.2, &dice)), 0.8)
            XCTAssertLessThan(model.score(prints(other, 0.2, &dice)), 0.25)
        }
        XCTAssertEqual(model.best([prints(other, 0.2, &dice), prints(me, 0.2, &dice)]), 1)
        XCTAssertNil(model.best([prints(other, 0.2, &dice)]))
        XCTAssertNil(model.best([prints(me, 0.2, &dice), prints(me, 0.2, &dice)]), "twins: rather nobody than the wrong one")
        XCTAssertNil(model.best([]))
    }

    func testLearnsNewViewsButNotStrangers() {
        var dice = Dice(4), model = AppearanceModel()
        let front = (0..<128).map { _ in Float(dice.normal()) }, stranger = (0..<128).map { _ in Float(dice.normal()) }
        for _ in 0..<5 { model.learn(prints(front, 0.2, &dice)) }
        // Turning round slowly: each view is a little different from the last.
        let step = (0..<128).map { _ in Float(0.12 * dice.normal()) }
        var view = front
        for _ in 0..<8 {
            for i in view.indices { view[i] += step[i] }
            model.learn(prints(view, 0.2, &dice))
        }
        XCTAssertGreaterThan(model.score(prints(view, 0.2, &dice)), 0.6)
        for _ in 0..<20 { model.learn(prints(stranger, 0.2, &dice)) }
        XCTAssertLessThan(model.score(prints(stranger, 0.2, &dice)), 0.25)
    }

    func testBadInput() {
        var model = AppearanceModel()
        for _ in 0..<5 { model.learn([1, 2, 3]) }
        XCTAssertFalse(model.isReady, "identical crops say nothing")
        model.learn([.nan, 1, 2])
        model.learn([1, 2])
        model.learn([1, 2, 4])
        model.learn([1, 3, 3])
        XCTAssertTrue(model.isReady)
        XCTAssertEqual(model.score([1, 2]), 0.5, "another length: cannot tell")
    }
}

final class ObstacleTests: XCTestCase {
    private let nose = SensorMount(position: Vec3(0.1, 0, 0), yaw: 0), right = SensorMount(position: Vec3(0, 0.1, 0), yaw: .pi / 2)

    private func feed() -> ObstacleFeed {
        var f = ObstacleFeed()
        f.configure([nose, right])
        return f
    }

    func testRing() throws {
        var f = feed()
        XCTAssertEqual(f.expected, [.ring])
        XCTAssertEqual(f.reach(.ring), 0.3)
        XCTAssertEqual(f.reach(.depth), 0)
        XCTAssertFalse(f.isAlive(.ring, 100))
        XCTAssertEqual(f.opening(100).map(\.source), [.ring])
        // A wall two metres to the right: the sensor reports the straight distance to each point.
        let mm = (0..<64).map { zone -> UInt16 in UInt16(2000 / right.ray(zone: zone).y * 1) }
        let r = try XCTUnwrap(f.ring(RangeGrid(sensor: 1, cycle: 1, time: 5, mm: mm), 100))
        XCTAssertEqual(r.points.count, 64)
        XCTAssertEqual(r.frame, .body)
        for p in r.points { assertClose(p.position.y, 2.1, 0.01) }
        // One blind side is enough to hit something: the ring is as good as its most silent sensor.
        XCTAssertFalse(f.isAlive(.ring, 100))
        // Nothing seen still means that the sensor lives.
        XCTAssertEqual(f.ring(RangeGrid(sensor: 0, cycle: 2, time: 5.1, mm: Array(repeating: 0xFF00, count: 64)), 100.1)?.points.count, 0)
        XCTAssertTrue(f.isAlive(.ring, 100.9))
        assertClose(f.age(.ring, 100.9), 0.9)
        XCTAssertFalse(f.isAlive(.ring, 101.05))
        XCTAssertNil(f.ring(RangeGrid(sensor: 7, cycle: 2, time: 5.1, mm: mm), 100.1), "no such sensor")
        XCTAssertNil(f.ring(RangeGrid(sensor: 1, cycle: 2, time: 5.1, mm: [1, 2]), 100.1))
    }

    /// P6: what is above the drone before it takes off.
    func testOverhead() {
        var f = ObstacleFeed()
        f.configure([nose])
        XCTAssertEqual(f.overhead(4, 10), .unwatched)
        f.configure([nose, SensorMount(position: Vec3(0, 0, -0.05), yaw: 0, pitch: .pi / 2, looksUp: true)])
        XCTAssertEqual(f.overhead(4, 10), .unknown)
        func look(_ mm: [UInt16], _ now: Double) { _ = f.ring(RangeGrid(sensor: 1, cycle: 1, time: now, mm: mm), now) }
        let nothing = [UInt16](repeating: 0xFFFF, count: 64)
        look(nothing, 10)
        XCTAssertEqual(f.overhead(4, 10.4), .clear)
        XCTAssertEqual(f.overhead(4, 10.6), .unknown, "too long ago")
        // A roof at three metres: the zones look at it at an angle, and report the straight distance along their row and column.
        look([UInt16](repeating: 3000, count: 64), 11)
        assertClose(f.overhead(4, 11).distance, 3.05, 0.01)
        XCTAssertEqual(f.overhead(2.5, 11), .clear, "high enough")
        // One zone alone is noise, two are a branch.
        var mm = nothing
        mm[20] = 1500
        look(mm, 12)
        XCTAssertEqual(f.overhead(4, 12), .clear)
        mm[21] = 1500
        look(mm, 13)
        assertClose(f.overhead(4, 13).distance, 1.55, 0.01)
        // The sun shines into it.
        look([UInt16](repeating: 0xFFFE, count: 40) + [UInt16](repeating: 0xFFFF, count: 24), 14)
        XCTAssertEqual(f.overhead(4, 14), .blinded)
    }

    func testMaskedZonesAreIgnored() throws {
        var m = nose
        m.mask[0] = 0b0000_0001
        var f = ObstacleFeed()
        f.configure([m])
        XCTAssertEqual(f.ring(RangeGrid(sensor: 0, cycle: 1, time: 1, mm: Array(repeating: 1500, count: 64)), 9)?.points.count, 63)
    }

    func testScan() throws {
        var f = ObstacleFeed()
        f.configure([nose, right], LidarMount(.ld19, position: Vec3(0, 0, -0.06), reach: 7))
        XCTAssertEqual(f.expected, [.ring, .scan])
        XCTAssertEqual(f.reach(.scan), 6)       // by day
        f.light(9_000)
        XCTAssertEqual(f.reach(.scan), 7)       // the board passes on no more than this
        var bins = [UInt8](repeating: 0, count: 180)
        bins[1] = 100       // 5 m, 2° right of the nose
        bins[45] = 40       // 2 m on the right
        bins[90] = 255      // farther than it can say
        let reports = f.scan(LinkScan(sequence: 1, time: 3, bins: bins), 50), points = reports.flatMap(\.points)
        XCTAssertEqual(reports.map(\.points.count), [1, 1, 0, 0])
        assertClose(points[0].position, Vec3(5 * cos(radians(2)), 5 * sin(radians(2)), -0.06))
        assertClose(points[1].position, Vec3(0, 2, -0.06), 1e-9)
        // The turn ended at the tail when the notification was sent; the quarter right of the nose is 38 ms older than that.
        assertClose(reports[0].time, 50 - BoardClock.fastest - 0.0375, 0.0006)
        XCTAssertEqual([1, 0, 3, 2], reports.indices.sorted { reports[$0].time > reports[$1].time }, "right rear is the newest quarter")
        XCTAssertTrue(f.isAlive(.scan, 50.5))
        XCTAssertEqual(f.scan(LinkScan(sequence: 1, time: 3, bins: []), 50), [])
    }

    /// How fast each drone may fly in careful mode comes from the core's own braking distance; docs/DESIGN.md, section 6, has the
    /// table. With the scanner; the ring alone is too short for either drone until somebody has measured more.
    func testReachAndCarefulSpeed() {
        for (drone, sun, shade) in [(Drone.small, 3.0...4, 3.5...4), (.large, 2.5...3.6, 4.5...6)] {
            var f = ObstacleFeed(), settings = FlightSettings(drone)
            settings.firstFlights = false
            f.configure([], LidarMount(.stl27l, position: .zero))
            XCTAssertEqual(f.expected, [.scan], "the ring is an option")
            XCTAssert(sun.contains(settings.configuration(f).carefulSpeed() ?? 0), "\(settings.configuration(f).carefulSpeed() ?? 0)")
            XCTAssertEqual(settings.configuration(f).carefulSpeed(scanner: false), 0)
            f.light(5_000)
            XCTAssert(shade.contains(settings.configuration(f).carefulSpeed() ?? 0), "\(settings.configuration(f).carefulSpeed() ?? 0)")
            settings.obstacles = .open
            XCTAssertNil(settings.configuration(f).carefulSpeed())
            settings.obstacles = .careful
            f.configure([nose, right])
            for light in [50_000.0, 5_000, 20] {
                f.light(light)
                XCTAssertEqual(settings.configuration(f).carefulSpeed(), 0)
            }
            (settings.ringByDay, settings.ringInDimLight) = (0.4, 3)
            XCTAssertGreaterThan(settings.configuration(f).carefulSpeed() ?? 0, 0.4)
        }
    }

    /// A dull day is dim for the scanner, but not for the ring: daylight blinds its small sensors.
    func testLight() {
        var f = ObstacleFeed()
        f.configure([nose, right], LidarMount(.stl27l, position: .zero))
        for (light, ring, scanner) in [(60_000.0, 0.3, 6.0), (5_000, 0.3, 10), (15_000, 0.3, 10), (25_000, 0.3, 6), (50, 0.8, 10), (150, 0.8, 10), (300, 0.3, 10)] {
            f.light(light)
            XCTAssertEqual([f.reach(.ring), f.reach(.scan)], [ring, scanner], "\(light) lux")
        }
    }

    /// What the owner has measured on the drone replaces what the app assumes, within reason.
    func testMeasuredReachAndWind() {
        var f = ObstacleFeed(), settings = FlightSettings(.small)
        settings.firstFlights = false
        f.configure([nose, right], LidarMount(.stl27l, position: .zero))
        f.expect(.depth, true)
        let assumed = settings.configuration(f).carefulSpeed() ?? 0
        (settings.ringByDay, settings.scannerByDay, settings.depthByDay, settings.maxWind) = (0.2, 4.5, 3, 5)
        var c = settings.configuration(f)
        XCTAssertEqual([c.senseRange, c.scanRange, c.depthRange], [0.2, 4.5, 3])
        XCTAssertLessThan(c.carefulSpeed() ?? 9, assumed)
        // Measured only by day: no better in dim light. And the other way round.
        XCTAssertEqual(settings.reach(.scan), Reach(day: 4.5, dim: 4.5))
        (settings.scannerByDay, settings.scannerInDimLight) = (nil, 5)
        XCTAssertEqual(settings.reach(.scan), Reach(day: 5, dim: 5))
        settings.scannerInDimLight = 8
        XCTAssertEqual(settings.reach(.scan), Reach(day: 6, dim: 8))
        settings.ringInDimLight = 1.5
        f.light(20)
        c = settings.configuration(f)
        XCTAssertEqual([c.senseRange, c.scanRange, c.depthRange], [1.5, 8, 3])
        let pack = Pack.of(.small, .liion)
        assertClose(settings.windRating(pack).mean, 5)
        assertClose(settings.windRating(pack).gust, pack.gust * 5 / pack.wind)
        (settings.ringInDimLight, settings.scannerInDimLight, settings.depthInDimLight, settings.maxWind) = (40, 40, 40, 40)
        c = settings.configuration(f)
        XCTAssertEqual([c.senseRange, c.scanRange, c.depthRange], [3.5, 12, 5])
        assertClose(settings.windRating(pack).mean, pack.wind)
        assertClose(settings.windRating(pack).gust, pack.gust)
        // A number for a scanner makes none.
        f.configure([nose, right])
        XCTAssertEqual(settings.configuration(f).scanRange, 0)
    }

    func testDepthPictureAndRangeToThePerson() throws {
        var f = feed()
        let columns = 192, rows = 144, geometry = CameraGeometry(width: 192, height: 144, fx: 135, fy: 135, cx: 96, cy: 72)
        // Nothing within reach but a post at 2 m, 12 pixels wide, on the right of the upright picture; one noisy pixel.
        var depth = [Float](repeating: 9, count: columns * rows)
        for y in 0..<rows { for x in 150..<162 { depth[y * columns + x] = 2 } }
        depth[10 * columns + 20] = 0.5
        depth[11 * columns + 60] = .nan
        for mounting in [Mounting.upright, .upsideDown] {
            let r = try XCTUnwrap(f.depth(depth, columns: columns, rows: rows, geometry, mounting, time: 7, 7.1))
            XCTAssertEqual(r.time, 7)
            XCTAssertEqual(r.frame, .camera)
            XCTAssertFalse(r.points.isEmpty)
            XCTAssertLessThanOrEqual(r.points.count, 256)
            let side = mounting == .upright ? 1.0 : -1.0
            for p in r.points {
                XCTAssertEqual(p.position.z, 2)
                XCTAssertGreaterThan(side * p.position.x, 0.75)
                XCTAssertLessThan(side * p.position.x, 1.05)
            }
            // The post as a "person".
            let a = geometry.tangent(150, 5, mounting), b = geometry.tangent(162, 139, mounting)
            let person = Detection(xMin: min(a.x, b.x), yMin: min(a.y, b.y), xMax: max(a.x, b.x), yMax: max(a.y, b.y))
            let range = try XCTUnwrap(ObstacleFeed.range(to: person, depth, columns: columns, rows: rows, geometry, mounting))
            assertClose(range.range, 2 * (1 + pow(person.centre.x, 2) + pow(person.yMin + 0.35 * person.height, 2)).squareRoot(), 1e-6)
            let wide = Detection(xMin: person.xMin - 0.5, yMin: person.yMin, xMax: person.xMax + 0.5, yMax: person.yMax)
            XCTAssertNil(ObstacleFeed.range(to: wide, depth, columns: columns, rows: rows, geometry, mounting), "mostly background")
        }
        XCTAssertNil(f.depth([1, 2], columns: columns, rows: rows, geometry, .upright, time: 0, 0))
    }

    func testBoardClock() {
        var clock = BoardClock(), dice = Dice(5), worst = 0.0
        // The board booted 1000 s after the phone's clock started; notifications take 15 to 60 ms, some much longer.
        for i in 0..<2000 {
            let up = Double(i) * 0.1, delay = Double.random(in: 0.015...0.06, using: &dice) + (i % 50 == 0 ? 0.4 : 0)
            let t = clock.phoneTime(up, 1000 + up + delay)
            if i > 50 { worst = max(worst, abs(t - 1000 - up)) }
        }
        XCTAssertLessThan(worst, 0.01)
        // After a restart of the board its clock begins again.
        assertClose(clock.phoneTime(0.5, 1300), 1300 - BoardClock.fastest, 1e-9)
    }
}
