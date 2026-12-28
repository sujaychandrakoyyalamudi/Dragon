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
    }

    func testLearnsNewViews() {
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
        XCTAssertGreaterThan(model.score(prints(front, 0.2, &dice)), 0.6)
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

    /// The first crops are nearly the same picture. What a person looks like from the side and in motion comes later.
    func testLearnsHowMuchPeopleVary() {
        var dice = Dice(5), model = AppearanceModel()
        let me = (0..<128).map { _ in Float(dice.normal()) }, other = (0..<128).map { _ in Float(dice.normal()) }
        for _ in 0..<3 { model.learn(prints(me, 0.03, &dice)) }
        XCTAssertLessThan(model.score(prints(me, 0.3, &dice)), 0.1, "compared with crops of somebody who stands still")
        for _ in 0..<6 { model.learn(prints(me, 0.3, &dice)) }
        for _ in 0..<50 {
            XCTAssertGreaterThan(model.score(prints(me, 0.3, &dice)), 0.7)
            XCTAssertLessThan(model.score(prints(other, 0.3, &dice)), 0.25)
        }
    }
}

/// Who gets which likeness in which picture.
final class LooksTests: XCTestCase {
    private var looks = Looks(), dice = Dice(6), time = 10.0, asked: [Int] = []
    /// What the core is told about the first of the people.
    private var status = TrackStatus.tracking, lock = 1, subject: Int? = 0, expected = 0.0, isUrgent = false
    /// The core's answer comes only after the next picture.
    private var isLate = false, late: (() -> Void)?
    private var likenesses: [Likeness?] = []
    private lazy var faces = (0..<8).map { _ in (0..<64).map { _ in Float(dice.normal()) } }

    /// How tall some of them are in the picture; everybody else 0.3.
    private var heights: [Int: Double] = [:]

    private func box(_ who: (face: Int, x: Double)) -> Detection {
        let h = heights[who.face] ?? 0.3
        return Detection(xMin: who.x - h / 6, yMin: -h / 2, xMax: who.x + h / 6, yMax: h / 2)
    }

    /// One picture, 1/15 s after the last: `who` stands where. Returns the scores; `asked` has those who were compared.
    @discardableResult
    private func see(_ who: [(face: Int, x: Double)]) -> [Double?] {
        time += 1.0 / 15
        var people = who.map(box)
        asked = []
        looks.score(&people, time, expected: (expected, 0)) { i in
            asked.append(who[i].face)
            return who[i].face < 0 ? nil : faces[who[i].face].map { $0 + Float(0.1 * dice.normal()) }
        }
        late?()
        late = nil
        let answer = { [self, time, lock, subject, status, isUrgent] in looks.learn(time, lock: lock, subject: subject, status, isUrgent: isUrgent) }
        if isLate { late = answer } else { answer() }
        likenesses = people.map(\.likeness)
        return people.map(\.appearance)
    }

    func testEverybodyHasAScoreInEveryPicture() throws {
        XCTAssertEqual(see([(0, 0)]), [nil], "chosen this moment")
        var pictures = 0
        while see([(0, 0)]) == [nil] { pictures += 1 }
        XCTAssertLessThan(pictures, 12, "three crops take 0.6 s")
        // Followed for a while, with nobody else around: a look a second, and a score in every picture.
        for _ in 0..<190 { see([(0, 0)]) }
        var compared = 0
        for _ in 0..<45 {
            XCTAssertGreaterThanOrEqual(try XCTUnwrap(see([(0, 0)])[0]), 0.5)
            compared += asked.count
        }
        XCTAssertEqual(compared, 3)
        // A stranger comes in, and is compared at once. The detector misses them now and then: what was found out stays.
        subject = 1
        for i in 0..<30 {
            if i % 5 == 4 {
                subject = 0
                see([(0, 0)])
            }
            subject = 1
            let s = see([(1, 0.4), (0, 0)])
            XCTAssertLessThan(try XCTUnwrap(s[0]), 0.1)
            XCTAssertGreaterThan(try XCTUnwrap(s[1]), 0.5)
        }
        // Lost, and a stranger alone in the picture: that is the one that the core must not take.
        (subject, status) = (nil, .searching)
        for _ in 0..<30 { see([]) }
        for _ in 0..<4 { XCTAssertLessThan(try XCTUnwrap(see([(6, 0.1)])[0]), 0.1) }
        // The person is back.
        for _ in 0..<4 { XCTAssertGreaterThan(try XCTUnwrap(see([(0, -0.3)])[0]), 0.6) }
        // Vision cannot say anything about this one: never compared.
        for _ in 0..<4 { XCTAssertEqual(see([(-1, 0.6)]), [nil]) }
    }

    /// Between two comparisons everybody keeps their last result, in every picture: the core would take the person in the pictures with scores, and somebody
    /// beside them in the others. No result is older than a second.
    func testResultsAreRepeated() throws {
        let crowd = (0..<13).map { (face: $0, x: 0.4 * Double($0)) }
        faces = (0..<13).map { _ in (0..<64).map { _ in Float(dice.normal()) } }
        while see([(0, 0), (1, 0.4)])[0] == nil {}
        // `count` people. Everybody has a score from the second picture on, or from the fourth on if there are thirteen.
        for (count, pictures, oldest) in [(2, 1, 0.2), (4, 1, 0.2), (5, 2, 0.4), (7, 2, 0.4), (13, 4, 0.8)] {
            var last: [Likeness?] = []
            for i in 0..<60 {
                let s = see(Array(crowd.prefix(count)))
                for j in 0..<count where i + 1 >= pictures {
                    let one = try XCTUnwrap(likenesses[j], "\(count) people, number \(j) in picture \(i)")
                    XCTAssertEqual(try XCTUnwrap(s[j]), one.value)
                    XCTAssertEqual(one.value > 0.6, j == 0)
                    XCTAssertLessThan(time - one.time, (j == 0 ? 0.2 : oldest) + 0.001, "\(count) people, number \(j)")
                    if i >= pictures, !asked.contains(j) { XCTAssertEqual(one, last[j], "the same as before") }
                }
                XCTAssertLessThanOrEqual(asked.count, 4)
                last = likenesses
            }
        }
        // Vision fails. The last results are good for a second, then nobody has one.
        for _ in 0..<10 { see([(0, 0), (1, 0.4)]) }
        let compared = try likenesses.map { try XCTUnwrap($0).time }
        for _ in 0..<20 {
            let s = see([(-1, 0), (-1, 0.4)])
            for i in 0...1 { XCTAssertEqual(s[i] != nil, time - compared[i] <= 1, "\(i), \(time - compared[i]) s") }
        }
        XCTAssertEqual(likenesses, [nil, nil])
        // No pictures for more than half a second: somebody else may stand there now.
        for _ in 0..<5 { see([(0, 0), (1, 0.4)]) }
        time += 0.5
        see([(0, 0), (1, 0.4)])
        XCTAssertEqual(asked, [0, 1])
        XCTAssertEqual(likenesses.map { $0?.time }, [time, time])
    }

    /// Two people touch in the picture. The detector finds one of them, and then only the other, who is not to get the result of the first.
    func testFoundInTurn() throws {
        while see([(0, 0), (1, 0.4)])[0] == nil {}
        for gone in 1...6 {
            for _ in 0..<20 { see([(0, 0), (1, 0.09)]) }
            for _ in 0..<gone { XCTAssertGreaterThan(try XCTUnwrap(see([(0, 0)])[0]), 0.6) }
            subject = nil
            XCTAssertLessThan(try XCTUnwrap(see([(1, 0.02)])[0]), 0.1, "\(gone) pictures without them")
            for _ in 0..<gone { XCTAssertLessThan(try XCTUnwrap(see([(1, 0.05)])[0]), 0.1) }
            XCTAssertGreaterThan(try XCTUnwrap(see([(0, 0)])[0]), 0.6, "\(gone) pictures without the person")
            subject = 0
        }
    }

    /// After somebody stood close to the person every picture is compared for a while. That does not prove any sooner that it is still them.
    func testManyComparisonsAreNoProof() throws {
        for (pictures, isProof) in [(13, false), (30, true)] {
            looks = Looks()
            for _ in 0..<40 { see([(0, 0)]) }
            for _ in 0..<20 { see([(0, 0), (1, 0.05)]) }
            for i in 0..<pictures {
                see([(0, 0), (1, 0.5)])
                if i < 13 { XCTAssert(asked.contains(0), "\(i)") }
            }
            // Face 2: the same person from behind, if that is still them.
            let least = try (0..<4).map { _ in try XCTUnwrap(see([(2, 0), (1, 0.5)])[0]) }.min()
            XCTAssertEqual(least, isProof ? 0.5 : 0, "\(pictures)")
        }
    }

    /// The person is followed for `pictures`, and seen in all of them. Longest time from one comparison to the next.
    private func follow(_ pictures: Int, file: StaticString = #filePath, line: UInt = #line) throws -> Double {
        var latest = asked.isEmpty ? nil : time, longest = 0.0
        for _ in 0..<pictures {
            XCTAssertGreaterThan(try XCTUnwrap(see([(0, 0)])[0], file: file, line: line), 0.6, file: file, line: line)
            guard !asked.isEmpty else { continue }
            (longest, latest) = (max(longest, latest.map { time - $0 } ?? 0), time)
        }
        return longest
    }

    /// The core has doubts for up to 12 seconds when somebody comes back, and wants to know soon whether it is still the same person.
    func testComparesOftenAfterAGap() throws {
        for (missed, others) in [(3, false), (8, false), (40, false), (1, true)] {
            (looks, status, subject) = (Looks(), .tracking, 0)
            for i in 0..<220 { see(others && i > 210 ? [(0, 0), (1, 0.3)] : [(0, 0)]) }
            (status, subject) = (.coasting, nil)
            for _ in 0..<missed { see([]) }
            (status, subject) = (.tracking, 0)
            see([(0, 0)])
            XCTAssertEqual(asked, [0], "at once, \(missed) missed")
            XCTAssertLessThan(try follow(178), 0.201, "\(missed) missed")
            XCTAssertGreaterThan(try follow(60), 0.9, "and then seldom again, \(missed) missed")
        }
        // Nobody else can have taken their place in a single missed picture: no doubt, and no work.
        subject = nil
        see([])
        subject = 0
        see([(0, 0)])
        XCTAssertEqual(asked, [0])
        XCTAssertGreaterThan(try follow(60), 0.9)
        // Before a start the app wants to see that it knows them.
        isUrgent = true
        see([(0, 0)])
        XCTAssertLessThan(try follow(60), 0.201)
        // Also with fewer pictures: in every one of them, if every second one would be too late.
        for step in [1.0 / 30, 0.09, 0.12, 0.15, 0.19] {
            var latest = time
            for _ in 0..<60 {
                time += step - 1.0 / 15
                see([(0, 0)])
                if !asked.isEmpty { latest = time }
                XCTAssertLessThan(time - latest, 0.2 - step + 0.002, "\(step)")
            }
        }
    }

    /// The picture after the next may be there before the core has answered. That changes nothing for a person who turns round beside somebody else.
    func testAnswersComeLate() throws {
        isLate = true
        while see([(0, 0), (1, 0.5)])[1] ?? 1 > 0.1 {}
        for _ in 0..<20 { see([(0, 0), (1, 0.5)]) }
        for _ in 0..<3 {
            XCTAssertGreaterThanOrEqual(try XCTUnwrap(see([(2, 0), (1, 0.5)])[0]), 0.5)
            if let real = likenesses[0], real.time == time { XCTAssertLessThan(real.value, 0.1, "and the app itself knows better") }
        }
    }

    /// Somebody comes out from behind the tree behind which the person has gone, and the core takes them for the person. It must hear what they look
    /// like, and must not make them the person by that.
    func testStrangerComesInstead() throws {
        for (missed, others) in [(4, false), (12, false), (2, true)] {
            (looks, status, subject) = (Looks(), .tracking, 0)
            for _ in 0..<70 { see(others ? [(0, 0), (1, 0.4)] : [(0, 0)]) }
            (status, subject) = (.coasting, nil)
            for _ in 0..<missed { see([]) }
            (status, subject) = (.tracking, 0)
            for i in 0..<38 { XCTAssertLessThan(try XCTUnwrap(see([(1, 0)])[0]), 0.25, "\(missed) missed, picture \(i)") }
            // The person themselves is known at once, and somewhere else, too.
            (status, subject) = (.searching, nil)
            see([])
            XCTAssertGreaterThan(try XCTUnwrap(see([(0, 0.7)])[0]), 0.6)
        }
    }

    /// The core may take somebody for the person who looks a little like them. The app must not learn what they look like, however long it lasts: then nothing
    /// would ever show the mistake. `score`: all their comparisons are just right. Nil: nine of ten are good, and one is wrong.
    func testSomebodyAlike() throws {
        XCTAssertEqual(faces.count, 8)
        for (part, score) in [(Float(0.16), 0.73), (0.17, 0.68), (0.3, nil)] as [(Float, Double?)] {
            (looks, status, subject, dice) = (Looks(), .tracking, 0, Dice(6))
            faces = Array(faces.prefix(8)) + [zip(faces[0], faces[1]).map { $0 + part * ($1 - $0) }]
            for _ in 0..<200 { see([(0, 0)]) }
            (status, subject) = (.coasting, nil)
            for _ in 0..<12 { see([]) }
            (status, subject) = (.tracking, 0)
            var values: [Double] = [], compared = 0
            while compared < 300 {
                let isAlike = score != nil || compared % 10 == 9
                see([(isAlike ? 8 : 0, 0)])
                compared += asked.count
                if isAlike, !asked.isEmpty { values.append(try XCTUnwrap(likenesses[0]?.value)) }
            }
            let half = values.count / 2
            for some in [values.prefix(half), values.suffix(half)] { XCTAssertEqual(some.reduce(0, +) / Double(half), score ?? 0, accuracy: 0.05, "\(part)") }
        }
        // The person themselves, back again, is known for certain soon. Then the app goes on learning, also what they look like from another side.
        (status, subject) = (.coasting, nil)
        for _ in 0..<12 { see([]) }
        (status, subject) = (.tracking, 0)
        for _ in 0..<40 { see([(0, 0)]) }
        for _ in 0..<40 { see([(2, 0)]) }
        XCTAssertGreaterThan(try XCTUnwrap(likenesses[0]?.value), 0.6)
    }

    /// The opinion about one of them must not go over to the other.
    func testPeopleCross() throws {
        while see([(0, 0), (1, 0.5)])[1] ?? 1 > 0.1 {}
        for i in 0..<30 {
            let x = 0.5 - Double(i) / 30, s = see([(0, 0), (1, x)])
            // Who is who is open as long as their boxes overlap. Then the scores are those of a comparison, or no opinion.
            XCTAssertGreaterThanOrEqual(try XCTUnwrap(s[0]), 0.5, "\(x)")
            XCTAssertLessThanOrEqual(try XCTUnwrap(s[1]), 0.5, "\(x)")
            subject = 0
        }
    }

    /// Seen from behind, or in the shade, a person may look like somebody else. That must not end the tracking while nobody else is near.
    func testUnmistakable() throws {
        var people = [box((0, 0))]
        for _ in 0..<40 { see([(0, 0)]) }
        // As if the person had changed their clothes. The detector misses some pictures, and the camera turns meanwhile.
        for i in 0..<40 {
            guard i % 9 < 7 else {
                subject = nil
                see([])
                continue
            }
            subject = 0
            XCTAssertGreaterThanOrEqual(try XCTUnwrap(see([(1, i % 9 == 0 ? 0.1 : 0)])[0]), 0.5)
        }
        // Both looks are known now.
        for face in [1, 0] {
            time += 2
            looks.score(&people, time, expected: nil) { _ in faces[face] }
            XCTAssertGreaterThan(try XCTUnwrap(people[0].appearance), 0.9)
        }
        // More than a second out of sight: whoever comes then has to look right.
        (status, subject) = (.coasting, nil)
        for _ in 0..<17 { see([]) }
        for _ in 0..<4 { see([(2, 0)]) }
        XCTAssertLessThan(try XCTUnwrap(see([(2, 0)])[0]), 0.25)
        // And so has everybody who stands so close to the person that one could be taken for the other.
        (status, subject) = (.tracking, 0)
        for _ in 0..<40 { see([(0, 0)]) }
        for _ in 0..<4 { see([(3, 0.08), (0, 0)]) }
        subject = 1
        XCTAssertLessThan(try XCTUnwrap(see([(3, 0.08), (0, 0)])[0]), 0.25)
        for _ in 0..<4 { see([(3, 0)]) }
        XCTAssertLessThan(try XCTUnwrap(see([(3, 0)])[0]), 0.25)
    }

    /// Somebody far behind the person, who is small in the picture, cannot be taken for them, and does not hide them. So turning round in front of
    /// them does no harm. Somebody of about their size may be them, and somebody larger stands in front of them.
    func testSomebodyFarBehind() throws {
        for (height, harmless) in [(0.1, true), (0.14, true), (0.2, false), (0.3, false), (0.8, false)] {
            (looks, heights, asked) = (Looks(), [1: height], [])
            for _ in 0..<200 { see([(0, 0), (1, 0.5)]) }
            for _ in 0..<3 { see([(0, 0), (1, 0.03)]) }
            // Face 2: the same person from behind.
            var least = 1.0
            for _ in 0..<8 { least = min(least, try XCTUnwrap(see([(2, 0), (1, 0.03)])[0])) }
            XCTAssertEqual(least, harmless ? 0.5 : 0, "\(height)")
            let known = try XCTUnwrap(likenesses[0]?.value)
            XCTAssertEqual(known > 0.6, harmless, "\(height) \(known)")
            XCTAssertLessThan(try XCTUnwrap(likenesses[1]?.value), 0.25)
            // Missed for a picture. Only somebody near them could have come instead.
            for (x, new, isFar) in [(0.4, 4, false), (0.5, 3, height < 0.8), (1.3, 5, true)] {
                for _ in 0..<200 { see([(0, 0), (1, x)]) }
                subject = nil
                see([(1, x)])
                subject = 0
                XCTAssertEqual(try XCTUnwrap(see([(new, 0), (1, x)])[0]), harmless || isFar ? 0.5 : 0, "\(height) \(x)")
            }
        }
    }

    /// The person turns round once before the start. What the core hears of them must stay good enough for it all the time, although their looks change, and
    /// in the end the app must know them from behind. The detector may miss them meanwhile, and there may be others in the picture.
    func testTurningRound() throws {
        for (missed, other, isStill, works) in [
            (0, nil, false, true), (2, nil, false, true), (3, nil, false, false), (6, nil, true, true), (7, nil, true, false),
            (2, 0.6, false, true), (6, 0.6, true, true), (1, 0.4, true, false), (0, 0.4, true, true),
        ] as [(Int, Double?, Bool, Bool)] {
            var dice = Dice(6), looks = Looks(), time = 10.0, least = 1.0
            func some(_ size: Double) -> [Double] { (0..<32).map { _ in size * dice.normal() } }
            let person = some(0.8), front = some(0.5), side = some(0.5), stranger = some(0.8)
            func print(_ angle: Double?) -> [Float] {
                let noise = some(0.15)
                guard let angle else { return zip(stranger, noise).map { Float($0 + $1) } }
                let seen = zip(front, side).map { $0 * cos(angle) + $1 * sin(angle) }
                return zip(zip(person, seen), noise).map { Float($0.0 + $0.1 + $1) }
            }
            /// `angle`: how far they have turned; nil = missed.
            func see(_ angle: Double?) -> Detection? {
                time += 1.0 / 15
                let me = angle.map { (angle: Optional($0), box: box((0, 0))) }, they = other.map { (angle: Double?.none, box: box((1, $0))) }
                let all = [me, they].compactMap { $0 }
                var people = all.map(\.box)
                looks.score(&people, time, expected: (0, 0)) { print(all[$0].angle) }
                looks.learn(time, lock: 1, subject: me == nil ? nil : 0, me == nil ? .coasting : .tracking, isUrgent: true, isStill: isStill)
                return me == nil ? nil : people[0]
            }
            for _ in 0..<60 { _ = see(0) }
            for i in 0..<90 {
                let isMissed = i >= 25 && i < 25 + missed
                least = min(least, see(isMissed ? nil : 2 * .pi * Double(i) / 90)?.appearance ?? 1)
            }
            let name = "\(missed) missed, somebody else at \(other ?? .infinity), on the ground: \(isStill)"
            XCTAssertEqual(least >= 0.5, works, "\(name): \(least)")
            for _ in 0..<5 { _ = see(0) }
            let behind = (0..<8).compactMap { _ in see(.pi)?.likeness?.value }.last ?? 0
            XCTAssertEqual(behind > 0.6, works, "\(name): \(behind)")
        }
    }

    /// Somebody else is chosen: what was known goes, even if the app saw no moment without a person.
    func testAnotherPerson() throws {
        for _ in 0..<40 { see([(0, 0), (1, 0.5)]) }
        XCTAssertNotNil(see([(0, 0), (1, 0.5)])[0])
        (lock, subject, expected) = (2, 1, 0.5)
        see([(0, 0), (1, 0.5)])
        XCTAssertEqual(see([(0, 0), (1, 0.5)]), [nil, nil])
        for _ in 0..<20 { see([(0, 0), (1, 0.5)]) }
        let s = see([(0, 0), (1, 0.5)])
        XCTAssertLessThan(try XCTUnwrap(s[0]), 0.25)
        XCTAssertGreaterThan(try XCTUnwrap(s[1]), 0.6)
        // Nobody is chosen.
        (status, subject) = (.idle, nil)
        see([(0, 0)])
        XCTAssertEqual(see([(0, 0)]), [nil])
    }
}

/// Whether the comparison of looks can be trusted with moving along with the person.
final class RecognitionTests: XCTestCase {
    /// Compares every `step` seconds, for `seconds`. Returns when it began to work or stopped working.
    private func compare(_ r: inout Recognition, _ likeness: Double?, others: Double? = nil, every step: Double = 0.2, from t: Double, for seconds: Double,
                         counts: Bool = true) -> Double? {
        let before = r.works
        for i in 0...Int((seconds / step).rounded()) {
            r.see(likeness, others: others, counts: counts, t + Double(i) * step)
            if r.works != before { return t + Double(i) * step }
        }
        return nil
    }

    func testTenInARow() {
        var r = Recognition()
        XCTAssertFalse(r.works)
        assertClose(compare(&r, 0.6, from: 5, for: 10), 6.8, 1e-6)
        // Too seldom: ten of them take longer than three seconds.
        r = Recognition()
        XCTAssertNil(compare(&r, 1, every: 0.35, from: 0, for: 30))
        // A bad one in between, somebody else who looks like them, a place where they need not be known, no comparison at all.
        for (likeness, others, counts) in [(0.59, nil, true), (1, 0.4, true), (1, nil, false)] as [(Double, Double?, Bool)] {
            r = Recognition()
            XCTAssertNil(compare(&r, 1, others: 0.39, from: 0, for: 1.6))
            r.see(likeness, others: others, counts: counts, 1.8)
            XCTAssertNil(compare(&r, 1, from: 2, for: 1.6), "\(likeness) \(counts)")
            XCTAssertNotNil(compare(&r, 1, from: 3.8, for: 0), "\(likeness) \(counts)")
        }
        // Compared in every picture, as beside somebody else: pictures in quick succession say the same.
        r = Recognition()
        assertClose(compare(&r, 1, every: 1.0 / 15, from: 0, for: 30), 9 * 2.0 / 15, 1e-6)
        r = Recognition()
        XCTAssertNil(compare(&r, nil, from: 0, for: 60))
        // Pictures without a comparison in between do no harm, but it has to be the same stay in the picture.
        for t in stride(from: 100.0, to: 101.75, by: 0.1) { r.see((t * 10).rounded().truncatingRemainder(dividingBy: 2) == 0 ? 1 : nil, others: nil, counts: true, t) }
        XCTAssertFalse(r.works)
        XCTAssertNil(compare(&r, 1, from: 102.3, for: 1.6))
        XCTAssertNotNil(compare(&r, 1, from: 104.1, for: 0))
    }

    func testTwentySecondsWithoutAGoodOne() {
        func works() -> Recognition {
            var r = Recognition()
            assertClose(compare(&r, 1, from: 0, for: 2), 1.8, 1e-6)
            return r
        }
        var r = works()
        assertClose(compare(&r, 0.59, from: 2, for: 60), 21.8 + 0.2, 0.01)
        assertClose(compare(&r, 1, from: 30, for: 5), 31.8, 1e-6, "it can come back")
        // No comparisons at all count the same.
        r = works()
        assertClose(compare(&r, nil, every: 0.1, from: 2, for: 60), 21.9, 0.01)
        // Five good ones in a row now and then are enough, also when somebody else looks like them: that cannot be helped any more. Four are not.
        r = works()
        for k in 0..<10 {
            XCTAssertNil(compare(&r, 0.3, others: 0.9, from: 2 + Double(k) * 20, for: 18.6))
            XCTAssertNil(compare(&r, 0.6, others: 0.9, from: 20.8 + Double(k) * 20, for: 0.8))
        }
        r = works()
        for i in 10..<130 { r.see(i % 5 == 0 ? 0.59 : 1, others: nil, counts: true, Double(i) * 0.2) }
        XCTAssertFalse(r.works)
        // Whoever is out of sight cannot look like themselves. It begins to count anew when they are back.
        r = works()
        XCTAssertNil(compare(&r, 0.3, from: 2, for: 15))
        assertClose(compare(&r, 0.3, from: 40, for: 60), 60.2, 0.01)
    }

    /// A picture is searched as a whole, and an enlarged part of it once more. Everybody is to be in it once.
    func testEverybodyOnce() {
        func person(_ x: Double, _ y: Double, _ height: Double, _ confidence: Double) -> Detection {
            Detection(xMin: x - 0.2 * height, yMin: y - height / 2, xMax: x + 0.2 * height, yMax: y + height / 2, confidence: confidence)
        }
        let far = person(0.1, 0, 0.05, 0.4), near = person(-0.5, 0.2, 0.6, 0.9), again = person(0.102, 0.002, 0.054, 0.8), unseen = person(0.15, 0, 0.04, 0.7)
        XCTAssertEqual(Detection.join([far, near], [again, unseen]), [near, again, unseen])
        XCTAssertEqual(Detection.join([far, near], []), [far, near])
        XCTAssertEqual(Detection.join([], [again]), [again])
        // Somebody small in front of somebody large, and two people side by side, are not the same.
        let large = person(0.1, 0, 0.6, 0.9), beside = person(0.115, 0, 0.05, 0.9)
        XCTAssertEqual(Detection.join([large], [again]), [large, again])
        XCTAssertEqual(Detection.join([beside], [person(0.1, 0, 0.05, 0.9)]).count, 2)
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
        // Two seconds on its way: what it says is over, and the sensor counts as silent.
        XCTAssertEqual(f.scan(LinkScan(sequence: 2, time: 3.1, bins: bins), 52.1), [])
        XCTAssertFalse(f.isAlive(.scan, 52.1))
        XCTAssertEqual(f.scan(LinkScan(sequence: 3, time: 5.1, bins: bins), 52.1).count, 4)
        // Never from the future, not even when the board's clock runs too fast.
        XCTAssert(f.scan(LinkScan(sequence: 4, time: 5.6, bins: bins), 52.3).allSatisfy { $0.time <= 52.3 })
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
            settings.firstFlights = true
            XCTAssertNil(settings.configuration(f).carefulSpeed(), "only over an open, empty place")
            settings.firstFlights = false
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
        let pack = Pack.of(.small, .lipo)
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
