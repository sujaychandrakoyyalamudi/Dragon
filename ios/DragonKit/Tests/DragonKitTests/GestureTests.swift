import XCTest
@testable import DragonKit

/// A stick figure: upper body in metres, turned, tilted, scaled and shaken like a detector's output.
struct Figure {
    /// Upper arm and forearm directions, degrees from hanging down, outwards positive. Left arm, right arm.
    var left = (upper: 10.0, lower: 10.0), right = (upper: 10.0, lower: 10.0)
    var facingAway = false
    /// Turn of the body about its long axis, degrees: 90 = side view.
    var turn = 0.0
    /// Roll of the picture, radians.
    var roll = 0.0
    var noise = 0.0
    var hidden: Set<BodyPose.Joint> = []

    static let down = Figure()
    static let y = Figure(left: (150, 160), right: (150, 160))
    static let one = Figure(left: (178, 182), right: (10, 10))
    static let t = Figure(left: (90, 88), right: (92, 90))
    static let crossed = Figure(left: (188, 235), right: (188, 235))
    static let handsOnHead = Figure(left: (130, 250), right: (130, 250))
    static let akimbo = Figure(left: (45, -45), right: (45, -45))
    static let oneOut = Figure(left: (90, 90), right: (10, 10))
    static let binoculars = Figure(left: (60, 215), right: (60, 215))

    func pose(_ time: Double, _ dice: inout Dice) -> BodyPose {
        let widthScale = cos(radians(turn)) * (facingAway ? 1 : -1)        // facing: the person's left is on the right side of the picture
        func arm(_ sign: Double, _ a: (upper: Double, lower: Double)) -> [(Double, Double)] {
            let s = (0.19 * sign, 0.0)
            let e = (s.0 + 0.29 * sin(radians(a.upper)) * sign, s.1 - 0.29 * cos(radians(a.upper)))
            let w = (e.0 + 0.27 * sin(radians(a.lower)) * sign, e.1 - 0.27 * cos(radians(a.lower)))
            return [s, e, w]
        }
        let l = arm(-1, left), r = arm(1, right)
        let points: [(BodyPose.Joint, (Double, Double))] = [
            (.nose, (0, 0.24)), (.neck, (0, 0.04)), (.leftShoulder, l[0]), (.leftElbow, l[1]), (.leftWrist, l[2]),
            (.rightShoulder, r[0]), (.rightElbow, r[1]), (.rightWrist, r[2]), (.leftHip, (-0.12, -0.5)), (.rightHip, (0.12, -0.5)),
        ]
        var joints: [BodyPose.Joint: BodyPose.Point] = [:]
        for (joint, p) in points where !hidden.contains(joint) {
            let x = p.0 * widthScale + noise * dice.normal(), y = -p.1 + noise * dice.normal()
            // A camera rolled clockwise shows the scene turned the other way.
            joints[joint] = .init(300 * (x * cos(roll) + y * sin(roll)) + 500, 300 * (-x * sin(roll) + y * cos(roll)) + 400, confidence: 0.8)
        }
        return BodyPose(time: time, joints: joints)
    }
}

final class GestureTests: XCTestCase {
    private func classify(_ f: Figure) -> Gesture? {
        var dice = Dice(1)
        return GestureClassifier.classify(f.pose(0, &dice), roll: f.roll)
    }

    func testTheFourSigns() {
        for away in [false, true] {
            for roll in [-0.35, 0, 0.35] {
                for turn in [-35.0, 0, 35] {
                    for (figure, want) in [(Figure.y, Gesture.bothArmsUp), (.one, .oneArmUp), (.t, .armsOut), (.crossed, .armsCrossed)] {
                        var f = figure
                        (f.facingAway, f.roll, f.turn) = (away, roll, turn)
                        XCTAssertEqual(classify(f), want, "away \(away) roll \(roll) turn \(turn)")
                    }
                }
            }
        }
    }

    func testOtherPosturesAreNoSigns() {
        for figure in [Figure.down, .handsOnHead, .akimbo, .oneOut, .binoculars] { XCTAssertNil(classify(figure), "\(figure)") }
        for figure in [Figure.y, .one, .t, .crossed] {      // from the side the arms cannot be told apart
            var f = figure
            f.turn = 85
            XCTAssertNil(classify(f))
        }
    }

    func testHiddenJoints() {
        for joint in [BodyPose.Joint.leftWrist, .rightWrist, .leftShoulder, .leftElbow] {
            var f = Figure.y
            f.hidden = [joint]
            XCTAssertNil(classify(f))
        }
        var f = Figure.crossed
        f.hidden = [.leftHip, .rightHip, .nose, .neck]
        f.roll = 0.3
        XCTAssertEqual(classify(f), .armsCrossed, "upright from the camera's roll when the hips are not visible")
    }

    /// Shows figures one after the other at 10 pictures a second and returns the signs that were reported.
    private func play(_ show: [(Figure?, Double)], noise: Double = 0.012, dropout: Double = 0.1, seed: UInt64 = 1) -> [(Double, Gesture)] {
        var dice = Dice(seed), classifier = GestureClassifier(), t = 0.0, out: [(Double, Gesture)] = []
        for (figure, seconds) in show {
            let end = t + seconds
            while t < end {
                t += 0.1
                var pose: BodyPose?
                if var f = figure, Double.random(in: 0..<1, using: &dice) >= dropout {
                    f.noise = noise
                    pose = f.pose(t, &dice)
                }
                if let g = classifier.update(pose, t) { out.append((t, g)) }
            }
        }
        return out
    }

    func testHoldTimeAndOncePerSign() {
        for seed in 1...50 {
            for (figure, want) in [(Figure.y, Gesture.bothArmsUp), (.one, .oneArmUp), (.t, .armsOut), (.crossed, .armsCrossed)] {
                let got = play([(.down, 2), (figure, 5), (.down, 2)], seed: UInt64(seed))
                XCTAssertEqual(got.map(\.1), [want], "seed \(seed)")
                let at = (got.first?.0 ?? 99) - 2
                XCTAssert(at >= GestureClassifier.hold(want) - 0.15 && at < GestureClassifier.hold(want) + 1, "\(want) after \(at) s")
            }
        }
    }

    func testShortSignsDoNotCount() {
        for seed in 1...50 {
            XCTAssertEqual(play([(.down, 1), (.t, 0.5), (.y, 0.8), (.t, 0.5), (.down, 1), (.crossed, 0.4), (.down, 1)], seed: UInt64(seed)).count, 0)
        }
    }

    func testSameSignAgainAfterArmsDown() {
        XCTAssertEqual(play([(.one, 2), (.down, 1.5), (.one, 2)]).map(\.1), [.oneArmUp, .oneArmUp])
        XCTAssertEqual(play([(.y, 2), (.crossed, 2)]).map(\.1), [.bothArmsUp, .armsCrossed], "another sign counts at once")
    }

    func testLosingThePersonStartsOver() {
        XCTAssertEqual(play([(.y, 0.8), (nil, 1), (.y, 0.8)], dropout: 0).count, 0)
    }

    /// Walking, gesticulating: ten minutes of random arm positions between down and shoulder height give no sign.
    func testEverydayMovement() {
        var dice = Dice(9), show: [(Figure?, Double)] = []
        for _ in 0..<1200 {
            func arm() -> (Double, Double) {
                let upper = Double.random(in: -20...70, using: &dice)
                return (upper, upper + Double.random(in: 0...120, using: &dice))
            }
            var f = Figure(left: arm(), right: arm())
            f.turn = Double.random(in: -60...60, using: &dice)
            show.append((f, 0.5))
        }
        XCTAssertEqual(play(show).count, 0)
    }
}
