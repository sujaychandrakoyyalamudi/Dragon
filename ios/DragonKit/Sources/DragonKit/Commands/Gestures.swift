import Foundation

/// Joints of one person in one picture. Any unit that is the same in both directions; y down. Left and right are the
/// person's own.
public struct BodyPose: Equatable, Sendable {
    // Not a type of its own at the top: some of Apple's frameworks have a `Joint` too.
    public enum Joint: String, CaseIterable, Codable, Sendable {
        case nose, neck, leftShoulder, rightShoulder, leftElbow, rightElbow, leftWrist, rightWrist, leftHip, rightHip
    }

    public struct Point: Equatable, Sendable {
        public var x, y, confidence: Double

        public init(_ x: Double, _ y: Double, confidence: Double = 1) { (self.x, self.y, self.confidence) = (x, y, confidence) }
    }

    public var time: Double
    public var joints: [Joint: Point]

    public init(time: Double, joints: [Joint: Point]) { (self.time, self.joints) = (time, joints) }
}

public enum Gesture: String, Codable, Sendable {
    /// Y: take off, or in flight come back.
    case bothArmsUp
    /// Photo.
    case oneArmUp
    /// T: stop and hold.
    case armsOut
    /// Above the head: land now.
    case armsCrossed
}

/// Recognises the four arm signs of the person being filmed. A sign counts once it has been held, and again only after
/// the arms have come down.
public struct GestureClassifier: Sendable {
    /// Seconds a sign has to be held.
    static func hold(_ g: Gesture) -> Double {
        switch g {
        case .bothArmsUp: return 1.2
        case .oneArmUp: return 1.0
        case .armsOut: return 0.8
        case .armsCrossed: return 0.8
        }
    }
    /// Share of the pictures in that time that have to show it, and the longest time without any picture.
    static let share = 0.75, longestGap = 0.4
    /// Seconds without the sign before the same sign counts again.
    static let release = 0.7

    private var seen: [(time: Double, gesture: Gesture?)] = []
    /// The sign that was reported last, and when it was last seen.
    private var held: (gesture: Gesture, last: Double)?

    public init() {}

    /// The sign being shown and how far its holding time has run (0...1), for the screen.
    public private(set) var progress: (gesture: Gesture, share: Double)?

    /// One picture of the person; `nil` pose = no joints found. Returns a sign when it has just been held long enough.
    /// `roll`: the camera's turn about its axis, clockwise.
    public mutating func update(_ pose: BodyPose?, roll: Double = 0, _ now: Double) -> Gesture? {
        let g = pose.flatMap { Self.classify($0, roll: roll) }
        if let last = seen.last, now - last.time > Self.longestGap { seen.removeAll() }
        seen.append((now, g))
        seen.removeAll { now - $0.time > 3 }
        if let h = held {
            if g == h.gesture { held?.last = now } else if now - h.last > Self.release { held = nil }
        }
        progress = nil
        guard let g, held?.gesture != g else { return nil }
        // The longest stretch up to now that starts with this sign and shows it often enough.
        var count = 0, hits = 0, start = now
        for s in seen.reversed() {
            count += 1
            if s.gesture == g { hits += 1 }
            if s.gesture == g, Double(hits) >= Self.share * Double(count) { start = s.time }
        }
        progress = (g, min((now - start) / Self.hold(g), 1))
        guard now - start >= Self.hold(g) else { return nil }
        held = (g, now)
        seen.removeAll()
        return g
    }

    public mutating func reset() { (seen, held, progress) = ([], nil, nil) }

    /// Before anybody is chosen, this person says "me".
    public static func raisesBothArms(_ pose: BodyPose, roll: Double = 0) -> Bool { classify(pose, roll: roll) == .bothArmsUp }

    // ----------------------------------------------------------------------------------------- one picture

    static let confidence = 0.3

    /// The sign in one picture, judged in the person's own upright frame.
    static func classify(_ pose: BodyPose, roll: Double = 0) -> Gesture? {
        func joint(_ j: BodyPose.Joint) -> (x: Double, y: Double)? { pose.joints[j].flatMap { $0.confidence >= confidence ? ($0.x, $0.y) : nil } }
        guard let ls = joint(.leftShoulder), let rs = joint(.rightShoulder) else { return nil }
        let middle = ((ls.x + rs.x) / 2, (ls.y + rs.y) / 2)

        // "Down" along the spine if the hips are visible, else from the camera's roll.
        var down = (sin(roll), cos(roll)), torso: Double?
        if let lh = joint(.leftHip), let rh = joint(.rightHip) {
            let d = ((lh.x + rh.x) / 2 - middle.0, (lh.y + rh.y) / 2 - middle.1), length = hypot(d.0, d.1)
            if length > 1e-9 { (down, torso) = ((d.0 / length, d.1 / length), length) }
        }
        let shoulders = hypot(ls.x - rs.x, ls.y - rs.y)
        // Seen from the side the shoulders fall together: then the arms cannot be told apart.
        guard shoulders > 0.3 * (torso ?? shoulders), shoulders > 1e-9 else { return nil }
        let size = max(shoulders, 0.55 * (torso ?? 0))
        /// Across (to the right in the picture) and up, in shoulder widths from the middle between the shoulders.
        func local(_ p: (x: Double, y: Double)) -> (across: Double, up: Double) {
            let d = (p.x - middle.0, p.y - middle.1)
            return ((d.0 * down.1 - d.1 * down.0) / size, -(d.0 * down.0 + d.1 * down.1) / size)
        }
        struct Arm { var shoulder, elbow, wrist: (across: Double, up: Double) }
        func arm(_ s: (x: Double, y: Double), _ e: BodyPose.Joint, _ w: BodyPose.Joint) -> Arm? {
            guard let e = joint(e), let w = joint(w) else { return nil }
            return Arm(shoulder: local(s), elbow: local(e), wrist: local(w))
        }
        guard let left = arm(ls, .leftElbow, .leftWrist), let right = arm(rs, .rightElbow, .rightWrist) else { return nil }
        let head = joint(.nose).map { local($0).up } ?? 0.8
        // +1 when the person's left is on the right side of the picture (they face the camera).
        let side = left.shoulder.across > right.shoulder.across ? 1.0 : -1.0

        /// Straightness: distance shoulder-wrist over the length of the arm.
        func straight(_ a: Arm) -> Double {
            func d(_ p: (across: Double, up: Double), _ q: (across: Double, up: Double)) -> Double { hypot(p.across - q.across, p.up - q.up) }
            let length = d(a.shoulder, a.elbow) + d(a.elbow, a.wrist)
            return length > 0.3 ? d(a.shoulder, a.wrist) / length : 0
        }
        func raised(_ a: Arm) -> Bool { a.wrist.up > head + 0.25 && a.wrist.up > a.elbow.up && a.elbow.up > a.shoulder.up }
        /// How far a wrist is on its own side of the body's middle line.
        let leftOut = left.wrist.across * side, rightOut = -right.wrist.across * side

        if raised(left), raised(right) {
            let gap = leftOut + rightOut
            if gap < -0.15 { return .armsCrossed }
            // Hands clearly apart. In between it is neither: hands on the head, or a crossing seen badly.
            return gap > 1.1 && straight(left) > 0.8 && straight(right) > 0.8 ? .bothArmsUp : nil
        }
        for (up, other) in [(left, right), (right, left)] where raised(up) && straight(up) > 0.9 {
            let lean = abs(atan2(up.wrist.across - up.shoulder.across, up.wrist.up - up.shoulder.up))
            if lean < radians(30), other.wrist.up < -0.3 { return .oneArmUp }
        }
        func out(_ a: Arm, _ reach: Double) -> Bool {
            abs(a.wrist.up - a.shoulder.up) < 0.45 && abs(a.elbow.up - a.shoulder.up) < 0.35 && reach > 1.3 && straight(a) > 0.9
        }
        return out(left, leftOut) && out(right, rightOut) ? .armsOut : nil
    }
}
