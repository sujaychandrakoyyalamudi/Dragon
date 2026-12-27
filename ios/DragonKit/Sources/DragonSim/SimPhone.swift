import DragonKit
import Foundation

/// The phone in its cradle: turns the true motion of the drone into what the app would get from its camera and its motion
/// sensors, and measures how well the person is filmed.
public final class SimPhone {
    public var people: [SimPerson]
    public let model: SimCameraModel
    public private(set) var pose: SimPose
    public private(set) var score = SimScore()
    /// The camera delivers pictures; the cradle turns.
    public var works = true, cradleWorks = true
    /// False = the pictures are fine, but nobody can be recognised in them: dense wood, darkness.
    public var seesPeople = true
    /// Which of the people is being filmed.
    public var subject = 0
    /// Told about every picture: the people found in it, and which of them the app takes for the subject.
    public var onFrame: (([Detection], Int?) -> Void)?

    private var random: SimRandom
    private var cradle: SimCradle
    private var detectors: [SimDetector]
    private var waiting: [(due: Double, time: Double, people: [Detection])] = []
    private var nextFrame = 0.0, nextAttitude = 0.0
    private let bias: Double

    public init(_ people: [SimPerson], _ model: SimCameraModel = SimCameraModel(), seed: UInt64 = 1) {
        (self.people, self.model) = (people, model)
        random = SimRandom(seed)
        cradle = SimCradle(&random)
        bias = random.normal(model.attitudeBias)
        detectors = people.indices.map { SimDetector(model, seed: seed &* 31 &+ UInt64($0)) }
        pose = SimPose(SimMotion(position: .zero), tilt: 0)
    }

    /// Advances to `t`, phone time. `tilt`: the cradle angle that the flight controller commands.
    public func step(_ t: Double, _ dt: Double, _ m: SimMotion, tilt: Double, _ obstacles: [SimObstacle], _ director: Director) {
        for i in people.indices { people[i].step(t, dt) }
        if cradleWorks { cradle.step(t, dt, tilt) }
        pose = SimPose(m, tilt: cradle.tilt)
        if t >= nextAttitude {
            nextAttitude = t + 0.02
            director.attitude(CameraAttitude(time: t, elevation: pose.elevation + bias + random.normal(model.attitudeNoise),
                                             roll: pose.roll + random.normal(model.attitudeNoise)))
        }
        if works, t >= nextFrame {
            nextFrame = max(nextFrame + 1 / model.framesPerSecond, t)
            var found: [Detection] = []
            for (i, p) in people.enumerated() where seesPeople && sees(p, obstacles) {
                if let d = detectors[i].detect(p, pose) { found.append(d) }
            }
            // The order of the people in a picture means nothing.
            if found.count > 1, random.uniform(0, 1) < 0.5 { found.reverse() }
            waiting.append((t + random.uniform(model.latencyLow, model.latencyHigh), t, found))
            measure(t, m, director)
        }
        while let first = waiting.first, first.due <= t {
            waiting.removeFirst()
            let subject = director.frame(first.time, first.people)
            onFrame?(first.people, subject)
        }
    }

    /// At least half of the body is not behind something.
    private func sees(_ p: SimPerson, _ obstacles: [SimObstacle]) -> Bool {
        let body = p.body
        let hidden = body.filter { ball in
            let way = ball.centre - pose.position, d = way.length
            return obstacles.contains { $0.hit(pose.position, way * (1 / d)).map { $0 < d } ?? false }
        }
        return hidden.count * 2 <= body.count
    }

    private func measure(_ t: Double, _ m: SimMotion, _ director: Director) {
        guard case let .flying(a) = director.state, a == .shot || a == .plan, people.indices.contains(subject) else { return }
        score.add(people[subject], m, pose, director.aim, model)
    }

    public func resetScore() { score = SimScore() }
}

/// How well the person was filmed, taken in every picture from the exact positions.
public struct SimScore {
    /// Angle between the middle of the person and its place in the picture, degrees.
    public private(set) var framing: [Double] = []
    /// True minus wanted distance, m, in shots with a fixed distance.
    public private(set) var distance: [Double] = []
    public private(set) var lean: [Double] = []
    public private(set) var nearest = Double.infinity
    public private(set) var pictures = 0
    /// Pictures in which the person's middle was outside, and in which any part of them was cut off.
    public private(set) var outside = 0, cut = 0

    mutating func add(_ p: SimPerson, _ m: SimMotion, _ pose: SimPose, _ aim: (x: Double, y: Double, distance: Double?), _ model: SimCameraModel) {
        pictures += 1
        lean.append(degrees(acos(min(cos(m.roll) * cos(m.pitch), 1))))
        let d = (p.position - m.position).horizontal
        nearest = min(nearest, d)
        if let wanted = aim.distance { distance.append(d - wanted) }
        guard let q = pose.project(p.centre) else {
            outside += 1
            cut += 1
            return framing.append(180)
        }
        if abs(q.x) > model.halfWidth || abs(q.y) > model.halfHeight { outside += 1 }
        if let b = SimDetector.box(p, pose) {
            if b.x0 < -model.halfWidth || b.x1 > model.halfWidth || b.y0 < -model.halfHeight || b.y1 > model.halfHeight { cut += 1 }
        } else {
            cut += 1
        }
        // In the levelled picture.
        let c = cos(pose.roll), s = sin(pose.roll), x = q.x * c - q.y * s, y = q.x * s + q.y * c
        let a = Vec3(x, y, 1), b = Vec3(aim.x, aim.y, 1)
        framing.append(degrees(acos(min(max(a.dot(b) / a.length / b.length, -1), 1))))
    }

    public static func percentile(_ v: [Double], _ share: Double) -> Double {
        guard !v.isEmpty else { return .nan }
        let sorted = v.sorted()
        return sorted[min(Int(share * Double(sorted.count)), sorted.count - 1)]
    }
}
