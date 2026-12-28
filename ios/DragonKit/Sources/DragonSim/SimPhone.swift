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
    /// False = it finds people, but cannot compare their looks.
    public var knowsPeople = true
    /// How different the others look: 1 = nobody could take them for the person who is filmed, 0.3 = one has to look twice, 0 = like twins.
    public var difference = 1.0
    /// How far its LiDAR sees, m; nil = the phone has none, or films with the 0.5x lens.
    public var depthReach: Double?
    /// Which of the people is being filmed.
    public var subject = 0
    /// Told about every picture: the people found in it, and which of them the app takes for the subject.
    public var onFrame: (([Detection], Int?) -> Void)?
    /// Pictures in which the app took somebody else for the subject, and how much somebody else looked like them at the most.
    public private(set) var mistaken = 0, closestLikeness = 0.0

    private var random: SimRandom
    private var cradle: SimCradle
    private var detectors: [SimDetector]
    private var depth: SimDepthCamera
    private struct Waiting {
        var due, time: Double
        /// Who they really are, what the detector makes of them, and what they look like.
        var people: [(who: Int, box: Detection, print: [Float])]
    }

    private var waiting: [Waiting] = []
    private var looks = Looks(), appearances: [SimLooks]
    private var nextFrame = 0.0, nextAttitude = 0.0
    private let bias: Double

    public init(_ people: [SimPerson], _ model: SimCameraModel = SimCameraModel(), seed: UInt64 = 1) {
        (self.people, self.model) = (people, model)
        random = SimRandom(seed)
        cradle = SimCradle(&random)
        bias = random.normal(model.attitudeBias)
        detectors = people.indices.map { SimDetector(model, seed: seed &* 31 &+ UInt64($0)) }
        appearances = people.indices.map { SimLooks(seed: seed &* 37 &+ UInt64($0)) }
        depth = SimDepthCamera(model, seed: seed &+ 77)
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
            var found: [(who: Int, box: Detection, print: [Float])] = []
            for (i, p) in people.enumerated() where seesPeople && sees(p, obstacles) {
                guard let box = detectors[i].detect(p, pose) else { continue }
                let filmed = appearances[subject]
                found.append((i, box, appearances[i].print(p, from: pose.position, unlike: filmed, difference)))
            }
            // The order of the people in a picture means nothing.
            if found.count > 1, random.uniform(0, 1) < 0.5 { found.reverse() }
            waiting.append(Waiting(due: t + random.uniform(model.latencyLow, model.latencyHigh), time: t, people: found))
            measure(t, m, director)
        }
        if works, let depthReach, let d = depth.step(t, reach: depthReach, pose, people, obstacles) {
            director.depth(d.picture, columns: SimDepthCamera.columns, rows: SimDepthCamera.rows, depth.lens, .upright, time: d.time)
        }
        while let first = waiting.first, first.due <= t {
            waiting.removeFirst()
            // The app's own way from the pictures to the scores; only the prints are made up.
            var people = first.people.map(\.box)
            let c = director.command
            if director.isLocked, knowsPeople { looks.score(&people, first.time, expected: (c.predictedX, c.predictedY)) { first.people[$0].print } }
            let subject = director.frame(first.time, people)
            looks.learn(first.time, lock: director.locks, subject: subject, director.subject.status, isUrgent: director.needsLooks, isStill: director.isStarting)
            if let subject, first.people[subject].who != self.subject { mistaken += 1 }
            for i in people.indices where first.people[i].who != self.subject { closestLikeness = max(closestLikeness, people[i].likeness?.value ?? 0) }
            onFrame?(people, subject)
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

/// Stands for the feature prints that Vision makes: a list of numbers for every person, which changes with the side that the camera sees and with
/// every picture. The numbers are made up. They try out how the app uses a likeness, not how well Apple's prints tell people apart.
struct SimLooks {
    private static let numbers = 32
    private let person: [Double], front: [Double], side: [Double]
    private var random: SimRandom

    init(seed: UInt64) {
        var random = SimRandom(seed)
        func some(_ size: Double) -> [Double] { (0..<Self.numbers).map { _ in random.normal(size) } }
        (person, front, side) = (some(0.8), some(0.3), some(0.3))
        self.random = random
    }

    /// `difference`: how far the looks are from those of `other`, 1 = its own.
    mutating func print(_ p: SimPerson, from camera: Vec3, unlike other: SimLooks, _ difference: Double) -> [Float] {
        let view = p.heading - atan2(camera.y - p.position.y, camera.x - p.position.x)
        return person.indices.map {
            let own = seen($0, view), theirs = other.seen($0, view)
            return Float(theirs + difference * (own - theirs) + random.normal(0.15))
        }
    }

    private func seen(_ i: Int, _ view: Double) -> Double { person[i] + front[i] * cos(view) + side[i] * sin(view) }
}

/// The phone's LiDAR: how far the nearest surface is along the optical axis, in 32 x 24 directions of the 1x picture, ten times a
/// second.
struct SimDepthCamera {
    static let columns = 32, rows = 24
    let lens: CameraGeometry
    private var random: SimRandom
    private var next = 0.0, last: (time: Double, picture: [Float])?

    init(_ m: SimCameraModel, seed: UInt64) {
        let w = Double(Self.columns), h = Double(Self.rows)
        lens = CameraGeometry(width: w, height: h, fx: w / 2 / m.halfWidth, fy: h / 2 / m.halfHeight, cx: w / 2, cy: h / 2)
        random = SimRandom(seed)
    }

    /// A picture reaches the app 50 ms after it was taken.
    mutating func step(_ t: Double, reach: Double, _ pose: SimPose, _ people: [SimPerson], _ obstacles: [SimObstacle]) -> (time: Double, picture: [Float])? {
        if t >= next {
            next = t + 0.1
            last = (t, take(reach, pose, people.flatMap(\.body), obstacles))
        }
        guard let ready = last, t >= ready.time + 0.05 else { return nil }
        last = nil
        return ready
    }

    private mutating func take(_ reach: Double, _ pose: SimPose, _ bodies: [(centre: Vec3, radius: Double)], _ obstacles: [SimObstacle]) -> [Float] {
        (0..<Self.columns * Self.rows).map { i in
            let at = lens.tangent(Double(i % Self.columns) + 0.5, Double(i / Self.columns) + 0.5, .upright)
            // One metre along the axis: what a ray needs of it until it hits something is the depth.
            let ray = pose.forward + pose.right * at.x + pose.down * at.y, size = ray.dot(ray)
            var hits = obstacles.compactMap { $0.hit(pose.position, ray) } + (ray.z > 1e-6 ? [-pose.position.z / ray.z] : [])
            for b in bodies {
                let to = b.centre - pose.position, along = to.dot(ray), root = along * along - size * (to.dot(to) - b.radius * b.radius)
                if root >= 0, along > 0 { hits.append((along - root.squareRoot()) / size) }
            }
            guard let z = hits.min(), z < reach, random.uniform(0, 1) > 0.03 else { return .nan }
            return Float(z * (1 + random.normal(0.01)))
        }
    }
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
