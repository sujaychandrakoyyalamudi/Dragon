import DragonKit
import Foundation

/// True motion of the drone at one moment.
public struct SimMotion: Sendable {
    public var position, velocity: Vec3
    public var roll, pitch, yaw: Double

    public init(position: Vec3, velocity: Vec3 = .zero, roll: Double = 0, pitch: Double = 0, yaw: Double = 0) {
        (self.position, self.velocity, self.roll, self.pitch, self.yaw) = (position, velocity, roll, pitch, yaw)
    }

    /// Body axes (forward, right, down) in the world.
    var axes: (x: Vec3, y: Vec3, z: Vec3) {
        let (cr, sr, cp, sp, cy, sy) = (cos(roll), sin(roll), cos(pitch), sin(pitch), cos(yaw), sin(yaw))
        return (Vec3(cp * cy, cp * sy, -sp), Vec3(sr * sp * cy - cr * sy, sr * sp * sy + cr * cy, sr * cp),
                Vec3(cr * sp * cy + sr * sy, cr * sp * sy - sr * cy, cr * cp))
    }

    func toWorld(_ body: Vec3) -> Vec3 {
        let a = axes
        return position + a.x * body.x + a.y * body.y + a.z * body.z
    }

    func toBody(_ world: Vec3) -> Vec3 {
        let a = axes, d = world - position
        return Vec3(d.dot(a.x), d.dot(a.y), d.dot(a.z))
    }
}

/// Position and axes of the camera: optical axis, right and down in the picture.
public struct SimPose: Sendable {
    public var position, forward, right, down: Vec3

    /// The camera sits on a cradle that only tilts, 10 cm ahead of the drone's centre.
    public init(_ m: SimMotion, tilt: Double) {
        let a = m.axes, c = cos(tilt), s = sin(tilt)
        position = m.position + a.x * 0.1
        (forward, right, down) = (a.x * c - a.z * s, a.y, a.x * s + a.z * c)
    }

    public var elevation: Double { asin(min(max(-forward.z, -1), 1)) }

    /// Clockwise seen from behind the camera.
    public var roll: Double {
        let az = atan2(forward.y, forward.x)
        let level = Vec3(-sin(az), cos(az), 0), below = Vec3(-forward.z * cos(az), -forward.z * sin(az), forward.horizontal)
        return atan2(right.dot(below), right.dot(level))
    }

    /// Tangent coordinates and distance along the axis; nil = behind the camera.
    public func project(_ p: Vec3) -> (x: Double, y: Double, depth: Double)? {
        let d = p - position, z = d.dot(forward)
        return z < 0.2 ? nil : (d.dot(right) / z, d.dot(down) / z, z)
    }
}

/// The tilt servo as ArduPilot drives it: angle = wanted elevation minus the drone's own pitch.
struct SimCradle {
    private(set) var tilt = 0.0
    private var command = 0.0, next = 0.0
    let offset: Double

    init(_ random: inout SimRandom) { offset = random.normal(radians(1.5)) }

    mutating func step(_ t: Double, _ dt: Double, elevation: Double, pitch: Double) {
        if t >= next {      // 50 Hz servo frame, 0.2° dead band
            next = t + 0.02
            let wanted = min(max(elevation - pitch, radians(-90)), radians(30))
            if abs(wanted - command) > radians(0.2) { command = wanted }
        }
        tilt += min(max((command + offset - tilt) / 0.05, -7), 7) * dt        // 60° in 0.15 s under load
    }
}

/// What the synthetic camera assumes about the phone. The numbers are estimates until a real phone has been measured.
public struct SimCameraModel: Codable, Sendable {
    /// Tangents of half the picture's width and height (iPhone 1x lens, 16:9, a little cropped by stabilisation).
    public var halfWidth = tan(radians(36)), halfHeight = tan(radians(22))
    public var framesPerSecond = 15.0
    /// Frames without a detection although the person is in view.
    public var missedShare = 0.05
    /// Time from the exposure to the finished detection, s, evenly spread.
    public var latencyLow = 0.06, latencyHigh = 0.14
    /// Errors of the box edges as a share of its height: per frame, slowly drifting, constant.
    public var jitter = 0.015, drift = 0.02, bias = 0.015
    /// Of the phone's attitude, rad.
    public var attitudeNoise = radians(0.15), attitudeBias = radians(0.5)

    public init() {}
}

/// Finds people in the synthetic picture with the errors of a real detector.
struct SimDetector {
    let model: SimCameraModel
    private var random: SimRandom
    private var bias: [Double]
    private var drift: [Double] = [0, 0, 0, 0]

    init(_ model: SimCameraModel, seed: UInt64) {
        self.model = model
        var random = SimRandom(seed)
        bias = (0..<4).map { _ in random.normal(model.bias) }
        self.random = random
    }

    /// Exact box of a person in the picture, not cut off at its edges. Nil when partly behind the camera.
    static func box(_ p: SimPerson, _ pose: SimPose) -> (x0: Double, y0: Double, x1: Double, y1: Double)? {
        var b = (x0: Double.infinity, y0: Double.infinity, x1: -Double.infinity, y1: -Double.infinity)
        for ball in p.body {
            guard let q = pose.project(ball.centre) else { return nil }
            let r = ball.radius / q.depth
            b = (min(b.x0, q.x - r), min(b.y0, q.y - r), max(b.x1, q.x + r), max(b.y1, q.y + r))
        }
        return b
    }

    mutating func detect(_ p: SimPerson, _ pose: SimPose) -> Detection? {
        guard let b = Self.box(p, pose), random.uniform(0, 1) >= model.missedShare else { return nil }
        let size = b.y1 - b.y0, keep = exp(-1 / model.framesPerSecond / 0.4), (w, h) = (model.halfWidth, model.halfHeight)
        var edges = [b.x0, b.y0, b.x1, b.y1]
        for i in 0..<4 {
            drift[i] = keep * drift[i] + (1 - keep * keep).squareRoot() * random.normal(model.drift)
            let slip = random.uniform(0, 1) < 0.005 ? random.normal(0.15) : 0
            edges[i] += size * (drift[i] + random.normal(model.jitter) + slip + bias[i]) + random.normal(2 * w / 640)
        }
        let x0 = max(edges[0], -w), y0 = max(edges[1], -h), x1 = min(edges[2], w), y1 = min(edges[3], h)
        // Mostly outside the picture, or too small for the detector (lines of a 360 line picture).
        guard x1 - x0 >= 0.3 * (edges[2] - edges[0]), y1 - y0 >= 0.3 * (edges[3] - edges[1]), size * 180 / h > random.uniform(8, 16) else { return nil }
        var cut: Detection.Edges = []
        if x0 <= -w { cut.insert(.left) }
        if y0 <= -h { cut.insert(.top) }
        if x1 >= w { cut.insert(.right) }
        if y1 >= h { cut.insert(.bottom) }
        return Detection(xMin: x0, yMin: y0, xMax: x1, yMax: y1, confidence: min(max(random.normal(0.05) + 0.88, 0.3), 0.98), cut: cut)
    }
}
