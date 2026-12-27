import DragonKit
import Foundation

/// Repeatable random numbers.
public struct SimRandom: RandomNumberGenerator {
    private var state: UInt64

    public init(_ seed: UInt64) { state = (seed &+ 1) &* 0x9E37_79B9_7F4A_7C15 | 1 }

    public mutating func next() -> UInt64 {
        state ^= state << 13
        state ^= state >> 7
        state ^= state << 17
        return state
    }

    public mutating func uniform(_ low: Double, _ high: Double) -> Double { Double.random(in: low...high, using: &self) }

    public mutating func normal(_ deviation: Double = 1) -> Double {
        deviation * (-2 * log(Double.random(in: 1e-12..<1, using: &self))).squareRoot() * cos(2 * .pi * Double.random(in: 0..<1, using: &self))
    }
}

/// Somebody who walks on flat ground. The body is a set of balls with swinging arms and legs (after core/sim/world.py), richer
/// than the upright stick that the tracker assumes, so its modelling error is part of every test.
public struct SimPerson {
    /// What the person does from a moment on: speed in m/s and heading in degrees from north.
    public struct Leg: Sendable {
        public var from, speed, heading: Double

        public init(_ from: Double, speed: Double, heading: Double) { (self.from, self.speed, self.heading) = (from, speed, heading) }
    }

    /// Walks a square spiral outwards, whose turns lie `step` metres apart. The way never comes near itself.
    public static func spiral(from start: Double, speed: Double, step: Double, legs: Int, heading: Double = 90) -> [Leg] {
        var t = start
        return (0..<legs).map { i in
            defer { t += step * Double(i / 2 + 1) / speed }
            return Leg(t, speed: speed, heading: heading + 90 * Double(i % 4))
        }
    }

    /// North, east, down of the feet, m.
    public var position: Vec3
    public private(set) var velocity = Vec3.zero
    /// Radians from north.
    public private(set) var heading: Double
    public var legs: [Leg]
    public var height = 1.78
    /// Slow swaying of the course, rad.
    public var weave = 0.0
    private var phase = 0.0

    public init(_ position: Vec3, _ legs: [Leg]) {
        (self.position, self.legs) = (position, legs)
        heading = radians(legs.first?.heading ?? 0)
    }

    public var speed: Double { velocity.horizontal }

    public mutating func step(_ t: Double, _ dt: Double) {
        let leg = legs.last { $0.from <= t } ?? legs.first ?? Leg(0, speed: 0, heading: 0)
        let aim = radians(leg.heading) + weave * sin(0.35 * t)
        let change = Vec3(leg.speed * cos(aim) - velocity.x, leg.speed * sin(aim) - velocity.y, 0), size = change.length
        if size > 1e-9 {        // walkers change their speed by up to 2.7 m/s², runners by up to 4
            velocity = velocity + change * (min(size * dt / 0.15, (2 + 0.5 * max(speed, leg.speed)) * dt) / size)
        }
        let turn = speed > 0.15 ? wrapPi(atan2(velocity.y, velocity.x) - heading) : leg.speed == 0 ? wrapPi(aim - heading) : 0
        heading = wrapPi(heading + min(max(turn * dt / 0.1, -6 * dt), 6 * dt))
        position = position + velocity * dt
        phase += speed > 0.1 ? 2 * .pi * (0.55 + 0.27 * speed) * dt : 0
    }

    /// Balls that make up the body: world position and radius.
    var body: [(centre: Vec3, radius: Double)] {
        let h = height, swing = min(0.5, 0.25 * speed) * sin(phase), bob = min(0.05, 0.02 * speed) * abs(cos(phase))
        let lift = 0.12 * min(1, speed / 1.5)
        // Forward, right, up, radius.
        let balls: [(Double, Double, Double, Double)] = [
            (0.02, 0, 0.935 * h + bob, 0.11),
            (0, 0.19, 0.81 * h + bob, 0.06), (0, -0.19, 0.81 * h + bob, 0.06),
            (0.9 * swing, 0.27, 0.48 * h + bob, 0.05), (-0.9 * swing, -0.27, 0.48 * h + bob, 0.05),
            (0, 0.12, 0.52 * h, 0.10), (0, -0.12, 0.52 * h, 0.10),
            (swing + 0.18, 0.10, 0.04 + lift * max(0, cos(phase)), 0.04), (swing - 0.08, 0.10, 0.04, 0.04),
            (-swing + 0.18, -0.10, 0.04 + lift * max(0, -cos(phase)), 0.04), (-swing - 0.08, -0.10, 0.04, 0.04),
        ]
        let c = cos(heading), s = sin(heading)
        return balls.map { (position + Vec3($0.0 * c - $0.1 * s, $0.0 * s + $0.1 * c, -$0.2), $0.3) }
    }

    /// Middle between feet and top of the head: what the camera should keep in its place.
    public var centre: Vec3 { position + Vec3(0, 0, -height / 2) }
}
