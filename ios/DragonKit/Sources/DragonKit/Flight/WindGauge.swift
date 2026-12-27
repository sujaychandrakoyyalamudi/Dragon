import Foundation

/// The wind at the drone, read from how it leans. A drone that holds its speed leans into the air that streams against it;
/// what tilts the thrust and does not accelerate the drone is the push of the air. A table of the sizing model turns the push
/// into an airspeed, and the difference to the speed over ground is the wind.
///
/// Good to about 2 m/s. The table is for the phone's face to the wind. With its edge to the wind the drone leans less, and
/// the estimate reads low.
public struct WindGauge: Sendable {
    public struct Strength: Equatable, Sendable {
        /// Average of ten seconds, and the strongest second in them, m/s.
        public var mean, gust: Double

        public init(mean: Double = 0, gust: Double = 0) { (self.mean, self.gust) = (mean, gust) }
    }

    /// Over the ground.
    public private(set) var wind = Strength()
    /// Where the wind blows from, rad from north.
    public private(set) var direction = 0.0
    /// Against the drone: flying upwind adds to the wind. This is what the drone has to stand.
    public private(set) var air = Strength()
    /// The averages cover their full ten seconds.
    public var isSettled: Bool { bins.count == Self.window }

    /// Time constant of a 1 Hz low-pass; averages are made of bins of 0.2 s: five for a gust, fifty for the mean.
    static let smoothing = 1 / (2 * Double.pi), bin = 0.2, second = 5, window = 50
    private static let gravity = 9.80665

    private var thrust = Vec3.zero, velocity = Vec3.zero
    private var last: Double?
    private var sum = (air: Vec3.zero, wind: Vec3.zero, count: 0.0, began: 0.0)
    private var bins: [(air: Vec3, wind: Vec3)] = []

    public init() {}

    public mutating func update(_ s: VehicleState, _ pack: Pack) {
        let (cr, sr, cp, sp, cy, sy) = (cos(s.roll), sin(s.roll), cos(s.pitch), sin(s.pitch), cos(s.yaw), sin(s.yaw))
        // Horizontal push of the tilted thrust that carries the weight, m/s²: towards where the drone leans.
        let up = max(cr * cp, 0.2)
        let push = Vec3(-(cr * sp * cy + sr * sy), -(cr * sp * sy - sr * cy), 0) * (Self.gravity / up)
        let ground = Vec3(s.velocity.x, s.velocity.y, 0)
        guard let t = last, s.time > t, s.time - t < 1 else {
            if last.map({ s.time > $0 }) ?? true { (last, thrust, velocity, sum) = (s.time, push, ground, (.zero, .zero, 0, s.time)) }
            return
        }
        let dt = s.time - t, share = 1 - exp(-dt / Self.smoothing)
        last = s.time
        thrust = thrust + (push - thrust) * share
        // The same low-pass on the velocity gives its derivative without differentiating noise.
        let before = velocity
        velocity = velocity + (ground - velocity) * share
        let held = thrust - (velocity - before) * (1 / dt)
        // The drone moves through the air towards where it leans.
        let size = held.horizontal, through = size > 1e-6 ? held * (pack.airspeed(lean: atan2(size, Self.gravity)) / size) : .zero
        sum = (sum.air + through, sum.wind + (velocity - through), sum.count + 1, sum.began)
        guard s.time - sum.began >= Self.bin - 1e-6 else { return }
        bins.append((sum.air * (1 / sum.count), sum.wind * (1 / sum.count)))
        if bins.count > Self.window { bins.removeFirst() }
        sum = (.zero, .zero, 0, s.time)
        air = strength(\.air)
        wind = strength(\.wind)
        let blow = bins.reduce(Vec3.zero) { $0 + $1.wind }
        if blow.horizontal > 0 { direction = atan2(-blow.y, -blow.x) }
    }

    private func strength(_ which: KeyPath<(air: Vec3, wind: Vec3), Vec3>) -> Strength {
        guard bins.count >= Self.second else { return Strength() }
        let seconds = (0...(bins.count - Self.second)).map { i in
            (bins[i..<(i + Self.second)].reduce(Vec3.zero) { $0 + $1[keyPath: which] } * (1 / Double(Self.second))).horizontal
        }
        return Strength(mean: seconds.reduce(0, +) / Double(seconds.count), gust: seconds.max() ?? 0)
    }
}
