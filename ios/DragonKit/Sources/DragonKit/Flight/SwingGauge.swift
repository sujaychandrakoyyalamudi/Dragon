import Foundation

/// Does the drone hang still in a hover, or does it twitch and swing because its tuning does not suit it? Measures how fast it
/// tips to and fro. The speed shows a slow swing of some degrees as well as a fast tremble that is too small to see; leaning
/// against the wind is slow and hardly counts.
public struct SwingGauge: Sendable {
    /// Degrees per second to either side, the larger one of roll and pitch, over the last ten seconds of hovering. Nil before the
    /// first ten.
    public private(set) var swing: Double?
    /// More than this is too much in a light wind. Chosen from simulated flights with good and with bad tuning; no real drone has
    /// confirmed it yet.
    public static let most = 10.0

    static let window = 10.0
    private var began: Double?, last = 0.0
    private var square = (roll: 0.0, pitch: 0.0)

    public init() {}

    public mutating func update(_ s: VehicleState, hovers: Bool) {
        guard hovers else { return began = nil }
        guard let start = began, s.time > last, s.time - last < 0.5 else {
            (began, last, square) = (s.time, s.time, (0, 0))
            return
        }
        let share = (s.time - last) / min(s.time - start, Self.window)
        last = s.time
        square = (square.roll + (s.rollRate * s.rollRate - square.roll) * share, square.pitch + (s.pitchRate * s.pitchRate - square.pitch) * share)
        // The greatest speed of a swing is 1.4 times its effective value.
        if s.time - start >= Self.window { swing = sqrt(2 * max(square.roll, square.pitch)) * 180 / .pi }
    }
}
