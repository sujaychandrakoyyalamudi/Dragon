/// How far the satellite position wanders. While the drone stands on the ground nothing moves, so every change is an error. In the air it would
/// carry a hovering drone along, towards a wall for example.
public struct PositionWander: Equatable, Sendable {
    /// The gaps that the drone keeps to walls and trees allow for this much in a minute, m (core/README.md). Assumed, not measured.
    public static let expected = 1.5
    static let window = 60.0, minutes = 10.0

    /// The larger change of the two directions, north and east, within the last minute, m. Nil before the first minute is over.
    public private(set) var lastMinute: Double?
    /// The largest change within any one minute of the last ten, m. Whoever has carried the drone waits until that is forgotten.
    public var most: Double? { changes.max() }

    private struct Sample: Equatable, Sendable { let time, north, east: Double }
    private var samples: [Sample] = [], changes: [Double] = [], began: Double?

    public init() {}

    /// `p`: the position from the flight controller's own origin, which does not move with the home point.
    mutating func add(_ p: Vec3, _ now: Double) {
        guard now - (samples.last?.time ?? -.infinity) >= 1 else { return }
        samples.removeAll { now - $0.time > Self.window }
        samples.append(Sample(time: now, north: p.x, east: p.y))
        let start = began ?? now
        began = start
        guard now - start >= Self.window else { return }
        func spread(_ v: [Double]) -> Double { (v.max() ?? 0) - (v.min() ?? 0) }
        let change = max(spread(samples.map(\.north)), spread(samples.map(\.east)))
        lastMinute = change
        // One a second.
        changes = changes.suffix(Int(Self.minutes * 60) - 1) + [change]
    }
}
