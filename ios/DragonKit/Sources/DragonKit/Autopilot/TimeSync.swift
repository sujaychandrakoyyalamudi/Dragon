import Foundation

/// Maps the flight controller's clock (seconds since it booted, as in `time_boot_ms`) to the phone's monotonic clock,
/// with the TIMESYNC message.
///
/// Every exchange gives an offset that is wrong by at most half its round trip, so the exchange with the shortest round
/// trip of the last minute counts. Crystals drift by some 0.05 ms per second, which that minute keeps below 3 ms.
public struct TimeSync: Equatable, Sendable {
    private struct Sample: Equatable, Sendable { var at, offset, roundTrip: Double }

    static let window = 60.0
    /// Longer round trips say too little.
    static let longest = 0.5

    private var samples: [Sample] = []
    private var pending: [Int64: Double] = [:]
    private var lastRequest = -Double.infinity

    public init() {}

    /// Phone time minus flight controller time; nil until the first exchange.
    public var offset: Double? { best?.offset }
    /// Largest error the offset can have, s.
    public var uncertainty: Double? { best.map { $0.roundTrip / 2 } }
    private var best: Sample? { samples.min { $0.roundTrip < $1.roundTrip } }

    /// Phone time of a moment on the flight controller's clock.
    public func phoneTime(boot: Double) -> Double? { offset.map { $0 + boot } }

    /// The request to send now, if one is due: quickly at first, then once a second.
    public mutating func request(_ now: Double) -> MAV.Timesync? {
        guard now - lastRequest >= (samples.count < 8 ? 0.1 : 1) else { return nil }
        lastRequest = now
        pending = pending.filter { now - $0.value < 2 }
        let stamp = Int64(now * 1e9)
        pending[stamp] = now
        return MAV.Timesync(tc1: 0, ts1: stamp)
    }

    /// An answer to one of our requests. The flight controller also sends requests of its own (tc1 = 0): not for us.
    public mutating func receive(_ m: MAV.Timesync, _ now: Double) {
        guard m.tc1 != 0, let sent = pending.removeValue(forKey: m.ts1), now >= sent, now - sent <= Self.longest else { return }
        let sample = Sample(at: now, offset: (sent + now) / 2 - Double(m.tc1) * 1e-9, roundTrip: now - sent)
        // The flight controller restarted: its clock began again.
        if let old = offset, abs(old - sample.offset) > 1 { samples.removeAll() }
        samples.append(sample)
        samples.removeAll { now - $0.at > Self.window }
    }
}

/// The time stamps of the sensors, on the phone's one clock. The core orders everything by them.
enum Stamp {
    /// What is older says nothing about now, s.
    static let oldest = 1.0
    /// The flight controller's clock is known to a quarter of a second (`TimeSync.longest`). What is farther ahead comes from another clock, s.
    static let ahead = 0.5

    /// Never later than now; nil = the sensor counts as silent.
    static func checked(_ t: Double, _ now: Double) -> Double? { t >= now - oldest && t <= now + ahead ? min(t, now) : nil }
}
