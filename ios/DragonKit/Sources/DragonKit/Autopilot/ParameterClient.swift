import Foundation

/// Reads and writes flight controller settings by name, a few at a time, repeating what gets lost.
public final class ParameterClient {
    public enum Answer: Equatable, Sendable {
        case value(Double)
        /// This firmware has no such setting (or does not let it be written).
        case unknown
        case noAnswer
    }

    /// The latest value of every setting seen.
    public private(set) var known: [String: Double] = [:]
    public var system: UInt8 = 1

    private struct Request {
        let name: String
        let write: Double?
        let done: (Answer) -> Void
        var tries = 0
        var next = -Double.infinity
        var seen: Double?
    }

    private let writer: LinkWriter
    private var requests: [Request] = []
    private var now = -Double.infinity
    /// When the flight controller last answered, or when the first question of a series was asked.
    private var alive = -Double.infinity
    /// The flight controller keeps at most 20 questions and 5 answers waiting.
    static let window = 5, retry = 0.6, tries = 20
    /// Silence after which all questions are given up, s.
    static let patience = 6.0

    init(writer: LinkWriter) { self.writer = writer }

    /// Equal as far as single-precision storage can tell. Whole numbers, for example checksums, have to be exact.
    public static func same(_ a: Double, _ b: Double) -> Bool {
        a.rounded() == a && b.rounded() == b ? a == b : abs(a - b) <= max(1e-5 * max(abs(a), abs(b)), 1e-6)
    }

    public var isBusy: Bool { !requests.isEmpty }

    func reset() {
        let failed = requests
        requests.removeAll()
        known.removeAll()
        failed.forEach { $0.done(.noAnswer) }
    }

    public func read(_ name: String, _ done: @escaping (Answer) -> Void) { requests.append(Request(name: name, write: nil, done: done)) }

    /// `done` gets the value the flight controller has afterwards.
    public func write(_ name: String, _ value: Double, _ done: @escaping (Answer) -> Void) {
        requests.append(Request(name: name, write: value, done: done))
    }

    func tick(_ time: Double) {
        now = time
        if !requests.contains(where: { $0.tries > 0 }) { alive = now }
        if now - alive > Self.patience {
            let given = requests
            requests.removeAll()
            return given.forEach { $0.done($0.seen.map(Answer.value) ?? .noAnswer) }
        }
        var failed: [Request] = []
        var i = 0
        while i < min(requests.count, Self.window) {
            let r = requests[i]
            guard now >= r.next else {
                i += 1
                continue
            }
            if r.tries >= Self.tries {
                failed.append(requests.remove(at: i))
                continue
            }
            // A write is answered with the new value. If that got lost, ask for it instead of only writing again.
            if let value = r.write, r.tries % 2 == 0 {
                writer.send(MAV.ParamSet(paramValue: Float(value), targetSystem: system, targetComponent: MAV.Component.autopilot1,
                                         paramId: r.name, paramType: MAV.ParamType.real32))
            } else {
                writer.send(MAV.ParamRequestRead(paramIndex: -1, targetSystem: system, targetComponent: MAV.Component.autopilot1, paramId: r.name))
            }
            requests[i].tries += 1
            requests[i].next = now + Self.retry
            i += 1
        }
        for r in failed { r.done(r.seen.map(Answer.value) ?? .noAnswer) }
    }

    func receive(_ m: MAV.ParamValue) {
        let value = Double(m.paramValue)
        guard value.isFinite else { return }
        alive = now
        known[m.paramId] = value
        guard let i = requests.firstIndex(where: { $0.name == m.paramId && $0.tries > 0 }) else { return }
        if let wanted = requests[i].write, !Self.same(wanted, value) {
            requests[i].seen = value      // perhaps the answer to an older question: wait for the next
            return
        }
        requests.remove(at: i).done(.value(value))
    }

    func receive(_ m: MAV.ParamError) {
        alive = now
        guard m.error != MAV.ParamErrorCode.noError,
              let i = requests.firstIndex(where: { $0.name == m.paramId && $0.tries > 0 }) else { return }
        requests.remove(at: i).done(.unknown)
    }
}
