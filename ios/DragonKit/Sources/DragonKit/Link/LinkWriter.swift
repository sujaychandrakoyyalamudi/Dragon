import Foundation

/// What a frame is for: decides what may be dropped when the radio cannot keep up.
public enum FrameKind: Sendable {
    /// Heartbeats, commands, parameters: never dropped.
    case essential
    /// Only the newest one matters.
    case velocity, cradle, obstacles
}

/// The single point where the app's MAVLink frames are numbered and handed to the link. Safe to call from any thread:
/// heartbeats come from their own timer.
public final class LinkWriter: @unchecked Sendable {
    private let lock = NSLock()
    private var encoder: MAVLinkEncoder
    private let sink: ([UInt8], FrameKind) -> Void

    public init(system: UInt8 = 255, component: UInt8 = 190, sink: @escaping ([UInt8], FrameKind) -> Void) {
        encoder = MAVLinkEncoder(system: system, component: component)
        self.sink = sink
    }

    public func send<M: MAVLinkMessage>(_ message: M, _ kind: FrameKind = .essential) {
        lock.lock()
        defer { lock.unlock() }
        sink(encoder.encode(message), kind)
    }

    public func sendHeartbeat() {
        send(MAV.Heartbeat(type: MAV.VehicleType.gcs, autopilot: MAV.Autopilot.invalid, systemStatus: MAV.State.active, mavlinkVersion: 3))
    }
}

/// Frames waiting for Bluetooth. A write carries as many whole frames as fit; only a frame longer than one write is
/// split. When writes are held up, an old velocity or cradle target is replaced by the newer one instead of queueing.
public struct UARTWriteQueue {
    private var waiting: [(frame: [UInt8], kind: FrameKind)] = []
    /// Rest of a frame whose first part is already on its way.
    private var rest: [UInt8] = []
    public private(set) var replaced = 0
    public private(set) var dropped = 0
    /// Frames that may wait before the oldest is given up: about a second of traffic. Reached only when the link is dead.
    private let limit: Int

    public init(limit: Int = 64) { self.limit = limit }

    public var isEmpty: Bool { waiting.isEmpty && rest.isEmpty }

    public mutating func add(_ frame: [UInt8], _ kind: FrameKind) {
        if kind != .essential, let i = waiting.firstIndex(where: { $0.kind == kind }) {
            waiting.remove(at: i)
            replaced += 1
        }
        waiting.append((frame, kind))
        if waiting.count > limit {
            waiting.removeFirst()
            dropped += 1
        }
    }

    /// The bytes of the next write, at most `size`; nil if nothing waits.
    public mutating func next(_ size: Int) -> [UInt8]? {
        guard size > 0 else { return nil }
        if !rest.isEmpty {
            let part = Array(rest.prefix(size))
            rest.removeFirst(part.count)
            return part
        }
        var out: [UInt8] = []
        while let first = waiting.first {
            if out.count + first.frame.count <= size {
                out += first.frame
            } else if out.isEmpty {
                out = Array(first.frame.prefix(size))
                rest = Array(first.frame.dropFirst(size))
            } else {
                break
            }
            waiting.removeFirst()
            if !rest.isEmpty { break }
        }
        return out.isEmpty ? nil : out
    }

    public mutating func removeAll() {
        waiting.removeAll()
        rest.removeAll()
    }
}
