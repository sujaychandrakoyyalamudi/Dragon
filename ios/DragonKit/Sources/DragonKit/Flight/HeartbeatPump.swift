import Dispatch
import Foundation

/// Sends the 1 Hz heartbeat that tells the flight controller "the phone is alive", from its own timer on its own queue, so
/// that no work on the screen or on pictures can delay it. Three seconds without one and the drone returns by itself.
///
/// It must not lie either: when the flight logic has not run for `patience` seconds, the heartbeats stop.
public final class HeartbeatPump: @unchecked Sendable {
    private let patience: Double
    private let lock = NSLock()
    private var alive: DispatchTime = .now()
    private var allowed = true
    private let writer: LinkWriter
    private let timer: DispatchSourceTimer

    public init(_ writer: LinkWriter, interval: Double = 0.8, patience: Double = 5) {
        (self.writer, self.patience) = (writer, patience)
        timer = DispatchSource.makeTimerSource(flags: .strict, queue: DispatchQueue(label: "dragon.heartbeat", qos: .userInteractive))
        timer.schedule(deadline: .now(), repeating: interval, leeway: .milliseconds(20))
        timer.setEventHandler { [weak self] in self?.beat() }
        timer.resume()
    }

    deinit { timer.cancel() }

    /// The flight logic calls this in every round.
    public func loopIsAlive(sending: Bool = true) {
        lock.lock()
        (alive, allowed) = (.now(), sending)
        lock.unlock()
    }

    private func beat() {
        lock.lock()
        let silent = Double(DispatchTime.now().uptimeNanoseconds &- alive.uptimeNanoseconds) * 1e-9, send = allowed && silent < patience
        lock.unlock()
        if send { writer.sendHeartbeat() }
    }
}
