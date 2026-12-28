import Foundation

/// What comes out of a connection to the drone.
public enum LinkEvent: Equatable, Sendable {
    case connected
    /// Why it ended or could not be made, in words for the screen. The transport goes on trying until it is stopped.
    case disconnected(String)
    /// MAVLink bytes from the flight controller.
    case received([UInt8])
    /// Values of the link board's own characteristics (docs/dragon-link.md).
    case info([UInt8]), status([UInt8]), ranges([UInt8]), scan([UInt8])
}

/// A connection to the drone: Bluetooth in the app, TCP to a simulator.
public protocol Transport: AnyObject {
    /// Connects, and connects again whenever the connection breaks, until `stop`. All events arrive on `queue`.
    func start(on queue: DispatchQueue, _ events: @escaping (LinkEvent) -> Void)
    func stop()
    /// Never waits.
    func send(_ bytes: [UInt8], _ kind: FrameKind)
    /// A command for the link board. `done` runs on the queue; nil = there is no board, or it did not answer.
    func configure(_ command: LinkCommand, save: Bool, _ done: @escaping (LinkResult?) -> Void)
}

/// The simulator on a computer in the same network, or on this one. Lives until `stop`.
public final class TCPLink: Transport, @unchecked Sendable {
    public let host: String, port: Int
    private let lock = NSLock()
    private let writing = DispatchQueue(label: "dragon.tcp.write", qos: .userInitiated)
    /// Counts the starts; the thread of an older one ends by itself.
    private var run = 0
    private var link: TCPTransport?
    private var backlog = 0
    /// Seconds between attempts.
    static let pause = 1.0
    /// Writes that may wait when nobody reads. With more, the connection is as good as dead.
    static let mostWaiting = 500

    public init(host: String, port: Int) { (self.host, self.port) = (host, port) }

    private func locked<T>(_ work: () -> T) -> T {
        lock.lock()
        defer { lock.unlock() }
        return work()
    }

    public func start(on queue: DispatchQueue, _ events: @escaping (LinkEvent) -> Void) {
        stop()
        let mine = locked { run }
        let thread = Thread { [self] in serve(mine) { e in queue.async { if self.isCurrent(mine) { events(e) } } } }
        thread.name = "dragon.tcp.read"
        thread.qualityOfService = .userInteractive
        thread.start()
    }

    private func isCurrent(_ mine: Int) -> Bool { locked { run == mine } }

    /// The new connection counts only if nobody has called `stop` meanwhile.
    private func adopt(_ new: TCPTransport?, _ mine: Int) -> Bool {
        locked {
            guard run == mine else { return false }
            link?.close()
            (link, backlog) = (new, 0)
            return true
        }
    }

    private func serve(_ mine: Int, _ report: (LinkEvent) -> Void) {
        while isCurrent(mine) {
            do {
                let link = try TCPTransport.connect(host: host, port: port, timeout: 5)
                guard adopt(link, mine) else { return link.close() }
                report(.connected)
                while isCurrent(mine) {
                    let bytes = try link.receive(timeout: 0.5)
                    if !bytes.isEmpty { report(.received(bytes)) }
                }
            } catch {
                guard adopt(nil, mine) else { return }
                report(.disconnected("\(error)"))
                Thread.sleep(forTimeInterval: Self.pause)
            }
        }
    }

    public func stop() {
        locked {
            run += 1
            link?.close()
            link = nil
        }
    }

    public func send(_ bytes: [UInt8], _ kind: FrameKind) {
        let link: TCPTransport? = locked {
            guard backlog < Self.mostWaiting else { return nil }
            backlog += 1
            return self.link
        }
        guard let link else { return }
        writing.async { [self] in
            try? link.send(bytes)       // the reading thread notices a broken connection
            locked { backlog = max(backlog - 1, 0) }
        }
    }

    public func configure(_ command: LinkCommand, save: Bool, _ done: @escaping (LinkResult?) -> Void) { done(nil) }
}
