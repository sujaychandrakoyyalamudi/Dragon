import Foundation
#if canImport(Glibc)
import Glibc
#elseif canImport(Darwin)
import Darwin
#endif

/// A TCP connection to ArduPilot's simulator, for rehearsals and for the automatic flight sessions.
public final class TCPTransport: @unchecked Sendable {
    public struct Failure: Error, CustomStringConvertible {
        public let description: String
    }

    private let socket: Int32
    private let lock = NSLock()
    private var open = true

    private init(socket: Int32) { self.socket = socket }
    deinit { close() }

    private static func reason() -> String { String(cString: strerror(errno)) }

    /// `receiveBuffer`: a small one makes the simulator wait for us instead of running ahead.
    public static func connect(host: String, port: Int, timeout: Double = 5, receiveBuffer: Int32? = nil) throws -> TCPTransport {
        var hints = addrinfo()
        hints.ai_family = AF_UNSPEC
        #if canImport(Glibc)
        hints.ai_socktype = Int32(SOCK_STREAM.rawValue)
        #else
        hints.ai_socktype = SOCK_STREAM
        #endif
        var list: UnsafeMutablePointer<addrinfo>?
        guard getaddrinfo(host, String(port), &hints, &list) == 0, let first = list else {
            throw Failure(description: "The address \(host) is not known.")
        }
        defer { freeaddrinfo(first) }
        var last = "no address"
        var next: UnsafeMutablePointer<addrinfo>? = first
        while let info = next?.pointee {
            next = info.ai_next
            let s = socket_(info.ai_family, info.ai_socktype, info.ai_protocol)
            guard s >= 0 else {
                last = reason()
                continue
            }
            if var size = receiveBuffer { setsockopt(s, SOL_SOCKET, SO_RCVBUF, &size, socklen_t(MemoryLayout<Int32>.size)) }
            var on: Int32 = 1
            setsockopt(s, Int32(IPPROTO_TCP), TCP_NODELAY, &on, socklen_t(MemoryLayout<Int32>.size))
            #if canImport(Darwin)
            setsockopt(s, SOL_SOCKET, SO_NOSIGPIPE, &on, socklen_t(MemoryLayout<Int32>.size))
            #endif
            let flags = fcntl(s, F_GETFL)
            _ = fcntl(s, F_SETFL, flags | O_NONBLOCK)
            #if canImport(Glibc)
            let started = Glibc.connect(s, info.ai_addr, info.ai_addrlen)
            #else
            let started = Darwin.connect(s, info.ai_addr, info.ai_addrlen)
            #endif
            if started == 0 || (errno == EINPROGRESS && wait(s, Int16(POLLOUT), timeout) && socketError(s) == 0) {
                _ = fcntl(s, F_SETFL, flags & ~O_NONBLOCK)
                return TCPTransport(socket: s)
            }
            last = socketError(s) == 0 ? "no answer" : String(cString: strerror(socketError(s)))
            closeSocket(s)
        }
        throw Failure(description: "\(host) port \(port): \(last)")
    }

    private static func socketError(_ s: Int32) -> Int32 {
        var error: Int32 = 0
        var size = socklen_t(MemoryLayout<Int32>.size)
        getsockopt(s, SOL_SOCKET, SO_ERROR, &error, &size)
        return error
    }

    private static func wait(_ s: Int32, _ events: Int16, _ timeout: Double) -> Bool {
        var p = pollfd(fd: s, events: events, revents: 0)
        return poll(&p, 1, Int32((timeout * 1000).clamped(0, 1e6))) > 0
    }

    /// Waits up to `timeout` for data. Empty = nothing came.
    public func receive(timeout: Double) throws -> [UInt8] {
        guard Self.wait(socket, Int16(POLLIN), timeout) else { return [] }
        var buffer = [UInt8](repeating: 0, count: 4096)
        let n = recv(socket, &buffer, buffer.count, 0)
        guard n > 0 else { throw Failure(description: n == 0 ? "The simulator closed the connection." : Self.reason()) }
        return Array(buffer.prefix(n))
    }

    public func send(_ bytes: [UInt8]) throws {
        #if canImport(Glibc)
        let flags = Int32(MSG_NOSIGNAL)
        #else
        let flags: Int32 = 0
        #endif
        lock.lock()
        defer { lock.unlock() }
        guard open else { throw Failure(description: "The connection is closed.") }
        var sent = 0
        while sent < bytes.count {
            let n = bytes.withUnsafeBytes { raw in
                raw.baseAddress.map { sendBytes(socket, $0 + sent, bytes.count - sent, flags) } ?? 0
            }
            guard n > 0 else { throw Failure(description: Self.reason()) }
            sent += n
        }
    }

    public func close() {
        lock.lock()
        defer { lock.unlock() }
        guard open else { return }
        open = false
        shutdown(socket, Int32(2))
        closeSocket(socket)
    }
}

// The C functions, under names that do not clash with the methods above.
private func socket_(_ family: Int32, _ type: Int32, _ proto: Int32) -> Int32 { socket(family, type, proto) }
private func closeSocket(_ s: Int32) { _ = close(s) }
private func sendBytes(_ s: Int32, _ p: UnsafeRawPointer, _ n: Int, _ flags: Int32) -> Int { send(s, p, n, flags) }
