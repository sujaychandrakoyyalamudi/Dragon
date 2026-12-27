import DragonSim
import CDragonLink
import XCTest
@testable import DragonKit
#if canImport(Glibc)
import Glibc
#elseif canImport(Darwin)
import Darwin
#endif

/// Waits on a free port of this computer for one connection after the other.
private final class Server {
    let port: Int
    private let socket: Int32
    private(set) var client: Int32 = -1

    init() throws {
        #if canImport(Glibc)
        let s = Glibc.socket(AF_INET, Int32(SOCK_STREAM.rawValue), 0)
        #else
        let s = Darwin.socket(AF_INET, SOCK_STREAM, 0)
        #endif
        socket = s
        var a = sockaddr_in(), size = socklen_t(MemoryLayout<sockaddr_in>.size)
        a.sin_family = sa_family_t(AF_INET)
        a.sin_addr.s_addr = UInt32(0x7F00_0001).bigEndian
        let ready = withUnsafeMutablePointer(to: &a) { p in
            p.withMemoryRebound(to: sockaddr.self, capacity: 1) { bind(s, $0, size) == 0 && listen(s, 1) == 0 && getsockname(s, $0, &size) == 0 }
        }
        guard ready else { throw TCPTransport.Failure(description: "no port") }
        port = Int(UInt16(bigEndian: a.sin_port))
    }

    func accept(_ text: String) {
        #if canImport(Glibc)
        client = Glibc.accept(socket, nil, nil)
        #else
        client = Darwin.accept(socket, nil, nil)
        #endif
        _ = write(client, text, text.utf8.count)
    }

    func read(_ count: Int) -> [UInt8] {
        var out: [UInt8] = [], buffer = [UInt8](repeating: 0, count: 64)
        while out.count < count {
            let n = recv(client, &buffer, buffer.count, 0)
            guard n > 0 else { break }
            out += buffer.prefix(n)
        }
        return out
    }

    func hangUp() { _ = close(client) }
    deinit { _ = close(socket) }
}

/// The engine and its connections, in real time.
final class EngineTests: XCTestCase {
    /// A connection that the test plays with.
    private final class TestLink: Transport {
        /// Message numbers of what was sent.
        private(set) var sent: [Int] = []
        private(set) var stopped = false
        private(set) var orders: [LinkCommand] = []
        /// What the board answers; nil = "save" works, anything else not while the motors are armed.
        var answer: LinkResult?
        private var report: ((LinkEvent) -> Void)?

        func start(on queue: DispatchQueue, _ events: @escaping (LinkEvent) -> Void) { report = events }
        func stop() { stopped = true }
        func send(_ bytes: [UInt8], _ kind: FrameKind) { sent.append(Int(bytes[7]) | Int(bytes[8]) << 8 | Int(bytes[9]) << 16) }
        func count(_ message: UInt32) -> Int { sent.filter { $0 == Int(message) }.count }
        func configure(_ command: LinkCommand, save: Bool, _ done: @escaping (LinkResult?) -> Void) {
            orders.append(command)
            done(answer ?? (command == .save ? .ok : .armed))
        }
        func tell(_ e: LinkEvent) { report?(e) }
    }

    private let crew = SimCrew()

    private func engine() throws -> FlightEngine { try XCTUnwrap(FlightEngine(FlightSettings(.small), camera: crew, announcer: crew)) }

    /// Waits for a status that fits.
    private func wait(_ e: FlightEngine, _ name: String, _ fits: @escaping (FlightStatus) -> Bool) {
        let found = expectation(description: name)
        found.assertForOverFulfill = false
        e.queue.async { e.onStatus = { if fits($0) { found.fulfill() } } }
        wait(for: [found], timeout: 5)
    }

    private func answer<T>(_ ask: (@escaping (T) -> Void) -> Void) -> T? {
        let came = expectation(description: "answer")
        var out: T?
        ask {
            out = $0
            came.fulfill()
        }
        wait(for: [came], timeout: 5)
        return out
    }

    func testConnectionIsReportedAndKeptAlive() throws {
        let e = try engine(), link = TestLink()
        e.connect(link)
        wait(e, "searching") { $0.connection == .searching("Searching for the drone …") }
        e.queue.async { link.tell(.connected) }
        wait(e, "connected") { $0.connection == .on && $0.state != .disconnected && $0.longestSilence == 0 }
        e.queue.async { link.tell(.received([1])) }
        e.queue.asyncAfter(deadline: .now() + 0.3) { link.tell(.received([2])) }
        wait(e, "a gap") { $0.longestSilence > 0.25 && $0.longestSilence < 2 }
        // A sign of life every second, from the first one on: the flight controller comes back when it misses three.
        wait(e, "a second later") { _ in link.count(MAV.Heartbeat.id) >= 2 }
        e.queue.async { link.tell(.disconnected("The connection has ended.")) }
        wait(e, "gone") { $0.connection == .searching("The connection has ended.") && $0.state == .disconnected }

        // What an old connection still has to say does not matter.
        let new = TestLink()
        e.connect(new)
        e.queue.async {
            link.tell(.connected)
            new.tell(.disconnected("Bluetooth is switched off."))
        }
        wait(e, "the new one") { $0.connection == .searching("Bluetooth is switched off.") }
        XCTAssert(e.queue.sync { link.stopped })
        e.disconnect()
        wait(e, "off") { $0.connection == .off }
    }

    func testToolsOnlyWorkWhileTheyAreOpen() throws {
        let e = try engine(), link = TestLink()
        e.connect(link)
        e.queue.async { link.tell(.connected) }
        XCTAssertEqual(answer { e.testMotor(1, $0) }, .refused(MAV.Result.temporarilyRejected))
        XCTAssertEqual(answer { e.useTools(true, $0) }, true)
        wait(e, "open") { $0.maintenance }
        let before = e.queue.sync { link.count(MAV.GimbalManagerSetPitchyaw.id) }
        e.testCradle(0.2)
        XCTAssertEqual(e.queue.sync { link.count(MAV.GimbalManagerSetPitchyaw.id) }, before + 1)
        XCTAssertEqual(answer { e.testMotor(5, $0) }, .refused(MAV.Result.denied))
        XCTAssertEqual(answer { e.useTools(false, $0) }, false)
        wait(e, "closed") { !$0.maintenance }
        e.testCradle(0.2)
        XCTAssertEqual(e.queue.sync { link.count(MAV.GimbalManagerSetPitchyaw.id) }, before + 1)

        XCTAssertEqual(answer { e.configureBoard(.save, $0) }, LinkResult.ok)
        XCTAssertEqual(answer { e.configureBoard(.cancelLearning, $0) }, LinkResult.armed)
        e.disconnect()
        XCTAssertEqual(answer { e.configureBoard(.save, $0) } ?? .failed, nil)
    }

    func testBoardWithAnotherProtocolIsNamed() throws {
        let e = try engine(), link = TestLink()
        e.connect(link)
        e.queue.async {
            link.tell(.connected)
            link.tell(.info([1, 1, 83] + [UInt8](repeating: 0, count: 200)))
        }
        wait(e, "old board") { $0.boardProblem?.contains("Update the board.") == true && $0.info == nil }
        e.queue.async { link.tell(.info([9, 1, 83])) }
        wait(e, "new board") { $0.boardProblem?.contains("Update the app.") == true }
    }

    /// What the owner has said about the ring of small sensors goes to the board once, when that thinks otherwise.
    func testBoardIsToldAboutTheRing() throws {
        let e = try engine(), link = TestLink()
        var s = dl_status_t()
        (s.version, s.fault_code, s.sensors_fitted) = (UInt8(DL_PROTOCOL_VERSION), 1, 0x7F)
        func report() { e.queue.sync { link.tell(.status(withUnsafeBytes(of: s) { Array($0) })) } }
        func orders() -> [LinkCommand] { e.queue.sync { link.orders } }
        func settings(_ has: Bool?) {
            var new = FlightSettings(.small)
            new.hasRing = has
            e.perform { [new] in $0.change(new) }
        }
        e.connect(link)
        e.queue.sync { link.tell(.connected) }
        report()
        XCTAssertEqual(orders(), [], "nobody has said anything yet")
        // The board has no time now, then it obeys.
        settings(false)
        report()
        e.queue.sync { link.answer = .ok }
        report()
        report()
        XCTAssertEqual(orders(), [.ring(fitted: false), .ring(fitted: false)])
        s.sensors_fitted = 0
        report()
        XCTAssertEqual(orders().count, 2)
        settings(true)
        report()
        XCTAssertEqual(orders().last, .ring(fitted: true))
        // An old board does not know this.
        e.queue.sync {
            link.answer = .unknownCommand
            link.tell(.connected)
        }
        (s.sensors_fitted, s.flags) = (0x7F, UInt16(DL_FLAG_FC_ARMED))
        settings(false)
        report()
        XCTAssertEqual(orders().count, 3, "not while the motors run")
        s.flags = 0
        report()
        wait(e, "problem") { $0.boardProblem?.contains("Update its software.") == true }
    }

    // ------------------------------------------------------------------------------------------------- TCP

    func testTCPLinkComesBackAfterABreak() throws {
        let server = try Server(), link = TCPLink(host: "127.0.0.1", port: server.port), queue = DispatchQueue(label: "test")
        var events: [LinkEvent] = []
        let once = expectation(description: "connected"), twice = expectation(description: "connected twice")
        link.start(on: queue) { e in
            events.append(e)
            if e == .received(Array("one".utf8)) { once.fulfill() }
            if e == .received(Array("two".utf8)) { twice.fulfill() }
        }
        server.accept("one")
        wait(for: [once], timeout: 10)
        link.send(Array("hello".utf8), .essential)
        XCTAssertEqual(server.read(5), Array("hello".utf8))
        server.hangUp()
        server.accept("two")
        wait(for: [twice], timeout: 10)
        link.stop()
        let seen = queue.sync { events }
        XCTAssertEqual(seen, [.connected, .received(Array("one".utf8)), .disconnected("The simulator closed the connection."), .connected, .received(Array("two".utf8))])
    }

    func testNobodyThere() throws {
        // A port that was free a moment ago.
        let port = try Server().port, link = TCPLink(host: "127.0.0.1", port: port), told = expectation(description: "reason")
        told.assertForOverFulfill = false
        link.start(on: .main) { e in
            if case let .disconnected(why) = e, why.contains("127.0.0.1 port \(port)") { told.fulfill() }
        }
        wait(for: [told], timeout: 10)
        link.stop()
    }
}
