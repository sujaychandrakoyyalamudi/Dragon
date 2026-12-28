import Foundation

/// One MAVLink message type. The conforming structs are generated (see ios/Tools/gen_mavlink.py).
public protocol MAVLinkMessage {
    static var id: UInt32 { get }
    static var name: String { get }
    static var crcExtra: UInt8 { get }
    /// Payload size including extension fields.
    static var payloadLength: Int { get }
    /// Payload size without extension fields.
    static var minPayloadLength: Int { get }
    init(from r: inout PayloadReader)
    func encode(to w: inout PayloadWriter)
}

/// Reads little-endian fields. Reading past the end gives zeros: MAVLink 2 cuts trailing zero bytes off a payload,
/// and an older sender does not know extension fields.
public struct PayloadReader {
    private let bytes: [UInt8]
    private var position = 0

    public init(_ payload: [UInt8]) { bytes = payload }

    private mutating func raw<T: FixedWidthInteger>(_: T.Type) -> T {
        var value: T = 0
        for i in 0..<MemoryLayout<T>.size where position + i < bytes.count {
            value |= T(truncatingIfNeeded: bytes[position + i]) << (8 * i)
        }
        position += MemoryLayout<T>.size
        return value
    }

    public mutating func read<T: FixedWidthInteger>() -> T { raw(T.self) }
    public mutating func read() -> Float { Float(bitPattern: raw(UInt32.self)) }
    public mutating func read() -> Double { Double(bitPattern: raw(UInt64.self)) }
    public mutating func array<T: FixedWidthInteger>(_ n: Int) -> [T] { (0..<n).map { _ in raw(T.self) } }
    public mutating func array(_ n: Int) -> [Float] { (0..<n).map { _ in read() } }
    public mutating func array(_ n: Int) -> [Double] { (0..<n).map { _ in read() } }

    /// A character array, up to the first zero.
    public mutating func string(_ n: Int) -> String {
        let field: [UInt8] = array(n)
        return String(decoding: field.prefix { $0 != 0 }, as: UTF8.self)
    }
}

public struct PayloadWriter {
    public private(set) var bytes: [UInt8] = []

    public init() {}

    public mutating func write<T: FixedWidthInteger>(_ value: T) {
        for i in 0..<MemoryLayout<T>.size { bytes.append(UInt8(truncatingIfNeeded: value >> (8 * i))) }
    }

    public mutating func write(_ value: Float) { write(value.bitPattern) }
    public mutating func write(_ value: Double) { write(value.bitPattern) }

    /// Exactly `n` elements: missing ones are zero, surplus ones are left out.
    public mutating func array<T: FixedWidthInteger>(_ values: [T], _ n: Int) {
        for i in 0..<n { write(i < values.count ? values[i] : 0) }
    }

    public mutating func array(_ values: [Float], _ n: Int) {
        for i in 0..<n { write(i < values.count ? values[i] : 0) }
    }

    public mutating func array(_ values: [Double], _ n: Int) {
        for i in 0..<n { write(i < values.count ? values[i] : 0) }
    }

    public mutating func string(_ text: String, _ n: Int) { array(Array(text.utf8.prefix(n)), n) }
}

/// CRC-16/MCRF4XX, the checksum of MAVLink ("X.25").
public enum MAVLinkCRC {
    public static func add(_ byte: UInt8, to crc: inout UInt16) {
        var t = byte ^ UInt8(truncatingIfNeeded: crc)
        t ^= t << 4
        let w = UInt16(t)
        crc = (crc >> 8) ^ (w << 8) ^ (w << 3) ^ (w >> 4)
    }

    public static func of<S: Sequence>(_ bytes: S, extra: UInt8) -> UInt16 where S.Element == UInt8 {
        var crc: UInt16 = 0xFFFF
        for b in bytes { add(b, to: &crc) }
        add(extra, to: &crc)
        return crc
    }
}

/// A received frame whose checksum was right.
public struct MAVFrame: Equatable {
    public var sequence: UInt8
    public var system: UInt8
    public var component: UInt8
    public var message: UInt32
    public var payload: [UInt8]

    /// The message, or nil if the frame carries another one.
    public func decode<M: MAVLinkMessage>(_: M.Type = M.self) -> M? {
        guard message == M.id else { return nil }
        var r = PayloadReader(payload)
        return M(from: &r)
    }
}

/// Finds MAVLink 2 frames in a byte stream that may be split anywhere and may contain garbage.
public struct MAVLinkParser {
    public struct Statistics: Equatable {
        /// Frames with a correct checksum.
        public var frames = 0
        /// Bytes that belonged to no intact frame.
        public var junkBytes = 0
        /// Frame starts whose checksum was wrong or whose message id is unknown.
        public var damaged = 0
        /// Frames that never arrived, from gaps in the sequence numbers.
        public var missing = 0
    }

    static let start: UInt8 = 0xFD
    private static let headerLength = 10

    public private(set) var statistics = Statistics()
    private var buffer: [UInt8] = []
    private var nextSequence: [UInt16: UInt8] = [:]

    public init() {}

    public mutating func feed<C: Collection>(_ data: C, _ handler: (MAVFrame) -> Void) where C.Element == UInt8 {
        buffer.append(contentsOf: data)
        var i = 0
        while i < buffer.count {
            guard buffer[i] == Self.start else {
                statistics.junkBytes += 1
                i += 1
                continue
            }
            // Wait for the header, then for the rest of the frame.
            guard buffer.count - i >= 3 else { break }
            let length = Int(buffer[i + 1]), signed = buffer[i + 2] & 1 != 0
            let total = Self.headerLength + length + 2 + (signed ? 13 : 0)
            // Unknown "incompatible" flags mean the frame must not be used; more likely this is no frame at all.
            guard buffer[i + 2] & ~1 == 0 else {
                reject(&i)
                continue
            }
            guard buffer.count - i >= Self.headerLength else { break }
            let message = UInt32(buffer[i + 7]) | UInt32(buffer[i + 8]) << 8 | UInt32(buffer[i + 9]) << 16
            guard let extra = MAVCRCTable.extra(message) else {
                reject(&i)
                continue
            }
            guard buffer.count - i >= total else { break }
            let end = i + Self.headerLength + length
            let crc = MAVLinkCRC.of(buffer[(i + 1)..<end], extra: extra)
            guard crc == UInt16(buffer[end]) | UInt16(buffer[end + 1]) << 8 else {
                reject(&i)
                continue
            }
            let frame = MAVFrame(sequence: buffer[i + 4], system: buffer[i + 5], component: buffer[i + 6], message: message,
                                 payload: Array(buffer[(i + Self.headerLength)..<end]))
            count(frame)
            handler(frame)
            i += total
        }
        buffer.removeFirst(i)
    }

    /// A start byte that starts no frame: go on right behind it, because a real frame may begin inside.
    private mutating func reject(_ i: inout Int) {
        statistics.damaged += 1
        statistics.junkBytes += 1
        i += 1
    }

    private mutating func count(_ f: MAVFrame) {
        statistics.frames += 1
        let sender = UInt16(f.system) << 8 | UInt16(f.component)
        if let expected = nextSequence[sender] { statistics.missing += Int(f.sequence &- expected) }
        nextSequence[sender] = f.sequence &+ 1
    }

    /// Forget half a frame and the sequence numbers, for a new connection.
    public mutating func reset() {
        buffer.removeAll()
        nextSequence.removeAll()
    }
}

/// Packs messages of one sender and numbers them.
public struct MAVLinkEncoder {
    public let system: UInt8
    public let component: UInt8
    private var sequence: UInt8 = 0

    public init(system: UInt8, component: UInt8) {
        self.system = system
        self.component = component
    }

    public mutating func encode<M: MAVLinkMessage>(_ message: M) -> [UInt8] {
        defer { sequence &+= 1 }
        return Self.frame(message, sequence: sequence, system: system, component: component)
    }

    static func frame<M: MAVLinkMessage>(_ message: M, sequence: UInt8, system: UInt8, component: UInt8) -> [UInt8] {
        var w = PayloadWriter()
        message.encode(to: &w)
        var payload = w.bytes
        while payload.count > 1, payload.last == 0 { payload.removeLast() }
        var out: [UInt8] = [MAVLinkParser.start, UInt8(payload.count), 0, 0, sequence, system, component,
                            UInt8(truncatingIfNeeded: M.id), UInt8(truncatingIfNeeded: M.id >> 8), UInt8(truncatingIfNeeded: M.id >> 16)]
        out += payload
        let crc = MAVLinkCRC.of(out.dropFirst(), extra: M.crcExtra)
        out.append(UInt8(truncatingIfNeeded: crc))
        out.append(UInt8(truncatingIfNeeded: crc >> 8))
        return out
    }
}
