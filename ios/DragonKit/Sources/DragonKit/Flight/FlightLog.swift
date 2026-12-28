import Foundation

/// The flight log: one JSON object per line. Every line has the time `t` in phone seconds and a `kind`.
public final class FlightLog {
    public let url: URL?
    private let handle: FileHandle?
    private let sink: ((String) -> Void)?
    private let encoder: JSONEncoder = {
        let e = JSONEncoder()
        e.outputFormatting = [.sortedKeys, .withoutEscapingSlashes]
        return e
    }()

    public init(sink: ((String) -> Void)? = nil) { (url, handle, self.sink) = (nil, nil, sink) }

    /// A new file in `folder`, named after the date.
    public init(folder: URL, date: Date = Date()) throws {
        try FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
        let format = DateFormatter()
        format.locale = Locale(identifier: "en_US_POSIX")
        format.dateFormat = "yyyy-MM-dd HH-mm-ss"
        let file = folder.appendingPathComponent("Flight \(format.string(from: date)).jsonl")
        try Data().write(to: file)
        (url, handle, sink) = (file, try FileHandle(forWritingTo: file), nil)
    }

    deinit { try? handle?.close() }

    public enum Value: Encodable, Sendable, ExpressibleByStringLiteral, ExpressibleByFloatLiteral, ExpressibleByIntegerLiteral, ExpressibleByBooleanLiteral {
        case text(String), number(Double), flag(Bool), list([Double])

        public init(stringLiteral s: String) { self = .text(s) }
        public init(floatLiteral x: Double) { self = .number(x) }
        public init(integerLiteral i: Int) { self = .number(Double(i)) }
        public init(booleanLiteral b: Bool) { self = .flag(b) }

        public func encode(to encoder: Encoder) throws {
            var c = encoder.singleValueContainer()
            // Three decimals are a millimetre; JSON knows no infinity.
            func short(_ x: Double) -> Double? { x.isFinite ? (x * 1000).rounded() / 1000 : nil }
            switch self {
            case let .text(s): try c.encode(s)
            case let .number(x): try c.encode(short(x))
            case let .flag(b): try c.encode(b)
            case let .list(v): try c.encode(v.map(short))
            }
        }
    }

    public func write(_ kind: String, _ now: Double, _ fields: [String: Value] = [:]) {
        var line = fields
        line["t"] = .number(now)
        line["kind"] = .text(kind)
        guard let data = try? encoder.encode(line) else { return }
        try? handle?.write(contentsOf: data + [10])
        sink?(String(decoding: data, as: UTF8.self))
    }
}
