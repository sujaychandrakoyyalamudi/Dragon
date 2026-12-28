import XCTest
@testable import DragonKit

/// The repository root, to compare copies and generated files with their originals.
let repository: URL = {
    var url = URL(fileURLWithPath: #filePath)
    for _ in 0..<5 { url.deleteLastPathComponent() }
    return url
}()

/// Repeatable random numbers.
struct Dice: RandomNumberGenerator {
    private var state: UInt64

    init(_ seed: UInt64) { state = seed &* 0x9E37_79B9_7F4A_7C15 | 1 }

    mutating func next() -> UInt64 {
        state ^= state << 13
        state ^= state >> 7
        state ^= state << 17
        return state
    }

    mutating func normal() -> Double {
        (-2 * log(Double.random(in: 1e-12..<1, using: &self))).squareRoot() * cos(2 * .pi * Double.random(in: 0..<1, using: &self))
    }
}

func assertClose(_ a: Double?, _ b: Double, _ tolerance: Double = 1e-9, _ note: String = "", file: StaticString = #filePath, line: UInt = #line) {
    guard let a else { return XCTFail("nil is not \(b). \(note)", file: file, line: line) }
    XCTAssertEqual(a, b, accuracy: tolerance, note, file: file, line: line)
}

func assertClose(_ a: Vec3, _ b: Vec3, _ tolerance: Double = 1e-9, _ note: String = "", file: StaticString = #filePath, line: UInt = #line) {
    XCTAssert((a - b).length <= tolerance, "\(a) is not \(b). \(note)", file: file, line: line)
}

extension FlightSettings {
    /// What makes the flight controller do this when the phone fails.
    mutating func use(_ p: ReturnProfile) {
        (walksOn, firstFlights) = (p != .retrace, false)
        if p != .retrace { obstacles = p == .land ? .careful : .open }
    }

    /// As far and as high as the flight controller's files allow.
    mutating func useAllRoom() {
        firstFlights = false
        (radius, ceiling) = (Room.widest(parameters()).radius, Room.widest(parameters()).height)
    }
}
