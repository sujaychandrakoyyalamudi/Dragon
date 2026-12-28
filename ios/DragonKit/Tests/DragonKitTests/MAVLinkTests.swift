import XCTest
@testable import DragonKit

final class MAVLinkTests: XCTestCase {
    private func parse(_ bytes: [UInt8], pieces: ClosedRange<Int>, _ dice: inout Dice) -> ([MAVFrame], MAVLinkParser) {
        var parser = MAVLinkParser(), frames: [MAVFrame] = [], rest = bytes[...]
        while !rest.isEmpty {
            let n = min(Int.random(in: pieces, using: &dice), rest.count)
            parser.feed(rest.prefix(n)) { frames.append($0) }
            rest = rest.dropFirst(n)
        }
        return (frames, parser)
    }

    func testFramesSplitAnywhereAndJunkBetweenThem() {
        for seed in 1...200 {
            var dice = Dice(UInt64(seed)), encoder = MAVLinkEncoder(system: 1, component: 1)
            var stream: [UInt8] = [], sent: [MAV.Attitude] = []
            for i in 0..<40 {
                let m = MAV.Attitude(timeBootMs: UInt32(i), roll: Float.random(in: -1...1, using: &dice), yaw: Float.random(in: -3...3, using: &dice))
                sent.append(m)
                // Junk without start bytes, which could swallow the beginning of the next frame.
                let junk = (0..<Int.random(in: 0...12, using: &dice)).map { _ in UInt8.random(in: 0...0xFC, using: &dice) }
                stream += junk + encoder.encode(m)
            }
            let (frames, parser) = parse(stream, pieces: 1...37, &dice)
            XCTAssertEqual(frames.compactMap { $0.decode(MAV.Attitude.self) }, sent)
            XCTAssertEqual(parser.statistics.missing, 0)
        }
    }

    /// Random bytes with many start bytes, damaged frames and intact ones: never a crash, never a wrong frame, and the
    /// parser finds back to the stream.
    func testDamagedStream() {
        for seed in 1...300 {
            var dice = Dice(UInt64(seed)), encoder = MAVLinkEncoder(system: 1, component: 1)
            var stream: [UInt8] = [], intact: [UInt32] = []
            for i in 0..<60 {
                var frame = encoder.encode(MAV.LocalPositionNed(timeBootMs: UInt32(i + 1), x: Float(i), vz: 3))
                switch Int.random(in: 0..<4, using: &dice) {
                case 0: frame[Int.random(in: 0..<frame.count, using: &dice)] ^= UInt8(1 << Int.random(in: 0..<8, using: &dice))
                // At least two bytes: a missing last byte can by chance be the next frame's start byte.
                case 1: frame.removeLast(Int.random(in: 2..<frame.count, using: &dice))
                case 2:
                    frame = (0..<Int.random(in: 1...30, using: &dice)).map { _ in
                        Bool.random(using: &dice) ? 0xFD : UInt8.random(in: 0...255, using: &dice)
                    }
                default: intact.append(UInt32(i + 1))
                }
                stream += frame
            }
            stream += [UInt8](repeating: 0, count: 300)       // lets a false start with a long length run out
            let (frames, _) = parse(stream, pieces: 1...80, &dice)
            let got = frames.compactMap { $0.decode(MAV.LocalPositionNed.self)?.timeBootMs }
            XCTAssertEqual(got, intact, "seed \(seed)")
        }
    }

    func testMissingFramesAreCountedPerSender() {
        var a = MAVLinkEncoder(system: 1, component: 1), b = MAVLinkEncoder(system: 1, component: 196), parser = MAVLinkParser()
        for i in 0..<20 {
            let one = a.encode(MAV.Attitude()), two = b.encode(MAV.Attitude())
            if i != 5, i != 6 { parser.feed(one) { _ in } }
            parser.feed(two) { _ in }
        }
        XCTAssertEqual(parser.statistics.missing, 2)
        XCTAssertEqual(parser.statistics.frames, 38)
    }

    func testFrameWithUnknownFlagIsNotUsed() {
        var frame = MAVLinkEncoder.frame(MAV.Heartbeat(customMode: 4), sequence: 0, system: 1, component: 1)
        frame[2] = 2
        var parser = MAVLinkParser(), n = 0
        parser.feed(frame) { _ in n += 1 }
        XCTAssertEqual(n, 0)
    }

    func testSignedFrameIsReadAndItsSignatureSkipped() {
        // Flag "signed" is part of the checksum, so the frame has to be built with it.
        var frame = MAVLinkEncoder.frame(MAV.Heartbeat(customMode: 4, type: 2), sequence: 9, system: 1, component: 1)
        frame[2] = 1
        let crc = MAVLinkCRC.of(frame[1..<(frame.count - 2)], extra: MAV.Heartbeat.crcExtra)
        frame.replaceSubrange((frame.count - 2)..., with: [UInt8(crc & 255), UInt8(crc >> 8)])
        frame += [UInt8](repeating: 0xFD, count: 13)
        frame += MAVLinkEncoder.frame(MAV.Heartbeat(customMode: 9), sequence: 10, system: 1, component: 1)
        var parser = MAVLinkParser(), modes: [UInt32] = []
        parser.feed(frame) { modes.append($0.decode(MAV.Heartbeat.self)?.customMode ?? 0) }
        XCTAssertEqual(modes, [4, 9])
    }

    func testUnknownExtensionBytesAndCutPayload() {
        let frame = MAVFrame(sequence: 0, system: 1, component: 1, message: MAV.SysStatus.id, payload: [1])
        XCTAssertEqual(frame.decode(MAV.SysStatus.self)?.onboardControlSensorsPresent, 1)
        XCTAssertEqual(frame.decode(MAV.SysStatus.self)?.voltageBattery, 0)
        let long = MAVFrame(sequence: 0, system: 1, component: 1, message: MAV.Heartbeat.id, payload: [UInt8](repeating: 7, count: 200))
        XCTAssertEqual(long.decode(MAV.Heartbeat.self)?.type, 7)
        XCTAssertNil(long.decode(MAV.Attitude.self))
    }
}
