import XCTest
@testable import DragonKit

final class TimeSyncTests: XCTestCase {
    /// Bluetooth: 8 to 40 ms each way, sometimes much more, with a drifting crystal.
    func testOffsetWithJitterAndDrift() {
        var dice = Dice(3), sync = TimeSync(), worst = 0.0
        let drift = 40e-6
        func boot(_ phone: Double) -> Double { (phone - 1000) * (1 + drift) }
        var t = 1000.0
        while t < 1600 {
            t += 0.05
            guard let request = sync.request(t) else { continue }
            let up = Double.random(in: 0.008...0.04, using: &dice) + (Int.random(in: 0..<10, using: &dice) == 0 ? 0.2 : 0)
            let down = Double.random(in: 0.008...0.04, using: &dice)
            sync.receive(MAV.Timesync(tc1: Int64(boot(t + up) * 1e9), ts1: request.ts1), t + up + down)
            if t > 1005, let mapped = sync.phoneTime(boot: boot(t)) { worst = max(worst, abs(mapped - t)) }
        }
        XCTAssertLessThan(worst, 0.012)
        XCTAssertLessThan(sync.uncertainty ?? 1, 0.012)
    }

    func testForeignRequestsAndAnswersAreIgnored() throws {
        var sync = TimeSync()
        XCTAssertNil(sync.offset)
        let request = try XCTUnwrap(sync.request(10))
        XCTAssertEqual(request.tc1, 0)
        sync.receive(MAV.Timesync(tc1: 0, ts1: 55), 10.01)                    // its own request
        sync.receive(MAV.Timesync(tc1: 5_000_000_000, ts1: 55), 10.01)        // an answer to somebody else
        XCTAssertNil(sync.offset)
        sync.receive(MAV.Timesync(tc1: 5_000_000_000, ts1: request.ts1), 10.02)
        assertClose(sync.offset, 5.01, 1e-6)
        sync.receive(MAV.Timesync(tc1: 900_000_000_000, ts1: request.ts1), 10.02)      // the same answer twice
        assertClose(sync.offset, 5.01, 1e-6)
    }

    func testRestartOfTheFlightController() throws {
        var sync = TimeSync()
        for i in 0..<5 {
            let t = 100 + Double(i), r = try XCTUnwrap(sync.request(t))
            sync.receive(MAV.Timesync(tc1: Int64((t - 50) * 1e9), ts1: r.ts1), t + 0.02)
        }
        assertClose(sync.offset, 50.01, 1e-6)
        let r = try XCTUnwrap(sync.request(106))
        sync.receive(MAV.Timesync(tc1: 3_000_000_000, ts1: r.ts1), 106.2)       // worse round trip, but a new clock
        assertClose(sync.offset, 103.1, 1e-6)
    }
}
