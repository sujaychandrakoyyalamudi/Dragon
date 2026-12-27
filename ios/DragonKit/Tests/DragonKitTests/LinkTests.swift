import CDragonLink
import XCTest
@testable import DragonKit

final class LinkTests: XCTestCase {
    func testHeadersAreTheFirmwaresHeaders() throws {
        for file in ["include/dragon_link_protocol.h", "layouts/dragon_s.h", "layouts/dragon_l.h"] {
            let name = String(file.split(separator: "/")[1])
            let copy = try Data(contentsOf: repository.appendingPathComponent("ios/DragonKit/Sources/CDragonLink/protocol/" + name))
            let original = try Data(contentsOf: repository.appendingPathComponent("firmware/link/" + file))
            XCTAssertEqual(copy, original, "Run ios/Tools/sync_generated.sh and check what changed in \(name).")
        }
    }

    // ------------------------------------------------------------------------------------------ UART service

    func testWritesCarryWholeFramesAndNothingIsLost() {
        for size in [20, 65, 182, 244, 509] {
            var dice = Dice(UInt64(size)), queue = UARTWriteQueue(limit: 1000), sent: [UInt8] = [], got: [UInt8] = []
            for _ in 0..<300 {
                let frame = (0..<Int.random(in: 12...280, using: &dice)).map { _ in UInt8.random(in: 0...255, using: &dice) }
                sent += frame
                queue.add(frame, .essential)
                while Bool.random(using: &dice), let write = queue.next(size) {
                    XCTAssertLessThanOrEqual(write.count, size)
                    got += write
                }
            }
            while let write = queue.next(size) { got += write }
            XCTAssertEqual(got, sent)
        }
    }

    func testOnlyTheNewestTargetWaits() {
        var queue = UARTWriteQueue()
        for i in 0..<10 {
            queue.add([1, UInt8(i)], .velocity)
            queue.add([2, UInt8(i)], .cradle)
        }
        queue.add([3], .essential)
        queue.add([4], .essential)
        XCTAssertEqual(queue.next(100), [1, 9, 2, 9, 3, 4])
        XCTAssertNil(queue.next(100))
        XCTAssertEqual(queue.replaced, 18)
    }

    func testAFrameOnItsWayIsNotReplaced() {
        var queue = UARTWriteQueue()
        queue.add([UInt8](repeating: 1, count: 30), .velocity)
        XCTAssertEqual(queue.next(20)?.count, 20)
        queue.add([UInt8](repeating: 2, count: 30), .velocity)
        XCTAssertEqual(queue.next(20), [UInt8](repeating: 1, count: 10))
        XCTAssertEqual(queue.next(40), [UInt8](repeating: 2, count: 30))
    }

    func testDeadLinkDropsTheOldest() {
        var queue = UARTWriteQueue(limit: 8)
        for i in 0..<20 { queue.add([UInt8(i)], .essential) }
        XCTAssertEqual(queue.next(100), (12..<20).map { UInt8($0) })
        XCTAssertEqual(queue.dropped, 12)
    }

    func testWriterNumbersFramesFromSeveralThreads() {
        var parser = MAVLinkParser(), stream: [UInt8] = []
        let writer = LinkWriter { frame, _ in stream += frame }
        DispatchQueue.concurrentPerform(iterations: 200) { _ in writer.sendHeartbeat() }
        var frames: [MAVFrame] = []
        parser.feed(stream) { frames.append($0) }
        XCTAssertEqual(frames.map(\.sequence), (0..<200).map { UInt8($0) })
        XCTAssertEqual(Set(frames.map { [$0.system, $0.component] }), [[255, 190]])
        XCTAssertEqual(frames.first?.decode(MAV.Heartbeat.self)?.type, MAV.VehicleType.gcs)
    }

    // ----------------------------------------------------------------------------------- Dragon Link service

    private func encode<T>(_ value: T) -> [UInt8] { withUnsafeBytes(of: value) { Array($0) } }

    func testStatus() throws {
        var s = dl_status_t()
        s.version = UInt8(DL_PROTOCOL_VERSION)
        s.fault_code = 3
        s.flags = UInt16(DL_FLAG_FC_HEARD | DL_FLAG_PHONE_READY | DL_FLAG_RANGING_ON | DL_FLAG_PRX_HELD)
        s.uptime_ms = 61_500
        (s.lidar_type, s.lidar_turns, s.lidar_errors) = (UInt8(DL_LIDAR_AUTO), 1003, 7)
        s.sensors_fitted = 0x7F
        s.sensors_ok = 0x77
        (s.fc_age_ms, s.phone_age_ms, s.nearest_mm, s.nearest_deg, s.up_mm) = (12, 0xFFFF, 1850, 270, 0xFFFF)
        (s.ble_payload, s.ble_interval, s.ble_phy, s.last_cmd_seq, s.last_cmd_result) = (244, 12, 2, 8, UInt8(DL_RESULT_ARMED))
        let bytes = encode(s)
        let status = try XCTUnwrap(LinkStatus(bytes + [9, 9, 9]))        // longer: newer firmware
        XCTAssertTrue(status.flightControllerHeard && status.phoneReady && status.rangingOn && status.proximityHeld)
        XCTAssertFalse(status.flightControllerArmed || status.sensorRailFault || status.wifiOn)
        XCTAssertEqual(status.deadSensors, [3])
        XCTAssertTrue(status.lidarFitted && !status.lidarOK)
        assertClose(status.lidarTurnsPerSecond, 10.03)
        XCTAssertEqual(status.lidarErrors, 7)
        XCTAssertEqual(status.nearest?.distance, 1.85)
        XCTAssertEqual(status.nearest?.bearing, 270)
        XCTAssertNil(status.clearanceAbove)
        XCTAssertNil(status.phoneAge)
        assertClose(status.flightControllerAge, 0.012)
        assertClose(status.connectionInterval, 0.015)
        XCTAssertEqual(status.lastCommand.result, .armed)
        XCTAssertNotNil(status.faultText)
        XCTAssertNil(LinkStatus(Array(bytes.dropLast())), "too short")
        s.version = 200
        XCTAssertNil(LinkStatus(encode(s)), "other protocol")
    }

    func testWarningsOfTheBoard() throws {
        var s = dl_status_t()
        s.version = UInt8(DL_PROTOCOL_VERSION)
        XCTAssertEqual(try XCTUnwrap(LinkStatus(encode(s))).warnings, [])
        s.flags = UInt16(DL_FLAG_LAPTOP_ID)
        XCTAssertEqual(try XCTUnwrap(LinkStatus(encode(s))).warnings.first?.contains("254"), true)
        // The supply of the cradle's servo has cut off: the flag stays for two seconds, the count for ever.
        (s.flags, s.fault_code, s.servo_faults) = (UInt16(DL_FLAG_SERVO_FAULT), 8, 3)
        let status = try XCTUnwrap(LinkStatus(encode(s)))
        XCTAssertEqual(status.warnings.count, 1)
        let health = SensorHealth(status)
        XCTAssert(health.cradleOverload && health.cradleOverloads == 3)
        XCTAssertNil(health.fault, "not a fault of the obstacle sensors")
    }

    /// A new board expects the ring of small sensors. On a drone without one it reports them missing until it has been told.
    func testRingIsAnOption() throws {
        var s = dl_status_t()
        (s.version, s.fault_code, s.sensors_fitted, s.sensors_ok) = (UInt8(DL_PROTOCOL_VERSION), 1, 0x7F, 0)
        func fault(_ hasRing: Bool?) -> String? { LinkStatus(encode(s)).flatMap { SensorHealth($0, hasRing: hasRing).fault } }
        XCTAssertEqual(fault(nil), SensorHealth.question)
        XCTAssertNil(fault(false))
        XCTAssertEqual(fault(true)?.contains("1, 2, 3, 4, 5, 6, 7."), true)
        // The scanner is no option.
        (s.lidar_type, s.fault_code) = (UInt8(DL_LIDAR_AUTO), 11)
        XCTAssertEqual(fault(false)?.contains("scanning LiDAR"), true)
        (s.fault_code, s.sensors_fitted) = (0, 0)
        XCTAssertEqual(fault(false)?.contains("scanning LiDAR"), true)
        s.flags = UInt16(DL_FLAG_LIDAR_OK)
        XCTAssertNil(fault(false) ?? fault(true) ?? fault(nil), "no ring is no fault")
    }

    func testRanges() throws {
        var r = dl_ranges_t()
        r.sensor = 5
        r.cycle = 777
        r.time_ms = 123_456
        withUnsafeMutableBytes(of: &r.mm) { raw in
            let mm = raw.bindMemory(to: UInt16.self)
            for i in 0..<64 { mm[i] = UInt16(1000 + i) }
            mm[0] = UInt16(DL_MM_NO_TARGET)
            mm[1] = UInt16(DL_MM_INVALID)
            mm[2] = UInt16(DL_MM_MASKED)
        }
        let bytes = encode(r)
        XCTAssertEqual(bytes.count, 136)
        let grid = try XCTUnwrap(RangeGrid(bytes))
        XCTAssertEqual([grid.sensor, Int(grid.cycle)], [5, 777])
        assertClose(grid.time, 123.456)
        XCTAssertNil(grid.distance(0) ?? grid.distance(1) ?? grid.distance(2))
        assertClose(grid.distance(63), 1.063)
        XCTAssertNil(grid.distance(64))
        XCTAssertEqual(grid.invalidZones, 1)
        XCTAssertEqual(grid.encoded, bytes)
        XCTAssertNil(RangeGrid(Array(bytes.dropLast())))
        XCTAssertNil(RangeGrid([99] + bytes.dropFirst()))
    }

    /// Some sensors of the ring are fitted turned about their line of sight. The numbers come from the firmware's dl_zone_ray().
    func testDirectionsOfTurnedGrids() {
        let corner = SensorMount(position: .zero, yaw: radians(60), roll: radians(45))
        let up = SensorMount(position: .zero, yaw: .pi, pitch: .pi / 2, looksUp: true)
        let rays: [(SensorMount, Int, Vec3)] = [
            (corner, 0, Vec3(0.5, 0.86603, -0.69741)), (corner, 7, Vec3(-0.10398, 1.21473, 0)), (corner, 34, Vec3(0.66195, 0.77253, -0.09431)),
            (corner, 63, Vec3(0.5, 0.86603, 0.69741)), (up, 0, Vec3(0.49315, 0.49315, -1)), (up, 34, Vec3(-0.06554, 0.19891, -1)),
        ]
        for (mount, zone, ray) in rays { XCTAssertLessThan((mount.ray(zone: zone) - ray).length, 1e-4, "zone \(zone)") }
    }

    func testScan() throws {
        for (count, degrees) in [(180, 2), (120, 3)] {
            var raw = dl_scan_t()
            (raw.version, raw.flags, raw.sequence) = (UInt8(DL_PROTOCOL_VERSION), UInt8(DL_SCAN_PARTIAL), 65_535)
            (raw.time_ms, raw.turn_ms, raw.bin_deg, raw.count) = (61_000, 100, UInt8(degrees), UInt8(count))
            withUnsafeMutableBytes(of: &raw.bin) { for i in 0..<count { $0[i] = UInt8(i) } }
            let bytes = Array(encode(raw).prefix(12 + count)), scan = try XCTUnwrap(LinkScan(bytes))
            XCTAssertEqual(scan.bins, (0..<count).map { UInt8($0) })
            XCTAssertTrue(scan.partial)
            XCTAssertNil(scan.distance(0))
            assertClose(scan.distance(100), 5)
            assertClose(scan.direction(count / 4), .pi / 2)
            // A turn starts and ends at the tail: ahead is half a turn old, right of the drone comes last.
            assertClose(scan.time(0), 60.95)
            assertClose(scan.time(count / 4), 60.975)
            assertClose(scan.time(count / 2), 60.9)
            assertClose(scan.time(count * 3 / 4), 60.925)
            raw.flags = UInt8(DL_SCAN_COUNTERCLOCKWISE)
            assertClose(LinkScan(encode(raw))?.time(0), 60.95)
            assertClose(LinkScan(encode(raw))?.time(count / 4), 60.925)
            assertClose(LinkScan(encode(raw))?.time(count * 3 / 4), 60.975)
            XCTAssertNil(LinkScan(Array(bytes.dropLast())), "cut short")
            raw.count = 200
            XCTAssertNil(LinkScan(encode(raw)))
            raw.count = UInt8(count - 1)
            XCTAssertNil(LinkScan(encode(raw)), "bins that do not make a full turn")
        }
        XCTAssertNil(LinkScan([]))
    }

    private func info() -> dl_info_t {
        var i = dl_info_t()
        (i.version, i.board, i.airframe) = (UInt8(DL_PROTOCOL_VERSION), UInt8(DL_BOARD_DRAGON_LINK_V1), UInt8(ascii: "S"))
        (i.fw_major, i.fw_minor, i.fw_patch, i.ranging_hz, i.range_min_mm, i.range_max_mm) = (1, 4, 2, 10, 50, 3500)
        i.flags = UInt8(DL_INFO_LAYOUT_PROVISIONAL)
        i.device_id = (0xA1, 0x0B)
        i.lidar = dl_lidar_setup_t(type: UInt8(DL_LIDAR_LD19), flags: 0, x_mm: 0, y_mm: 0, z_mm: -70, yaw_cdeg: 9000, min_mm: 200, max_mm: 9000,
                                   bright: 100, dark: 10, min_points: 2, turns: 2)
        i.sensors.1 = dl_sensor_mount_t(x_mm: 60, y_mm: 80, z_mm: -10, yaw_cdeg: 6000, pitch_cdeg: 500, roll_cdeg: -300,
                                        flags: UInt8(DL_MOUNT_ENABLED | DL_MOUNT_FACES), reserved: 0, mask: (1, 0, 0, 0, 0, 0, 0, 0x80))
        return i
    }

    func testInfo() throws {
        let i = try XCTUnwrap(LinkInfo(encode(info())))
        XCTAssertEqual(i.airframe, .small)
        XCTAssertEqual(i.firmware, "1.4.2")
        XCTAssertEqual(i.deviceID, "A10B")
        assertClose(i.rangeMax, 3.5)
        XCTAssertTrue(i.provisionalLayout)
        XCTAssertEqual(i.lidar, LidarMount(.ld19, position: Vec3(0, 0, -0.07), yaw: .pi / 2, reach: 9))
        XCTAssertEqual(i.sensors.count, 8)
        XCTAssertEqual(i.sensors.filter(\.enabled).count, 1)
        assertClose(i.sensors[1].position, Vec3(0.06, 0.08, -0.01))
        XCTAssertEqual(i.sensors[1].mask, [1, 0, 0, 0, 0, 0, 0, 0x80])
        XCTAssertNil(LinkInfo([200] + encode(info()).dropFirst()))
        XCTAssertEqual(LinkInfo.version(of: [2]), 2)
    }

    /// The same turns as in the header's comment, written out one after the other.
    func testZoneDirections() throws {
        var raw = info()
        for (yaw, pitch, roll, mirror) in [(0.0, 0.0, 0.0, false), (60, 5, -3, false), (180, 0, 0, false), (-120, 10, 90, true), (0, 90, 0, false)] {
            raw.sensors.1.yaw_cdeg = Int16(yaw * 100)
            raw.sensors.1.pitch_cdeg = Int16(pitch * 100)
            raw.sensors.1.roll_cdeg = Int16(roll * 100)
            raw.sensors.1.flags = UInt8(DL_MOUNT_ENABLED | DL_MOUNT_FACES | (mirror ? DL_MOUNT_MIRROR : 0))
            let mount = try XCTUnwrap(LinkInfo(encode(raw))).sensors[1]
            for zone in 0..<64 {
                let row = zone / 8, column = mirror ? 7 - zone % 8 : zone % 8
                let az = radians((Double(column) - 3.5) * 7.5), el = radians((3.5 - Double(row)) * 7.5)
                let s = Vec3(1, tan(az), -tan(el))
                let (r, p, y) = (radians(roll), radians(pitch), radians(yaw))
                let a = Vec3(s.x, cos(r) * s.y - sin(r) * s.z, sin(r) * s.y + cos(r) * s.z)
                let b = Vec3(cos(p) * a.x + sin(p) * a.z, a.y, -sin(p) * a.x + cos(p) * a.z)
                let c = Vec3(cos(y) * b.x - sin(y) * b.y, sin(y) * b.x + cos(y) * b.y, b.z)
                assertClose(mount.ray(zone: zone), c, 1e-9)
            }
        }
        // Plain words: the front sensor's top left zone looks forward, left and up; the upward sensor looks up.
        let front = SensorMount(position: .zero, yaw: 0).ray(zone: 0), up = SensorMount(position: .zero, yaw: 0, pitch: .pi / 2).ray(zone: 27)
        XCTAssert(front.x > 0 && front.y < 0 && front.z < 0)
        XCTAssert(up.z < -0.99)
    }

    func testCommands() throws {
        XCTAssertEqual(LinkCommand.nop.encoded(sequence: 7), [0, 7, 0, 0])
        XCTAssertEqual(LinkCommand.save.encoded(sequence: 1), [1, 1, 0, 0])
        XCTAssertEqual(LinkCommand.ranging(on: true, rateHz: 10).encoded(sequence: 2, save: true), [2, 2, 1, 6, 1, 10, 0, 0, 0, 0])
        XCTAssertEqual(LinkCommand.airframe(.large).encoded(sequence: 3, save: true), [3, 3, 1, 1, UInt8(ascii: "L")])
        XCTAssertEqual(LinkCommand.learnMasks(seconds: 10).encoded(sequence: 4), [6, 4, 0, 4, 1, 10, 0, 0])
        XCTAssertEqual(LinkCommand.restartSensors(0x7F).encoded(sequence: 5), [7, 5, 0, 1, 0x7F])
        XCTAssertEqual(LinkCommand.wifi(on: false).encoded(sequence: 6), [8, 6, 0, 1, 0])
        XCTAssertEqual(LinkCommand.ring(fitted: false).encoded(sequence: 7, save: true), [11, 7, 1, 1, 0])
        XCTAssertEqual(LinkResult(attError: 0x84), .armed)
        XCTAssertNil(LinkResult(attError: 5))
        XCTAssertEqual(LinkResult(attError: 0x90), .other(16))
    }
}
