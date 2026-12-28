@testable import DragonKit
import XCTest

final class GaugeTests: XCTestCase {
    /// Reads the files of ios/Tools/gen_tables.py once more.
    func testPackTableIsUpToDate() throws {
        struct Rating: Decodable { let wind_ms, gust_ms: Double }
        struct Lean: Decodable { let airspeed_ms__tilt_deg: [[Double]], hover_min: Double }
        struct Vehicle: Decodable {
            struct Option: Decodable { let battery: String, hover_w, hover_a: Double }
            let options: [Option]
        }
        func read<T: Decodable>(_ path: String, _: T.Type) throws -> [String: T] {
            let data = try Data(contentsOf: repository.appendingPathComponent(path))
            var json = try XCTUnwrap(JSONSerialization.jsonObject(with: data) as? [String: Any], path)
            json["note"] = nil
            return try JSONDecoder().decode([String: T].self, from: JSONSerialization.data(withJSONObject: json))
        }
        let ratings = try read("sim/results/ratings.json", Rating.self), leans = try read("sizing/results/lean_vs_airspeed.json", Lean.self)
        let vehicles = try read("sizing/results/sizing.json", Vehicle.self), hint = "Run python3 ios/Tools/gen_tables.py"
        let files = try FileManager.default.contentsOfDirectory(atPath: repository.appendingPathComponent("ardupilot/params").path)
        XCTAssertEqual(Pack.all.map { "20_batt_\($0.drone.rawValue.lowercased())_\($0.type.rawValue)_\($0.capacity).parm" }.sorted(),
                       files.filter { $0.hasPrefix("20_batt_") }.sorted(), hint)
        for p in Pack.all {
            let vehicle = "dragon_\(p.drone.rawValue.lowercased())", key = "\(vehicle)_\(p.type.rawValue)"
            let rating = try XCTUnwrap(ratings[key]), lean = try XCTUnwrap(leans[key])
            XCTAssertEqual([p.wind, p.gust], [rating.wind_ms, rating.gust_ms], hint)
            XCTAssertEqual(p.lean, lean.airspeed_ms__tilt_deg.map { $0[1] }, hint)
            let model = try XCTUnwrap(vehicles[vehicle]?.options.first { $0.battery.contains("\(p.capacity) mAh") && $0.battery.contains(p.type == .liion ? "Li-ion" : "LiPo") })
            XCTAssertEqual([p.hover.watts, p.hover.amps, p.hoverMinutes], [model.hover_w, model.hover_a, lean.hover_min], hint)
        }
    }

    /// Whatever the numbers are: every drone has its standard pack, and they fit together.
    func testPacks() {
        for drone in Drone.allCases {
            XCTAssertEqual(drone.packs.first, drone.standardPack)
            for type in BatteryType.allCases { XCTAssertEqual(Pack.of(drone, type).type, drone.packs.contains(type) ? type : drone.standardPack) }
        }
        for p in Pack.all {
            XCTAssertLessThan(p.wind, p.gust)
            XCTAssert((0.4..<1).contains(p.inWind), "\(p.inWind)")
            // Far enough to notice a gust that is too strong.
            XCTAssertGreaterThan(Double(p.lean.count - 1), 1.25 * p.gust, p.name)
            // The current of the hover and its time stand for the same thing.
            XCTAssertEqual(0.8 * Double(p.capacity) / 1000 / p.hover.amps * 60, p.hoverMinutes, accuracy: 0.08 * p.hoverMinutes, p.name)
            // What the project's flight rules say; the thresholds count the leads, too.
            assertClose(p.weakResistance, 1.25 * p.resistance + 0.005)
            assertClose(p.badResistance, 1.5 * p.resistance + 0.005)
        }
    }

    func testAirspeedFromLean() {
        for pack in Pack.all {
            assertClose(pack.airspeed(lean: 0), 0)
            assertClose(pack.airspeed(lean: radians(pack.lean[8])), 8, 1e-9)
            assertClose(pack.airspeed(lean: radians((pack.lean[8] + pack.lean[9]) / 2)), 8.5, 1e-9)
            assertClose(pack.airspeed(lean: radians(pack.lean[1] / 2)), 0.5, 1e-9)
            assertClose(pack.airspeed(lean: radians(80)), Double(pack.lean.count - 1))
        }
    }

    /// Telemetry of a drone that flies at `velocity` in a wind, as ArduPilot sends it: attitude 25 times a second, velocity
    /// 12.5 times. `wind` is where the air moves to.
    private func fly(_ gauge: inout WindGauge, _ pack: Pack, from: Double = 0, seconds: Double, yaw: Double = 0.7, noise: Double = 0,
                     wind: (Double) -> Vec3, velocity: (Double) -> Vec3) {
        var dice = Dice(5), sent = velocity(from)
        for i in 0..<Int(seconds * 25) {
            let t = from + Double(i) * 0.04, v = velocity(t)
            if i % 2 == 0 { sent = v }
            let through = v - wind(t), speed = through.horizontal
            // Lean from the table, and what the acceleration needs on top.
            let row = min(Int(speed), pack.lean.count - 2)
            let hold = 9.80665 * tan(radians(pack.lean[row] + (pack.lean[row + 1] - pack.lean[row]) * (speed - Double(row))))
            var push = (velocity(t + 0.01) - velocity(t - 0.01)) * 50
            if speed > 0 { push = push + through * (hold / speed) }
            push = push + Vec3(noise * dice.normal(), noise * dice.normal(), 0)
            // Roll and pitch that tilt the thrust that way at this heading.
            let ahead = (push.x * cos(yaw) + push.y * sin(yaw)) / 9.80665, right = (push.y * cos(yaw) - push.x * sin(yaw)) / 9.80665
            let pitch = -atan(ahead), roll = atan(right * cos(pitch))
            gauge.update(VehicleState(time: t, velocity: sent, roll: roll, pitch: pitch, yaw: yaw), pack)
        }
    }

    func testHoverInWind() {
        for pack in Pack.all {
            for speed in [0, 4, pack.wind + 1] {
                var g = WindGauge()
                fly(&g, pack, seconds: 15, noise: 0.3, wind: { _ in Vec3(-speed * 0.6, speed * 0.8, 0) }, velocity: { _ in .zero })
                XCTAssertTrue(g.isSettled)
                assertClose(g.wind.mean, speed, 0.5)
                assertClose(g.air.mean, speed, 0.5)
                assertClose(g.wind.gust, speed, 0.9)
                // It comes from where the air moves away from.
                if speed > 0 { assertClose(wrapPi(g.direction - atan2(-0.8, 0.6)), 0, 0.05) }
            }
        }
    }

    func testAcceleratingInStillAirIsNoWind() {
        var g = WindGauge()
        // Speeding up and slowing down with up to 2.5 m/s², never fast.
        fly(&g, .of(.small, .lipo), seconds: 20, wind: { _ in .zero }, velocity: { Vec3(1.25 * sin(2 * $0), 0, 0) })
        XCTAssertLessThan(g.wind.mean, 0.4)
        XCTAssertLessThan(g.wind.gust, 0.6)
    }

    func testFollowingIntoTheWind() {
        var g = WindGauge()
        fly(&g, .of(.small, .lipo), seconds: 15, wind: { _ in Vec3(-8, 0, 0) }, velocity: { _ in Vec3(4, 0, 0) })
        assertClose(g.wind.mean, 8, 0.3)
        assertClose(g.air.mean, 12, 0.3)
        assertClose(g.direction, 0, 0.02)
        // The same wind from behind.
        g = WindGauge()
        fly(&g, .of(.large, .liion), seconds: 15, wind: { _ in Vec3(8, 0, 0) }, velocity: { _ in Vec3(4, 0, 0) })
        assertClose(g.wind.mean, 8, 0.3)
        assertClose(g.air.mean, 4, 0.3)
    }

    func testGustCountsForTenSeconds() {
        var g = WindGauge()
        // Two seconds of 12 m/s in a wind of 6.
        fly(&g, .of(.small, .lipo), seconds: 23, wind: { Vec3($0 > 10 && $0 < 12 ? 12 : 6, 0, 0) }, velocity: { _ in .zero })
        assertClose(g.air.gust, 6, 0.2)
        g = WindGauge()
        fly(&g, .of(.small, .lipo), seconds: 14, wind: { Vec3($0 > 10 && $0 < 12 ? 12 : 6, 0, 0) }, velocity: { _ in .zero })
        assertClose(g.air.gust, 12, 0.3)
        assertClose(g.air.mean, 7.2, 0.4)
    }

    // ------------------------------------------------------------------------------------------- battery

    private func gauge(_ drone: Drone, _ type: BatteryType) -> BatteryGauge {
        BatteryGauge(ParameterSet(drone: drone, battery: type), drone, type)
    }

    /// A start with a pack of some resistance; returns what the gauge measures in the hover.
    private func start(_ g: inout BatteryGauge, cells: Double, rest: Double, resistance: Double, current: Double, _ type: BatteryType) -> Double? {
        var t = Telemetry(), used = 3.0, now = 100.0, dice = Dice(3)
        func open() -> Double { rest * cells + (BatteryGauge.cellVoltage(type, charge: g.charge ?? 1) - BatteryGauge.cellVoltage(type, charge: first)) * cells }
        let first = BatteryGauge.charge(type, cellVoltage: rest)
        for i in 0..<240 {      // 20 Hz; telemetry twice a second
            now += 0.05
            let flying = i > 60, amps = flying ? current + 0.5 * dice.normal() : 0.6
            used += amps * 0.05 / 3.6
            if i % 10 == 0 {
                (t.armed, t.current, t.usedMAh, t.voltage) = (flying, amps, used, rest * cells - amps * resistance)
                if flying { t.voltage = open() - amps * resistance }
            }
            g.update(t, now)
            if flying { g.testPack(t, now) }
        }
        return g.resistance
    }

    func testPackResistanceInTheHover() throws {
        for pack in Pack.all {
            let (drone, type, current, cells) = (pack.drone, pack.type, pack.hover.amps, pack.drone == .small ? 4.0 : 6)
            for factor in [1.0, 1.4, 2.0] {
                var g = gauge(drone, type)
                let measured = try XCTUnwrap(start(&g, cells: cells, rest: 4.1, resistance: factor * pack.resistance + Pack.leads, current: current, type))
                assertClose(measured, factor * pack.resistance + Pack.leads, 0.12 * pack.resistance)
                XCTAssertEqual(measured > pack.weakResistance, factor > 1, "\(drone) \(type) \(factor)")
                XCTAssertEqual(measured > pack.badResistance, factor > 1.5)
            }
        }
        // Without a current sensor there is no answer.
        var g = gauge(.large, .liion)
        XCTAssertNil(start(&g, cells: 6, rest: 4.1, resistance: 0.09, current: 0, .liion))
    }

    /// A slow swing and a fast tremble count, leaning against gusts hardly does, and only a hover is judged.
    func testSwing() throws {
        // Rates of a swing by `degrees` to either side.
        func rate(_ degrees: Double, _ hertz: Double, _ t: Double) -> Double { radians(degrees) * 2 * .pi * hertz * cos(2 * .pi * hertz * t) }
        func fly(_ g: inout SwingGauge, _ seconds: Double, hovers: Bool = true, from t0: Double = 0, _ rates: (Double) -> (Double, Double)) {
            for i in 0..<Int(seconds * 25) {
                let t = t0 + Double(i) / 25, (roll, pitch) = rates(t)
                g.update(VehicleState(time: t, rollRate: roll, pitchRate: pitch), hovers: hovers)
            }
        }
        var g = SwingGauge()
        fly(&g, 9.9) { t in (0, rate(2, 3, t)) }
        XCTAssertNil(g.swing)
        fly(&g, 10, from: 9.92) { t in (0, rate(2, 3, t)) }
        assertClose(try XCTUnwrap(g.swing), 2 * 2 * .pi * 3, 1)
        fly(&g, 30, hovers: false, from: 30) { t in (rate(20, 1, t), 0) }
        assertClose(try XCTUnwrap(g.swing), 2 * 2 * .pi * 3, 1)
        // Gusts: four degrees in eight seconds.
        fly(&g, 60, from: 70) { t in (rate(4, 0.12, t), rate(3, 0.1, t)) }
        XCTAssertLessThan(try XCTUnwrap(g.swing), SwingGauge.most / 2)
        // Too soft, and trembling faster than the messages come.
        for (degrees, hertz) in [(3.0, 0.8), (0.3, 9), (0.2, 17)] {
            var g = SwingGauge()
            fly(&g, 20) { t in (rate(degrees, hertz, t), 0) }
            XCTAssertGreaterThan(try XCTUnwrap(g.swing), SwingGauge.most, "\(degrees) degrees at \(hertz) Hz")
        }
    }

    /// What the flight controller has to fly alone if the phone dies: the whole path without its loops, or straight to the return point.
    func testWayBack() throws {
        for drone in Drone.allCases {
            let set = ParameterSet(drone: drone, battery: .lipo)
            func setting(_ name: String) throws -> Double { try XCTUnwrap(set[name]) }
            let v = 0.7 * min(try setting("WP_SPD"), 2), touchdown = try setting("LAND_SPD_MS")
            /// Time for a level way of this length, with the climb at its beginning and the landing.
            func time(_ metres: Double, height: Double = 3) throws -> Double { try metres / v + height / setting("WP_SPD_DN") + 2 / touchdown + 3 }
            func fly(_ w: inout WayBack, _ points: [Vec3]) -> Double {
                for (a, b) in zip(points, points.dropFirst()) {
                    let n = max(Int((b - a).length / 0.15), 1)
                    for i in 0...n { w.passes(a + (b - a) * (Double(i) / Double(n))) }
                }
                return points.last.map(w.alongPath) ?? 0
            }
            func at(_ x: Double, _ y: Double, _ height: Double = 3) -> Vec3 { Vec3(x, y, -height) }
            // Straight out, and most of the way back beside the old line: only what is left counts.
            var w = WayBack(set)
            assertClose(fly(&w, [.zero, at(0, 0), at(100, 0)]), try time(100), 1)
            assertClose(fly(&w, [at(100, 0), at(20, 0.6)]), try time(20), 1)
            // A long way that never comes near itself counts in full.
            var turns: [Vec3] = [.zero, at(0, 0)]
            for i in 0..<10 { turns += [at(Double(i) * 5, i % 2 == 0 ? 0 : 40), at(Double(i) * 5, i % 2 == 0 ? 40 : 0)] }
            w = WayBack(set)
            assertClose(fly(&w, turns), try time(10 * 40 + 9 * 5), 10 / v)       // a point per metre cuts the corners a little
            // Round and round: only the part of the last round counts. Measured at the corners, so at most three sides.
            w = WayBack(set)
            var longest = fly(&w, [.zero, at(0, 0)])
            for i in 0..<20 {
                let corners = [at(0, 0), at(30, 0), at(30, 30), at(0, 30)]
                longest = max(longest, fly(&w, [corners[i % 4], corners[(i + 1) % 4]]))
            }
            assertClose(longest, try time(90), 2)
            // Over the old path but five metres higher: that is no loop.
            w = WayBack(set)
            assertClose(fly(&w, [.zero, at(0, 0), at(50, 0), at(50, 0, 8), at(0, 0, 8)]), try time(100) + 5 / setting("WP_SPD_DN"), 1)
            // With a return point near the person nothing of that matters.
            let slow = try setting("LAND_ALT_LOW_M"), straight = 0.7 * min(try setting("RTL_SPEED_MS"), 2), down = try setting("WP_SPD_DN")
            assertClose(w.straight(from: at(60, 0, 8), to: Vec3(30, 40, 0)), 50 / straight + 2 + (8 - slow) / down + slow / touchdown + 3, 0.1)
            // From low down it first climbs.
            assertClose(w.straight(from: at(0, 0, 2), to: .zero), try (setting("RTL_ALT_M") - 2) / setting("WP_SPD_UP") + 2
                + max(setting("RTL_ALT_M") - slow, 0) / down + min(setting("RTL_ALT_M"), slow) / touchdown + 3, 0.1)
        }
    }

    func testChargeAndTimeLeft() throws {
        var g = gauge(.large, .liion), t = Telemetry()
        XCTAssertNil(g.charge)
        // A half-empty pack: the flight controller, just switched on, believes that nothing has been used.
        (t.voltage, t.current, t.usedMAh) = (3.75 * 6, 0.5, 0)
        g.update(t, 1)
        assertClose(g.charge, 0.52)
        XCTAssertLessThan(try XCTUnwrap(g.charge), g.leastCharge, "the flight controller would refuse to start")
        t.voltage = 4.18 * 6
        g.update(t, 2)
        assertClose(g.charge, 1)
        // The model hovers until a fifth is left; the drone turns back with more.
        let still = (1 - g.lowMAh / g.capacity) / 0.8 * g.pack.hoverMinutes
        assertClose(g.minutesLeft?.still, still)
        assertClose(g.minutesLeft?.windy, still * g.pack.inWind)
        XCTAssertNil(g.secondsToLow)
        // In flight only the charge counts, not the sagging voltage.
        (t.armed, t.voltage, t.current) = (true, 3.6 * 6, 20)
        for i in 1...600 {
            t.usedMAh = Double(i) * 20 * 0.1 / 3.6
            g.update(t, 2 + Double(i) * 0.1)
        }
        let left = g.capacity - 333.3
        assertClose(g.charge, left / g.capacity, 0.001)
        assertClose(g.secondsToLow, (left - g.lowMAh) * 3.6 / 20, 3)
        assertClose(g.secondsToCritical, (left - g.criticalMAh) * 3.6 / 20, 3)
        XCTAssertFalse(g.voltageIsLow(62))
        // What counts is the voltage at rest: 20 A cost one or two volts. And a dip does not count.
        var now = 62.0
        let sag = 20 * g.pack.resistance, low = g.lowVoltage
        func fly(_ atRest: Double, _ seconds: Int) {
            t.voltage = atRest - sag
            for _ in 0..<seconds {
                now += 1
                g.update(t, now)
            }
        }
        fly(low + 0.6, 60)
        XCTAssertFalse(g.voltageIsLow(now))
        fly(low - 0.1, 4)
        XCTAssertFalse(g.voltageIsLow(now))
        fly(low - 0.1, 40)
        XCTAssertTrue(g.voltageIsLow(now))
        fly(low + 0.6, 20)
        XCTAssertFalse(g.voltageIsLow(now))
    }

    /// Flies a pack from full until `share` of it has been used. `volts`: of a cell at rest, by the share that is left.
    private func fly(_ drone: Drone, _ type: BatteryType, until share: Double, set: [String: Double] = [:], volts: (Double) -> Double) -> BatteryGauge {
        var g = BatteryGauge(ParameterSet(drone: drone, battery: type).with(set), drone, type), t = Telemetry(), now = 0.0, dice = Dice(7)
        let cells = drone == .small ? 4.0 : 6, amps = drone == .small ? 16.0 : 13
        (t.voltage, t.current, t.usedMAh) = (volts(1) * cells, 0.4, 0)
        g.update(t, now)
        t.armed = true
        while let used = t.usedMAh, used < share * g.capacity {
            now += 0.5
            let i = amps + 2 * dice.normal()
            (t.current, t.usedMAh) = (i, used + i * 0.5 / 3.6)
            t.voltage = volts(1 - used / g.capacity) * cells - i * g.pack.resistance
            g.update(t, now)
        }
        return g
    }

    /// A pack whose voltage falls as it should is limited by its charge, a weaker one by its voltage.
    func testVoltageMayComeFirst() throws {
        for drone in Drone.allCases {
            for type in drone.packs {
                for share in [0.3, 0.5, 0.7] {
                    let good = fly(drone, type, until: share) { BatteryGauge.cellVoltage(type, charge: $0) }
                    let byCharge = ((1 - share) * good.capacity - good.criticalMAh) * 3.6 / (drone == .small ? 16 : 13)
                    // Never later than the charge allows, and in the first half of a LiPo somewhat too early.
                    let ratio = try XCTUnwrap(good.secondsToCritical) / byCharge
                    XCTAssertLessThan(ratio, 1.08, "\(drone) \(type) \(share)")
                    XCTAssertGreaterThan(ratio, type == .lipo && share < 0.6 ? 0.65 : 0.92, "\(drone) \(type) \(share)")
                }
            }
        }
        // The cells of ArduPilot's simulator lose their voltage much earlier than a LiPo does.
        let cell: [(Double, Double)] = [(0.23, 3.462), (0.31, 3.543), (0.385, 3.636), (0.46, 3.715), (0.54, 3.783), (0.65, 3.854), (0.77, 3.943), (0.85, 4.039), (0.92, 4.085), (1, 4.173)]
        func volts(_ left: Double) -> Double {
            for (a, b) in zip(cell, cell.dropFirst()) where left <= b.0 { return a.1 + (b.1 - a.1) * (left - a.0) / (b.0 - a.0) }
            return 4.173
        }
        for share in [0.35, 0.45, 0.55] {
            let weak = fly(.small, .lipo, until: share, volts: volts)
            // 3.65 V, the critical level, stands for 40 % of this cell.
            let left = try XCTUnwrap(weak.secondsToCritical) * 16 / 3.6 / weak.capacity
            XCTAssertLessThan(share + left, 0.7, "\(share)")
            XCTAssertGreaterThan(share + left, 0.52, "\(share)")
        }
        // The flight controller goes home at 3.725 V, 47 % of this cell, although the counter allows a close flight to use it down to 36 %.
        for share in [0.35, 0.45] {
            let weak = fly(.small, .lipo, until: share, set: ["BATT_LOW_MAH": 650], volts: volts), left = try XCTUnwrap(weak.secondsToLow) * 16 / 3.6 / weak.capacity
            XCTAssertLessThan(share + left, 0.58, "\(share)")
            XCTAssertGreaterThan(share + left, 0.44, "\(share)")
        }
    }
}
