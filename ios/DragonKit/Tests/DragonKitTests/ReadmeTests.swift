import XCTest
@testable import DragonKit

/// ios/README.md tells the owner what each battery pack can do. Those are the app's own numbers. When the tables have changed,
/// this writes the new ones into it: WRITE_README=1 swift test --filter ReadmeTests
final class ReadmeTests: XCTestCase {
    private static let begin = "<!-- packs: written by WRITE_README=1 swift test --filter ReadmeTests -->\n", end = "<!-- end of packs -->"

    func testPackTable() throws {
        let file = repository.appendingPathComponent("ios/README.md")
        var text = try String(contentsOf: file, encoding: .utf8)
        let from = try XCTUnwrap(text.range(of: Self.begin)).upperBound, to = try XCTUnwrap(text.range(of: Self.end)).lowerBound
        let table = Self.table
        guard ProcessInfo.processInfo.environment["WRITE_README"] != nil else { return XCTAssertEqual(String(text[from..<to]), table) }
        text.replaceSubrange(from..<to, with: table)
        try text.write(to: file, atomically: true, encoding: .utf8)
    }

    private static var table: String {
        var rows = [["", "Wind, mean / gusts", "Minutes in the air, close and low", "... with the most room", "New path before it turns back", "Hovering takes", "Too much"],
                    Array(repeating: "---", count: 7)]
        for drone in Drone.allCases {
            for battery in drone.packs {
                let pack = Pack.of(drone, battery)
                func minutes(_ wide: Bool) -> String {
                    let full = BatteryGauge(settings(pack, wide).inFlight, drone, battery).fullMinutes
                    return String(format: "%.1f (%.1f)", full.still, full.windy)
                }
                func path(_ windy: Bool) -> String { "\(Int(longestPath(pack, windy) / 5) * 5) m" }
                rows.append(["\(drone.name), \(pack.name)", "\(Int(pack.wind)) / \(Int(pack.gust)) m/s", minutes(false), minutes(true),
                             "\(path(false)) (\(path(true)))", String(format: "%.1f A", pack.hover.amps), String(format: "%g A", pack.hover.most)])
            }
        }
        return rows.map { "| \($0.joined(separator: " | ")) |\n" }.joined()
    }

    private static func settings(_ pack: Pack, _ wide: Bool) -> FlightSettings {
        var s = FlightSettings(pack.drone)
        (s.battery, s.firstFlights) = (pack.type, false)
        if wide { s.useAllRoom() }
        return s
    }

    /// Follows somebody who walks at 1.4 m/s over ever new ground, in a square spiral, until the app would turn back because the flight
    /// controller could not fly the whole way back alone any more.
    private static func longestPath(_ pack: Pack, _ windy: Bool) -> Double {
        let set = settings(pack, false).inFlight, cells = pack.drone == .small ? 4.0 : 6
        var gauge = BatteryGauge(set, pack.drone, pack.type), t = Telemetry(), way = WayBack(set)
        let amps = 0.8 * gauge.capacity * 3.6 / (pack.hoverMinutes * (windy ? pack.inWind : 1) * 60)
        func rest(_ used: Double) -> Double { BatteryGauge.cellVoltage(pack.type, charge: 1 - used / gauge.capacity) * cells }
        (t.voltage, t.current, t.usedMAh) = (rest(0), 0.4, 0)
        gauge.update(t, 0)
        t.armed = true
        let side = pack.drone == .small ? 8.0 : 20
        var now = 0.0, used = 0.0, path = 0.0, place = Vec3(0, 0, pack.drone == .small ? -2.5 : -5), heading = 0.0, left = side, legs = 0, since: Double?
        way.passes(place)
        while now < 3000 {
            (now, used) = (now + 0.1, used + amps * 0.1 / 3.6)
            (t.voltage, t.current, t.usedMAh) = (rest(used) - amps * pack.resistance, amps, used)
            gauge.update(t, now)
            // The take-off and the check of the pack come first.
            if now > 15 {
                (place, path, left) = (place + Vec3(cos(heading), sin(heading), 0) * 0.14, path + 0.14, left - 0.14)
                if left <= 0 {
                    legs += 1
                    (heading, left) = (heading + .pi / 2, side * Double(legs / 2 + 1))
                }
                way.passes(place)
            }
            guard let critical = gauge.secondsToCritical, critical - Rules.aloneReserve < way.alongPath(from: place) else {
                since = nil
                continue
            }
            since = since ?? now
            if now - (since ?? now) > Rules.aloneSure { return path }
        }
        return .infinity
    }
}
