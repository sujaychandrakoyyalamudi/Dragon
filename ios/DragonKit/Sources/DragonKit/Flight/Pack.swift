import Foundation

/// Everything that depends on which drone flies with which battery pack. Change numbers here, not in the code that uses them.
public struct Pack: Equatable, Sendable {
    /// For labels.
    public let name: String
    /// All-up with the heaviest iPhone Pro, kg.
    public let mass: Double
    /// Highest airspeed: over about ten seconds, and in a single gust, m/s. Flying against the wind counts as wind.
    public let wind, gust: Double
    /// Full warm pack, from take-off until a quarter is left, minutes: in still air and in the strongest wind allowed. How much of
    /// that is there for filming depends on the settings: `BatteryGauge.fullMinutes`.
    let threeQuarters, threeQuartersInWind: Double
    /// Resistance of a warm, healthy pack, ohm.
    public let resistance: Double
    /// Current on the flight controller's own way home against the strongest wind allowed, A.
    let homeward: Double
    /// Lean that holds against an airspeed of 0, 1, 2, ... m/s with the phone's face to the wind, degrees.
    let lean: [Double]

    /// Lead and plug between pack and flight controller, and what a voltage "at rest" may be wrong by, ohm.
    static let leads = 0.005
    /// Times the nominal resistance: warn and halve the wind rating, and land at once.
    static let weak = 1.25, bad = 1.5

    public var weakResistance: Double { Self.weak * resistance + Self.leads }
    public var badResistance: Double { Self.bad * resistance + Self.leads }

    /// Masses, ratings and times: sizing/README.md. All calculated, nothing is measured yet.
    public static func of(_ drone: Drone, _ type: BatteryType) -> Pack {
        switch (drone, type) {
        case (.small, .liion):
            return Pack(name: "Li-ion 3000 mAh (longer flights)", mass: 0.742, wind: 7, gust: 10, threeQuarters: 8, threeQuartersInWind: 7.9,
                        resistance: 0.065, homeward: ReserveTable.sLiion, lean: LeanTable.sLiion)
        case (.small, .lipo):
            return Pack(name: "LiPo 1800 mAh (more wind, cold, altitude)", mass: 0.739, wind: 8, gust: 12, threeQuarters: 4.5, threeQuartersInWind: 4.4,
                        resistance: 0.016, homeward: ReserveTable.sLipo, lean: LeanTable.sLipo)
        case (.large, .liion):
            return Pack(name: "Li-ion 4500 mAh (longer flights)", mass: 1.350, wind: 11, gust: 15, threeQuarters: 15, threeQuartersInWind: 13.1,
                        resistance: 0.090, homeward: ReserveTable.lLiion, lean: LeanTable.lLiion)
        case (.large, .lipo):
            return Pack(name: "LiPo 2200 mAh (more wind, cold, altitude)", mass: 1.266, wind: 15, gust: 20, threeQuarters: 8, threeQuartersInWind: 4.4,
                        resistance: 0.030, homeward: ReserveTable.lLipo, lean: LeanTable.lLipo)
        }
    }

    /// Lean (radians) that holds against an airspeed, m/s.
    public func lean(airspeed v: Double) -> Double {
        let i = min(Int(max(v, 0)), lean.count - 2)
        return radians(lean[i] + (lean[i + 1] - lean[i]) * (min(max(v, 0), Double(lean.count - 1)) - Double(i)))
    }

    /// Airspeed that needs this lean (radians), m/s. Beyond the table: its last value.
    func airspeed(lean angle: Double) -> Double {
        let a = degrees(angle)
        guard let i = lean.firstIndex(where: { $0 >= a }), i > 0 else { return a <= 0 ? 0 : Double(lean.count - 1) }
        return Double(i - 1) + (a - lean[i - 1]) / (lean[i] - lean[i - 1])
    }

    /// Li-ion cells lose most of their power in the cold.
    static let coldAdvice = "Li-ion: the pack must be 15 °C or warmer, so carry it in an inside pocket. Below 10 °C use the LiPo pack."

    /// Above this density altitude Dragon-S should fly its LiPo pack, m.
    static let thinAir = 2000.0

    /// Air temperature from which on the density altitude is above the limit, °C; the standard atmosphere loses 6.5 °C per
    /// kilometre, and every degree above it is worth about 36 m.
    static func thinAirTemperature(altitude: Double) -> Double { 15 - 0.0065 * altitude + (thinAir - altitude) / 36 }
}
