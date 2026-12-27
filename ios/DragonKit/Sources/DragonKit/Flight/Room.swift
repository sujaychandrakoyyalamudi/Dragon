import Foundation

/// How far from the start and how high above it a flight may go, m.
///
/// Rule P15 of ardupilot/README.md: the flight controller's fence follows from it, and so does the charge at which the flight
/// controller flies home by itself. Close and low the way home is short, and more of the battery is left for filming.
public struct Room: Equatable, Sendable {
    public var radius, height: Double

    public init(radius: Double, height: Double) { (self.radius, self.height) = (radius, height) }

    /// Close and low: what the app starts with.
    public static func usual(_ drone: Drone) -> Room {
        let r = drone == .small ? ReserveTable.small : ReserveTable.large
        return Room(radius: r.radius, height: r.height)
    }

    /// Less makes no sense: it has to get away from the person, and above them.
    public static func least(_ drone: Drone) -> Room { drone == .small ? Room(radius: 15, height: 8) : Room(radius: 30, height: 15) }

    /// As far and as high as the flight controller's files allow.
    public static func widest(_ files: ParameterSet) -> Room {
        Room(radius: (files["FENCE_RADIUS"] ?? 0) - (files["FENCE_MARGIN"] ?? 0), height: (files["FENCE_ALT_MAX"] ?? 0) - ReserveTable.belowFence)
    }

    /// Seconds from the farthest corner back along a winding path and down, until the motors stop.
    func secondsHome(_ files: ParameterSet) -> Double {
        let slow = files["LAND_ALT_LOW_M"] ?? 10, down = files["WP_SPD_DN"] ?? 1
        return radius * ReserveTable.secondsPerMetre + max(height - slow, 0) / down + min(height, slow) / ReserveTable.landSpeed + ReserveTable.fixed
    }

    /// BATT_LOW_MAH: what the pack has to hold when the flight controller starts for home, mAh.
    func level(_ files: ParameterSet, _ pack: Pack) -> Double {
        let critical = files["BATT_CRT_MAH"] ?? 0, least = ReserveTable.floor * (files["BATT_CAPACITY"] ?? 0)
        return 50 * (max(critical + pack.homeward * secondsHome(files) / 3.6, least) / 50 - 1e-9).rounded(.up)
    }
}
