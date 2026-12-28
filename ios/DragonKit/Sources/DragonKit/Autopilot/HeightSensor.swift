/// Whether what the sensor that looks down says can be true. With mud or a leaf on it, it says "almost standing" high up in the air as well,
/// and the app would stop the motors there (P7). The guard script in the flight controller checks the same in its own way.
public struct HeightSensor: Equatable, Sendable {
    /// A reading less than this above standing on the legs has to fit the drone's own height, m, which may be off by `fits`, m.
    static let low = 0.3, fits = 1.0
    /// One that does not fit may also be the top of something that the drone flies over. That one is gone after so long, s.
    static let patience = 1.0

    /// Height of the ground by the last reading that was beyond doubt, m above the flight controller's origin.
    private var ground: Double?
    private var doubtedSince: Double?
    /// What it says cannot be true.
    public private(set) var isBlocked = false

    public init() {}

    /// Height above the ground; nil = the sensor is blocked. `distance`: what it measures, straight down; `height`: of the drone above the
    /// flight controller's origin; `standing`: what it measures when the drone stands on its legs. All in m.
    public mutating func reading(_ distance: Double, height: Double, standing: Double, armed: Bool, _ now: Double) -> Double? {
        isBlocked = false
        if !armed || distance > standing + Self.low { (ground, doubtedSince) = (height - distance, nil) }
        guard let ground else { return nil }        // the app has started in mid-air, or on a drone whose motors run
        guard abs(height - distance - ground) > Self.fits else {
            doubtedSince = nil
            return distance
        }
        let since = doubtedSince ?? now
        doubtedSince = since
        isBlocked = now - since >= Self.patience
        return isBlocked ? nil : distance
    }
}
