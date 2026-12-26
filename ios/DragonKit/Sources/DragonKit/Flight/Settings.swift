import Foundation

/// What the owner chooses in the app. Stored as JSON.
public struct FlightSettings: Codable, Equatable, Sendable {
    public var drone = Drone.small
    public var battery = BatteryType.liion
    public var profile = ReturnProfile.retrace
    public var obstacles = ObstacleMode.careful
    /// The shot that starts after take-off.
    public var firstShot = ShotRequest(.follow)

    /// Farther away than this the drone needs the voice link; without it, it comes back. Metres.
    public var leash = 25.0
    /// Seconds without the voice link before that happens.
    public var voicePatience = 10.0
    public var landAfterReturn = true
    /// Countdown after "Start" is pressed: time to walk into the picture.
    public var startDelay = 10.0
    public var personHeight = 1.75
    /// Own, tighter limits; nil = the drone's.
    public var maxDistance, maxHeight: Double?

    public var gestures = true
    /// AirPods stem: one press = stop, two = come back.
    public var stemPresses = false
    public var freeSpeech = false
    /// Numbers without a unit are feet, and distances are spoken in feet.
    public var feet = false

    public init() {}

    public init(_ drone: Drone) {
        self.drone = drone
        leash = drone == .small ? 15 : 40
    }

    /// Limits for the core.
    public func configuration(_ feed: ObstacleFeed) -> CoreConfiguration {
        var c = CoreConfiguration(drone)
        c.personHeight = personHeight.clamped(1.2, 2.2)
        if let d = maxDistance { c.maxDistance = d.clamped(1.3 * c.closestStation, c.maxDistance) }
        if let h = maxHeight { c.maxHeight = h.clamped(max(c.returnHeight, c.minHeight + 1), c.maxHeight) }
        // The flight controller's distance fence moves with its home point, so the start is no centre any more.
        if profile == .open { c.maxRadius = 5000 }
        c.senseRange = obstacles == .careful ? max(feed.reach(.ring), 1) : 0
        c.depthRange = feed.reach(.depth)
        return c
    }
}

/// State of the phone that carries the app.
public struct PhoneStatus: Equatable, Sendable {
    public enum Heat: Int, Comparable, Sendable {
        case normal, warm, hot, critical
        public static func < (a: Heat, b: Heat) -> Bool { a.rawValue < b.rawValue }
    }

    /// 0...1
    public var battery = 1.0
    public var freeBytes: Int64 = 100_000_000_000
    public var heat = Heat.normal
    /// Nil while the phone does not hang in landscape.
    public var mounting: Mounting? = .upright
    public var cameraRunning = true
    public var hasDepth = false
    /// Shaking of the phone, m/s² (effective value above 10 Hz); nil = not measured.
    public var vibration: Double?
    /// AirPods or another headset with a microphone are connected.
    public var voiceLink = true

    public init() {}
}

/// State of the obstacle sensors on the link board.
public struct SensorHealth: Equatable, Sendable {
    public var fitted = 0
    /// What is wrong, in words.
    public var fault: String?
    /// The board makes the flight controller refuse to arm because a sensor is dead.
    public var blocksArming = false

    public init(fitted: Int = 0, fault: String? = nil, blocksArming: Bool = false) {
        (self.fitted, self.fault, self.blocksArming) = (fitted, fault, blocksArming)
    }

    public init(_ s: LinkStatus) {
        fitted = s.sensorsFitted.nonzeroBitCount
        let dead = s.deadSensors
        fault = s.faultText ?? (dead.isEmpty ? nil : "Obstacle sensor \(dead.map(String.init).joined(separator: ", ")) is not working.")
        if fault == nil, s.lidarFitted, !s.lidarOK { fault = "The scanning LiDAR is not working. Check its cable and that it turns." }
        blocksArming = s.proximityHeld
    }
}
