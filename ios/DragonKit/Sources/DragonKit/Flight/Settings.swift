import Foundation

/// What the owner chooses in the app. Stored as JSON.
public struct FlightSettings: Codable, Equatable, Sendable {
    public var drone = Drone.small
    public var battery = BatteryType.liion
    public var profile = ReturnProfile.retrace
    public var obstacles = ObstacleMode.careful
    /// Gentle limits for the first flights of a new drone: slow, low, and never far away. On until the owner switches it off.
    public var firstFlights = true
    /// Allows "play dead". The app switches it off again after every flight.
    public var testFlights = false
    /// The owner wants to start although there are too few satellites. The drone then holds its place with the camera that
    /// looks down, and stays low.
    public var withoutSatellites = false
    /// Start the video with the take-off.
    public var filmsAtOnce = true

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
    /// How far the obstacle sensors of this drone really see, measured in sunshine (docs/flight-test-plan.md), m; nil = what
    /// the app assumes.
    public var ringReach, scannerReach: Double?
    /// Strongest wind in which this drone has proved to hold its place, m/s; nil = the calculated rating. Only a lower one counts.
    public var maxWind: Double?

    public var gestures = true
    /// AirPods stem: one press = stop, two = come back.
    public var stemPresses = false
    public var freeSpeech = false
    /// Numbers without a unit are feet, and distances are spoken in feet.
    public var feet = false

    public init() {}

    /// What an earlier version of the app has stored lacks the settings that are new since then: those get their usual values.
    /// Test flights always start switched off, also after the app was closed in the middle of one.
    public static func stored(_ data: Data) -> FlightSettings? {
        guard var all = (try? JSONEncoder().encode(FlightSettings())).flatMap({ try? JSONSerialization.jsonObject(with: $0) }) as? [String: Any],
              let old = (try? JSONSerialization.jsonObject(with: data)) as? [String: Any] else { return nil }
        all.merge(old) { $1 }
        guard let whole = try? JSONSerialization.data(withJSONObject: all), var s = try? JSONDecoder().decode(FlightSettings.self, from: whole) else { return nil }
        s.testFlights = false
        return s
    }

    public init(_ drone: Drone) {
        self.drone = drone
        leash = drone == .small ? 15 : 40
    }

    /// What the flight controller has to be set to.
    public func parameters(simulated: Bool = false) -> ParameterSet {
        ParameterSet(drone: drone, battery: battery, firstFlights: firstFlights, simulated: simulated)
    }

    /// A moving return point is nothing for the first flights.
    public var movesHome: Bool { profile == .open && !firstFlights }
    public var speedLimit: SpeedLimit { firstFlights ? FirstFlights.speed : drone.speedLimit }

    /// The ring does not reach far enough for the size of Dragon-L.
    var needsScanner: Bool { drone == .large && obstacles == .careful }

    /// Fastest air that may stream at the drone, m/s.
    func windRating(_ pack: Pack) -> (mean: Double, gust: Double) {
        let mean = min(pack.wind, max(maxWind ?? pack.wind, 2)), gust = pack.gust * mean / pack.wind
        return firstFlights ? (min(mean, FirstFlights.wind), min(gust, FirstFlights.gust)) : (mean, gust)
    }

    /// Limits for the core.
    public func configuration(_ feed: ObstacleFeed) -> CoreConfiguration {
        var c = CoreConfiguration(drone)
        c.personHeight = personHeight.clamped(1.2, 2.2)
        if let d = maxDistance { c.maxDistance = d.clamped(1.3 * c.closestStation, c.maxDistance) }
        if let h = maxHeight { c.maxHeight = h.clamped(max(c.returnHeight, c.minHeight + 1), c.maxHeight) }
        // The flight controller's distance fence moves with its home point, so the start is no centre any more.
        if movesHome { c.maxRadius = 5000 }
        if firstFlights {
            c.limitSpeed(FirstFlights.speed)
            (c.ceiling, c.maxRadius, c.maxLean) = (FirstFlights.ceiling, FirstFlights.radius, FirstFlights.lean)
            c.maxHeight = min(c.maxHeight, FirstFlights.ceiling)
        }
        c.senseRange = obstacles == .careful ? ringReach?.clamped(1, 4) ?? max(feed.reach(.ring), 1) : 0
        c.depthRange = feed.reach(.depth)
        let scan = feed.reach(.scan)
        c.scanRange = scan > 0 ? scannerReach?.clamped(2, 12) ?? scan : 0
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
    /// The scene is dim (overcast, shade, dusk): laser sensors reach farther than in the sun.
    public var isDim = false
    /// Shaking of the phone, m/s² (effective value above 10 Hz); nil = not measured.
    public var vibration: Double?
    /// AirPods or another headset with a microphone are connected.
    public var voiceLink = true
    /// Where the phone is, and how high above sea level: only for a start without satellites.
    public var place: GeoPoint?
    public var altitude = 0.0

    public init(battery: Double = 1, freeBytes: Int64 = 100_000_000_000, heat: Heat = .normal, vibration: Double? = nil, voiceLink: Bool = true) {
        (self.battery, self.freeBytes, self.heat, self.vibration, self.voiceLink) = (battery, freeBytes, heat, vibration, voiceLink)
    }
}

/// State of the obstacle sensors and of the cradle's supply, as the link board reports it.
public struct SensorHealth: Equatable, Sendable {
    public var fitted = 0
    /// What is wrong with the sensors, in words.
    public var fault: String?
    /// The servo that tilts the phone draws too much, or did within the last two seconds: it is blocked, or its cable has a
    /// short circuit.
    public var cradleOverload = false
    /// How often that has happened since the board started.
    public var cradleOverloads = 0
    /// The board makes the flight controller refuse to arm because a sensor is dead.
    public var blocksArming = false

    public init(fitted: Int = 0, fault: String? = nil, cradleOverload: Bool = false, cradleOverloads: Int = 0, blocksArming: Bool = false) {
        (self.fitted, self.fault, self.cradleOverload) = (fitted, fault, cradleOverload)
        (self.cradleOverloads, self.blocksArming) = (cradleOverloads, blocksArming)
    }

    public init(_ s: LinkStatus) {
        fitted = s.sensorsFitted.nonzeroBitCount
        let dead = s.deadSensors
        (cradleOverload, cradleOverloads) = (s.servoRailFault || s.faultCode == 8, s.servoFaults)
        fault = s.faultCode == 8 ? nil : s.faultText
        // The same numbers as the blinks of the board's red light.
        if fault == nil, !dead.isEmpty { fault = "Obstacle sensor \(dead.map { String($0 + 1) }.joined(separator: ", ")) is not working." }
        if fault == nil, s.lidarFitted, !s.lidarOK { fault = "The scanning LiDAR is not working. Check its cable and that it turns." }
        blocksArming = s.proximityHeld
    }
}

/// Nods the phone before the flight and looks at its own motion sensors: the servo is connected, turns the right way, is
/// adjusted, and nothing is in its way.
struct CradleCheck {
    enum Result { case running, works, fails }

    static let angles = [radians(5), radians(22)], tolerance = radians(6), hold = 0.5, patience = 6.0
    private(set) var result = Result.running
    private var step = 0
    private var good: Double?, began: Double?

    /// Where the camera should look now, above the horizon.
    var angle: Double { Self.angles[min(step, Self.angles.count - 1)] }

    mutating func update(_ elevation: Double, _ now: Double) {
        guard result != .works else { return }
        let start = began ?? now
        began = start
        good = abs(elevation - angle) < Self.tolerance ? good ?? now : nil
        if let g = good, now - g >= Self.hold {
            (good, began) = (nil, now)
            step += 1
            if step == Self.angles.count { result = .works }
        } else if now - start > Self.patience {     // and once more from the start
            (result, step, good, began) = (.fails, 0, nil, nil)
        }
    }
}
