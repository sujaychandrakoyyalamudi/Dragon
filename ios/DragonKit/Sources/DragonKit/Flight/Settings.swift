import Foundation

/// What the owner chooses in the app. Stored as JSON.
public struct FlightSettings: Codable, Equatable, Sendable {
    public var drone = Drone.small
    public var battery = Drone.small.standardPack
    /// The owner walks on, and the drone follows away from where it started.
    public var walksOn = false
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
    public var personHeight = 1.75
    /// How far from the start and how high above it a flight may go, m; nil = close and low (`Room.usual`). On a walk the distance counts
    /// from the return point that follows the person.
    public var radius, ceiling: Double?
    /// Own, tighter limits, from the person; nil = the drone's.
    public var maxDistance, maxHeight: Double?
    /// How far the obstacle sensors of this drone really see, m: the shortest that its owner has measured by day and in dim light
    /// (docs/flight-test-plan.md, stage 1). nil = what the app assumes.
    public var scannerByDay, scannerInDimLight, depthByDay, depthInDimLight, ringByDay, ringInDimLight: Double?
    /// Whether each drone has the ring of small sensors, an option; nil = the owner has not said it yet.
    public var ringOnSmall, ringOnLarge: Bool?
    public var hasRing: Bool? {
        get { drone == .small ? ringOnSmall : ringOnLarge }
        set { if drone == .small { ringOnSmall = newValue } else { ringOnLarge = newValue } }
    }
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
        // The drone may have lost a pack since.
        if !s.drone.packs.contains(s.battery) { s.battery = s.drone.standardPack }
        return s
    }

    public init(_ drone: Drone) {
        (self.drone, battery) = (drone, drone.standardPack)
        leash = drone == .small ? 15 : 40
    }

    /// Another drone, with the pack and the distances that suit it.
    public mutating func change(to drone: Drone) {
        guard drone != self.drone else { return }
        let usual = FlightSettings(drone)
        (self.drone, battery, leash) = (drone, usual.battery, usual.leash)
    }

    /// What the flight controller has to be set to, before and after a flight.
    public func parameters(simulated: Bool = false) -> ParameterSet {
        ParameterSet(drone: drone, battery: battery, firstFlights: firstFlights, simulated: simulated)
    }

    /// What it holds during the flight instead. The settings for its own return belong together (P10), and so do its fence and the
    /// charge at which it starts for home (P15).
    public var flightValues: [String: Double] {
        let files = parameters(), widest = Room.widest(files), room = room(widest)
        var v = movesHome ? profile.parameters : [:]
        v["FENCE_RADIUS"] = room.radius + (files["FENCE_MARGIN"] ?? 0)
        // On a walk the ground may rise, so the highest limit stays.
        v["FENCE_ALT_MAX"] = movesHome ? files["FENCE_ALT_MAX"] : room.height + ReserveTable.belowFence
        // The place that is worst for the way home. On a walk the height counts from the person's feet.
        var worst = room
        switch profile {
        case .retrace: if firstFlights { worst.height = max(room.height, FirstFlights.ceiling) }
        case .open: worst.height = configuration(ObstacleFeed()).maxHeight + ReserveTable.belowFence
        // Not the ceiling of careful mode: the owner can release more in the air.
        case .land: worst = Room(radius: 0, height: configuration(ObstacleFeed()).maxHeight)
        }
        // For the widest room the files know better.
        let level = !firstFlights && worst == widest ? .infinity : worst.level(files, .of(drone, battery))
        v["BATT_LOW_MAH"] = min(level, files["BATT_LOW_MAH"] ?? level)
        return v
    }

    /// The flight controller's settings in the air.
    public var inFlight: ParameterSet { parameters().with(flightValues) }

    /// Where this flight may go. The first flights have their own small fence in the files.
    public var room: Room { room(Room.widest(parameters())) }

    private func room(_ widest: Room) -> Room {
        guard !firstFlights else { return widest }
        let usual = Room.usual(drone), least = Room.least(drone)
        return Room(radius: (radius ?? usual.radius).clamped(least.radius, widest.radius), height: (ceiling ?? usual.height).clamped(least.height, widest.height))
    }

    /// What counts on this flight. The first flights always go over an open, empty place: their gentle settings do not let the drone
    /// lean as quickly as careful mode needs it, to look over the whole height of its way.
    public var mode: ObstacleMode { firstFlights ? .open : obstacles }

    /// P10: what the flight controller does by itself when the phone fails, the battery is low or the drone reaches its fence. On a
    /// walk the start is far behind. A straight way back begins with a climb that nothing on the drone can see, so among obstacles it
    /// lands on the spot. Walks are nothing for the first flights.
    public var profile: ReturnProfile { !walksOn || firstFlights ? .retrace : mode == .careful ? .land : .open }
    /// The flight controller's return point, and its fence around it, follow the person.
    public var movesHome: Bool { profile != .retrace }
    public var speedLimit: SpeedLimit { firstFlights ? FirstFlights.speed : drone.speedLimit }

    /// What to reckon with for a sensor. Somebody who has measured only one of the two values gets no better one for the other.
    public func reach(_ source: ObstacleSource) -> Reach {
        let assumed = ObstacleFeed.assumed(source), most = ObstacleFeed.most(source), measured: (day: Double?, dim: Double?)
        switch source {
        case .scan: measured = (scannerByDay, scannerInDimLight)
        case .depth: measured = (depthByDay, depthInDimLight)
        case .ring: measured = (ringByDay, ringInDimLight)
        }
        return Reach(day: min(measured.day ?? min(assumed.day, measured.dim ?? assumed.day), most), dim: min(measured.dim ?? measured.day ?? assumed.dim, most))
    }

    /// Fastest air that may stream at the drone, m/s.
    func windRating(_ pack: Pack) -> (mean: Double, gust: Double) {
        let mean = min(pack.wind, max(maxWind ?? pack.wind, 2)), gust = pack.gust * mean / pack.wind
        return firstFlights ? (min(mean, FirstFlights.wind), min(gust, FirstFlights.gust)) : (mean, gust)
    }

    /// Limits for the core.
    public func configuration(_ feed: ObstacleFeed) -> CoreConfiguration {
        var c = CoreConfiguration(drone)
        c.personHeight = personHeight.clamped(1.2, 2.2)
        // What the flight controller will lean, in this session and with this pack.
        if let most = parameters()["ATC_ANGLE_MAX"] { c.maxLean = radians(most) }
        c.returnHeight = max(c.returnHeight, ShotRequest.aboveHeads)
        if let d = maxDistance { c.maxDistance = d.clamped(1.3 * c.closestStation, c.maxDistance) }
        if let h = maxHeight { c.maxHeight = h.clamped(max(c.returnHeight, c.minHeight + 1), c.maxHeight) }
        if movesHome {
            // The flight controller's distance fence moves with its home point, so the start is no centre any more.
            c.maxRadius = 5000
        } else if !firstFlights {
            let room = room
            (c.maxRadius, c.ceiling) = (room.radius, min(c.ceiling, room.height))
            c.maxHeight = min(c.maxHeight, c.ceiling)
        }
        if firstFlights {
            c.limitSpeed(FirstFlights.speed)
            (c.ceiling, c.maxRadius) = (FirstFlights.ceiling, FirstFlights.radius)
            c.maxHeight = min(c.maxHeight, FirstFlights.ceiling)
        }
        c.careful = mode == .careful
        c.senseRange = feed.reach(.ring, reach(.ring))
        c.depthRange = feed.reach(.depth, reach(.depth))
        c.scanRange = feed.reach(.scan, reach(.scan))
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
    /// Light on the scene, lux: 50,000 and more in the sun, 5,000 on a dull day, 100 at dusk. The brighter it is, the less far the
    /// laser sensors see.
    public var light = 50_000.0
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
    /// What is wrong with the sensors, in words.
    public var fault: String?
    /// The servo that tilts the phone draws too much, or did within the last two seconds: it is blocked, or its cable has a
    /// short circuit.
    public var cradleOverload = false
    /// How often that has happened since the board started.
    public var cradleOverloads = 0
    /// The board makes the flight controller refuse to arm because a sensor is dead.
    public var blocksArming = false

    public init(fault: String? = nil, cradleOverload: Bool = false, cradleOverloads: Int = 0, blocksArming: Bool = false) {
        (self.fault, self.cradleOverload) = (fault, cradleOverload)
        (self.cradleOverloads, self.blocksArming) = (cradleOverloads, blocksArming)
    }

    /// `hasRing`: what the owner has said about the ring of small sensors. A new board misses it on every drone that has none.
    public init(_ s: LinkStatus, hasRing: Bool? = nil) {
        let dead = s.deadSensors, ring = s.blamesRing || !dead.isEmpty
        (cradleOverload, cradleOverloads) = (s.servoRailFault || s.faultCode == 8, s.servoFaults)
        fault = s.faultCode == 8 || s.blamesRing ? nil : s.faultText
        if fault == nil, s.lidarFitted, !s.lidarOK { fault = "The scanning LiDAR is not working. Check its cable and that it turns." }
        if fault == nil, ring, hasRing != false {
            // The same numbers as the blinks of the board's red light.
            let numbers = dead.map { String($0 + 1) }.joined(separator: ", ")
            fault = hasRing == nil ? Self.question : dead.isEmpty ? s.faultText : "These ring sensors do not work: \(numbers). Check their cables."
        }
        blocksArming = s.proximityHeld
    }

    static let question = "The link board looks for the ring of small sensors and does not find all of it. Does this drone have one? Tell the app, under Drone, Link board."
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
