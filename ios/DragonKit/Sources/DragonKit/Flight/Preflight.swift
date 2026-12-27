import Foundation

/// One line of the checklist before take-off.
public struct Gate: Equatable, Identifiable, Sendable {
    public enum Kind: String, CaseIterable, Codable, Sendable {
        case flightController, guardScript, settings, position, gps, home, battery, pack, wind, sensors, overhead
        case camera, phoneBattery, phoneStorage, phoneHeat, remoteID, person, voice

        public var title: String {
            switch self {
            case .flightController: return "Flight controller"
            case .guardScript: return "Guard script"
            case .settings: return "Settings of the flight controller"
            case .position: return "Position"
            case .gps: return "Satellites"
            case .home: return "Take-off point"
            case .battery: return "Drone battery"
            case .pack: return "Warm pack, thin air"
            case .wind: return "Wind"
            case .sensors: return "Obstacle sensors"
            case .overhead: return "Free space above"
            case .camera: return "Phone in its cradle"
            case .phoneBattery: return "Phone battery"
            case .phoneStorage: return "Phone storage"
            case .phoneHeat: return "Phone temperature"
            case .remoteID: return "Remote ID"
            case .person: return "Person to film"
            case .voice: return "AirPods"
            }
        }
    }

    public enum State: Sendable {
        case good
        /// Will probably be good in a moment without anybody doing anything.
        case waiting
        /// Somebody has to do something.
        case blocked
        /// Does not keep the drone on the ground.
        case hint
    }

    public var id: Kind
    public var state: State
    /// A sentence for the screen and for the voice.
    public var text: String

    public init(_ id: Kind, _ state: State, _ text: String) { (self.id, self.state, self.text) = (id, state, text) }

    public var stopsFlight: Bool { state == .waiting || state == .blocked }
}

/// Everything that has to be right before the motors may start.
public struct Preflight {
    var settings: FlightSettings
    var telemetry: Telemetry
    /// Nothing has been heard from the flight controller for a while.
    var silent = false
    var gauge: BatteryGauge
    /// Share of the battery that the planned flight needs, with its reserve.
    var needed: Double
    var parameters: ParameterGuard.Result?
    var guardAlive: Bool
    /// What the link board thinks it is mounted on; nil = it does not know.
    var boardDrone: Drone?
    var sensors: SensorHealth?
    var ringAlive: Bool
    /// nil = this drone has no scanning LiDAR.
    var scannerAlive: Bool?
    /// Highest speed in careful mode, m/s.
    var carefulSpeed: Double?
    var overhead: ObstacleFeed.Overhead
    var phone: PhoneStatus
    var remoteIDConfirmed: Bool
    var cradle: CradleCheck.Result
    var person: PersonCheck

    /// Where the person to film is.
    enum PersonCheck: Equatable {
        case nobody, notSeen
        /// The first hop films nobody.
        case notNeeded
        case tooClose(Double, needed: Double)
        case tooFar(Double, most: Double)
        case good(Double)
    }

    static let minimumSatellites = 8, worstHDOP = 1.8
    static let phoneCharge = 0.3, phoneBytes: Int64 = 4_000_000_000

    func gates() -> [Gate] {
        [flightController, guardGate, parameterGate, position, gps, home, battery, pack, wind, sensorGate, overheadGate, camera, phoneBattery, storage, heat,
         remoteID, personGate, voice]
    }

    private var flightController: Gate {
        if silent { return Gate(.flightController, .waiting, "The flight controller is silent. Is the drone's battery plugged in?") }
        if telemetry.armed { return Gate(.flightController, .blocked, "The motors are armed already.") }
        if telemetry.prearmOK { return Gate(.flightController, .good, "Ready.") }
        if sensors?.blocksArming == true, let fault = sensors?.fault {
            return Gate(.flightController, .blocked, "The drone refuses to start while a sensor is dead. \(fault)")
        }
        let reasons = telemetry.armingProblems.map(Self.plain)
        guard let first = reasons.first else { return Gate(.flightController, .waiting, "It is still checking itself.") }
        return Gate(.flightController, first.waits ? .waiting : .blocked, first.text)
    }

    /// ArduPilot's arming messages in plain words, first match counts. `waits`: usually goes away by itself.
    static func plain(_ message: String) -> (text: String, waits: Bool) {
        let table: [(find: [String], text: String, waits: Bool)] = [
            (["scripting"], "The guard script is missing or has been changed. Copy dragon_guard.lua to the memory card of the flight controller again.", false),
            (["requires reboot", "crashdump", "internal error", "loop slow"],
             "The flight controller wants a restart. Unplug the battery and plug it in again.", false),
            (["proximity "], "Something is too close to the drone. Give it free space all round.", true),
            (["prx", "object avoidance"], "The obstacle sensors do not report.", false),
            (["compass", "mag field"], "The compass is disturbed or not calibrated. Move away from metal and cars.", false),
            (["accel calibration"], "The accelerometers need their calibration.", false),
            (["gyros", "accels", "temperature", "heater"], "Its motion sensors are still settling. Leave it still.", true),
            (["gps", "hdop"], "It has no good satellite position yet. Give it a clear view of the sky.", true),
            (["estimate", "position", "home", "ekf", "ahrs", "disparity", "variance"],
             "It does not know its position yet. Leave it still under the open sky.", true),
            (["battery"], "The drone's battery is too empty, or its reading is wrong.", false),
            (["rangefinder", "rngfnd", "rfnd"], "The height sensor under the drone does not report.", false),
            (["gcs"], "The connection to the phone was interrupted. Waiting for it to settle.", true),
            (["fence", "breaching"], "It is outside its fence, or the fence is not ready yet.", true),
            (["leaning"], "The drone does not stand level.", false),
            (["logging", "sd card", "failed to open"], "The flight controller cannot write its log. Check its memory card.", false),
            (["throttle", "rc ", "rc not", "radio", "neutral", "motor", "servo", "safety switch", "bad parameter", "check "],
             "Its settings are not right. Run “Set up flight controller” again.", false),
        ]
        let lower = message.lowercased()
        if let hit = table.first(where: { $0.find.contains { lower.contains($0) } }) { return (hit.text, hit.waits) }
        return ("The flight controller says: \(message)", false)
    }

    /// P13. It stops the motors after a landing in wind and changes to the camera that looks down when the satellites are lost.
    private var guardGate: Gate {
        guardAlive ? Gate(.guardScript, .good, "It runs inside the flight controller.")
            : Gate(.guardScript, .blocked, "It does not report. The file dragon_guard.lua has to be on the flight controller's memory card, in the folder APM/scripts.")
    }

    private var parameterGate: Gate {
        switch parameters {
        case nil: return Gate(.settings, .waiting, "Reading them back.")
        case .ok: return Gate(.settings, .good, "All safety settings are as they should be.")
        case let .unreadable(n): return Gate(.settings, .waiting, "\(n) settings could not be read. Trying again.")
        case let .wrong(list):
            let names = list.prefix(3).map(\.name).joined(separator: ", ")
            return Gate(.settings, .blocked, "\(list.count) safety settings are wrong (\(names)\(list.count > 3 ? ", …" : "")). Run “Set up flight controller”.")
        }
    }

    private var position: Gate {
        switch telemetry.state == nil ? .none : telemetry.positionSource {
        case .satellites: return Gate(.position, .good, "The drone knows where it is.")
        case .opticalFlow where settings.withoutSatellites: return Gate(.position, .good, "The drone holds its place by watching the ground.")
        case .opticalFlow: return Gate(.position, .waiting, "The drone does not use the satellites yet.")
        case .none: return Gate(.position, .waiting, "The drone does not know its position yet. Leave it still under the open sky.")
        }
    }

    /// P8. Outdoors never without them: high above the ground the drone would drift away with the wind.
    private var gps: Gate {
        let n = telemetry.satellites, spread = telemetry.hdop ?? 99
        if telemetry.gpsFix >= 3, n >= Self.minimumSatellites, spread <= Self.worstHDOP { return Gate(.gps, .good, "\(n) satellites.") }
        if settings.withoutSatellites {
            return Gate(.gps, .hint, "Too few satellites. As you chose, the drone flies without them: it stays low, and it needs light and a ground with a pattern.")
        }
        return Gate(.gps, .waiting, telemetry.gpsFix < 3 ? "No satellite position yet." : "\(n) satellites, not accurate enough yet.")
    }

    private var home: Gate {
        telemetry.home != nil ? Gate(.home, .good, "Set.") : Gate(.home, .waiting, "Not known yet.")
    }

    private var battery: Gate {
        guard let charge = gauge.charge else { return Gate(.battery, .waiting, "Not measured yet.") }
        let percent = Int((charge * 100).rounded(.down))
        guard charge >= needed else {
            let needs = "Only \(percent) percent; this flight needs \(Int((needed * 100).rounded(.up)))."
            return Gate(.battery, .blocked, needed > gauge.leastCharge ? needs : "\(needs) Every flight starts with a full pack, because the flight controller counts from there.")
        }
        let time = gauge.filmingMinutes ?? (0, 0), windy = time.windy.rounded() < time.still.rounded()
        return Gate(.battery, .good, String(format: "%d percent: about %.0f minutes of filming", percent, time.still)
            + (windy ? String(format: " in still air, %.0f in strong wind.", time.windy) : "."))
    }

    /// Cold and thin air: only a reminder, the flight measures the pack by itself.
    private var pack: Gate {
        guard settings.battery == .liion else { return Gate(.pack, .good, "The LiPo pack copes with cold and altitude.") }
        var text = Pack.coldAdvice
        if settings.drone == .small, let altitude = telemetry.altitude, altitude > 1000 {
            let limit = Pack.thinAirTemperature(altitude: altitude)
            text += limit < 5 ? String(format: " At %.0f metres the air is thin: use the LiPo pack.", altitude)
                : String(format: " At %.0f metres, use the LiPo pack when it is warmer than %.0f °C: warm air is thin.", altitude, limit)
        }
        return Gate(.pack, .hint, text)
    }

    private var wind: Gate {
        let rating = settings.windRating(gauge.pack)
        let limit = String(format: "The drone comes back when the air streams at it with more than %.0f metres per second, or %.0f in a gust.", rating.mean, rating.gust)
        return Gate(.wind, .hint, settings.firstFlights ? "First flights: only in less than 4 metres per second, a breeze that just moves the leaves. \(limit)" : limit)
    }

    /// P13: no start without them, in the open field either. The flight controller would refuse it, too.
    private var sensorGate: Gate {
        if let boardDrone, boardDrone != settings.drone {
            return Gate(.sensors, .blocked, "This is \(boardDrone.name), says its link board, but the app is set to \(settings.drone.name). Choose the right drone in the settings.")
        }
        if let fault = sensors?.fault { return Gate(.sensors, .blocked, fault) }
        guard let sensors, sensors.fitted > 0 else { return Gate(.sensors, .blocked, "No obstacle sensors. The drone does not start without them.") }
        guard ringAlive else { return Gate(.sensors, .waiting, "The sensors do not report yet.") }
        guard settings.obstacles == .careful else {
            return Gate(.sensors, .hint, "Open field: you say that nothing is in the way. The drone does not slow down for what it cannot see.")
        }
        if scannerAlive == nil, settings.needsScanner {
            return Gate(.sensors, .blocked, "Careful mode needs the scanning LiDAR on this drone: the small sensors do not reach far enough for its size. "
                + "Fit it, or fly over an open field.")
        }
        if scannerAlive == false { return Gate(.sensors, .waiting, "The scanning LiDAR does not report yet.") }
        return Gate(.sensors, .good, "All report." + (carefulSpeed.map { String(format: " In careful mode the drone flies at most %.1f metres per second.", $0) } ?? ""))
    }

    /// P6. The sun can only blind the sensor where it shines through, so that is no reason to stay down.
    private var overheadGate: Gate {
        switch overhead {
        case .clear: return Gate(.overhead, .good, "Nothing in sight. Look up yourself, too: the sensor sees only two to four metres.")
        case .blinded: return Gate(.overhead, .hint, "The sun blinds the sensor that looks up. Look yourself: nothing may be above the drone.")
        case .unknown: return Gate(.overhead, .waiting, "The sensor that looks up does not report yet.")
        case let .blocked(d): return Gate(.overhead, .blocked, String(format: "Something is %.1f metres above the drone. Put it where the sky is free.", d))
        }
    }

    private var camera: Gate {
        if phone.mounting == nil { return Gate(.camera, .blocked, "Put the phone into its cradle; it has to hang in landscape.") }
        if !phone.cameraRunning { return Gate(.camera, .waiting, "The camera is starting.") }
        if sensors?.cradleOverload == true {
            return Gate(.camera, .blocked, "The cradle's servo is overloaded. Something blocks it, or its cable has a short circuit.")
        }
        switch cradle {
        case .works: return Gate(.camera, .good, "The camera runs, and the cradle moves.")
        case .running: return Gate(.camera, .waiting, "The cradle nods once, to show that it moves.")
        case .fails: return Gate(.camera, .blocked, "The cradle does not turn the phone to the right angle. Check the servo's cable, its direction and that nothing is in its way.")
        }
    }

    private var phoneBattery: Gate {
        let percent = Int((phone.battery * 100).rounded())
        return phone.battery >= Self.phoneCharge ? Gate(.phoneBattery, .good, "\(percent) percent.")
            : Gate(.phoneBattery, .blocked, "The phone has only \(percent) percent. It needs at least 30.")
    }

    private var storage: Gate {
        let gigabytes = Double(phone.freeBytes) / 1e9
        return phone.freeBytes >= Self.phoneBytes ? Gate(.phoneStorage, .good, String(format: "%.0f gigabytes free.", gigabytes))
            : Gate(.phoneStorage, .blocked, String(format: "Only %.1f gigabytes free. A flight can fill 4.", gigabytes))
    }

    private var heat: Gate {
        phone.heat < .hot ? Gate(.phoneHeat, .good, phone.heat == .warm ? "Warm." : "Fine.")
            : Gate(.phoneHeat, .blocked, "The phone is too hot. Let it cool down in the shade.")
    }

    private var remoteID: Gate {
        remoteIDConfirmed ? Gate(.remoteID, .good, "Confirmed for this session.")
            : Gate(.remoteID, .blocked, "Switch on the Remote ID module on this drone, then confirm it here.")
    }

    private var personGate: Gate {
        switch person {
        case .nobody, .notSeen: return Gate(.person, .hint, "Nobody is chosen yet. Tap yourself in the picture, or press Start and stand in front of the camera.")
        case .notNeeded: return Gate(.person, .hint, "First hop: nobody films or follows. Everybody stays 30 metres away.")
        case let .tooClose(d, need): return Gate(.person, .hint, String(format: "%.0f metres away. Step back to at least %.0f metres.", d, need.rounded(.up)))
        case let .tooFar(d, most): return Gate(.person, .hint, String(format: "%.0f metres away. Come closer than %.0f metres.", d, most))
        case let .good(d): return Gate(.person, .good, String(format: "In view, %.0f metres away.", d))
        }
    }

    private var voice: Gate {
        phone.voiceLink ? Gate(.voice, .good, "Connected.")
            : Gate(.voice, .hint, "No AirPods. The drone will then only understand gestures, and only while its camera sees you.")
    }
}
