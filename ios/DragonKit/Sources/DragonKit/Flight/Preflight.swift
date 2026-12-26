import Foundation

/// One line of the checklist before take-off.
public struct Gate: Equatable, Identifiable, Sendable {
    public enum Kind: String, CaseIterable, Codable, Sendable {
        case flightController, settings, position, gps, home, battery, pack, sensors
        case camera, phoneBattery, phoneStorage, phoneHeat, remoteID, person, voice

        public var title: String {
            switch self {
            case .flightController: return "Flight controller"
            case .settings: return "Settings of the flight controller"
            case .position: return "Position"
            case .gps: return "Satellites"
            case .home: return "Take-off point"
            case .battery: return "Drone battery"
            case .pack: return "Warm pack, thin air"
            case .sensors: return "Obstacle sensors"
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

    init(_ id: Kind, _ state: State, _ text: String) { (self.id, self.state, self.text) = (id, state, text) }

    public var stopsFlight: Bool { state == .waiting || state == .blocked }
}

/// Everything that has to be right before the motors may start.
public struct Preflight {
    var settings: FlightSettings
    var telemetry: Telemetry
    var gauge: BatteryGauge
    /// Share of the battery that the planned flight needs, with its reserve.
    var needed: Double
    var parameters: ParameterGuard.Result?
    var sensors: SensorHealth?
    var ringAlive: Bool
    var phone: PhoneStatus
    var remoteIDConfirmed: Bool
    var cradle: CradleCheck.Result
    var person: PersonCheck

    /// Where the person to film is.
    enum PersonCheck: Equatable {
        case nobody, notSeen
        case tooClose(Double, needed: Double)
        case tooFar(Double, most: Double)
        case good(Double)
    }

    static let minimumSatellites = 8, worstHDOP = 1.8
    static let phoneCharge = 0.3, phoneBytes: Int64 = 4_000_000_000

    func gates() -> [Gate] {
        [flightController, parameterGate, position, gps, home, battery, pack, sensorGate, camera, phoneBattery, storage, heat, remoteID, personGate, voice]
    }

    private var flightController: Gate {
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
        telemetry.positionGood && telemetry.state != nil ? Gate(.position, .good, "The drone knows where it is.")
            : Gate(.position, .waiting, "The drone does not know its position yet. Leave it still under the open sky.")
    }

    private var gps: Gate {
        let n = telemetry.satellites, spread = telemetry.hdop ?? 99
        if telemetry.gpsFix >= 3, n >= Self.minimumSatellites, spread <= Self.worstHDOP { return Gate(.gps, .good, "\(n) satellites.") }
        return Gate(.gps, .waiting, telemetry.gpsFix < 3 ? "No satellite position yet." : "\(n) satellites, not accurate enough yet.")
    }

    private var home: Gate {
        telemetry.home != nil ? Gate(.home, .good, "Set.") : Gate(.home, .waiting, "Not known yet.")
    }

    private var battery: Gate {
        guard let charge = gauge.charge else { return Gate(.battery, .waiting, "Not measured yet.") }
        let percent = Int((charge * 100).rounded(.down))
        guard charge >= needed else {
            return Gate(.battery, .blocked, "Only \(percent) percent; this flight needs \(Int((needed * 100).rounded(.up))) percent.")
        }
        return Gate(.battery, .good, String(format: "%d percent: about %.0f minutes of filming in still air.", percent, gauge.filmingMinutes ?? 0))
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

    private var sensorGate: Gate {
        guard settings.obstacles == .careful else {
            return Gate(.sensors, .hint, "Open field: you say that nothing is in the way. The drone does not slow down for what it cannot see.")
        }
        guard let sensors, sensors.fitted > 0 else {
            return Gate(.sensors, .blocked, "No obstacle sensors. Careful mode needs them; on open ground you can choose “open field”.")
        }
        if let fault = sensors.fault { return Gate(.sensors, .blocked, fault) }
        return ringAlive ? Gate(.sensors, .good, "All \(sensors.fitted) sensors report.") : Gate(.sensors, .waiting, "The sensors do not report yet.")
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
