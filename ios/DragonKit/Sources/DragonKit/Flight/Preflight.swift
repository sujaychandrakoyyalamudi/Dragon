import Foundation

/// One line of the checklist before take-off.
public struct Gate: Equatable, Identifiable, Sendable {
    public enum Kind: String, CaseIterable, Codable, Sendable {
        case flightController, guardScript, stopSwitch, settings, position, gps, home, battery, pack, wind, sensors, overhead, phoneFails
        case camera, phoneBattery, phoneStorage, phoneHeat, remoteID, person, voice

        public var title: String {
            switch self {
            case .flightController: return "Flight controller"
            case .guardScript: return "Guard script"
            case .stopSwitch: return "Stop switch"
            case .settings: return "Settings of the flight controller"
            case .position: return "Position"
            case .gps: return "Satellites"
            case .home: return "Take-off point"
            case .battery: return "Drone battery"
            case .pack: return "Warm pack, thin air"
            case .wind: return "Wind"
            case .sensors: return "Obstacle sensors"
            case .overhead: return "Free space above"
            case .phoneFails: return "If the phone fails"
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
    /// What the drone hears from the stop switch. False: somebody's hands may be at the drone, and "land now" has to be on.
    var stopSwitch: StopSwitch?
    var handsOff = false
    /// What the link board thinks it is mounted on; nil = it does not know.
    var boardDrone: Drone?
    var sensors: SensorHealth?
    /// The ring of short-range sensors and the scanning LiDAR report; nil = this drone has none.
    var ringAlive, scannerAlive: Bool?
    /// Highest speed in careful mode, m/s, and up to where above the person's feet the sky has to be free then, m; nil = open field.
    var carefulSpeed, sky: Double?
    var overhead: ObstacleFeed.Overhead
    var phone: PhoneStatus
    var remoteIDConfirmed: Bool
    var cradle: CradleCheck.Result
    var person: PersonCheck

    /// Where the person to film is.
    enum PersonCheck: Equatable {
        case nobody, notSeen
        /// Cut off by the edge of the picture.
        case partly
        /// The first hop films nobody.
        case notNeeded
        case tooClose(Double, needed: Double)
        case tooFar(Double, most: Double)
        /// The app does not know yet what they look like.
        case unknown
        case good(Double)
    }

    static let minimumSatellites = 8, worstHDOP = 1.8
    static let phoneCharge = 0.3, phoneBytes: Int64 = 4_000_000_000

    func gates() -> [Gate] {
        [flightController, guardGate, stopSwitchGate, parameterGate, position, gps, home, battery, pack, wind, sensorGate, overheadGate, phoneFails,
         camera, phoneBattery, storage, heat, remoteID, personGate, voice]
    }

    private var flightController: Gate {
        if silent { return Gate(.flightController, .waiting, "The flight controller is silent. Is the drone's battery plugged in?") }
        if telemetry.armed { return Gate(.flightController, .blocked, "The motors are armed already.") }
        if telemetry.prearmOK { return Gate(.flightController, .good, "Ready.") }
        if sensors?.blocksArming == true, let fault = sensors?.fault {
            return Gate(.flightController, .blocked, "The drone refuses to start while a sensor is dead. \(fault)")
        }
        // The stop switch has a line of its own. What needs a hand comes before what goes away by itself.
        let all = telemetry.armingProblems, own = ["stop switch", "disarm switch"]
        let reasons = all.filter { text in !own.contains(where: text.lowercased().contains) }.map(Self.plain)
        if let first = reasons.first(where: { !$0.waits }) ?? reasons.first { return Gate(.flightController, first.waits ? .waiting : .blocked, first.text) }
        // It names everything that it does not like at once. While "land now" is on, that must be the only thing.
        if !handsOff, !all.isEmpty { return Gate(.flightController, .good, "Its only objection is the stop switch.") }
        return Gate(.flightController, .waiting, handsOff ? "The flight controller checks itself once more." : "It is still checking itself.")
    }

    /// ArduPilot's arming messages in plain words, first match counts. `waits`: usually goes away by itself.
    static func plain(_ message: String) -> (text: String, waits: Bool) {
        let table: [(find: [String], text: String, waits: Bool)] = [
            (["stop switch radio"], stops(.notHeard), false),
            (["stop switch is at land"], stops(.landNow), false),
            (["stop switch is at motors", "disarm switch"], stops(.motorsOff), false),
            (["stop switch"], stops(.notSetUp), false),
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

    /// Why the drone does not start because of its stop switch.
    static func stops(_ s: StopSwitch) -> String {
        switch s {
        case .notHeard: return "The drone does not hear the stop switch. Switch the handset on, with “land now” on."
        case .ready: return "“Land now” is off. Switch it on, and leave it on as long as your hands are at the drone."
        case .landNow: return "“Land now” is on."
        case .motorsOff: return "“Motors off” is on. Switch that one back, and leave “land now” on."
        case .notSetUp: return "The drone hears the handset, but not its two switches. Set up channels 6 and 7 in the handset."
        case .notFitted: return "The drone is set up to fly without its stop switch. This app does not start that way: when the phone fails, nobody could stop the drone."
        }
    }

    /// P13. The only way to stop the drone when the phone has failed. As long as it says "land now", the flight controller does not start the
    /// motors, whatever anybody does: so it is on while hands are at the drone. That it arrives here also shows that it works.
    private var stopSwitchGate: Gate {
        guard let stopSwitch else { return Gate(.stopSwitch, .waiting, "The flight controller has not reported it yet.") }
        guard stopSwitch == (handsOff ? .ready : .landNow) else { return Gate(.stopSwitch, .blocked, Self.stops(stopSwitch)) }
        return Gate(.stopSwitch, .good, handsOff ? "The drone hears it. Keep the handset in your hand until the drone has landed."
            : "It works. While “land now” is on, the flight controller is set to refuse to start the motors. Leave it on as long as your hands are at the drone.")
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
        let time = gauge.minutesLeft ?? (0, 0), windy = time.windy.rounded() < time.still.rounded()
        // The reserve for the way home depends on how far and how high it may go.
        let room = settings.room, where_ = settings.movesHome ? "" : String(format: " It stays within %.0f metres of the start.", settings.firstFlights ? FirstFlights.radius : room.radius)
        return Gate(.battery, .good, String(format: "%d percent: about %.0f minutes in the air before it turns back", percent, time.still)
            + (windy ? String(format: ", %.0f in strong wind.", time.windy) : ".") + where_)
    }

    /// Cold. How good the pack really is, the flight measures by itself.
    private var pack: Gate {
        gauge.pack.type == .liion ? Gate(.pack, .hint, Pack.coldAdvice) : Gate(.pack, .good, "The LiPo pack copes with cold and altitude.")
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
        guard let sensors else { return Gate(.sensors, .waiting, "The link board has not reported its sensors yet.") }
        if let fault = sensors.fault { return Gate(.sensors, .blocked, fault) }
        if ringAlive == nil, scannerAlive == nil {
            return Gate(.sensors, .blocked, "No obstacle sensors. The drone does not start without them. If the scanning LiDAR is fitted, tell the link board, under Drone.")
        }
        if scannerAlive == false { return Gate(.sensors, .waiting, "The scanning LiDAR does not report yet.") }
        if ringAlive == false { return Gate(.sensors, .waiting, "The ring sensors do not report yet.") }
        let sideways = scannerAlive == nil ? " Without the scanning LiDAR the drone cannot see to its sides or behind." : ""
        guard let speed = carefulSpeed else {
            let open = settings.firstFlights ? "First flights: only over an open, empty place." : "Open field: you say that nothing is in the way."
            return Gate(.sensors, .hint, open + " The drone does not slow down for what it cannot see." + sideways)
        }
        guard speed >= Rules.crawl else {
            return Gate(.sensors, .blocked, (sideways.isEmpty ? "The sensors do not reach far enough here." : String(sideways.dropFirst()))
                + " In careful mode it would not move. Choose Open field in the settings, and fly only where nothing is in the way.")
        }
        // A known limit of the core: when the wind comes from behind, the drone leans back, and the scanner's plane passes over what is ahead.
        let alone = scannerAlive == true && !phone.hasDepth
        return Gate(.sensors, alone ? .hint : .good, "They see what is level with the drone, not what is above or below." + sideways
            + String(format: " In careful mode it flies at most %.1f metres per second.", speed)
            + (alone ? " This lens gives no depth, so only the scanner sees the way ahead: in wind the drone may stand still and lose you. Then use the 1x lens." : ""))
    }

    /// P6. What the sensor that looks up can see is too little for the climb, with or without sun, so this never says "free".
    private var overheadGate: Gate {
        // It climbs 2.5 and 5 metres, and needs some way to stop.
        let needed = Int((sky ?? (settings.drone == .small ? 4 : 7)).rounded(.up))
        let look = "Look up yourself: \(needed) metres above the drone must be free\(sky == nil ? "" : ", also where it follows you")."
        switch overhead {
        case .unwatched: return Gate(.overhead, .hint, "\(look) Nothing on it sees that.")
        case .clear, .blinded: return Gate(.overhead, .hint, "\(look) Its own sensor sees less than a metre by day, and two metres at most.")
        case .unknown: return Gate(.overhead, .waiting, "The sensor that looks up does not report yet.")
        case let .blocked(d): return Gate(.overhead, .blocked, String(format: "Something is %.1f metres above the drone. Put it where the sky is free.", d))
        }
    }

    /// P10. What the flight controller does then is a matter of the settings, and the owner has to like it here.
    private var phoneFails: Gate {
        if settings.firstFlights { return Gate(.phoneFails, .good, "The drone is set to land where it is.") }
        switch settings.profile {
        case .retrace: return Gate(.phoneFails, .good, "The drone is set to fly back the way it came and to land where it started. Keep that place free.")
        case .land: return Gate(.phoneFails, .hint, "The drone is set to land where it is. Do not let it follow you over water, a drop or thick brush.")
        case .open:
            if scannerAlive == true {
                return Gate(.phoneFails, .hint, "The drone is set to climb to 5 metres, fly straight to where it last knew you, and land there. "
                    + "Nothing on it sees what is above it: walk only where the sky is free.")
            }
            let why = "On a walk in open country the drone needs its scanning LiDAR: its way back is new to it."
            return scannerAlive == nil ? Gate(.phoneFails, .blocked, why + " Without one, switch off “I walk on” in the settings.") : Gate(.phoneFails, .waiting, why)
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
        case .nobody, .notSeen: return Gate(.person, .hint, "Nobody is chosen yet. Tap yourself in the picture, or stand alone in front of the camera when you have stepped back.")
        case .notNeeded:
            return Gate(.person, .hint, "First hop: nobody films or follows, and everybody stays 30 metres away. From there the camera may not see you, "
                + "so this is the only flight that starts without a look at where you are.")
        case let .good(d): return Gate(.person, .good, String(format: "In view, %.0f metres away.", d))
        case .partly, .tooClose, .tooFar, .unknown: return Gate(.person, .hint, Self.advice(person) { String(format: "%.0f metres", $0) } ?? "")
        }
    }

    /// What the person has to do before the motors may start; nil = nothing. `length` writes a distance in the owner's unit.
    static func advice(_ p: PersonCheck, _ length: (Double) -> String) -> String? {
        switch p {
        case .nobody: return "I do not see you. Stand alone in front of the camera, or raise both arms."
        case .notSeen: return "I do not see you. Stand in front of the camera."
        case .partly: return "I see only a part of you. Step back, and stand in the middle of the picture."
        case let .tooClose(d, need): return "You are \(length(d)) away. Step back to \(length(need.rounded(.up)))."
        case let .tooFar(d, most): return "You are \(length(d)) away. Come closer than \(length(most))."
        case .unknown: return "Stay in the picture for a moment. I am learning what you look like."
        case .good, .notNeeded: return nil
        }
    }

    private var voice: Gate {
        phone.voiceLink ? Gate(.voice, .good, "Connected.")
            : Gate(.voice, .hint, "No AirPods. The drone will then only understand gestures, and only while its camera sees you.")
    }
}
