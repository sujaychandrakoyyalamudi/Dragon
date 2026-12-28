import Foundation

public enum FlightState: Equatable, Sendable {
    public enum Activity: String, Sendable {
        case shot, plan, hold, returning, panorama
        /// The flight controller flies by itself: its own return, landing or failsafe.
        case autopilot
    }

    case disconnected, connecting, checking, preflight, ready
    /// Everything on the screen is done: the owner steps back, switches "land now" off and gives the sign. See `StartStep`.
    case starting
    case arming, takingOff
    case flying(Activity)
    case landing, landed
    case fault(String)

    public var isInAir: Bool {
        switch self {
        case .takingOff, .flying, .landing: return true
        default: return false
        }
    }

    /// The app believes that the drone stands on the ground with its motors off.
    public var isAtRest: Bool {
        switch self {
        case .preflight, .ready, .starting, .landed, .fault: return true
        default: return false
        }
    }

    /// The app sends velocities.
    public var isSteering: Bool {
        if case let .flying(a) = self { return a != .autopilot }
        return false
    }

    public var name: String {
        switch self {
        case let .flying(a): return a.rawValue
        case let .fault(text): return "fault: \(text)"
        default: return "\(self)"
        }
    }
}

/// Between the last touch on the phone and the motors. No timer runs from a touch, because the hand that touches is at the drone.
public enum StartStep: Equatable, Sendable {
    /// The stop switch is still at "land now": the flight controller cannot start the motors, whatever anybody does.
    case stepBack
    /// It has gone off. The person has to be seen far enough away and to give the sign: by voice, or with both arms. `missing`: why it
    /// would not count yet.
    case waitForSign(missing: String?)
    /// Seconds until the motors start.
    case count(Int)
}

/// What the drone does after take-off.
public enum Mission: Equatable, Sendable {
    case shot(ShotRequest)
    case plan(FlightPlan)
    /// Up to one metre, twenty seconds there, and down again, with nobody near: the first flight of a new drone.
    case hop

    public var title: String {
        switch self {
        case .hop: return "First hop"
        case let .shot(s): return s.kind.title
        case let .plan(p): return "Plan “\(p.name)”"
        }
    }
}

/// Why the drone comes back or lands.
public enum Cause: String, Sendable {
    case asked, plan, lost, voice
    case battery, pack, phone, cradle, sensors, wind, link, position, path
    /// It has hovered beside something for too long.
    case drift

    /// The flight is over: filming on is not an option.
    public var endsFlight: Bool {
        switch self {
        case .asked, .plan, .lost, .voice, .drift: return false
        case .battery, .pack, .phone, .cradle, .sensors, .wind, .link, .position, .path: return true
        }
    }
}

/// The phone's camera, as far as the flight logic uses it.
public protocol CameraControl: AnyObject {
    func takePhoto()
    func takeBurst()
    func startVideo()
    func stopVideo()
    /// Angle from the left to the right edge of the picture, rad.
    var pictureAngle: Double { get }
}

public protocol Announcer: AnyObject {
    /// `urgent`: now, even if something else is being said.
    func say(_ text: String, urgent: Bool)
    /// As loud as the phone can, through its own loudspeaker: one short tone for every second before the motors start and a long one when they
    /// do; three short ones before a landing that nobody has asked for. Whoever is near the drone has to hear it, and so does its owner 30
    /// metres away. What `say` gets meanwhile is heard there, too.
    func beep(long: Bool)
}

/// Compares the flight controller's safety settings with what they should be.
public protocol SettingsChecker: AnyObject {
    func check(_ wanted: ParameterSet, mayWrite: Bool, _ done: @escaping (ParameterGuard.Result) -> Void)
    /// Settings for one flight. True = all are in force; false = all are back to what `files` say.
    func use(_ values: [String: Double], otherwise files: ParameterSet, _ done: @escaping (Bool) -> Void)
}

extension ParameterGuard: SettingsChecker {}

/// Measures how long things have been going on.
struct Stopwatches {
    enum Item: Hashable {
        case cradle, position, satellites, ring, scanner, sensorFault, ceiling, vibration, voice, onGround, standing, lost, battery, noProgress, silence, edge
        case noCommand, noReturn, waiting, sight, wayBack, freeSky, start, near, flies, beside, waitsUnseen, looks, calm, bystander
    }

    private var since: [Item: Double] = [:]

    /// Seconds for which `on` has been true without a break.
    mutating func time(_ item: Item, _ on: Bool, _ now: Double) -> Double {
        guard on else {
            since[item] = nil
            return 0
        }
        let start = since[item] ?? now
        since[item] = start
        return now - start
    }

    mutating func restart(_ item: Item) { since[item] = nil }
}
