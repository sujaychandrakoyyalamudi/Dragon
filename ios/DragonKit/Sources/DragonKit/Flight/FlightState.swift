import Foundation

public enum FlightState: Equatable, Sendable {
    public enum Activity: String, Sendable {
        case shot, plan, hold, returning, panorama
        /// The flight controller flies by itself: its own return, landing or failsafe.
        case autopilot
    }

    case disconnected, connecting, checking, preflight, ready
    /// "Start" was given: countdown, then waiting for the person to stand right.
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

    /// The flight is over: filming on is not an option.
    public var endsFlight: Bool {
        switch self {
        case .asked, .plan, .lost, .voice: return false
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
        case noCommand, noReturn, waiting, sight, wayBack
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
