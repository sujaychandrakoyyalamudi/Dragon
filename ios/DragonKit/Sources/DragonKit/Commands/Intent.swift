import Foundation

/// What the person wants, no matter whether it came by voice, gesture, AirPods, screen or language model. The flight
/// director decides whether it may happen.
public enum Intent: Equatable, Sendable {
    case takeOff
    /// Answer to a question of the app.
    case yes, no
    case shot(ShotRequest)
    /// Metres; nil = the usual step.
    case adjust(Adjustment, Double?)
    case station(distance: Double?, height: Double?)
    /// Careful mode: the sky is free up to this height above the person's feet, m.
    case ceiling(Double)
    case faster, slower
    case photo, burst, panorama, startVideo, stopVideo
    case showTime
    /// Name of a saved plan.
    case flyPlan(String)
    case next, carryOn
    /// Land afterwards? nil = as set in the settings.
    case comeBack(land: Bool?)
    case land
    /// Stop and hold the position.
    case stop
    case status
    case lookAtMe
    /// For test flights: fall silent as if the phone had died.
    case playDead

    /// Commands that make the situation safer: accepted quickly, and also when they are not quite clean.
    public var isUrgent: Bool {
        switch self {
        case .stop, .land, .comeBack, .no: return true
        default: return false
        }
    }
}

/// Where a command came from; the logbook keeps it.
public enum CommandSource: String, Codable, Sendable { case voice, gesture, airpods, screen, language }

/// AirPods stem, as the remote-control commands iOS turns the presses into.
public enum StemPress: Sendable {
    case single, double

    public var intent: Intent { self == .single ? .stop : .comeBack(land: nil) }
}
