import Foundation

/// The shots that can be asked for by name. "Left" and "right" are the person's own.
public enum ShotKind: String, Codable, CaseIterable, Sendable {
    /// Behind the walking person.
    case follow
    /// Ahead of them, flying backwards, face in the picture.
    case lead
    case sideLeft, sideRight
    /// Round the person; right = the drone passes on the right of somebody who faces it.
    case orbitLeft, orbitRight
    /// Away and up.
    case dronie
    /// Straight up.
    case rocket
    /// Round, away and up at once.
    case helix
    /// Close and high, looking steeply down.
    case topDown
    /// Same side, distance and height as now, moving with the person.
    case keep
    /// Stay in place and keep the camera on the person.
    case stay

    public var title: String {
        switch self {
        case .follow: return "Follow me"
        case .lead: return "Lead me"
        case .sideLeft: return "Side shot, left"
        case .sideRight: return "Side shot, right"
        case .orbitLeft: return "Orbit left"
        case .orbitRight: return "Orbit right"
        case .dronie: return "Dronie"
        case .rocket: return "Rocket"
        case .helix: return "Helix"
        case .topDown: return "From above"
        case .keep: return "Keep this distance"
        case .stay: return "Stay there"
        }
    }

    /// Ends by itself in a still station.
    public var isMove: Bool { [.dronie, .rocket, .helix].contains(self) }
}

/// A named shot with the changes the person asked for.
public struct ShotRequest: Codable, Equatable, Sendable {
    public var kind: ShotKind
    /// From the person, m; nil = the library's value for the drone.
    public var distance: Double?
    /// Above the person's feet, m.
    public var height: Double?
    /// 1 = the library's speed of orbits and moves.
    public var pace: Double

    public init(_ kind: ShotKind, distance: Double? = nil, height: Double? = nil, pace: Double = 1) {
        (self.kind, self.distance, self.height, self.pace) = (kind, distance, height, pace)
    }

    private struct Recipe {
        var distance = 0.0, height = 0.0
        var distanceRate = 0.0, heightRate = 0.0, azimuthRate = 0.0, duration = 0.0
        var frameX = 0.0, frameY = 0.05
    }

    /// Nothing on the drones sees somebody who is below them and out of the picture. So no shot begins lower than this above the person's feet by itself, and
    /// lower ones are only for a place where nobody else can be (core/README.md, Limits), m.
    public static let aboveHeads = 2.5

    /// Starting values, chosen inside each drone's limits: S works at 3.5 to 12 m and up to 8 m high, L at 8 to 60 m.
    private static func recipe(_ kind: ShotKind, _ drone: Drone) -> Recipe {
        let s = drone == .small
        switch kind {
        case .follow: return s ? Recipe(distance: 5, height: aboveHeads) : Recipe(distance: 13, height: 6)
        case .lead: return s ? Recipe(distance: 5, height: aboveHeads) : Recipe(distance: 13, height: 4)
        // The person walks into the free side of the picture.
        case .sideLeft: return s ? Recipe(distance: 5, height: aboveHeads, frameX: 0.12) : Recipe(distance: 13, height: 4, frameX: 0.12)
        case .sideRight: return s ? Recipe(distance: 5, height: aboveHeads, frameX: -0.12) : Recipe(distance: 13, height: 4, frameX: -0.12)
        case .orbitLeft: return s ? Recipe(distance: 5.5, height: aboveHeads, azimuthRate: -0.2) : Recipe(distance: 15, height: 7, azimuthRate: -0.15)
        case .orbitRight: return s ? Recipe(distance: 5.5, height: aboveHeads, azimuthRate: 0.2) : Recipe(distance: 15, height: 7, azimuthRate: 0.15)
        case .dronie:
            return s ? Recipe(distance: 4, height: aboveHeads, distanceRate: 0.9, heightRate: 0.65, duration: 8, frameY: 0.12)
                : Recipe(distance: 10, height: 4, distanceRate: 3, heightRate: 2, duration: 12, frameY: 0.12)
        case .rocket:
            return s ? Recipe(distance: 4, height: aboveHeads, heightRate: 0.9, duration: 6)
                : Recipe(distance: 10, height: 4, heightRate: 2.5, duration: 14)
        case .helix:
            return s ? Recipe(distance: 4, height: aboveHeads, distanceRate: 0.25, heightRate: 0.3, azimuthRate: 0.25, duration: 18)
                : Recipe(distance: 10, height: 4, distanceRate: 1, heightRate: 1, azimuthRate: 0.2, duration: 24)
        case .topDown: return s ? Recipe(distance: 3.6, height: 7.5, frameY: 0) : Recipe(distance: 9, height: 30, frameY: 0)
        case .keep, .stay: return s ? Recipe(distance: 5, height: aboveHeads) : Recipe(distance: 13, height: 6)
        }
    }

    /// Where the shot flies for this drone: distance and height at its start, inside the limits.
    public func station(_ drone: Drone, _ limits: CoreConfiguration) -> (distance: Double, height: Double) {
        let r = Self.recipe(kind, drone)
        return ((distance ?? r.distance).clamped(limits.closestStation, limits.maxDistance),
                (height ?? r.height).clamped(limits.minHeight, limits.maxHeight))
    }

    public func shot(_ drone: Drone, _ limits: CoreConfiguration) -> Shot {
        guard kind != .stay else { return .tripod }
        let r = Self.recipe(kind, drone), at = station(drone, limits), pace = pace.clamped(0.4, 2)
        var shot = Shot(.free, distance: at.distance, height: at.height, distanceRate: r.distanceRate * pace, heightRate: r.heightRate * pace,
                        azimuthRate: r.azimuthRate * pace, duration: r.duration / pace, frameX: r.frameX, frameY: r.frameY)
        switch kind {
        case .follow: (shot.reference, shot.azimuth) = (.course, .pi)
        case .lead: (shot.reference, shot.azimuth) = (.course, 0)
        case .sideLeft: (shot.reference, shot.azimuth) = (.course, -.pi / 2)
        case .sideRight: (shot.reference, shot.azimuth) = (.course, .pi / 2)
        case .orbitLeft, .orbitRight: shot.reference = .compass
        case .keep: (shot.distance, shot.height) = (distance.map { _ in at.distance }, height.map { _ in at.height })
        case .dronie, .rocket, .helix, .topDown, .stay: break
        }
        return shot
    }

    /// Seconds a move takes; nil for shots that go on until the next command.
    public func duration(_ drone: Drone) -> Double? {
        kind.isMove ? Self.recipe(kind, drone).duration / pace.clamped(0.4, 2) : nil
    }

    /// How high above the person's feet the owner wants the drone in this shot, m; nil = the usual height, and lower is as good.
    func wantedHeight(_ drone: Drone, _ limits: CoreConfiguration) -> Double? {
        let r = Self.recipe(kind, drone)
        guard height != nil || r.heightRate > 0 || kind == .topDown else { return nil }
        return min(station(drone, limits).height + max(r.heightRate, 0) * r.duration, limits.maxHeight)
    }

    /// Fastest the drone has to fly in this shot when the person stands still, m/s.
    func speed(_ drone: Drone, _ limits: CoreConfiguration) -> Double {
        let s = shot(drone, limits)
        return hypot(s.distanceRate, s.azimuthRate * ((s.distance ?? 0) + s.distanceRate * s.duration))
    }
}

/// "Closer", "higher" and so on.
public enum Adjustment: String, Codable, CaseIterable, Sendable {
    case closer, farther, higher, lower
}

extension ShotRequest {
    /// Moves the station by some metres (nil = the usual step). Nil when the shot already is at its limit.
    public func adjusted(_ a: Adjustment, by metres: Double?, from now: (distance: Double, height: Double), _ drone: Drone,
                         _ limits: CoreConfiguration) -> ShotRequest? {
        let step = max(metres ?? (drone == .small ? 1 : 3), 0.1)
        var new = self
        // Moves and "stay" have no station of their own: go on from where the drone is.
        if kind.isMove || kind == .stay || kind == .keep { new = ShotRequest(.keep, distance: now.distance, height: now.height) }
        let old = new.station(drone, limits)
        switch a {
        case .closer: new.distance = (old.distance - step).clamped(limits.closestStation, limits.maxDistance)
        case .farther: new.distance = (old.distance + step).clamped(limits.closestStation, limits.maxDistance)
        case .higher: new.height = (old.height + step).clamped(limits.minHeight, limits.maxHeight)
        case .lower: new.height = (old.height - step).clamped(limits.minHeight, limits.maxHeight)
        }
        let at = new.station(drone, limits)
        return abs(at.distance - old.distance) + abs(at.height - old.height) > 0.05 ? new : nil
    }
}
