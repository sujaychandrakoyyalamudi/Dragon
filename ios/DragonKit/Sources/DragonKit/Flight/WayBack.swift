import Foundation

/// The way back that the flight controller has to fly alone if the phone dies. Usually it follows the path that the drone has
/// flown, without the loops (SmartRTL); with a return point near the person it flies straight to that, or lands on the spot. It
/// flies slowly, because it sees little. After a long winding flight that can take longer than the battery lasts.
struct WayBack: Sendable {
    /// From the settings of the flight controller, m/s and m.
    private let along, straight, up, down, touchdown, slowBelow, height, spacing: Double
    /// Where the drone has been, from the take-off point, m, and the seconds that the way from there back takes.
    private var path: [(place: Vec3, seconds: Double)] = [(.zero, 0)]

    /// SmartRTL lands from this height above the take-off point, m; the other return waits before it goes down, s; and it takes
    /// the flight controller a moment to notice that it stands, s.
    static let above = 2.0, waits = 2.0, stops = 3.0
    /// A drone this high above somebody's feet passes well over their head, m.
    static let overhead = 5.0
    /// It slows down at every bend and in gusts. In the simulator it made 1.5 to 1.7 m/s of the 2 m/s that were set, and hardly
    /// more when 4 or 5 m/s were set. So this share of the set speed counts, and nothing beyond 2 m/s.
    static let pace = 0.7, most = 2.0

    init(_ set: ParameterSet) {
        func value(_ name: String, _ usual: Double) -> Double { set[name].flatMap { $0 > 0 ? $0 : nil } ?? usual }
        along = min(value("WP_SPD", 2), Self.most) * Self.pace
        straight = min(value("RTL_SPEED_MS", value("WP_SPD", 2)), Self.most) * Self.pace
        (up, down, touchdown) = (value("WP_SPD_UP", 1), value("WP_SPD_DN", 1), value("LAND_SPD_MS", 0.4))
        (slowBelow, height, spacing) = (value("LAND_ALT_LOW_M", 10), value("RTL_ALT_M", 5), value("SRTL_ACCURACY", 1))
    }

    private func time(_ a: Vec3, _ b: Vec3) -> Double {
        let way = b - a
        return max(way.horizontal / along, way.z > 0 ? way.z / down : -way.z / up)
    }

    /// The drone is here now.
    mutating func passes(_ p: Vec3) {
        guard let last = path.last, p.isFinite, (p - last.place).length >= spacing else { return }
        // Where the path comes close to an older part of itself, the flight controller leaves out the loop between them.
        if path.count > 2, let i = (1..<path.count - 1).first(where: { Self.gap(p, path[$0 - 1].place, path[$0].place) < 0.99 * spacing }) {
            path.removeSubrange(i...)
        }
        let before = path[path.count - 1]
        path.append((p, before.seconds + time(p, before.place)))
    }

    /// From a point to a piece of the path.
    private static func gap(_ p: Vec3, _ a: Vec3, _ b: Vec3) -> Double {
        let piece = b - a, share = ((p - a).dot(piece) / max(piece.dot(piece), 1e-9)).clamped(0, 1)
        return (a + piece * share - p).length
    }

    /// How near the way back along the path comes to somebody, level, m. Where it leads high over their head it does not count.
    func nearest(to person: Vec3, from p: Vec3) -> Double {
        func level(_ v: Vec3) -> Vec3 { Vec3(v.x, v.y, 0) }
        var nearest = Double.infinity, a = p
        for b in path.reversed().map(\.place) {
            if person.z - max(a.z, b.z) < Self.overhead { nearest = min(nearest, Self.gap(level(person), level(a), level(b))) }
            a = b
        }
        return nearest
    }

    /// Seconds from here along the whole path, until the motors stop.
    func alongPath(from p: Vec3) -> Double {
        let last = path[path.count - 1]
        return time(p, last.place) + last.seconds + Self.above / touchdown + Self.stops
    }

    /// Seconds from here straight to a return point, until the motors stop.
    func straight(from p: Vec3, to home: Vec3) -> Double {
        let top = max(-p.z, height)
        return (top + p.z) / up + (home - p).horizontal / straight + Self.waits + landing(from: top)
    }

    /// Seconds for a landing on the spot, from this height above the ground, until the motors stop.
    func landing(from height: Double) -> Double {
        max(height - slowBelow, 0) / down + min(max(height, 0), slowBelow) / touchdown + Self.stops
    }
}
