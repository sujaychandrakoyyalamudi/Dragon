import Foundation

/// The end of a flight that nobody has asked for: the flight controller flies home by itself, or the drone lands where it is. The flight
/// controller looks out for nobody then. So the app first makes sure that nobody is in the way, and meanwhile the drone stands still.
struct Departure {
    enum Way { case home, here }

    var way: Way
    let cause: Cause
    /// It could drift on to something that it does not see any more: there is no time to wait for anybody.
    let isPressing: Bool
    /// Somebody is in the way.
    var isBlocked: Bool
    /// Way home: how long to wait for them. Landing here: when everybody has been warned.
    var until: Double
    /// When the flight controller was asked to hover; nil = the app itself holds the drone.
    var asked: Double?
}

extension Rules {
    /// Before a landing that nobody has asked for everybody gets this much warning at least, s; it is repeated for whoever stands below.
    static let warning = 5.0, warnsAgain = 12.0
    /// How long the drone waits for somebody to get out of its way home. Then it lands where it is instead.
    static let stepsAside = 15.0
    /// Without its scanner the drone does not see where it drifts. Beside a wall it came to 0.3 m from it after 3 s (Dragon-S) or 10 s (Dragon-L) at the
    /// soonest (core/README.md), and somebody who has to step aside takes longer. In that time it drifts by less than this, m. If nothing was nearer than
    /// that beyond its usual gap, it can wait for them.
    static let driftsBlind = 2.0
}

/// Where people stand on the ground around the drone, as the camera has seen them last. The core follows only one person, and when it sees them
/// from straight above it loses the idea of how far below they are.
struct Bystanders {
    struct Person {
        /// Their feet.
        let place: Vec3
        let at: Double
        let isOwner: Bool
    }

    /// Somebody out of sight counts for so long, s: the camera does not see all that is right below it.
    static let memory = 30.0
    /// The middle of a person above the ground, m.
    static let middle = 0.9
    /// The line of sight tells somebody's place on the ground if it leads down at least so far below the horizon. Where the owner stands the core
    /// knows better, unless they are seen from high above.
    static let shallow = radians(10), steep = radians(25)
    /// Farther than this nobody walks from one picture to the next, m.
    static let step = 2.0

    private(set) var people: [Person] = []

    /// All the people in one picture. `owner`: which of them is followed, and where the core has them.
    mutating func see(_ boxes: [Detection], owner: (index: Int, place: Vec3)?, elevation: Double, from s: VehicleState, _ now: Double) {
        var before = people.filter { now - $0.at < Self.memory }, found: [Person] = []
        // The sensor that looks down may see the head of somebody right below. Then everybody seems to be nearer, which does no harm.
        let ground = s.heightAboveGround ?? s.height, drop = max(ground - Self.middle, 0.1)
        for (i, box) in boxes.enumerated() {
            let ray = s.direction(box.centre.x, box.centre.y, elevation: elevation), isOwner = i == owner?.index
            var place: Vec3?
            if ray.z > tan(isOwner ? Self.steep : Self.shallow) * ray.horizontal {
                let way = ray * (drop / ray.z)
                place = Vec3(s.position.x + way.x, s.position.y + way.y, s.position.z + ground)
            } else if isOwner {
                place = owner?.place
            }
            guard let place else { continue }
            // It is somebody from the last pictures, or somebody new.
            func away(_ p: Person) -> Double { isOwner && p.isOwner ? 0 : (p.place - place).horizontal }
            if let i = before.indices.min(by: { away(before[$0]) < away(before[$1]) }), away(before[i]) < Self.step { before.remove(at: i) }
            found.append(Person(place: place, at: now, isOwner: isOwner))
        }
        people = before + found
    }

    func first(_ now: Double, where counts: (Vec3) -> Bool) -> Person? { people.first { now - $0.at < Self.memory && counts($0.place) } }
}

extension VehicleState {
    /// The way from the camera to a point of its picture: north, east, down, of any length. The cradle only tilts, so the picture's horizontal
    /// is the drone's own, however much it leans.
    func direction(_ x: Double, _ y: Double, elevation: Double) -> Vec3 {
        let right = Vec3(sin(roll) * sin(pitch) * cos(yaw) - cos(roll) * sin(yaw), sin(roll) * sin(pitch) * sin(yaw) + cos(roll) * cos(yaw),
                         sin(roll) * cos(pitch))
        // Two axes square to it, one of them level.
        let steepest = (1 - right.z * right.z).squareRoot(), below = (Vec3(0, 0, 1) - right * right.z) * (1 / max(steepest, 1e-6)), ahead = right.cross(below)
        let up = (sin(elevation) / max(steepest, 1e-6)).clamped(-1, 1), forward = ahead * (1 - up * up).squareRoot() - below * up
        return forward + right * x + forward.cross(right) * y
    }
}

extension Director {
    // ----------------------------------------------------------------------------------- is anybody in the way?

    /// The drone lands of its own accord only when nobody is nearer than this to the point below it, m. That is the drone itself, a person's arms,
    /// and what the app's idea of the place and the landing may be off.
    public var footprint: Double { settings.drone == .small ? 1.5 : 2.5 }

    /// `more`: whoever has stood below has moved away only when they are this much farther off, m.
    private func below(_ now: Double, more: Double = 0) -> Bystanders.Person? {
        guard let s = autopilot.telemetry.state else { return nil }
        return bystanders.first(now) { ($0 - s.position).horizontal < footprint + more }
    }

    /// At the place where the drone has started, or on the path there where it is not far above their head. A return point near the person is
    /// kept away from them (P9), and the way there leads over their head.
    private func inTheWayHome(_ now: Double, more: Double = 0) -> Bystanders.Person? {
        guard settings.profile == .retrace, let s = autopilot.telemetry.state else { return nil }
        // It may fly away from somebody who is near, but not come nearer to them.
        let room = elbowRoom + more
        return bystanders.first(now) { p in
            p.horizontal < room || wayBack.nearest(to: p, from: s.position) < min(room, (p - s.position).horizontal - 0.5)
        }
    }

    // ---------------------------------------------------------------------------------------------- giving up

    /// Why the drone comes back or goes down; nil = it does neither.
    public var cause: Cause? { returning?.cause ?? departure?.cause ?? (state == .landing ? landingCause : nil) }

    /// What the flight controller does with the drone when the app gives it away.
    private var ownWay: Departure.Way { settings.profile == .land ? .here : .home }

    /// Give the drone to the flight controller, which flies back and lands by itself.
    func handOver(_ reason: String, _ cause: Cause) {
        guard state.isInAir, state != .flying(.autopilot), departure == nil else { return }
        depart(ownWay, reason, cause)
    }

    /// The same when it is the flight controller's already, and hovers.
    func sendBack(_ reason: String, _ cause: Cause) { depart(ownWay, reason, cause) }

    /// Down, although nobody has asked for it.
    func landHere(_ reason: String, _ cause: Cause) {
        guard state.isSteering, departure == nil else { return }
        depart(.here, reason, cause)
    }

    private func depart(_ way: Departure.Way, _ reason: String, _ cause: Cause) {
        let who = way == .home ? inTheWayHome(now) : below(now)
        if way == .home, who == nil { return goHome(reason) }
        let isPressing = feed.isSilent(.scan, now) && core.mission.nearestObstacle ?? .infinity < limits.gap + Rules.driftsBlind
        if isPressing, way == .home { return depart(.here, reason, cause) }
        let hovers = state == .flying(.autopilot)
        if hovers { request([.brake, .land]) } else { standStill() }
        departure = Departure(way: way, cause: cause, isPressing: isPressing, isBlocked: who != nil, until: now + Rules.stepsAside, asked: hovers ? now : nil)
        if way == .here { return warn(reason, who) }
        saidAt["departure"] = now
        who.map { say(Self.sentence(reason, asksForRoom($0)), urgent: true) }
    }

    private static func sentence(_ parts: String...) -> String { parts.filter { !$0.isEmpty }.joined(separator: " ") }

    private func goHome(_ reason: String) { giveAway(Self.sentence(reason, ownReturn)) }

    /// At once, whoever is in the way.
    func giveAway(_ text: String) {
        departure = nil
        enter(.flying(.autopilot))
        say(text, urgent: true)
        returnByItself()
    }

    private func asksForRoom(_ p: Bystanders.Person) -> String {
        "\(p.isOwner ? "You are" : "Somebody is") in my way. Step aside, and away from where I started."
    }

    /// Everybody gets time to step aside. For somebody right below there is no end to that but a word, the stop switch, or the battery.
    private func warn(_ reason: String, _ who: Bystanders.Person?) {
        guard let d = departure else { return }
        // Not "Dragon, land": the app might hear itself. In a hurry one sentence has to do for the reason.
        let text = Self.sentence(d.isPressing ? reason.prefix { $0 != "." } + (reason.isEmpty ? "" : ".") : reason,
                                 who.map { "\($0.isOwner ? "You are" : "Somebody is") right below me. Step aside, or tell me to land." }
                                 ?? "I land where I am. Step aside!")
        // About as long as it takes to say that.
        let words = 0.5 + 0.33 * Double(text.split(separator: " ").count)
        if d.isPressing, who == nil, settings.drone == .small {
            // The only landing that does not wait for the end of its warning. Nobody is right below, and it takes some seconds to come down.
            land(text, d.cause)
            return soundWarning(after: words)
        }
        departure?.until = now + max(words + 2, Rules.warning)
        saidAt["departure"] = now
        say(text, urgent: true)
        soundWarning(after: words)
    }

    /// For everybody near the drone. The tones come from the phone's own loudspeaker, also when a headset is connected, and so does what the
    /// app says during them.
    func soundWarning(after seconds: Double) {
        cancelTimers("warning")
        for i in 0..<3 {
            after(seconds + 0.6 * Double(i), "warning") { [weak self] in
                self?.announcer.beep(long: false)
                if i == 2 { self?.say("Step aside!") }
            }
        }
    }

    func advanceDeparture(_ now: Double) {
        guard let d = departure else { return }
        // It has gone on its way by itself, for example because of the battery. (It reports a new mode a moment later.)
        if let asked = d.asked, now - asked > 2, autopilot.telemetry.mode?.goesDown == true { return departure = nil }
        switch d.way {
        case .home:
            guard let who = inTheWayHome(now, more: 1) else { return goHome("I see nobody in my way now.") }
            if now < d.until { return rarely("departure", asksForRoom(who), every: 6) }
            departure = nil
            depart(.here, "", d.cause)
        case .here:
            let who = below(now, more: d.isBlocked ? 0.5 : 0)
            departure?.isBlocked = who != nil
            if (who != nil) != d.isBlocked {
                warn(who == nil ? "I see nobody below me now." : "", who)
            } else if who != nil {
                if now - (saidAt["departure"] ?? now) > Rules.warnsAgain { warn("", who) }
            } else if now >= d.until {
                departure = nil
                land("Landing.", d.cause, urgent: false)        // after "Step aside!", not instead of it
            }
        }
    }

    /// Somebody gets in the way while the flight controller flies home. With a low battery it is not disturbed, and the last metres down are
    /// soon over.
    func looksOutOnTheWayHome(_ now: Double) {
        guard let mode = autopilot.telemetry.mode, mode == .smartReturn || mode == .returnToLaunch, !batteryIsLow,
              let s = autopilot.telemetry.state, s.heightAboveGround ?? s.height > 2, inTheWayHome(now) != nil else { return }
        depart(.home, "", .path)
    }

    /// At the end of the way back to the person. When they have asked for it, or for the plan that ends so, they know what comes.
    func landAfterReturn(_ text: String, _ cause: Cause) {
        [.asked, .plan].contains(cause) && below(now) == nil ? land(text, cause) : landHere("I am back.", cause)
    }
}
