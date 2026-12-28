import Foundation

/// Somebody other than the person to film is about. Nothing on the drone sees who is right below it, except for the narrow beam of the height sensor: in the
/// core's own simulation Dragon-S came down past the head of somebody who stood 0.3 m beside that beam, in 20 of 20 flights. So while others are near it
/// stays above everybody's head. The app knows only of people whom the camera has seen.
struct Company {
    /// Somebody who was in the picture, or in the drone's way, may still be near for so long, s.
    static let memory = 30.0
    /// They count from so many pictures within so many seconds on: a single box may be a mistake of the detector.
    static let pictures = 3, within = 1.5
    /// A box that shares more than this with that of the person to film is that person, found twice.
    static let twice = 0.5

    private var seen: [Double] = [], at = -Double.infinity

    /// All the people in one picture, and which of them is the one to film.
    mutating func see(_ people: [Detection], subject: Int?, _ now: Double) {
        let me = subject.flatMap { people[safe: $0] }
        let isAnother = people.indices.contains { i in
            if i == subject { return false }
            if let me { return people[i].overlap(me) < Self.twice }
            // Nobody is known to be the person to film. They may have come back into the picture a moment ago: only their looks tell.
            return people[i].likeness.map { $0.value < Recognition.right } ?? false
        }
        guard isAnother else { return }
        seen = seen.suffix(Self.pictures - 1) + [now]
        if seen.count == Self.pictures, now - seen[0] < Self.within { at = now }
    }

    /// The core keeps clear of somebody.
    mutating func isInTheWay(_ now: Double) { at = now }

    func isNear(_ now: Double) -> Bool { now - at < Self.memory }
}

extension Director {
    static let staysHigh = "Somebody else is near. I stay above head height."

    /// The limits as they are when nobody else is near.
    var ownLimits: CoreConfiguration {
        var own = limits
        own.minHeight = CoreConfiguration(settings.drone).minHeight
        return own
    }

    /// The drone is lower than somebody's head, not only by the ups and downs of its flight.
    private var isLow: Bool { heightAbovePerson ?? .infinity < ShotRequest.aboveHeads - 0.3 }

    /// Others have come. The core lifts the drone above their heads and keeps it there, also when they are out of sight: nobody knows where they have gone.
    func heedCompany(_ now: Double) {
        if command.limits.contains(.bystander) { company.isInTheWay(now) }
        if !state.isInAir { forgetCompany() }
        let stays = state == .flying(.shot) && shot.kind == .stay
        if let end = risesUntil, !stays || now > end || heightAbovePerson ?? .infinity > ShotRequest.aboveHeads - 0.1 {
            risesUntil = nil
            if stays { core.fly(shot.shot(settings.drone, limits), at: now) }
        }
        guard company.isNear(now), !staysUp else { return }
        staysUp = true
        log.write("company", now, ["near": true])
        configureCore()
        let wasLower = shot.height ?? .infinity < ShotRequest.aboveHeads
        if wasLower { shot.height = ShotRequest.aboveHeads }
        guard state.isSteering, departure == nil else { return }
        switch state {
        case .flying(.shot):
            if stays, isLow { send(shot) }
            if wasLower || isLow { say(Self.staysHigh) }
        case .flying(.plan): if isLow || isStepLow { say(Self.staysHigh) }
        case .flying(.returning): if isLow { say(Self.staysHigh) }
        // It stands where the owner has stopped it.
        default: if isLow { say("Somebody else is near, and I am lower than their head. Say “Dragon, higher”, or let me land.") }
        }
    }

    /// Lower again only for something new: what the owner asks for, or the next step of their plan.
    func forgetCompany() {
        guard staysUp, !company.isNear(now) else { return }
        staysUp = false
        log.write("company", now, ["near": false])
        configureCore()
    }

    /// Hands a shot to the core. "Stay there" has no height there: where the drone is too low for it, it goes up first, at the same distance.
    func send(_ r: ShotRequest) {
        let isTooLow = r.kind == .stay && staysUp && isLow
        risesUntil = isTooLow ? now + 10 : nil
        core.fly((isTooLow ? ShotRequest(.keep, height: ShotRequest.aboveHeads) : r).shot(settings.drone, limits), at: now)
    }

    /// The shot as it is flown while others are near, and what to say about that.
    func aboveHeads(_ r: ShotRequest) -> (shot: ShotRequest, note: String) {
        guard staysUp, r.kind == .stay ? isLow : r.height ?? .infinity < ShotRequest.aboveHeads else { return (r, "") }
        var new = r
        if r.kind != .stay { new.height = ShotRequest.aboveHeads }
        return (new, " " + Self.staysHigh)
    }

    /// Some part of the plan's present step is meant to be flown lower than people's heads.
    var isStepLow: Bool {
        switch planStep.flatMap({ plan?.steps[safe: $0] })?.action {
        case let .shot(r)?: return r.height ?? .infinity < ShotRequest.aboveHeads
        case let .path(p)?: return p.points.contains { $0.height < ShotRequest.aboveHeads }
        case .wait?, .comeBack?, nil: return false
        }
    }

    /// What the owner has to know when they want the drone lower than people's heads.
    func lowDown(_ wanted: Double) -> String {
        guard wanted < ShotRequest.aboveHeads - 0.05 else { return "" }
        return " " + (staysUp ? Self.staysHigh : "Nobody else may be near. I do not see who is below me.")
    }
}
