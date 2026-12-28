import Foundation

/// Does the comparison of looks tell the person to film from others: this person, in today's clothes and light, on this phone? Without it the core takes
/// somebody else for them far more often, and while it follows the wrong one it does not know where the right one is. So as long as that is not shown the
/// drone stays in one place and only turns its camera.
///
/// None of these numbers has been tried with real pictures yet.
struct Recognition {
    /// Shown by so many comparisons in a row, within so many seconds: the person has at least `right`, and everybody else in the picture less than `wrong`.
    static let row = 10, within = 3.0, right = 0.6, wrong = 0.4
    /// The app waits so long for that before the start, s.
    static let patience = 10.0
    /// Disproved when the person has been in sight for so long, s, without `again` right comparisons in a row: a single one may be chance. Missed for
    /// `blink` is in sight.
    static let stretch = 20.0, again = 5, blink = 0.5
    /// In the air the drone then waits for so many calm seconds, but not longer than `hurry`.
    static let calm = 1.0, hurry = 10.0

    private(set) var works = false
    /// Times of the latest comparisons that were right, without a wrong one among them.
    private var row: [Double] = []
    /// How many in a row were right about the person, whatever they say about others, and when the last of them was.
    private var good = 0, goodAt = -Double.infinity
    /// When the person came into sight, or was certainly themselves last. And the last picture that shows them.
    private var since = -Double.infinity, seen = -Double.infinity

    /// A picture that shows the person. `likeness`: what comparing them in it has said, nil = they were not compared. `others`: the most that anybody else
    /// has. `counts`: they stand where the drone should know them.
    mutating func see(_ likeness: Double?, others: Double?, counts: Bool, _ time: Double) {
        if time - seen > Self.blink { (row, good, since) = ([], 0, time) }
        seen = time
        if let likeness {
            let isGood = likeness >= Self.right, isRight = isGood && others ?? 0 < Self.wrong
            if !isGood { good = 0 }
            if !isRight { row = [] }
            if isGood, time - goodAt >= Looks.apart {
                (good, goodAt) = (good + 1, time)
                if good >= Self.again { since = time }
                if isRight { row = row.suffix(Self.row - 1) + [time] }
            }
        }
        if !counts { row = [] }
        works = works ? time - since <= Self.stretch : row.count == Self.row && time - row[0] <= Self.within
    }
}

extension ShotKind {
    /// The drone moves with the person, or away from them.
    var movesAlong: Bool { self != .stay }
}

extension Mission {
    /// The core has to know the person again when they have been out of sight.
    var needsLooks: Bool {
        switch self {
        case .hop: return false
        case let .shot(r): return r.kind.movesAlong
        case .plan: return true
        }
    }
}

extension Director {
    /// The comparison has had its time. The drone will keep its place, whoever it takes for the person.
    func startWithoutLooks() {
        withoutLooks = true
        if mission.needsLooks { mission = .shot(ShotRequest(.stay)) }
        log.write("looks", now, ["works": false])
        say("I cannot tell you apart from others well enough today. I will stay in one place.")
    }

    /// False, and says so, when the owner wants the drone to move with them and it does not know them well enough.
    func knowsWell(for intent: Intent) -> Bool {
        let moves: Bool
        switch intent {
        case let .shot(r): moves = r.kind.movesAlong
        case .adjust, .station, .showTime, .flyPlan: moves = true
        case .carryOn: moves = interrupted == .plan && plan != nil || state != .flying(.shot) && state != .flying(.plan) && shot.kind.movesAlong
        default: moves = false
        }
        guard moves, isLocked, !recognition.works else { return true }
        say("I cannot tell you apart from others well enough for that.")
        return false
    }

    /// The comparison has stopped to tell the person from others. The drone stops moving with them, but not while it gives way to something.
    func stopMovingAlong(_ now: Double) {
        let moves = state == .flying(.plan) || state == .flying(.shot) && shot.kind.movesAlong, doubts = moves && isLocked && !recognition.works
        let isBusy = command.limits.contains(.bystander) || distance ?? .infinity < limits.minDistance || core.mission.nearestObstacle ?? .infinity < limits.gap
        let waits = watches.time(.looks, doubts, now), calm = watches.time(.calm, doubts && !isBusy, now)
        guard calm > Recognition.calm || waits > Recognition.hurry else { return }
        log.write("looks", now, ["works": false])
        fly(ShotRequest(.stay), announced: "I cannot tell you apart from others well enough any more. I stay in one place.")
    }
}
