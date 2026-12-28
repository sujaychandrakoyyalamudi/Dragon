import Foundation

/// How much a person in the picture looks like the locked one, from Vision's feature print of the crop.
///
/// Feature prints are vectors; the distance between two crops of the same person varies with pose and light, so the
/// scale is learned from the locked person's own crops. People look different from behind, so new views are added
/// while it is certainly them. Without enough knowledge the answer is 0.5, "cannot tell".
public struct AppearanceModel: Sendable {
    static let most = 12, needed = 3, remembered = 100

    private var views: [[Float]] = []
    /// Typical distance between two of the first crops, made while the person stood in front of the drone.
    private var first: Double?
    /// How far the latest crops that certainly showed the person were from the nearest known view.
    private var usual: [Double] = []

    public init() {}

    public var isReady: Bool { first != nil }

    /// What counts as close. The middle one of the latest distances does not grow when the person turns round now and then.
    private var spread: Double? { first.map { max($0, usual.count < 5 ? 0 : usual.sorted()[usual.count / 2]) } }

    static func distance(_ a: [Float], _ b: [Float]) -> Double {
        guard a.count == b.count, !a.isEmpty else { return .infinity }
        var sum = 0.0
        for i in a.indices {
            let d = Double(a[i] - b[i])
            sum += d * d
        }
        return sum.squareRoot()
    }

    private func nearest(_ print: [Float]) -> Double { views.map { Self.distance($0, print) }.min() ?? .infinity }

    /// Nothing at all has been learned.
    public var isEmpty: Bool { views.isEmpty }

    /// 0...1. For the core 0.6 and more means that it is the person, and less than 0.4 that it is somebody else.
    public func score(_ print: [Float]) -> Double {
        guard let spread, spread > 0 else { return 0.5 }
        let ratio = nearest(print) / spread
        guard ratio.isFinite else { return 0.5 }
        // As close as the person's own crops usually are: 1. Two and a half times as far: 0.
        return ((2.5 - ratio) / 1.5).clamped(0, 1)
    }

    /// A crop that certainly shows the locked person.
    public mutating func learn(_ print: [Float]) {
        guard !print.isEmpty, print.allSatisfy(\.isFinite), views.first.map({ $0.count == print.count }) ?? true else { return }
        guard let spread else { return learnFirst(print) }
        let near = nearest(print)
        usual = usual.suffix(Self.remembered - 1) + [near]
        guard near > 1.3 * spread else { return }        // nothing new
        views.append(print)
        // The person should be known from all sides. So the view goes that is most like another; the first ones, made at locking, stay.
        func closest(_ i: Int) -> Double { views.indices.filter { $0 != i }.map { Self.distance(views[$0], views[i]) }.min() ?? .infinity }
        if views.count > Self.most, let i = (Self.needed..<views.count).map({ ($0, closest($0)) }).min(by: { $0.1 < $1.1 })?.0 { views.remove(at: i) }
    }

    private mutating func learnFirst(_ print: [Float]) {
        views.append(print)
        guard views.count >= Self.needed else { return }
        var all: [Double] = []
        for i in views.indices { for j in views.indices where j > i { all.append(Self.distance(views[i], views[j])) } }
        let middle = all.sorted()[all.count / 2]
        // Nearly identical crops (nobody moved) say nothing about the usual spread: keep collecting.
        if middle > 1e-6 { first = middle } else { views.removeFirst() }
    }
}

/// Gives everybody in the pictures their likeness to the person to film. Without one, the core takes the only person that it sees for the one that
/// it is looking for, whoever that is.
///
/// Whoever was not in the picture before is compared at once, and everybody again and again: for some seconds after a gap the core gives somebody up who
/// looks wrong. In between the last result goes along with its person from picture to picture. Were it left out there, the core would take the person in
/// every picture with scores, and somebody beside them in the others. So only somebody who has never been compared goes without a score.
public struct Looks: Sendable {
    /// Most seconds from one comparison to the next, and while the person is followed alone and without a gap. A result older than `seldom` is none.
    static let often = 0.2, seldom = 1.0
    /// How long after a gap the core may give somebody up, s.
    static let watched = 12.0
    /// So many comparisons in a row must be right after a gap, with so much on average, before the app learns more about the person's looks. A single one may
    /// be right by chance, and a stranger whose looks have been learned looks right for ever.
    static let row = 10, known = 0.8
    /// Pictures that follow each other sooner than this say the same, s: two right comparisons in them count as one.
    static let apart = 0.1
    /// So many people are compared in one picture. If there are more, the one at the place where the person should be is among them every time.
    static let most = 4
    /// The boxes of one person in two pictures in a row overlap by more than this.
    static let same = 0.3
    /// The detector may miss somebody for so long, s. If nobody else has been near them for the time `alone`, it is still them. And so long may it take
    /// from one picture to the next, or the detector miss somebody who stands before a drone on the ground, for example while they turn round.
    static let blink = 0.25, alone = 1.0, pause = 0.5
    /// Nearer than so many body heights somebody could take the person's place meanwhile.
    static let near = 1.5
    /// Whoever is less than so many times as tall in the picture as the person stands far behind them. They cannot be mixed up, nor hide them.
    static let far = 0.5
    /// "Cannot tell": the least for the person, as long as nobody else can be meant.
    static let unsure = 0.5
    /// From here on it is them.
    static let right = 0.6

    private var model = AppearanceModel(), lock: Int?
    /// The pictures of the time `alone`; the core's answer to one of them may come after the next one. `scores`: what the comparisons have said; the
    /// core may be told more.
    private var pictures: [(time: Double, people: [Detection], scores: [Likeness?], prints: [Int: [Float]])] = []
    /// Whom the core follows: without a gap since when, seen last when, how tall in the picture, the latest comparisons if all of them were right, and
    /// whether that is certainly the person to film.
    private var followed: (since: Double, last: Double, height: Double, row: [Likeness], isCertain: Bool)?
    /// Times of pictures: the last one in which people were compared, that shows two of them who can be mixed up, and that the core has answered.
    private var comparedAt = -Double.infinity, othersAt = -Double.infinity, answeredAt = -Double.infinity
    /// Somebody waits for the result of the next comparisons. The drone stands on the ground, and the person stands before it.
    private var isUrgent = false, isStill = false

    public init() {}

    /// Puts the scores into a new picture; without them if the person's looks are not known yet. `expected`: where in it the person should be.
    /// `describe` makes the print of one of the people; nil = it cannot.
    public mutating func score(_ people: inout [Detection], _ time: Double, expected: (x: Double, y: Double)?, describe: (Int) -> [Float]?) {
        let last = pictures.last
        pictures.removeAll { time - $0.time > Self.alone }
        var scores = people.map { result(of: $0, people, time) }
        let least = Self.far * (followed?.height ?? 0)
        let e = expected ?? (0, 0), away = people.map { hypot($0.centre.x - e.x, $0.centre.y - e.y) }
        let large = people.indices.filter { people[$0].height >= least }
        if let i = large.min(by: { away[$0] < away[$1] }), case let me = people[i], large.contains(where: {
            $0 != i && abs(people[$0].centre.x - me.centre.x) < Self.near * max(people[$0].height, me.height)
        }) { othersAt = time }
        let isCertain = followed?.isCertain ?? false && isSame(time), steady = followed.map { time - $0.since } ?? 0
        let isCalm = isCertain && steady >= Self.watched && people.count == 1 && scores[0]?.value ?? 0 > Self.right && !isUrgent
        // The next picture may be too late.
        let isDue = time + min(time - (last?.time ?? time), Self.often) - comparedAt > (isCalm ? Self.seldom : Self.often) + 1e-3
        if isDue, !people.isEmpty { comparedAt = time }
        var prints: [Int: [Float]] = [:]
        for i in inTurn(people.indices, away, scores.map { $0?.time }).prefix(Self.most) where isDue || model.isReady && scores[i] == nil {
            guard let print = describe(i) else { continue }
            prints[i] = print
            if model.isReady { scores[i] = Likeness(model.score(print), time) }
        }
        pictures.append((time, people, scores, prints))
        for i in people.indices {
            guard let score = scores[i] else { continue }
            people[i].likeness = score
            // Turning round makes a person look like a stranger. As long as nobody else can be meant, that must not end the tracking.
            people[i].appearance = isCertain && expected != nil && isAlone(i, people, away) ? max(score.value, Self.unsure) : score.value
        }
    }

    /// What the last comparison has said about one of the people. It stays with them as long as it is clear who they are, and not for ever.
    private func result(of one: Detection, _ people: [Detection], _ time: Double) -> Likeness? {
        guard let last = pictures.last, time - last.time <= Self.pause,
              case let fitting = last.people.indices.filter({ last.people[$0].overlap(one) > Self.same }), fitting.count == 1,
              case let old = last.people[fitting[0]], people.filter({ $0.overlap(old) > Self.same }).count == 1,
              let result = last.scores[fitting[0]], time - result.time <= Self.seldom else { return nil }
        // Whoever has touched them during the last second and is missing now may be the one who is left.
        func touching(_ all: [Detection]) -> Int { all.filter { $0.overlap(old) > 0 }.count }
        return pictures.allSatisfy { touching($0.people) <= touching(people) } ? result : nil
    }

    /// The one nearest to the place where the person should be, then the others: whoever was never compared first, then whose result is oldest.
    private func inTurn(_ people: Range<Int>, _ away: [Double], _ compared: [Double?]) -> [Int] {
        guard let first = people.min(by: { away[$0] < away[$1] }) else { return [] }
        return [first] + people.filter { $0 != first }.sorted {
            let a = compared[$0] ?? -.infinity, b = compared[$1] ?? -.infinity
            return a == b ? away[$0] < away[$1] : a < b
        }
    }

    /// Whom the core follows was in the last picture that it has answered, or was missed for a moment in which nobody else can have taken their place.
    private func isSame(_ time: Double) -> Bool {
        guard let last = followed?.last else { return false }
        return last >= answeredAt && time - last <= Self.pause || time - last <= (isStill ? Self.pause : Self.blink) && time - othersAt > Self.alone
    }

    /// By far the nearest to the place where the person should be.
    private func isAlone(_ i: Int, _ people: [Detection], _ away: [Double]) -> Bool {
        away[i] < people[i].height && people.indices.allSatisfy {
            $0 == i || people[$0].height < Self.far * people[i].height || away[$0] > 2 * away[i] && people[$0].overlap(people[i]) == 0
        }
    }

    /// What the core has made of the picture that was taken at `time`: which of the people is the one to film. `lock` counts how often somebody
    /// has been chosen. `isUrgent`: compare as often as after a gap. `isStill`: the drone stands on the ground.
    public mutating func learn(_ time: Double, lock: Int, subject: Int?, _ status: TrackStatus, isUrgent: Bool = false, isStill: Bool = false) {
        self.isStill = isStill
        let isSame = isSame(time)
        if status == .idle || lock != self.lock { self = Looks() }
        (self.lock, self.isUrgent, self.isStill, answeredAt) = (status == .idle ? nil : lock, isUrgent, isStill, time)
        guard status == .tracking, let i = subject, let p = pictures.last(where: { $0.time == time }), let me = p.people[safe: i] else { return }
        // Two people close together: from now on it may be the other one.
        guard p.people.indices.allSatisfy({ $0 == i || p.people[$0].height < Self.far * me.height || p.people[$0].overlap(me) == 0 }) else { return followed = nil }
        // Too little is known yet to recognise anybody by: begin again with whom the core follows now.
        if !isSame, !model.isReady { model = AppearanceModel() }
        let print = p.prints[i]
        var row = isSame ? followed?.row ?? [] : []
        if model.isReady, let print, case let score = model.score(print), score < Self.right || time - (row.last?.time ?? 0) >= Self.apart {
            row = score >= Self.right ? row.suffix(Self.row - 1) + [Likeness(score, time)] : []
        }
        // Whoever has just been chosen is the person.
        let isCertain = isSame && followed?.isCertain ?? false || model.isEmpty || row.count == Self.row && row.map(\.value).reduce(0, +) >= Double(Self.row) * Self.known
        followed = (isSame ? followed?.since ?? time : time, time, me.height, row, isCertain)
        if isCertain, let print { model.learn(print) }
    }
}
