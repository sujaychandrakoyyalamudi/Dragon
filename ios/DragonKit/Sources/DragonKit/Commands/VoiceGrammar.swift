import Foundation

/// Turns recognised speech into a command. Nothing happens without the wake word "Dragon".
public struct VoiceGrammar: Sendable {
    public enum Reading: Equatable, Sendable {
        case command(Intent)
        /// Addressed to the drone, but no known command.
        case unclear
    }

    /// Names of the saved plans.
    public var planNames: [String]
    /// Unit of a number without a unit.
    public var feet: Bool

    public init(planNames: [String] = [], feet: Bool = false) { (self.planNames, self.feet) = (planNames, feet) }

    /// Nil when the text does not address the drone, or nothing has followed the wake word yet.
    public func read(_ text: String) -> Reading? { read(Self.words(text)) }

    // ---------------------------------------------------------------------------------------------- words

    /// What recognisers make of "Dragon".
    private static let wake: Set<String> = ["dragon", "dragons", "dragon's", "dragan", "dragun", "dragoon", "draggin", "dragging", "dragen", "drogon"]

    static func isWake(_ word: String) -> Bool { wake.contains(word) }

    /// Lower-case words without punctuation; "drag on" becomes the wake word.
    static func words(_ text: String) -> [String] {
        var out: [String] = []
        for raw in text.lowercased().replacingOccurrences(of: "’", with: "'").split(whereSeparator: { " \n\t,;:!?\"“”()-–—/".contains($0) }) {
            var word = String(raw)
            while let last = word.last, last == "." || last == "'" { word.removeLast() }
            while let first = word.first, first == "'" { word.removeFirst() }
            // "2m", "10ft"
            if let i = word.firstIndex(where: { !$0.isNumber && $0 != "." }), i != word.startIndex, Self.units[String(word[i...])] != nil {
                out.append(String(word[..<i]))
                word = String(word[i...])
            }
            guard !word.isEmpty else { continue }
            if out.last == "drag", ["on", "in", "an"].contains(word) {
                out[out.count - 1] = "dragon"
            } else {
                out.append(word)
            }
        }
        return out
    }

    private static let units: [String: Double] = {
        var u: [String: Double] = [:]
        for w in ["m", "meter", "meters", "metre", "metres"] { u[w] = 1 }
        for w in ["ft", "foot", "feet"] { u[w] = 0.3048 }
        for w in ["yard", "yards"] { u[w] = 0.9144 }
        return u
    }()

    private static let small: [String: Double] = [
        "zero": 0, "one": 1, "two": 2, "three": 3, "four": 4, "five": 5, "six": 6, "seven": 7, "eight": 8, "nine": 9, "ten": 10, "eleven": 11,
        "twelve": 12, "thirteen": 13, "fourteen": 14, "fifteen": 15, "sixteen": 16, "seventeen": 17, "eighteen": 18, "nineteen": 19,
    ]
    private static let tens: [String: Double] = ["twenty": 20, "thirty": 30, "forty": 40, "fifty": 50, "sixty": 60, "seventy": 70, "eighty": 80, "ninety": 90]

    /// Words that carry no meaning here.
    private static let fillers: Set<String> = [
        "please", "now", "the", "to", "a", "an", "me", "my", "just", "hey", "ok", "okay", "can", "could", "you", "would", "will", "go", "and", "then",
        "so", "uh", "um", "with", "at", "of", "for", "let's", "lets", "want", "i", "it", "by", "do", "some", "bit", "little", "more", "again", "is", "are",
        "from", "about", "right-away", "immediately", "quickly", "shot", "mode",
    ]

    private static let negations: Set<String> = ["don't", "dont", "not", "never", "without"]

    // -------------------------------------------------------------------------------------------- phrases

    private enum Meaning {
        case fixed(Intent)
        case shot(ShotKind)
        case adjust(Adjustment)
    }

    /// Longest phrase wins; among equals the earlier line. Fillers are already gone: "follow me" is "follow".
    private static let phrases: [(words: [String], meaning: Meaning)] = {
        let table: [(Meaning, [String])] = [
            (.fixed(.land), ["land", "landing", "touch down", "set down", "lend"]),
            (.fixed(.stopVideo), ["stop video", "stop recording", "stop filming", "stop record", "stop camera", "end video", "end recording", "cut"]),
            (.fixed(.stop), ["stop", "stop there", "hold", "hold on", "freeze", "halt", "hover", "pause", "wait"]),
            (.fixed(.comeBack(land: nil)), ["come back", "comeback", "come home", "come here", "return", "return home", "come back here", "back home", "get back"]),
            (.fixed(.no), ["no", "nope", "cancel", "abort", "negative", "never mind", "nevermind"]),
            (.fixed(.yes), ["yes", "yeah", "yep", "yes take off", "confirm", "confirmed", "affirmative", "ahead", "sure"]),
            (.fixed(.takeOff), ["take off", "takeoff", "lift off", "liftoff", "launch"]),
            (.fixed(.showTime), ["show time", "showtime", "highlights", "highlight reel"]),
            (.fixed(.carryOn), ["continue", "resume", "carry on", "keep going"]),
            (.fixed(.next), ["next", "next one", "next step", "skip", "skip this"]),
            (.fixed(.panorama), ["panorama", "pano", "panoramic", "take panorama", "panorama photo"]),
            (.fixed(.burst), ["burst", "take burst", "photo burst", "burst photos", "burst photo", "several photos"]),
            (.fixed(.photo), ["photo", "take photo", "picture", "take picture", "selfie", "take selfie", "snapshot"]),
            (.fixed(.startVideo), ["video", "start video", "record", "record video", "recording", "start recording", "film", "start filming", "start camera",
                                   "take video"]),
            (.fixed(.status), ["status", "report", "status report", "battery", "how much battery", "how much battery left", "how far"]),
            (.fixed(.lookAtMe), ["look", "look here", "watch", "camera on"]),
            (.fixed(.playDead), ["play dead"]),
            (.fixed(.slower), ["slower", "slow down", "slow", "not so fast"]),
            (.fixed(.faster), ["faster", "speed up", "quicker", "hurry up"]),
            (.shot(.follow), ["follow", "follow behind", "fly behind"]),
            (.shot(.lead), ["lead", "fly ahead", "fly in front", "in front"]),
            (.shot(.sideLeft), ["side left", "left side", "side on left"]),
            (.shot(.sideRight), ["side right", "right side", "side", "side on right"]),
            (.shot(.orbitLeft), ["orbit left", "circle left", "orbit left side"]),
            (.shot(.orbitRight), ["orbit right", "circle right", "orbit", "circle", "fly around", "circle around", "orbit around"]),
            (.shot(.dronie), ["dronie", "drony", "droney", "dronies", "drone e", "pull away"]),
            (.shot(.rocket), ["rocket", "straight up"]),
            (.shot(.helix), ["helix", "spiral", "felix", "he licks"]),
            (.shot(.topDown), ["above", "top down", "bird's eye", "birds eye", "bird's eye view"]),
            (.shot(.keep), ["keep distance", "keep this distance", "hold distance"]),
            (.shot(.stay), ["stay", "stay there", "stay here", "hold position", "wait there", "tripod"]),
            (.adjust(.closer), ["closer", "come closer", "nearer", "come nearer"]),
            (.adjust(.farther), ["farther", "further", "farther away", "further away", "back up", "back off"]),
            (.adjust(.higher), ["higher", "up", "climb", "rise", "higher up", "fly higher"]),
            (.adjust(.lower), ["lower", "down", "descend", "come down", "lower down", "fly lower"]),
        ]
        return table.flatMap { meaning, list in list.map { ($0.split(separator: " ").map(String.init), meaning) } }
    }()

    // -------------------------------------------------------------------------------------------- reading

    func read(_ words: [String]) -> Reading? {
        guard let i = words.lastIndex(where: Self.isWake) else { return nil }
        let after = Array(words[(i + 1)...])
        if after.isEmpty {
            // "Stop, Dragon!"
            guard let r = command(Array(words[..<i].suffix(2))), case let .command(intent) = r, [.stop, .land, .comeBack(land: nil)].contains(intent)
            else { return nil }
            return r
        }
        return command(after) ?? .unclear
    }

    private func command(_ all: [String]) -> Reading? {
        if all == ["go"] { return .command(.yes) }
        if let plan = plan(all) { return plan }
        guard !all.contains(where: Self.negations.contains) || all.starts(with: ["not", "so"]) else { return .unclear }
        let (rest, numbers) = Self.numbers(all, feet: feet)
        let words = rest.filter { !Self.fillers.contains($0) }

        // "ceiling six metres", "distance eight metres", "height five metres", "eight metres away"
        let distance = numbers.first?.metres
        if let distance, words.count <= 3, words.contains(where: ["ceiling", "ceilings", "sealing"].contains) { return .command(.ceiling(distance)) }
        if let distance, words.count <= 2 {
            if words.contains("distance") || words == ["away"] || words == ["apart"] { return .command(.station(distance: distance, height: nil)) }
            if words.contains("height") || words.contains("altitude") || words == ["high"] { return .command(.station(distance: nil, height: distance)) }
        }
        var best: (length: Int, meaning: Meaning)?
        for (phrase, meaning) in Self.phrases where phrase.count > best?.length ?? 0 {
            let n = phrase.count
            guard n <= words.count, (0...(words.count - n)).contains(where: { Array(words[$0..<($0 + n)]) == phrase }) else { continue }
            best = (n, meaning)
        }
        guard let best else { return .unclear }
        let spare = words.count - best.length
        switch best.meaning {
        case let .fixed(intent):
            if case .comeBack = intent, words.contains(where: ["land", "landing"].contains) { return .command(.comeBack(land: true)) }
            // A whole sentence is talk, not a command. "Stop" counts even so.
            guard spare <= 2 || intent == .stop else { return .unclear }
            if intent == .land, words.contains(where: ["back", "return"].contains) { return .command(.comeBack(land: true)) }
            return .command(intent)
        case let .shot(kind):
            guard spare <= 2 else { return .unclear }
            return .command(.shot(ShotRequest(kind, distance: kind == .stay ? nil : distance)))
        case let .adjust(a):
            guard spare <= 2 else { return .unclear }
            return .command(.adjust(a, distance))
        }
    }

    /// "Fly plan <name>": the name may be misheard a little.
    private func plan(_ words: [String]) -> Reading? {
        guard let i = words.firstIndex(where: { ["plan", "plans", "mission"].contains($0) }), i <= 3 else { return nil }
        let asked = words[(i + 1)...].joined()
        guard !asked.isEmpty else { return .unclear }
        let scored = planNames.map { name -> (name: String, distance: Int) in
            (name, Self.editDistance(Array(Self.words(name).joined()), Array(asked)))
        }.sorted { $0.distance < $1.distance }
        guard let first = scored.first, first.distance <= max(1, asked.count / 3), scored.count < 2 || scored[1].distance > first.distance
        else { return .unclear }
        return .command(.flyPlan(first.name))
    }

    static func editDistance(_ a: [Character], _ b: [Character]) -> Int {
        var row = Array(0...b.count)
        for (i, x) in a.enumerated() {
            var diagonal = row[0]
            row[0] = i + 1
            for (j, y) in b.enumerated() {
                let old = row[j + 1]
                row[j + 1] = min(old + 1, row[j] + 1, diagonal + (x == y ? 0 : 1))
                diagonal = old
            }
        }
        return row[b.count]
    }

    /// Takes numbers with their units out of the words.
    static func numbers(_ words: [String], feet: Bool) -> (rest: [String], numbers: [(metres: Double, hasUnit: Bool)]) {
        var rest: [String] = [], found: [(Double, Bool)] = [], i = 0
        while i < words.count {
            guard case (var value, let used)? = number(words[i...]) else {
                rest.append(words[i])
                i += 1
                continue
            }
            i += used
            var unit: Double?
            if i < words.count, let u = units[words[i]] { (unit, i) = (u, i + 1) }
            // "five and a half", also "five metres and a half"
            if words[i...].starts(with: ["and", "a", "half"]) { (value, i) = (value + 0.5, i + 3) }
            if unit == nil, i < words.count, let u = units[words[i]] { (unit, i) = (u, i + 1) }
            // "a" and "one" without a unit are words: "next one", "a photo".
            if unit == nil, used == 1, ["a", "an", "one", "half"].contains(words[i - 1]) {
                rest.append(words[i - 1])
                continue
            }
            found.append((value * (unit ?? (feet ? 0.3048 : 1)), unit != nil))
        }
        return (rest, found)
    }

    private static func number(_ w: ArraySlice<String>) -> (Double, Int)? {
        let words = Array(w.prefix(6))
        guard let first = words.first else { return nil }
        if let v = Double(first), v.isFinite, first.first?.isNumber == true { return (v, 1) }
        if first == "a" || first == "an" { return words.count > 1 && units[words[1]] != nil ? (1, 1) : nil }
        if first == "half" { return words.count > 2 && units[words[2]] != nil && words[1] == "a" ? (0.5, 2) : units[words.count > 1 ? words[1] : ""] != nil ? (0.5, 1) : nil }
        var value = 0.0, used = 0
        if let t = tens[first] {
            (value, used) = (t, 1)
            if words.count > 1, let s = small[words[1]], s >= 1, s < 10 { (value, used) = (t + s, 2) }
        } else if let s = small[first] {
            (value, used) = (s, 1)
            if words.count > 1, words[1] == "hundred" { (value, used) = (s * 100, 2) }
        } else {
            return nil
        }
        // "two point five"
        if words.count > used + 1, words[used] == "point", let d = small[words[used + 1]], d < 10 { (value, used) = (value + d / 10, used + 2) }
        return (value, used)
    }
}

/// Follows the growing text of a running speech recognition and gives every command once.
///
/// A recogniser sends the same sentence again and again while it grows. A command counts when the text has rested for a
/// moment ("stop" may still become "stop the video") or when the recogniser says that the sentence is final.
public struct TranscriptTracker: Sendable {
    public var grammar: VoiceGrammar
    /// Rest before a command counts, s.
    static let urgentRest = 0.35, normalRest = 0.8
    /// After the wake word a command has to follow within this time, s.
    static let attention = 6.0

    private var words: [String] = []
    private var handled = 0
    private var changed = -Double.infinity
    private var addressed: Double?

    public init(_ grammar: VoiceGrammar) { self.grammar = grammar }

    /// The recogniser's text so far.
    public mutating func update(_ text: String, final: Bool, _ now: Double) -> VoiceGrammar.Reading? {
        let new = VoiceGrammar.words(text)
        if new != words {
            handled = min(handled, new.count)
            words = new
            changed = now
        }
        let open = Array(words.dropFirst(handled))
        if open.contains(where: VoiceGrammar.isWake) {
            if addressed == nil { addressed = now }
        } else {
            addressed = nil
        }
        defer { if final { reset() } }
        return final ? grammar.read(open) : tick(now)
    }

    /// Call a few times a second.
    public mutating func tick(_ now: Double) -> VoiceGrammar.Reading? {
        guard let since = addressed else { return nil }
        let open = Array(words.dropFirst(handled))
        guard case let .command(intent)? = grammar.read(open) else {
            if now - since > Self.attention { take() }
            return nil
        }
        guard now - changed >= (intent.isUrgent ? Self.urgentRest : Self.normalRest) else { return nil }
        take()
        return .command(intent)
    }

    private mutating func take() { (handled, addressed) = (words.count, nil) }

    /// For a new recognition request.
    public mutating func reset() { (words, handled, changed, addressed) = ([], 0, -.infinity, nil) }
}

/// The app's own voice can come back through the microphone, and some of its sentences contain a command: "Say: Dragon, yes".
/// What it has proposed itself does not count as said by a person until its voice has faded away.
public struct OwnVoice: Sendable {
    /// So long after its last word the recogniser may still deliver it, s.
    static let echo = 1.5

    private var proposed: [Intent] = [], until = -Double.infinity

    public init() {}

    /// The app begins to say this.
    public mutating func begins(_ text: String, _ grammar: VoiceGrammar) {
        let words = VoiceGrammar.words(text)
        var found: [Intent] = []
        for i in words.indices where VoiceGrammar.isWake(words[i]) {
            // The recogniser may stop at any word.
            for end in (i + 1)...words.count { if case let .command(c)? = grammar.read(Array(words[i..<end])) { found.append(c) } }
        }
        if !found.isEmpty { (proposed, until) = (found, .infinity) }
    }

    /// It has finished its sentence, or was interrupted.
    public mutating func ends(_ now: Double) { if until == .infinity { until = now + Self.echo } }

    /// "Stop" and "land" always count, and so does "take off": the app asks back before it does that.
    public func covers(_ intent: Intent, _ now: Double) -> Bool { now < until && !intent.isUrgent && intent != .takeOff && proposed.contains(intent) }
}
