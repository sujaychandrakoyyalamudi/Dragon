import Foundation

/// Finds the person to film on the ground when nobody has been tapped: the only one in the picture, or the one who raises
/// both arms.
struct SubjectPicker {
    enum Choice: Equatable {
        case only(Int), raisedArms(Int)

        var index: Int {
            switch self {
            case let .only(i), let .raisedArms(i): return i
            }
        }

        var raisedArms: Bool {
            if case .raisedArms = self { return true }
            return false
        }
    }

    /// Seconds a person has to be alone in the picture, or hold up both arms.
    static let alone = 1.0, raised = 1.2, longestGap = 0.5

    private var last: (time: Double, box: Detection)?
    private var since = 0.0
    private var arms: (time: Double, since: Double)?

    /// `raisedArms`: which of the people holds both arms up right now.
    mutating func update(_ people: [Detection], raisedArms: Int?, _ now: Double) -> Choice? {
        if let i = raisedArms, people.indices.contains(i) {
            if let a = arms, now - a.time <= Self.longestGap { arms = (now, a.since) } else { arms = (now, now) }
            if let a = arms, now - a.since >= Self.raised {
                self = SubjectPicker()
                return .raisedArms(i)
            }
        }
        guard people.count == 1, let one = people.first, one.height > 0.08 else {
            if people.count > 1 { last = nil }
            return nil
        }
        // The same person as in the last picture?
        if let l = last, now - l.time <= Self.longestGap, l.box.overlap(one) > 0.2 { last = (now, one) } else { (last, since) = ((now, one), now) }
        return now - since >= Self.alone ? .only(0) : nil
    }
}
