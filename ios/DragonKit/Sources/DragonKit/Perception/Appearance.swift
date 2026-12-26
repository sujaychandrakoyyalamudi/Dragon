import Foundation

/// How much a person in the picture looks like the locked one, from Vision's feature print of the crop.
///
/// Feature prints are vectors; the distance between two crops of the same person varies with pose and light, so the
/// scale is learned from the locked person's own first crops. People look different from behind, so new views are added
/// while the tracker is sure. Without enough knowledge the answer is 0.5, "cannot tell".
public struct AppearanceModel: Sendable {
    static let most = 12, needed = 3

    private var views: [[Float]] = []
    /// Typical distance between two crops of the locked person.
    private var spread: Double?

    public init() {}

    public var isReady: Bool { spread != nil }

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

    /// 0...1; the core never takes a person below 0.25 for the locked one.
    public func score(_ print: [Float]) -> Double {
        guard let spread, spread > 0 else { return 0.5 }
        let ratio = nearest(print) / spread
        guard ratio.isFinite else { return 0.5 }
        // As close as the person's own crops are to each other: 1. Two and a half times as far: 0.
        return ((2.5 - ratio) / 1.5).clamped(0, 1)
    }

    /// A crop that certainly shows the locked person: right after locking, or tracked well with nobody else near.
    public mutating func learn(_ print: [Float]) {
        guard !print.isEmpty, print.allSatisfy(\.isFinite), views.first.map({ $0.count == print.count }) ?? true else { return }
        guard let spread else { return learnSpread(print) }
        let ratio = nearest(print) / spread
        // Worth adding if it is new, but not if it is so different that it may be a mistake.
        guard ratio > 0.8, ratio < 2 else { return }
        views.append(print)
        if views.count > Self.most { views.remove(at: Self.needed) }       // the first ones, made at locking, stay
    }

    private mutating func learnSpread(_ print: [Float]) {
        views.append(print)
        guard views.count >= Self.needed else { return }
        var all: [Double] = []
        for i in views.indices { for j in views.indices where j > i { all.append(Self.distance(views[i], views[j])) } }
        let middle = all.sorted()[all.count / 2]
        // Nearly identical crops (nobody moved) say nothing about the usual spread: keep collecting.
        if middle > 1e-6 { spread = middle } else { views.removeFirst() }
    }

    /// Which of several people is the locked one, if one clearly fits best.
    public func best(_ prints: [[Float]]) -> Int? {
        guard isReady else { return nil }
        let scores = prints.map(score), order = scores.indices.sorted { scores[$0] > scores[$1] }
        guard let first = order.first, scores[first] > 0.5, order.count < 2 || scores[first] - scores[order[1]] > 0.2 else { return nil }
        return first
    }
}
