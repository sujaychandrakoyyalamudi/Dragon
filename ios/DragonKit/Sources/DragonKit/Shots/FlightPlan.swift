import Foundation

/// A flight planned at home: steps that are flown one after the other.
public struct FlightPlan: Codable, Equatable, Identifiable, Sendable {
    public var id: UUID
    public var name: String
    public var steps: [PlanStep]

    public init(id: UUID = UUID(), name: String, steps: [PlanStep]) { (self.id, self.name, self.steps) = (id, name, steps) }
}

public struct PlanStep: Codable, Equatable, Identifiable, Sendable {
    public enum Action: Codable, Equatable, Sendable {
        case shot(ShotRequest)
        case path(PlanPath)
        case wait
        case comeBack
    }

    /// What the camera does during the step.
    public enum Recording: String, Codable, CaseIterable, Sendable { case nothing, video, photos }

    public var id: UUID
    public var action: Action
    /// Length of a shot or a wait. Moves such as the dronie have their own length and need none.
    public var seconds: Double?
    public var recording: Recording

    public init(id: UUID = UUID(), _ action: Action, seconds: Double? = nil, recording: Recording = .video) {
        (self.id, self.action, self.seconds, self.recording) = (id, action, seconds, recording)
    }

    public var title: String {
        switch action {
        case let .shot(s): return s.kind.title
        case let .path(p): return "Fly a path (\(p.points.count) points)"
        case .wait: return "Wait"
        case .comeBack: return "Come back"
        }
    }
}

/// A line drawn on the map.
public struct PlanPath: Codable, Equatable, Sendable {
    public struct Point: Codable, Equatable, Sendable {
        public var place: GeoPoint
        /// Above the take-off point, m.
        public var height: Double

        public init(_ place: GeoPoint, height: Double) { (self.place, self.height) = (place, height) }
    }

    public enum Aim: Codable, Equatable, Sendable {
        case person, ahead
        case point(Point)
    }

    public var points: [Point]
    /// m/s
    public var speed: Double
    public var aim: Aim

    public init(points: [Point], speed: Double, aim: Aim = .person) { (self.points, self.speed, self.aim) = (points, speed, aim) }
}

/// Something about a plan that the person should know, in plain words.
public struct PlanProblem: Equatable, Sendable {
    /// Index of the step; nil = the plan as a whole.
    public var step: Int?
    /// False: only a hint.
    public var blocks: Bool
    public var text: String
}

extension FlightPlan {
    static let maxItems = 64, maxPoints = 512

    /// Minutes in the air with a full pack (hover time of the sizing model) of which a plan may use at most 60 %:
    /// wind, manoeuvres and the way back need the rest.
    static func endurance(_ drone: Drone, _ battery: BatteryType) -> Double {
        switch (drone, battery) {
        case (.small, .liion): return 10.7
        case (.small, .lipo): return 5.2
        case (.large, .liion): return 19.5
        case (.large, .lipo): return 10.7
        }
    }
    static let usableShare = 0.6

    /// Estimated length in seconds. Steps between stations and the return are allowed for with a fixed time.
    public func duration(_ drone: Drone) -> Double {
        steps.reduce(0) { total, step in
            switch step.action {
            case let .shot(s): return total + 4 + (step.seconds ?? s.duration(drone) ?? 0)
            case .wait: return total + (step.seconds ?? 0)
            case .comeBack: return total + 15
            case let .path(p):
                guard let first = p.points.first else { return total }
                let frame = LocalFrame(origin: first.place)
                let length = zip(p.points, p.points.dropFirst()).reduce(0.0) {
                    $0 + hypot(hypot(frame.north($1.1.place) - frame.north($1.0.place), frame.east($1.1.place) - frame.east($1.0.place)),
                               $1.1.height - $1.0.height)
                }
                return total + 10 + length / max(p.speed, 0.1)
            }
        }
    }

    /// Everything that keeps the plan from being flown, and hints. `takeOff` is known only in the field; without it the
    /// distances from the take-off point are not checked.
    public func problems(drone: Drone, battery: BatteryType, limits: CoreConfiguration, takeOff: GeoPoint?) -> [PlanProblem] {
        var out: [PlanProblem] = []
        func stop(_ step: Int?, _ text: String) { out.append(PlanProblem(step: step, blocks: true, text: text)) }
        func hint(_ step: Int?, _ text: String) { out.append(PlanProblem(step: step, blocks: false, text: text)) }
        func m(_ x: Double) -> String { String(format: x < 10 && x != x.rounded() ? "%.1f m" : "%.0f m", x) }

        if name.trimmingCharacters(in: .whitespaces).isEmpty { stop(nil, "Give the plan a name, so that you can ask for it.") }
        if steps.isEmpty { stop(nil, "The plan has no steps yet.") }
        if steps.count > Self.maxItems { stop(nil, "The plan has \(steps.count) steps; \(Self.maxItems) are possible.") }
        for (i, step) in steps.enumerated() {
            if let s = step.seconds, !(s.isFinite && s >= 2 && s <= 600) { stop(i, "The time must be between 2 seconds and 10 minutes.") }
            switch step.action {
            case let .shot(s):
                if !s.kind.isMove, step.seconds == nil { stop(i, "“\(s.kind.title)” needs a time.") }
                if let d = s.distance, !(d >= limits.closestStation && d <= limits.maxDistance) {
                    stop(i, "The distance must be between \(m((limits.closestStation * 10).rounded(.up) / 10)) and \(m(limits.maxDistance)) for \(drone.name).")
                }
                if let h = s.height, !(h >= limits.minHeight && h <= limits.maxHeight) {
                    stop(i, "The height must be between \(m(limits.minHeight)) and \(m(limits.maxHeight)) for \(drone.name).")
                }
                if s.speed(drone, limits) > limits.maxSpeed { hint(i, "\(drone.name) cannot fly this that fast; it will fly slower than asked.") }
            case .wait:
                if step.seconds == nil { stop(i, "“Wait” needs a time.") }
            case .comeBack:
                if i != steps.count - 1 { stop(i, "“Come back” ends the plan, so it can only be the last step.") }
            case let .path(p): check(p, i, limits, takeOff, stop, hint, m)
            }
        }
        if steps.reduce(0, { $0 + ($1.pathPoints?.count ?? 0) }) > Self.maxPoints { stop(nil, "The paths have more than \(Self.maxPoints) points.") }
        let usable = Self.endurance(drone, battery) * Self.usableShare * 60, needed = duration(drone)
        if needed > usable {
            stop(nil, String(format: "The plan takes about %.0f minutes. This battery is good for %.0f minutes with a reserve for the way back.",
                             needed / 60, usable / 60))
        }
        if let last = steps.last, last.action != .comeBack { hint(nil, "After the last step the drone waits in the air until you say what to do.") }
        return out
    }

    private func check(_ p: PlanPath, _ i: Int, _ limits: CoreConfiguration, _ takeOff: GeoPoint?, _ stop: (Int?, String) -> Void,
                       _ hint: (Int?, String) -> Void, _ m: (Double) -> String) {
        if p.points.isEmpty { return stop(i, "The path has no points yet.") }
        if !(p.speed.isFinite && p.speed >= 0.5 && p.speed <= limits.maxSpeed) {
            stop(i, "The speed must be between 0.5 and \(String(format: "%.0f", limits.maxSpeed)) metres per second.")
        }
        var targets = p.points
        if case let .point(target) = p.aim { targets.append(target) }
        guard targets.allSatisfy({ $0.place.isValid && $0.height.isFinite }) else { return stop(i, "A point of the path is not a place on the map.") }
        // 2 m: the lowest a path may be, because the ground may rise.
        if let low = p.points.first(where: { $0.height < 2 }) {
            stop(i, "A point is \(m(low.height)) above the take-off point; at least 2 m are needed.")
        }
        if let high = p.points.first(where: { $0.height > limits.ceiling }) {
            stop(i, "A point is \(m(high.height)) above the take-off point; the limit is \(m(limits.ceiling)).")
        }
        if let takeOff {
            let frame = LocalFrame(origin: takeOff)
            let far = p.points.map { hypot(frame.north($0.place), frame.east($0.place)) }.max() ?? 0
            if far > limits.maxRadius { stop(i, "A point is \(m(far)) from the take-off point; the limit is \(m(limits.maxRadius)).") }
        } else {
            let frame = LocalFrame(origin: p.points[0].place)
            let span = p.points.map { hypot(frame.north($0.place), frame.east($0.place)) }.max() ?? 0
            if span > 2 * limits.maxRadius { stop(i, "The path is wider than the \(m(limits.maxRadius)) around the take-off point allow.") }
        }
        hint(i, "Heights count from the take-off point. If the ground rises along the path, add its height. Trees and wires are not on the map.")
    }

    /// The plan as the core flies it, one item per step. `datum` is the place of the take-off point.
    public func items(_ drone: Drone, _ limits: CoreConfiguration, datum: GeoPoint) -> [PlanItem] {
        let frame = LocalFrame(origin: datum)
        func point(_ p: PlanPath.Point) -> Vec3 { Vec3(frame.north(p.place), frame.east(p.place), -p.height) }
        return steps.enumerated().map { i, step in
            let tag = Int32(i)
            switch step.action {
            case let .shot(s): return PlanItem(.shot(s.shot(drone, limits), duration: step.seconds ?? s.duration(drone) ?? 10), tag: tag)
            case .wait: return PlanItem(.wait(step.seconds ?? 10), tag: tag)
            case .comeBack: return PlanItem(.comeBack, tag: tag)
            case let .path(p):
                let aim: PlanItem.Aim
                switch p.aim {
                case .person: aim = .person
                case .ahead: aim = .ahead
                case let .point(target): aim = .point(point(target))
                }
                return PlanItem(.path(p.points.map(point), relativeToPerson: false, speed: p.speed, aim: aim), tag: tag)
            }
        }
    }

    /// Dronie, once round, follow, rocket, come back: the plan behind "show time".
    public static func showTime(_ drone: Drone) -> FlightPlan {
        let turn = 2 * .pi / (drone == .small ? 0.2 : 0.15)
        return FlightPlan(id: UUID(uuid: (0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, drone == .small ? 1 : 2)), name: "Show time", steps: [
            PlanStep(.shot(ShotRequest(.dronie))),
            PlanStep(.shot(ShotRequest(.orbitRight)), seconds: turn),
            PlanStep(.shot(ShotRequest(.follow)), seconds: 25),
            PlanStep(.shot(ShotRequest(.rocket))),
            PlanStep(.comeBack),
        ])
    }
}

extension PlanStep {
    var pathPoints: [PlanPath.Point]? {
        if case let .path(p) = action { return p.points }
        return nil
    }
}

/// Saved plans: one JSON file each.
public struct PlanStore {
    public let folder: URL

    public init(folder: URL) { self.folder = folder }

    /// All plans that can be read, by name.
    public func load() -> [FlightPlan] {
        let files = (try? FileManager.default.contentsOfDirectory(at: folder, includingPropertiesForKeys: nil)) ?? []
        return files.filter { $0.pathExtension == "json" }.compactMap { file in
            (try? Data(contentsOf: file)).flatMap { try? JSONDecoder().decode(FlightPlan.self, from: $0) }
        }.sorted { ($0.name.lowercased(), $0.id.uuidString) < ($1.name.lowercased(), $1.id.uuidString) }
    }

    public func save(_ plan: FlightPlan) throws {
        try FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted, .sortedKeys]
        try encoder.encode(plan).write(to: file(plan), options: .atomic)
    }

    public func delete(_ plan: FlightPlan) throws { try FileManager.default.removeItem(at: file(plan)) }

    private func file(_ plan: FlightPlan) -> URL { folder.appendingPathComponent(plan.id.uuidString + ".json") }
}
