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
        case let .path(p): return "Fly a path (\(p.points.count) point\(p.points.count == 1 ? "" : "s"))"
        case .wait: return "Wait"
        case .comeBack: return "Come back"
        }
    }

    /// How high the owner wants the drone in this step, m; nil = it does not matter.
    func wantedHeight(_ drone: Drone, _ limits: CoreConfiguration) -> Double? {
        switch action {
        case let .shot(s): return s.wantedHeight(drone, limits)
        case let .path(p): return p.points.map(\.height).max().map { min($0, limits.maxHeight) }
        case .wait, .comeBack: return nil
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
    /// The camera looks at nothing farther away, m. The core takes no number above 10,000.
    static let view = 5000.0

    /// Share of a pack's filming time that a plan may use: wind and manoeuvres need the rest.
    static let usableShare = 0.8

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
    /// distances from the take-off point are not checked. `retrace`: settings of the flight controller, if it would fly back
    /// along the path when the phone dies.
    public func problems(_ settings: FlightSettings, limits: CoreConfiguration, takeOff: GeoPoint?) -> [PlanProblem] {
        let drone = settings.drone, set = settings.inFlight, gauge = BatteryGauge(set, drone, settings.battery)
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
                if let h = s.height, h < ShotRequest.aboveHeads { hint(i, Self.low(m)) }
                if s.speed(drone, limits) > limits.maxSpeed { hint(i, "\(drone.name) cannot fly this that fast; it will fly slower than asked.") }
            case .wait:
                if step.seconds == nil { stop(i, "“Wait” needs a time.") }
            case .comeBack:
                if i != steps.count - 1 { stop(i, "“Come back” ends the plan, so it can only be the last step.") }
            case let .path(p): check(p, i, limits, settings, takeOff, stop, hint, m)
            }
        }
        if steps.reduce(0, { $0 + ($1.pathPoints?.count ?? 0) }) > Self.maxPoints { stop(nil, "The paths have more than \(Self.maxPoints) points.") }
        let minutes = gauge.fullMinutes
        let usable = minutes.still * Self.usableShare * 60, needed = duration(drone)
        if needed > usable {
            stop(nil, String(format: "The plan takes about %.0f minutes. This battery is good for %.0f minutes with a reserve for the way back.",
                             needed / 60, usable / 60))
        } else if needed > minutes.windy * Self.usableShare * 60 {
            hint(nil, "In strong wind this battery does not last for the whole plan. The drone then comes back earlier.")
        }
        // Nothing on the drone sees what is above it.
        if limits.careful, let top = steps.compactMap({ $0.wantedHeight(drone, limits) }).max(), top > limits.carefulCeiling {
            hint(nil, "This plan goes up to \(m(top)), but in careful mode the drone is set to stay below \(m(limits.carefulCeiling)) above you. If the sky is free there, say "
                + "“Dragon, ceiling \(Int(Headroom.needed(for: top))) metres” before the start.")
        }
        if let last = steps.last, last.action != .comeBack { hint(nil, "After the last step the drone waits in the air until you say what to do.") }
        // On a walk the flight controller does not retrace.
        if !settings.movesHome, !out.contains(where: \.blocks), let i = turnsBack(drone, gauge, set, takeOff) {
            hint(i, "The drone will turn back during this step. If the phone failed here, the flight controller would have to fly the whole path back by itself, "
                + "slowly, and this battery would not last for that.")
        }
        return out
    }

    /// The step in which the drawn paths become too long for the way back that the flight controller flies alone.
    private func turnsBack(_ drone: Drone, _ gauge: BatteryGauge, _ set: ParameterSet, _ takeOff: GeoPoint?) -> Int? {
        guard let start = takeOff ?? steps.lazy.compactMap({ $0.pathPoints?.first?.place }).first else { return nil }
        let frame = LocalFrame(origin: start)
        let lasts = gauge.fullMinutes.still * 60 * (gauge.capacity - gauge.criticalMAh) / (gauge.capacity - gauge.lowMAh)
        var way = WayBack(set), here = Vec3.zero, flown = 0.0
        for (i, step) in steps.enumerated() {
            flown += FlightPlan(name: "", steps: [step]).duration(drone)
            for p in step.pathPoints ?? [] {
                let next = Vec3(frame.north(p.place), frame.east(p.place), -p.height), metres = max(Int((next - here).length.rounded(.up)), 1)
                for k in 1...metres { way.passes(here + (next - here) * (Double(k) / Double(metres))) }
                here = next
            }
            if flown + way.alongPath(from: here) + Rules.aloneReserve > lasts { return i }
        }
        return nil
    }

    private static func low(_ m: (Double) -> String) -> String {
        "Lower than \(m(ShotRequest.aboveHeads)): nobody else may be there. The drone does not see who is below it."
    }

    private func check(_ p: PlanPath, _ i: Int, _ limits: CoreConfiguration, _ settings: FlightSettings, _ takeOff: GeoPoint?, _ stop: (Int?, String) -> Void,
                       _ hint: (Int?, String) -> Void, _ m: (Double) -> String) {
        let widest = Room.widest(settings.parameters()), drone = settings.drone
        func more(_ needed: Double, _ possible: Double) -> String { needed <= possible && !settings.firstFlights ? " The settings can allow more." : "" }
        if p.points.isEmpty { return stop(i, "The path has no points yet.") }
        if !(p.speed.isFinite && p.speed >= 0.5 && p.speed <= limits.maxSpeed) {
            stop(i, "The speed must be between 0.5 and \(String(format: "%.0f", limits.maxSpeed)) metres per second.")
        }
        var targets = p.points
        if case let .point(target) = p.aim { targets.append(target) }
        guard targets.allSatisfy({ $0.place.isValid && $0.height.isFinite }) else { return stop(i, "A point of the path is not a place on the map.") }
        if case let .point(target) = p.aim {
            let frame = LocalFrame(origin: takeOff ?? p.points[0].place)
            if hypot(frame.north(target.place), frame.east(target.place)) > Self.view || abs(target.height) > Self.view {
                stop(i, "The point that the camera looks at is more than \(Int(Self.view / 1000)) km away. Choose a nearer one in the same direction.")
            }
        }
        // 2 m: the lowest a path may be, because the ground may rise.
        if let low = p.points.first(where: { $0.height < 2 }) {
            stop(i, "A point is \(m(low.height)) above the take-off point; at least 2 m are needed.")
        }
        if let high = p.points.first(where: { $0.height > limits.ceiling }) {
            stop(i, "A point is \(m(high.height)) above the take-off point; the limit is \(m(limits.ceiling)).\(more(high.height, widest.height))")
        }
        if let takeOff {
            let frame = LocalFrame(origin: takeOff)
            let far = p.points.map { hypot(frame.north($0.place), frame.east($0.place)) }.max() ?? 0
            if far > limits.maxRadius {
                stop(i, "A point is \(m(far)) from the take-off point; the limit is \(m(limits.maxRadius)).\(more(far, widest.radius))")
            }
        } else {
            let frame = LocalFrame(origin: p.points[0].place)
            let span = p.points.map { hypot(frame.north($0.place), frame.east($0.place)) }.max() ?? 0
            if span > 2 * limits.maxRadius {
                stop(i, "The path is wider than the \(m(limits.maxRadius)) around the take-off point allow.\(more(span, 2 * widest.radius))")
            }
        }
        if p.points.contains(where: { $0.height < ShotRequest.aboveHeads }) { hint(i, Self.low(m)) }
        // The core keeps to these two by itself, whatever the path says.
        if let high = p.points.map(\.height).max(), high > limits.maxHeight {
            hint(i, "A point is \(m(high)) high, but \(drone.name) is set to stay below \(m(limits.maxHeight)) above you or the ground, whichever is higher. On level ground it will "
                + "fly there at \(m(limits.maxHeight)).")
        }
        hint(i, "Heights count from the take-off point. If the ground rises along the path, add its height: the drone is set not to fly lower than \(m(limits.minHeight)) above "
            + "the ground. Trees and wires are not on the map.")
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
