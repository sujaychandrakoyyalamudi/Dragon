import XCTest
@testable import DragonKit

/// The real core for tracking and shots, with a plain imitation of holding, coming back and plans, so that the Director can
/// be tested to its last branch: tests can make this one lose the person, fail, or disobey whenever they like.
final class StandInCore: Autonomy {
    private let real: DragonCore
    private(set) var limits: CoreConfiguration
    private(set) var task = FlightTask.shot
    private(set) var items: [PlanItem] = []
    /// Reports per sensor, and how many of them were empty.
    private(set) var reports: [ObstacleSource: Int] = [:]

    // What a test wants to happen
    /// Added to the next command.
    var events: CoreCommand.Events = []
    var ignoresTasks = false
    var refusesPlans = false
    /// Never gets any closer on the way back.
    var isStuck = false
    var status: TrackStatus?
    var returnTime: Double?
    /// It has no idea what to do.
    var isDumb = false
    /// It flies no faster than its sensors reach, as the real one does in careful mode, m/s.
    var sightLimit: Double?

    private var shot = Shot.tripod, item = 0, itemBegan = 0.0, phase = ReturnPhase.idle, searching = 0.0, now = 0.0

    init?(_ settings: FlightSettings) {
        limits = settings.configuration(ObstacleFeed())
        guard let real = DragonCore(limits) else { return nil }
        self.real = real
    }

    func configure(_ c: CoreConfiguration) {
        limits = c
        real.configure(c)
    }

    func vehicle(_ s: VehicleState, armed: Bool, guided: Bool) { real.vehicle(s, armed: armed, guided: guided) }
    func camera(_ a: CameraAttitude) { real.camera(a) }
    func lock(_ time: Double, _ people: [Detection], _ index: Int) -> Bool { real.lock(time, people, index) }
    func release() { real.release() }
    func frame(_ time: Double, _ people: [Detection]) -> Int? { real.frame(time, people) }
    func obstacles(_ time: Double, _ source: ObstacleSource, _ frame: ObstacleFrame, _ points: [ObstaclePoint]) { reports[source, default: 0] += 1 }

    var subject: SubjectTrack {
        var s = real.subject
        if let status { s.status = status }
        return s
    }

    var mission: MissionStatus {
        var m = MissionStatus()
        (m.task, m.returnPhase, m.returnTime) = (task, phase, returnTime)
        if task == .plan { m.item = item }
        return m
    }

    /// Where the drone was in the last step.
    private var drone: VehicleState?
    func seesDrone(_ s: VehicleState?) { drone = s }

    func fly(_ s: Shot, at time: Double) {
        (shot, task) = (s, .shot)
        real.fly(s, at: time)
    }

    func setTask(_ t: FlightTask) {
        guard !ignoresTasks else { return }
        task = t == .plan && items.isEmpty ? .hold : t
        switch task {
        case .shot: real.fly(shot, at: now)
        case .plan: begin(item, now)
        case .comeBack: goBack()
        case .hold: break
        }
    }

    private func goBack() {
        (phase, searching) = (.direct, 0)
        real.fly(Shot(.free, distance: limits.returnDistance, height: limits.returnHeight), at: now)
    }

    func start(_ plan: [PlanItem], at time: Double) -> Bool {
        guard !refusesPlans, !plan.isEmpty else { return false }
        (items, task) = (plan, .plan)
        begin(0, time)
        return true
    }

    private func begin(_ i: Int, _ time: Double) {
        (item, itemBegan) = (i, time)
        switch items[i].action {
        case let .shot(s, _): real.fly(s, at: time)
        case .comeBack: goBack()
        case .path, .wait: break
        }
    }

    func nextItem() { if task == .plan { advance() } }

    private func advance() {
        if item + 1 < items.count {
            begin(item + 1, now)
            events.insert(.itemChanged)
        } else {
            task = .hold
            events.insert(.planDone)
        }
    }

    func step(_ time: Double) -> CoreCommand {
        now = time
        var c = real.step(time)
        let returns = task == .comeBack || (task == .plan && items[item].action == .comeBack)
        if returns, phase != .arrived { comeCloser(&c) }
        if task == .plan {
            switch items[item].action {
            case let .shot(_, seconds): if time - itemBegan >= seconds { advance() }
            case let .wait(seconds): if time - itemBegan >= seconds { advance() }
            case .path: if time - itemBegan >= 5 { advance() }
            case .comeBack: break
            }
            // The core gives a plan up when the person is lost.
            if subject.status == .lost, task == .plan, case .shot = items[item].action { setTask(.comeBack) }
        }
        if task == .hold || isStuck { c.velocity = .zero }
        if isDumb { c.isValid = false }
        if let most = sightLimit, c.velocity.horizontal > most {
            c.velocity = c.velocity * (most / c.velocity.horizontal)
            c.limits.insert(.obstacle)
        }
        (c.task, c.events) = (task, events)
        events = []
        return c
    }

    private func comeCloser(_ c: inout CoreCommand) {
        let s = subject
        if s.status == .lost || s.status == .searching {
            phase = .search
            c.velocity = .zero
            searching += 0.05
            if searching > 25 {
                phase = .failed
                events.insert(.returnFailed)
            }
        } else if let d = drone, abs((d.position - s.position).horizontal - limits.returnDistance) < 1 {
            phase = .arrived
            events.insert(.arrived)
            if task == .plan { advance() }
        } else {
            phase = .direct
        }
    }
}
