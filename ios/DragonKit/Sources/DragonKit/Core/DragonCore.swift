import CDragonCore
import Foundation

// The only file that touches the C interface of the autonomy core (core/include/dragon_core.h).
// Times are phone time in seconds, angles radians, world positions north/east/down from the datum in metres.

/// One person found in one video frame. Coordinates are the tangent of the angle from the optical axis,
/// x to the right and y down, in the picture turned upright but not levelled.
public struct Detection: Equatable, Sendable {
    public struct Edges: OptionSet, Sendable {
        public let rawValue: Int32
        public init(rawValue: Int32) { self.rawValue = rawValue }
        public static let left = Edges(rawValue: 1), top = Edges(rawValue: 2), right = Edges(rawValue: 4), bottom = Edges(rawValue: 8)
    }

    public var xMin, yMin, xMax, yMax: Double
    public var confidence: Double
    /// 0...1 likeness to the locked person by the last comparison, 0.5 = cannot tell; nil = never compared. For the core: never low for somebody who can
    /// be nobody else.
    public var appearance: Double?
    /// What the last comparison of their looks has really said.
    public var likeness: Likeness?
    /// Measured distance along the optical axis' ray to the person, m, and its likely error.
    public var range, rangeError: Double?
    /// Picture edges that cut the box.
    public var cut: Edges

    public init(xMin: Double, yMin: Double, xMax: Double, yMax: Double, confidence: Double = 1, appearance: Double? = nil,
                range: Double? = nil, rangeError: Double? = nil, cut: Edges = []) {
        (self.xMin, self.yMin, self.xMax, self.yMax) = (xMin, yMin, xMax, yMax)
        (self.confidence, self.appearance, self.range, self.rangeError, self.cut) = (confidence, appearance, range, rangeError, cut)
    }

    public var width: Double { xMax - xMin }
    public var height: Double { yMax - yMin }
    public var centre: (x: Double, y: Double) { ((xMin + xMax) / 2, (yMin + yMax) / 2) }

    /// Shared area over total area of the two boxes.
    public func overlap(_ o: Detection) -> Double {
        let w = min(xMax, o.xMax) - max(xMin, o.xMin), h = min(yMax, o.yMax) - max(yMin, o.yMin)
        guard w > 0, h > 0 else { return 0 }
        return w * h / (width * height + o.width * o.height - w * h)
    }

    /// The people in a whole picture, and those in an enlarged part of it, where small people are found better. Whoever is in both counts once.
    public static func join(_ whole: [Detection], _ part: [Detection]) -> [Detection] {
        whole.filter { one in
            !part.contains { o in
                let w = min(one.xMax, o.xMax) - max(one.xMin, o.xMin), h = min(one.yMax, o.yMax) - max(one.yMin, o.yMin)
                let isSameSize = min(one.height, o.height) > 0.5 * max(one.height, o.height)
                return isSameSize && w > 0 && h > 0 && w * h > 0.5 * min(one.width * one.height, o.width * o.height)
            }
        } + part
    }
}

/// How much somebody looks like the person to film.
public struct Likeness: Equatable, Sendable {
    /// 0...1.
    public var value: Double
    /// When the picture was taken in which they were compared.
    public var time: Double

    public init(_ value: Double, _ time: Double) { (self.value, self.time) = (value, time) }
}

/// How the phone's camera points, from its own motion sensors.
public struct CameraAttitude: Equatable, Sendable {
    public var time: Double
    /// Optical axis above the horizon.
    public var elevation: Double
    /// Turn about the optical axis, clockwise seen from behind the camera.
    public var roll: Double

    public init(time: Double, elevation: Double, roll: Double) { (self.time, self.elevation, self.roll) = (time, elevation, roll) }
}

/// A place relative to the person plus steady changes: what the core flies. Unset values keep what the vehicle has.
public struct Shot: Equatable, Sendable {
    public enum Reference: Int32, Sendable {
        /// Azimuth is a compass bearing seen from the person.
        case compass = 0
        /// Azimuth counts from the person's direction of travel: 0 = ahead of them.
        case course = 1
        /// Whatever side the vehicle is on.
        case free = 2
    }

    public var reference: Reference
    /// Stay in place and only turn and tilt.
    public var holdPosition: Bool
    public var distance, height, azimuth: Double?
    public var distanceRate, heightRate, azimuthRate: Double
    /// The rates apply for this long; 0 = until the shot changes.
    public var duration: Double
    /// Where the person's middle sits in the levelled picture, tangent coordinates.
    public var frameX, frameY: Double

    public init(_ reference: Reference, holdPosition: Bool = false, distance: Double? = nil, height: Double? = nil, azimuth: Double? = nil,
                distanceRate: Double = 0, heightRate: Double = 0, azimuthRate: Double = 0, duration: Double = 0,
                frameX: Double = 0, frameY: Double = 0) {
        (self.reference, self.holdPosition) = (reference, holdPosition)
        (self.distance, self.height, self.azimuth) = (distance, height, azimuth)
        (self.distanceRate, self.heightRate, self.azimuthRate, self.duration) = (distanceRate, heightRate, azimuthRate, duration)
        (self.frameX, self.frameY) = (frameX, frameY)
    }

    /// Stay where we are, camera on the person.
    public static let tripod = Shot(.free, holdPosition: true)
}

/// One step of a flight plan as the core flies it.
public struct PlanItem: Equatable, Sendable {
    public enum Aim: Equatable, Sendable { case person, point(Vec3), ahead }

    public enum Action: Equatable, Sendable {
        case shot(Shot, duration: Double)
        /// Way-points: world positions, or offsets from where the person is when the item starts.
        case path([Vec3], relativeToPerson: Bool, speed: Double, aim: Aim)
        case wait(Double)
        case comeBack
    }

    public var action: Action
    /// Comes back in `MissionStatus.tag` while the item runs.
    public var tag: Int32

    public init(_ action: Action, tag: Int32 = 0) { (self.action, self.tag) = (action, tag) }
}

public enum TrackStatus: Int32, Sendable {
    case idle = 0, tracking, coasting, searching, lost
}

/// Where the core believes the person is.
public struct SubjectTrack: Equatable, Sendable {
    public var time = 0.0
    public var status = TrackStatus.idle
    /// Feet.
    public var position = Vec3.zero, velocity = Vec3.zero
    /// Likely horizontal error, m.
    public var error = 0.0
    /// Straight line from the camera to the person's middle, m.
    public var range = 0.0
    public var course = 0.0
    public var timeSinceSeen = 0.0

    public init() {}
}

public enum FlightTask: Int32, Sendable { case shot = 0, plan, comeBack, hold }

public struct CoreCommand: Equatable, Sendable {
    public struct Events: OptionSet, Sendable {
        public let rawValue: Int32
        public init(rawValue: Int32) { self.rawValue = rawValue }
        public static let itemChanged = Events(rawValue: Int32(DR_EVT_ITEM_CHANGED))
        public static let planDone = Events(rawValue: Int32(DR_EVT_PLAN_DONE))
        public static let arrived = Events(rawValue: Int32(DR_EVT_ARRIVED))
        public static let returnFailed = Events(rawValue: Int32(DR_EVT_RETURN_FAILED))
        public static let blocked = Events(rawValue: Int32(DR_EVT_BLOCKED))
        public static let windLimit = Events(rawValue: Int32(DR_EVT_WIND_LIMIT))
        /// The height above the ground did not follow when the drone rose or sank. The core does without the height sensor until it does.
        public static let heightDoubted = Events(rawValue: Int32(DR_EVT_RANGEFINDER))
    }

    public struct Limits: OptionSet, Sendable {
        public let rawValue: UInt32
        public init(rawValue: UInt32) { self.rawValue = rawValue }
        public static let minDistance = Limits(rawValue: UInt32(DR_LIM_MIN_DISTANCE))
        public static let maxDistance = Limits(rawValue: UInt32(DR_LIM_MAX_DISTANCE))
        public static let height = Limits(rawValue: UInt32(DR_LIM_HEIGHT))
        public static let ceiling = Limits(rawValue: UInt32(DR_LIM_CEILING))
        public static let geofence = Limits(rawValue: UInt32(DR_LIM_GEOFENCE))
        public static let speed = Limits(rawValue: UInt32(DR_LIM_SPEED))
        public static let ground = Limits(rawValue: UInt32(DR_LIM_GROUND))
        public static let obstacle = Limits(rawValue: UInt32(DR_LIM_OBSTACLE))
        public static let tilt = Limits(rawValue: UInt32(DR_LIM_TILT))
        /// Careful mode: as high as the owner has found the sky free.
        public static let carefulCeiling = Limits(rawValue: UInt32(DR_LIM_CAREFUL_CEILING))
        /// Somebody else is, or was a moment ago, in the way: it waits, goes round them or gives way.
        public static let bystander = Limits(rawValue: UInt32(DR_LIM_BYSTANDER))
    }

    /// False: send no velocity. The flight controller stops the vehicle by itself.
    public var isValid = false
    public var velocity = Vec3.zero
    public var yawRate = 0.0
    public var cameraElevation = 0.0
    public var limits: Limits = []
    /// Where the person should be in the live picture now.
    public var predictedX = 0.0, predictedY = 0.0
    public var task = FlightTask.shot
    public var events: Events = []

    public init() {}
}

public enum ReturnPhase: Int32, Sendable { case idle = 0, direct, trail, search, arrived, failed }

public struct MissionStatus: Equatable, Sendable {
    public var task = FlightTask.shot
    /// Running plan item, nil = none.
    public var item: Int?
    public var tag: Int32 = 0
    public var itemElapsed = 0.0, itemProgress = 0.0
    public var returnPhase = ReturnPhase.idle
    /// Seconds to get back to the person, nil = unknown.
    public var returnTime: Double?
    /// Where the flight controller should return to on its own; nil while the person's place is not certain enough.
    public var homePoint: Vec3?
    public var obstacleCount = 0
    public var nearestObstacle: Double?

    public init() {}
}

public struct ObstaclePoint: Equatable, Sendable {
    public var position: Vec3
    /// Half-width of what the point stands for, m.
    public var radius: Double

    public init(_ position: Vec3, radius: Double) { (self.position, self.radius) = (position, radius) }
}

/// Numbers of the core's obstacle sources. From the first call for a source on, the core expects it to keep reporting.
public enum ObstacleSource: Int32, CaseIterable, Sendable {
    /// The ring of short-range sensors on the airframe.
    case ring = 0
    /// The phone's depth camera, along the optical axis.
    case depth = 1
    /// A scanning rangefinder, all round in the horizontal plane.
    case scan = 3
}
public enum ObstacleFrame: Int32, Sendable { case world = 0, body = 1, camera = 2 }

/// Limits and gains of the core, for one drone, adjusted by the app's settings.
public struct CoreConfiguration {
    fileprivate(set) var c: dr_config

    public init(_ drone: Drone) {
        c = dr_vehicle_config(Int32((drone == .small ? DR_VEHICLE_S : DR_VEHICLE_L).rawValue))
        ceiling = min(ceiling, drone.ceiling)       // the core's presets may be lowered, never raised
        limitSpeed(drone.speedLimit)
    }

    public var minDistance: Double { c.limits.min_distance }
    /// Stations stay this far outside the keep-out radius.
    public var closestStation: Double { 1.15 * c.limits.min_distance }
    public var maxDistance: Double { get { c.limits.max_distance } set { c.limits.max_distance = newValue } }
    public var minHeight: Double { get { c.limits.min_height } set { c.limits.min_height = newValue } }
    public var maxHeight: Double { get { c.limits.max_height } set { c.limits.max_height = newValue } }
    /// Above the take-off point.
    public var ceiling: Double { get { c.limits.max_alt_above_home } set { c.limits.max_alt_above_home = newValue } }
    public var maxRadius: Double { get { c.limits.max_radius_from_home } set { c.limits.max_radius_from_home = newValue } }
    public var maxSpeed: Double { get { c.limits.max_speed_xy } set { c.limits.max_speed_xy = newValue } }
    public var maxClimb: Double { c.limits.max_speed_up }
    public var maxDescent: Double { c.limits.max_speed_down }

    mutating func limitSpeed(_ s: SpeedLimit) {
        c.limits.max_speed_xy = min(c.limits.max_speed_xy, s.horizontal)
        c.limits.max_speed_up = min(c.limits.max_speed_up, s.climb)
        c.limits.max_speed_down = min(c.limits.max_speed_down, s.sink)
        c.return_speed = min(c.return_speed, s.horizontal)
    }

    /// How far the cradle turns the camera down and up, rad from the drone's own level.
    var cameraRange: ClosedRange<Double> {
        get { c.limits.cam_elevation_min...max(c.limits.cam_elevation_min, c.limits.cam_elevation_max) }
        set { (c.limits.cam_elevation_min, c.limits.cam_elevation_max) = (newValue.lowerBound, newValue.upperBound) }
    }

    /// Lean limit of the flight controller, rad.
    var maxLean: Double { get { c.limits.max_tilt } set { c.limits.max_tilt = newValue } }
    public var maxAcceleration: Double { c.limits.max_accel }
    public var personHeight: Double { get { c.subject_height } set { c.subject_height = newValue } }
    public var returnDistance: Double { get { c.return_distance } set { c.return_distance = newValue } }
    public var returnHeight: Double { get { c.return_height } set { c.return_height = newValue } }
    public var returnSpeed: Double { get { c.return_speed } set { c.return_speed = newValue } }
    /// On: only where the sensors have seen that the way is free. Off: the owner says that nothing is in the way.
    public var careful: Bool { get { c.careful != 0 } set { c.careful = newValue ? 1 : 0 } }
    /// How high above the person's feet the drone may go in careful mode, m: nothing on it sees what is above it.
    public var carefulCeiling: Double { get { c.careful_ceiling } set { c.careful_ceiling = newValue } }
    /// Reach of the ring of small sensors, m; 0 = none fitted.
    public var senseRange: Double { get { c.sense_range } set { c.sense_range = newValue } }
    /// Reach of the phone's depth camera, m; 0 = none.
    public var depthRange: Double { get { c.depth_range } set { c.depth_range = newValue } }
    /// Reach of the scanning rangefinder, m; 0 = none.
    public var scanRange: Double { get { c.scan_range } set { c.scan_range = newValue } }
    /// The drone's middle stays this far from everything that the sensors have seen, m.
    public var gap: Double { c.vehicle_radius + c.obstacle_margin }
    /// Highest speed at which the core can still stop inside what ring and scanner see to the sides and behind (SPEC-v3, 2.2),
    /// m/s; nil = open field, no limit. For telling the owner, and to find out what a drone can do that has lost one of the two.
    public func carefulSpeed(ring: Bool = true, scanner: Bool = true) -> Double? {
        guard careful else { return nil }
        let reach = max(ring ? c.sense_range : 0, scanner ? c.scan_range : 0)
        let free = reach - gap, a = c.obstacle_brake, t = c.obstacle_react
        return min(free > 0 ? (a * a * t * t + 2 * a * free).squareRoot() - a * t : 0, c.limits.max_speed_xy)
    }
    public var depthHalfAngle: Double { get { c.depth_half_fov } set { c.depth_half_fov = newValue } }
    public var lostTime: Double { c.lost_time }
}

/// What the flight logic needs from the autonomy core; tests put a scripted one in its place.
public protocol Autonomy: AnyObject {
    var subject: SubjectTrack { get }
    var mission: MissionStatus { get }

    func configure(_ configuration: CoreConfiguration)
    func vehicle(_ s: VehicleState, armed: Bool, guided: Bool)
    func camera(_ a: CameraAttitude)
    func lock(_ time: Double, _ detections: [Detection], _ index: Int) -> Bool
    func release()
    func frame(_ time: Double, _ detections: [Detection]) -> Int?
    func obstacles(_ time: Double, _ source: ObstacleSource, _ frame: ObstacleFrame, _ points: [ObstaclePoint])
    func fly(_ shot: Shot, at time: Double)
    func setTask(_ task: FlightTask)
    func check(_ plan: [PlanItem]) -> Int
    func start(_ plan: [PlanItem], at time: Double) -> Bool
    func nextItem()
    func step(_ time: Double) -> CoreCommand
}

/// The autonomy core. All calls from one queue.
public final class DragonCore: Autonomy {
    private let core: OpaquePointer

    /// Fails when the compiled core does not match this file, or when out of memory.
    public init?(_ configuration: CoreConfiguration) {
        guard dr_abi_version() == UInt32(DR_CORE_ABI_VERSION), Self.layoutMatches, var c = Optional(configuration.c),
              let made = dr_core_create(&c) else { return nil }
        core = made
    }

    deinit { dr_core_destroy(core) }

    private static let layoutMatches: Bool = {
        let sizes = [MemoryLayout<dr_vec3>.size, MemoryLayout<dr_vehicle_state>.size, MemoryLayout<dr_camera_attitude>.size,
                     MemoryLayout<dr_detection>.size, MemoryLayout<dr_shot>.size, MemoryLayout<dr_limits>.size, MemoryLayout<dr_config>.size,
                     MemoryLayout<dr_subject>.size, MemoryLayout<dr_command>.size, MemoryLayout<dr_obstacle>.size,
                     MemoryLayout<dr_plan_item>.size, MemoryLayout<dr_mission_status>.size]
        return sizes.enumerated().allSatisfy { dr_abi_struct_size(Int32($0.offset)) == UInt32($0.element) }
    }()

    public func configure(_ configuration: CoreConfiguration) {
        var c = configuration.c
        dr_core_set_config(core, &c)
    }

    /// `guided`: the flight controller takes our velocities now.
    public func vehicle(_ s: VehicleState, armed: Bool, guided: Bool) {
        var v = dr_vehicle_state(t: s.time, pos: vec(s.position), vel: vec(s.velocity), roll: s.roll, pitch: s.pitch, yaw: s.yaw,
                                 agl: s.heightAboveGround ?? .nan, armed: armed ? 1 : 0, guided: guided ? 1 : 0)
        dr_core_set_vehicle(core, &v)
    }

    public func camera(_ a: CameraAttitude) {
        var c = dr_camera_attitude(t: a.time, elevation: a.elevation, roll: a.roll, yaw: .nan)
        dr_core_set_camera(core, &c)
    }

    /// Makes one of the detections the person to film.
    public func lock(_ time: Double, _ detections: [Detection], _ index: Int) -> Bool {
        dr_core_lock(core, time, detections.map(raw), Int32(detections.count), Int32(index)) == Int32(index)
    }

    public func release() { _ = dr_core_lock(core, 0, nil, 0, -1) }

    /// Every video frame, also those without anybody. Returns which detection is the person.
    public func frame(_ time: Double, _ detections: [Detection]) -> Int? {
        let i = dr_core_frame(core, time, detections.map(raw), Int32(detections.count))
        return i >= 0 && Int(i) < detections.count ? Int(i) : nil
    }

    public func obstacles(_ time: Double, _ source: ObstacleSource, _ frame: ObstacleFrame, _ points: [ObstaclePoint]) {
        dr_core_obstacles(core, source.rawValue, frame.rawValue, time, points.map { dr_obstacle(pos: vec($0.position), radius: $0.radius) },
                          Int32(points.count))
    }

    public func fly(_ shot: Shot, at time: Double) {
        var s = raw(shot)
        dr_core_set_shot(core, time, &s)
        dr_core_set_mode(core, FlightTask.shot.rawValue)
    }

    public func setTask(_ task: FlightTask) { dr_core_set_mode(core, task.rawValue) }

    /// False: the core refused the plan and flies on as before.
    public func start(_ plan: [PlanItem], at time: Double) -> Bool {
        guard check(plan) == 0 else { return false }
        dr_core_plan_start(core, time)
        return true
    }

    /// 0 = the core has taken the plan, which it flies after `start`; else the number of its error.
    public func check(_ plan: [PlanItem]) -> Int {
        var points: [dr_vec3] = []
        let items = plan.map { item -> dr_plan_item in
            var r = dr_plan_item()
            r.tag = item.tag
            switch item.action {
            case let .shot(shot, duration):
                (r.kind, r.shot, r.duration) = (Int32(DR_ITEM_SHOT.rawValue), raw(shot), duration)
            case let .path(path, relative, speed, aim):
                r.kind = Int32(DR_ITEM_PATH.rawValue)
                (r.path_first, r.path_count) = (Int32(points.count), Int32(path.count))
                r.path_frame = Int32((relative ? DR_PATH_SUBJECT : DR_PATH_WORLD).rawValue)
                r.speed = speed
                switch aim {
                case .person: r.aim = Int32(DR_AIM_SUBJECT.rawValue)
                case let .point(p): (r.aim, r.aim_point) = (Int32(DR_AIM_POINT.rawValue), vec(p))
                case .ahead: r.aim = Int32(DR_AIM_AHEAD.rawValue)
                }
                points += path.map(vec)
            case let .wait(seconds): (r.kind, r.duration) = (Int32(DR_ITEM_WAIT.rawValue), seconds)
            case .comeBack: r.kind = Int32(DR_ITEM_RETURN.rawValue)
            }
            return r
        }
        return Int(dr_core_set_plan(core, items, Int32(items.count), points, Int32(points.count)))
    }

    public func nextItem() { dr_core_plan_next(core) }

    /// 20 times a second.
    public func step(_ time: Double) -> CoreCommand {
        let r = dr_core_step(core, time)
        var c = CoreCommand()
        c.isValid = r.valid != 0
        c.velocity = vec(r.vel)
        c.yawRate = r.yaw_rate
        c.cameraElevation = r.cam_elevation
        c.limits = CoreCommand.Limits(rawValue: r.limit_flags)
        (c.predictedX, c.predictedY) = (r.pred_xn, r.pred_yn)
        c.task = FlightTask(rawValue: r.mode) ?? .hold
        c.events = CoreCommand.Events(rawValue: r.events)
        return c
    }

    public var subject: SubjectTrack {
        let r = dr_core_subject(core)
        var s = SubjectTrack()
        s.time = r.t
        s.status = TrackStatus(rawValue: r.status) ?? .lost
        (s.position, s.velocity) = (vec(r.pos), vec(r.vel))
        (s.error, s.range, s.course, s.timeSinceSeen) = (r.pos_sigma, r.range, r.course, r.time_since_seen)
        return s
    }

    public var mission: MissionStatus {
        var r = dr_mission_status()
        dr_core_mission(core, &r)
        var m = MissionStatus()
        m.task = FlightTask(rawValue: r.mode) ?? .hold
        m.item = r.item >= 0 ? Int(r.item) : nil
        (m.tag, m.itemElapsed, m.itemProgress) = (r.tag, r.item_elapsed, r.item_progress)
        m.returnPhase = ReturnPhase(rawValue: r.return_phase) ?? .idle
        m.returnTime = r.return_eta.isFinite ? r.return_eta : nil
        m.homePoint = r.home_valid != 0 && vec(r.home_point).isFinite ? vec(r.home_point) : nil
        m.obstacleCount = Int(r.obstacle_count)
        m.nearestObstacle = r.nearest_obstacle.isFinite ? r.nearest_obstacle : nil
        return m
    }

    // ------------------------------------------------------------------------------------------ conversions

    private func vec(_ v: Vec3) -> dr_vec3 { dr_vec3(x: v.x, y: v.y, z: v.z) }
    private func vec(_ v: dr_vec3) -> Vec3 { Vec3(v.x, v.y, v.z) }

    private func raw(_ d: Detection) -> dr_detection {
        dr_detection(xn_min: d.xMin, yn_min: d.yMin, xn_max: d.xMax, yn_max: d.yMax, confidence: d.confidence, appearance: d.appearance ?? .nan,
                     range_m: d.range ?? .nan, range_sigma_m: d.rangeError ?? 0.1, truncated: d.cut.rawValue)
    }

    private func raw(_ s: Shot) -> dr_shot {
        dr_shot(azimuth_ref: s.reference.rawValue, hold_position: s.holdPosition ? 1 : 0, distance: s.distance ?? .nan, height: s.height ?? .nan,
                azimuth: s.azimuth ?? .nan, distance_rate: s.distanceRate, height_rate: s.heightRate, azimuth_rate: s.azimuthRate,
                duration: s.duration, frame_x: s.frameX, frame_y: s.frameY)
    }
}
