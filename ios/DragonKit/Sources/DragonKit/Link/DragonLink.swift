import CDragonLink
import Foundation

/// Bluetooth names of the Dragon Link board (firmware/link/include/dragon_link_protocol.h).
public enum DragonLinkUUID {
    public static let uartService = DL_UUID_NUS_SERVICE
    public static let uartWrite = DL_UUID_NUS_RX
    public static let uartNotify = DL_UUID_NUS_TX
    public static let service = DL_UUID_SERVICE
    public static let status = DL_UUID_STATUS
    public static let ranges = DL_UUID_RANGES
    public static let config = DL_UUID_CONFIG
    public static let info = DL_UUID_INFO
    public static let scan = DL_UUID_SCAN
}

/// Copies a C struct out of received bytes. A longer value is fine (newer firmware appended fields), a shorter one
/// is refused.
private func copy<T>(_ bytes: [UInt8], as _: T.Type) -> T? {
    guard bytes.count >= MemoryLayout<T>.size else { return nil }
    return bytes.withUnsafeBytes { $0.loadUnaligned(as: T.self) }
}

private func bytes<T>(of value: T) -> [UInt8] { withUnsafeBytes(of: value) { Array($0) } }

/// Where one obstacle sensor sits on the airframe and what it may see.
public struct SensorMount: Equatable, Sendable {
    /// Forward, right, down from the centre of gravity, m.
    public var position: Vec3
    /// Radians. Yaw 0 = nose, clockwise; pitch up; roll clockwise looking out.
    public var yaw, pitch, roll: Double
    public var enabled, facesObstacles, looksUp, mirrored: Bool
    /// One byte per zone row, a set bit = the zone sees the drone itself.
    public var mask: [UInt8]

    init(_ m: dl_sensor_mount_t) {
        position = Vec3(Double(m.x_mm), Double(m.y_mm), Double(m.z_mm)) * 0.001
        yaw = Double(m.yaw_cdeg) * .pi / 18000
        pitch = Double(m.pitch_cdeg) * .pi / 18000
        roll = Double(m.roll_cdeg) * .pi / 18000
        let f = Int(m.flags)
        enabled = f & Int(DL_MOUNT_ENABLED) != 0
        facesObstacles = f & Int(DL_MOUNT_FACES) != 0
        looksUp = f & Int(DL_MOUNT_UP) != 0
        mirrored = f & Int(DL_MOUNT_MIRROR) != 0
        mask = bytes(of: m.mask)
    }

    public init(position: Vec3, yaw: Double, pitch: Double = 0, roll: Double = 0, looksUp: Bool = false) {
        self.position = position
        (self.yaw, self.pitch, self.roll) = (yaw, pitch, roll)
        enabled = true
        facesObstacles = !looksUp
        self.looksUp = looksUp
        mirrored = false
        mask = Array(repeating: 0, count: Int(DL_ZONE_ROWS))
    }

    /// Body-frame offset of a measured point per metre of reported distance. Same result as dl_zone_ray() in the
    /// firmware, which is the reference.
    public func ray(zone: Int) -> Vec3 {
        let columns = Int(DL_ZONE_COLS), pitchStep = Double(DL_ZONE_PITCH_CDEG) * .pi / 18000
        let row = zone / columns
        let column = mirrored ? columns - 1 - zone % columns : zone % columns
        let s = Vec3(1, tan((Double(column) - 3.5) * pitchStep), -tan((3.5 - Double(row)) * pitchStep))
        let a = Vec3(s.x, cos(roll) * s.y - sin(roll) * s.z, sin(roll) * s.y + cos(roll) * s.z)
        let b = Vec3(cos(pitch) * a.x + sin(pitch) * a.z, a.y, -sin(pitch) * a.x + cos(pitch) * a.z)
        return Vec3(cos(yaw) * b.x - sin(yaw) * b.y, sin(yaw) * b.x + cos(yaw) * b.y, b.z)
    }
}

/// The scanning LiDAR on top of the drone, if one is fitted.
public struct LidarMount: Equatable, Sendable {
    public enum Model: Int, CaseIterable, Sendable {
        /// The board finds out by itself.
        case auto = 1, stl27l, ld19

        public var name: String {
            switch self {
            case .auto: return "automatic"
            case .stl27l: return "STL-27L"
            case .ld19: return "LD19, LD06 or STL-19P"
            }
        }
    }

    public var model: Model
    public var inverted: Bool
    /// Centre of the scan plane: forward, right, down from the centre of gravity, m.
    public var position: Vec3
    /// Where its own front points, clockwise from the nose, rad.
    public var yaw: Double
    /// Farthest return that the board passes on, m; 0 = the board's own value.
    public var reach: Double

    public init(_ model: Model, inverted: Bool = false, position: Vec3, yaw: Double = 0, reach: Double = 0) {
        (self.model, self.inverted, self.position, self.yaw, self.reach) = (model, inverted, position, yaw, reach)
    }

    /// Where the airframe has it, by the firmware's own table (firmware/link/layouts).
    public static func place(on drone: Drone) -> LidarMount {
        var s = drone == .small ? dl_lidar_dragon_s : dl_lidar_dragon_l
        s.type = UInt8(DL_LIDAR_AUTO)
        return LidarMount(s) ?? LidarMount(.auto, position: .zero)
    }

    init?(_ s: dl_lidar_setup_t) {
        guard let model = Model(rawValue: Int(s.type)) else { return nil }
        self.init(model, inverted: Int(s.flags) & Int(DL_LIDAR_INVERTED) != 0,
                  position: Vec3(Double(s.x_mm), Double(s.y_mm), Double(s.z_mm)) * 0.001, yaw: Double(s.yaw_cdeg) * .pi / 18000,
                  reach: Double(s.max_mm) * 0.001)
    }
}

/// INFO characteristic, read after connecting and whenever something has been changed.
public struct LinkInfo: Equatable, Sendable {
    public enum Airframe: String, Sendable { case small = "S", large = "L", unknown = "?" }

    public var protocolVersion: Int
    public var board: String
    public var airframe: Airframe
    public var firmware: String
    public var build: String
    public var deviceID: String
    public var rangingHz: Int
    /// Readings outside this span are dropped by the board, m.
    public var rangeMin, rangeMax: Double
    public var customLayout, provisionalLayout, wifiSupported: Bool
    /// Index = sensor number.
    public var sensors: [SensorMount]
    public var lidar: LidarMount?

    public init?(_ data: [UInt8]) {
        guard let i = copy(data, as: dl_info_t.self), Int(i.version) == Int(DL_PROTOCOL_VERSION) else { return nil }
        protocolVersion = Int(i.version)
        switch Int(i.board) {
        case Int(DL_BOARD_DRAGON_LINK_V1): board = "Dragon Link v1"
        case Int(DL_BOARD_XIAO_ESP32S3): board = "XIAO ESP32-S3"
        case Int(DL_BOARD_HOST): board = "simulated board"
        default: board = "unknown board"
        }
        airframe = Airframe(rawValue: String(UnicodeScalar(i.airframe))) ?? .unknown
        firmware = "\(i.fw_major).\(i.fw_minor).\(i.fw_patch)"
        build = String(decoding: bytes(of: i.build).prefix { $0 != 0 }, as: UTF8.self)
        deviceID = bytes(of: i.device_id).map { String(format: "%02X", $0) }.joined()
        rangingHz = Int(i.ranging_hz)
        rangeMin = Double(i.range_min_mm) * 0.001
        rangeMax = Double(i.range_max_mm) * 0.001
        let f = Int(i.flags)
        customLayout = f & Int(DL_INFO_LAYOUT_CUSTOM) != 0
        provisionalLayout = f & Int(DL_INFO_LAYOUT_PROVISIONAL) != 0
        wifiSupported = f & Int(DL_INFO_WIFI) != 0
        lidar = LidarMount(i.lidar)
        let mounts = i.sensors
        sensors = withUnsafeBytes(of: mounts) { raw in
            (0..<Int(DL_SENSOR_COUNT)).map {
                SensorMount(raw.loadUnaligned(fromByteOffset: $0 * MemoryLayout<dl_sensor_mount_t>.stride, as: dl_sensor_mount_t.self))
            }
        }
    }

    public static var knownVersion: Int { Int(DL_PROTOCOL_VERSION) }

    /// The protocol version a board speaks, even if it is not ours: lets the app say "update the board" instead of
    /// showing nothing.
    public static func version(of data: [UInt8]) -> Int? { data.first.map(Int.init) }
}

/// STATUS characteristic, twice a second.
public struct LinkStatus: Equatable, Sendable {
    public var uptime: Double
    public var flightControllerHeard, flightControllerArmed, phoneReady, pairingOpen: Bool
    public var rangingOn, sensorPower, sensorRailFault, servoRailFault, wifiOn, unsavedSettings: Bool
    /// A laptop on the board's Wi-Fi uses the phone's MAVLink number. The board ignores it until that is changed.
    public var laptopHasOurNumber: Bool
    /// The board withholds obstacle messages because a fitted sensor is not working (only while disarmed).
    public var proximityHeld: Bool
    public var faultCode: Int
    /// Times that the cradle servo's supply has cut off an overload since the board started.
    public var servoFaults: Int
    /// Bit n = sensor n. Nothing fitted: this drone has no ring of small sensors.
    public var sensorsFitted, sensorsOK: UInt8
    /// A scanning LiDAR is configured; it finished a turn in the last half second.
    public var lidarFitted, lidarOK: Bool
    public var lidarTurnsPerSecond: Double
    public var lidarPoints, lidarNoise, lidarErrors: Int
    /// Seconds since the flight controller and the phone were last heard, nil = longer than a minute or never.
    public var flightControllerAge, phoneAge: Double?
    /// Nearest obstacle of the last cycle and its bearing (degrees clockwise from the nose).
    public var nearest: (distance: Double, bearing: Double)? {
        nearestMM == 0xFFFF ? nil : (Double(nearestMM) * 0.001, Double(nearestDeg))
    }
    public var clearanceAbove: Double? { upMM == 0xFFFF ? nil : Double(upMM) * 0.001 }
    public var cycleTime: Double
    public var framesToPhone, framesToFlightController, obstacleFrames: Int
    public var telemetrySkipped, importantLost, lostToFlightController: Int
    public var errorsFromFlightController, errorsFromPhone: Int
    public var notificationSize: Int
    public var connectionInterval: Double
    public var radio: Int
    public var queuePercent: Int
    public var lastCommand: (sequence: UInt8, result: LinkResult)
    public var learning: LearnState
    public var learnPercent: Int
    private var nearestMM, nearestDeg, upMM: UInt16

    public enum LearnState: Int, Sendable { case idle, running, done, notClear, noData, cancelled }

    public init?(_ data: [UInt8]) {
        guard let s = copy(data, as: dl_status_t.self), Int(s.version) == Int(DL_PROTOCOL_VERSION) else { return nil }
        let f = Int(s.flags)
        func has<T: BinaryInteger>(_ flag: T) -> Bool { f & Int(flag) != 0 }
        uptime = Double(s.uptime_ms) * 0.001
        flightControllerHeard = has(DL_FLAG_FC_HEARD)
        flightControllerArmed = has(DL_FLAG_FC_ARMED)
        phoneReady = has(DL_FLAG_PHONE_READY)
        pairingOpen = has(DL_FLAG_PAIRING_OPEN)
        rangingOn = has(DL_FLAG_RANGING_ON)
        sensorPower = has(DL_FLAG_SENSOR_POWER)
        sensorRailFault = has(DL_FLAG_SENSOR_FAULT)
        servoRailFault = has(DL_FLAG_SERVO_FAULT)
        wifiOn = has(DL_FLAG_WIFI_ON)
        unsavedSettings = has(DL_FLAG_CONFIG_UNSAVED)
        laptopHasOurNumber = has(DL_FLAG_LAPTOP_ID)
        proximityHeld = has(DL_FLAG_PRX_HELD)
        lidarOK = has(DL_FLAG_LIDAR_OK)
        lidarFitted = Int(s.lidar_type) != Int(DL_LIDAR_NONE)
        lidarTurnsPerSecond = Double(s.lidar_turns) * 0.01
        (lidarPoints, lidarNoise, lidarErrors) = (Int(s.lidar_points), Int(s.lidar_noise), Int(s.lidar_errors))
        (faultCode, servoFaults) = (Int(s.fault_code), Int(s.servo_faults))
        sensorsFitted = s.sensors_fitted
        sensorsOK = s.sensors_ok
        func age(_ ms: UInt16) -> Double? { ms == 0xFFFF ? nil : Double(ms) * 0.001 }
        flightControllerAge = age(s.fc_age_ms)
        phoneAge = age(s.phone_age_ms)
        (nearestMM, nearestDeg, upMM) = (s.nearest_mm, s.nearest_deg, s.up_mm)
        cycleTime = Double(s.cycle_ms) * 0.001
        framesToPhone = Int(s.to_phone_frames)
        framesToFlightController = Int(s.to_fc_frames)
        obstacleFrames = Int(s.obstacle_frames)
        telemetrySkipped = Int(s.telemetry_skipped)
        importantLost = Int(s.important_lost)
        lostToFlightController = Int(s.to_fc_lost)
        errorsFromFlightController = Int(s.fc_rx_errors)
        errorsFromPhone = Int(s.phone_rx_errors)
        notificationSize = Int(s.ble_payload)
        connectionInterval = Double(s.ble_interval) * 0.00125
        radio = Int(s.ble_phy)
        queuePercent = Int(s.queue_percent)
        lastCommand = (s.last_cmd_seq, LinkResult(code: Int(s.last_cmd_result)))
        learning = LearnState(rawValue: Int(s.learn_state)) ?? .idle
        learnPercent = Int(s.learn_percent)
    }

    /// Numbers of the fitted sensors that deliver nothing.
    public var deadSensors: [Int] { (0..<8).filter { sensorsFitted & ~sensorsOK & (1 << $0) != 0 } }
    /// The red light means a sensor of the ring.
    public var blamesRing: Bool { [1, 2, 3, 4, 5, 6, 7, 10].contains(faultCode) }

    /// What the red light on the board is saying, in words.
    public var faultText: String? {
        switch faultCode {
        case 0: return nil
        case 1...7: return "Obstacle sensor \(faultCode) is not working. Check its cable."
        case 8: return "The cradle servo's 5 V supply reports an overload."
        case 9: return "The sensors' 3.3 V supply reports an overload."
        case 10: return "The spare obstacle sensor is not working."
        case 11: return "The scanning LiDAR is silent, and restarting it did not help. Check its cable and that it turns, then restart the board."
        default: return "The link board reports fault \(faultCode)."
        }
    }

    /// Everything the link screen warns about, in words.
    public var warnings: [String] {
        var out = [faultText].compactMap { $0 }
        if laptopHasOurNumber {
            out.append("A laptop on the Wi-Fi of the link board uses number 255, which is the phone's, so the board ignores it. Set the MAVLink system ID "
                + "in QGroundControl to 254.")
        }
        if unsavedSettings { out.append("The board has settings that are not stored yet. They are lost when it is switched off.") }
        return out
    }

    public static func == (a: LinkStatus, b: LinkStatus) -> Bool {
        a.uptime == b.uptime && a.sensorsOK == b.sensorsOK && a.framesToPhone == b.framesToPhone && a.nearestMM == b.nearestMM
    }
}

/// RANGES characteristic: one sensor's 8x8 distances.
public struct RangeGrid: Equatable, Sendable {
    public var sensor: Int
    public var cycle: UInt16
    /// Board uptime when the grid was read, s.
    public var time: Double
    /// Millimetres or one of the codes from 0xFF00 up, row by row from the top left looking out.
    public var mm: [UInt16]

    public init?(_ data: [UInt8]) {
        guard let r = copy(data, as: dl_ranges_t.self), Int(r.sensor) < Int(DL_SENSOR_COUNT) else { return nil }
        sensor = Int(r.sensor)
        cycle = r.cycle
        time = Double(r.time_ms) * 0.001
        mm = withUnsafeBytes(of: r.mm) { Array($0.bindMemory(to: UInt16.self)) }
    }

    public init(sensor: Int, cycle: UInt16, time: Double, mm: [UInt16]) {
        (self.sensor, self.cycle, self.time, self.mm) = (sensor, cycle, time, mm)
    }

    /// The characteristic's bytes; used by the simulated board.
    public var encoded: [UInt8] {
        var out: [UInt8] = [UInt8(sensor), 0]
        withUnsafeBytes(of: cycle.littleEndian) { out += $0 }
        withUnsafeBytes(of: UInt32(truncatingIfNeeded: Int(time * 1000)).littleEndian) { out += $0 }
        for v in mm { withUnsafeBytes(of: v.littleEndian) { out += $0 } }
        return out
    }

    /// Distance of a zone in metres; nil when it saw nothing, was unsure, or is masked.
    public func distance(_ zone: Int) -> Double? {
        guard mm.indices.contains(zone), mm[zone] < 0xFF00 else { return nil }
        return Double(mm[zone]) * 0.001
    }

    /// A reading was made but could not be trusted (sunlight, glass): the direction is unknown, not free.
    public var invalidZones: Int { mm.filter { Int($0) == Int(DL_MM_INVALID) }.count }
}

/// SCAN characteristic: one turn of the scanning LiDAR, already reduced by the board.
public struct LinkScan: Equatable, Sendable {
    public var sequence: UInt16
    /// Board uptime at the end of the turn and length of the turn, s.
    public var time, duration: Double
    /// Packets were lost: an empty bin may not have been looked at.
    public var partial: Bool
    public var counterclockwise: Bool
    /// Nearest return per direction in steps of 5 cm; 0 = none, 255 = farther than it can say. Bin 0 = straight ahead.
    public var bins: [UInt8]

    public init(sequence: UInt16, time: Double, duration: Double = 0.1, partial: Bool = false, counterclockwise: Bool = false, bins: [UInt8]) {
        (self.sequence, self.time, self.duration) = (sequence, time, duration)
        (self.partial, self.counterclockwise, self.bins) = (partial, counterclockwise, bins)
    }

    /// A notification is only as long as it has to be: a header and one byte per bin.
    public init?(_ data: [UInt8]) {
        let header = MemoryLayout<dl_scan_t>.offset(of: \.bin) ?? 12, size = MemoryLayout<dl_scan_t>.size
        guard data.count >= header, let s = copy(data + Array(repeating: 0, count: max(size - data.count, 0)), as: dl_scan_t.self),
              Int(s.version) == Int(DL_PROTOCOL_VERSION), s.count > 0, Int(s.count) <= Int(DL_SCAN_MAX_BINS), data.count >= header + Int(s.count),
              Int(s.count) * Int(s.bin_deg) == 360 else { return nil }
        let f = Int(s.flags)
        self.init(sequence: s.sequence, time: Double(s.time_ms) * 0.001, duration: Double(s.turn_ms) * 0.001,
                  partial: f & Int(DL_SCAN_PARTIAL) != 0, counterclockwise: f & Int(DL_SCAN_COUNTERCLOCKWISE) != 0,
                  bins: Array(data[header..<(header + Int(s.count))]))
    }

    /// Clockwise from the nose, rad.
    public func direction(_ bin: Int) -> Double { 2 * .pi * Double(bin) / Double(bins.count) }

    /// Horizontal distance from the centre of the drone, m; nil = nothing seen, or beyond 12.7 m.
    public func distance(_ bin: Int) -> Double? {
        guard bins.indices.contains(bin), bins[bin] != 0, bins[bin] != 255 else { return nil }
        return Double(bins[bin]) * Double(DL_SCAN_STEP_MM) * 0.001
    }

    /// Board uptime when a bin was measured. A turn starts and ends at the tail, so what lies ahead is half a turn old.
    public func time(_ bin: Int) -> Double {
        let sinceTail = counterclockwise ? bins.count * 3 / 2 - bin : bin + bins.count / 2
        return time - duration * (1 - Double(sinceTail % bins.count) / Double(bins.count))
    }
}

/// Why the board refused a CONFIG command.
public enum LinkResult: Equatable, Sendable {
    case ok, badLength, unknownCommand, badValue, armed, unsupported, failed, other(Int)

    public init(code: Int) {
        let known: [LinkResult] = [.ok, .badLength, .unknownCommand, .badValue, .armed, .unsupported, .failed]
        self = known.indices.contains(code) ? known[code] : .other(code)
    }

    /// From the ATT error of a refused write.
    public init?(attError: Int) {
        guard attError >= Int(DL_ATT_ERROR_BASE) else { return nil }
        self.init(code: attError - Int(DL_ATT_ERROR_BASE))
    }

    public var text: String {
        switch self {
        case .ok: return "Done."
        case .armed: return "Not while the motors are armed."
        case .unsupported: return "This board cannot do that."
        case .badLength, .badValue, .unknownCommand: return "The board did not accept the setting. App and board software may not match."
        case .failed, .other: return "The board could not do it."
        }
    }
}

/// Commands for the CONFIG characteristic.
public enum LinkCommand: Equatable, Sendable {
    case nop
    case save
    /// rate 0 keeps the present one.
    case ranging(on: Bool, rateHz: Int)
    case airframe(LinkInfo.Airframe)
    /// Find the zones that see the drone itself: hang it up with a metre of free space around it.
    case learnMasks(seconds: Int)
    case cancelLearning
    /// Bit n = sensor n.
    case restartSensors(UInt8)
    /// Which scanning LiDAR is fitted and where; nil = none.
    case lidar(LidarMount?)
    /// Is the ring of small sensors fitted? A new board expects it and reports what is missing.
    case ring(fitted: Bool)
    case wifi(on: Bool)

    public func encoded(sequence: UInt8, save: Bool = false) -> [UInt8] {
        let op: Int, payload: [UInt8]
        switch self {
        case .nop: (op, payload) = (Int(DL_OP_NOP), [])
        case .save: (op, payload) = (Int(DL_OP_SAVE), [])
        case let .ranging(on, rate):
            (op, payload) = (Int(DL_OP_RANGING), bytes(of: dl_op_ranging_t(enable: on ? 1 : 0, rate_hz: UInt8(clamping: rate),
                                                                        range_min_mm: 0, range_max_mm: 0)))
        case let .airframe(a): (op, payload) = (Int(DL_OP_AIRFRAME), Array(a.rawValue.utf8.prefix(1)))
        case let .learnMasks(seconds):
            (op, payload) = (Int(DL_OP_LEARN_MASKS), bytes(of: dl_op_learn_t(start: 1, seconds: UInt8(clamping: seconds), near_mm: 0)))
        case .cancelLearning: (op, payload) = (Int(DL_OP_LEARN_MASKS), bytes(of: dl_op_learn_t(start: 0, seconds: 0, near_mm: 0)))
        case let .restartSensors(bits): (op, payload) = (Int(DL_OP_RESTART_SENSORS), [bits])
        case let .lidar(m):
            func mm(_ x: Double) -> Int16 { Int16(clamping: Int((x * 1000).rounded())) }
            let p = m?.position ?? .zero
            let yaw = Int16(clamping: Int((degrees(wrapPi(m?.yaw ?? 0)) * 100).rounded()))
            (op, payload) = (Int(DL_OP_LIDAR), bytes(of: dl_op_lidar_t(type: UInt8(m?.model.rawValue ?? Int(DL_LIDAR_NONE)),
                                                                      flags: m?.inverted == true ? UInt8(DL_LIDAR_INVERTED) : 0,
                                                                      x_mm: mm(p.x), y_mm: mm(p.y), z_mm: mm(p.z), yaw_cdeg: yaw)))
        case let .ring(fitted): (op, payload) = (Int(DL_OP_RING), [fitted ? 1 : 0])
        case let .wifi(on): (op, payload) = (Int(DL_OP_WIFI), [on ? 1 : 0])
        }
        return [UInt8(op), sequence, save ? UInt8(DL_CMD_SAVE) : 0, UInt8(payload.count)] + payload
    }
}
