import Foundation

/// How much is left in the drone's battery, and what state the pack is in.
///
/// The flight controller counts the charge that has flowed, but believes that every pack is full when it is plugged in. The
/// voltage at rest tells what really is in it.
public struct BatteryGauge: Sendable {
    public let pack: Pack
    /// mAh, V.
    public let capacity, lowMAh, criticalMAh, lowVoltage, criticalVoltage, armVoltage: Double
    private let cells: Double, type: BatteryType

    /// Share of the capacity, 0...1; nil = unknown.
    public private(set) var charge: Double?
    /// Average current of the last ten seconds, A.
    public private(set) var current: Double?
    /// Measured in the first hover, ohm.
    public private(set) var resistance: Double?
    /// What the drone took in the first hover of its last flight, W.
    public private(set) var hoverPower: Double?

    private struct Rest { var charge, used, voltage, current: Double }
    private var rest: Rest?
    private var time: Double?
    private var low: Double?
    private var load: (since: Double, volts: Double, amps: Double, watts: Double, count: Double)?
    private var seen: (voltage: Double, current: Double)?
    /// Voltage without the loss in the pack's resistance, and how it has fallen while the last fifth of the capacity was used.
    private var atRest: Double?
    private var fall: [(used: Double, volts: Double)] = []

    /// Below this current the drone stands with its motors off, A.
    static let restCurrent = 2.0
    /// The hover is measured for this long, after the current has settled, s.
    static let settle = 1.0, measure = 3.0

    public init(_ set: ParameterSet, _ drone: Drone, _ type: BatteryType) {
        pack = .of(drone, type)
        self.type = pack.type
        cells = drone == .small ? 4 : 6
        capacity = set["BATT_CAPACITY"] ?? 1000
        lowMAh = set["BATT_LOW_MAH"] ?? capacity * 0.25
        criticalMAh = set["BATT_CRT_MAH"] ?? capacity * 0.15
        lowVoltage = set["BATT_LOW_VOLT"] ?? 3.4 * cells
        criticalVoltage = set["BATT_CRT_VOLT"] ?? 3.3 * cells
        armVoltage = set["BATT_ARM_VOLT"] ?? 3.8 * cells
    }

    /// Volts per cell at rest and the charge they stand for; typical curves of the two chemistries.
    private static let curves: [BatteryType: [(volts: Double, charge: Double)]] = [
        .liion: [(3.0, 0), (3.3, 0.08), (3.45, 0.18), (3.6, 0.34), (3.75, 0.52), (3.9, 0.7), (4.05, 0.87), (4.18, 1)],
        .lipo: [(3.3, 0), (3.6, 0.05), (3.7, 0.15), (3.75, 0.28), (3.8, 0.43), (3.9, 0.63), (4.0, 0.79), (4.1, 0.91), (4.18, 1)],
    ]

    private static func interpolate(_ x: Double, _ points: [(Double, Double)]) -> Double {
        guard let first = points.first, let last = points.last, x > first.0 else { return points.first?.1 ?? 0 }
        for (a, b) in zip(points, points.dropFirst()) where x <= b.0 { return a.1 + (b.1 - a.1) * (x - a.0) / (b.0 - a.0) }
        return last.1
    }

    static func charge(_ type: BatteryType, cellVoltage v: Double) -> Double { interpolate(v, curves[type]?.map { ($0.volts, $0.charge) } ?? []) }
    /// Volts of a cell at rest.
    public static func cellVoltage(_ type: BatteryType, charge c: Double) -> Double { interpolate(c, curves[type]?.map { ($0.charge, $0.volts) } ?? []) }

    public mutating func update(_ t: Telemetry, _ now: Double) {
        let dt = min(max(now - (time ?? now), 0), 1)
        time = now
        if let i = t.current { current = (current ?? i) + (i - (current ?? i)) * min(dt / 10, 1) }
        if let v = t.voltage, v > 1, !t.armed, t.current ?? 0 < Self.restCurrent {
            let c = Self.charge(type, cellVoltage: v / cells)
            rest = Rest(charge: c, used: t.usedMAh ?? 0, voltage: v, current: t.current ?? 0)
            (charge, resistance, load) = (c, nil, nil)
        } else if let rest, let used = t.usedMAh {
            charge = min(max(rest.charge - (used - rest.used) / capacity, 0), 1)
        } else if rest == nil, let p = t.batteryPercent {     // app started in mid-air: only the flight controller knows
            charge = Double(p) / 100
        }
        watchVoltage(t, dt)
        // As in the flight controller, the voltage at rest counts: the current of a hover alone costs a Li-ion pack a volt.
        if t.armed, let v = atRest ?? t.voltage, v < lowVoltage + 0.02 * cells { low = low ?? now } else { low = nil }
    }

    private mutating func watchVoltage(_ t: Telemetry, _ dt: Double) {
        guard t.armed, let v = t.voltage, let i = t.current, i > Self.restCurrent, let used = t.usedMAh else {
            if !t.armed { (atRest, fall) = (nil, []) }
            return
        }
        let now = v + i * (resistance ?? pack.resistance), smooth = atRest.map { $0 + (now - $0) * min(dt / 10, 1) } ?? now
        atRest = smooth
        if used - (fall.last?.used ?? -.infinity) >= 0.02 * capacity { fall.append((used, smooth)) }
        while fall.count > 1, used - fall[1].used >= 0.2 * capacity { fall.removeFirst() }
    }

    /// Call while the drone hovers for the first time; `resistance` has the answer a few seconds later.
    public mutating func testPack(_ t: Telemetry, _ now: Double) {
        guard resistance == nil, let rest, let v = t.voltage, let i = t.current, i > 2 * Self.restCurrent else { return }
        guard var l = load else {
            (load, hoverPower) = ((now, 0, 0, 0, 0), nil)
            return
        }
        // The values come twice a second; count each only once.
        guard now - l.since > Self.settle, seen.map({ $0 != (v, i) }) ?? true else { return }
        seen = (v, i)
        // The charge that has flowed since the start lowers the voltage at rest, too.
        let resting = Self.cellVoltage(type, charge: charge ?? rest.charge), began = Self.cellVoltage(type, charge: rest.charge)
        l.volts += rest.voltage + (resting - began) * cells - v
        l.amps += i - rest.current
        l.watts += v * i
        l.count += 1
        load = l
        if now - l.since >= Self.settle + Self.measure, l.count >= 3, l.amps > 0 { (resistance, hoverPower) = (max(l.volts / l.amps, 0), l.watts / l.count) }
    }

    /// The same as a current: that of a half-used pack, as the model gives it, A. A full pack needs less for the same power.
    public var hoverCurrent: Double? { hoverPower.map { $0 / pack.hover.watts * pack.hover.amps } }
    /// Much more than calculated: less time in the air, and less strength to spare.
    public var isThirsty: Bool { hoverCurrent ?? 0 >= pack.hover.most }

    /// Seconds until the flight controller returns by itself because of the battery; nil = unknown. From the current that
    /// flows now, so wind is in it.
    public var secondsToLow: Double? { seconds(to: lowMAh, lowVoltage) }
    /// Seconds until it lands wherever it is.
    public var secondsToCritical: Double? { seconds(to: criticalMAh, criticalVoltage) }

    /// The flight controller acts when the charge has come down to its level or, with a tired or cold pack earlier, the voltage.
    private func seconds(to mAh: Double, _ volts: Double) -> Double? {
        guard let charge, let current, current > Self.restCurrent else { return nil }
        return max(min(charge * capacity - mAh, usable(until: volts) ?? .infinity), 0) * 3.6 / current
    }

    /// What can still be used until the voltage at rest has come down to this, if it goes on falling as it did lately, mAh;
    /// nil = too early to tell. That is a little too careful with a LiPo, whose voltage falls faster in the first half.
    private func usable(until volts: Double) -> Double? {
        guard let atRest, let first = fall.first, let last = fall.last, last.used - first.used >= 0.1 * capacity, first.volts > last.volts else { return nil }
        return max(atRest - volts, 0) * (last.used - first.used) / (first.volts - last.volts)
    }

    /// In the air with this charge until the drone turns back because of it, minutes: hovering in still air, as ardupilot/tools/reserve.py
    /// reckons, and in the strongest wind allowed.
    private func minutes(_ charge: Double) -> (still: Double, windy: Double) {
        let still = max(charge - lowMAh / capacity, 0) / 0.8 * pack.hoverMinutes
        return (still, still * pack.inWind)
    }

    /// Before take-off: minutes in the air with this charge.
    public var minutesLeft: (still: Double, windy: Double)? { charge.map(minutes) }
    /// ... and with a full pack.
    public var fullMinutes: (still: Double, windy: Double) { minutes(1) }

    /// Below this charge the flight controller refuses to start.
    public var leastCharge: Double { Self.charge(type, cellVoltage: armVoltage / cells) }

    /// The voltage has been at the flight controller's limit for some seconds. It waits ten.
    public func voltageIsLow(_ now: Double) -> Bool { low.map { now - $0 > 4 } ?? false }
}
