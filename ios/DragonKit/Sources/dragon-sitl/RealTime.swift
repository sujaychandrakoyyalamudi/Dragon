import DragonKit
import DragonSim
import Foundation

/// The app's own engine with its threads and timers, in real time: what runs on the phone, except that the simulator and a
/// simulated person take the place of Bluetooth and of the camera. All other sessions run in simulated time.
final class RealTime {
    private let engine: FlightEngine, link: RehearsalLink, crew = SimCrew()
    private let lock = NSLock()
    private var latest = FlightStatus(), ticks: [Double] = [], checks: [[String: Any]] = [], numbers: [String: Any] = [:]

    init?(_ settings: FlightSettings, host: String, port: Int, log: FlightLog) {
        guard let e = FlightEngine(settings, camera: crew, announcer: crew, log: log) else { return nil }
        engine = e
        link = RehearsalLink(settings.drone, host: host, port: port)
        e.onStatus = { [weak self] s in
            guard let self else { return }
            self.lock.lock()
            let before = (self.latest.state, self.latest.startStep?.name)
            self.latest = s
            self.ticks.append(FlightEngine.uptime)
            self.lock.unlock()
            // Whoever watches from outside plays the owner with the stop switch.
            if (s.state, s.startStep?.name) != before { emit("world", ["state": s.state.name, "step": s.startStep?.name ?? ""]) }
        }
    }

    private var status: FlightStatus {
        lock.lock()
        defer { lock.unlock() }
        return latest
    }

    private func wait(_ seconds: Double, _ done: (FlightStatus) -> Bool = { _ in false }) -> Bool {
        let end = FlightEngine.uptime + seconds
        while FlightEngine.uptime < end {
            if done(status) { return true }
            Thread.sleep(forTimeInterval: 0.05)
        }
        return false
    }

    private func check(_ name: String, _ ok: Bool, _ detail: String) {
        checks.append(["name": name, "ok": ok, "detail": detail])
        emit("check", ["name": name, "ok": ok, "detail": detail])
    }

    func fly() -> [String: Any] {
        engine.perform { [link] d in
            link.attach(d)
            d.confirmRemoteID(true)
        }
        engine.connect(link, simulated: true)
        let ready = wait(150) { $0.state == .ready }
        check("gets ready", ready, ready ? "in \(status.spoken.last ?? "")" : status.gates.filter(\.stopsFlight).map(\.text).joined(separator: "; "))
        guard ready else { return result() }
        engine.useTools(true)
        check("the tools open on the ground", wait(2) { $0.maintenance }, "")
        engine.useTools(false)
        guard wait(30, { !$0.maintenance && $0.state == .ready }) else {
            check("is ready again when the tools are closed", false, status.state.name)
            return result()
        }
        // As from the button. Then the owner outside switches "land now" off, and the simulated person raises both arms.
        engine.perform { $0.begin() }
        check("films", wait(120) { $0.state == .flying(.shot) }, "\(status.state.name): \(status.spoken.last ?? "")")
        engine.useTools(true)
        _ = wait(1)
        check("the tools stay closed in flight", !status.maintenance, "")
        _ = wait(35)
        let s = status
        check("follows the walking person", s.state == .flying(.shot) && s.tracking == .tracking, "\(s.state.name), \(s.distance.map { String(format: "%.1f m away", $0) } ?? "distance unknown")")
        engine.perform { [link] d in
            link.walking = 0
            d.command(.comeBack(land: true), .screen)
        }
        check("comes back and lands", wait(90) { $0.state == .landed }, status.state.name)
        return result()
    }

    /// The flight controller expects a heartbeat every three seconds and new velocities all the time: the rounds must be regular.
    private func result() -> [String: Any] {
        lock.lock()
        let gaps = zip(ticks.dropFirst(), ticks).map { $0 - $1 }.sorted()
        lock.unlock()
        if let longest = gaps.last {
            numbers["status_interval_s"] = [rounded(gaps[gaps.count / 2], 3), rounded(longest, 3)]
            check("runs evenly", longest < 1, String(format: "status five times a second, longest gap %.2f s", longest))
        }
        engine.disconnect()
        return ["passed": checks.allSatisfy { $0["ok"] as? Bool == true }, "checks": checks, "numbers": numbers]
    }
}
