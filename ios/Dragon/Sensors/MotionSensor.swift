import CoreMotion
import DragonKit

/// Where the camera looks and how much the phone shakes, a hundred times a second from its motion sensors.
final class MotionSensor: @unchecked Sendable {
    /// Every second reading, on the sensor's own queue.
    var onAttitude: ((CameraAttitude) -> Void)?

    private let manager = CMMotionManager(), readings = OperationQueue(), lock = NSLock()
    private var hanging: Mounting?, flies = false
    private var last: [CameraAttitude] = []
    private var number = 0, slow = Vec3.zero, shake = 0.0

    private func locked<T>(_ work: () -> T) -> T {
        lock.lock()
        defer { lock.unlock() }
        return work()
    }

    /// Which way up the phone hangs; nil = it does not hang in landscape.
    var mounting: Mounting? { locked { hanging } }

    /// In the air it stays as it was at the start: a camera that looks straight down does not know which way up it hangs.
    var isFlying: Bool {
        get { locked { flies } }
        set { locked { flies = newValue } }
    }

    /// Effective value of everything faster than about 10 Hz, m/s²; nil = no sensor.
    var vibration: Double? { locked { last.isEmpty ? nil : shake.squareRoot() } }

    func start() {
        guard manager.isDeviceMotionAvailable, !manager.isDeviceMotionActive else { return }
        readings.maxConcurrentOperationCount = 1
        readings.qualityOfService = .userInteractive
        manager.deviceMotionUpdateInterval = 0.01
        manager.startDeviceMotionUpdates(to: readings) { [weak self] m, _ in if let self, let m { self.take(m) } }
    }

    private func take(_ m: CMDeviceMotion) {
        let g = Vec3(m.gravity.x, m.gravity.y, m.gravity.z), a = Vec3(m.userAcceleration.x, m.userAcceleration.y, m.userAcceleration.z) * 9.80665
        let new: CameraAttitude? = locked {
            if !flies { hanging = Mounting(gravity: g) }
            // Whatever changes more slowly than about 10 Hz is flying, not shaking.
            slow = slow + (a - slow) * 0.39
            let fast = a - slow
            shake += (fast.dot(fast) - shake) * 0.01
            guard let m2 = hanging, let c = CameraAttitude(time: m.timestamp, gravity: g, m2) else { return nil }
            last.append(c)
            if last.count > 200 { last.removeFirst(100) }
            number += 1
            return number % 2 == 0 ? c : nil
        }
        if let new { onAttitude?(new) }
    }

    /// The reading nearest to a time within the last second.
    func attitude(at time: Double) -> CameraAttitude? {
        locked { last.suffix(100).min { abs($0.time - time) < abs($1.time - time) } }
    }

    var roll: Double { locked { last.last?.roll ?? 0 } }
}
