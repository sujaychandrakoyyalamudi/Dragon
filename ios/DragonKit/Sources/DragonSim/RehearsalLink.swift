import DragonKit
import Foundation

/// A rehearsal without a drone: ArduPilot's simulator over TCP, plus a simulated person in front of a simulated camera. It
/// takes the place of the Bluetooth connection, and plays the phone's camera, its motion sensors and the link board.
public final class RehearsalLink: Transport, @unchecked Sendable {
    /// What the camera sees, for the screen; on the flight queue.
    public var onPicture: (([Detection], Int?) -> Void)?
    /// Speed of the person once the drone is in the air, m/s.
    public var walking = 1.4

    private let link: TCPLink
    private let drone: Drone, scanner: Bool
    private let clock: () -> Double
    private var director: Director?
    private var world: SimWorld?
    private var parser = MAVLinkParser()
    private var inAir = false

    public init(_ drone: Drone, scanner: Bool? = nil, host: String, port: Int, clock: @escaping () -> Double = { FlightEngine.uptime }) {
        link = TCPLink(host: host, port: port)
        (self.drone, self.scanner, self.clock) = (drone, scanner ?? (drone == .large), clock)
    }

    /// Whose eyes and ears this is. Call it on the flight queue before the connection is made (`FlightEngine.perform`).
    public func attach(_ d: Director) { director = d }

    /// The phone as the flight logic is told about it: at the simulator's place, hanging in its cradle.
    public static var phone: PhoneStatus {
        var p = PhoneStatus()
        (p.place, p.isDim) = (GeoPoint(latitude: 40, longitude: -100), true)
        return p
    }

    public func start(on queue: DispatchQueue, _ events: @escaping (LinkEvent) -> Void) {
        link.start(on: queue) { [weak self] e in
            events(e)
            switch e {
            case .connected: self?.begin()
            case let .received(bytes): self?.receive(bytes)
            default: self?.world = nil
            }
        }
    }

    private func begin() {
        guard let d = director else { return }
        // The board is wired to the flight controller, and only a simulator tells the truth about the drone's motion.
        let board = LinkWriter(system: 1, component: 196) { [link] bytes, kind in link.send(bytes, kind) }
        for (message, hz) in SimWorld.truth {
            board.send(MAV.CommandLong(param1: Float(message), param2: Float(1e6 / hz), command: MAV.Cmd.setMessageInterval, targetSystem: 1, targetComponent: 1))
        }
        let person = SimPerson(Vec3(drone == .small ? 5 : 11, 0, 0), [.init(0, speed: 0, heading: 180)])
        let new = SimWorld(drone, [person], board: board)
        new.board.scannerFitted = scanner
        (new.board.ringReach, new.board.scannerReach) = (3.5, 10)
        new.phone.onFrame = { [weak self] people, subject in self?.onPicture?(people, subject) }
        (world, parser, inAir) = (new, MAVLinkParser(), false)
        d.sensorLayout(new.board.mounts, new.board.scannerMount)
        d.sensorHealth(SensorHealth(fitted: 7))
        d.phone(Self.phone)
    }

    private func receive(_ bytes: [UInt8]) {
        guard let world, let director else { return }
        var due = false
        parser.feed(bytes) { if world.receive($0) { due = true } }
        guard due else { return }
        let now = clock()
        if director.state.isInAir != inAir {
            inAir.toggle()
            world.phone.people[0].legs = inAir ? rounds(from: now + 10) : [.init(0, speed: 0, heading: 180)]
        }
        world.step(now, director)
    }

    /// Rounds of a square, 20 m wide.
    private func rounds(from start: Double) -> [SimPerson.Leg] {
        let side = 20 / walking
        return (0..<200).map { i -> SimPerson.Leg in
            let n = Double(i)
            return SimPerson.Leg(start + n * side, speed: walking, heading: 90 * (n + 1))
        }
    }

    public func stop() {
        link.stop()
        world = nil
    }

    public func send(_ bytes: [UInt8], _ kind: FrameKind) { link.send(bytes, kind) }
    public func configure(_ command: LinkCommand, save: Bool, _ done: @escaping (LinkResult?) -> Void) { done(nil) }
}
