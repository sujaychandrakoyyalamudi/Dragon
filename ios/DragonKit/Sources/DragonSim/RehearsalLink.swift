import DragonKit
import Foundation

/// A rehearsal without a drone: ArduPilot's simulator over TCP, plus a simulated person in front of a simulated camera. It
/// takes the place of the Bluetooth connection, and plays the phone's camera, its motion sensors and the link board. The stop switch
/// is at the simulator (ios/Tools/rehearse.py). The simulated person does what the app asks for: turns round once when "land now" has
/// gone off, raises both arms some seconds later, unless somebody has given the sign by voice before, and walks when the drone films.
public final class RehearsalLink: Transport, @unchecked Sendable {
    /// What the camera sees, for the screen; on the flight queue.
    public var onPicture: (([Detection], Int?) -> Void)?
    /// Speed of the person while the drone flies its shot, m/s.
    public var walking = 1.4 { didSet { act = nil } }

    private let link: TCPLink
    private let drone: Drone
    private let clock: () -> Double
    private var director: Director?
    private var world: SimWorld?
    private var parser = MAVLinkParser()
    /// What the person does at present.
    private enum Act { case stands, turnsRound, walks }
    private var act: Act?
    /// When the person raises both arms.
    private var signAt: Double?

    public init(_ drone: Drone, host: String, port: Int, clock: @escaping () -> Double = { FlightEngine.uptime }) {
        link = TCPLink(host: host, port: port)
        (self.drone, self.clock) = (drone, clock)
    }

    /// Whose eyes and ears this is. Call it on the flight queue before the connection is made (`FlightEngine.perform`).
    public func attach(_ d: Director) { director = d }

    /// The phone as the flight logic is told about it: at the simulator's place, hanging in its cradle.
    public static var phone: PhoneStatus {
        var p = PhoneStatus()
        (p.place, p.light, p.hasDepth) = (GeoPoint(latitude: 40, longitude: -100), SimLinkBoard.Air.shade.light, true)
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
        new.phone.depthReach = 5
        new.phone.onFrame = { [weak self] people, subject in self?.onPicture?(people, subject) }
        (world, parser, act) = (new, MAVLinkParser(), nil)
        d.sensorLayout(new.board.mounts, new.board.scannerMount)
        d.sensorHealth(new.board.health)
        d.phone(Self.phone)
    }

    private func receive(_ bytes: [UInt8]) {
        guard let world, let director else { return }
        var due = false
        parser.feed(bytes) { if world.receive($0) { due = true } }
        guard due else { return }
        let now = clock()
        var isAsked = false
        if case .waitForSign? = director.startStep { isAsked = true }
        let next: Act = director.state.isSteering ? .walks : isAsked ? .turnsRound : .stands
        if next != act {
            act = next
            world.phone.people[0].legs = legs(next, from: now)
        }
        world.step(now, director)
        guard isAsked else { return signAt = nil }
        let at = signAt ?? now + 8
        signAt = at
        if now >= at {
            signAt = nil
            director.gesture(.bothArmsUp)
        }
    }

    /// Looks at the drone, which stands south of the person. The rounds lead along a square, 20 m wide.
    private func legs(_ act: Act, from start: Double) -> [SimPerson.Leg] {
        let stands = SimPerson.Leg(0, speed: 0, heading: 180)
        switch act {
        case .stands: return [stands]
        case .turnsRound: return [stands] + (1...8).map { SimPerson.Leg(start + 0.4 * Double($0), speed: 0, heading: 180 + 45 * Double($0)) }
        case .walks:
            guard walking > 0 else { return [stands] }
            let side = 20 / walking
            return [stands] + (0..<200).map { SimPerson.Leg(start + 2 + Double($0) * side, speed: walking, heading: 90 * Double($0 + 1)) }
        }
    }

    public func stop() {
        link.stop()
        world = nil
    }

    public func send(_ bytes: [UInt8], _ kind: FrameKind) { link.send(bytes, kind) }
    public func configure(_ command: LinkCommand, save: Bool, _ done: @escaping (LinkResult?) -> Void) { done(nil) }
}
