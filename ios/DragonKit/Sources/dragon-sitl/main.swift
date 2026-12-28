import DragonKit
import DragonSim
import Foundation

// Flies the app's real flight logic against ArduCopter's simulator. Normally started by ios/Tools/sitl_sessions.py, which
// also starts the simulator, steps its clock and makes the weather.

var options: [String: String] = [:]
var arguments = CommandLine.arguments.dropFirst()
while let name = arguments.popFirst() {
    guard name.hasPrefix("--"), let value = arguments.popFirst() else {
        print("""
        usage: dragon-sitl --session <name> [--connect tcp:127.0.0.1:5762] [--drone S|L] [--battery liion|lipo] [--walk on|off]
                           [--obstacles open|careful] [--scanner on|off] [--ring on|off] [--depth on|off] [--looks on|off] [--light sun|shade|dusk]
                           [--first-flights on|off] [--satellites on|off|wander] [--wind-rating on|off] [--room usual|widest] [--differ <setting>=<value>,...]
                           [--turn on|off] [--seed <n>] [--log <file>]
        --looks off: once it flies, the app cannot tell people apart any more. --turn off: the owner does not turn round before the start.
        Without options: the drone's standard pack, the scanning LiDAR and the phone's depth camera, no ring of short-range sensors, in the shade.
        sessions: \(sessions.map(\.name).joined(separator: ", "))
        """)
        exit(2)
    }
    options[String(name.dropFirst(2))] = value
}

func choice<T: RawRepresentable>(_ name: String, _ standard: T) -> T where T.RawValue == String {
    guard let text = options[name] else { return standard }
    guard let value = T(rawValue: text) ?? T(rawValue: text.uppercased()) ?? T(rawValue: text.lowercased()) else {
        print("--\(name) \(text) is unknown")
        exit(2)
    }
    return value
}

let name = options["session"] ?? "walk", session = sessions.first { $0.name == name }
guard session != nil || name == "real-time" else {
    print("no such session; there are: \(sessions.map(\.name).joined(separator: ", ")), real-time")
    exit(2)
}
var settings = FlightSettings(choice("drone", Drone.small))
settings.battery = choice("battery", settings.drone.standardPack)
settings.walksOn = options["walk"] == "on"
settings.obstacles = choice("obstacles", ObstacleMode.careful)
settings.firstFlights = options["first-flights"] == "on"
settings.withoutSatellites = options["satellites"] == "off"
session?.setUp(&settings)
if options["room"] == "widest" { settings.useAllRoom() }
let address = (options["connect"] ?? "tcp:127.0.0.1:5762").split(separator: ":").map(String.init)
guard address.count == 3, address[0] == "tcp", let port = Int(address[2]) else {
    print("--connect needs tcp:<address>:<port>")
    exit(2)
}
let seed = UInt64(options["seed"] ?? "1") ?? 1
let logFile = options["log"].flatMap { path -> FileHandle? in
    _ = FileManager.default.createFile(atPath: path, contents: nil)
    return FileHandle(forWritingAtPath: path)
}
let log = FlightLog { line in logFile?.write(Data((line + "\n").utf8)) }

guard let session else {
    guard let flight = RealTime(settings, host: address[1], port: port, log: log) else { exit(1) }
    emit("result", flight.fly())
    exit(0)
}
// What the flight controller has on purpose for this rehearsal, unlike the files: the app must not refuse to fly because of it.
let differ = (options["differ"] ?? "").split(separator: ",").reduce(into: [String: Double]()) { all, one in
    let parts = one.split(separator: "=")
    if parts.count == 2 { all[String(parts[0])] = Double(parts[1]) }
}
do {
    let airs = ["sun": SimLinkBoard.Air.sun, "shade": .shade, "dusk": .dusk]
    guard let air = airs[options["light"] ?? "shade"] else { throw SessionFailure(description: "--light is sun, shade or dusk") }
    let rig = try Rig(settings, scanner: options["scanner"] != "off", ring: options["ring"] == "on", depth: options["depth"] != "off", air: air, host: address[1], port: port,
                      people: [SimPerson(Vec3(settings.drone == .small ? 5 : 11, 0, 0), [.init(0, speed: 0, heading: 180)])] + session.others,
                      model: SimCameraModel(), seed: seed, differ: differ, log: log)
    rig.director.heedsWindRating = options["wind-rating"] != "off"
    rig.world.phone.difference = Double(options["difference"] ?? "1") ?? 1
    try rig.start()
    let flight = Flight(rig)
    flight.wanders = options["satellites"] == "wander"
    (flight.knowsPeople, flight.turnsRound) = (options["looks"] != "off", options["turn"] != "off")
    do {
        try session.fly(flight)
    } catch let error as SessionFailure {
        flight.check("session runs to its end", false, error.description)
    }
    flight.checkAudit()
    emit("result", flight.result)
} catch {
    emit("result", ["passed": false, "checks": [["name": "session runs to its end", "ok": false, "detail": "\(error)"]], "numbers": [:] as [String: Any]])
    exit(1)
}
