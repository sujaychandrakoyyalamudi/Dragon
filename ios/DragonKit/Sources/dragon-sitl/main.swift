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
        usage: dragon-sitl --session <name> [--connect tcp:127.0.0.1:5762] [--drone S|L] [--battery liion|lipo] [--profile retrace|open]
                           [--obstacles open|careful] [--scanner on|off] [--light sun|shade] [--first-flights on|off] [--satellites on|off]
                           [--wind-rating on|off] [--seed <n>] [--log <file>]
        Dragon-L has the scanning LiDAR, Dragon-S only with --scanner on.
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
settings.battery = choice("battery", BatteryType.liion)
settings.profile = choice("profile", ReturnProfile.retrace)
settings.obstacles = choice("obstacles", ObstacleMode.careful)
settings.firstFlights = options["first-flights"] == "on"
settings.withoutSatellites = options["satellites"] == "off"
session?.setUp(&settings)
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
do {
    let scanner = options["scanner"].map { $0 == "on" } ?? (settings.drone == .large)
    let rig = try Rig(settings, scanner: scanner, shade: options["light"] != "sun", host: address[1], port: port, people: [SimPerson(Vec3(settings.drone == .small ? 5 : 11, 0, 0), [.init(0, speed: 0, heading: 180)])],
                      model: SimCameraModel(), seed: seed, log: log)
    rig.director.heedsWindRating = options["wind-rating"] != "off"
    try rig.start()
    let flight = Flight(rig)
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
