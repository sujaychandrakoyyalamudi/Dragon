import DragonKit
import SwiftUI

struct SettingsScreen: View {
    @EnvironmentObject private var model: AppModel

    var body: some View {
        NavigationStack {
            Form {
                Section {
                    Picker("Drone", selection: drone) { ForEach(Drone.allCases, id: \.self) { Text($0.name).tag($0) } }
                    let packs = model.settings.drone.packs
                    if packs.count > 1 {
                        Picker("Battery", selection: $model.settings.battery) { ForEach(packs, id: \.self) { Text($0.label(for: model.settings.drone)).tag($0) } }
                    } else {
                        LabeledContent("Battery", value: pack.name)
                    }
                    Toggle("First flights", isOn: $model.settings.firstFlights)
                } header: { Text("This drone") } footer: { Text(thisDrone) }
                Section {
                    if model.settings.firstFlights {
                        LabeledContent("Obstacles", value: "Open field")
                    } else {
                        Picker("Obstacles", selection: $model.settings.obstacles) {
                            Text("Careful").tag(ObstacleMode.careful)
                            Text("Open field").tag(ObstacleMode.open)
                        }
                    }
                } footer: { Text(obstacles) }
                Section {
                    Toggle("I walk on: follow me away from the start", isOn: $model.settings.walksOn).disabled(model.settings.firstFlights)
                } footer: { Text(walk) }
                Section {
                    let least = Room.least(model.settings.drone), usual = Room.usual(model.settings.drone), widest = Room.widest(model.settings.parameters())
                    limit("From the start, at most", $model.settings.radius, usual.radius, least.radius...max(widest.radius, usual.radius), "m", 1)
                    limit("Above the start, at most", $model.settings.ceiling, usual.height, least.height...max(widest.height, usual.height), "m", 1)
                } header: { Text("How far it may go") } footer: { Text(room) }
                    .disabled(model.settings.firstFlights)
                Section("Your commands") {
                    number("Come back without AirPods beyond", $model.settings.leash, 5...100, 5, "m")
                    number("Seconds without AirPods until then", $model.settings.voicePatience, 5...60, 5, "s")
                    Toggle("Land after coming back", isOn: $model.settings.landAfterReturn)
                    Toggle("Obey arm signs", isOn: $model.settings.gestures)
                    Toggle("AirPods stem: one press stops, two come back (trial)", isOn: $model.settings.stemPresses)
                    Toggle("Feet instead of metres", isOn: $model.settings.feet)
                }
                Section("Start and film") {
                    Toggle("Start the film at take-off", isOn: $model.settings.filmsAtOnce)
                    number("Your height", $model.settings.personHeight, 1.2...2.2, 0.05, "m", 2)
                }
                Section {
                    limit("Greatest distance from you", $model.settings.maxDistance, model.settings.drone == .small ? 12 : 60, 5...100, "m")
                    limit("Greatest height above you", $model.settings.maxHeight, model.settings.drone == .small ? 8 : 30, 3...60, "m")
                    limit("Strongest wind", $model.settings.maxWind, pack.wind, 2...20, "m/s")
                } header: { Text("Own limits") } footer: {
                    Text("Only for what you have measured yourself on your drone (docs/flight-test-plan.md). Off: the app's own values. A limit above the drone's own does not count.")
                }
                Section {
                    limit("Scanner, by day", $model.settings.scannerByDay, ObstacleFeed.assumed(.scan).day, 1...ObstacleFeed.most(.scan), "m")
                    limit("Scanner, in dim light", $model.settings.scannerInDimLight, ObstacleFeed.assumed(.scan).dim, 1...ObstacleFeed.most(.scan), "m")
                    limit("Phone's depth camera, by day", $model.settings.depthByDay, ObstacleFeed.assumed(.depth).day, 0.5...ObstacleFeed.most(.depth), "m")
                    limit("Phone's depth camera, in dim light", $model.settings.depthInDimLight, ObstacleFeed.assumed(.depth).dim, 0.5...ObstacleFeed.most(.depth), "m")
                    if model.settings.hasRing != false {
                        limit("Ring sensors, by day", $model.settings.ringByDay, ObstacleFeed.assumed(.ring).day, 0.1...ObstacleFeed.most(.ring), "m", 0.1)
                        limit("Ring sensors, in dim light", $model.settings.ringInDimLight, ObstacleFeed.assumed(.ring).dim, 0.1...ObstacleFeed.most(.ring), "m", 0.1)
                    }
                } header: { Text("How far the sensors see") } footer: { Text(assumed) }
                Section {
                    Toggle("Test flights", isOn: $model.settings.testFlights)
                } footer: {
                    Text("Allows “Dragon, play dead”: the app falls silent in the air as if the phone had died, and the flight controller has to bring the drone back by itself. "
                        + "The app says whether it does, and you can still say “land” or “come back”. It switches itself off after every flight.")
                }
                Section {
                    Toggle("Fly without satellites", isOn: $model.settings.withoutSatellites)
                } footer: {
                    Text("For a start where the sky is hidden. The drone then holds its place only by watching the ground: it stays low, needs light and a ground with a pattern, and "
                        + "drifts over water. Switch it off again afterwards.")
                }
            }
            .disabled(!model.mayChange)
            .navigationTitle("Settings")
        }
    }

    private func number(_ title: String, _ value: Binding<Double>, _ range: ClosedRange<Double>, _ step: Double, _ unit: String, _ digits: Int = 0) -> some View {
        Stepper(value: value, in: range, step: step) {
            HStack {
                Text(title)
                Spacer()
                Text("\(value.wrappedValue.formatted(.number.precision(.fractionLength(digits)))) \(unit)").monospacedDigit().foregroundStyle(.secondary)
            }
        }
    }

    /// Another drone comes with its standard pack.
    private var drone: Binding<Drone> { Binding(get: { model.settings.drone }, set: { model.settings.change(to: $0) }) }

    private var pack: Pack { Pack.of(model.settings.drone, model.settings.battery) }

    private var thisDrone: String {
        let s = model.settings
        var text = "\(Pack.advice(s.drone)) “First flights” is set to keep a new drone slow, below 8 metres and within 23 metres. Leave it on until the drone has shown that it flies well."
        text += " After another choice of the drone, run “Set up flight controller” again, under Drone."
        return text
    }

    private var obstacles: String {
        let s = model.settings
        guard !s.firstFlights else {
            return "Fly the first flights only over an open, empty place: with their gentle settings the drone cannot lean quickly enough to look over the whole height of its "
                + "way, as careful mode needs it."
        }
        return "Careful: the drone is set to fly no faster than its sensors can see, to go round what they see, and to stop if it finds no way. They see one level plane all round, "
            + "at the height of the drone, and a few metres of what the camera looks at; they miss thin branches, wires and glass. Nothing sees what is above, so the drone "
            + "is set to stay below \(Int(s.configuration(ObstacleFeed()).carefulCeiling)) metres above you until you allow more, on the start page or with “Dragon, ceiling 8 metres”. "
            + "Open field: you say that nothing is in the way, and the drone does not slow down."
    }

    /// How far the drone goes along, and what it does by itself when the phone fails.
    private var walk: String {
        let s = model.settings, radius = Int(s.configuration(ObstacleFeed()).maxRadius)
        if s.firstFlights { return "Not during the first flights: they are set to stay within \(radius) metres of the start, and to land where they are if the phone fails." }
        switch s.profile {
        case .retrace:
            return "Off: the drone is set to stay within \(radius) metres of the start and, if the phone fails, to fly back the way it came and land where it started."
        case .land:
            return "The drone goes along as far as you walk. If the phone fails, it is set to land where it is: do not let it follow you over water, a drop or thick brush. "
                + "(In open field mode it is set to fly towards you instead.)"
        case .open:
            return "The drone goes along as far as you walk; it needs its scanner for that. If the phone fails, it is set to climb to 5 metres, fly straight to a place where it has been, "
                + "\(s.drone == .small ? 5 : 9) metres or more from where it last knew you, and land there. Nothing on it sees what is above it: walk only where the sky is free. "
                + "(In careful mode it is set to land where it is.)"
        }
    }

    /// What more room costs.
    private var room: String {
        let s = model.settings, usual = Room.usual(s.drone), widest = Room.widest(s.parameters())
        guard !s.firstFlights else {
            let radius = Int(s.configuration(ObstacleFeed()).maxRadius)
            return "During the first flights it is set to stay within \(radius) metres of the start and below 8 metres."
        }
        var most = s
        (most.radius, most.ceiling) = (widest.radius, widest.height)
        let off: String = "Off: \(Int(usual.radius)) metres away and \(Int(usual.height)) metres up."
        let why: String = "The farther it may go, the earlier it has to turn back, because its way home is slow."
        let now: String = "As you have set it, it turns back with this battery, full, after about \(minutes(s))."
        let far: String = "With the most, \(Int(widest.radius)) metres away and \(Int(widest.height)) metres up: \(minutes(most))."
        let walk: String = "If you walk on, the distance counts from the return point that comes along, and the height above the start does not count."
        return [off, why, now, far, walk].joined(separator: " ")
    }

    private func minutes(_ s: FlightSettings) -> String {
        let full = BatteryGauge(s.inFlight, s.drone, s.battery).fullMinutes
        return String(format: "%.1f minutes in the air, %.1f in the strongest wind", full.still, full.windy)
    }

    private var assumed: String {
        func reach(_ s: ObstacleSource) -> String { "\(ObstacleFeed.assumed(s).day.formatted()) m" }
        return "The shortest distance that you have measured for each (docs/flight-test-plan.md, stage 1). The speed in careful mode follows from it. "
            + "Off: what the app assumes, by day \(reach(.scan)) for the scanner, \(reach(.depth)) for the depth camera and \(reach(.ring)) for the ring sensors, "
            + "which are an option."
    }

    @ViewBuilder private func limit(_ title: String, _ value: Binding<Double?>, _ standard: Double, _ range: ClosedRange<Double>, _ unit: String, _ step: Double = 0.5) -> some View {
        Toggle(title, isOn: Binding(get: { value.wrappedValue != nil }, set: { value.wrappedValue = $0 ? standard : nil }))
        if value.wrappedValue != nil {
            // The other drone may have other limits: show what counts.
            let shown = min(max(value.wrappedValue ?? standard, range.lowerBound), range.upperBound)
            number("", Binding(get: { shown }, set: { value.wrappedValue = $0 }), range, step, unit, 1)
        }
    }
}
