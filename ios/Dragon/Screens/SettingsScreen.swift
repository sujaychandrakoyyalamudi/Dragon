import DragonKit
import SwiftUI

struct SettingsScreen: View {
    @EnvironmentObject private var model: AppModel

    var body: some View {
        NavigationStack {
            Form {
                Section {
                    Picker("Drone", selection: $model.settings.drone) { ForEach(Drone.allCases, id: \.self) { Text($0.name).tag($0) } }
                    Picker("Battery", selection: $model.settings.battery) {
                        ForEach(BatteryType.allCases, id: \.self) { Text($0.name(for: model.settings.drone)).tag($0) }
                    }
                    Toggle("First flights", isOn: $model.settings.firstFlights)
                } header: { Text("This drone") } footer: {
                    Text("Drone, battery and first flights are part of the flight controller's settings. After a change, run “Set up flight controller” again, under Drone. "
                        + "“First flights” keeps a new drone slow, below 8 metres and within 23 metres. Leave it on until the drone has shown that it flies well.")
                }
                Section {
                    Picker("Obstacles", selection: $model.settings.obstacles) {
                        Text("Careful").tag(ObstacleMode.careful)
                        Text("Open field").tag(ObstacleMode.open)
                    }
                } footer: {
                    Text("Careful: the drone flies no faster than its sensors can see, goes round what they see, and stops if it finds no way. The sensors are a help and no "
                        + "promise: they miss thin branches, wires and glass. Open field: you say that nothing is in the way, and the drone does not slow down.")
                }
                Section {
                    Picker("When the phone fails", selection: $model.settings.profile) {
                        Text("Back the way it came").tag(ReturnProfile.retrace)
                        Text("Towards me").tag(ReturnProfile.open)
                    }
                } footer: {
                    Text("If the app stops, the flight controller brings the drone back by itself. Back the way it came: along its own path to the take-off point; best near trees and "
                        + "houses. Towards me: straight to a place where it has been on this flight, \(model.settings.drone == .small ? 5 : 9) metres or more from you, for walks in open "
                        + "country; it does not look for obstacles. "
                        + "During the first flights it is always the first one.")
                }
                Section("Your commands") {
                    number("Come back without AirPods beyond", $model.settings.leash, 5...100, 5, "m")
                    number("Seconds without AirPods until then", $model.settings.voicePatience, 5...60, 5, "s")
                    Toggle("Land after coming back", isOn: $model.settings.landAfterReturn)
                    Toggle("Obey arm signs", isOn: $model.settings.gestures)
                    Toggle("AirPods stem: one press stops, two come back (trial)", isOn: $model.settings.stemPresses)
                    Toggle("Feet instead of metres", isOn: $model.settings.feet)
                }
                Section("Start and film") {
                    number("Countdown", $model.settings.startDelay, 5...60, 5, "s")
                    Toggle("Start the film at take-off", isOn: $model.settings.filmsAtOnce)
                    number("Your height", $model.settings.personHeight, 1.2...2.2, 0.05, "m", 2)
                }
                Section {
                    limit("Greatest distance", $model.settings.maxDistance, model.settings.drone == .small ? 12 : 60, 5...100, "m")
                    limit("Greatest height above you", $model.settings.maxHeight, model.settings.drone == .small ? 8 : 30, 3...60, "m")
                    limit("Strongest wind", $model.settings.maxWind, model.settings.drone == .small ? 7 : 11, 2...20, "m/s")
                    limit("Ring sensors see", $model.settings.ringReach, 2.5, 1...4, "m")
                    limit("Scanning LiDAR sees", $model.settings.scannerReach, 6, 2...12, "m")
                } header: { Text("Own limits") } footer: {
                    Text("Only for what you have measured yourself on your drone (docs/flight-test-plan.md). Off: the app's own values. A limit above the drone's own does not count.")
                }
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

    @ViewBuilder private func limit(_ title: String, _ value: Binding<Double?>, _ standard: Double, _ range: ClosedRange<Double>, _ unit: String) -> some View {
        Toggle(title, isOn: Binding(get: { value.wrappedValue != nil }, set: { value.wrappedValue = $0 ? standard : nil }))
        if value.wrappedValue != nil {
            number("", Binding(get: { value.wrappedValue ?? standard }, set: { value.wrappedValue = $0 }), range, 0.5, unit, 1)
        }
    }
}
