import DragonKit
import SwiftUI

/// Everything for the bench: connection, set-up, motors, cradle, link board, readings, logs.
struct DroneScreen: View {
    @EnvironmentObject private var model: AppModel
    @AppStorage("Simulator host") private var host = ""
    @AppStorage("Simulator port") private var port = 5762

    var body: some View {
        NavigationStack {
            List {
                Section {
                    ConnectionLine()
                    if let p = model.status.boardProblem { Label(p, systemImage: "exclamationmark.triangle.fill").foregroundStyle(.orange) }
                    NavigationLink("Pair with the drone") { PairingHelp() }
                }
                Section("On the bench") {
                    NavigationLink("Set up flight controller") { SetUpView() }
                    NavigationLink("Motors") { MotorView() }
                    NavigationLink("Phone cradle") { CradleView() }
                    NavigationLink("Link board and obstacle sensors") { BoardView() }
                }
                Section("Look inside") {
                    NavigationLink("Readings") { ReadingsView() }
                    NavigationLink("Flight logs") { LogsView() }
                }
                Section {
                    TextField("Address of the computer", text: $host).textInputAutocapitalization(.never).autocorrectionDisabled().keyboardType(.URL)
                    TextField("Port", value: $port, format: .number.grouping(.never)).keyboardType(.numberPad)
                    if model.isRehearsing {
                        Button("End the rehearsal") { model.connectDrone() }
                    } else {
                        Button("Start a rehearsal") { model.rehearse(host: host.trimmingCharacters(in: .whitespaces), port: port) }.disabled(host.isEmpty)
                    }
                } header: { Text("Rehearsal without a drone") } footer: {
                    Text("ArduPilot's simulator on your Mac flies the drone, and a simulated person takes the place of the camera's picture. Start it there with "
                        + "ios/Tools/rehearse.py; it prints the address. Everything else, your voice too, works as in a real flight.")
                }
                .disabled(!model.mayChange)
            }
            .navigationTitle("Drone")
        }
    }
}

struct PairingHelp: View {
    @EnvironmentObject private var model: AppModel
    @State private var asks = false

    var body: some View {
        List {
            Section { ConnectionLine() }
            Section("Pairing") { Text(BluetoothLink.pairingHelp) }
            Section {
                Button("Forget this drone", role: .destructive) { asks = true }
                Button("Search again") { model.connectDrone() }
            } footer: { Text("The app connects by itself to the drone it was paired with. To use another one, forget this one first.") }
        }
        .navigationTitle("Pair").navigationBarTitleDisplayMode(.inline)
        .confirmationDialog("Forget this drone?", isPresented: $asks, titleVisibility: .visible) { Button("Forget", role: .destructive) { model.forgetDrone() } } message: {
            Text("Also remove it in the iPhone's settings, under Bluetooth.")
        }
    }
}

// ------------------------------------------------------------------------------------------------- the tools

/// Opens the engine's tools while its content is shown. They stay closed in flight.
private struct Tools<Content: View>: View {
    @EnvironmentObject private var model: AppModel
    @ViewBuilder let content: Content

    var body: some View {
        List {
            if model.status.connection != .on {
                Label("Connect the drone first.", systemImage: "antenna.radiowaves.left.and.right.slash")
            } else if !model.status.maintenance {
                Label("The tools open while the drone stands still.", systemImage: "hourglass")
            }
            content.disabled(!model.status.maintenance)
        }
        .onAppear { model.engine.useTools(true) }
        .onDisappear { model.engine.useTools(false) }
    }
}

struct SetUpView: View {
    @EnvironmentObject private var model: AppModel
    @State private var keepTuning = true
    @State private var asks = false

    var body: some View {
        Tools {
            Section {
                LabeledContent("Drone", value: model.settings.drone.name)
                LabeledContent("Battery", value: model.settings.battery.name(for: model.settings.drone))
                LabeledContent("First flights", value: model.settings.firstFlights ? "on: slow, low and near" : "off")
                Toggle("Keep what was tuned on this drone", isOn: $keepTuning)
                Button("Write the settings") { asks = true }.disabled(isBusy)
            } footer: {
                Text("Writes \(model.settings.parameters().items.count) settings into the flight controller, restarts it, and reads them all back. Do this once for a new drone; "
                    + "another battery type or “First flights” need only the few settings that the app writes by itself before the take-off. Calibrations stay. Before that, copy the guard script to the memory card (ios/README.md).")
            }
            if let step = model.status.setUp { Section("Progress") { progress(step) } }
        }
        .navigationTitle("Set up").navigationBarTitleDisplayMode(.inline)
        .confirmationDialog("Are the propellers off?", isPresented: $asks, titleVisibility: .visible) {
            Button("They are off. Write.") { model.engine.setUpFlightController(model.settings.parameters(), keepTuning: keepTuning) }
        }
    }

    private var isBusy: Bool {
        switch model.status.setUp {
        case .writing?, .restarting?, .verifying?: return true
        case .finished?, .failed?, nil: return false
        }
    }

    @ViewBuilder private func progress(_ s: FlightControllerSetup.Step) -> some View {
        switch s {
        case let .writing(pass, done, of): ProgressView(value: Double(done), total: Double(max(of, 1))) { Text(pass == 1 ? "Writing" : "Writing what the restart made possible") }
        case .restarting: ProgressView { Text("The flight controller restarts") }
        case let .verifying(done, of): ProgressView(value: Double(done), total: Double(max(of, 1))) { Text("Reading back") }
        case let .finished(written): Label("Done. \(written) settings were new, all are verified.", systemImage: "checkmark.circle.fill").foregroundStyle(.green)
        case let .failed(why, wrong):
            Label(why, systemImage: "xmark.octagon.fill").foregroundStyle(.red)
            ForEach(Array(wrong.prefix(20).enumerated()), id: \.offset) { _, m in
                LabeledContent(m.name, value: "\(m.found.map { $0.formatted() } ?? "missing"), should be \(m.wanted.formatted())").font(.footnote)
            }
        }
    }
}

struct MotorView: View {
    @EnvironmentObject private var model: AppModel
    @State private var propellersOff = false
    @State private var answer = ""

    private static let motors = [(1, "front right", "counter-clockwise"), (2, "rear right", "clockwise"), (3, "rear left", "counter-clockwise"), (4, "front left", "clockwise")]

    var body: some View {
        Tools {
            Section {
                Toggle("All four propellers are off", isOn: $propellersOff)
                ForEach(Self.motors, id: \.0) { n, place, turn in
                    Button { turnOn(n) } label: {
                        VStack(alignment: .leading) {
                            Text("Motor \(n): \(place)")
                            Text("must turn \(turn), seen from above").font(.footnote).foregroundStyle(.secondary)
                        }
                    }
                    .disabled(!propellersOff)
                }
                if !answer.isEmpty { Text(answer) }
            } footer: {
                Text("Each turns slowly for two seconds. If the wrong motor turns, the four signal wires are mixed up. If it turns the wrong way, swap two of its three wires. "
                    + "A drone with one wrong motor flips over at take-off.")
            }
            Section {
                LabeledContent("Phone shakes", value: model.vibration.map { "\($0.formatted(.number.precision(.fractionLength(2)))) m/s²" } ?? "–")
                LabeledContent("Stop switch", value: model.status.stopSwitch?.title ?? "–")
            }
        }
        .navigationTitle("Motors").navigationBarTitleDisplayMode(.inline)
    }

    private func turnOn(_ n: Int) {
        answer = "Motor \(n) …"
        model.engine.testMotor(n) { outcome in
            let text: String
            switch outcome {
            case .accepted: text = "Motor \(n) turns now."
            case .refused: text = "The flight controller refuses. Is the battery connected, and has it just started?"
            case .noAnswer: text = "The flight controller does not answer."
            }
            DispatchQueue.main.async { answer = text }
        }
    }
}

struct CradleView: View {
    @EnvironmentObject private var model: AppModel
    @State private var angle = 0.0

    /// As far as the flight controller is set to turn it.
    @State private var range = -1.0...1.0

    var body: some View {
        let hangs = model.motion.mounting != nil
        Tools {
            Section {
                Slider(value: $angle, in: range, step: 1) { Text("Camera angle") } minimumValueLabel: { Text("down") } maximumValueLabel: { Text("up") }
                    .onChange(of: angle) { _, new in model.engine.testCradle(new * .pi / 180) }
                Stepper("Wanted: \(Int(angle))°", value: $angle, in: range, step: 1)
                LabeledContent("The phone measures", value: hangs ? "\(Int((model.scene.elevation * 180 / .pi).rounded()))°" : "phone does not hang in landscape")
                LabeledContent("Phone shakes", value: model.vibration.map { "\($0.formatted(.number.precision(.fractionLength(2)))) m/s²" } ?? "–")
            } footer: {
                Text("Step 8 of the set-up in ardupilot/README.md. At −10° put the arm on the servo so that the phone hangs 10° down. Then write down what the phone measures at −34° "
                    + "and at 14°: that gives the servo's end points. In the end −70°, 0° and 50° must agree within two degrees, the servo must not buzz, and the camera must "
                    + "stay level when you tilt the drone.")
            }
        }
        .navigationTitle("Cradle").navigationBarTitleDisplayMode(.inline)
        .onAppear {
            let settings = model.settings.parameters()
            range = min(settings["MNT1_PITCH_MIN"] ?? 0, -1)...max(settings["MNT1_PITCH_MAX"] ?? 0, 1)
        }
        .task {
            // Repeats the last command, as the flight logic does.
            while !Task.isCancelled {
                model.engine.testCradle(angle * .pi / 180)
                try? await Task.sleep(nanoseconds: 500_000_000)
            }
        }
    }
}

struct BoardView: View {
    @EnvironmentObject private var model: AppModel
    @State private var answer = ""
    @State private var scannerFront = 0

    var body: some View {
        List {
            if let b = model.status.board {
                ForEach(b.warnings, id: \.self) { Label($0, systemImage: "exclamationmark.triangle.fill").foregroundStyle(.orange) }
                sensors(b)
                ring
                scanner
                if b.sensorsFitted != 0, model.settings.hasRing != false { learning(b) }
                Section { Button("Store the board's settings") { order(.save) } }
                connection(b)
            } else {
                Text("The link board has not reported yet.")
            }
            if let i = model.status.info {
                Section("Board") {
                    LabeledContent("Hardware", value: i.board)
                    LabeledContent("Software", value: "\(i.firmware) \(i.build)")
                    LabeledContent("Set up for", value: "Dragon-\(i.airframe.rawValue)")
                    LabeledContent("Places of the sensors", value: i.customLayout ? "changed by hand" : i.provisionalLayout ? "provisional" : "from the plans")
                    Button("Set up for \(model.settings.drone.name)") { order(.airframe(model.settings.drone == .small ? .small : .large)) }
                }
            }
            if !answer.isEmpty { Section { Text(answer) } }
        }
        .navigationTitle("Link board").navigationBarTitleDisplayMode(.inline)
        .onAppear {
            let yaw = (model.status.info?.lidar ?? .place(on: model.settings.drone)).yaw
            scannerFront = (Int((yaw * 180 / .pi / 90).rounded()) + 4) % 4 * 90
        }
    }

    private func sensors(_ b: LinkStatus) -> some View {
        let ring = b.sensorsFitted.nonzeroBitCount
        return Section {
            LabeledContent("Scanning LiDAR", value: !b.lidarFitted ? "none" : b.lidarOK ? "works" : "silent")
            LabeledContent("Ring sensors", value: ring == 0 ? "none" : "\((b.sensorsFitted & b.sensorsOK).nonzeroBitCount) of \(ring) work")
            LabeledContent("Nearest obstacle", value: b.nearest.map { "\(metres($0.distance)), \(Int($0.bearing))° from the nose" } ?? "nothing in reach")
            if ring > 0 { LabeledContent("Free space above", value: b.clearanceAbove.map(metres) ?? "nothing in reach") }
        } header: { Text("Sensors") } footer: {
            Text(b.lidarFitted ? "The scanning LiDAR sees one level plane all round, at its own height. What is higher or lower it does not see."
                : "Without the scanning LiDAR the drone cannot see to its sides or behind.")
        }
    }

    /// The app passes the answer on to the board.
    private var ring: some View {
        Section {
            Picker("Ring of small sensors", selection: $model.settings.hasRing) {
                if model.settings.hasRing == nil { Text("not said yet").tag(Bool?.none) }
                Text("not fitted").tag(Bool?.some(false))
                Text("fitted").tag(Bool?.some(true))
            }
            .disabled(!model.mayChange)
        } header: { Text("Does this drone have the ring of small sensors?") } footer: {
            Text("Six of them look round and one looks up. They are an option. A new link board looks for them and keeps the drone on the ground without them, until you "
                + "have said here that there are none.")
        }
    }

    private func learning(_ b: LinkStatus) -> some View {
        Section {
            switch b.learning {
            case .running: ProgressView(value: Double(b.learnPercent), total: 100) { Text("Looking for the drone's own parts") }
            case .done: Label("Learnt. Now store it.", systemImage: "checkmark.circle").foregroundStyle(.green)
            case .notClear: Label("Something was within a metre. Try again with more space.", systemImage: "xmark.circle").foregroundStyle(.red)
            case .noData: Label("No data from the sensors.", systemImage: "xmark.circle").foregroundStyle(.red)
            case .idle, .cancelled: EmptyView()
            }
            Button("Learn what the sensors see of the drone") { order(.learnMasks(seconds: 10)) }.disabled(b.learning == .running)
            Button("Restart the ring sensors") { order(.restartSensors(b.sensorsFitted)) }
        } header: { Text("Ring sensors") } footer: {
            Text("Once after building: hang the drone up with a metre of free space around it, propellers and phone in place, then let the board learn which directions are hidden "
                + "by the drone itself.")
        }
    }

    private var scanner: some View {
        Section {
            Picker("Its front points to", selection: $scannerFront) {
                Text("the nose").tag(0)
                Text("the right").tag(90)
                Text("the tail").tag(180)
                Text("the left").tag(270)
            }
            ForEach(LidarMount.Model.allCases, id: \.self) { m in
                Button("Fitted: \(m.name)") {
                    order(.lidar(LidarMount(m, position: LidarMount.place(on: model.settings.drone).position, yaw: Double(scannerFront) * .pi / 180)))
                }
            }
            Button("Not fitted") { order(.lidar(nil)) }
        } header: { Text("Scanning LiDAR") } footer: {
            Text("Then check it: walk once round the drone, two metres away. “Nearest obstacle” must follow you: 0° in front of the nose, 90° on its right.")
        }
    }

    private func connection(_ b: LinkStatus) -> some View {
        Section("Connection") {
            LabeledContent("Longest silence", value: "\(model.status.longestSilence.formatted(.number.precision(.fractionLength(2)))) s")
            LabeledContent("Lost on the way to the drone", value: "\(b.lostToFlightController)")
            LabeledContent("Important messages lost", value: "\(b.importantLost)")
            LabeledContent("Telemetry skipped", value: "\(b.telemetrySkipped)")
            LabeledContent("Errors on the wire", value: "\(b.errorsFromFlightController)")
            LabeledContent("Packet size, interval", value: "\(b.notificationSize) bytes, \(Int((b.connectionInterval * 1000).rounded())) ms")
        }
    }

    private func metres(_ d: Double) -> String { "\(d.formatted(.number.precision(.fractionLength(1)))) m" }

    private func order(_ c: LinkCommand) {
        answer = "Asking the board …"
        // What was learnt is stored by its own button, everything else at once.
        var stores = c != .save
        if case .learnMasks = c { stores = false }
        model.engine.configureBoard(c, save: stores) { r in DispatchQueue.main.async { answer = r?.text ?? "The board does not answer." } }
    }
}

// ------------------------------------------------------------------------------------------------ look inside

struct ReadingsView: View {
    @EnvironmentObject private var model: AppModel

    var body: some View {
        let t = model.status.telemetry
        List {
            Section("Flight controller") {
                LabeledContent("Software", value: t.version ?? "–")
                LabeledContent("Mode", value: t.mode.map { "\($0)" } ?? "–")
                LabeledContent("Motors", value: t.armed ? "armed" : "off")
                LabeledContent("Ready by its own checks", value: t.prearmOK ? "yes" : "no")
                LabeledContent("Guard script", value: t.guardVersion.map { "version \($0)" } ?? "not heard")
                LabeledContent("Stop switch", value: model.status.stopSwitch?.title ?? "–")
                if let text = model.status.text { LabeledContent("Last message", value: text.text) }
                ForEach(t.armingProblems, id: \.self) { Text($0).foregroundStyle(.orange) }
            }
            Section {
                LabeledContent("Satellites", value: "\(t.satellites), accuracy \(number(t.hdop, 1))")
                LabeledContent("Height above the ground", value: "\(number(t.state?.heightAboveGround, 2)) m")
                LabeledContent("Roll, pitch, heading", value: t.state.map { "\(degrees($0.roll))°, \(degrees($0.pitch))°, \(degrees($0.yaw))°" } ?? "–")
                LabeledContent("Wanders in the last minute", value: "\(number(t.wander.lastMinute, 1)) m")
                LabeledContent("Most in one minute of ten", value: "\(number(t.wander.most, 1)) m")
            } header: { Text("Position") } footer: { Text(wanders) }
            Section("Battery") {
                LabeledContent("Voltage", value: "\(number(t.voltage, 2)) V")
                LabeledContent("Current", value: "\(number(t.current, 1)) A")
                LabeledContent("Used", value: "\(number(t.usedMAh, 0)) mAh")
            }
            Section("Vibration") {
                LabeledContent("Flight controller", value: t.vibration.map { "\(number($0.x, 1)), \(number($0.y, 1)), \(number($0.z, 1)) m/s²" } ?? "–")
                LabeledContent("Phone", value: "\(number(model.vibration, 2)) m/s²")
            }
            Section {
                LabeledContent("On the scene", value: model.light.map { "\($0.formatted(.number.precision(.significantDigits(2)))) lux" } ?? "–")
            } header: { Text("Light") } footer: {
                Text("From the camera's exposure: 50,000 and more in the sun, 5,000 on a dull day, 100 at dusk. The sensors see farther in dim light.")
            }
            Section {
                LabeledContent("Pictures searched", value: "\(number(model.load.perSecond, 0)) per second")
                LabeledContent("One picture takes", value: "\(number(1000 * model.load.picture, 0)) ms")
                LabeledContent("Comparing one person takes", value: "\(number(1000 * model.load.comparison, 0)) ms")
            } header: { Text("Looking for people") } footer: {
                Text("While you stand in the picture. The app needs 10 pictures per second. It compares up to four people five times a second, so one comparison may take 40 ms.")
            }
            Section {
                LabeledContent("Swing figure", value: number(model.status.swing, 0))
                LabeledContent("Hover current", value: "\(number(model.status.hoverCurrent, 1)) A, calculated \(number(pack.hover.amps, 1)) A")
            } header: { Text("Last hover") } footer: { Text(lastHover) }
        }
        .navigationTitle("Readings").navigationBarTitleDisplayMode(.inline)
    }

    private var pack: Pack { Pack.of(model.settings.drone, model.settings.battery) }

    private let wanders = "How far the satellite position moves although the drone stands still on the ground. Leave it there for eleven minutes, under an open sky, and note "
        + "the second number. The gaps to walls and trees allow for \(PositionWander.expected.formatted(.number.precision(.fractionLength(1)))) m."

    private var lastHover: String {
        "Swing figure: how fast the drone tips to and fro while it hovers, in degrees per second. In a light wind it should stay below \(Int(SwingGauge.most)). "
            + "More means that its tuning does not suit it. Hover current: what it needed right after the take-off, worked out for a half-used pack. "
            + "From \(number(pack.hover.most, 1)) A up: \(Pack.tooMuch)"
    }

    private func number(_ x: Double?, _ digits: Int) -> String { x.map { $0.formatted(.number.precision(.fractionLength(digits))) } ?? "–" }
    private func degrees(_ x: Double) -> Int { Int((x * 180 / .pi).rounded()) }
}

struct LogsView: View {
    @State private var logs: [URL] = []

    var body: some View {
        List {
            ForEach(logs, id: \.self) { f in
                ShareLink(item: f) {
                    LabeledContent(f.deletingPathExtension().lastPathComponent, value: ByteCountFormatter.string(fromByteCount: Int64(Folders.size(f)), countStyle: .file))
                }
            }
            .onDelete {
                $0.map { logs[$0] }.forEach { try? FileManager.default.removeItem(at: $0) }
                load()
            }
        }
        .overlay { if logs.isEmpty { ContentUnavailableView("No logs yet", systemImage: "doc.text") } }
        .navigationTitle("Flight logs").navigationBarTitleDisplayMode(.inline)
        .onAppear(perform: load)
    }

    private func load() { logs = Folders.files(Folders.logs, ["jsonl"]) }
}
