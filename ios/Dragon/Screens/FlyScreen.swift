import DragonKit
import SwiftUI

/// Before the start: picture, checklist, what to fly, and the big button.
struct FlyScreen: View {
    @EnvironmentObject private var model: AppModel
    @EnvironmentObject private var voice: Voice

    var body: some View {
        NavigationStack {
            GeometryReader { g in
                let wide = g.size.width > g.size.height
                let layout = wide ? AnyLayout(HStackLayout(alignment: .top, spacing: 12)) : AnyLayout(VStackLayout(spacing: 8))
                layout {
                    picture.frame(maxWidth: wide ? g.size.width * 0.55 : .infinity)
                    VStack(spacing: 0) {
                        ScrollView { controls.padding(.horizontal) }
                        start
                    }
                }
            }
            .navigationTitle(model.settings.drone.name)
            .navigationBarTitleDisplayMode(.inline)
        }
    }

    @ViewBuilder private var picture: some View {
        if model.isRehearsing {
            RehearsalView(scene: model.scene) { model.select($0) }
        } else {
            CameraView(session: model.camera.session, scene: model.scene, mounting: model.motion.mounting ?? .upright) { model.select($0) }
                .aspectRatio(16 / 9, contentMode: .fit)
                .overlay(alignment: .topTrailing) {
                    Picker("Lens", selection: $model.lens) { ForEach(Camera.Lens.allCases) { Text($0.title).tag($0) } }
                        .pickerStyle(.segmented).frame(width: 130).background(.black.opacity(0.6), in: Capsule())
                        .environment(\.colorScheme, .dark).padding(8)      // it lies on the picture, which is never white all over
                }
                .overlay { if let p = model.camera.problem { Text(p).padding().background(.black).foregroundStyle(.white) } }
        }
    }

    /// How surely the camera tells the chosen person from the others.
    private var likeness: String? {
        let people = model.scene.people
        func percent(_ x: Double) -> String { "\(Int((100 * x).rounded())) %" }
        func others(than i: Int?) -> Double? { people.indices.filter { $0 != i }.compactMap { people[$0].likeness?.value }.max() }
        guard let i = model.scene.subject, people.indices.contains(i), let me = people[i].likeness?.value else {
            return others(than: nil).map { "I do not recognise you here. Looks like you: \(percent($0)) at the most." }
        }
        return "Green frame: looks like you, \(percent(me))." + (others(than: i).map { " Others: \(percent($0)) at the most." } ?? "")
    }

    private var controls: some View {
        VStack(alignment: .leading, spacing: 14) {
            ConnectionLine()
            if let last = model.status.spoken.last { Label(last, systemImage: "speaker.wave.2").font(.callout) }
            if let p = voice.problem { Label(p, systemImage: "mic.slash").font(.callout).foregroundStyle(.red) }
            NavigationLink { ChecklistView() } label: { ChecklistSummary() }.buttonStyle(.plain)
            if let l = likeness { Text(l).font(.callout) }
            if let sky = model.status.sky, let c = model.status.ceiling { FreeSky(sky: sky, ceiling: c) }
            Text("What to fly first").font(.headline)
            MissionPicker()
        }
        .padding(.vertical, 8)
    }

    /// Always in sight, however long the list above it is.
    private var start: some View {
        VStack(spacing: 6) {
            Button { model.begin() } label: { Text("Ready to fly").font(.title.bold()).frame(maxWidth: .infinity).padding(.vertical, 6) }
                .buttonStyle(.borderedProminent).disabled(model.status.state != .ready)
            Text(hint).font(.footnote).multilineTextAlignment(.center).fixedSize(horizontal: false, vertical: true)
            if model.status.mission == .hop { Button("Try the count's sound") { voice.tryTones() }.font(.footnote) }
        }
        .padding(.horizontal).padding(.vertical, 8)
    }

    private var hint: String {
        guard model.status.mission == .hop else {
            return "This does not start the motors. Leave “land now” on until you have stepped back. The drone takes off when you have switched it off and given the sign."
        }
        return "This does not start the motors. Take the handset with you and go 30 metres away; nobody may be nearer. When you switch “land now” off there, the app counts "
            + "10 seconds aloud, and the drone climbs to about one metre, stays there for 20 seconds and lands. Only this flight starts without a look at how far away you are, "
            + "because the camera may not find you at 30 metres."
    }
}

/// Says whether the drone is there, and what is wrong if not.
struct ConnectionLine: View {
    @EnvironmentObject private var model: AppModel

    var body: some View {
        switch model.status.connection {
        case .off: Label("Not connected", systemImage: "antenna.radiowaves.left.and.right.slash")
        case let .searching(text): Label(text, systemImage: "antenna.radiowaves.left.and.right").fixedSize(horizontal: false, vertical: true)
        case .on: Label { Text(model.isRehearsing ? "Connected to the simulator" : "Connected") } icon: { Image(systemName: "checkmark.circle.fill").foregroundStyle(.green) }
        }
    }
}

struct ChecklistSummary: View {
    @EnvironmentObject private var model: AppModel

    var body: some View {
        let open = model.status.gates.filter(\.stopsFlight)
        VStack(alignment: .leading, spacing: 6) {
            HStack {
                Text(model.status.gates.isEmpty ? "Checklist" : open.isEmpty ? "Everything is ready" : "\(open.count) thing\(open.count == 1 ? "" : "s") missing").font(.headline)
                Spacer()
                Image(systemName: "chevron.right").foregroundStyle(.secondary)
            }
            ForEach(open.prefix(3)) { GateRow(gate: $0) }
        }
        .contentShape(Rectangle())
    }
}

struct GateRow: View {
    let gate: Gate

    var body: some View {
        HStack(alignment: .firstTextBaseline) {
            Image(systemName: symbol.0).foregroundStyle(symbol.1).frame(width: 24).accessibilityLabel(symbol.2)
            VStack(alignment: .leading) {
                Text(gate.id.title).font(.subheadline.bold())
                Text(gate.text).font(.subheadline).fixedSize(horizontal: false, vertical: true)
            }
        }
    }

    private var symbol: (String, Color, String) {
        switch gate.state {
        case .good: return ("checkmark.circle.fill", .green, "good")
        case .waiting: return ("hourglass", .orange, "waiting")
        case .blocked: return ("xmark.octagon.fill", .red, "missing")
        case .hint: return ("info.circle", .blue, "note")
        }
    }
}

struct ChecklistView: View {
    @EnvironmentObject private var model: AppModel

    var body: some View {
        List {
            Section {
                Toggle("The Remote ID module on this drone is switched on", isOn: Binding(get: { model.status.remoteIDConfirmed }, set: { model.confirmRemoteID($0) }))
            }
            Section { ForEach(model.status.gates) { GateRow(gate: $0) } }
        }
        .navigationTitle("Checklist")
    }
}

/// Careful mode: how much of the sky is free. For this flight only, because it belongs to the place.
struct FreeSky: View {
    @EnvironmentObject private var model: AppModel
    let sky, ceiling: Double

    var body: some View {
        VStack(alignment: .leading, spacing: 4) {
            Stepper { Text("Free sky above you: \(length(sky))").font(.headline) }
                onIncrement: { model.command(.ceiling(sky + 1)) } onDecrement: { model.command(.ceiling(sky - 1)) }
            Text("Look up before you allow more: nothing on the drone sees what is above it. It flies up to \(length(ceiling)) above you and no higher, "
                + "because its own height can be off. In the air say “Dragon, ceiling \(model.settings.feet ? "20 feet" : "6 metres")”.")
                .font(.footnote).fixedSize(horizontal: false, vertical: true)
        }
    }

    private func length(_ m: Double) -> String { model.settings.feet ? "\(Int((m / 0.3048).rounded())) feet" : "\(Int(m.rounded())) metres" }
}

/// Shots, the built-in show and the saved plans.
struct MissionPicker: View {
    @EnvironmentObject private var model: AppModel

    var body: some View {
        LazyVGrid(columns: [GridItem(.adaptive(minimum: 130), spacing: 8)], spacing: 8) {
            if model.settings.firstFlights { choice(.hop) }
            ForEach(ShotKind.allCases, id: \.self) { k in choice(.shot(ShotRequest(k))) }
            choice(.plan(.showTime(model.settings.drone)))
            ForEach(model.plans) { choice(.plan($0)) }
        }
    }

    private func choice(_ m: Mission) -> some View {
        let chosen = m == model.status.mission
        return Button { model.choose(m) } label: {
            Text(m.title).font(.callout).frame(maxWidth: .infinity, minHeight: 40).padding(.horizontal, 6)
                .background(chosen ? Color.accentColor : Color(.secondarySystemBackground), in: RoundedRectangle(cornerRadius: 8))
                .foregroundStyle(chosen ? Color.white : Color.primary)
        }
        .buttonStyle(.plain).accessibilityAddTraits(chosen ? .isSelected : [])
    }
}

/// From "Ready to fly" until the motors start, to be read from a few metres away. No button here makes the drone start.
struct StartView: View {
    @EnvironmentObject private var model: AppModel
    let step: StartStep

    private var hops: Bool { model.status.mission == .hop }

    var body: some View {
        VStack(spacing: 18) {
            if case let .count(n) = step {
                Text("\(n)").font(.system(size: 180, weight: .bold)).monospacedDigit().minimumScaleFactor(0.5)
                Text(hops ? "“Land now” stops the count." : "Stay where you are.").font(.title)
            } else {
                VStack(alignment: .leading, spacing: 14) {
                    line(1, hops ? "Go 30 metres away, with the handset" : "Step back \(back), with the handset", step == .stepBack)
                    line(2, hops ? "Switch “land now” off" : "Switch “land now” off, and turn round once", step == .stepBack)
                    line(3, hops ? "The app counts 10 seconds, then the drone takes off" : "Say “Dragon, take off”, or raise both arms", step != .stepBack)
                }
            }
            if case let .waitForSign(missing) = step { Text(missing ?? "I see you.").font(.title2).foregroundStyle(missing == nil ? Color.green : .orange) }
        }
    }

    private var back: String {
        let metres = model.status.startDistance
        return model.settings.feet ? "\(Int((metres / 0.3048).rounded(.up))) feet" : "\(Int(metres.rounded(.up))) metres"
    }

    private func line(_ number: Int, _ text: String, _ isNext: Bool) -> some View {
        HStack(alignment: .firstTextBaseline, spacing: 12) {
            Text("\(number)").monospacedDigit()
            Text(text).fixedSize(horizontal: false, vertical: true)
        }
        .font(.largeTitle.bold()).foregroundStyle(isNext ? Color.white : .gray)
    }
}

/// From "Ready to fly" to the landing. The screen is out of reach then, so it only shows the essential, large.
struct FlightView: View {
    @EnvironmentObject private var model: AppModel

    var body: some View {
        let s = model.status
        ZStack {
            Color.black.ignoresSafeArea()
            ScrollView {
                VStack(spacing: 18) {
                    if let step = s.startStep {
                        StartView(step: step)
                        button("Back", .gray) { model.cancel() }
                    } else {
                        Text(!s.activity.isEmpty ? s.activity : s.mission == .hop ? "First hop" : "Taking off").font(.largeTitle.bold()).multilineTextAlignment(.center)
                        if s.isFilming { Label("Filming", systemImage: "record.circle").foregroundStyle(.red).font(.title3) }
                        Grid(horizontalSpacing: 24, verticalSpacing: 8) {
                            row("Battery", s.charge.map { "\(Int($0 * 100)) %" } ?? "–", s.minutesLeft.map { "\(Int($0)) min left" } ?? "")
                            row("Distance", s.distance.map { metres($0) } ?? "–", s.tracking == .tracking ? "sees you" : "does not see you")
                            row("Wind", s.wind.map { "\(Int($0.mean.rounded())) m/s" } ?? "–", s.wind.map { "gusts \(Int($0.gust.rounded()))" } ?? "")
                            row("Stop switch", (s.stopped ?? s.stopSwitch)?.title ?? "–", "", (s.stopped ?? s.stopSwitch) == .ready ? .white : .orange)
                        }
                        .font(.title2)
                        // Once somebody has used the stop switch, the app gives no more orders.
                        if s.stopped == nil {
                            button("Stop and hold", .orange) { model.command(.stop) }
                            button("Come back", .blue) { model.command(.comeBack(land: nil)) }
                            button("Land now", .red) { model.command(.land) }
                        }
                    }
                    if let last = s.spoken.last { Text(last).font(.title3).multilineTextAlignment(.center) }
                }
                .padding().frame(maxWidth: .infinity)
            }
            .foregroundStyle(.white)
        }
        .statusBarHidden()
    }

    private func metres(_ d: Double) -> String { model.settings.feet ? "\(Int((d / 0.3048).rounded())) ft" : "\(Int(d.rounded())) m" }

    private func row(_ name: String, _ value: String, _ note: String, _ colour: Color = .white) -> some View {
        GridRow {
            Text(name).foregroundStyle(.gray)
            Text(value).monospacedDigit().bold().foregroundStyle(colour)
            Text(note).foregroundStyle(.gray).font(.body)
        }
    }

    private func button(_ title: String, _ colour: Color, _ action: @escaping () -> Void) -> some View {
        Button(action: action) { Text(title).font(.title2.bold()).frame(maxWidth: 420, minHeight: 56) }.buttonStyle(.borderedProminent).tint(colour)
    }
}
