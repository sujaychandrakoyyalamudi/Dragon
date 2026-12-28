import DragonKit
import MapKit
import SwiftUI

/// Flights prepared at home.
struct PlansScreen: View {
    @EnvironmentObject private var model: AppModel
    @State private var editing: FlightPlan?

    var body: some View {
        NavigationStack {
            List {
                Section {
                    ForEach(model.plans) { plan in
                        Button { editing = plan } label: { PlanRow(plan: plan) }.buttonStyle(.plain)
                    }
                    .onDelete { $0.map { model.plans[$0] }.forEach(model.delete) }
                } footer: {
                    Text("Say “Dragon, fly plan” and its name, or choose it on the first page. “Show time” is built in: dronie, once round, follow, rocket, come back.")
                }
            }
            .overlay { if model.plans.isEmpty { ContentUnavailableView("No plans yet", systemImage: "map", description: Text("Tap + to put shots and paths together at home.")) } }
            .navigationTitle("Plans")
            .toolbar {
                Button { editing = FlightPlan(name: "Plan \(model.plans.count + 1)", steps: [PlanStep(.shot(ShotRequest(.follow)), seconds: 30), PlanStep(.comeBack)]) } label: {
                    Label("New plan", systemImage: "plus")
                }
            }
            .sheet(item: $editing) { PlanEditor(plan: $0) }
        }
    }
}

private struct PlanRow: View {
    @EnvironmentObject private var model: AppModel
    let plan: FlightPlan

    var body: some View {
        let blocked = model.problems(plan).contains(where: \.blocks)
        HStack {
            VStack(alignment: .leading) {
                Text(plan.name).font(.headline)
                Text(plan.steps.map(\.title).joined(separator: ", ")).font(.subheadline).foregroundStyle(.secondary).lineLimit(2)
            }
            Spacer()
            if blocked { Image(systemName: "exclamationmark.triangle.fill").foregroundStyle(.orange).accessibilityLabel("cannot be flown yet") }
        }
        .contentShape(Rectangle())
    }
}

struct PlanEditor: View {
    @EnvironmentObject private var model: AppModel
    @Environment(\.dismiss) private var dismiss
    @State var plan: FlightPlan

    var body: some View {
        NavigationStack {
            let problems = model.problems(plan)
            List {
                Section { TextField("Name", text: $plan.name) } footer: { ProblemList(problems: problems.filter { $0.step == nil }) }
                Section("Steps") {
                    ForEach($plan.steps) { $step in
                        let index = plan.steps.firstIndex { $0.id == step.id }
                        NavigationLink { StepEditor(step: $step) } label: {
                            VStack(alignment: .leading, spacing: 3) {
                                HStack {
                                    Text(step.title)
                                    Spacer()
                                    if let s = step.seconds { Text("\(Int(s)) s").foregroundStyle(.secondary) }
                                }
                                ProblemList(problems: problems.filter { $0.step == index })
                            }
                        }
                    }
                    .onDelete { plan.steps.remove(atOffsets: $0) }
                    .onMove { plan.steps.move(fromOffsets: $0, toOffset: $1) }
                    Menu("Add a step") {
                        ForEach(ShotKind.allCases.filter { $0 != .keep }, id: \.self) { k in
                            Button(k.title) { add(PlanStep(.shot(ShotRequest(k)), seconds: k.isMove ? nil : 20)) }
                        }
                        Divider()
                        Button("Fly a path on the map") { add(PlanStep(.path(PlanPath(points: [], speed: 2)))) }
                        Button("Wait") { add(PlanStep(.wait, seconds: 10, recording: .nothing)) }
                        Button("Come back") { add(PlanStep(.comeBack)) }
                    }
                }
                Section { LabeledContent("Length", value: "about \(max(Int((plan.duration(model.settings.drone) / 60).rounded(.up)), 1)) min") }
            }
            .navigationTitle(plan.name).navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .cancellationAction) { Button("Cancel") { dismiss() } }
                ToolbarItem(placement: .primaryAction) { EditButton() }
                ToolbarItem(placement: .confirmationAction) {
                    Button("Save") {
                        model.save(plan)
                        dismiss()
                    }
                }
            }
        }
        .interactiveDismissDisabled()
    }

    /// "Come back" stays the last step.
    private func add(_ s: PlanStep) {
        if plan.steps.last?.action == .comeBack, s.action != .comeBack { plan.steps.insert(s, at: plan.steps.count - 1) } else { plan.steps.append(s) }
    }
}

private struct ProblemList: View {
    let problems: [PlanProblem]

    var body: some View {
        VStack(alignment: .leading, spacing: 3) {
            ForEach(Array(problems.enumerated()), id: \.offset) { _, p in
                Label(p.text, systemImage: p.blocks ? "exclamationmark.triangle.fill" : "info.circle").font(.footnote).foregroundStyle(p.blocks ? Color.orange : Color.secondary)
            }
        }
    }
}

struct StepEditor: View {
    @EnvironmentObject private var model: AppModel
    @Binding var step: PlanStep

    var body: some View {
        Group {
            if case let .path(p) = step.action {
                PathEditor(path: Binding(get: { p }, set: { step.action = .path($0) }), recording: $step.recording)
            } else {
                Form {
                    if case let .shot(s) = step.action { shot(s) }
                    if step.seconds != nil {
                        Stepper("Time: \(Int(step.seconds ?? 0)) s", value: Binding(get: { step.seconds ?? 10 }, set: { step.seconds = $0 }), in: 5...600, step: 5)
                    }
                    if step.action != .wait { CameraChoice(recording: $step.recording) }
                }
            }
        }
        .navigationTitle(step.title).navigationBarTitleDisplayMode(.inline)
    }

    @ViewBuilder private func shot(_ s: ShotRequest) -> some View {
        let limits = model.settings.configuration(ObstacleFeed()), at = s.station(model.settings.drone, limits)
        let closest = (limits.closestStation * 2).rounded(.up) / 2
        Section {
            Stepper("Distance: \(at.distance.formatted(.number.precision(.fractionLength(0...1)))) m",
                    value: Binding(get: { at.distance }, set: { d in change(s) { $0.distance = d } }), in: closest...limits.maxDistance, step: 0.5)
            Stepper("Height above you: \(at.height.formatted(.number.precision(.fractionLength(0...1)))) m",
                    value: Binding(get: { at.height }, set: { h in change(s) { $0.height = h } }), in: limits.minHeight...limits.maxHeight, step: 0.5)
            VStack(alignment: .leading) {
                Text("Speed of the move: \(Int((s.pace * 100).rounded())) %")
                Slider(value: Binding(get: { s.pace }, set: { p in change(s) { $0.pace = p } }), in: 0.4...2, step: 0.1)
            }
            Button("Usual values for \(model.settings.drone.name)") { step.action = .shot(ShotRequest(s.kind)) }
        }
    }

    private func change(_ s: ShotRequest, _ edit: (inout ShotRequest) -> Void) {
        var new = s
        edit(&new)
        step.action = .shot(new)
    }
}

private struct CameraChoice: View {
    @Binding var recording: PlanStep.Recording

    var body: some View {
        Picker("Camera", selection: $recording) {
            Text("Film").tag(PlanStep.Recording.video)
            Text("Photos").tag(PlanStep.Recording.photos)
            Text("Off").tag(PlanStep.Recording.nothing)
        }
    }
}

/// Points on the map, flown one after the other in straight lines.
struct PathEditor: View {
    @EnvironmentObject private var model: AppModel
    @Binding var path: PlanPath
    @Binding var recording: PlanStep.Recording
    @State private var camera = MapCameraPosition.userLocation(fallback: .automatic)
    @State private var chosen: Int?
    @State private var aiming = false

    var body: some View {
        VStack(spacing: 0) {
            MapReader { map in
                Map(position: $camera) {
                    UserAnnotation()
                    if path.points.count > 1 { MapPolyline(coordinates: path.points.map { place($0.place) }).stroke(.blue, lineWidth: 3) }
                    ForEach(Array(path.points.enumerated()), id: \.offset) { i, p in
                        Annotation("\(i + 1)", coordinate: place(p.place)) {
                            Circle().fill(chosen == i ? .orange : .blue).frame(width: 22, height: 22).overlay(Text("\(i + 1)").font(.caption2.bold()).foregroundStyle(.white))
                                .onTapGesture { chosen = chosen == i ? nil : i }
                        }
                        .annotationTitles(.hidden)
                    }
                    if case let .point(p) = path.aim { Marker("Camera looks here", systemImage: "eye", coordinate: place(p.place)) }
                }
                .mapStyle(.hybrid)
                .mapControls {
                    MapUserLocationButton()
                    MapScaleView()
                }
                .onTapGesture { at in if let c = map.convert(at, from: .local) { tapped(GeoPoint(latitude: c.latitude, longitude: c.longitude)) } }
            }
            Form {
                Section {
                    if let i = chosen, path.points.indices.contains(i) {
                        Stepper("Height of point \(i + 1): \(Int(path.points[i].height)) m", value: $path.points[i].height, in: 2...max(limits.ceiling, 3), step: 1)
                        Button("Remove point \(i + 1)", role: .destructive) {
                            chosen = nil
                            path.points.remove(at: i)
                        }
                    } else {
                        Text("Tap the map to add points. Tap a point to change its height or to remove it.")
                    }
                } footer: { Text("Heights count from the take-off point. Trees, wires and rising ground are not on the map.") }
                Section {
                    Stepper("Speed: \(path.speed.formatted(.number.precision(.fractionLength(1)))) m/s", value: $path.speed, in: 0.5...max(limits.maxSpeed, 1), step: 0.5)
                    Picker("The camera looks", selection: Binding(get: { look }, set: { look = $0 })) {
                        Text("at me").tag(Look.person)
                        Text("ahead").tag(Look.ahead)
                        Text("at a point").tag(Look.point)
                    }
                    if aiming { Text("Tap the place on the map that the camera shall look at.").foregroundStyle(.orange) }
                    CameraChoice(recording: $recording)
                }
            }
            .frame(maxHeight: 300)
        }
        .toolbarBackground(.visible, for: .navigationBar)       // the title is not readable on a satellite picture
        .onAppear { if !path.points.isEmpty { camera = .automatic } }
    }

    private enum Look { case person, ahead, point }

    private var look: Look {
        get {
            switch path.aim {
            case .person: return aiming ? .point : .person
            case .ahead: return aiming ? .point : .ahead
            case .point: return .point
            }
        }
        nonmutating set {
            aiming = newValue == .point
            if newValue != .point { path.aim = newValue == .ahead ? .ahead : .person }
        }
    }

    private var limits: CoreConfiguration { model.settings.configuration(ObstacleFeed()) }
    private func place(_ p: GeoPoint) -> CLLocationCoordinate2D { CLLocationCoordinate2D(latitude: p.latitude, longitude: p.longitude) }

    private func tapped(_ at: GeoPoint) {
        if aiming {
            path.aim = .point(.init(at, height: 1))
            aiming = false
        } else if chosen != nil {
            chosen = nil
        } else {
            path.points.append(.init(at, height: path.points.last?.height ?? (model.settings.drone == .small ? 4 : 10)))
        }
    }
}
