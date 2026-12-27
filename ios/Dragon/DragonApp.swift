import DragonKit
import SwiftUI

@main struct DragonApp: App {
    @StateObject private var model = AppModel()

    var body: some Scene {
        WindowGroup {
            RootView().environmentObject(model).environmentObject(model.voice).environmentObject(model.media).onAppear { model.start() }
        }
    }
}

struct RootView: View {
    @EnvironmentObject private var model: AppModel

    var body: some View {
        ZStack {
            TabView {
                FlyScreen().tabItem { Label("Fly", systemImage: "play.circle") }
                PlansScreen().tabItem { Label("Plans", systemImage: "map") }
                LibraryScreen().tabItem { Label("Library", systemImage: "photo.on.rectangle") }
                DroneScreen().tabItem { Label("Drone", systemImage: "wrench.and.screwdriver") }
                SettingsScreen().tabItem { Label("Settings", systemImage: "gearshape") }
            }
            if !model.mayChange { FlightView() }
        }
        .alert("Dragon", isPresented: Binding(get: { model.message != nil }, set: { if !$0 { model.message = nil } })) {
            Button("OK", role: .cancel) {}
        } message: {
            Text(model.message ?? "")
        }
    }
}
