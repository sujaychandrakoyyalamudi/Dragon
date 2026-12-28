import DragonKit
import SwiftUI
import UIKit.UIGestureRecognizerSubclass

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
        .background(TouchWatch { model.touch($0) })
        .alert("Dragon", isPresented: Binding(get: { model.message != nil }, set: { if !$0 { model.message = nil } })) {
            Button("OK", role: .cancel) {}
        } message: {
            Text(model.message ?? "")
        }
    }
}

/// Invisible. Tells when a finger is on the screen, whatever it touches: somebody's hands are at the drone then.
struct TouchWatch: UIViewRepresentable {
    let onTouch: (Bool) -> Void

    func makeUIView(context: Context) -> Watcher { Watcher(onTouch) }
    func updateUIView(_ view: Watcher, context: Context) {}

    final class Watcher: UIView {
        let fingers: Fingers

        init(_ onTouch: @escaping (Bool) -> Void) {
            fingers = Fingers(onTouch)
            super.init(frame: .zero)
            isUserInteractionEnabled = false
        }

        required init?(coder: NSCoder) { nil }

        /// The window sees every touch, also those on lists, sheets and messages.
        override func didMoveToWindow() {
            super.didMoveToWindow()
            fingers.view?.removeGestureRecognizer(fingers)
            window?.addGestureRecognizer(fingers)
        }
    }

    /// Never recognises anything, so that every touch goes on to what it was meant for.
    final class Fingers: UIGestureRecognizer {
        private let onTouch: (Bool) -> Void
        private var count = 0

        init(_ onTouch: @escaping (Bool) -> Void) {
            self.onTouch = onTouch
            super.init(target: nil, action: nil)
            (cancelsTouchesInView, delaysTouchesBegan, delaysTouchesEnded) = (false, false, false)
        }

        override func touchesBegan(_ touches: Set<UITouch>, with event: UIEvent) {
            count += touches.count
            onTouch(true)
        }

        override func touchesEnded(_ touches: Set<UITouch>, with event: UIEvent) { lift(touches.count) }
        override func touchesCancelled(_ touches: Set<UITouch>, with event: UIEvent) { lift(touches.count) }

        private func lift(_ n: Int) {
            count = max(count - n, 0)
            guard count == 0 else { return }
            onTouch(false)
            state = .failed
        }

        override func reset() {
            super.reset()
            if count > 0 { onTouch(false) }
            count = 0
        }

        override func canPrevent(_ other: UIGestureRecognizer) -> Bool { false }
        override func canBePrevented(by other: UIGestureRecognizer) -> Bool { false }
    }
}
