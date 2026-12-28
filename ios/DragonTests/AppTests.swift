import AVFoundation
import CoreImage
import DragonKit
import SwiftUI
import UIKit.UIGestureRecognizerSubclass
import XCTest
@testable import Dragon

/// What can be checked of the app without a phone: runs on the iPhone simulator, which has no camera, no Bluetooth and no AirPods.
final class AppTests: XCTestCase {
    // --------------------------------------------------------------------------------------------- the horizon

    /// Which way is down in the camera's own picture (x right, y down), for gravity in the phone's axes. The back camera's picture is
    /// upright when the phone's right edge is on top: its right is the phone's -y, its lower edge the phone's -x.
    private func down(_ g: Vec3) -> (x: Double, y: Double) { (-g.y, -g.x) }

    /// The camera's picture of a plumb line through its middle, with a red weight 100 points below.
    private func plumbLine(_ g: Vec3, _ width: Int, _ height: Int) throws -> CGImage {
        let c = try XCTUnwrap(CGContext(data: nil, width: width, height: height, bitsPerComponent: 8, bytesPerRow: 0, space: CGColorSpaceCreateDeviceRGB(),
                                        bitmapInfo: CGImageAlphaInfo.premultipliedLast.rawValue))
        c.setFillColor(CGColor(red: 0.2, green: 0.4, blue: 0.3, alpha: 1))
        c.fill(CGRect(x: 0, y: 0, width: width, height: height))
        let d = down(g), x = Double(width) / 2 + 100 * d.x, y = Double(height) / 2 + 100 * d.y
        c.setFillColor(CGColor(red: 1, green: 0, blue: 0, alpha: 1))
        c.fillEllipse(in: CGRect(x: x - 12, y: Double(height) - y - 12, width: 24, height: 24))
        return try XCTUnwrap(c.makeImage())
    }

    /// Where the red weight is, from the middle of the picture (x right, y down).
    private func weight(_ image: CGImage) throws -> (x: Double, y: Double) {
        let w = image.width, h = image.height
        var pixels = [UInt8](repeating: 0, count: w * h * 4)
        try pixels.withUnsafeMutableBytes { p in
            let c = try XCTUnwrap(CGContext(data: p.baseAddress, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w * 4, space: CGColorSpaceCreateDeviceRGB(),
                                            bitmapInfo: CGImageAlphaInfo.premultipliedLast.rawValue))
            c.draw(image, in: CGRect(x: 0, y: 0, width: w, height: h))
        }
        var sum = (x: 0.0, y: 0.0, n: 0.0)
        for y in 0..<h {
            for x in 0..<w where pixels[(y * w + x) * 4] > 160 && pixels[(y * w + x) * 4 + 1] < 90 {
                sum = (sum.x + Double(x), sum.y + Double(y), sum.n + 1)
            }
        }
        XCTAssertGreaterThan(sum.n, 50, "the weight is not in the picture")
        return (sum.x / max(sum.n, 1) - Double(w) / 2, sum.y / max(sum.n, 1) - Double(h) / 2)
    }

    private func gravity(_ lean: Double, _ mounting: Mounting) -> Vec3 {
        let a = lean * .pi / 180, s = mounting == .upright ? -1.0 : 1.0
        return Vec3(s * cos(a), s * sin(a), 0)
    }

    func testPictureIsTurnedTheRightWay() throws {
        for mounting in [Mounting.upright, .upsideDown] {
            for lean in [-14.0, 0, 9] {
                let g = gravity(lean, mounting), a = try XCTUnwrap(CameraAttitude(time: 0, gravity: g, mounting)), picture = try plumbLine(g, 640, 360)
                XCTAssertEqual(Mounting(gravity: g), mounting)
                if lean != 0 { XCTAssertGreaterThan(abs(try weight(picture).x), 10, "the raw picture leans") }
                let scale = HorizonLevel.scale(width: 640, height: 360, roll: a.roll), out = CGSize(width: 640, height: 360)
                let level = HorizonExport.level(CIImage(cgImage: picture), roll: a.roll, scale: scale, mounting, to: out)
                XCTAssertEqual(level.extent, CGRect(origin: .zero, size: out), "no empty corner")
                let at = try weight(try XCTUnwrap(CIContext().createCGImage(level, from: level.extent)))
                XCTAssertEqual(at.x, 0, accuracy: 2, "\(mounting) \(lean)")
                XCTAssertEqual(at.y, 100 / scale, accuracy: 2, "\(mounting) \(lean)")
            }
        }
    }

    /// From the camera's pictures to a level film: recorder, sidecar and export.
    func testFilmIsRecordedAndLevelled() async throws {
        let folder = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
        try FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
        defer { try? FileManager.default.removeItem(at: folder) }
        let film = folder.appendingPathComponent("film.mov"), context = CIContext(), width = 1280, height = 720
        var recorder: ClipRecorder?
        for i in 0..<45 {
            let g = gravity(8 * sin(Double(i) / 7), .upsideDown), a = try XCTUnwrap(CameraAttitude(time: 0, gravity: g, .upsideDown))
            var made: CVPixelBuffer?
            CVPixelBufferCreate(nil, width, height, kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange, [kCVPixelBufferIOSurfacePropertiesKey: [:]] as CFDictionary, &made)
            let buffer = try XCTUnwrap(made)
            context.render(CIImage(cgImage: try plumbLine(g, width, height)), to: buffer)
            var format: CMVideoFormatDescription?
            CMVideoFormatDescriptionCreateForImageBuffer(allocator: nil, imageBuffer: buffer, formatDescriptionOut: &format)
            var timing = CMSampleTimingInfo(duration: .invalid, presentationTimeStamp: CMTime(value: 3000 + CMTimeValue(i), timescale: 30), decodeTimeStamp: .invalid)
            var sample: CMSampleBuffer?
            CMSampleBufferCreateReadyWithImageBuffer(allocator: nil, imageBuffer: buffer, formatDescription: try XCTUnwrap(format), sampleTiming: &timing, sampleBufferOut: &sample)
            let picture = try XCTUnwrap(sample)
            if recorder == nil {
                recorder = try ClipRecorder(film, picture, settings: ClipRecorder.settings(width: width, height: height, codec: .h264), .upsideDown, drone: "Dragon-S")
            }
            recorder?.add(picture, roll: a.roll, elevation: 0, .tracking, shot: "Follow me")
            try await Task.sleep(nanoseconds: 33_000_000)       // the recorder expects a live camera
        }
        let r = try XCTUnwrap(recorder)
        let problem = await withCheckedContinuation { done in r.finish { done.resume(returning: $0) } }
        XCTAssertNil(problem)
        let sidecar = try JSONDecoder().decode(ClipSidecar.self, from: Data(contentsOf: ClipRecorder.sidecarURL(film)))
        XCTAssertGreaterThan(sidecar.frames.count, 40)
        XCTAssertEqual(sidecar.mounting, .upsideDown)

        let level = folder.appendingPathComponent("level.mov")
        try await HorizonExport.clip(film, sidecar, to: level, codec: .h264) { _ in }
        let asset = AVURLAsset(url: level), length = try await asset.load(.duration).seconds
        XCTAssertEqual(length, Double(sidecar.frames.count) / 30, accuracy: 0.1)
        let pictures = AVAssetImageGenerator(asset: asset)
        (pictures.requestedTimeToleranceBefore, pictures.requestedTimeToleranceAfter) = (.zero, .zero)
        for t in [0.1, 0.4, 0.75, 1.1, 1.3] {
            let image = try await pictures.image(at: CMTime(seconds: t, preferredTimescale: 600)).image, at = try weight(image)
            XCTAssertGreaterThan(at.y, 50, "the right way up")
            XCTAssertLessThan(abs(at.x), 0.05 * at.y, "level at \(t) s")
        }
    }

    // ------------------------------------------------------------------------------------------- the app itself

    /// iOS ends an app that asks for something without saying why.
    func testEveryPermissionIsExplained() {
        for key in ["NSCameraUsageDescription", "NSMicrophoneUsageDescription", "NSSpeechRecognitionUsageDescription", "NSBluetoothAlwaysUsageDescription",
                    "NSLocationWhenInUseUsageDescription", "NSPhotoLibraryAddUsageDescription", "NSMotionUsageDescription", "NSLocalNetworkUsageDescription"] {
            XCTAssertGreaterThan((Bundle.main.object(forInfoDictionaryKey: key) as? String ?? "").count, 20, key)
        }
        XCTAssertEqual(Set(Bundle.main.object(forInfoDictionaryKey: "UIBackgroundModes") as? [String] ?? []), ["audio", "bluetooth-central"])
    }

    @MainActor private func eventually(_ seconds: Double = 10, _ done: () -> Bool) -> Bool {
        let end = Date().addingTimeInterval(seconds)
        while Date() < end {
            if done() { return true }
            RunLoop.main.run(until: Date().addingTimeInterval(0.05))
        }
        return done()
    }

    /// From the engine's queue to the screen, with nobody at the other end.
    @MainActor func testStatusReachesTheScreen() {
        let model = AppModel()
        XCTAssertEqual(model.status.connection, .off)
        model.rehearse(host: "127.0.0.1", port: 9)
        XCTAssert(eventually { if case let .searching(why) = model.status.connection { return why.contains("127.0.0.1 port 9") } else { return false } }, "\(model.status.connection)")
        XCTAssert(model.isRehearsing && model.mayChange)
        XCTAssertEqual(model.status.state, .disconnected)
        model.engine.disconnect()
    }

    /// A finger on the screen counts whatever it touches, and it does not take the touch away from a button.
    @MainActor func testFingersAreNoticed() throws {
        var touched: [Bool] = []
        let watcher = TouchWatch.Watcher { touched.append($0) }, window = UIWindow(frame: CGRect(x: 0, y: 0, width: 100, height: 100))
        window.addSubview(watcher)
        XCTAssertIdentical(watcher.fingers.view, window)
        XCTAssertFalse(watcher.fingers.cancelsTouchesInView || watcher.fingers.delaysTouchesBegan || watcher.fingers.delaysTouchesEnded)
        let one = UITouch(), two = UITouch(), event = UIEvent()
        watcher.fingers.touchesBegan([one], with: event)
        watcher.fingers.touchesBegan([two], with: event)
        watcher.fingers.touchesEnded([one], with: event)
        XCTAssertEqual(touched, [true, true], "the second finger is still there")
        watcher.fingers.touchesCancelled([two], with: event)
        XCTAssertEqual(touched, [true, true, false])
        watcher.removeFromSuperview()
        XCTAssertNil(watcher.fingers.view)
    }

    /// The count before the first hop.
    @MainActor func testTones() throws {
        for seconds in [0.25, 1] {
            let player = try AVAudioPlayer(data: Voice.tone(seconds), fileTypeHint: AVFileType.wav.rawValue)
            XCTAssertEqual(player.duration, seconds, accuracy: 0.001)
            XCTAssertEqual(player.format.sampleRate, 44_100)
        }
    }

    // ------------------------------------------------------------------------------------------------- screens

    /// Share of a picture that differs from its most frequent grey: 0 = nothing on it.
    private func ink(_ picture: UIImage) throws -> Double {
        let w = 200, h = 400
        var grey = [UInt8](repeating: 0, count: w * h)
        let c = try XCTUnwrap(CGContext(data: &grey, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w, space: CGColorSpaceCreateDeviceGray(),
                                        bitmapInfo: CGImageAlphaInfo.none.rawValue))
        c.draw(try XCTUnwrap(picture.cgImage), in: CGRect(x: 0, y: 0, width: w, height: h))
        c.flush()
        let counts = grey.reduce(into: [Int](repeating: 0, count: 256)) { $0[Int($1)] += 1 }
        let paper = counts.firstIndex(of: counts.max() ?? 0) ?? 0
        return Double(grey.filter { abs(Int($0) - paper) > 24 }.count) / Double(w * h)
    }

    /// Shows the next page of a long screen; false at its end.
    @MainActor private func turnPage(_ view: UIView) -> Bool {
        func lists(_ v: UIView) -> [UIScrollView] { [v as? UIScrollView].compactMap { $0 } + v.subviews.flatMap(lists) }
        guard let list = lists(view).max(by: { $0.contentSize.height < $1.contentSize.height }) else { return false }
        let inset = list.adjustedContentInset, page = 0.9 * (list.bounds.height - inset.top - inset.bottom)
        let last = list.contentSize.height + inset.bottom - list.bounds.height, now = list.contentOffset.y
        guard page > 50, now < last - 5 else { return false }
        list.setContentOffset(CGPoint(x: list.contentOffset.x, y: min(now + page, last)), animated: false)
        return true
    }

    /// What a connected drone reports.
    private func connected(_ drone: Drone, _ state: FlightState, _ mission: Mission = .shot(ShotRequest(.follow))) -> FlightStatus {
        var s = FlightStatus()
        (s.connection, s.state, s.mission) = (.on, state, mission)
        (s.charge, s.minutesLeft, s.distance, s.tracking, s.swing) = (0.83, 5.4, 9.6, .tracking, 3)
        (s.telemetry.voltage, s.telemetry.current, s.telemetry.usedMAh, s.telemetry.satellites, s.telemetry.hdop) = (15.7, 16.4, 512, 17, 0.8)
        (s.telemetry.version, s.telemetry.mode, s.telemetry.guardVersion, s.telemetry.prearmOK) = ("4.7.3", .guided, 3, true)
        s.stopSwitch = drone == .small ? .ready : .notHeard
        s.telemetry.vibration = Vec3(4, 5, 7)
        s.telemetry.state = VehicleState(time: 0, position: Vec3(5, 3, -4), roll: 0.05, pitch: -0.1, yaw: 1, heightAboveGround: 4.1)
        s.gates = [Gate(.flightController, .good, "It has checked itself."),
                   Gate(.stopSwitch, .blocked, "“Land now” is off. Switch it on, and leave it on as long as your hands are at the drone."),
                   Gate(.gps, .waiting, "7 satellites; 8 are needed. Wait for a clear view of the sky."),
                   Gate(.battery, .blocked, "The drone's battery is at 71 percent. Every flight needs a full pack."),
                   Gate(.pack, .good, "The LiPo pack copes with cold and altitude.")]
        s.spoken = ["Still missing: satellites, drone battery."]
        // Version 2, the scanning LiDAR works, an obstacle 1.85 m to the left, everything else zero. Dragon-L also has the ring, and
        // one of its seven sensors is silent.
        var board: [UInt8] = [2, 0, 0, 0x08, 0, 0, 0, 0, 0, 0, 1, 10, 0, 0, 0, 0, 0x3A, 0x07, 0x0E, 0x01, 0xFF, 0xFF] + [UInt8](repeating: 0, count: 58)
        board[68] = 1
        if drone == .large { (board[8], board[9]) = (0x7F, 0x77) }
        s.board = LinkStatus(board)
        return s
    }

    /// Every screen shows something, for both drones, without a drone and with one. If SCREENSHOTS names a folder, pictures go there,
    /// with the pages of a long screen side by side.
    @MainActor func testScreensAppear() throws {
        let before = UserDefaults.standard.data(forKey: "Settings")
        defer { UserDefaults.standard.set(before, forKey: "Settings") }
        let model = AppModel(), folder = ProcessInfo.processInfo.environment["SCREENSHOTS"].map { URL(fileURLWithPath: $0) }
        func scene() -> UIWindowScene? { UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first }
        XCTAssert(eventually { scene() != nil })
        // Without its scene a window stays empty.
        let window = UIWindow(windowScene: try XCTUnwrap(scene()))
        defer { window.isHidden = true }

        func look(_ name: String, _ screen: some View, pictures: Bool) throws {
            window.rootViewController = UIHostingController(rootView: screen.environmentObject(model).environmentObject(model.voice).environmentObject(model.media))
            window.makeKeyAndVisible()
            var pages: [UIImage] = []
            repeat {
                RunLoop.main.run(until: Date().addingTimeInterval(pages.isEmpty ? 0.5 : 0.3))
                pages.append(UIGraphicsImageRenderer(bounds: window.bounds).image { _ in window.drawHierarchy(in: window.bounds, afterScreenUpdates: true) })
            } while pictures && pages.count < 6 && turnPage(window)
            XCTAssertGreaterThan(try ink(pages[0]), 0.004, "\(name) is empty")
            guard pictures, let folder else { return }
            for first in stride(from: 0, to: pages.count, by: 3) {
                let row = pages[first..<min(first + 3, pages.count)], width = window.bounds.width + 12
                let sheet = UIGraphicsImageRenderer(size: CGSize(width: width * Double(row.count), height: window.bounds.height)).image { _ in
                    for (i, p) in row.enumerated() { p.draw(at: CGPoint(x: width * Double(i), y: 0)) }
                }
                try sheet.jpegData(compressionQuality: 0.8)?.write(to: folder.appendingPathComponent("\(name)\(first / 3 + 1).jpg"))
            }
        }

        for drone in Drone.allCases {
            for first in [true, false] {
                var s = FlightSettings(drone)
                (s.firstFlights, s.walksOn, s.obstacles) = (first, !first, drone == .small ? .careful : .open)
                if first { (s.maxDistance, s.maxHeight, s.maxWind) = (5, 3, 2) }
                model.settings = s
                model.status = FlightStatus()
                var plan = FlightPlan.showTime(drone)
                let path = PlanStep(.path(PlanPath(points: [.init(GeoPoint(latitude: 46.5, longitude: 8), height: 5)], speed: 2)))
                plan.steps.insert(path, at: 1)
                let pictures = drone == .small && first
                try look("fly", FlyScreen(), pictures: pictures)
                try look("plans", PlansScreen(), pictures: pictures)
                try look("editor", PlanEditor(plan: plan), pictures: pictures)
                try look("step", NavigationStack { StepEditor(step: .constant(plan.steps[0])) }, pictures: pictures)
                try look("path", NavigationStack { StepEditor(step: .constant(path)) }, pictures: pictures)
                try look("library", LibraryScreen(), pictures: pictures)
                try look("drone", DroneScreen(), pictures: pictures)
                try look("pair", NavigationStack { PairingHelp() }, pictures: pictures)
                try look("logs", NavigationStack { LogsView() }, pictures: pictures)
                try look(first ? "settings" : "settings-later", SettingsScreen(), pictures: drone == .small)

                model.status = connected(drone, .preflight, first ? .hop : .shot(ShotRequest(.follow)))
                if s.mode == .careful { (model.status.sky, model.status.ceiling) = (4, 3) }
                try look(first ? "fly-connected" : "fly-careful", FlyScreen(), pictures: drone == .small)
                try look("checklist", NavigationStack { ChecklistView() }, pictures: pictures)
                try look("setup", NavigationStack { SetUpView() }, pictures: pictures)
                try look("motors", NavigationStack { MotorView() }, pictures: pictures)
                try look("cradle", NavigationStack { CradleView() }, pictures: pictures)
                try look("board", NavigationStack { BoardView() }, pictures: pictures)
                try look("readings", NavigationStack { ReadingsView() }, pictures: pictures)

                for mission in [Mission.hop, .shot(ShotRequest(.follow))] {
                    for (name, step) in [("back", StartStep.stepBack), ("missing", .waitForSign(missing: "I do not see you.")), ("sign", .waitForSign(missing: nil)), ("count", .count(7))] {
                        model.status = connected(drone, .starting, mission)
                        (model.status.startStep, model.status.startDistance) = (step, drone == .small ? 3.45 : 8.05)
                        try look("start-\(name)\(mission == .hop ? "-hop" : "")", FlightView(), pictures: pictures)
                    }
                }
                model.status = connected(drone, .flying(.shot))
                (model.status.activity, model.status.isFilming) = ("Follow me", true)
                model.status.wind = .init(mean: 5, gust: 8)
                model.status.spoken = ["9 metres away."]
                try look("flight", FlightView(), pictures: pictures)
                model.status.stopped = .landNow
                (model.status.activity, model.status.spoken) = ("Stop switch used", ["Somebody has used the stop switch."])
                try look("stopped", FlightView(), pictures: pictures)
            }
        }
    }
}
