import AVFoundation
import CoreImage
import DragonKit
import SwiftUI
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

    /// Every screen can be laid out, for both drones and with the tightest limits. If SCREENSHOTS names a folder, pictures go there.
    @MainActor func testScreensAppear() throws {
        let before = UserDefaults.standard.data(forKey: "Settings")
        defer { UserDefaults.standard.set(before, forKey: "Settings") }
        let model = AppModel(), folder = ProcessInfo.processInfo.environment["SCREENSHOTS"]
        let window = UIWindow(frame: CGRect(x: 0, y: 0, width: 393, height: folder == nil ? 852 : 1500))
        for drone in Drone.allCases {
            for first in [true, false] {
                var s = FlightSettings(drone)
                s.firstFlights = first
                if first { (s.maxDistance, s.maxHeight, s.maxWind) = (5, 3, 2) }
                model.settings = s
                var plan = FlightPlan.showTime(drone)
                plan.steps.insert(PlanStep(.path(PlanPath(points: [.init(GeoPoint(latitude: 46.5, longitude: 8), height: 5)], speed: 2))), at: 1)
                let screens: [(String, AnyView)] = [
                    ("fly", AnyView(FlyScreen())), ("flight", AnyView(FlightView())), ("plans", AnyView(PlansScreen())), ("editor", AnyView(PlanEditor(plan: plan))),
                    ("library", AnyView(LibraryScreen())), ("drone", AnyView(DroneScreen())), ("settings", AnyView(SettingsScreen())),
                ]
                for (name, screen) in screens {
                    window.rootViewController = UIHostingController(rootView: screen.environmentObject(model).environmentObject(model.voice).environmentObject(model.media))
                    window.makeKeyAndVisible()
                    window.layoutIfNeeded()
                    RunLoop.main.run(until: Date().addingTimeInterval(0.4))
                    let picture = UIGraphicsImageRenderer(bounds: window.bounds).image { _ in window.drawHierarchy(in: window.bounds, afterScreenUpdates: true) }
                    XCTAssertGreaterThan(try XCTUnwrap(picture.jpegData(compressionQuality: 0.6)).count, 6000, "\(name) is empty")
                    if let folder, drone == .small, first { try picture.jpegData(compressionQuality: 0.6)?.write(to: URL(fileURLWithPath: folder).appendingPathComponent("\(name).jpg")) }
                }
            }
        }
        window.isHidden = true
    }
}
