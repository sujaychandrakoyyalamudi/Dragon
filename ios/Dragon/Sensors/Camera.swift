import AVFoundation
import DragonKit
import simd

/// One picture of the camera with what the flight logic has to know about it.
struct CameraPicture: @unchecked Sendable {
    let buffer: CVPixelBuffer
    /// On the phone's clock, s.
    let time: Double
    let geometry: CameraGeometry
}

/// The back camera. One session delivers the pictures for finding the person, films, takes photos and measures distances with the
/// LiDAR.
///
/// Pictures always arrive as the sensor sees them. If the phone hangs the other way up, everything after this class turns them.
final class Camera: NSObject, CameraControl, @unchecked Sendable {
    enum Lens: String, CaseIterable, Identifiable {
        case wide, ultraWide
        var id: String { rawValue }
        var title: String { self == .wide ? "1x" : "0.5x" }
    }

    let session = AVCaptureSession()
    /// Every new picture, on the camera's own queue: whoever needs longer than a millisecond hands it on.
    var onPicture: ((CameraPicture) -> Void)?
    var onDepth: ((_ depth: [Float], _ columns: Int, _ rows: Int, _ geometry: CameraGeometry, _ time: Double) -> Void)?
    /// A film file is complete, or it is nil and the text says why there is none.
    var onClip: ((URL?, String) -> Void)?
    var onPhoto: ((_ file: Data, _ time: Double) -> Void)?
    /// Where the camera looked at a time.
    var attitude: ((Double) -> CameraAttitude?)?
    /// A place for the next film.
    var newClip: (() -> URL)?

    private let control = DispatchQueue(label: "dragon.camera")
    private let frames = DispatchQueue(label: "dragon.camera.frames", qos: .userInteractive)
    private let video = AVCaptureVideoDataOutput(), photos = AVCapturePhotoOutput(), depth = AVCaptureDepthDataOutput()
    // On `control`
    private var device: AVCaptureDevice?
    private var focus = CGPoint(x: 0.5, y: 0.5), slow = false
    // On `frames`
    private var recorder: ClipRecorder?
    private var wantsClip = false
    private var depthAt = 0.0

    /// What several threads look at.
    private struct Shared {
        var lastPicture = -Double.infinity
        var angle = 2 * atan(0.66)
        /// Of the lens as its maker states it, degrees.
        var nominalAngle = 67.0
        var hasDepth = false
        var mounting = Mounting.upright
        var drone = "", tracking = TrackStatus.idle, shot: String?
        var problem: String?
    }
    private var shared = Shared()
    private let lock = NSLock()

    private func locked<T>(_ work: (inout Shared) -> T) -> T {
        lock.lock()
        defer { lock.unlock() }
        return work(&shared)
    }

    // ------------------------------------------------------------------------------------------- for the app

    /// Pictures arrive.
    var isRunning: Bool { FlightEngine.uptime - locked { $0.lastPicture } < 1 }
    var hasDepth: Bool { locked { $0.hasDepth } }
    var problem: String? { locked { $0.problem } }
    var pictureAngle: Double { locked { $0.angle } }
    var drone: String { locked { $0.drone } }

    func setMounting(_ m: Mounting) { locked { $0.mounting = m } }

    /// Notes for the film's sidecar.
    func note(drone: String, _ tracking: TrackStatus, shot: String?) { locked { ($0.drone, $0.tracking, $0.shot) = (drone, tracking, shot) } }

    func start(_ lens: Lens) {
        AVCaptureDevice.requestAccess(for: .video) { [self] allowed in
            control.async { [self] in
                guard allowed else { return report("The app may not use the camera. Allow it in the iPhone's settings, under Dragon.") }
                do {
                    try configure(lens)
                    session.startRunning()
                    report(nil)
                } catch {
                    report("The camera does not start: \(error.localizedDescription)")
                }
            }
        }
    }

    func stop() { control.async { [self] in session.stopRunning() } }

    private func report(_ problem: String?) { locked { $0.problem = problem } }

    /// Light on the scene, lux, from the exposure that it needs: 80,000 in sunshine, 10,000 under clouds, 100 at dusk.
    func light(_ done: @escaping (Double?) -> Void) {
        control.async { [self] in
            guard let d = device, d.exposureDuration.seconds > 0, d.iso > 0, d.lensAperture > 0 else { return done(nil) }
            let f = Double(d.lensAperture)
            done(250 * f * f / (d.exposureDuration.seconds * Double(d.iso)))
        }
    }

    /// Exposes and focuses for the person. `point`: 0...1 in the sensor's own picture, from its top left.
    func expose(for point: CGPoint) {
        control.async { [self] in
            guard let d = device, hypot(point.x - focus.x, point.y - focus.y) > 0.08, (try? d.lockForConfiguration()) != nil else { return }
            focus = point
            if d.isExposurePointOfInterestSupported {
                d.exposurePointOfInterest = point
                d.exposureMode = .continuousAutoExposure
            }
            if d.isFocusPointOfInterestSupported {
                d.focusPointOfInterest = point
                d.focusMode = .continuousAutoFocus
            }
            d.unlockForConfiguration()
        }
    }

    /// A hot phone films with fewer pictures a second.
    func slowDown(_ hot: Bool) {
        control.async { [self] in
            guard hot != slow, let d = device, (try? d.lockForConfiguration()) != nil else { return }
            slow = hot
            d.activeVideoMaxFrameDuration = CMTime(value: 1, timescale: hot ? 24 : 30)
            d.activeVideoMinFrameDuration = CMTime(value: 1, timescale: hot ? 24 : 30)
            d.unlockForConfiguration()
        }
    }

    // ------------------------------------------------------------------------------------------------ set-up

    struct Failure: LocalizedError {
        let errorDescription: String?
        init(_ text: String) { errorDescription = text }
    }

    private func configure(_ lens: Lens) throws {
        guard let (device, format) = Self.pick(lens) else { throw Failure("this iPhone has no such lens") }
        session.beginConfiguration()
        defer { session.commitConfiguration() }
        session.inputs.forEach(session.removeInput)
        session.outputs.forEach(session.removeOutput)
        session.sessionPreset = .inputPriority
        let input = try AVCaptureDeviceInput(device: device)
        guard session.canAddInput(input), session.canAddOutput(video), session.canAddOutput(photos) else { throw Failure("it is in use") }
        session.addInput(input)
        session.addOutput(video)
        session.addOutput(photos)

        try device.lockForConfiguration()
        device.activeFormat = format
        device.activeVideoMinFrameDuration = CMTime(value: 1, timescale: 30)
        device.activeVideoMaxFrameDuration = CMTime(value: 1, timescale: 30)
        if device.isFocusModeSupported(.continuousAutoFocus) { device.focusMode = .continuousAutoFocus }
        if device.isAutoFocusRangeRestrictionSupported { device.autoFocusRangeRestriction = .far }
        if device.isExposureModeSupported(.continuousAutoExposure) { device.exposureMode = .continuousAutoExposure }
        // Only with the 1x lens: its picture and the LiDAR look the same way.
        let depthFormat = lens == .wide ? format.supportedDepthDataFormats.max { Self.width($0) < Self.width($1) } : nil
        if let depthFormat { device.activeDepthDataFormat = depthFormat }
        device.unlockForConfiguration()

        video.videoSettings = [kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange]
        video.alwaysDiscardsLateVideoFrames = true
        video.setSampleBufferDelegate(self, queue: frames)
        if let c = video.connection(with: .video) {
            // The app levels the picture itself, and a stabiliser would shift it against the motion sensors.
            c.preferredVideoStabilizationMode = .off
            if c.isCameraIntrinsicMatrixDeliverySupported { c.isCameraIntrinsicMatrixDeliveryEnabled = true }
        }
        photos.maxPhotoQualityPrioritization = .balanced
        if let largest = format.supportedMaxPhotoDimensions.max(by: { Int($0.width) * Int($0.height) < Int($1.width) * Int($1.height) }) {
            photos.maxPhotoDimensions = largest
        }
        var hasDepth = false
        if depthFormat != nil, session.canAddOutput(depth) {
            session.addOutput(depth)
            depth.isFilteringEnabled = false
            depth.alwaysDiscardsLateDepthData = true
            depth.setDelegate(self, callbackQueue: frames)
            hasDepth = true
        }
        (self.device, slow) = (device, false)
        let angle = Double(format.videoFieldOfView)
        locked {
            $0.hasDepth = hasDepth
            $0.nominalAngle = angle > 1 ? angle : 67
        }
        NotificationCenter.default.removeObserver(self)
        NotificationCenter.default.addObserver(self, selector: #selector(restart), name: AVCaptureSession.runtimeErrorNotification, object: session)
        NotificationCenter.default.addObserver(self, selector: #selector(restart), name: AVCaptureSession.interruptionEndedNotification, object: session)
    }

    @objc private func restart() { control.async { [self] in if !session.isRunning { session.startRunning() } } }

    private static func width(_ f: AVCaptureDevice.Format) -> Int { Int(CMVideoFormatDescriptionGetDimensions(f.formatDescription).width) }

    /// The camera and its setting with the widest 16:9 picture up to 4K at 30 pictures a second, with distances from the LiDAR if that
    /// does not cost resolution.
    private static func pick(_ lens: Lens) -> (AVCaptureDevice, AVCaptureDevice.Format)? {
        let types: [AVCaptureDevice.DeviceType] = lens == .ultraWide ? [.builtInUltraWideCamera] : [.builtInLiDARDepthCamera, .builtInWideAngleCamera]
        var best: (device: AVCaptureDevice, format: AVCaptureDevice.Format, score: Int)?
        for device in types.compactMap({ AVCaptureDevice.default($0, for: .video, position: .back) }) {
            for f in device.formats {
                let size = CMVideoFormatDescriptionGetDimensions(f.formatDescription)
                guard size.width <= 3840, size.width * 9 == size.height * 16, f.videoSupportedFrameRateRanges.contains(where: { $0.maxFrameRate >= 30 }),
                      CMFormatDescriptionGetMediaSubType(f.formatDescription) == kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange else { continue }
                let score = Int(size.width) * 4 + (f.supportedDepthDataFormats.isEmpty ? 0 : 2) + (f.isVideoBinned ? 0 : 1)
                if score > best?.score ?? 0 { best = (device, f, score) }
            }
        }
        return best.map { ($0.device, $0.format) }
    }

    // ------------------------------------------------------------------------------------- filming and photos

    func startVideo() { frames.async { [self] in wantsClip = true } }

    func stopVideo() {
        frames.async { [self] in
            wantsClip = false
            guard let r = recorder else { return }
            recorder = nil
            r.finish { [weak self] problem in self?.onClip?(problem == nil ? r.url : nil, problem ?? "") }
        }
    }

    func takePhoto() {
        control.async { [self] in
            guard session.isRunning, let c = photos.connection(with: .video) else { return }
            let turned = locked { $0.mounting } == .upsideDown ? 180.0 : 0
            if c.isVideoRotationAngleSupported(turned) { c.videoRotationAngle = turned }
            let hevc = photos.availablePhotoCodecTypes.contains(.hevc)
            let s = hevc ? AVCapturePhotoSettings(format: [AVVideoCodecKey: AVVideoCodecType.hevc]) : AVCapturePhotoSettings()
            s.maxPhotoDimensions = photos.maxPhotoDimensions
            s.photoQualityPrioritization = .balanced
            photos.capturePhoto(with: s, delegate: self)
        }
    }

    func takeBurst() {
        for i in 0..<5 { control.asyncAfter(deadline: .now() + 0.4 * Double(i)) { [weak self] in self?.takePhoto() } }
    }

    private func film(_ sample: CMSampleBuffer, _ time: Double) {
        let now = locked { $0 }
        if wantsClip, recorder == nil, let url = newClip?() {
            do {
                recorder = try ClipRecorder(url, sample, settings: video.recommendedVideoSettings(forVideoCodecType: .hevc, assetWriterOutputFileType: .mov),
                                            now.mounting, drone: now.drone)
            } catch {
                wantsClip = false
                onClip?(nil, "The film cannot be stored: \(error.localizedDescription)")
            }
        }
        let a = attitude?(time)
        recorder?.add(sample, roll: a?.roll ?? 0, elevation: a?.elevation ?? 0, now.tracking, shot: now.shot)
    }
}

extension Camera: AVCaptureVideoDataOutputSampleBufferDelegate {
    func captureOutput(_ output: AVCaptureOutput, didOutput sample: CMSampleBuffer, from connection: AVCaptureConnection) {
        guard let buffer = CMSampleBufferGetImageBuffer(sample) else { return }
        // The session's clock is the one that CoreMotion and the flight logic use, unless a microphone is part of it.
        let stamp = CMSampleBufferGetPresentationTimeStamp(sample)
        let time = session.synchronizationClock.map { CMSyncConvertTime(stamp, from: $0, to: CMClockGetHostTimeClock()) } ?? stamp
        let g = Self.geometry(sample, buffer, fieldOfView: locked { $0.nominalAngle })
        locked { ($0.lastPicture, $0.angle) = (FlightEngine.uptime, 2 * atan(g.width / 2 / g.fx)) }
        film(sample, time.seconds)
        onPicture?(CameraPicture(buffer: buffer, time: time.seconds, geometry: g))
    }

    /// From the matrix that comes with every picture, or from the lens's nominal angle.
    static func geometry(_ sample: CMSampleBuffer, _ buffer: CVPixelBuffer, fieldOfView: Double) -> CameraGeometry {
        let w = Double(CVPixelBufferGetWidth(buffer)), h = Double(CVPixelBufferGetHeight(buffer))
        if let data = CMGetAttachment(sample, key: kCMSampleBufferAttachmentKey_CameraIntrinsicMatrix, attachmentModeOut: nil) as? Data,
           data.count >= MemoryLayout<matrix_float3x3>.size {
            let m = data.withUnsafeBytes { $0.loadUnaligned(as: matrix_float3x3.self) }
            let fx = Double(m.columns.0.x), fy = Double(m.columns.1.y)
            if fx > 0.2 * w, fy > 0.2 * w { return CameraGeometry(width: w, height: h, fx: fx, fy: fy, cx: Double(m.columns.2.x), cy: Double(m.columns.2.y)) }
        }
        let f = w / 2 / tan(radians(fieldOfView) / 2)
        return CameraGeometry(width: w, height: h, fx: f, fy: f, cx: w / 2, cy: h / 2)
    }
}

extension Camera: AVCaptureDepthDataOutputDelegate {
    func depthDataOutput(_ output: AVCaptureDepthDataOutput, didOutput data: AVDepthData, timestamp: CMTime, connection: AVCaptureConnection) {
        let time = (session.synchronizationClock.map { CMSyncConvertTime(timestamp, from: $0, to: CMClockGetHostTimeClock()) } ?? timestamp).seconds
        guard time - depthAt >= 0.1 else { return }
        depthAt = time
        let map = data.converting(toDepthDataType: kCVPixelFormatType_DepthFloat32).depthDataMap
        let columns = CVPixelBufferGetWidth(map), rows = CVPixelBufferGetHeight(map)
        CVPixelBufferLockBaseAddress(map, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(map, .readOnly) }
        guard let base = CVPixelBufferGetBaseAddress(map), columns > 0, rows > 0 else { return }
        var values: [Float] = []
        values.reserveCapacity(columns * rows)
        for row in 0..<rows {
            let line = (base + row * CVPixelBufferGetBytesPerRow(map)).assumingMemoryBound(to: Float32.self)
            values.append(contentsOf: UnsafeBufferPointer(start: line, count: columns))
        }
        let w = Double(columns), h = Double(rows)
        var g = CameraGeometry(width: w, height: h, fx: w / 2 / tan(pictureAngle / 2), fy: w / 2 / tan(pictureAngle / 2), cx: w / 2, cy: h / 2)
        if let c = data.cameraCalibrationData {
            let m = c.intrinsicMatrix, k = w / Double(c.intrinsicMatrixReferenceDimensions.width)
            g = CameraGeometry(width: w, height: h, fx: Double(m.columns.0.x) * k, fy: Double(m.columns.1.y) * k, cx: Double(m.columns.2.x) * k, cy: Double(m.columns.2.y) * k)
        }
        onDepth?(values, columns, rows, g, time)
    }
}

extension Camera: AVCapturePhotoCaptureDelegate {
    func photoOutput(_ output: AVCapturePhotoOutput, didFinishProcessingPhoto photo: AVCapturePhoto, error: Error?) {
        guard error == nil, let file = photo.fileDataRepresentation() else { return }
        let stamp = photo.timestamp
        let time = session.synchronizationClock.map { CMSyncConvertTime(stamp, from: $0, to: CMClockGetHostTimeClock()) } ?? stamp
        onPhoto?(file, time.seconds)
    }
}
