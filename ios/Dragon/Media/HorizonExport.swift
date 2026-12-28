import AVFoundation
import CoreImage
import DragonKit
import ImageIO

/// Makes levelled copies of films and photos: the cradle keeps the camera's height, but the drone's lean to the side turns the picture.
/// Each picture is turned back by the roll that the phone measured, and the film is cropped once, so that no corner is empty.
enum HorizonExport {
    /// `image`: as the sensor saw it. The result begins at the origin and has the size `out`.
    static func level(_ image: CIImage, roll: Double, scale: Double, _ mounting: Mounting, to out: CGSize) -> CIImage {
        let e = image.extent, k = out.width / (e.width * scale)
        // Core Image counts angles against the clock. A camera that is rolled clockwise sees the world turned the other way.
        let turn = (mounting == .upsideDown ? .pi : 0) - roll
        let t = CGAffineTransform(translationX: -e.midX, y: -e.midY).concatenating(CGAffineTransform(rotationAngle: turn))
            .concatenating(CGAffineTransform(scaleX: k, y: k)).concatenating(CGAffineTransform(translationX: out.width / 2, y: out.height / 2))
        return image.transformed(by: t, highQualityDownsample: true).cropped(to: CGRect(origin: .zero, size: out))
    }

    static func size(_ width: Double, _ height: Double, scale: Double) -> CGSize {
        let h = min(Double(HorizonLevel.outputHeight(source: height, scale: scale)), height), w = h * width / height
        return CGSize(width: (w / 2).rounded() * 2, height: (h / 2).rounded() * 2)
    }

    /// `progress`: 0...1, on any thread.
    static func clip(_ source: URL, _ sidecar: ClipSidecar, to target: URL, codec: AVVideoCodecType = .hevc, progress: @escaping @Sendable (Double) -> Void) async throws {
        let asset = AVURLAsset(url: source)
        guard let track = try await asset.loadTracks(withMediaType: .video).first else { throw Camera.Failure("There is no film in this file.") }
        let natural = try await track.load(.naturalSize), length = try await asset.load(.duration).seconds
        let level = HorizonLevel.scale(width: natural.width, height: natural.height, rolls: sidecar.frames.map(\.roll))
        let out = size(natural.width, natural.height, scale: level.scale)

        let pixels = kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange
        let reader = try AVAssetReader(asset: asset)
        let pictures = AVAssetReaderTrackOutput(track: track, outputSettings: [kCVPixelBufferPixelFormatTypeKey as String: pixels])
        pictures.alwaysCopiesSampleData = false
        reader.add(pictures)
        try? FileManager.default.removeItem(at: target)
        let writer = try AVAssetWriter(outputURL: target, fileType: .mov)
        let input = AVAssetWriterInput(mediaType: .video, outputSettings: ClipRecorder.settings(width: Int(out.width), height: Int(out.height), codec: codec))
        let adaptor = AVAssetWriterInputPixelBufferAdaptor(assetWriterInput: input, sourcePixelBufferAttributes: [
            kCVPixelBufferPixelFormatTypeKey as String: pixels, kCVPixelBufferWidthKey as String: Int(out.width), kCVPixelBufferHeightKey as String: Int(out.height),
            kCVPixelBufferIOSurfacePropertiesKey as String: [String: Any](),
        ])
        writer.add(input)
        guard reader.startReading(), writer.startWriting() else { throw reader.error ?? writer.error ?? Camera.Failure("The film cannot be read.") }

        let context = CIContext(options: [.cacheIntermediates: false])
        var first: CMTime?
        while let sample = pictures.copyNextSampleBuffer() {
            try Task.checkCancellation()
            guard let buffer = CMSampleBufferGetImageBuffer(sample) else { continue }
            let time = CMSampleBufferGetPresentationTimeStamp(sample)
            if first == nil {
                writer.startSession(atSourceTime: time)
                first = time
            }
            let passed = (time - (first ?? time)).seconds
            let roll = HorizonLevel.applied(sidecar.roll(at: passed), limit: level.limit)
            while !input.isReadyForMoreMediaData, writer.status == .writing { try await Task.sleep(nanoseconds: 3_000_000) }
            var made: CVPixelBuffer?
            guard writer.status == .writing, let pool = adaptor.pixelBufferPool, CVPixelBufferPoolCreatePixelBuffer(nil, pool, &made) == kCVReturnSuccess,
                  let canvas = made else { break }
            CVBufferPropagateAttachments(buffer, canvas)        // what its colours mean
            context.render(Self.level(CIImage(cvPixelBuffer: buffer), roll: roll, scale: level.scale, sidecar.mounting, to: out), to: canvas)
            guard adaptor.append(canvas, withPresentationTime: time) else { break }
            if length > 0 { progress(min(passed / length, 1)) }
        }
        input.markAsFinished()
        await writer.finishWriting()
        guard writer.status == .completed, reader.status == .completed else {
            try? FileManager.default.removeItem(at: target)
            throw writer.error ?? reader.error ?? Camera.Failure("The levelled film could not be written.")
        }
        progress(1)
    }

    /// Photos come upright already: the camera notes in the file which way up it hung.
    static func photo(_ source: URL, roll: Double, to target: URL) throws {
        guard let image = CIImage(contentsOf: source, options: [.applyOrientationProperty: true]) else { throw Camera.Failure("The photo cannot be read.") }
        let e = image.extent, k = HorizonLevel.scale(width: e.width, height: e.height, roll: roll)
        let out = CGSize(width: (e.width * k).rounded(.down), height: (e.height * k).rounded(.down))
        let flat = level(image, roll: roll, scale: k, .upright, to: out)
        guard let colours = image.colorSpace ?? CGColorSpace(name: CGColorSpace.displayP3) else { throw Camera.Failure("The photo has no colours.") }
        try CIContext().writeHEIFRepresentation(of: flat, to: target, format: .RGBA8, colorSpace: colours)
    }
}
