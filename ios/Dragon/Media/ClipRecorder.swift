import AVFoundation
import DragonKit

/// Writes the camera's pictures into a film file and remembers for every one of them how the camera was turned. Not safe for several
/// threads: everything but `finish`'s answer happens on the camera's queue.
final class ClipRecorder {
    let url: URL
    private let writer: AVAssetWriter, input: AVAssetWriterInput
    private var first: CMTime?
    private(set) var sidecar: ClipSidecar

    static func sidecarURL(_ file: URL) -> URL { file.deletingPathExtension().appendingPathExtension("json") }

    /// `sample`: the first picture, only for its format.
    init(_ url: URL, _ sample: CMSampleBuffer, settings: [String: Any]?, _ mounting: Mounting, drone: String) throws {
        self.url = url
        writer = try AVAssetWriter(outputURL: url, fileType: .mov)
        let format = CMSampleBufferGetFormatDescription(sample), size = format.map(CMVideoFormatDescriptionGetDimensions) ?? CMVideoDimensions(width: 3840, height: 2160)
        input = AVAssetWriterInput(mediaType: .video, outputSettings: settings ?? Self.settings(width: Int(size.width), height: Int(size.height)),
                                   sourceFormatHint: format)
        input.expectsMediaDataInRealTime = true
        // Players turn the film; the file keeps what the sensor saw.
        if mounting == .upsideDown { input.transform = CGAffineTransform(a: -1, b: 0, c: 0, d: -1, tx: CGFloat(size.width), ty: CGFloat(size.height)) }
        // If the app dies, the film is still good up to the last few seconds.
        writer.movieFragmentInterval = CMTime(value: 5, timescale: 1)
        sidecar = ClipSidecar(drone: drone, mounting: mounting)
        guard writer.canAdd(input) else { throw Camera.Failure("no encoder for this size") }
        writer.add(input)
        guard writer.startWriting() else { throw writer.error ?? Camera.Failure("unknown reason") }
    }

    static func settings(width: Int, height: Int, codec: AVVideoCodecType = .hevc) -> [String: Any] {
        // About 45 Mbit/s for 4K.
        [AVVideoCodecKey: codec, AVVideoWidthKey: width, AVVideoHeightKey: height,
         AVVideoCompressionPropertiesKey: [AVVideoAverageBitRateKey: max(width * height * 11 / 2, 1_000_000)]]
    }

    func add(_ sample: CMSampleBuffer, roll: Double, elevation: Double, _ tracking: TrackStatus, shot: String?) {
        let t = CMSampleBufferGetPresentationTimeStamp(sample)
        guard writer.status == .writing else { return }
        if first == nil {
            writer.startSession(atSourceTime: t)
            first = t
        }
        guard let first, input.isReadyForMoreMediaData, input.append(sample) else { return }
        sidecar.frames.append(.init(time: (t - first).seconds, roll: roll, elevation: elevation, tracking: tracking.rawValue, shot: shot))
    }

    /// `done` gets nil, or what went wrong.
    func finish(_ done: @escaping (String?) -> Void) {
        guard first != nil, writer.status == .writing else {
            writer.cancelWriting()
            return done(writer.error.map { "The film is incomplete: \($0.localizedDescription)" } ?? "There was nothing to film.")
        }
        input.markAsFinished()
        writer.finishWriting { [self] in
            guard writer.status == .completed else { return done("The film is incomplete: \(writer.error?.localizedDescription ?? "unknown reason")") }
            do {
                try JSONEncoder().encode(sidecar).write(to: Self.sidecarURL(url), options: .atomic)
                done(nil)
            } catch {
                done("The film is stored, but not how to level it: \(error.localizedDescription)")
            }
        }
    }
}
