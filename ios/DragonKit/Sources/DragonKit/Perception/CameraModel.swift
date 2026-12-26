import Foundation

/// The phone hangs in landscape, either way up. The back camera's own picture is upright when the phone's right edge
/// (seen from the screen side) is on top.
public enum Mounting: String, Codable, Sendable {
    case upright, upsideDown

    /// From gravity in the phone's axes (CoreMotion: x right, y up, z out of the screen; about 1 g long). Nil when the
    /// phone is not in landscape.
    public init?(gravity g: Vec3) {
        guard abs(g.x) > 0.5, abs(g.x) > 1.5 * abs(g.y) else { return nil }
        self = g.x < 0 ? .upright : .upsideDown
    }
}

extension CameraAttitude {
    /// Direction of the back camera from gravity in the phone's axes. The camera looks along -z. Roll is clockwise seen
    /// from behind the camera.
    public init?(time: Double, gravity g: Vec3, _ mounting: Mounting) {
        let length = g.length
        guard length > 0.5, length < 2 else { return nil }
        let side = mounting == .upright ? -1.0 : 1.0
        self.init(time: time, elevation: asin((g.z / length).clamped(-1, 1)), roll: atan2(side * g.y, side * g.x))
    }
}

/// Lens and picture of one camera setting, in pixels of the camera's own landscape picture.
public struct CameraGeometry: Equatable, Sendable {
    public var width, height: Double
    /// Focal lengths and optical centre.
    public var fx, fy, cx, cy: Double

    public init(width: Double, height: Double, fx: Double, fy: Double, cx: Double, cy: Double) {
        (self.width, self.height, self.fx, self.fy, self.cx, self.cy) = (width, height, fx, fy, cx, cy)
    }

    /// Same lens, picture scaled to another size.
    public func scaled(toWidth w: Double) -> CameraGeometry {
        let k = w / width
        return CameraGeometry(width: w, height: height * k, fx: fx * k, fy: fy * k, cx: cx * k, cy: cy * k)
    }

    /// Tangent coordinates (x right, y down, in the upright picture) of a pixel.
    public func tangent(_ px: Double, _ py: Double, _ mounting: Mounting) -> (x: Double, y: Double) {
        let s = mounting == .upright ? 1.0 : -1.0
        return (s * (px - cx) / fx, s * (py - cy) / fy)
    }

    /// Pixel of a direction, the reverse of `tangent`.
    public func pixel(_ x: Double, _ y: Double, _ mounting: Mounting) -> (x: Double, y: Double) {
        let s = mounting == .upright ? 1.0 : -1.0
        return (cx + s * x * fx, cy + s * y * fy)
    }

    /// A box in Vision's coordinates (0...1 of the upright picture, origin at the bottom left) as a detection. Vision is
    /// given the picture's orientation, so its box is already upright.
    public func detection(x: Double, y: Double, width w: Double, height h: Double, confidence: Double, _ mounting: Mounting) -> Detection? {
        guard [x, y, w, h, confidence].allSatisfy(\.isFinite), w > 0, h > 0 else { return nil }
        let left = x.clamped(0, 1), right = (x + w).clamped(0, 1), top = (1 - y - h).clamped(0, 1), bottom = (1 - y).clamped(0, 1)
        guard right > left, bottom > top else { return nil }
        // Upright fractions to the camera's own pixels: half a turn if the phone hangs the other way up.
        func corner(_ u: Double, _ v: Double) -> (x: Double, y: Double) {
            mounting == .upright ? tangent(u * width, v * height, mounting) : tangent((1 - u) * width, (1 - v) * height, mounting)
        }
        let a = corner(left, top), b = corner(right, bottom)
        let edge = 0.008
        var cut: Detection.Edges = []
        if left < edge { cut.insert(.left) }
        if right > 1 - edge { cut.insert(.right) }
        if top < edge { cut.insert(.top) }
        if bottom > 1 - edge { cut.insert(.bottom) }
        return Detection(xMin: a.x, yMin: a.y, xMax: b.x, yMax: b.y, confidence: confidence, cut: cut)
    }

    /// A detection's box in the units of Vision, for overlays and crops.
    public func visionBox(_ d: Detection, _ mounting: Mounting) -> (x: Double, y: Double, width: Double, height: Double) {
        let a = pixel(d.xMin, d.yMin, mounting), b = pixel(d.xMax, d.yMax, mounting)
        func fraction(_ p: (x: Double, y: Double)) -> (Double, Double) {
            mounting == .upright ? (p.x / width, p.y / height) : (1 - p.x / width, 1 - p.y / height)
        }
        let (l, t) = fraction(a), (r, b2) = fraction(b)
        return (l, 1 - b2, r - l, b2 - t)
    }
}

/// Levelling the horizon after landing: the cradle only tilts, so the drone's lean shows as a turn of the picture.
public enum HorizonLevel {
    /// Largest centred box with the picture's own proportions that stays inside the picture turned by `roll`,
    /// as a share of the picture's size (1 = no crop).
    public static func scale(width: Double, height: Double, roll: Double) -> Double {
        let c = abs(cos(roll)), s = abs(sin(roll))
        return min(width / (width * c + height * s), height / (width * s + height * c))
    }

    /// One crop for a whole clip, so that the picture does not breathe: enough for all but the most extreme moments.
    /// Those keep a rest of tilt; see `applied`.
    public static func scale(width: Double, height: Double, rolls: [Double], share: Double = 0.98) -> (scale: Double, limit: Double) {
        let sorted = rolls.map(abs).filter(\.isFinite).sorted()
        guard let last = sorted.last else { return (1, 0) }
        let limit = min(sorted[min(Int(Double(sorted.count) * share), sorted.count - 1)] + radians(0.2), last, radians(45))
        return (scale(width: width, height: height, roll: limit), limit)
    }

    /// The turn to take out of a frame so that the crop still fits.
    public static func applied(_ roll: Double, limit: Double) -> Double { roll.clamped(-limit, limit) }

    /// Output size: the largest usual video size that the levelled source still fills, never enlarged by more than 5 %.
    public static func outputHeight(source: Double, scale: Double) -> Int {
        let available = source * scale * 1.05
        return [2160, 1440, 1080, 720].first { Double($0) <= available } ?? 720
    }
}

/// What the app remembers about every frame of a clip, written next to it.
public struct ClipSidecar: Codable, Equatable, Sendable {
    public struct Frame: Codable, Equatable, Sendable {
        /// Seconds since the clip's first frame.
        public var time: Double
        public var roll, elevation: Double
        /// `TrackStatus` and the shot in progress.
        public var tracking: Int32
        public var shot: String?

        public init(time: Double, roll: Double, elevation: Double, tracking: Int32 = 0, shot: String? = nil) {
            (self.time, self.roll, self.elevation, self.tracking, self.shot) = (time, roll, elevation, tracking, shot)
        }
    }

    public var version = 1
    public var drone: String
    public var mounting: Mounting
    public var frames: [Frame] = []

    public init(drone: String, mounting: Mounting) { (self.drone, self.mounting) = (drone, mounting) }

    /// Camera roll at a time in the clip, between the frames that were recorded.
    public func roll(at time: Double) -> Double {
        guard let first = frames.first, let last = frames.last else { return 0 }
        if time <= first.time { return first.roll }
        if time >= last.time { return last.roll }
        var low = 0, high = frames.count - 1
        while high - low > 1 {
            let middle = (low + high) / 2
            if frames[middle].time <= time { low = middle } else { high = middle }
        }
        let a = frames[low], b = frames[high], span = b.time - a.time
        return span > 0 ? a.roll + wrapPi(b.roll - a.roll) * (time - a.time) / span : a.roll
    }
}
