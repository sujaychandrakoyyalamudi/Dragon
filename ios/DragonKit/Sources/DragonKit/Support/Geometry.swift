import Foundation

/// Metres (or m/s) in the frame named where it is used; world frames are north, east, down.
public struct Vec3: Equatable, Sendable, Codable {
    public var x, y, z: Double

    public init(_ x: Double, _ y: Double, _ z: Double) { (self.x, self.y, self.z) = (x, y, z) }

    public static let zero = Vec3(0, 0, 0)
    public static func + (a: Vec3, b: Vec3) -> Vec3 { Vec3(a.x + b.x, a.y + b.y, a.z + b.z) }
    public static func - (a: Vec3, b: Vec3) -> Vec3 { Vec3(a.x - b.x, a.y - b.y, a.z - b.z) }
    public static func * (a: Vec3, k: Double) -> Vec3 { Vec3(a.x * k, a.y * k, a.z * k) }
    public static func * (k: Double, a: Vec3) -> Vec3 { a * k }

    public func dot(_ b: Vec3) -> Double { x * b.x + y * b.y + z * b.z }
    public func cross(_ b: Vec3) -> Vec3 { Vec3(y * b.z - z * b.y, z * b.x - x * b.z, x * b.y - y * b.x) }
    public var length: Double { dot(self).squareRoot() }
    public var horizontal: Double { hypot(x, y) }
    public var isFinite: Bool { x.isFinite && y.isFinite && z.isFinite }
}

/// Wraps an angle to (-pi, pi].
public func wrapPi(_ a: Double) -> Double {
    guard a.isFinite else { return a }
    let r = remainder(a, 2 * .pi)
    return r <= -.pi ? r + 2 * .pi : r
}

public func radians(_ degrees: Double) -> Double { degrees * .pi / 180 }
public func degrees(_ radians: Double) -> Double { radians * 180 / .pi }

extension Comparable {
    func clamped(_ low: Self, _ high: Self) -> Self { min(max(self, low), high) }
}

/// A place on the map. Height is measured from the take-off point.
public struct GeoPoint: Equatable, Sendable, Codable {
    public var latitude, longitude: Double

    public init(latitude: Double, longitude: Double) { (self.latitude, self.longitude) = (latitude, longitude) }

    public var isValid: Bool {
        latitude.isFinite && longitude.isFinite && abs(latitude) <= 90 && abs(longitude) <= 180 && !(latitude == 0 && longitude == 0)
    }
}

/// Flat-earth conversion around a reference point, with the same constants as ArduPilot. Good to centimetres over the
/// kilometre or so that a flight covers.
public struct LocalFrame: Equatable, Sendable {
    public let origin: GeoPoint
    /// Metres per degree of latitude.
    static let metresPerDegree = 111_318.84502145034

    public init(origin: GeoPoint) { self.origin = origin }

    public func north(_ p: GeoPoint) -> Double { (p.latitude - origin.latitude) * Self.metresPerDegree }

    public func east(_ p: GeoPoint) -> Double {
        remainder(p.longitude - origin.longitude, 360) * Self.metresPerDegree * scale((p.latitude + origin.latitude) / 2)
    }

    public func geo(north: Double, east: Double) -> GeoPoint {
        let latitude = origin.latitude + north / Self.metresPerDegree
        let longitude = origin.longitude + east / (Self.metresPerDegree * scale((latitude + origin.latitude) / 2))
        return GeoPoint(latitude: latitude, longitude: remainder(longitude, 360))
    }

    private func scale(_ latitude: Double) -> Double { max(cos(radians(latitude)), 0.01) }
}
