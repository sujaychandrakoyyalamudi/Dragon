import CoreLocation
import DragonKit
import UIKit

/// Battery, storage, temperature and place of the phone.
@MainActor final class PhoneMonitor: NSObject, CLLocationManagerDelegate {
    private let places = CLLocationManager()
    private(set) var location: CLLocation?

    override init() {
        super.init()
        UIDevice.current.isBatteryMonitoringEnabled = true
        places.delegate = self
        places.desiredAccuracy = kCLLocationAccuracyBest
    }

    /// Only needed for a start without satellites and for the map.
    func start() {
        places.requestWhenInUseAuthorization()
        places.startUpdatingLocation()
    }

    nonisolated func locationManager(_ manager: CLLocationManager, didUpdateLocations locations: [CLLocation]) {
        guard let l = locations.last, l.horizontalAccuracy >= 0, l.horizontalAccuracy < 50 else { return }
        Task { @MainActor in self.location = l }
    }

    nonisolated func locationManager(_ manager: CLLocationManager, didFailWithError error: Error) {}

    var status: PhoneStatus {
        var s = PhoneStatus()
        // The simulator has no battery and says -1.
        s.battery = UIDevice.current.batteryLevel < 0 ? 1 : Double(UIDevice.current.batteryLevel)
        s.freeBytes = Folders.freeBytes
        switch ProcessInfo.processInfo.thermalState {
        case .nominal: s.heat = .normal
        case .fair: s.heat = .warm
        case .serious: s.heat = .hot
        case .critical: s.heat = .critical
        @unknown default: s.heat = .hot
        }
        if let l = location, l.timestamp.timeIntervalSinceNow > -60 {
            (s.place, s.altitude) = (GeoPoint(latitude: l.coordinate.latitude, longitude: l.coordinate.longitude), l.altitude)
        }
        return s
    }
}
