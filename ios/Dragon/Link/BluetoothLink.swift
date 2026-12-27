import CoreBluetooth
import DragonKit

/// The connection to the Dragon Link board (docs/dragon-link.md): MAVLink over a serial service, plus the board's own values.
/// Everything here happens on one queue.
final class BluetoothLink: NSObject, Transport, @unchecked Sendable {
    private let radio = DispatchQueue(label: "dragon.bluetooth", qos: .userInteractive)
    private var central: CBCentralManager?
    private var board: CBPeripheral?
    private var parts: [CBUUID: CBCharacteristic] = [:]
    private var servicesLeft = 0
    private var waiting = UARTWriteQueue()
    private var report: ((LinkEvent) -> Void)?
    private var isOpen = false, hasWritten = false
    /// What the owner has to do before it can work.
    private var advice = ""
    private var sequence: UInt8 = 0
    private var orders: [(bytes: [UInt8], done: (LinkResult?) -> Void)] = []
    private var asked = false
    /// What the status said is fitted.
    private var fitted: [Int]?

    private static let uart = CBUUID(string: DragonLinkUUID.uartService), service = CBUUID(string: DragonLinkUUID.service)
    private static let write = CBUUID(string: DragonLinkUUID.uartWrite), notify = CBUUID(string: DragonLinkUUID.uartNotify)
    private static let info = CBUUID(string: DragonLinkUUID.info), status = CBUUID(string: DragonLinkUUID.status)
    private static let ranges = CBUUID(string: DragonLinkUUID.ranges), scan = CBUUID(string: DragonLinkUUID.scan)
    private static let config = CBUUID(string: DragonLinkUUID.config)
    private static let memory = "Drone's Bluetooth board"

    /// The board that the app connects to by itself.
    static var remembered: UUID? { UserDefaults.standard.string(forKey: memory).flatMap(UUID.init) }
    static func forget() { UserDefaults.standard.removeObject(forKey: memory) }

    static let pairingHelp = "Hold the pair button on the link board for two seconds while the drone is not armed. Its blue light then blinks fast for two "
        + "minutes. Enter the six digits from the board's label when the iPhone asks. If this iPhone was paired before, first remove the drone in the iPhone's "
        + "settings, under Bluetooth."

    // --------------------------------------------------------------------------------------------- Transport

    func start(on queue: DispatchQueue, _ events: @escaping (LinkEvent) -> Void) {
        radio.async { [self] in
            report = { e in queue.async { events(e) } }
            if central == nil { central = CBCentralManager(delegate: self, queue: radio) } else { search() }
        }
    }

    func stop() {
        radio.async { [self] in
            report = nil
            central?.stopScan()
            if let board { central?.cancelPeripheralConnection(board) }
            closed()
            board = nil
        }
    }

    func send(_ bytes: [UInt8], _ kind: FrameKind) {
        radio.async { [self] in
            guard isOpen else { return }
            waiting.add(bytes, kind)
            flush()
        }
    }

    func configure(_ command: LinkCommand, save: Bool, _ done: @escaping (LinkResult?) -> Void) {
        radio.async { [self] in
            guard isOpen, parts[Self.config] != nil else { return done(nil) }
            sequence &+= 1
            orders.append((command.encoded(sequence: sequence, save: save), done))
            order()
        }
    }

    // ------------------------------------------------------------------------------------------- on the queue

    private func search() {
        guard report != nil, let central else { return }
        switch central.state {
        case .poweredOn: break
        case .unauthorized: return tell("The app may not use Bluetooth. Allow it in the iPhone's settings, under Dragon.")
        case .poweredOff: return tell("Bluetooth is switched off.")
        case .unsupported: return tell("This device has no Bluetooth.")
        default: return
        }
        // An open wish to connect to a known board is fulfilled as soon as it can be heard.
        if let id = Self.remembered, let known = central.retrievePeripherals(withIdentifiers: [id]).first {
            tell("Waiting for \(known.name ?? "the drone") … \(advice)")
            connect(known)
        } else {
            tell("Searching for the drone … \(advice)")
            central.scanForPeripherals(withServices: [Self.service])
        }
    }

    private func tell(_ text: String) { report?(.disconnected(text)) }

    private func connect(_ p: CBPeripheral) {
        board = p
        p.delegate = self
        central?.connect(p)
    }

    private func closed() {
        (isOpen, hasWritten, asked, servicesLeft, fitted) = (false, false, false, 0, nil)
        parts = [:]
        waiting.removeAll()
        let open = orders
        orders = []
        open.forEach { $0.done(nil) }
    }

    private func lost(_ why: String) {
        closed()
        tell(why)
        radio.asyncAfter(deadline: .now() + 0.5) { [weak self] in if self?.isOpen == false { self?.search() } }
    }

    private func flush() {
        guard isOpen, let board, let c = parts[Self.write] else { return }
        let size = board.maximumWriteValueLength(for: .withoutResponse)
        // Before the first write iOS may say that it is not ready, and then never tells when it is.
        while board.canSendWriteWithoutResponse || !hasWritten, let bytes = waiting.next(size) {
            hasWritten = true
            board.writeValue(Data(bytes), for: c, type: .withoutResponse)
        }
    }

    /// One command for the board after the other.
    private func order() {
        guard !asked, let first = orders.first, let board, let c = parts[Self.config] else { return }
        asked = true
        board.writeValue(Data(first.bytes), for: c, type: .withResponse)
    }

    /// The board's description holds only until something is fitted, taken away or learnt.
    private func readAgain() { if let board, let c = parts[Self.info] { board.readValue(for: c) } }

    private func compare(_ status: LinkStatus) {
        let new = [Int(status.sensorsFitted), status.lidarFitted ? 1 : 0, status.learning == .done ? 1 : 0]
        if let fitted, fitted != new { readAgain() }
        fitted = new
    }

    private func words(_ error: Error?) -> String {
        guard let error else { return "The connection has ended." }
        let e = error as NSError
        let pairing = (e.domain == CBATTErrorDomain && [CBATTError.insufficientAuthentication.rawValue, CBATTError.insufficientEncryption.rawValue].contains(e.code))
            || (e.domain == CBErrorDomain && [CBError.peerRemovedPairingInformation.rawValue, CBError.encryptionTimedOut.rawValue].contains(e.code))
        if pairing { advice = "The drone is not paired with this iPhone. \(Self.pairingHelp)" }
        return pairing ? advice : "The connection was lost: \(error.localizedDescription)"
    }
}

extension BluetoothLink: CBCentralManagerDelegate {
    func centralManagerDidUpdateState(_ central: CBCentralManager) {
        if central.state != .poweredOn, isOpen || board != nil {
            closed()
            board = nil
        }
        search()
    }

    func centralManager(_ central: CBCentralManager, didDiscover p: CBPeripheral, advertisementData: [String: Any], rssi: NSNumber) {
        guard board == nil || board?.state == .disconnected else { return }
        central.stopScan()
        tell("Connecting to \(p.name ?? "the drone") …")
        connect(p)
    }

    func centralManager(_ central: CBCentralManager, didConnect p: CBPeripheral) { p.discoverServices([Self.uart, Self.service]) }

    func centralManager(_ central: CBCentralManager, didFailToConnect p: CBPeripheral, error: Error?) { lost(words(error)) }

    func centralManager(_ central: CBCentralManager, didDisconnectPeripheral p: CBPeripheral, error: Error?) { if p == board { lost(words(error)) } }
}

extension BluetoothLink: CBPeripheralDelegate {
    func peripheral(_ p: CBPeripheral, didDiscoverServices error: Error?) {
        guard error == nil, let s = p.services, s.count >= 2 else { return lost("This is not a complete Dragon Link board.") }
        servicesLeft = s.count
        s.forEach { p.discoverCharacteristics(nil, for: $0) }
    }

    func peripheral(_ p: CBPeripheral, didDiscoverCharacteristicsFor s: CBService, error: Error?) {
        for c in s.characteristics ?? [] { parts[c.uuid] = c }
        servicesLeft -= 1
        guard servicesLeft == 0 else { return }
        guard parts[Self.write] != nil, let serial = parts[Self.notify], let info = parts[Self.info] else { return lost("This is not a complete Dragon Link board.") }
        // The first of these makes the iPhone ask for the pairing number.
        p.readValue(for: info)
        for id in [Self.status, Self.ranges, Self.scan] { if let c = parts[id] { p.setNotifyValue(true, for: c) } }
        p.setNotifyValue(true, for: serial)
    }

    func peripheral(_ p: CBPeripheral, didUpdateNotificationStateFor c: CBCharacteristic, error: Error?) {
        guard c.uuid == Self.notify else { return }
        if let error {
            tell(words(error))
            central?.cancelPeripheralConnection(p)
        } else if c.isNotifying {
            UserDefaults.standard.set(p.identifier.uuidString, forKey: Self.memory)
            (isOpen, advice) = (true, "")
            report?(.connected)
            // Perhaps it came before the connection counted.
            if let i = parts[Self.info]?.value { report?(.info([UInt8](i))) }
        }
    }

    func peripheral(_ p: CBPeripheral, didUpdateValueFor c: CBCharacteristic, error: Error?) {
        guard error == nil, isOpen, let value = c.value else { return }
        let bytes = [UInt8](value)
        switch c.uuid {
        case Self.notify: report?(.received(bytes))
        case Self.status:
            report?(.status(bytes))
            LinkStatus(bytes).map(compare)
        case Self.ranges: report?(.ranges(bytes))
        case Self.scan: report?(.scan(bytes))
        case Self.info: report?(.info(bytes))
        default: break
        }
    }

    func peripheralIsReady(toSendWriteWithoutResponse p: CBPeripheral) { flush() }

    func peripheral(_ p: CBPeripheral, didWriteValueFor c: CBCharacteristic, error: Error?) {
        guard c.uuid == Self.config, asked, !orders.isEmpty else { return }
        asked = false
        let done = orders.removeFirst().done
        done(error.map { LinkResult(attError: ($0 as NSError).code) ?? .failed } ?? .ok)
        if error == nil { readAgain() }
        order()
    }
}
