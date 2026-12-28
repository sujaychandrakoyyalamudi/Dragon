import AVFoundation
import DragonKit
import MediaPlayer
import Speech

/// Ears and mouth of the drone. It listens through the AirPods, recognises speech on the phone itself, and speaks every answer.
@MainActor final class Voice: NSObject, ObservableObject {
    /// The last words, for the screen.
    @Published private(set) var heard = ""
    @Published private(set) var problem: String?
    /// Name of the headset whose microphone is in use.
    @Published private(set) var headset: String?

    var onCommand: ((Intent) -> Void)?
    var onStem: ((StemPress) -> Void)?
    var grammar = VoiceGrammar() { didSet { tracker.grammar = grammar } }
    var usesStem = false { didSet { if usesStem != oldValue { setUpStem() } } }

    private let audio = AVAudioEngine(), synthesizer = AVSpeechSynthesizer(), microphone = Microphone()
    private let recognizer = SFSpeechRecognizer(locale: Locale(identifier: "en-US"))
    private var task: SFSpeechRecognitionTask?
    private var tracker = TranscriptTracker(VoiceGrammar()), own = OwnVoice()
    /// Counts the recognition requests: answers to an older one are ignored.
    private var request = 0
    private var listeningSince = 0.0, changedAt = 0.0, queued = 0
    private var isOn = false, isOpening = false
    private var timer: Timer?
    private lazy var tones = (short: Self.player(0.25), long: Self.player(1))
    /// Until then all sound goes through the phone's own loudspeaker; nil = the usual way.
    private var loudUntil: Double?

    /// Hands the sound to the present request, on the audio thread.
    private final class Microphone: @unchecked Sendable {
        private let lock = NSLock()
        private var target: SFSpeechAudioBufferRecognitionRequest?, muted = false

        func connect(_ r: SFSpeechAudioBufferRecognitionRequest?) {
            lock.lock()
            target?.endAudio()
            target = r
            lock.unlock()
        }

        func mute(_ on: Bool) {
            lock.lock()
            muted = on
            lock.unlock()
        }

        func take(_ sound: AVAudioPCMBuffer) {
            lock.lock()
            defer { lock.unlock() }
            if !muted { target?.append(sound) }
        }
    }

    // ------------------------------------------------------------------------------------------- on and off

    func start() {
        guard !isOn else { return }
        isOn = true
        synthesizer.delegate = self
        let c = NotificationCenter.default
        c.addObserver(self, selector: #selector(changed), name: AVAudioSession.routeChangeNotification, object: nil)
        c.addObserver(self, selector: #selector(changed), name: AVAudioSession.interruptionNotification, object: nil)
        c.addObserver(self, selector: #selector(changed), name: .AVAudioEngineConfigurationChange, object: audio)
        SFSpeechRecognizer.requestAuthorization { [weak self] speech in
            AVAudioApplication.requestRecordPermission { sound in
                DispatchQueue.main.async {
                    guard speech == .authorized, sound else {
                        self?.problem = "The app may not listen. Allow the microphone and speech recognition in the iPhone's settings, under Dragon."
                        return
                    }
                    self?.open()
                }
            }
        }
        let t = Timer(timeInterval: 0.1, repeats: true) { [weak self] _ in MainActor.assumeIsolated { self?.tick() } }
        RunLoop.main.add(t, forMode: .common)
        timer = t
    }

    /// AirPods came or went, or a phone call is over. Several of these come at once.
    @objc nonisolated private func changed(_ n: Notification) {
        DispatchQueue.main.async { [weak self] in
            guard let self, self.isOn, !self.isOpening, self.loudUntil == nil else { return }
            let route = AVAudioSession.sharedInstance().currentRoute, name = Self.headset(route)
            // The app's own changes come back as a notification: only react if something is different or silent.
            guard name != self.headset || !self.audio.isRunning else { return }
            self.headset = name
            self.isOpening = true
            DispatchQueue.main.asyncAfter(deadline: .now() + 0.5) {
                self.isOpening = false
                self.open()
            }
        }
    }

    private static func headset(_ route: AVAudioSessionRouteDescription) -> String? {
        route.inputs.first { [.bluetoothHFP, .bluetoothLE, .headsetMic].contains($0.portType) }?.portName
    }

    private func open() {
        guard isOn else { return }
        do {
            let s = AVAudioSession.sharedInstance()
            try s.setCategory(.playAndRecord, mode: .default, options: [.allowBluetoothHFP, .defaultToSpeaker])
            try s.setActive(true)
            if let ear = s.availableInputs?.first(where: { [.bluetoothHFP, .bluetoothLE].contains($0.portType) }) { try? s.setPreferredInput(ear) }
            headset = Self.headset(s.currentRoute)

            audio.stop()
            let input = audio.inputNode
            input.removeTap(onBus: 0)
            let format = input.outputFormat(forBus: 0)
            guard format.sampleRate > 0, format.channelCount > 0 else { throw Camera.Failure("there is no microphone") }
            input.installTap(onBus: 0, bufferSize: 2048, format: format) { [microphone] sound, _ in microphone.take(sound) }
            audio.prepare()
            try audio.start()
            problem = nil
            listen()
        } catch {
            problem = "The microphone does not work: \(error.localizedDescription)"
        }
    }

    // ------------------------------------------------------------------------------------------- listening

    private static let hints = ["Dragon", "Dragon follow me", "Dragon stop", "Dragon land", "Dragon come back", "Dragon take off", "dronie", "helix", "rocket",
                                "orbit left", "orbit right", "show time", "Dragon ceiling six metres", "closer", "farther", "higher", "lower", "panorama", "burst"]

    private func listen() {
        guard let recognizer, recognizer.supportsOnDeviceRecognition else {
            problem = "English speech recognition is not on this iPhone yet. Switch on dictation with English in Settings, General, Keyboard, and wait for the download."
            return
        }
        task?.cancel()
        let r = SFSpeechAudioBufferRecognitionRequest()
        r.shouldReportPartialResults = true
        r.requiresOnDeviceRecognition = true        // no network in the mountains, and nobody else listens
        r.contextualStrings = Self.hints + grammar.planNames
        request += 1
        let mine = request
        (listeningSince, changedAt) = (FlightEngine.uptime, FlightEngine.uptime)
        tracker.reset()
        task = recognizer.recognitionTask(with: r) { [weak self] result, error in
            let text = result?.bestTranscription.formattedString, final = result?.isFinal ?? false, failed = error != nil
            DispatchQueue.main.async {
                guard let self, self.request == mine else { return }
                if let text { self.read(text, final) }
                if final || failed { self.listenAgain(mine) }
            }
        }
        microphone.connect(r)
    }

    private func listenAgain(_ old: Int) {
        DispatchQueue.main.asyncAfter(deadline: .now() + 0.2) { [weak self] in
            guard let self, self.isOn, self.request == old, self.audio.isRunning else { return }
            self.listen()
        }
    }

    private func read(_ text: String, _ final: Bool) {
        if !text.isEmpty, !heard.hasSuffix(text) {
            heard = String(text.suffix(80))
            changedAt = FlightEngine.uptime
        }
        act(tracker.update(text, final: final, FlightEngine.uptime))
    }

    private func tick() {
        let now = FlightEngine.uptime
        act(tracker.tick(now))
        if let t = loudUntil, now > t { endLoudness() }
        // A request that runs for minutes gets slow: start a new one in a pause.
        if audio.isRunning, now - listeningSince > 50, now - changedAt > 2 { listen() }
    }

    private func act(_ r: VoiceGrammar.Reading?) {
        switch r {
        case let .command(intent)?: if !own.covers(intent, FlightEngine.uptime) { onCommand?(intent) }
        case .unclear?: speak("I did not understand that.", urgent: false)
        case nil: break
        }
    }

    // -------------------------------------------------------------------------------------------- speaking

    private func speak(_ text: String, urgent: Bool) {
        if urgent {
            synthesizer.stopSpeaking(at: .immediate)
            queued = 0
        }
        // Old news help nobody.
        guard queued < 4 else { return }
        let u = AVSpeechUtterance(string: text)
        u.voice = AVSpeechSynthesisVoice(language: "en-US")
        queued += 1
        synthesizer.speak(u)
    }

    // ---------------------------------------------------------------------------------------------- tones

    /// For everybody round the drone, and for the owner 30 metres away: through the phone's own loudspeaker, also when a headset is
    /// connected. Nothing is heard through the headset's microphone meanwhile; the stop switch works all the same.
    private func sound(long: Bool) {
        if loudUntil == nil { try? AVAudioSession.sharedInstance().overrideOutputAudioPort(.speaker) }
        loudUntil = FlightEngine.uptime + 1.6
        let player = long ? tones.long : tones.short
        player?.currentTime = 0
        player?.play()
    }

    /// Back to the headset. The change stops the microphone, too, so everything is set up again.
    private func endLoudness() {
        loudUntil = nil
        try? AVAudioSession.sharedInstance().overrideOutputAudioPort(.none)
        if isOn { open() }
    }

    /// The owner tries how far the count can be heard, and sets the loudspeaker's volume meanwhile.
    func tryTones() {
        for i in 0..<10 { DispatchQueue.main.asyncAfter(deadline: .now() + Double(i)) { [weak self] in self?.sound(long: i == 9) } }
    }

    private static func player(_ seconds: Double) -> AVAudioPlayer? {
        let p = try? AVAudioPlayer(data: tone(seconds), fileTypeHint: AVFileType.wav.rawValue)
        p?.prepareToPlay()
        return p
    }

    /// A sound file with one tone. Small loudspeakers are loudest at 2.8 kHz, where the ear is most sensitive, and motors and wind are not.
    static func tone(_ seconds: Double) -> Data {
        let rate = 44_100.0, count = Int(seconds * rate)
        var file = Data()
        func text(_ s: String) { file.append(contentsOf: s.utf8) }
        func number<T: FixedWidthInteger>(_ x: T) { withUnsafeBytes(of: x.littleEndian) { file.append(contentsOf: $0) } }
        text("RIFF"); number(UInt32(36 + 2 * count)); text("WAVEfmt "); number(UInt32(16)); number(UInt16(1)); number(UInt16(1))
        number(UInt32(rate)); number(UInt32(rate) * 2); number(UInt16(2)); number(UInt16(16)); text("data"); number(UInt32(2 * count))
        for i in 0..<count {
            // Soft edges, 5 ms long, so that it does not click.
            let edge = min(Double(min(i, count - i)) / (0.005 * rate), 1)
            number(Int16(edge * 32_000 * sin(2 * .pi * 2800 * Double(i) / rate)))
        }
        return file
    }

    // ----------------------------------------------------------------------------------------- AirPods stem

    /// Experimental: iOS sends the presses only to the app that it takes for the present player.
    private func setUpStem() {
        let c = MPRemoteCommandCenter.shared()
        for (command, press) in [(c.togglePlayPauseCommand, StemPress.single), (c.playCommand, .single), (c.pauseCommand, .single), (c.nextTrackCommand, .double)] {
            command.removeTarget(nil)
            guard usesStem else { continue }
            command.addTarget { [weak self] _ in
                DispatchQueue.main.async { self?.onStem?(press) }
                return .success
            }
        }
        MPNowPlayingInfoCenter.default().nowPlayingInfo = usesStem ? [MPMediaItemPropertyTitle: "Dragon"] : nil
        MPNowPlayingInfoCenter.default().playbackState = usesStem ? .playing : .stopped
    }
}

extension Voice: Announcer {
    nonisolated func say(_ text: String, urgent: Bool) { DispatchQueue.main.async { [weak self] in self?.speak(text, urgent: urgent) } }
    nonisolated func beep(long: Bool) { DispatchQueue.main.async { [weak self] in self?.sound(long: long) } }
}

extension Voice: AVSpeechSynthesizerDelegate {
    /// Without a headset the microphone hears the phone's own loudspeaker, and "Dragon" is part of what it says.
    nonisolated func speechSynthesizer(_ s: AVSpeechSynthesizer, didStart u: AVSpeechUtterance) {
        let text = u.speechString
        DispatchQueue.main.async { [weak self] in
            guard let self else { return }
            self.microphone.mute(self.headset == nil)
            self.own.begins(text, self.grammar)
        }
    }

    nonisolated func speechSynthesizer(_ s: AVSpeechSynthesizer, didFinish u: AVSpeechUtterance) { ended() }
    nonisolated func speechSynthesizer(_ s: AVSpeechSynthesizer, didCancel u: AVSpeechUtterance) { ended() }

    nonisolated private func ended() {
        DispatchQueue.main.async { [weak self] in
            guard let self else { return }
            self.queued = max(self.queued - 1, 0)
            self.own.ends(FlightEngine.uptime)
            if self.queued == 0 { self.microphone.mute(false) }
        }
    }
}
