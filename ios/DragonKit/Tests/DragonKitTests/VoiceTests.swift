import XCTest
@testable import DragonKit

final class VoiceTests: XCTestCase {
    private let grammar = VoiceGrammar(planNames: ["Lake walk", "Castle", "Show time"])

    private func expect(_ text: String, _ intent: Intent, file: StaticString = #filePath, line: UInt = #line) {
        guard case let .command(got)? = grammar.read(text) else {
            return XCTFail("“\(text)” was not understood: \(String(describing: grammar.read(text)))", file: file, line: line)
        }
        switch (got, intent) {
        case let (.adjust(a, x?), .adjust(b, y?)):
            XCTAssertEqual(a, b, text, file: file, line: line)
            XCTAssertEqual(x, y, accuracy: 1e-6, text, file: file, line: line)
        case let (.shot(a), .shot(b)):
            XCTAssertEqual(a.kind, b.kind, text, file: file, line: line)
            XCTAssertEqual(a.distance ?? -1, b.distance ?? -1, accuracy: 1e-6, text, file: file, line: line)
        case let (.station(a, b), .station(c, d)):
            XCTAssertEqual(a ?? -1, c ?? -1, accuracy: 1e-6, text, file: file, line: line)
            XCTAssertEqual(b ?? -1, d ?? -1, accuracy: 1e-6, text, file: file, line: line)
        default: XCTAssertEqual(got, intent, text, file: file, line: line)
        }
    }

    func testEveryCommandOfTheTable() {
        expect("Dragon, play dead", .playDead)
        expect("Dragon, take off", .takeOff)
        expect("Dragon, yes", .yes)
        expect("Dragon, go", .yes)
        expect("Dragon, no", .no)
        expect("Dragon, cancel that", .no)
        expect("Dragon, follow me", .shot(ShotRequest(.follow)))
        expect("Dragon, follow me at eight metres", .shot(ShotRequest(.follow, distance: 8)))
        expect("Dragon, lead me", .shot(ShotRequest(.lead)))
        expect("Dragon, side shot left", .shot(ShotRequest(.sideLeft)))
        expect("Dragon, side shot from the right", .shot(ShotRequest(.sideRight)))
        expect("Dragon, orbit left", .shot(ShotRequest(.orbitLeft)))
        expect("Dragon, orbit right", .shot(ShotRequest(.orbitRight)))
        expect("Dragon, circle around me", .shot(ShotRequest(.orbitRight)))
        expect("Dragon, dronie", .shot(ShotRequest(.dronie)))
        expect("Dragon, rocket", .shot(ShotRequest(.rocket)))
        expect("Dragon, helix", .shot(ShotRequest(.helix)))
        expect("Dragon, from above", .shot(ShotRequest(.topDown)))
        expect("Dragon, keep this distance", .shot(ShotRequest(.keep)))
        expect("Dragon, stay there", .shot(ShotRequest(.stay)))
        expect("Dragon, closer", .adjust(.closer, nil))
        expect("Dragon, farther", .adjust(.farther, nil))
        expect("Dragon, a little higher please", .adjust(.higher, nil))
        expect("Dragon, go lower", .adjust(.lower, nil))
        expect("Dragon, distance ten metres", .station(distance: 10, height: nil))
        expect("Dragon, height 5 meters", .station(distance: nil, height: 5))
        expect("Dragon, faster", .faster)
        expect("Dragon, slow down", .slower)
        expect("Dragon, take a photo", .photo)
        expect("Dragon, take a picture of me", .photo)
        expect("Dragon, burst", .burst)
        expect("Dragon, take a panorama", .panorama)
        expect("Dragon, start the video", .startVideo)
        expect("Dragon, start recording", .startVideo)
        expect("Dragon, stop the video", .stopVideo)
        expect("Dragon, stop recording now", .stopVideo)
        expect("Dragon, show time", .showTime)
        expect("Dragon, fly plan lake walk", .flyPlan("Lake walk"))
        expect("Dragon, next", .next)
        expect("Dragon, continue", .carryOn)
        expect("Dragon, come back", .comeBack(land: nil))
        expect("Dragon, come back and land", .comeBack(land: true))
        expect("Dragon, land", .land)
        expect("Dragon, land right now", .land)
        expect("Dragon, stop", .stop)
        expect("Dragon, hold it", .stop)
        expect("Dragon, status", .status)
        expect("Dragon, how much battery do you have left", .status)
        expect("Dragon, look at me", .lookAtMe)
    }

    func testNumbersAndUnits() {
        expect("Dragon, closer by two metres", .adjust(.closer, 2))
        expect("Dragon, 2.5 meters closer", .adjust(.closer, 2.5))
        expect("dragon go up ten feet", .adjust(.higher, 3.048))
        expect("dragon 10ft higher", .adjust(.higher, 3.048))
        expect("dragon twenty five feet farther", .adjust(.farther, 25 * 0.3048))
        expect("dragon two and a half metres lower", .adjust(.lower, 2.5))
        expect("dragon two point five metres lower", .adjust(.lower, 2.5))
        expect("dragon half a metre closer", .adjust(.closer, 0.5))
        expect("dragon a metre higher", .adjust(.higher, 1))
        expect("dragon one metre higher", .adjust(.higher, 1))
        expect("dragon higher by three", .adjust(.higher, 3))
        expect("Dragon, ceiling six metres", .ceiling(6))
        expect("dragon raise the ceiling to ten metres", .ceiling(10))
        expect("dragon sealing 8", .ceiling(8))
        expect("dragon ceiling twenty feet", .ceiling(20 * 0.3048))
        XCTAssertEqual(grammar.read("dragon ceiling"), .unclear)
        let feet = VoiceGrammar(feet: true).read("dragon higher by three")
        XCTAssertEqual(feet, .command(.adjust(.higher, 3 * 0.3048)))
    }

    func testRecogniserNoise() {
        expect("uh okay Dragon... come back!", .comeBack(land: nil))
        expect("Drag on, follow me", .shot(ShotRequest(.follow)))
        expect("dragging take a photo", .photo)
        expect("hey dragons land", .land)
        expect("dragon lend", .land)
        expect("dragon droney", .shot(ShotRequest(.dronie)))
        expect("dragon show-time", .showTime)
        expect("Stop, Dragon!", .stop)
        expect("dragon follow no dragon come back", .comeBack(land: nil))       // the last address counts
        expect("dragon fly plan late walk", .flyPlan("Lake walk"))
        expect("dragon flight plan castles", .flyPlan("Castle"))
    }

    func testNothingWithoutTheWakeWord() {
        for text in ["land", "stop", "come back", "take off now", "follow me please", "", "the drone should land", "dry gun land"] {
            XCTAssertNil(grammar.read(text), text)
        }
        XCTAssertNil(grammar.read("dragon"), "still waiting for the command")
    }

    func testUnclearIsNotGuessed() {
        for text in ["dragon don't land", "dragon do not take off", "dragon never come back", "dragon what a lovely day", "dragon fly plan moon base",
                     "dragon we saw a castle and then a tower on the way to land near the lake"] {
            XCTAssertEqual(grammar.read(text), .unclear, text)
        }
    }

    // ------------------------------------------------------------------------------------- running recognition

    /// Feeds growing texts, 0.2 s apart, and ticks in between. Returns the commands with their times.
    private func play(_ texts: [String], rest: Double = 2) -> [(Double, Intent)] {
        var tracker = TranscriptTracker(grammar), out: [(Double, Intent)] = [], t = 10.0
        func note(_ r: VoiceGrammar.Reading?) { if case let .command(i)? = r { out.append((t, i)) } }
        for text in texts {
            note(tracker.update(text, final: false, t))
            for _ in 0..<4 {
                t += 0.05
                note(tracker.tick(t))
            }
        }
        for _ in 0..<Int(rest / 0.05) {
            t += 0.05
            note(tracker.tick(t))
        }
        return out
    }

    func testACommandCountsOnce() {
        let got = play(["dragon", "dragon stop", "dragon stop", "dragon stop", "dragon stop", "Dragon stop.", "Dragon, stop."])
        XCTAssertEqual(got.map(\.1), [.stop])
        XCTAssertLessThan(got.first?.0 ?? 99, 10.7, "urgent commands act within half a second")
    }

    func testStopVideoIsNotStop() {
        XCTAssertEqual(play(["dragon stop", "dragon stop the", "dragon stop the video"]).map(\.1), [.stopVideo])
    }

    func testSeveralCommandsInOneSentence() {
        let got = play(["dragon", "dragon take", "dragon take a photo"], rest: 1) + []
        XCTAssertEqual(got.map(\.1), [.photo])
        var tracker = TranscriptTracker(grammar)
        XCTAssertNil(tracker.update("dragon take a photo", final: false, 1))
        XCTAssertEqual(tracker.tick(2), .command(.photo))
        XCTAssertNil(tracker.update("dragon take a photo nice dragon", final: false, 3))
        XCTAssertNil(tracker.update("dragon take a photo nice dragon come back", final: false, 3.5))
        XCTAssertEqual(tracker.tick(4), .command(.comeBack(land: nil)))
        XCTAssertNil(tracker.tick(10))
    }

    func testOldWakeWordExpires() {
        var tracker = TranscriptTracker(grammar)
        XCTAssertNil(tracker.update("dragon", final: false, 0))
        XCTAssertNil(tracker.tick(7))
        XCTAssertNil(tracker.update("dragon we should stop", final: false, 8))
        XCTAssertNil(tracker.tick(10))
    }

    func testFinalText() {
        var tracker = TranscriptTracker(grammar)
        XCTAssertEqual(tracker.update("Dragon, higher", final: true, 0), .command(.adjust(.higher, nil)))
        XCTAssertEqual(tracker.update("Dragon, sing a song", final: true, 1), .unclear)
        XCTAssertNil(tracker.update("lovely", final: true, 2))
    }

    /// "Say: Dragon, yes" may come back through the microphone. That is nobody's yes.
    func testOwnVoiceDoesNotCount() {
        var own = OwnVoice()
        XCTAssertFalse(own.covers(.yes, 0))
        own.begins("Shall I take off? Say: Dragon, yes.", grammar)
        XCTAssert(own.covers(.yes, 100))
        XCTAssertFalse(own.covers(.photo, 100), "the person may say something else meanwhile")
        own.ends(200)
        // The next sentence proposes nothing.
        own.begins("I am at my ceiling.", grammar)
        own.ends(201)
        XCTAssert(own.covers(.yes, 201.4))
        XCTAssertFalse(own.covers(.yes, 201.6))
        for text in ["If the sky is free, say: Dragon, ceiling 8 metres.", "Say: Dragon, ceiling 8 metres. Or say: Dragon, higher."] {
            own.begins(text, grammar)
            XCTAssert(own.covers(.ceiling(8), 300), text)
            XCTAssertFalse(own.covers(.ceiling(6), 300), "another height is not the app's own")
        }
        // These must never have to be said twice. The app asks back before it takes off.
        own.begins("Say “Dragon, take off”, “Dragon, stop”, or “Dragon, land”.", grammar)
        for command in [Intent.takeOff, .stop, .land] { XCTAssertFalse(own.covers(command, 300), "\(command)") }
    }

    func testPlansAreFoundByEditDistance() {
        XCTAssertEqual(VoiceGrammar.editDistance(Array("lakewalk"), Array("legwalk")), 3)
        XCTAssertEqual(VoiceGrammar.editDistance(Array(""), Array("abc")), 3)
    }
}
