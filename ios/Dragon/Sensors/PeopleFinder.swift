import CoreImage
import DragonKit
import Vision

/// Finds people, their arm signs and their looks in the camera's pictures, with Apple's Vision framework, on the phone.
///
/// Which of the people is the one to film is decided by the core; it answers after every picture through `learn`.
final class PeopleFinder: @unchecked Sendable {
    /// Every picture that was looked at, also those without anybody. On the finder's queue.
    var onPeople: ((_ time: Double, _ people: [Detection], _ raisedArms: Int?, _ geometry: CameraGeometry) -> Void)?
    var onGesture: ((Gesture) -> Void)?
    /// Distances of the last picture of the LiDAR.
    var depth: (() -> (values: [Float], columns: Int, rows: Int, geometry: CameraGeometry, time: Double)?)?

    /// What the core knows after the last picture.
    struct Answer {
        var subject: Int?
        var status = TrackStatus.idle
        /// Where it expects the person now, in tangent coordinates.
        var expected: (x: Double, y: Double)?
    }

    private let queue = DispatchQueue(label: "dragon.vision", qos: .userInteractive)
    private let lock = NSLock()
    private var isBusy = false
    private let context = CIContext(options: [.cacheIntermediates: false])

    // On the queue
    private var answer = Answer(), people: [Detection] = [], prints: [Int: [Float]] = [:], size = 0.0
    private var looks = AppearanceModel(), gestures = GestureClassifier()
    private var number = 0, posedAt = 0.0, printedAt = 0.0

    /// Seconds between two pictures that are searched for arm signs, and between two looks at a person who walks alone.
    static let poseInterval = 0.1, printInterval = 1.0, crowdPrintInterval = 0.2
    /// Smaller than this share of the picture's height, somebody is easier to find in an enlarged part of the picture.
    static let small = 0.15

    /// Pictures that come while the last one is still being looked at are left out.
    func look(at p: CameraPicture, _ mounting: Mounting, roll: Double, gestures wantsGestures: Bool) {
        lock.lock()
        let free = !isBusy
        if free { isBusy = true }
        lock.unlock()
        guard free else { return }
        queue.async { [self] in
            autoreleasepool { search(p, mounting, roll, wantsGestures) }
            lock.lock()
            isBusy = false
            lock.unlock()
        }
    }

    /// Whom the core takes for the person to film.
    func learn(_ a: Answer) {
        queue.async { [self] in
            if a.status == .idle, answer.status != .idle || looks.isReady { looks = AppearanceModel() }
            answer = a
            guard let i = a.subject, people.indices.contains(i) else { return }
            size = people[i].height
            // Only while there is no doubt who it is.
            let alone = people.indices.allSatisfy { $0 == i || people[$0].overlap(people[i]) == 0 }
            if a.status == .tracking, alone, let print = prints[i] { looks.learn(print) }
        }
    }

    // ----------------------------------------------------------------------------------------- one picture

    private func search(_ p: CameraPicture, _ mounting: Mounting, _ roll: Double, _ wantsGestures: Bool) {
        number += 1
        var image = CIImage(cvPixelBuffer: p.buffer)
        if mounting == .upsideDown { image = image.oriented(.down) }
        let locked = answer.status != .idle

        // Everywhere, or, when the person is far away, mostly in an enlarged part of the picture around them.
        var part = CGRect(x: 0, y: 0, width: 1, height: 1)
        if locked, size > 0, size * p.geometry.fy / p.geometry.height < Self.small, let e = answer.expected, number % 3 != 0 {
            let box = p.geometry.visionBox(Detection(xMin: e.x - size, yMin: e.y - size, xMax: e.x + size, yMax: e.y + size), mounting)
            let side = max(3 * box.height, 0.3), x = box.x + box.width / 2, y = box.y + box.height / 2
            part = CGRect(x: x - side / 2, y: y - side / 2, width: side, height: side).intersection(part)
        }
        let request = VNDetectHumanRectanglesRequest()
        request.upperBodyOnly = false
        perform([request], on: image, part)
        var found: [Detection] = []
        for o in request.results ?? [] {
            let b = o.boundingBox
            if let d = p.geometry.detection(x: part.minX + b.minX * part.width, y: part.minY + b.minY * part.height, width: b.width * part.width,
                                            height: b.height * part.height, confidence: Double(o.confidence), mounting) { found.append(d) }
        }
        if let d = depth?(), abs(d.time - p.time) < 0.15 {
            for i in found.indices {
                guard let r = ObstacleFeed.range(to: found[i], d.values, columns: d.columns, rows: d.rows, d.geometry, mounting) else { continue }
                found[i].range = r.0
                found[i].rangeError = r.1
            }
        }
        if locked { compareLooks(&found, image, p, mounting) } else { prints = [:] }
        people = found

        var raised: Int?
        if p.time - posedAt >= (locked ? Self.poseInterval : 2 * Self.poseInterval), wantsGestures || !locked {
            posedAt = p.time
            if locked { watchArms(image, p, mounting, roll) } else { raised = armsUp(image, p, mounting, roll) }
        }
        onPeople?(p.time, found, raised, p.geometry)
    }

    /// Runs Vision on a part of the upright picture (0...1, from the bottom left), at most 1280 pixels wide.
    private func perform(_ requests: [VNRequest], on image: CIImage, _ part: CGRect) {
        let e = image.extent
        let r = CGRect(x: e.minX + part.minX * e.width, y: e.minY + part.minY * e.height, width: part.width * e.width, height: part.height * e.height)
            .integral.intersection(e)
        guard r.width > 8, r.height > 8 else { return }
        let k = min(1280 / max(r.width, r.height), 1)
        let cut = image.cropped(to: r).transformed(by: CGAffineTransform(translationX: -r.minX, y: -r.minY)).transformed(by: CGAffineTransform(scaleX: k, y: k))
        try? VNImageRequestHandler(ciImage: cut, orientation: .up, options: [.ciContext: context]).perform(requests)
    }

    /// The part of the picture around somebody, larger than their box by `margin` of its height on every side.
    private func around(_ d: Detection, _ p: CameraPicture, _ mounting: Mounting, margin: Double) -> CGRect {
        let b = p.geometry.visionBox(d, mounting), up = margin * b.height, across = up * p.geometry.height / p.geometry.width
        return CGRect(x: b.x - across, y: b.y - up, width: b.width + 2 * across, height: b.height + 2 * up).intersection(CGRect(x: 0, y: 0, width: 1, height: 1))
    }

    // ----------------------------------------------------------------------------------------------- looks

    /// Compares everybody with the person to film: now and then while they are alone, often in a crowd or after they were lost.
    private func compareLooks(_ found: inout [Detection], _ image: CIImage, _ p: CameraPicture, _ mounting: Mounting) {
        prints = [:]
        let doubt = found.count > 1 || answer.status != .tracking
        guard p.time - printedAt >= (doubt ? Self.crowdPrintInterval : Self.printInterval) else { return }
        printedAt = p.time
        let e = answer.expected ?? (0, 0)
        func away(_ d: Detection) -> Double { hypot(d.centre.x - e.x, d.centre.y - e.y) }
        for i in found.indices.sorted(by: { away(found[$0]) < away(found[$1]) }).prefix(4) {
            let request = VNGenerateImageFeaturePrintRequest()
            perform([request], on: image, around(found[i], p, mounting, margin: 0.05))
            guard let o = request.results?.first, o.elementType == .float else { continue }
            let print = o.data.withUnsafeBytes { Array($0.bindMemory(to: Float.self)) }
            prints[i] = print
            if looks.isReady { found[i].appearance = looks.score(print) }
        }
    }

    // ------------------------------------------------------------------------------------------------ arms

    private static let joints: [(VNHumanBodyPoseObservation.JointName, BodyPose.Joint)] = [
        (.nose, .nose), (.neck, .neck), (.leftShoulder, .leftShoulder), (.rightShoulder, .rightShoulder), (.leftElbow, .leftElbow), (.rightElbow, .rightElbow),
        (.leftWrist, .leftWrist), (.rightWrist, .rightWrist), (.leftHip, .leftHip), (.rightHip, .rightHip),
    ]

    /// Everybody's joints in a part of the picture, in units that are the same in both directions, y down.
    private func poses(_ image: CIImage, _ part: CGRect, _ p: CameraPicture) -> [BodyPose] {
        let request = VNDetectHumanBodyPoseRequest()
        perform([request], on: image, part)
        let ratio = p.geometry.width / p.geometry.height
        return (request.results ?? []).map { o in
            var joints: [BodyPose.Joint: BodyPose.Point] = [:]
            for (name, joint) in Self.joints {
                guard let q = try? o.recognizedPoint(name), q.confidence > 0 else { continue }
                let x = Double(part.minX + q.location.x * part.width), up = Double(part.minY + q.location.y * part.height)
                joints[joint] = BodyPose.Point(x * ratio, 1 - up, confidence: Double(q.confidence))
            }
            return BodyPose(time: p.time, joints: joints)
        }
    }

    /// Middle between the shoulders, as a share of the picture from its bottom left.
    private func chest(_ pose: BodyPose, _ p: CameraPicture) -> CGPoint? {
        guard let l = pose.joints[.leftShoulder], let r = pose.joints[.rightShoulder] else { return nil }
        return CGPoint(x: (l.x + r.x) / 2 * p.geometry.height / p.geometry.width, y: 1 - (l.y + r.y) / 2)
    }

    /// Only the signs of the person who is being filmed count.
    private func watchArms(_ image: CIImage, _ p: CameraPicture, _ mounting: Mounting, _ roll: Double) {
        guard answer.status == .tracking, let e = answer.expected, size > 0,
              let me = people.min(by: { hypot($0.centre.x - e.x, $0.centre.y - e.y) < hypot($1.centre.x - e.x, $1.centre.y - e.y) }),
              hypot(me.centre.x - e.x, me.centre.y - e.y) < size else {
            _ = gestures.update(nil, roll: roll, p.time)
            return
        }
        let b = p.geometry.visionBox(me, mounting), box = CGRect(x: b.x, y: b.y, width: b.width, height: b.height).insetBy(dx: -0.2 * b.width, dy: -0.1 * b.height)
        let pose = poses(image, around(me, p, mounting, margin: 0.4), p).first { chest($0, p).map(box.contains) ?? false }
        if let g = gestures.update(pose, roll: roll, p.time) { onGesture?(g) }
    }

    /// Who of the people holds both arms up: that is how the owner says "me" from a distance.
    private func armsUp(_ image: CIImage, _ p: CameraPicture, _ mounting: Mounting, _ roll: Double) -> Int? {
        gestures.reset()
        let signs = poses(image, CGRect(x: 0, y: 0, width: 1, height: 1), p).filter { GestureClassifier.raisesBothArms($0, roll: roll) }
        guard signs.count == 1, let at = signs.first.flatMap({ chest($0, p) }) else { return nil }
        return people.firstIndex {
            let b = p.geometry.visionBox($0, mounting)
            return CGRect(x: b.x, y: b.y, width: b.width, height: b.height).contains(at)
        }
    }
}
