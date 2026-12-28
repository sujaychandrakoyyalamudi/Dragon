import AVFoundation
import DragonKit
import SwiftUI

/// The camera's picture with a frame round every person. A tap on somebody chooses them.
struct CameraView: UIViewRepresentable {
    let session: AVCaptureSession
    let scene: AppModel.PeopleInView
    let mounting: Mounting
    let onTap: (Int) -> Void

    func makeUIView(context: Context) -> Preview {
        let v = Preview()
        v.preview.session = session
        v.preview.videoGravity = .resizeAspect
        return v
    }

    func updateUIView(_ v: Preview, context: Context) {
        v.onTap = onTap
        v.show(scene, mounting)
    }

    final class Preview: UIView {
        override class var layerClass: AnyClass { AVCaptureVideoPreviewLayer.self }
        /// Always of this kind, because of the line above.
        var preview: AVCaptureVideoPreviewLayer { layer as! AVCaptureVideoPreviewLayer }
        var onTap: ((Int) -> Void)?
        private let others = CAShapeLayer(), subject = CAShapeLayer()
        /// Where the people are, 0...1 in the sensor's own picture from its top left.
        private var places: [CGRect] = []

        override init(frame: CGRect) {
            super.init(frame: frame)
            backgroundColor = .black
            for (l, colour) in [(others, UIColor.white), (subject, UIColor.systemGreen)] {
                (l.fillColor, l.strokeColor, l.lineWidth) = (nil, colour.cgColor, 3)
                layer.addSublayer(l)
            }
            addGestureRecognizer(UITapGestureRecognizer(target: self, action: #selector(tap)))
        }

        @available(*, unavailable) required init?(coder: NSCoder) { nil }

        override func layoutSubviews() {
            super.layoutSubviews()
            let angle: CGFloat
            switch window?.windowScene?.interfaceOrientation {
            case .landscapeRight?: angle = 0
            case .landscapeLeft?: angle = 180
            case .portraitUpsideDown?: angle = 270
            default: angle = 90
            }
            if let c = preview.connection, c.isVideoRotationAngleSupported(angle) { c.videoRotationAngle = angle }
        }

        func show(_ s: AppModel.PeopleInView, _ mounting: Mounting) {
            let g = s.geometry
            places = s.people.map { d in
                let a = g.pixel(d.xMin, d.yMin, mounting), b = g.pixel(d.xMax, d.yMax, mounting)
                return CGRect(x: min(a.x, b.x) / g.width, y: min(a.y, b.y) / g.height, width: abs(b.x - a.x) / g.width, height: abs(b.y - a.y) / g.height)
            }
            let all = CGMutablePath(), chosen = CGMutablePath()
            for (i, r) in places.enumerated() { (i == s.subject ? chosen : all).addRect(preview.layerRectConverted(fromMetadataOutputRect: r)) }
            CATransaction.begin()
            CATransaction.setDisableActions(true)
            (others.path, subject.path) = (all, chosen)
            CATransaction.commit()
        }

        @objc private func tap(_ g: UITapGestureRecognizer) {
            let p = preview.captureDevicePointConverted(fromLayerPoint: g.location(in: self))
            func away(_ r: CGRect) -> CGFloat { hypot(r.midX - p.x, r.midY - p.y) }
            let hit = places.indices.filter { places[$0].insetBy(dx: -0.02, dy: -0.02).contains(p) }.min { away(places[$0]) < away(places[$1]) }
            if let hit { onTap?(hit) }
        }
    }
}

/// What the simulated camera sees in a rehearsal: the people as boxes.
struct RehearsalView: View {
    let scene: AppModel.PeopleInView
    let onTap: (Int) -> Void

    var body: some View {
        Canvas { c, size in
            c.fill(Path(CGRect(origin: .zero, size: size)), with: .color(.black))
            for (i, d) in scene.people.enumerated() {
                c.stroke(Path(rect(d, size)), with: .color(i == scene.subject ? .green : .white), lineWidth: 3)
            }
            c.draw(Text("Rehearsal: the frame is the simulated person").font(.caption).foregroundColor(.white), at: CGPoint(x: size.width / 2, y: 14))
        }
        .aspectRatio(16 / 9, contentMode: .fit)
        .overlay(GeometryReader { g in
            Color.clear.contentShape(Rectangle()).onTapGesture { p in if let i = scene.people.firstIndex(where: { rect($0, g.size).contains(p) }) { onTap(i) } }
        })
    }

    private func rect(_ d: Detection, _ size: CGSize) -> CGRect {
        let g = scene.geometry, a = g.pixel(d.xMin, d.yMin, .upright), b = g.pixel(d.xMax, d.yMax, .upright), k = size.width / g.width
        return CGRect(x: a.x * k, y: a.y * k, width: (b.x - a.x) * k, height: (b.y - a.y) * k)
    }
}
