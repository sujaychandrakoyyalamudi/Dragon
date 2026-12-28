import AVFoundation
import DragonKit
import Photos
import UIKit

/// Films and photos of the app, and what can be done with them after the landing.
@MainActor final class MediaStore: ObservableObject {
    struct Item: Identifiable, Equatable {
        let url: URL
        var id: String { url.lastPathComponent }
        var isFilm: Bool { url.pathExtension.lowercased() == "mov" }
        var isLevel: Bool { url.lastPathComponent.contains("level") }
        var name: String { url.deletingPathExtension().lastPathComponent }
    }

    @Published private(set) var items: [Item] = []
    /// The film being levelled, and how far it is (0...1).
    @Published private(set) var working: (id: String, share: Double)?
    @Published private(set) var savedToPhotos: Set<String> = []

    init() { reload() }

    func reload() { items = Folders.files(Folders.media, ["mov", "heic", "jpg"]).map { Item(url: $0) } }

    /// Called by the camera on its own queue: writes the file at once.
    nonisolated static func store(photo: Data, _ attitude: CameraAttitude?, drone: String, _ mounting: Mounting) -> Bool {
        let url = Folders.name("Photo", "heic", in: Folders.media)
        guard (try? photo.write(to: url)) != nil else { return false }
        var side = ClipSidecar(drone: drone, mounting: mounting)
        side.frames = [.init(time: 0, roll: attitude?.roll ?? 0, elevation: attitude?.elevation ?? 0)]
        try? JSONEncoder().encode(side).write(to: ClipRecorder.sidecarURL(url))
        return true
    }

    func sidecar(_ i: Item) -> ClipSidecar? {
        (try? Data(contentsOf: ClipRecorder.sidecarURL(i.url))).flatMap { try? JSONDecoder().decode(ClipSidecar.self, from: $0) }
    }

    /// Makes a second, level file next to the original.
    func level(_ i: Item) async throws {
        guard working == nil, let side = sidecar(i) else { return }
        let target = i.url.deletingLastPathComponent().appendingPathComponent("\(i.name) level.\(i.url.pathExtension)")
        working = (i.id, 0)
        defer {
            working = nil
            reload()
        }
        if i.isFilm {
            try await HorizonExport.clip(i.url, side, to: target) { share in Task { @MainActor [weak self] in if self?.working != nil { self?.working = (i.id, share) } } }
        } else {
            let source = i.url
            try await Task.detached { try HorizonExport.photo(source, roll: side.frames.first?.roll ?? 0, to: target) }.value
        }
    }

    /// Copies a film or photo into the iPhone's photo library.
    func saveToPhotos(_ i: Item) async throws {
        guard await PHPhotoLibrary.requestAuthorization(for: .addOnly) == .authorized else {
            throw Camera.Failure("The app may not add to your photo library. Allow it in the iPhone's settings, under Dragon.")
        }
        let url = i.url, kind: PHAssetResourceType = i.isFilm ? .video : .photo
        try await PHPhotoLibrary.shared().performChanges { PHAssetCreationRequest.forAsset().addResource(with: kind, fileURL: url, options: nil) }
        savedToPhotos.insert(i.id)
    }

    func delete(_ i: Item) {
        try? FileManager.default.removeItem(at: i.url)
        try? FileManager.default.removeItem(at: ClipRecorder.sidecarURL(i.url))
        reload()
    }

    /// A small picture for the list.
    nonisolated static func thumbnail(_ i: Item) async -> UIImage? {
        if i.isFilm {
            let g = AVAssetImageGenerator(asset: AVURLAsset(url: i.url))
            g.appliesPreferredTrackTransform = true
            g.maximumSize = CGSize(width: 400, height: 400)
            return try? await UIImage(cgImage: g.image(at: .zero).image)
        }
        guard let source = CGImageSourceCreateWithURL(i.url as CFURL, nil) else { return nil }
        let options = [kCGImageSourceCreateThumbnailFromImageAlways: true, kCGImageSourceCreateThumbnailWithTransform: true, kCGImageSourceThumbnailMaxPixelSize: 400] as [CFString: Any]
        return CGImageSourceCreateThumbnailAtIndex(source, 0, options as CFDictionary).map(UIImage.init(cgImage:))
    }
}
