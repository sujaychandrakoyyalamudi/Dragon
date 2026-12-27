import AVKit
import DragonKit
import SwiftUI

/// Films and photos. The horizon is levelled here, after the landing: the cradle only tilts, so the drone's lean to the side stays in the
/// picture.
struct LibraryScreen: View {
    @EnvironmentObject private var model: AppModel
    @EnvironmentObject private var media: MediaStore

    var body: some View {
        NavigationStack {
            List {
                ForEach(media.items) { item in NavigationLink { MediaDetail(item: item) } label: { MediaRow(item: item) } }
                    .onDelete { $0.map { media.items[$0] }.forEach(media.delete) }
            }
            .overlay { if media.items.isEmpty { ContentUnavailableView("Nothing filmed yet", systemImage: "film") } }
            .navigationTitle("Library")
            .onAppear { media.reload() }
        }
    }
}

private struct MediaRow: View {
    let item: MediaStore.Item
    @State private var picture: UIImage?

    var body: some View {
        HStack {
            Group {
                if let picture { Image(uiImage: picture).resizable().scaledToFill() } else { Color(.secondarySystemBackground) }
            }
            .frame(width: 96, height: 54).clipShape(RoundedRectangle(cornerRadius: 6))
            VStack(alignment: .leading) {
                Text(item.name).font(.subheadline)
                Text(ByteCountFormatter.string(fromByteCount: Int64(Folders.size(item.url)), countStyle: .file)).font(.caption).foregroundStyle(.secondary)
            }
        }
        .task(id: item.id) { picture = await MediaStore.thumbnail(item) }
    }
}

private struct MediaDetail: View {
    @EnvironmentObject private var model: AppModel
    @EnvironmentObject private var media: MediaStore
    @Environment(\.dismiss) private var dismiss
    let item: MediaStore.Item
    @State private var player: AVPlayer?
    @State private var picture: UIImage?

    var body: some View {
        List {
            Section {
                if let player { VideoPlayer(player: player).aspectRatio(16 / 9, contentMode: .fit) }
                if let picture { Image(uiImage: picture).resizable().scaledToFit() }
            }
            Section {
                if let w = media.working {
                    ProgressView(value: w.share) { Text(w.id == item.id ? "Levelling the horizon" : "Levelling another film") }
                } else if !item.isLevel, media.sidecar(item) != nil {
                    Button("Make a copy with a level horizon") { attempt { try await media.level(item) } }
                }
                if media.savedToPhotos.contains(item.id) {
                    Label("Copied to your photo library", systemImage: "checkmark")
                } else {
                    Button("Copy to the photo library") { attempt { try await media.saveToPhotos(item) } }
                }
                ShareLink("Share", item: item.url)
                Button("Delete", role: .destructive) {
                    player?.pause()
                    media.delete(item)
                    dismiss()
                }
            } footer: { if !item.isLevel { Text("The level copy is cropped a little and stands next to the original in the library.") } }
        }
        .navigationTitle(item.name).navigationBarTitleDisplayMode(.inline)
        .onAppear { if item.isFilm, player == nil { player = AVPlayer(url: item.url) } }
        .onDisappear { player?.pause() }
        .task { if !item.isFilm { picture = UIImage(contentsOfFile: item.url.path) } }
    }

    private func attempt(_ work: @escaping () async throws -> Void) {
        Task { do { try await work() } catch { model.message = error.localizedDescription } }
    }
}
