import Foundation

/// Where the app keeps its files. Everything in "Documents" also shows in the iPhone's Files app.
enum Folders {
    static let documents = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask).first ?? FileManager.default.temporaryDirectory
    static let media = documents.appendingPathComponent("Clips and photos"), logs = documents.appendingPathComponent("Flight logs")
    static let plans = documents.appendingPathComponent("Plans")

    static var freeBytes: Int64 {
        let v = try? documents.resourceValues(forKeys: [.volumeAvailableCapacityForImportantUsageKey])
        return v?.volumeAvailableCapacityForImportantUsage ?? 0
    }

    static func files(_ folder: URL, _ kinds: Set<String>) -> [URL] {
        let all = (try? FileManager.default.contentsOfDirectory(at: folder, includingPropertiesForKeys: [.fileSizeKey, .creationDateKey])) ?? []
        return all.filter { kinds.contains($0.pathExtension.lowercased()) }.sorted { $0.lastPathComponent > $1.lastPathComponent }
    }

    static func size(_ file: URL) -> Int { (try? file.resourceValues(forKeys: [.fileSizeKey]))?.fileSize ?? 0 }

    /// Logs of app starts without a flight say nothing; and only the newest hundred stay.
    static func tidyLogs() {
        let logs = files(Folders.logs, ["jsonl"])
        for (i, f) in logs.enumerated() where size(f) < 2000 || i >= 100 { try? FileManager.default.removeItem(at: f) }
    }

    static func name(_ kind: String, _ ending: String, in folder: URL) -> URL {
        let format = DateFormatter()
        format.locale = Locale(identifier: "en_US_POSIX")
        format.dateFormat = "yyyy-MM-dd HH-mm-ss"
        let base = "\(kind) \(format.string(from: Date()))"
        try? FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
        var url = folder.appendingPathComponent("\(base).\(ending)"), n = 1
        while FileManager.default.fileExists(atPath: url.path) {
            n += 1
            url = folder.appendingPathComponent("\(base) (\(n)).\(ending)")
        }
        return url
    }
}
