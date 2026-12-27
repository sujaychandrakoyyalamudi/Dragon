// swift-tools-version:5.9
// DragonKit: the logic of the Dragon iPhone app. This manifest sits at the repository root because the
// autonomy core (core/) is compiled into it; everything else is under ios/. See ios/README.md.
import PackageDescription

let sources = "ios/DragonKit/Sources/"

let package = Package(
    name: "DragonKit",
    platforms: [.iOS(.v17), .macOS(.v14)],
    products: [
        .library(name: "DragonKit", targets: ["DragonKit"]),
        .library(name: "DragonSim", targets: ["DragonSim"]),        // the simulated person for rehearsals
    ],
    targets: [
        .target(name: "CDragonCore", path: "core", sources: ["src"], publicHeadersPath: "include"),
        .target(name: "CDragonLink", path: sources + "CDragonLink"),
        .target(name: "DragonKit", dependencies: ["CDragonCore", "CDragonLink"], path: sources + "DragonKit"),
        .target(name: "DragonSim", dependencies: ["DragonKit"], path: sources + "DragonSim"),
        .executableTarget(name: "dragon-sitl", dependencies: ["DragonKit", "DragonSim"], path: sources + "dragon-sitl"),
        .testTarget(name: "DragonKitTests", dependencies: ["DragonKit", "DragonSim"], path: "ios/DragonKit/Tests/DragonKitTests"),
    ],
    swiftLanguageVersions: [.v5],
    cxxLanguageStandard: .cxx17
)
