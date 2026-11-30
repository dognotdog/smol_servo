// swift-tools-version: 6.2
// SmolMotion: motion profiles for 1 or 2 axes, executed in the simulator (libsmol_sim_api.dylib) or on boards (USB binary mode). notes/motion-control.md. Build: ./build_app.sh
import PackageDescription

let package = Package(
    name: "SmolMotion",
    platforms: [.macOS(.v26)],
    targets: [
        .target(
            name: "CMotion",
            path: "Sources/CMotion",
            linkerSettings: [.linkedFramework("IOKit"), .linkedFramework("CoreFoundation")]
        ),
        .executableTarget(
            name: "SmolMotion",
            dependencies: ["CMotion"],
            path: "Sources/SmolMotion",
            swiftSettings: [.swiftLanguageMode(.v5)]
        ),
    ]
)
