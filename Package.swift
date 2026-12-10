// swift-tools-version: 6.0
import PackageDescription

let package = Package(
    name: "SenseBridge",
    platforms: [.macOS(.v14), .visionOS(.v2)],
    products: [.library(name: "SenseBridge", targets: ["SenseBridge"])],
    targets: [
        .target(name: "SenseBridge"),
        .testTarget(name: "SenseBridgeTests", dependencies: ["SenseBridge"])
    ]
)
