// swift-tools-version: 6.0
import PackageDescription

let package = Package(
    name: "SurveyPlanner",
    platforms: [.iOS(.v17), .macOS(.v14)],
    products: [.library(name: "SurveyPlanner", targets: ["SurveyPlanner"])],
    targets: [
        .target(name: "SurveyCore"),
        .target(name: "SurveyPlanner", dependencies: ["SurveyCore"],
                resources: [.copy("Resources/Engine"), .copy("Resources/Bridge.js")],
                swiftSettings: [.swiftLanguageMode(.v5)],
                linkerSettings: ["SwiftUI", "UIKit", "MapKit", "CoreLocation", "JavaScriptCore"].map {
                    .linkedFramework($0, .when(platforms: [.iOS]))
                }),
        .testTarget(name: "SurveyCoreTests", dependencies: ["SurveyCore"])
    ]
)
