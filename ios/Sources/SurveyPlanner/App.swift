#if os(iOS)
import SwiftUI
import MapKit
import JavaScriptCore
import SurveyCore

@main
struct SurveyPlannerApp: App {
    var body: some Scene {
        WindowGroup { PlannerView().preferredColorScheme(.dark) }
    }
}
#endif
