#if os(iOS)
import Foundation
import JavaScriptCore
import SurveyCore

struct Request: Encodable {
    let action: String
    let mission: Mission
    var line: [Point] = []
    var width: Double = 50
}

struct PlannerError: LocalizedError {
    let errorDescription: String?
    init(_ message: String) { errorDescription = message }
}

// Keep the JS virtual machine isolated from SwiftUI and serialize calls.
actor Engine {
    private var context: JSContext?

    private func scriptURL(named name: String, in directory: String?) throws -> URL {
        if let url = Bundle.module.url(forResource: name, withExtension: "js", subdirectory: directory) {
            return url
        }
        let rel = directory.map { "\($0)/\(name).js" } ?? "\(name).js"
        for base in [Bundle.module.resourceURL, Bundle.module.bundleURL].compactMap({ $0 }) {
            for candidate in [base.appendingPathComponent(rel), base.appendingPathComponent("Resources/\(rel)")] {
                if FileManager.default.fileExists(atPath: candidate.path) {
                    return candidate
                }
            }
        }
        throw PlannerError("Motor dosyası bulunamadı: \(rel)")
    }

    private func load() throws -> JSContext {
        if let context { return context }
        guard let js = JSContext() else { throw MissionError.engine }
        js.evaluateScript("var self=globalThis; var navigator={userAgent:'iPhone',appName:'Netscape'};")
        for (name, dir) in [("clipper", "Engine"), ("bundle", "Engine"), ("planner", "Engine"), ("Bridge", nil)] as [(String, String?)] {
            let url = try scriptURL(named: name, in: dir)
            js.evaluateScript(try String(contentsOf: url, encoding: .utf8), withSourceURL: url)
            if let error = js.exception { throw PlannerError(error.toString()) }
        }
        context = js
        return js
    }

    func run(_ request: Request) throws -> Reply {
        try Task.checkCancellation()
        _ = try request.mission.checked()
        let js = try load()
        let json = String(decoding: try JSONEncoder().encode(request), as: UTF8.self)
        js.exception = nil
        let response = js.objectForKeyedSubscript("runMission")?.call(withArguments: [json])
        if let error = js.exception { throw PlannerError(error.toString()) }
        guard let string = response?.toString() else { throw MissionError.engine }
        let reply = try JSONDecoder().decode(Reply.self, from: Data(string.utf8))
        if let error = reply.error { throw PlannerError(error) }
        return reply
    }
}
#endif
