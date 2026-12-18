#if os(iOS)
import SwiftUI
import SurveyCore

enum Tool: String, CaseIterable {
    case field = "Alan", parcel = "Ek alan", corridor = "Koridor", fence = "Engel", circle = "Daire", home = "Kalkış"
    var symbol: String {
        switch self {
        case .field: "pentagon"
        case .parcel: "square.on.square"
        case .corridor: "point.topleft.down.to.point.bottomright.curvepath"
        case .fence: "exclamationmark.triangle"
        case .circle: "circle"
        case .home: "house"
        }
    }
    var minimum: Int { self == .home ? 1 : (self == .circle || self == .corridor ? 2 : 3) }
    var hint: String {
        switch self {
        case .home: "Kalkış noktasına dokunun."
        case .circle: "Önce merkeze, sonra çembere dokunun."
        case .corridor: "Merkez hattını çizin. Mevcut alanların yerini alır."
        case .field: "Yeni sınırı çizin. Mevcut alanların yerini alır."
        case .parcel: "Mevcut alanlardan ayrı bir parsel çizin."
        case .fence: "Engelin köşelerine dokunun."
        }
    }
}

struct SharedFile: Identifiable {
    let id = UUID()
    let url: URL
}

@MainActor
final class Session: ObservableObject {
    @Published private(set) var history: History
    var mission: Mission { history.current }
    @Published var preview: SurveyCore.Preview?
    @Published private(set) var previewID = UUID()
    @Published var alternatives: [Alternative] = []
    @Published var tool: Tool?
    @Published var points: [Point] = []
    @Published var width = 50.0
    @Published var busy = false
    @Published var warning: String?
    @Published var alert: String?
    @Published var shared: SharedFile?
    @Published var fit = UUID()
    @Published var locate = 0
    @Published var satellite = true
    let engine = Engine()
    private var task: Task<Void, Never>?
    private let autosave = URL.applicationSupportDirectory.appendingPathComponent("draft.survey.json")

    init() {
        do {
            let file = autosave
            if FileManager.default.fileExists(atPath: file.path) {
                history = History(try Mission.open(Data(contentsOf: file)))
            } else { history = History(.demo) }
        } catch {
            history = History(.demo)
            alert = "Son kayıt okunamadı. Örnek açıldı."
        }
        refresh()
    }

    func set(_ next: Mission, focus: Bool = false) {
        do {
            history.replace(try next.checked())
            if focus { fit = UUID() }
            persist()
        } catch { alert = error.localizedDescription }
    }

    func undo() { history.undo(); persist() }
    func redo() { history.redo(); persist() }

    private func persist() {
        cancelDrawing()
        alternatives = []
        do {
            try FileManager.default.createDirectory(at: autosave.deletingLastPathComponent(), withIntermediateDirectories: true)
            try mission.projectData().write(to: autosave, options: .atomic)
        } catch { alert = "Otomatik kayıt başarısız. " + error.localizedDescription }
        refresh()
    }

    func perform(_ action: String, complete: @escaping (Reply) throws -> Void) {
        task?.cancel()
        busy = true
        let request = Request(action: action, mission: mission, line: points, width: width)
        task = Task {
            do {
                let result = try await engine.run(request)
                guard !Task.isCancelled else { return }
                busy = false
                try complete(result)
            } catch {
                guard !Task.isCancelled else { return }
                busy = false
                if action == "preview" { warning = error.localizedDescription }
                else { alert = error.localizedDescription }
            }
        }
    }

    func refresh() {
        task?.cancel()
        preview = nil
        previewID = UUID()
        warning = nil
        busy = false
        guard mission.surveyPolygon.count >= 3 else { return }
        perform("preview") { [weak self] reply in
            self?.preview = reply.preview
            self?.previewID = UUID()
            self?.warning = reply.preview?.issue
        }
    }

    func optimize() {
        perform("optimize") { [weak self] reply in
            guard let self, let angle = reply.angle else { throw MissionError.engine }
            apply(angle: angle, entry: reply.entry)
        }
    }

    func compare() {
        perform("compare") { [weak self] reply in
            guard let rows = reply.alternatives, !rows.isEmpty else { throw PlannerError("Uygun alternatif bulunamadı.") }
            self?.alternatives = rows
        }
    }

    func apply(angle: Double, entry: Int? = nil) {
        var next = mission
        next.options.gridAngle = angle
        next.options.optimizeOrder = true
        if let entry, next.options.startVertexIndex == nil { next.options.entryPoint = entry }
        set(next)
    }

    func start(_ mode: Tool) {
        tool = mode
        points = []
    }
    func cancelDrawing() { points = []; tool = nil }
    func tap(_ point: Point) {
        guard let tool, !busy else { return }
        if tool == .circle, points.count == 1 {
            let radius = points[0].distance(to: point)
            guard (1...1_000_000).contains(radius) else {
                alert = "Daire yarıçapı 1 m ile 1000 km arasında olmalıdır. Çember üzerinde başka bir noktaya dokunun."
                return
            }
        }
        points.append(point)
        if tool == .home || (tool == .circle && points.count == 2) { finish() }
    }

    func finish() {
        guard let tool, points.count >= tool.minimum else { return }
        var next = mission
        switch tool {
        case .field: next.replaceArea(points)
        case .parcel: next.options.additionalPolygons.append(points)
        case .home: next.homePosition = points[0]
        case .fence, .circle:
            let id = (next.obstacles.map(\.id).max() ?? 0) + 1
            next.obstacles.append(Obstacle(id: id, points: points, circle: tool == .circle))
        case .corridor:
            perform("corridor") { [weak self] reply in
                guard let polygon = reply.polygon, let angle = reply.angle else { throw MissionError.engine }
                next.replaceArea(polygon)
                next.options.gridAngle = angle
                self?.set(next, focus: true)
            }
            return
        }
        set(next)
    }

    func open(_ url: URL) {
        let scoped = url.startAccessingSecurityScopedResource()
        defer { if scoped { url.stopAccessingSecurityScopedResource() } }
        do {
            let handle = try FileHandle(forReadingFrom: url)
            defer { try? handle.close() }
            let data = try handle.read(upToCount: 4_194_305) ?? Data()
            let imported = try url.pathExtension.lowercased() == "kml" ?
                Mission.kml(data, name: url.deletingPathExtension().lastPathComponent) : Mission.open(data)
            set(imported, focus: true)
        } catch {
            alert = "Dosya açılamadı. " + error.localizedDescription
        }
    }

    func export(_ format: String) {
        if format == "project" {
            do { try share(mission.projectData(), suffix: "survey.json") }
            catch { alert = error.localizedDescription }
        } else {
            perform(format) { [weak self] reply in
                guard let data = reply.file, let suffix = reply.suffix else { throw MissionError.engine }
                try self?.share(data, suffix: suffix)
            }
        }
    }

    private func share(_ data: Data, suffix: String) throws {
        let name = mission.name.components(separatedBy: CharacterSet.alphanumerics.inverted)
            .filter { !$0.isEmpty }.joined(separator: "-")
        let base = name.isEmpty ? "survey" : String(name.prefix(45))
        let url = FileManager.default.temporaryDirectory.appendingPathComponent(base + "." + suffix)
        try data.write(to: url, options: .atomic)
        shared = SharedFile(url: url)
    }
}
#endif
