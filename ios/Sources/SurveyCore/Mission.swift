import Foundation

public struct Point: Codable, Equatable, Sendable {
    public let lat, lon: Double
    public init(_ lat: Double, _ lon: Double) { self.lat = lat; self.lon = lon }
    public var valid: Bool { (-90...90).contains(lat) && (-180...180).contains(lon) }
    public func distance(to other: Point) -> Double {
        let rad = Double.pi / 180
        let a = pow(sin((lat - other.lat) * rad / 2), 2)
        let b = cos(lat * rad) * cos(other.lat * rad) * pow(sin((lon - other.lon) * rad / 2), 2)
        return 12_742_014.4 * asin(sqrt(min(1, a + b)))
    }
}

public struct Obstacle: Codable, Identifiable, Equatable, Sendable {
    public var id: Int
    public var name: String
    public var type: String
    public var vertices: [Point]?
    public var center: Point?
    public var radius: Double?
    public var inclusion = false
    public init(id: Int, points: [Point], circle: Bool = false) {
        self.id = id
        name = "Engel \(id)"
        type = circle ? "circle" : "polygon"
        if circle, points.count >= 2 {
            center = points[0]
            radius = points[0].distance(to: points[1])
        } else { vertices = points }
    }

    public init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        id = try c.decode(Int.self, forKey: .id)
        name = try c.decode(String.self, forKey: .name)
        type = try c.decode(String.self, forKey: .type)
        vertices = try c.decodeIfPresent([Point].self, forKey: .vertices)
        center = try c.decodeIfPresent(Point.self, forKey: .center)
        radius = try c.decodeIfPresent(Double.self, forKey: .radius)
        inclusion = try c.decodeIfPresent(Bool.self, forKey: .inclusion) ?? false
    }
}

public struct Settings: Codable, Equatable, Sendable {
    public var gridAngle = 5.0, spacing = 18.0, clearance = 2.0, boundaryInset = 0.0
    public var startVertexIndex: Int?
    public var turnaroundDistance = 5.0, altitude = 30.0
    public var entryPoint = 0
    public var optimizeOrder = true, refly90Degrees = false, flyAlternateTransects = false
    public var routeApproach = true, routeReturn = true, hoverAndCapture = false
    public var triggerDistance = 15.0, speed = 6.0
    public var showClearance = true, showWaypoints = true
    public var additionalPolygons: [[Point]] = []
    public var clipToBoundary = false

    public init() {}

    public init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        gridAngle = try c.decode(Double.self, forKey: .gridAngle)
        spacing = try c.decode(Double.self, forKey: .spacing)
        clearance = try c.decode(Double.self, forKey: .clearance)
        boundaryInset = try c.decode(Double.self, forKey: .boundaryInset)
        startVertexIndex = try c.decodeIfPresent(Int.self, forKey: .startVertexIndex)
        turnaroundDistance = try c.decode(Double.self, forKey: .turnaroundDistance)
        altitude = try c.decode(Double.self, forKey: .altitude)
        entryPoint = try c.decode(Int.self, forKey: .entryPoint)
        optimizeOrder = try c.decode(Bool.self, forKey: .optimizeOrder)
        refly90Degrees = try c.decode(Bool.self, forKey: .refly90Degrees)
        flyAlternateTransects = try c.decode(Bool.self, forKey: .flyAlternateTransects)
        routeApproach = try c.decode(Bool.self, forKey: .routeApproach)
        routeReturn = try c.decode(Bool.self, forKey: .routeReturn)
        hoverAndCapture = try c.decode(Bool.self, forKey: .hoverAndCapture)
        triggerDistance = try c.decode(Double.self, forKey: .triggerDistance)
        speed = try c.decode(Double.self, forKey: .speed)
        showClearance = try c.decode(Bool.self, forKey: .showClearance)
        showWaypoints = try c.decode(Bool.self, forKey: .showWaypoints)
        additionalPolygons = try c.decodeIfPresent([[Point]].self, forKey: .additionalPolygons) ?? []
        clipToBoundary = try c.decodeIfPresent(Bool.self, forKey: .clipToBoundary) ?? false
    }
}

public struct Camera: Codable, Equatable, Sendable {
    public var preset = "mavic3e"
    public var frontOverlap = 80.0, sideOverlap = 70.0
    public var sensorWidthMm = 17.3, sensorHeightMm = 13.0, focalLengthMm = 12.29
    public var imageWidthPx = 5280.0, imageHeightPx = 3956.0
}

public struct Battery: Codable, Equatable, Sendable {
    public var enabled = false
    public var maxMinutes = 15.0, reservePercent = 20.0
}

public enum MissionError: LocalizedError, Sendable {
    case invalid, oversized, engine, invalidKML
    public var errorDescription: String? {
        switch self {
        case .invalid: "Proje verisi geçersiz. Koordinatları ve görev ayarlarını kontrol edin."
        case .oversized: "Dosya 4 MB sınırını aşıyor."
        case .engine: "Planlama motoru çalıştırılamadı."
        case .invalidKML: "KML içinde geçerli bir tarama alanı bulunamadı."
        }
    }
}

// Compatible with projects saved by the v0.8 web planner.
public struct Mission: Codable, Equatable, Sendable {
    public var schema = "survey-planner/1"
    public var name = "Yeni görev"
    public var surveyPolygon: [Point] = [], vertexOffsets: [Double] = []
    public var obstacles: [Obstacle] = []
    public var homePosition: Point?
    public var options = Settings()
    public var camera = Camera()
    public var battery = Battery()
    public var djiDrone = "mavic3e"
    public init() {}

    public static var demo: Mission {
        var mission = Mission()
        mission.name = "Örnek tarla"
        mission.replaceArea([Point(37.9512,32.5648), Point(37.9514,32.5675),
                             Point(37.9498,32.5677), Point(37.9496,32.5650), Point(37.9505,32.5646)])
        mission.obstacles = [
            Obstacle(id: 1, points: [Point(37.9508,32.5655),Point(37.95084,32.56614),
                                      Point(37.95044,32.5661),Point(37.9504,32.56546)]),
            Obstacle(id: 2, points: [Point(37.95034,32.56683), Point(37.95054,32.56683)], circle: true)
        ]
        mission.homePosition = Point(37.950975,32.56429)
        return mission
    }

    public mutating func replaceArea(_ points: [Point]) {
        surveyPolygon = points
        vertexOffsets = Array(repeating: 0, count: points.count)
        options.startVertexIndex = nil
        options.additionalPolygons = []
        options.boundaryInset = 0
        options.clipToBoundary = true
    }

    public func checked() throws -> Mission {
        func ring(_ points: [Point]) -> Bool { points.count >= 3 && points.allSatisfy(\.valid) }
        let o = options
        guard schema == "survey-planner/1", name.count <= 120,
              surveyPolygon.isEmpty || ring(surveyPolygon),
              vertexOffsets.count == surveyPolygon.count, vertexOffsets.allSatisfy({ (-50...80).contains($0) }),
              homePosition?.valid != false, o.additionalPolygons.allSatisfy(ring),
              o.startVertexIndex.map(surveyPolygon.indices.contains) != false,
              (-180...180).contains(o.gridAngle), (0...3).contains(o.entryPoint),
              (2...150).contains(o.spacing), (0...30).contains(o.clearance),
              (0...100).contains(o.boundaryInset), (0...50).contains(o.turnaroundDistance),
              (2...400).contains(o.altitude), (0.5...30).contains(o.speed), (1...200).contains(o.triggerDistance),
              (0...50).contains(battery.reservePercent), (2...120).contains(battery.maxMinutes),
              (0...95).contains(camera.frontOverlap), (0...95).contains(camera.sideOverlap),
              camera.sensorWidthMm.isFinite && camera.sensorWidthMm > 0,
              camera.sensorHeightMm.isFinite && camera.sensorHeightMm > 0,
              camera.focalLengthMm.isFinite && camera.focalLengthMm > 0,
              camera.imageWidthPx.isFinite && camera.imageWidthPx > 0,
              camera.imageHeightPx.isFinite && camera.imageHeightPx > 0,
              ["mavic3e","mavic3t","mavic3m","matrice30","m300_p1"].contains(djiDrone),
              ["mavic3e","matrice30","sony_rx1r2","sony_a6000","p4rtk","custom"].contains(camera.preset),
              Set(obstacles.map(\.id)).count == obstacles.count else { throw MissionError.invalid }
        for obs in obstacles {
            guard (1..<1_000_000_000).contains(obs.id), !obs.inclusion,
                  obs.name.rangeOfCharacter(from: CharacterSet(charactersIn: "<>")) == nil,
                  (obs.type == "polygon" && ring(obs.vertices ?? [])) ||
                  (obs.type == "circle" && obs.center?.valid == true && (0.01...1_000_000).contains(obs.radius ?? 0))
            else { throw MissionError.invalid }
        }
        return self
    }

    public func projectData() throws -> Data {
        let encoded = try JSONEncoder().encode(checked())
        guard var json = try JSONSerialization.jsonObject(with: encoded) as? [String: Any],
              var settings = json["options"] as? [String: Any] else { throw MissionError.invalid }
        // The web decoder distinguishes an explicit null from an absent required key.
        if options.startVertexIndex == nil { settings["startVertexIndex"] = NSNull() }
        if homePosition == nil { json["homePosition"] = NSNull() }
        json["options"] = settings
        return try JSONSerialization.data(withJSONObject: json, options: [.sortedKeys])
    }

    public static func open(_ data: Data) throws -> Mission {
        guard data.count <= 4_194_304 else { throw MissionError.oversized }
        return try JSONDecoder().decode(Self.self, from: data).checked()
    }
}

public struct History: Sendable {
    public private(set) var current: Mission
    public private(set) var past: [Mission] = []
    public private(set) var future: [Mission] = []
    public init(_ mission: Mission) { current = mission }
    public mutating func replace(_ mission: Mission) {
        guard mission != current else { return }
        past.append(current)
        if past.count > 50 { past.removeFirst() }
        current = mission
        future.removeAll()
    }
    public mutating func undo() {
        if let older = past.popLast() { future.append(current); current = older }
    }
    public mutating func redo() {
        if let newer = future.popLast() { past.append(current); current = newer }
    }
}
