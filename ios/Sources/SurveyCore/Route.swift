import Foundation

public struct Footprint: Decodable, Sendable {
    public let spacing, triggerDistance, gsdCmPerPx: Double
    public let sensorWidthMm, sensorHeightMm, focalLengthMm, imageWidthPx, imageHeightPx: Double
}

public struct Preview: Decodable, Sendable {
    public let issue: String?
    public let camera: Footprint
    public let coverage, transit, clearance: [[Point]]
    public let distance, duration, area: Double
    public let shots: Int
    public let percent, missed: Double?
    public let batteries: [Double]
}

public struct Alternative: Decodable, Identifiable, Sendable {
    public let objective: String
    public var id: String { objective }
    public let angle, distance, seconds, coverage: Double
    public let turns: Int
}

public struct Reply: Decodable, Sendable {
    public let error: String?
    public let preview: Preview?
    public let camera: Footprint?
    public let polygon: [Point]?
    public let angle: Double?
    public let entry: Int?
    public let alternatives: [Alternative]?
    public let binary, text, suffix: String?
    public var file: Data? {
        if let text { return Data(text.utf8) }
        if let binary { return Data(base64Encoded: binary) }
        return nil
    }
}
