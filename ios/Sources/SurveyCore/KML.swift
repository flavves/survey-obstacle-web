import Foundation
#if canImport(FoundationXML)
import FoundationXML
#endif

// Honor explicit area roles from exported KML. Untagged polygons after the
// first and all interior rings remain exclusions.
private final class KMLReader: NSObject, XMLParserDelegate {
    var areas: [[Point]] = [], exclusions: [[Point]] = []
    var polygon = false, inner = false, coordinates = false, roleData = false
    var role = "", text = ""
    var invalid = false

    func parser(_ parser: XMLParser, didStartElement name: String, namespaceURI: String?,
                qualifiedName: String?, attributes: [String: String]) {
        switch name {
        case "Placemark": role = ""
        case "Data": roleData = attributes["name"] == "surveyPlannerRole"
        case "Polygon": polygon = true
        case "innerBoundaryIs": inner = true
        case "coordinates" where polygon: coordinates = true
        default: break
        }
        text = ""
    }

    func parser(_ parser: XMLParser, foundCharacters string: String) {
        if coordinates || roleData { text += string }
    }

    func parser(_ parser: XMLParser, didEndElement name: String, namespaceURI: String?, qualifiedName: String?) {
        switch name {
        case "value" where roleData: role = text.trimmingCharacters(in: .whitespacesAndNewlines)
        case "Data": roleData = false
        case "Polygon": polygon = false
        case "innerBoundaryIs": inner = false
        case "coordinates" where coordinates:
            coordinates = false
            if role == "preview" { return }
            var points: [Point] = []
            for item in text.split(whereSeparator: \.isWhitespace) {
                let values = item.split(separator: ",", omittingEmptySubsequences: false)
                guard values.count >= 2, let lon = Double(values[0]), let lat = Double(values[1]) else {
                    invalid = true; return
                }
                points.append(Point(lat, lon))
            }
            if let first = points.first, let last = points.last, points.count > 1,
               abs(first.lat - last.lat) < 1e-9 && abs(first.lon - last.lon) < 1e-9 {
                points.removeLast()
            }
            guard points.count >= 3 else { invalid = true; return }
            if inner || role == "obstacle" || (!areas.isEmpty && role != "survey") {
                exclusions.append(points)
            } else { areas.append(points) }
        default: break
        }
    }
}

extension Mission {
    public static func kml(_ data: Data, name: String) throws -> Mission {
        guard data.count <= 4_194_304 else { throw MissionError.oversized }
        let reader = KMLReader()
        let parser = XMLParser(data: data)
        parser.shouldProcessNamespaces = true
        parser.shouldResolveExternalEntities = false
        parser.delegate = reader
        guard parser.parse(), !reader.invalid, let first = reader.areas.first else { throw MissionError.invalidKML }
        var result = Mission()
        result.name = String(name.prefix(80))
        result.replaceArea(first)
        result.options.additionalPolygons = Array(reader.areas.dropFirst())
        result.obstacles = reader.exclusions.enumerated().map { Obstacle(id: $0.offset+1, points: $0.element) }
        return try result.checked()
    }
}
