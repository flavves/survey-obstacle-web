import Foundation
import SurveyCore
import XCTest

final class MissionTests: XCTestCase {
    func testWebProjectRoundTrip() throws {
        var mission = Mission.demo
        mission.homePosition = nil
        let data = try mission.projectData()
        let object = try XCTUnwrap(JSONSerialization.jsonObject(with: data) as? [String: Any])
        XCTAssertTrue(object["homePosition"] is NSNull)
        XCTAssertTrue((object["options"] as? [String: Any])?["startVertexIndex"] is NSNull)
        XCTAssertEqual(try Mission.open(data), mission)
    }

    func testLegacyWebProjectWithoutOptionalKeys() throws {
        let data = try Mission.demo.projectData()
        var obj = try XCTUnwrap(JSONSerialization.jsonObject(with: data) as? [String: Any])
        var opts = try XCTUnwrap(obj["options"] as? [String: Any])
        opts.removeValue(forKey: "additionalPolygons")
        opts.removeValue(forKey: "clipToBoundary")
        obj["options"] = opts
        var obs = try XCTUnwrap(obj["obstacles"] as? [[String: Any]])
        for i in obs.indices { obs[i].removeValue(forKey: "inclusion") }
        obj["obstacles"] = obs
        let legacyData = try JSONSerialization.data(withJSONObject: obj)
        let decoded = try Mission.open(legacyData)
        XCTAssertEqual(decoded.surveyPolygon, Mission.demo.surveyPolygon)
        XCTAssertEqual(decoded.obstacles.count, 2)
        XCTAssertTrue(decoded.options.additionalPolygons.isEmpty)
        XCTAssertFalse(decoded.options.clipToBoundary)
    }

    func testRejectUnsafeInput() {
        var mission = Mission.demo
        mission.options.spacing = 0
        XCTAssertThrowsError(try mission.checked())
        mission = .demo
        mission.surveyPolygon[0] = Point(91, 0)
        XCTAssertThrowsError(try mission.checked())
        mission = .demo
        mission.vertexOffsets = []
        XCTAssertThrowsError(try mission.checked())
        mission = .demo
        mission.camera.imageHeightPx = 0
        XCTAssertThrowsError(try mission.checked())
        mission = .demo
        mission.obstacles = [Obstacle(id: 1, points: [Point(38, 32), Point(38, 32)], circle: true)]
        XCTAssertThrowsError(try mission.checked())
        XCTAssertThrowsError(try Mission.open(Data(count: 4_194_305)))
    }

    func testNewAreaResetsOffsetsAndExtraParcels() {
        var m = Mission.demo
        m.options.additionalPolygons = [m.surveyPolygon]
        m.options.startVertexIndex = 2
        m.replaceArea([Point(39,32), Point(39.001,32), Point(39,32.001)])
        XCTAssertNil(m.options.startVertexIndex)
        XCTAssertTrue(m.options.additionalPolygons.isEmpty)
        XCTAssertEqual(m.vertexOffsets, [0,0,0])
    }

    func testUndoBranch() {
        var history = History(.demo)
        history.replace(Mission())
        history.undo()
        XCTAssertEqual(history.current, .demo)
        history.redo()
        XCTAssertTrue(history.current.surveyPolygon.isEmpty)
        history.undo()
        var copy = Mission.demo
        copy.name = "İkinci"
        history.replace(copy)
        XCTAssertTrue(history.future.isEmpty)
    }

    func testKMLHolesAndMultiParcel() throws {
        let kml = """
        <k:kml xmlns:k="http://www.opengis.net/kml/2.2">
          <k:Placemark><k:Polygon>
            <k:outerBoundaryIs><k:LinearRing><k:coordinates>32,39 32.1,39 32,39.1 32,39</k:coordinates></k:LinearRing></k:outerBoundaryIs>
            <k:innerBoundaryIs><k:LinearRing><k:coordinates>32.01,39.01 32.02,39.01 32.01,39.02</k:coordinates></k:LinearRing></k:innerBoundaryIs>
          </k:Polygon></k:Placemark>
          <k:Placemark><k:ExtendedData><k:Data name="surveyPlannerRole"><k:value>survey</k:value></k:Data></k:ExtendedData>
            <k:Polygon><k:outerBoundaryIs><k:LinearRing><k:coordinates>33,40 33.1,40 33,40.1</k:coordinates></k:LinearRing></k:outerBoundaryIs></k:Polygon>
          </k:Placemark>
        </k:kml>
        """
        let m = try Mission.kml(Data(kml.utf8), name: "Parsel")
        XCTAssertEqual(m.surveyPolygon.count, 3)
        XCTAssertEqual(m.surveyPolygon[0], Point(39,32))
        XCTAssertNil(m.homePosition)
        XCTAssertEqual(m.obstacles.count, 1)
        XCTAssertEqual(m.options.additionalPolygons.count, 1)
        XCTAssertThrowsError(try Mission.kml(Data("<kml/>".utf8), name: ""))
    }

    func testCircleRadius() {
        let circle = Obstacle(id: 1, points: [Point(38,32),Point(38.001,32)], circle: true)
        XCTAssertEqual(circle.radius ?? 0, 111.195, accuracy: 0.01)
    }

    func testEngineExchange() throws {
        let data = try Mission.demo.projectData()
        XCTAssertEqual(try Mission.open(data), .demo)
        guard let directory = ProcessInfo.processInfo.environment["SURVEY_TEST_EXCHANGE"] else { return }
        let url = URL(fileURLWithPath: directory)
        try data.write(to: url.appendingPathComponent("demo.json"))
        let response = url.appendingPathComponent("preview.json")
        if FileManager.default.fileExists(atPath: response.path) {
            let decoded = try JSONDecoder().decode(Reply.self, from: Data(contentsOf: response))
            let preview = try XCTUnwrap(decoded.preview)
            XCTAssertNil(preview.issue)
            XCTAssertGreaterThan(preview.coverage.count, 10)
            XCTAssertGreaterThan(preview.distance, 1000)
            XCTAssertGreaterThan(preview.shots, 0)
        }
        let compareFile = url.appendingPathComponent("compare.json")
        if FileManager.default.fileExists(atPath: compareFile.path) {
            let decoded = try JSONDecoder().decode(Reply.self, from: Data(contentsOf: compareFile))
            let alts = try XCTUnwrap(decoded.alternatives)
            XCTAssertEqual(alts.count, 5)
            XCTAssertTrue(alts.allSatisfy { $0.distance > 0 && $0.seconds > 0 && $0.coverage > 0 })
        }
        let kmlFile = url.appendingPathComponent("exported.kml")
        if FileManager.default.fileExists(atPath: kmlFile.path) {
            let imported = try Mission.kml(Data(contentsOf: kmlFile), name: "Exported")
            XCTAssertEqual(imported.surveyPolygon.count, Mission.demo.surveyPolygon.count)
            XCTAssertEqual(imported.obstacles.count, Mission.demo.obstacles.count)
            XCTAssertTrue(imported.options.additionalPolygons.isEmpty)
        }
    }
}
