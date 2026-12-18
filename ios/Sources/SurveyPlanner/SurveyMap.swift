#if os(iOS)
import MapKit
import SwiftUI
import SurveyCore

private extension Point {
    var coordinate: CLLocationCoordinate2D { CLLocationCoordinate2D(latitude: lat, longitude: lon) }
}

struct SurveyMap: UIViewRepresentable {
    @ObservedObject var session: Session

    func makeCoordinator() -> Coordinator { Coordinator(session) }

    func makeUIView(context: Context) -> MKMapView {
        let map = MKMapView()
        let controller = context.coordinator
        controller.map = map
        map.delegate = controller
        map.showsScale = true
        map.isPitchEnabled = false
        map.isRotateEnabled = false
        map.showsCompass = false
        let tap = UITapGestureRecognizer(target: controller, action: #selector(Coordinator.tap(_:)))
        tap.cancelsTouchesInView = false
        map.addGestureRecognizer(tap)
        return map
    }

    func updateUIView(_ map: MKMapView, context: Context) {
        let c = context.coordinator
        let type: MKMapType = session.satellite ? .hybrid : .standard
        if map.mapType != type { map.mapType = type }
        if c.locate != session.locate {
            c.locate = session.locate
            c.requestLocation()
        }
        let m = session.mission
        if c.fit != session.fit {
            c.fit = session.fit
            let pts = m.surveyPolygon + m.options.additionalPolygons.flatMap { $0 } + [m.homePosition].compactMap { $0 }
            if pts.count == 1 {
                let region = MKCoordinateRegion(center: pts[0].coordinate, latitudinalMeters: 400, longitudinalMeters: 400)
                DispatchQueue.main.async { [weak map] in
                    map?.setRegion(region, animated: false)
                }
            } else {
                let bounds = pts.reduce(MKMapRect.null) { box, pt in
                    let p = MKMapPoint(pt.coordinate)
                    return box.union(MKMapRect(x: p.x, y: p.y, width: 2, height: 2))
                }
                if !bounds.isNull {
                    c.applyFit(bounds, to: map, retries: 5)
                }
            }
        }
        guard c.lastMission != m || c.lastPreviewID != session.previewID ||
              c.lastTool != session.tool || c.lastPoints != session.points else { return }
        c.lastMission = m
        c.lastPreviewID = session.previewID
        c.lastTool = session.tool
        c.lastPoints = session.points
        map.removeOverlays(map.overlays)
        map.removeAnnotations(map.annotations.filter { !($0 is MKUserLocation) })
        func add(_ shape: MKShape & MKOverlay, _ type: String) {
            shape.title = type
            map.addOverlay(shape)
        }
        func polygon(_ ring: [Point], _ type: String) {
            if ring.count >= 3 { add(MKPolygon(coordinates: ring.map(\.coordinate), count: ring.count), type) }
        }
        func paths(_ lines: [[Point]], _ type: String) {
            let pieces = lines.filter { $0.count >= 2 }.map { MKPolyline(coordinates: $0.map(\.coordinate), count: $0.count) }
            if !pieces.isEmpty { add(MKMultiPolyline(pieces), type) }
        }
        for ring in [m.surveyPolygon] + m.options.additionalPolygons { polygon(ring, "area") }
        if let result = session.preview {
            if m.options.showClearance { for ring in result.clearance { polygon(ring, "clearance") } }
            paths(result.transit, "transit")
            paths(result.coverage, "survey")
        }
        for obs in m.obstacles {
            if let vertices = obs.vertices { polygon(vertices, "obstacle") }
            else if let center = obs.center, let radius = obs.radius {
                add(MKCircle(center: center.coordinate, radius: radius), "obstacle")
            }
        }
        if let home = m.homePosition {
            let pin = MKPointAnnotation()
            pin.coordinate = home.coordinate
            pin.title = "Kalkış"
            map.addAnnotation(pin)
        }
        if session.tool == .field || session.tool == .parcel || session.tool == .fence {
            polygon(session.points, session.tool == .fence ? "obstacle" : "area")
        }
        paths([session.points], "draft")
        for (index, point) in session.points.enumerated() {
            let pin = MKPointAnnotation()
            pin.coordinate = point.coordinate
            pin.title = String(index + 1)
            map.addAnnotation(pin)
        }
    }

    @MainActor final class Coordinator: NSObject, MKMapViewDelegate, @preconcurrency CLLocationManagerDelegate {
        let session: Session
        weak var map: MKMapView?
        var fit: UUID?
        var locate = 0
        var lastMission: Mission?
        var lastPreviewID: UUID?
        var lastTool: Tool?
        var lastPoints: [Point] = []
        let gps = CLLocationManager()
        var locating = false

        init(_ model: Session) { session = model; super.init(); gps.delegate = self }

        func applyFit(_ target: MKMapRect, to map: MKMapView?, retries: Int) {
            let pad = UIEdgeInsets(top: 55, left: 40, bottom: 55, right: 65)
            DispatchQueue.main.async { [weak self, weak map] in
                guard let map else { return }
                if (map.bounds.width < 10 || map.bounds.height < 10) && retries > 0 {
                    DispatchQueue.main.asyncAfter(deadline: .now() + 0.08) { [weak self, weak map] in
                        self?.applyFit(target, to: map, retries: retries - 1)
                    }
                    return
                }
                map.setVisibleMapRect(target, edgePadding: pad, animated: false)
            }
        }

        @objc func tap(_ gesture: UITapGestureRecognizer) {
            guard let map, session.tool != nil else { return }
            let c = map.convert(gesture.location(in: map), toCoordinateFrom: map)
            session.tap(Point(c.latitude, c.longitude))
        }

        func requestLocation() {
            locating = true
            switch gps.authorizationStatus {
            case .notDetermined: gps.requestWhenInUseAuthorization()
            case .authorizedAlways, .authorizedWhenInUse:
                map?.showsUserLocation = true
                gps.requestLocation()
            default:
                locating = false
                DispatchQueue.main.async { self.session.alert = "Konum erişimi kapalı. Ayarlar’dan izin verebilirsiniz." }
            }
        }
        func locationManagerDidChangeAuthorization(_ manager: CLLocationManager) {
            if locating { requestLocation() }
        }
        func locationManager(_ manager: CLLocationManager, didUpdateLocations locations: [CLLocation]) {
            locating = false
            if let last = locations.last {
                map?.setRegion(MKCoordinateRegion(center: last.coordinate, latitudinalMeters: 550, longitudinalMeters: 550), animated: true)
            }
        }
        func locationManager(_ manager: CLLocationManager, didFailWithError error: Error) {
            locating = false
            session.alert = "Konum alınamadı. " + error.localizedDescription
        }

        func mapView(_ mapView: MKMapView, viewFor annotation: MKAnnotation) -> MKAnnotationView? {
            guard let marker = annotation as? MKPointAnnotation else { return nil }
            let view = MKMarkerAnnotationView(annotation: marker, reuseIdentifier: nil)
            view.markerTintColor = marker.title == "Kalkış" ? .systemGreen : .systemBlue
            view.glyphText = marker.title == "Kalkış" ? "H" : marker.title
            view.titleVisibility = .hidden
            return view
        }

        func mapView(_ mapView: MKMapView, rendererFor overlay: MKOverlay) -> MKOverlayRenderer {
            let key = (overlay as? MKShape)?.title
            if let paths = overlay as? MKMultiPolyline {
                let style = MKMultiPolylineRenderer(multiPolyline: paths)
                style.strokeColor = key == "transit" ? .cyan : key == "survey" ? .systemYellow : .white
                style.lineWidth = key == "survey" ? 3.6 : 2.5
                if key != "survey" { style.lineDashPattern = [6,4] }
                return style
            }
            let style: MKOverlayPathRenderer
            if let circle = overlay as? MKCircle { style = MKCircleRenderer(circle: circle) }
            else if let polygon = overlay as? MKPolygon { style = MKPolygonRenderer(polygon: polygon) }
            else { return MKOverlayRenderer(overlay: overlay) }
            let color: UIColor = key == "area" ? .systemBlue : key == "clearance" ? .systemOrange : .systemRed
            style.strokeColor = color
            style.fillColor = color.withAlphaComponent(key == "obstacle" ? 0.38 : 0.12)
            style.lineWidth = 2.5
            if key == "clearance" { style.lineDashPattern = [5,4] }
            return style
        }
    }
}
#endif
