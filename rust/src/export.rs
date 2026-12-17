//! Zero-dependency mission exporters: KML 2.2, GeoJSON, QGroundControl `.plan`, MAVLink WPL 110.

use std::fmt::Write;

use crate::geo::circle_to_geo_ring;
use crate::types::{CoordType, GeoPoint, MissionInput, Obstacle, PlanResult};

fn xml_escape(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    for ch in input.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            _ => out.push(ch),
        }
    }
    out
}

fn json_escape(input: &str) -> String {
    let mut out = String::with_capacity(input.len() + 2);
    out.push('"');
    for ch in input.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\x08' => out.push_str("\\b"),
            '\x0c' => out.push_str("\\f"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            _ => out.push(ch),
        }
    }
    out.push('"');
    out
}

fn fmt_kml_coord(c: GeoPoint, alt: f64) -> String {
    format!("{:.7},{:.7},{:.2}", c.lon, c.lat, alt)
}

fn fmt_kml_ring(ring: &[GeoPoint], alt: f64) -> String {
    if ring.is_empty() {
        return String::new();
    }
    let mut out = String::new();
    for (i, &pt) in ring.iter().enumerate() {
        if i > 0 {
            out.push(' ');
        }
        let _ = write!(out, "{:.7},{:.7},{:.2}", pt.lon, pt.lat, alt);
    }
    let first = ring[0];
    let last = *ring.last().unwrap();
    if first.lat != last.lat || first.lon != last.lon {
        let _ = write!(out, " {:.7},{:.7},{:.2}", first.lon, first.lat, alt);
    }
    out
}

fn fmt_geojson_ring(ring: &[GeoPoint]) -> String {
    let mut out = String::from("[");
    for (i, &pt) in ring.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        let _ = write!(out, "[{:.7},{:.7}]", pt.lon, pt.lat);
    }
    if let (Some(&first), Some(&last)) = (ring.first(), ring.last()) {
        if first.lat != last.lat || first.lon != last.lon {
            let _ = write!(out, ",[{:.7},{:.7}]", first.lon, first.lat);
        }
    }
    out.push(']');
    out
}

pub fn export_kml(result: &PlanResult, mission: &MissionInput) -> String {
    let opts = &mission.options;
    let doc_name = if mission.name.is_empty() {
        "Survey Route"
    } else {
        &mission.name
    };
    let alt = opts.altitude;
    let total_dist = result.stats.as_ref().map_or(0.0, |s| s.total_distance);

    let mut os = String::new();
    let _ = writeln!(os, "<?xml version=\"1.0\" encoding=\"UTF-8\"?>");
    let _ = writeln!(os, "<kml xmlns=\"http://www.opengis.net/kml/2.2\">");
    let _ = writeln!(os, "  <Document>");
    let _ = writeln!(os, "    <name>{}</name>", xml_escape(doc_name));
    let _ = writeln!(
        os,
        "    <description>Angle: {:.1} deg | Spacing: {:.1} m | Clearance: {:.1} m | Altitude: {:.1} m | Total: {:.1} m</description>",
        opts.grid_angle, opts.spacing, opts.clearance, alt, total_dist
    );
    let _ = write!(
        os,
        "    <Style id=\"surveyAreaStyle\">\n      <LineStyle><color>ffeb9b25</color><width>2.5</width></LineStyle>\n      <PolyStyle><color>28eb9b25</color></PolyStyle>\n    </Style>\n    <Style id=\"obstacleStyle\">\n      <LineStyle><color>ff4444ef</color><width>2.5</width></LineStyle>\n      <PolyStyle><color>554444ef</color></PolyStyle>\n    </Style>\n    <Style id=\"flightPathStyle\">\n      <LineStyle><color>ff24d4ff</color><width>3.5</width></LineStyle>\n    </Style>\n"
    );

    if result.waypoints.len() >= 2 {
        let mut coords = Vec::new();
        if let Some(home) = opts.home_position {
            if opts.route_approach && home != result.waypoints[0].coord {
                coords.push(fmt_kml_coord(home, alt));
            }
        }
        for wp in &result.waypoints {
            coords.push(fmt_kml_coord(wp.coord, alt));
        }
        if let Some(home) = opts.home_position {
            if opts.route_return && home != result.waypoints.last().unwrap().coord {
                coords.push(fmt_kml_coord(home, alt));
            }
        }
        let _ = writeln!(
            os,
            "    <Placemark>\n      <name>Flight Path</name>\n      <styleUrl>#flightPathStyle</styleUrl>\n      <LineString>\n        <tessellate>1</tessellate>\n        <altitudeMode>relativeToGround</altitudeMode>\n        <coordinates>{}</coordinates>\n      </LineString>\n    </Placemark>",
            coords.join(" ")
        );
    }

    if mission.survey_polygon.len() >= 3 {
        let _ = writeln!(
            os,
            "    <Placemark>\n      <name>Survey Area</name>\n      <styleUrl>#surveyAreaStyle</styleUrl>\n      <Polygon>\n        <tessellate>1</tessellate>\n        <outerBoundaryIs><LinearRing><coordinates>{}</coordinates></LinearRing></outerBoundaryIs>\n      </Polygon>\n    </Placemark>",
            fmt_kml_ring(&mission.survey_polygon, 0.0)
        );
    }

    for (i, obs) in mission.obstacles.iter().enumerate() {
        if obs.is_inclusion() {
            continue;
        }
        let ring = match obs {
            Obstacle::Polygon(p) => p.vertices.clone(),
            Obstacle::Circle(c) => circle_to_geo_ring(c.center, c.radius, 36),
        };
        if ring.len() < 3 {
            continue;
        }
        let name = if obs.name().is_empty() {
            format!("Obstacle #{}", i + 1)
        } else {
            obs.name().to_string()
        };
        let _ = writeln!(
            os,
            "    <Placemark>\n      <name>{}</name>\n      <styleUrl>#obstacleStyle</styleUrl>\n      <Polygon>\n        <tessellate>1</tessellate>\n        <outerBoundaryIs><LinearRing><coordinates>{}</coordinates></LinearRing></outerBoundaryIs>\n      </Polygon>\n    </Placemark>",
            xml_escape(&name),
            fmt_kml_ring(&ring, 0.0)
        );
    }

    let _ = writeln!(os, "    <Folder>\n      <name>Waypoints</name>");
    for wp in &result.waypoints {
        let _ = writeln!(
            os,
            "      <Placemark>\n        <name>WP {}</name>\n        <description>{}</description>\n        <Point>\n          <altitudeMode>relativeToGround</altitudeMode>\n          <coordinates>{}</coordinates>\n        </Point>\n      </Placemark>",
            wp.seq,
            wp.coord_type.as_str(),
            fmt_kml_coord(wp.coord, wp.altitude)
        );
    }
    let _ = writeln!(os, "    </Folder>\n  </Document>\n</kml>");
    os
}

pub fn export_geojson(result: &PlanResult, mission: &MissionInput) -> String {
    let mut feats = Vec::new();
    if mission.survey_polygon.len() >= 3 {
        feats.push(format!(
            "    {{\"type\":\"Feature\",\"properties\":{{\"role\":\"surveyArea\"}},\"geometry\":{{\"type\":\"Polygon\",\"coordinates\":[{}]}}}}",
            fmt_geojson_ring(&mission.survey_polygon)
        ));
    }

    for (i, obs) in mission.obstacles.iter().enumerate() {
        let name = if obs.name().is_empty() {
            format!("Obstacle #{}", i + 1)
        } else {
            obs.name().to_string()
        };
        match obs {
            Obstacle::Polygon(p) if p.vertices.len() >= 3 => {
                feats.push(format!(
                    "    {{\"type\":\"Feature\",\"properties\":{{\"role\":\"obstacle\",\"type\":\"polygon\",\"name\":{},\"inclusion\":{}}},\"geometry\":{{\"type\":\"Polygon\",\"coordinates\":[{}]}}}}",
                    json_escape(&name),
                    p.inclusion,
                    fmt_geojson_ring(&p.vertices)
                ));
            }
            Obstacle::Circle(c) => {
                feats.push(format!(
                    "    {{\"type\":\"Feature\",\"properties\":{{\"role\":\"obstacle\",\"type\":\"circle\",\"name\":{},\"radius\":{:.3},\"inclusion\":{}}},\"geometry\":{{\"type\":\"Point\",\"coordinates\":[{:.7},{:.7}]}}}}",
                    json_escape(&name),
                    c.radius,
                    c.inclusion,
                    c.center.lon,
                    c.center.lat
                ));
            }
            _ => {}
        }
    }

    if result.waypoints.len() >= 2 {
        let coords: Vec<String> = result
            .waypoints
            .iter()
            .map(|wp| format!("[{:.7},{:.7},{:.2}]", wp.coord.lon, wp.coord.lat, wp.altitude))
            .collect();
        let total = result.stats.as_ref().map_or(0.0, |s| s.total_distance);
        let cov = result.stats.as_ref().map_or(0.0, |s| s.coverage_distance);
        feats.push(format!(
            "    {{\"type\":\"Feature\",\"properties\":{{\"role\":\"flightPath\",\"totalDistance\":{:.2},\"coverageDistance\":{:.2}}},\"geometry\":{{\"type\":\"LineString\",\"coordinates\":[{}]}}}}",
            total,
            cov,
            coords.join(",")
        ));
    }

    for wp in &result.waypoints {
        feats.push(format!(
            "    {{\"type\":\"Feature\",\"properties\":{{\"role\":\"waypoint\",\"seq\":{},\"coordType\":{},\"transectIndex\":{},\"altitude\":{:.2}}},\"geometry\":{{\"type\":\"Point\",\"coordinates\":[{:.7},{:.7},{:.2}]}}}}",
            wp.seq,
            json_escape(wp.coord_type.as_str()),
            wp.transect_index,
            wp.altitude,
            wp.coord.lon,
            wp.coord.lat,
            wp.altitude
        ));
    }

    if let Some(home) = mission.options.home_position {
        feats.push(format!(
            "    {{\"type\":\"Feature\",\"properties\":{{\"role\":\"home\"}},\"geometry\":{{\"type\":\"Point\",\"coordinates\":[{:.7},{:.7}]}}}}",
            home.lon, home.lat
        ));
    }

    format!(
        "{{\n  \"type\": \"FeatureCollection\",\n  \"features\": [\n{}\n  ]\n}}\n",
        feats.join(",\n")
    )
}

pub fn export_qgc_plan(result: &PlanResult, mission: &MissionInput) -> String {
    let opts = &mission.options;
    let home = opts
        .home_position
        .or_else(|| result.waypoints.first().map(|w| w.coord))
        .or_else(|| mission.survey_polygon.first().copied())
        .unwrap_or_else(|| GeoPoint::new(0.0, 0.0));
    let speed = opts.speed.max(0.5);
    let trigger_dist = opts.trigger_distance.max(0.0);

    let mut poly_json = Vec::new();
    let mut circ_json = Vec::new();
    for obs in &mission.obstacles {
        match obs {
            Obstacle::Polygon(p) if p.vertices.len() >= 3 => {
                let coords: Vec<String> = p
                    .vertices
                    .iter()
                    .map(|v| format!("[{:.7},{:.7}]", v.lat, v.lon))
                    .collect();
                poly_json.push(format!(
                    "      {{\"inclusion\": {}, \"version\": 1, \"polygon\": [{}]}}",
                    p.inclusion,
                    coords.join(",")
                ));
            }
            Obstacle::Circle(c) if c.radius > 0.0 => {
                circ_json.push(format!(
                    "      {{\"inclusion\": {}, \"version\": 1, \"circle\": {{\"center\": [{:.7},{:.7}], \"radius\": {:.3}}}}}",
                    c.inclusion, c.center.lat, c.center.lon, c.radius
                ));
            }
            _ => {}
        }
    }

    let mut items = Vec::new();
    let mut jump_id = 1usize;
    let mut push_item = |cmd: u16, frame: u8, p: [f64; 7]| {
        items.push(format!(
            "      {{\"autoContinue\":true,\"command\":{},\"doJumpId\":{},\"frame\":{},\"params\":[{:.2},{:.2},{:.2},{:.2},{:.7},{:.7},{:.2}],\"type\":\"SimpleItem\"}}",
            cmd, jump_id, frame, p[0], p[1], p[2], p[3], p[4], p[5], p[6]
        ));
        jump_id += 1;
    };

    for wp in &result.waypoints {
        let hold = if opts.hover_and_capture
            && matches!(
                wp.coord_type,
                CoordType::SurveyEntry | CoordType::SurveyExit | CoordType::InteriorHoverTrigger
            ) {
            1.0
        } else {
            0.0
        };
        push_item(
            16,
            3,
            [hold, 0.0, 0.0, 0.0, wp.coord.lat, wp.coord.lon, wp.altitude],
        );
        if !opts.hover_and_capture && trigger_dist > 0.0 {
            if wp.coord_type == CoordType::SurveyEntry {
                push_item(206, 2, [trigger_dist, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0]);
            } else if wp.coord_type == CoordType::SurveyExit {
                push_item(206, 2, [0.0; 7]);
            }
        }
    }
    if opts.route_return {
        push_item(20, 2, [0.0; 7]);
    }

    format!(
        "{{\n  \"fileType\": \"Plan\",\n  \"groundStation\": \"SurveyObstaclePlannerRust\",\n  \"version\": 1,\n  \"geoFence\": {{\n    \"version\": 2,\n    \"polygons\": [\n{}\n    ],\n    \"circles\": [\n{}\n    ]\n  }},\n  \"mission\": {{\n    \"cruiseSpeed\": {:.2},\n    \"firmwareType\": 12,\n    \"globalPlanAltitudeMode\": 1,\n    \"hoverSpeed\": {:.2},\n    \"plannedHomePosition\": [{:.7}, {:.7}, {:.2}],\n    \"vehicleType\": 2,\n    \"version\": 2,\n    \"items\": [\n{}\n    ]\n  }},\n  \"rallyPoints\": {{\"points\": [], \"version\": 2}}\n}}\n",
        poly_json.join(",\n"),
        circ_json.join(",\n"),
        speed,
        speed,
        home.lat,
        home.lon,
        home.alt.unwrap_or(0.0),
        items.join(",\n")
    )
}

pub fn export_waypoints(result: &PlanResult, mission: &MissionInput) -> String {
    let opts = &mission.options;
    let home = opts
        .home_position
        .or_else(|| result.waypoints.first().map(|w| w.coord))
        .or_else(|| mission.survey_polygon.first().copied())
        .unwrap_or_else(|| GeoPoint::new(0.0, 0.0));
    let trigger_dist = opts.trigger_distance.max(0.0);

    let mut out = String::from("QGC WPL 110\n");
    let mut seq = 0usize;
    let mut emit = |current: u8, frame: u8, cmd: u16, p: [f64; 7]| {
        let _ = writeln!(
            out,
            "{}\t{}\t{}\t{}\t{:.2}\t{:.2}\t{:.2}\t{:.2}\t{:.7}\t{:.7}\t{:.2}\t1",
            seq, current, frame, cmd, p[0], p[1], p[2], p[3], p[4], p[5], p[6]
        );
        seq += 1;
    };

    emit(
        1,
        0,
        16,
        [0.0, 0.0, 0.0, 0.0, home.lat, home.lon, home.alt.unwrap_or(0.0)],
    );
    for wp in &result.waypoints {
        let hold = if opts.hover_and_capture
            && matches!(
                wp.coord_type,
                CoordType::SurveyEntry | CoordType::SurveyExit | CoordType::InteriorHoverTrigger
            ) {
            1.0
        } else {
            0.0
        };
        emit(
            0,
            3,
            16,
            [hold, 0.0, 0.0, 0.0, wp.coord.lat, wp.coord.lon, wp.altitude],
        );
        if !opts.hover_and_capture && trigger_dist > 0.0 {
            if wp.coord_type == CoordType::SurveyEntry {
                emit(0, 2, 206, [trigger_dist, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0]);
            } else if wp.coord_type == CoordType::SurveyExit {
                emit(0, 2, 206, [0.0; 7]);
            }
        }
    }
    if opts.route_return {
        emit(0, 2, 20, [0.0; 7]);
    }
    out
}
