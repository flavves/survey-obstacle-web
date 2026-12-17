#include "survey_obstacle_planner/export.hpp"

#include <iomanip>
#include <sstream>
#include <string>

#include "survey_obstacle_planner/geo.hpp"

namespace survey_obstacle_planner {

namespace {

std::string xml_escape(const std::string& input) {
    std::string out;
    out.reserve(input.size());
    for (const char ch : input) {
        switch (ch) {
            case '&':
                out += "&amp;";
                break;
            case '<':
                out += "&lt;";
                break;
            case '>':
                out += "&gt;";
                break;
            case '"':
                out += "&quot;";
                break;
            case '\'':
                out += "&apos;";
                break;
            default:
                out.push_back(ch);
                break;
        }
    }
    return out;
}

std::string json_escape(const std::string& input) {
    std::string out;
    out.reserve(input.size() + 2);
    out.push_back('"');
    for (const char ch : input) {
        switch (ch) {
            case '"':
                out += "\\\"";
                break;
            case '\\':
                out += "\\\\";
                break;
            case '\b':
                out += "\\b";
                break;
            case '\f':
                out += "\\f";
                break;
            case '\n':
                out += "\\n";
                break;
            case '\r':
                out += "\\r";
                break;
            case '\t':
                out += "\\t";
                break;
            default:
                out.push_back(ch);
                break;
        }
    }
    out.push_back('"');
    return out;
}

std::string fmt_double(double v, int precision) {
    std::ostringstream os;
    os << std::fixed << std::setprecision(precision) << v;
    return os.str();
}

std::string fmt_kml_coord(const GeoPoint& c, double alt) {
    return fmt_double(c.lon, 7) + "," + fmt_double(c.lat, 7) + "," + fmt_double(alt, 2);
}

std::string fmt_kml_ring(const std::vector<GeoPoint>& ring, double alt) {
    if (ring.empty()) {
        return "";
    }
    std::ostringstream os;
    for (size_t i = 0; i < ring.size(); ++i) {
        if (i > 0) {
            os << ' ';
        }
        os << fmt_kml_coord(ring[i], alt);
    }
    if (ring.front().lat != ring.back().lat || ring.front().lon != ring.back().lon) {
        os << ' ' << fmt_kml_coord(ring.front(), alt);
    }
    return os.str();
}

std::string fmt_geojson_ring(const std::vector<GeoPoint>& ring) {
    std::ostringstream os;
    os << '[';
    for (size_t i = 0; i < ring.size(); ++i) {
        if (i > 0) {
            os << ',';
        }
        os << '[' << fmt_double(ring[i].lon, 7) << ',' << fmt_double(ring[i].lat, 7) << ']';
    }
    if (!ring.empty() && (ring.front().lat != ring.back().lat || ring.front().lon != ring.back().lon)) {
        os << ",[" << fmt_double(ring.front().lon, 7) << ',' << fmt_double(ring.front().lat, 7) << ']';
    }
    os << ']';
    return os.str();
}

}  // namespace

std::string export_kml(const PlanResult& result, const MissionInput& mission) {
    const SurveyOptions& opts = mission.options;
    const std::string doc_name = mission.name.empty() ? "Survey Route" : mission.name;
    const double alt = opts.altitude;
    const double total_dist = result.stats.has_value() ? result.stats->total_distance : 0.0;

    std::ostringstream os;
    os << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
       << "<kml xmlns=\"http://www.opengis.net/kml/2.2\">\n"
       << "  <Document>\n"
       << "    <name>" << xml_escape(doc_name) << "</name>\n"
       << "    <description>Angle: " << fmt_double(opts.grid_angle, 1) << " deg | Spacing: "
       << fmt_double(opts.spacing, 1) << " m | Clearance: " << fmt_double(opts.clearance, 1)
       << " m | Altitude: " << fmt_double(alt, 1) << " m | Total: " << fmt_double(total_dist, 1)
       << " m</description>\n"
       << "    <Style id=\"surveyAreaStyle\">\n"
       << "      <LineStyle><color>ffeb9b25</color><width>2.5</width></LineStyle>\n"
       << "      <PolyStyle><color>28eb9b25</color></PolyStyle>\n"
       << "    </Style>\n"
       << "    <Style id=\"obstacleStyle\">\n"
       << "      <LineStyle><color>ff4444ef</color><width>2.5</width></LineStyle>\n"
       << "      <PolyStyle><color>554444ef</color></PolyStyle>\n"
       << "    </Style>\n"
       << "    <Style id=\"flightPathStyle\">\n"
       << "      <LineStyle><color>ff24d4ff</color><width>3.5</width></LineStyle>\n"
       << "    </Style>\n";

    // Full flight path
    if (result.waypoints.size() >= 2) {
        os << "    <Placemark>\n"
           << "      <name>Flight Path</name>\n"
           << "      <styleUrl>#flightPathStyle</styleUrl>\n"
           << "      <LineString>\n"
           << "        <tessellate>1</tessellate>\n"
           << "        <altitudeMode>relativeToGround</altitudeMode>\n"
           << "        <coordinates>";
        bool first = true;
        auto emit_coord = [&](const GeoPoint& c) {
            if (!first) {
                os << ' ';
            }
            first = false;
            os << fmt_kml_coord(c, alt);
        };
        if (opts.home_position.has_value() && opts.route_approach &&
            !(*opts.home_position == result.waypoints.front().coord)) {
            emit_coord(*opts.home_position);
        }
        for (const auto& wp : result.waypoints) {
            emit_coord(wp.coord);
        }
        if (opts.home_position.has_value() && opts.route_return &&
            !(*opts.home_position == result.waypoints.back().coord)) {
            emit_coord(*opts.home_position);
        }
        os << "</coordinates>\n"
           << "      </LineString>\n"
           << "    </Placemark>\n";
    }

    // Survey polygon
    if (mission.survey_polygon.size() >= 3) {
        os << "    <Placemark>\n"
           << "      <name>Survey Area</name>\n"
           << "      <styleUrl>#surveyAreaStyle</styleUrl>\n"
           << "      <Polygon>\n"
           << "        <tessellate>1</tessellate>\n"
           << "        <outerBoundaryIs><LinearRing><coordinates>"
           << fmt_kml_ring(mission.survey_polygon, 0.0)
           << "</coordinates></LinearRing></outerBoundaryIs>\n"
           << "      </Polygon>\n"
           << "    </Placemark>\n";
    }

    // Obstacles
    for (size_t i = 0; i < mission.obstacles.size(); ++i) {
        const auto& obs = mission.obstacles[i];
        if (obstacle_is_inclusion(obs)) {
            continue;
        }
        std::vector<GeoPoint> ring;
        if (const auto* p = std::get_if<PolygonObstacle>(&obs)) {
            ring = p->vertices;
        } else if (const auto* c = std::get_if<CircleObstacle>(&obs)) {
            ring = circle_to_geo_ring(c->center, c->radius, 36);
        }
        if (ring.size() < 3) {
            continue;
        }
        const std::string& raw_name = obstacle_name(obs);
        const std::string name = raw_name.empty() ? ("Obstacle #" + std::to_string(i + 1)) : raw_name;
        os << "    <Placemark>\n"
           << "      <name>" << xml_escape(name) << "</name>\n"
           << "      <styleUrl>#obstacleStyle</styleUrl>\n"
           << "      <Polygon>\n"
           << "        <tessellate>1</tessellate>\n"
           << "        <outerBoundaryIs><LinearRing><coordinates>"
           << fmt_kml_ring(ring, 0.0)
           << "</coordinates></LinearRing></outerBoundaryIs>\n"
           << "      </Polygon>\n"
           << "    </Placemark>\n";
    }

    // Waypoints folder
    os << "    <Folder>\n"
       << "      <name>Waypoints</name>\n";
    for (const auto& wp : result.waypoints) {
        os << "      <Placemark>\n"
           << "        <name>WP " << wp.seq << "</name>\n"
           << "        <description>" << coord_type_to_string(wp.coord_type) << "</description>\n"
           << "        <Point>\n"
           << "          <altitudeMode>relativeToGround</altitudeMode>\n"
           << "          <coordinates>" << fmt_kml_coord(wp.coord, wp.altitude) << "</coordinates>\n"
           << "        </Point>\n"
           << "      </Placemark>\n";
    }
    os << "    </Folder>\n"
       << "  </Document>\n"
       << "</kml>\n";
    return os.str();
}

std::string export_geojson(const PlanResult& result, const MissionInput& mission) {
    const SurveyOptions& opts = mission.options;
    std::ostringstream os;
    os << "{\n  \"type\": \"FeatureCollection\",\n  \"features\": [\n";

    bool first_feat = true;
    auto sep = [&]() {
        if (!first_feat) {
            os << ",\n";
        }
        first_feat = false;
    };

    if (mission.survey_polygon.size() >= 3) {
        sep();
        os << "    {\"type\":\"Feature\",\"properties\":{\"role\":\"surveyArea\"},"
           << "\"geometry\":{\"type\":\"Polygon\",\"coordinates\":["
           << fmt_geojson_ring(mission.survey_polygon) << "]}}";
    }

    for (size_t i = 0; i < mission.obstacles.size(); ++i) {
        const auto& obs = mission.obstacles[i];
        const std::string& raw_name = obstacle_name(obs);
        const std::string name = raw_name.empty() ? ("Obstacle #" + std::to_string(i + 1)) : raw_name;
        if (const auto* p = std::get_if<PolygonObstacle>(&obs)) {
            if (p->vertices.size() >= 3) {
                sep();
                os << "    {\"type\":\"Feature\",\"properties\":{\"role\":\"obstacle\",\"type\":\"polygon\",\"name\":"
                   << json_escape(name) << ",\"inclusion\":" << (p->inclusion ? "true" : "false")
                   << "},\"geometry\":{\"type\":\"Polygon\",\"coordinates\":["
                   << fmt_geojson_ring(p->vertices) << "]}}";
            }
        } else if (const auto* c = std::get_if<CircleObstacle>(&obs)) {
            sep();
            os << "    {\"type\":\"Feature\",\"properties\":{\"role\":\"obstacle\",\"type\":\"circle\",\"name\":"
               << json_escape(name) << ",\"radius\":" << fmt_double(c->radius, 3)
               << ",\"inclusion\":" << (c->inclusion ? "true" : "false")
               << "},\"geometry\":{\"type\":\"Point\",\"coordinates\":["
               << fmt_double(c->center.lon, 7) << ',' << fmt_double(c->center.lat, 7) << "]}}";
        }
    }

    if (result.waypoints.size() >= 2) {
        sep();
        os << "    {\"type\":\"Feature\",\"properties\":{\"role\":\"flightPath\",\"totalDistance\":"
           << fmt_double(result.stats.has_value() ? result.stats->total_distance : 0.0, 2)
           << ",\"coverageDistance\":"
           << fmt_double(result.stats.has_value() ? result.stats->coverage_distance : 0.0, 2)
           << "},\"geometry\":{\"type\":\"LineString\",\"coordinates\":[";
        for (size_t i = 0; i < result.waypoints.size(); ++i) {
            if (i > 0) {
                os << ',';
            }
            const auto& wp = result.waypoints[i];
            os << '[' << fmt_double(wp.coord.lon, 7) << ',' << fmt_double(wp.coord.lat, 7)
               << ',' << fmt_double(wp.altitude, 2) << ']';
        }
        os << "]}}";
    }

    for (const auto& wp : result.waypoints) {
        sep();
        os << "    {\"type\":\"Feature\",\"properties\":{\"role\":\"waypoint\",\"seq\":" << wp.seq
           << ",\"coordType\":" << json_escape(coord_type_to_string(wp.coord_type))
           << ",\"transectIndex\":" << wp.transect_index
           << ",\"altitude\":" << fmt_double(wp.altitude, 2)
           << "},\"geometry\":{\"type\":\"Point\",\"coordinates\":["
           << fmt_double(wp.coord.lon, 7) << ',' << fmt_double(wp.coord.lat, 7)
           << ',' << fmt_double(wp.altitude, 2) << "]}}";
    }

    if (opts.home_position.has_value()) {
        sep();
        os << "    {\"type\":\"Feature\",\"properties\":{\"role\":\"home\"},"
           << "\"geometry\":{\"type\":\"Point\",\"coordinates\":["
           << fmt_double(opts.home_position->lon, 7) << ',' << fmt_double(opts.home_position->lat, 7) << "]}}";
    }

    os << "\n  ]\n}\n";
    return os.str();
}

std::string export_qgc_plan(const PlanResult& result, const MissionInput& mission) {
    const SurveyOptions& opts = mission.options;
    const GeoPoint home =
        opts.home_position.value_or(!result.waypoints.empty()
                                        ? result.waypoints.front().coord
                                        : (!mission.survey_polygon.empty() ? mission.survey_polygon.front()
                                                                           : GeoPoint{}));
    const double alt = opts.altitude;
    const double speed = std::max(0.5, opts.speed);
    const double trigger_dist = std::max(0.0, opts.trigger_distance);

    std::ostringstream os;
    os << "{\n"
       << "  \"fileType\": \"Plan\",\n"
       << "  \"groundStation\": \"SurveyObstaclePlannerCpp\",\n"
       << "  \"version\": 1,\n"
       << "  \"geoFence\": {\n"
       << "    \"version\": 2,\n"
       << "    \"polygons\": [";

    bool first_poly = true;
    for (const auto& obs : mission.obstacles) {
        if (const auto* p = std::get_if<PolygonObstacle>(&obs)) {
            if (p->vertices.size() < 3) {
                continue;
            }
            if (!first_poly) {
                os << ',';
            }
            first_poly = false;
            os << "\n      {\"inclusion\": " << (p->inclusion ? "true" : "false") << ", \"version\": 1, \"polygon\": [";
            for (size_t i = 0; i < p->vertices.size(); ++i) {
                if (i > 0) {
                    os << ',';
                }
                os << '[' << fmt_double(p->vertices[i].lat, 7) << ',' << fmt_double(p->vertices[i].lon, 7) << ']';
            }
            os << "]}";
        }
    }
    os << "\n    ],\n"
       << "    \"circles\": [";
    bool first_circ = true;
    for (const auto& obs : mission.obstacles) {
        if (const auto* c = std::get_if<CircleObstacle>(&obs)) {
            if (c->radius <= 0.0) {
                continue;
            }
            if (!first_circ) {
                os << ',';
            }
            first_circ = false;
            os << "\n      {\"inclusion\": " << (c->inclusion ? "true" : "false")
               << ", \"version\": 1, \"circle\": {\"center\": [" << fmt_double(c->center.lat, 7) << ','
               << fmt_double(c->center.lon, 7) << "], \"radius\": " << fmt_double(c->radius, 3) << "}}";
        }
    }
    os << "\n    ]\n"
       << "  },\n"
       << "  \"mission\": {\n"
       << "    \"cruiseSpeed\": " << fmt_double(speed, 2) << ",\n"
       << "    \"firmwareType\": 12,\n"
       << "    \"globalPlanAltitudeMode\": 1,\n"
       << "    \"hoverSpeed\": " << fmt_double(speed, 2) << ",\n"
       << "    \"plannedHomePosition\": [" << fmt_double(home.lat, 7) << ", " << fmt_double(home.lon, 7) << ", "
       << fmt_double(home.alt.value_or(0.0), 2) << "],\n"
       << "    \"vehicleType\": 2,\n"
       << "    \"version\": 2,\n"
       << "    \"items\": [";

    int do_jump_id = 1;
    bool first_item = true;
    auto emit_simple = [&](int command, int frame, double p1, double p2, double p3, double p4,
                           double p5, double p6, double p7) {
        if (!first_item) {
            os << ',';
        }
        first_item = false;
        os << "\n      {\"autoContinue\":true,\"command\":" << command << ",\"doJumpId\":" << do_jump_id++
           << ",\"frame\":" << frame << ",\"params\":[" << fmt_double(p1, 2) << ',' << fmt_double(p2, 2) << ','
           << fmt_double(p3, 2) << ',' << fmt_double(p4, 2) << ',' << fmt_double(p5, 7) << ',' << fmt_double(p6, 7)
           << ',' << fmt_double(p7, 2) << "],\"type\":\"SimpleItem\"}";
    };

    for (const auto& wp : result.waypoints) {
        const double hold = (opts.hover_and_capture &&
                             (wp.coord_type == CoordType::SurveyEntry || wp.coord_type == CoordType::SurveyExit ||
                              wp.coord_type == CoordType::InteriorHoverTrigger))
                                ? 1.0
                                : 0.0;
        emit_simple(16, 3, hold, 0.0, 0.0, 0.0, wp.coord.lat, wp.coord.lon, wp.altitude);
        if (!opts.hover_and_capture && trigger_dist > 0.0) {
            if (wp.coord_type == CoordType::SurveyEntry) {
                emit_simple(206, 2, trigger_dist, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0);
            } else if (wp.coord_type == CoordType::SurveyExit) {
                emit_simple(206, 2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
            }
        }
    }

    if (opts.route_return) {
        emit_simple(20, 2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    }

    os << "\n    ]\n"
       << "  },\n"
       << "  \"rallyPoints\": {\"points\": [], \"version\": 2}\n"
       << "}\n";
    (void)alt;
    return os.str();
}

std::string export_waypoints(const PlanResult& result, const MissionInput& mission) {
    const SurveyOptions& opts = mission.options;
    const GeoPoint home =
        opts.home_position.value_or(!result.waypoints.empty()
                                        ? result.waypoints.front().coord
                                        : (!mission.survey_polygon.empty() ? mission.survey_polygon.front()
                                                                           : GeoPoint{}));
    const double trigger_dist = std::max(0.0, opts.trigger_distance);

    std::ostringstream os;
    os << "QGC WPL 110\n";
    int seq = 0;
    auto emit_row = [&](int current, int frame, int cmd, double p1, double p2, double p3, double p4,
                        double lat, double lon, double alt) {
        os << seq++ << '\t' << current << '\t' << frame << '\t' << cmd << '\t'
           << fmt_double(p1, 2) << '\t' << fmt_double(p2, 2) << '\t'
           << fmt_double(p3, 2) << '\t' << fmt_double(p4, 2) << '\t'
           << fmt_double(lat, 7) << '\t' << fmt_double(lon, 7) << '\t'
           << fmt_double(alt, 2) << "\t1\n";
    };

    emit_row(1, 0, 16, 0.0, 0.0, 0.0, 0.0, home.lat, home.lon, home.alt.value_or(0.0));
    for (const auto& wp : result.waypoints) {
        const double hold = (opts.hover_and_capture &&
                             (wp.coord_type == CoordType::SurveyEntry || wp.coord_type == CoordType::SurveyExit ||
                              wp.coord_type == CoordType::InteriorHoverTrigger))
                                ? 1.0
                                : 0.0;
        emit_row(0, 3, 16, hold, 0.0, 0.0, 0.0, wp.coord.lat, wp.coord.lon, wp.altitude);
        if (!opts.hover_and_capture && trigger_dist > 0.0) {
            if (wp.coord_type == CoordType::SurveyEntry) {
                emit_row(0, 2, 206, trigger_dist, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0);
            } else if (wp.coord_type == CoordType::SurveyExit) {
                emit_row(0, 2, 206, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
            }
        }
    }
    if (opts.route_return) {
        emit_row(0, 2, 20, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    }
    return os.str();
}

}  // namespace survey_obstacle_planner
