"""Run the bundled bridge with Linux JavaScriptCore, without a browser."""
import base64
import io
import json
import sys
import zipfile
from pathlib import Path

import gi

for _jsc_version in ("4.1", "4.0"):
    try:
        gi.require_version("JavaScriptCore", _jsc_version)
        break
    except ValueError:
        continue
from gi.repository import JavaScriptCore as JS  # noqa: E402

ctx = JS.Context.new()
root = Path("Sources/SurveyPlanner/Resources")
exchange = Path(sys.argv[1])


def evaluate(source):
    result = ctx.evaluate(source, -1)
    if ctx.get_exception():
        raise RuntimeError(ctx.get_exception().to_string())
    return result


evaluate("var self=globalThis; var navigator={userAgent:'iPhone',appName:'Netscape'};")
for path in ["Engine/clipper", "Engine/bundle", "Engine/planner", "Bridge"]:
    evaluate((root / (path + ".js")).read_text())

mission = json.loads((exchange / "demo.json").read_text())


def run(action, **args):
    source = json.dumps({"mission": mission, "action": action, **args})
    value = evaluate("runMission(" + json.dumps(source) + ")")
    reply = json.loads(value.to_string())
    assert "error" not in reply, reply
    return reply


preview = run("preview")
(exchange / "preview.json").write_text(json.dumps(preview))
p = preview["preview"]
assert not p.get("issue") and p["percent"] > 80
assert len(p["coverage"]) > 10
assert run("camera")["camera"]["spacing"] > 0
compare = run("compare")
assert len(compare["alternatives"]) == 5
(exchange / "compare.json").write_text(json.dumps(compare))
assert -180 <= run("optimize")["angle"] <= 180
assert len(run("corridor", line=mission["surveyPolygon"][:3], width=30)["polygon"]) >= 4
kml_reply = run("kml")
assert "<kml" in kml_reply["text"]
(exchange / "exported.kml").write_text(kml_reply["text"])
assert json.loads(run("geojson")["text"])["type"] == "FeatureCollection"
assert json.loads(run("plan")["text"])["fileType"] == "Plan"
mission["battery"]["enabled"] = True
mission["battery"]["maxMinutes"] = 4
parts = run("preview")["preview"]["batteries"]
assert len(parts) > 1 and max(parts) <= 192
for kind in ["plan", "geojson", "kml", "kmz"]:
    result = run(kind)
    with zipfile.ZipFile(io.BytesIO(base64.b64decode(result["binary"]))) as archive:
        assert archive.testzip() is None
        if kind == "kmz":
            assert archive.read("wpmz/waylines.wpml").count(b"multipleDistance") == len(p["coverage"])
        else:
            assert len(archive.namelist()) == len(parts)
mission["battery"]["maxMinutes"] = 2
assert run("preview")["preview"]["issue"]
mission["battery"]["enabled"] = False
mission["homePosition"] = None
assert not run("preview")["preview"].get("issue")
print(f"JavaScriptCore OK, {len(p['coverage'])} segments, {len(parts)} batteries, four formats")
