# Survey Obstacle REST API

[Try live requests](https://survey-obstacle-api.flavves.workers.dev/docs) · [Download OpenAPI](https://survey-obstacle-api.flavves.workers.dev/openapi.json) · [Try locally in your browser](https://planner.batuhanokmen.com/api-docs/)

The public API accepts HTTPS requests without an account. The REST service processes submitted coordinates on Cloudflare. The handler does not store request bodies or log mission data. Use the browser SDK to keep coordinates on your device.

## Inputs and outputs

Send a JSON mission, a GeoJSON Polygon, MultiPolygon or FeatureCollection, or KML. Set the media type to `application/json`, `application/geo+json` or `application/vnd.google-earth.kml+xml`. For file uploads, send `multipart/form-data` with one `file` and optional scalar fields. Use a standard JSON mission for the full set of options.

```sh
curl --fail-with-body https://survey-obstacle-api.flavves.workers.dev/v1/plan \
  -H 'Content-Type: application/json' \
  -d '{"surveyPolygon":[[39.92,32.85],[39.921,32.85],[39.921,32.852],[39.92,32.852]],"obstacles":[{"type":"circle","center":[39.9205,32.851],"radius":12}],"spacing":20,"altitude":50,"format":"geojson"}' \
  -o survey.geojson
```

- JSON mission coordinates use `[lat, lon]` or `{"lat":39.92,"lon":32.85}`. GeoJSON and KML put longitude first. Heights in source geometry are ignored. Specify a flight altitude in metres.
- Use circle obstacles with `center` and `radius`, or polygon obstacles with `vertices`. All supplied obstacles are exclusions.
- In KML the first unmarked polygon defines the survey. Later unmarked polygons and all inner rings are exclusions. The importer recognizes the planner’s survey, obstacle and preview roles.
- GeoJSON outer rings define survey areas unless `properties.role` is `obstacle`. Inner rings are exclusions. The planner's waypoint and flight path features are ignored on reimport.
- Survey settings may appear once at the top level or in `options`. Defaults are 30 m altitude, 20 m spacing, 2 m clearance, 15 m trigger distance, 5 m/s speed and 0° grid angle. Set `optimize` or `autoOptimize` to true to search angles.
- Choose `format` in the request. Default JSON contains metrics, warnings and a GeoJSON FeatureCollection in `route`. Other values return a file directly. Use `geojson`, `kml`, `plan` or `kmz`. Set `droneProfile` for DJI exports (default `mavic3e`). Verify the mission, aircraft profile and local conditions before flight.

| Method and path | Result |
| --- | --- |
| POST /v1/plan | Route with statistics or a mission file |
| POST /v1/optimize | Route with automatic angle and entry search |
| POST /v1/convert | Replanned geometry in a new format, default GeoJSON. Existing waypoint commands are not preserved. |
| POST /v1/coverage | Camera coverage with a row-major array of cell counts. Use `camera` and `resolution` (32–360). |
| POST /v1/validate | Checks the newly planned route and returns errors and warnings |
| POST /v1/battery | Mission parts for `maxFlightTimeSec` and `reservePercent`. Supply `homePosition` for home legs. |
| POST /v1/corridor | Survey polygon from a JSON centerline of `points` and `widthM` |
| GET /v1/cameras | Camera presets keyed by ID |
| GET /v1/health | Service status and API version |

## Limits and errors

The Worker limits POST requests to approximately 30 per IP per minute per Cloudflare location. A 429 response includes Retry-After. The request body is limited to 512 KiB and 256 vertices including obstacles (each circle counts as eight vertices), 32 obstacles and eight additional areas. Very dense routes and large extents can be rejected. Complex optimizations may also exceed Cloudflare compute limits. Use the local planner for larger jobs.

Application errors return JSON with `code` and `message`. HTTP 400 indicates bad input, 413 excessive size, 415 unsupported media and 422 invalid or infeasible missions. Check the HTTP status before saving downloaded data.

## Browser SDK

Load [sdk.js](https://planner.batuhanokmen.com/sdk.js) as a classic script. The SDK resolves dependencies relative to its own URL. `SurveyPlanner.plan(input)` returns a promise for JSON, a KML string or a KMZ Blob according to the requested format. `await SurveyPlanner.ready` exposes the native planner. To run any REST operation locally use the same request options as fetch.

```js
const body = new FormData();
body.set('file', document.querySelector('input[type=file]').files[0]);
body.set('format', 'kmz');
const response = await SurveyPlanner.request('/v1/convert', { method: 'POST', body });
if (!response.ok) throw new Error((await response.json()).message);
const kmz = await response.blob();
```

## Development and release

Run these commands from `api/` with Node 22.19+ or Node 24.

```sh
npm ci
npm test
npm run check
npm run dev
```

Visit http://localhost:8787/docs for the local Worker. Run `npm run serve` from the repository root and open http://localhost:8080/api-docs/ for the in-browser version. Both share the same request handlers, examples and planner. The GitHub workflow tests the Worker bundle. GitHub Pages publishes the SDK from main. Deploy Worker changes separately from `api/` using `npx wrangler login` and `npm run deploy` in the target Cloudflare account.
