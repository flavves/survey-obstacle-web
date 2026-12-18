import { createRequire } from 'node:module';

const require = createRequire(import.meta.url);
const planner = require('./index.cjs');

export const {
  GEOMETRY_TOLERANCE,
  DEFAULT_OBSTACLE_CLEARANCE,
  ROUTING_TOLERANCE,
  CIRCLE_SIDES,
  MAX_TRANSECT_COUNT,
  CoordType,
  EntryLocation,
  CAMERA_PRESETS,
  DJI_DRONE_PROFILES,
  makeLocalProjection,
  geoDistance,
  geoAzimuth,
  geoAtDistanceAndAzimuth,
  Area2D,
  SurveyPathPlanner,
  planSurvey,
  findOptimalSurveyPlan,
  buildCorridor,
  compareSurveyPlans,
  analyzeCoverage,
  validateMission,
  computeCameraFootprint,
  splitMissionByBattery,
  buildSimulationTrack,
  sampleSimulationTrack,
  exportToKML,
  exportToQGCPlan,
  exportToGeoJSON,
  buildZipStore,
  exportToDJIKMZ,
  buildDjiWpmlDocuments,
  parseKMLPolygons,
  circleToGeoRing,
  coordTypeLabel,
  registerPlannerLocale,
} = planner;

export default planner;
