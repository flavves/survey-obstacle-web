export const GEOMETRY_TOLERANCE: number;
export const DEFAULT_OBSTACLE_CLEARANCE: number;
export const ROUTING_TOLERANCE: number;
export const CIRCLE_SIDES: number;
export const MAX_TRANSECT_COUNT: number;

export type CoordTypeValue =
  | 'interior'
  | 'interiorHoverTrigger'
  | 'surveyEntry'
  | 'surveyExit'
  | 'turnaround';

export const CoordType: {
  readonly Interior: 'interior';
  readonly InteriorHoverTrigger: 'interiorHoverTrigger';
  readonly SurveyEntry: 'surveyEntry';
  readonly SurveyExit: 'surveyExit';
  readonly Turnaround: 'turnaround';
};

export const EntryLocation: {
  readonly TopLeft: 0;
  readonly TopRight: 1;
  readonly BottomLeft: 2;
  readonly BottomRight: 3;
};

export type EntryLocationValue = 0 | 1 | 2 | 3;

export interface GeoPoint {
  lat: number;
  lon: number;
  alt?: number;
}

export interface Point2D {
  x: number;
  y: number;
}

export interface LocalProjection {
  toLocal(coord: GeoPoint): Point2D;
  toGeo(pt: Point2D): GeoPoint;
}

export interface PolygonObstacle {
  type: 'polygon';
  vertices: GeoPoint[];
  name?: string;
  inclusion?: boolean;
}

export interface CircleObstacle {
  type: 'circle';
  center: GeoPoint;
  radius: number;
  name?: string;
  inclusion?: boolean;
}

export type Obstacle = PolygonObstacle | CircleObstacle;

export interface SurveyOptions {
  additionalPolygons?: GeoPoint[][];
  clipToBoundary?: boolean;
  lang?: string;
  gridAngle?: number;
  spacing?: number;
  turnaroundDistance?: number;
  clearance?: number;
  boundaryInset?: number;
  vertexOffsets?: number[];
  startVertexIndex?: number | null;
  entryPoint?: EntryLocationValue;
  refly90Degrees?: boolean;
  flyAlternateTransects?: boolean;
  optimizeOrder?: boolean;
  /** Let the route around obstacles start and end at any survey line. Ignored while `startVertexIndex` is set. */
  freeEndpoints?: boolean;
  hoverAndCapture?: boolean;
  triggerDistance?: number;
  altitude?: number;
  speed?: number;
  homePosition?: GeoPoint | null;
  routeApproach?: boolean;
  routeReturn?: boolean;
}

export interface PlanSurveyInput {
  surveyPolygon: GeoPoint[];
  obstacles?: Obstacle[];
  options?: SurveyOptions;
}

export interface TransectPoint {
  coord: GeoPoint;
  coordType: CoordTypeValue;
}

export interface PlannedWaypoint {
  seq: number;
  coord: GeoPoint;
  coordType: CoordTypeValue;
  transectIndex: number;
  altitude: number;
}

export interface PlanStats {
  transectCount: number;
  waypointCount: number;
  totalDistance: number;
  coverageDistance: number;
  transitDistance: number;
  transitionDistance: number;
  rawSurveyAreaSqM: number;
  surveyAreaSqM: number;
  effectiveAreaSqM: number;
  cameraShots: number;
  hoverDelaySeconds: number;
  estimatedTimeSeconds: number;
  unoptimizedDistance: number | null;
  savedBy2Opt: number;
  savedBy2OptPercent: number;
}

export interface PlanResult {
  ok: boolean;
  error: string;
  errorCode?: string;
  obstacleAvoidanceActive: boolean;
  transects: TransectPoint[][];
  waypoints: PlannedWaypoint[];
  coverageSegments: [GeoPoint, GeoPoint][];
  transitSegments: [GeoPoint, GeoPoint][];
  approachPoints: GeoPoint[];
  departurePoints: GeoPoint[];
  expandedObstacleRingsGeo: GeoPoint[][];
  effectiveSurveyRingsGeo: GeoPoint[][];
  adjustedVerticesGeo: GeoPoint[];
  boundaryAdjusted: boolean;
  startVertexIndex: number | null;
  autoOptimized?: boolean;
  optimalAngle?: number | null;
  evaluatedCandidates?: number;
  stats: PlanStats | null;
}

export interface OptimalSurveyInput extends PlanSurveyInput {
  clearStartVertex?: boolean;
  optimizeEntry?: boolean;
  coarseStep?: number;
  fineRadius?: number;
  fineStep?: number;
  minCoverageRatio?: number;
}

export interface OptimalSurveyResult {
  ok: boolean;
  bestAngle: number;
  bestEntryPoint: EntryLocationValue;
  bestOptions: SurveyOptions;
  result: PlanResult;
  baselineDistance: number | null;
  improvementMeters: number;
  improvementPercent: number;
  evaluatedCount: number;
}

export interface CameraPreset {
  readonly id: string;
  readonly name: string;
  readonly sensorWidthMm: number;
  readonly sensorHeightMm: number;
  readonly focalLengthMm: number;
  readonly imageWidthPx: number;
  readonly imageHeightPx: number;
  readonly djiProfile: string;
}

export const CAMERA_PRESETS: Readonly<Record<string, CameraPreset>>;

export interface CameraFootprintInput {
  preset?: string | null;
  altitude?: number;
  sensorWidthMm?: number;
  sensorHeightMm?: number;
  focalLengthMm?: number;
  imageWidthPx?: number;
  imageHeightPx?: number;
  frontOverlap?: number;
  sideOverlap?: number;
  landscape?: boolean;
}

export interface CameraFootprint {
  preset: string;
  altitude: number;
  sensorWidthMm: number;
  sensorHeightMm: number;
  focalLengthMm: number;
  imageWidthPx: number;
  imageHeightPx: number;
  frontOverlap: number;
  sideOverlap: number;
  landscape: boolean;
  footprintWidthM: number;
  footprintHeightM: number;
  gsdCmPerPx: number;
  spacing: number;
  triggerDistance: number;
}

export function buildCorridor(points: GeoPoint[], widthM: number): {surveyPolygon: GeoPoint[]; options: SurveyOptions} | null;
export interface SurveyAlternative {
  objective: 'distance' | 'time' | 'turns' | 'coverage' | 'balanced' | 'energy';
  energyWh: number | null;
  angle: number;
  distance: number;
  seconds: number;
  turns: number;
  coverage: number;
}
export function compareSurveyPlans(input: PlanSurveyInput, camera?: CameraFootprintInput, turnSeconds?: number, power?: {cruise: number; turn: number}): SurveyAlternative[];

export interface CoverageAnalysis {
  rows: number;
  cols: number;
  /** Row-major hit count, north to south. -1 outside target. */
  hits: Int32Array;
  shots: {center: GeoPoint; corners: GeoPoint[]}[];
  cellSizeM: number;
  bounds: [GeoPoint, GeoPoint];
  coveragePercent: number;
  missedAreaSqM: number;
  singlePercent: number;
}
export function analyzeCoverage(result: PlanResult, options?: SurveyOptions, camera?: CameraFootprintInput, resolution?: number): CoverageAnalysis | null;
export function validateMission(input: ExportCommonInput): {ok: boolean; errors: string[]; warnings: string[]};

export interface DjiDroneProfile {
  readonly id: string;
  readonly name: string;
  readonly droneEnumValue: number;
  readonly droneSubEnumValue: number;
  readonly payloadEnumValue: number;
  readonly payloadPositionIndex: number;
}

export const DJI_DRONE_PROFILES: Readonly<Record<string, DjiDroneProfile>>;

export interface BatterySplitInput {
  result: PlanResult;
  surveyPolygon?: GeoPoint[];
  obstacles?: Obstacle[];
  options?: SurveyOptions;
  maxFlightTimeSec?: number;
  reservePercent?: number;
}

export interface BatteryMissionPart {
  index: number;
  color: string;
  homePosition: GeoPoint;
  result: PlanResult;
  transects: TransectPoint[][];
  waypoints: PlannedWaypoint[];
  coverageSegments: [GeoPoint, GeoPoint][];
  transitSegments: [GeoPoint, GeoPoint][];
  approachPoints: GeoPoint[];
  departurePoints: GeoPoint[];
  totalDistance: number;
  coverageDistance: number;
  estimatedTimeSeconds: number;
  waypointCount: number;
  transectCount: number;
  cameraShots: number;
}

export interface BatterySplitResult {
  ok: boolean;
  /** Set when a battery has no safe path to or from Home. */
  errorCode?: string;
  error?: string;
  batteryCount: number;
  maxFlightTimeSec: number;
  reservePercent: number;
  usableTimeSec: number;
  missions: BatteryMissionPart[];
}

export function buildZipStore(entries: {name: string; data: string | Uint8Array}[]): Uint8Array;

export interface SimulationPoint {
  index: number;
  coord: GeoPoint;
  label: string;
  seq: number;
  coordType: CoordTypeValue;
  role: string;
  isSurveyBody: boolean;
  cumulativeDistance: number;
  arrivalTime: number;
  departureTime: number;
  holdSeconds: number;
}

export interface SimulationLeg {
  index: number;
  from: SimulationPoint;
  to: SimulationPoint;
  distance: number;
  bearing: number;
  phase: 'approach' | 'coverage' | 'detour' | 'turnaround' | 'return';
  startDistance: number;
  endDistance: number;
  startTime: number;
  endTime: number;
}

export interface SimulationTrack {
  points: SimulationPoint[];
  legs: SimulationLeg[];
  speed: number;
  totalDistance: number;
  totalTime: number;
}

export interface SimulationSample {
  coord: GeoPoint;
  bearing: number;
  phase: 'approach' | 'coverage' | 'detour' | 'turnaround' | 'return' | 'hover';
  holding: boolean;
  legIndex: number;
  leg: SimulationLeg;
  legProgress: number;
  traveledDistance: number;
  elapsedTime: number;
  progress: number;
  fromPoint: SimulationPoint;
  toPoint: SimulationPoint;
}

export interface ExportCommonInput {
  name?: string;
  surveyPolygon: GeoPoint[];
  obstacles?: Obstacle[];
  options?: SurveyOptions;
  result: PlanResult;
}

export interface DjiWpmlInput {
  options?: SurveyOptions;
  result: PlanResult;
  batteryMissions?: BatteryMissionPart[] | null;
  droneProfile?: string;
  gimbalPitchDeg?: number;
}

export interface DjiWpmlDocuments {
  templateKml: string;
  waylinesWpml: string;
}

export class Area2D {
  static fromPolygon(ring: Point2D[]): Area2D;
  static fromRect(left: number, top: number, right: number, bottom: number): Area2D;
  isEmpty(): boolean;
  rings(): Point2D[][];
  boundingRect(): { left: number; right: number; top: number; bottom: number } | null;
  united(other: Area2D): Area2D;
  subtracted(other: Area2D): Area2D;
  intersects(other: Area2D): boolean;
  expanded(distance: number): Area2D;
  totalAreaSqMeters(): number;
}

export class SurveyPathPlanner {
  constructor(flightArea: Area2D);
  clip(line: { p1: Point2D; p2: Point2D }): { p1: Point2D; p2: Point2D }[];
  shortestPath(from: Point2D, to: Point2D): Point2D[];
  optimizeOrder<T extends { coverage: { p1: Point2D; p2: Point2D }; flight: { p1: Point2D; p2: Point2D } }>(
    segments: T[],
    freeEnds?: { from?: Point2D | null; to?: Point2D | null } | null
  ): T[];
}

export function makeLocalProjection(origin: GeoPoint): LocalProjection;
export function geoDistance(a: GeoPoint, b: GeoPoint): number;
export function geoAzimuth(from: GeoPoint, to: GeoPoint): number;
export function geoAtDistanceAndAzimuth(origin: GeoPoint, distanceM: number, azimuthDeg: number): GeoPoint;
export function planSurvey(input: PlanSurveyInput): PlanResult;
export function findOptimalSurveyPlan(input: OptimalSurveyInput): OptimalSurveyResult;
export function computeCameraFootprint(input?: CameraFootprintInput): CameraFootprint;
export function splitMissionByBattery(input: BatterySplitInput): BatterySplitResult;
export function buildSimulationTrack(result: PlanResult, options?: SurveyOptions): SimulationTrack | null;
export function sampleSimulationTrack(track: SimulationTrack, elapsedSeconds: number): SimulationSample | null;
export function exportToKML(input: ExportCommonInput): string;
export function exportToQGCPlan(input: ExportCommonInput): string;
export function exportToGeoJSON(input: ExportCommonInput): string;
export function buildDjiWpmlDocuments(input: DjiWpmlInput): DjiWpmlDocuments;
export function exportToDJIKMZ(input: DjiWpmlInput): Uint8Array;
export function parseKMLPolygons(kmlText: string): GeoPoint[][];
export function circleToGeoRing(center: GeoPoint, radiusM: number, segments?: number): GeoPoint[];
export function coordTypeLabel(coordType: CoordTypeValue, lang?: string): string;
export function registerPlannerLocale(code: string, plannerData: Record<string, unknown>): void;

declare const SurveyObstaclePlanner: {
  GEOMETRY_TOLERANCE: typeof GEOMETRY_TOLERANCE;
  DEFAULT_OBSTACLE_CLEARANCE: typeof DEFAULT_OBSTACLE_CLEARANCE;
  ROUTING_TOLERANCE: typeof ROUTING_TOLERANCE;
  CIRCLE_SIDES: typeof CIRCLE_SIDES;
  MAX_TRANSECT_COUNT: typeof MAX_TRANSECT_COUNT;
  CoordType: typeof CoordType;
  EntryLocation: typeof EntryLocation;
  CAMERA_PRESETS: typeof CAMERA_PRESETS;
  DJI_DRONE_PROFILES: typeof DJI_DRONE_PROFILES;
  makeLocalProjection: typeof makeLocalProjection;
  geoDistance: typeof geoDistance;
  geoAzimuth: typeof geoAzimuth;
  geoAtDistanceAndAzimuth: typeof geoAtDistanceAndAzimuth;
  Area2D: typeof Area2D;
  SurveyPathPlanner: typeof SurveyPathPlanner;
  planSurvey: typeof planSurvey;
  findOptimalSurveyPlan: typeof findOptimalSurveyPlan;
  buildCorridor: typeof buildCorridor;
  compareSurveyPlans: typeof compareSurveyPlans;
  analyzeCoverage: typeof analyzeCoverage;
  validateMission: typeof validateMission;
  buildZipStore: typeof buildZipStore;
  computeCameraFootprint: typeof computeCameraFootprint;
  splitMissionByBattery: typeof splitMissionByBattery;
  buildSimulationTrack: typeof buildSimulationTrack;
  sampleSimulationTrack: typeof sampleSimulationTrack;
  exportToKML: typeof exportToKML;
  exportToQGCPlan: typeof exportToQGCPlan;
  exportToGeoJSON: typeof exportToGeoJSON;
  buildDjiWpmlDocuments: typeof buildDjiWpmlDocuments;
  exportToDJIKMZ: typeof exportToDJIKMZ;
  parseKMLPolygons: typeof parseKMLPolygons;
  circleToGeoRing: typeof circleToGeoRing;
  coordTypeLabel: typeof coordTypeLabel;
  registerPlannerLocale: typeof registerPlannerLocale;
};

export default SurveyObstaclePlanner;
