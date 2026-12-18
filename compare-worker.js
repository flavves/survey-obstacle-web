/* Keep candidate evaluation off the UI thread. */
importScripts('vendor/clipper.js', 'planner.js');
self.onmessage = ({ data }) => {
  const { input, camera, turnSeconds, power } = data;
  self.postMessage(self.SurveyObstaclePlanner.compareSurveyPlans(input, camera, turnSeconds, power));
};
