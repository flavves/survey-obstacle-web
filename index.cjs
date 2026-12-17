'use strict';

if (typeof globalThis.ClipperLib === 'undefined') {
  globalThis.ClipperLib = require('./vendor/clipper.js');
}
if (typeof globalThis.SurveyLocales === 'undefined') {
  globalThis.SurveyLocales = require('./locales/bundle.js');
}

const planner = require('./planner.js');

module.exports = planner;
module.exports.default = planner;
