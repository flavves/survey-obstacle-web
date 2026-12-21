// Load as a classic script from any origin. Resolve every dependency against the SDK URL.
(() => {
  const url = new URL(document.currentScript.src);
  const load = path => import(new URL(path, url).href);
  const ready = (async () => {
    await load('vendor/clipper.js');
    await load('planner.js');
    return globalThis.SurveyObstaclePlanner;
  })();

  // Same input and output as the Worker. No mission data leaves the browser.
  async function request(path, init) {
    const [planner, { handle }] = await Promise.all([ready, load('api/handler.js')]);
    return handle(new Request(new URL(path, url), init), planner, DOMParser);
  }

  async function plan(input) {
    const response = await request('/v1/plan', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(input),
    });
    if (!response.ok) throw new Error((await response.json()).message);
    if (input.format === 'kmz') return response.blob();
    if (input.format === 'kml') return response.text();
    return response.json();
  }

  globalThis.SurveyPlanner = { ready, request, plan };
})();
