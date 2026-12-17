## Summary

<!-- Briefly describe what this Pull Request changes and why. -->

## Related Issue(s)

<!-- Link related issue(s) using GitHub closing keywords when applicable, e.g. Fixes #123 or Closes #45. -->
-

## Type of Change

- [ ] Bug fix (`fix`)
- [ ] New feature (`feat`)
- [ ] Performance improvement (`perf`)
- [ ] Translation / localization (`i18n`)
- [ ] Documentation (`docs`)
- [ ] Refactor / cleanup (`refactor`)
- [ ] Tests or CI (`test` / `ci`)

## Affected Area(s)

- [ ] Web App (`index.html`, `styles.css`, `app.js`)
- [ ] JavaScript Planner Engine (`planner.js`)
- [ ] Python Library / CLI (`python/survey_obstacle_planner/`)
- [ ] Translations (`locales/*.json`)
- [ ] Docs / Community / CI

## Verification Checklist

Please check all items that apply (see [CONTRIBUTING.md](https://github.com/flavves/survey-obstacle-web/blob/main/CONTRIBUTING.md) for commands):

- [ ] I ran `npm test` and all JavaScript & i18n tests pass.
- [ ] I ran `pytest -v` and `ruff check python` and all Python checks pass.
- [ ] If core routing geometry changed, JavaScript (`planner.js`) and Python (`planner.py`) stay deterministic and in parity with matching tests.
- [ ] If translations changed, I edited `locales/*.json` (not generated bundles) and ran `npm run sync-locales`.
- [ ] I updated documentation (`README.md`, `README.tr.md`, `CHANGELOG.md`, or `TRANSLATING.md`) where relevant.
- [ ] My commits follow [Conventional Commits](https://www.conventionalcommits.org/) and my changes are focused on a single concern.

## Screenshots / Demo (For UI Changes)

<!-- Attach before/after screenshots or a short recording if this PR modifies the web interface. -->
