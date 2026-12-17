# Security Policy

## Supported Versions

Security fixes are released on the latest minor version of **Survey Obstacle Planner** (both the static web application and the `survey-obstacle-planner` PyPI package):

| Version | Supported |
| --- | :---: |
| `0.2.x` (latest) | Yes |
| `< 0.2.0` | No — please upgrade to the latest release |

## Reporting a Vulnerability

Please do **not** report security vulnerabilities through public GitHub issues or pull requests.

Instead, report them privately using GitHub's built-in private vulnerability reporting:

- **Report privately:** [Open a GitHub Security Advisory](https://github.com/flavves/survey-obstacle-web/security/advisories/new)

To help us investigate and resolve the issue quickly, please include:

- The affected component (`Web App`, `Python Library`, `CLI`, or a specific file parser such as KML / GeoJSON / QGC `.plan`).
- The package version or commit hash.
- Clear steps to reproduce the issue (and a minimal proof-of-concept input file if applicable).
- Your assessment of the potential impact.

### What to Expect

- We aim to acknowledge new reports within **5 business days**.
- Once confirmed, we will coordinate a fix, publish a patched release (and update PyPI / GitHub Pages), and credit you in the release notes if you wish.

## UAV Flight Safety Notice

Survey Obstacle Planner generates geometric flight trajectories from user-supplied polygons, obstacles, and parameters. **Always review generated missions in your Ground Control Station (e.g., QGroundControl, Mission Planner) and/or SITL simulator before real-world flight**, verify terrain elevation and clearance margins, and follow all applicable aviation regulations.
