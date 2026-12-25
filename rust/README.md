# Survey Obstacle Planner — Pure Rust Crate (`survey-obstacle-planner`)

100% safe Rust (`#![forbid(unsafe_code)]`) implementation of the obstacle-avoiding UAV survey mission planner powered by **`clipper2-rust`** — zero C/C++ FFI, compiles cleanly across Linux, macOS, Windows, ARM, and `wasm32`.

Implements the **[Ökmen Algorithm](https://github.com/flavves/survey-obstacle-web/blob/main/ALGORITHM.md)** by Batuhan Ökmen.

## Quick Start

```toml
[dependencies]
survey-obstacle-planner = "0.5"
```

```rust
use survey_obstacle_planner::{
    export_qgc_plan, optimize_mission, GeoPoint, MissionInput, Obstacle, OptimizeOptions,
    SurveyOptions,
};

fn main() {
    let mission = MissionInput {
        survey_polygon: vec![
            GeoPoint::new(37.9512, 32.5648),
            GeoPoint::new(37.9514, 32.5675),
            GeoPoint::new(37.9498, 32.5677),
            GeoPoint::new(37.9496, 32.5650),
        ],
        obstacles: vec![Obstacle::circle(GeoPoint::new(37.9505, 32.5663), 18.0, "Tower")],
        options: SurveyOptions {
            spacing: 18.0,
            clearance: 2.0,
            ..SurveyOptions::default()
        },
        ..MissionInput::default()
    };

    let opt = optimize_mission(&mission, &OptimizeOptions::default());
    if let Some(stats) = &opt.result.stats {
        println!(
            "Best angle: {:.0} deg | Total: {:.2} m",
            opt.best_angle, stats.total_distance
        );
        let _qgc_plan = export_qgc_plan(&opt.result, &mission);
    }
}
```

## Build & Test

```bash
cargo test --manifest-path rust/Cargo.toml
cargo run --manifest-path rust/Cargo.toml --example basic_survey
```
