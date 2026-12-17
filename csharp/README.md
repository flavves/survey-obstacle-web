# Survey Obstacle Planner — Pure C# / .NET Library (`SurveyObstaclePlanner`)

100% pure managed C# (`.NET Standard 2.0`) implementation of the obstacle-avoiding UAV survey mission planner powered by **`Clipper2`** — zero native binaries, compatible with **Mission Planner** (.NET Framework 4.7.2 / 4.8), **Unity**, **MAUI**, **Avalonia/WPF**, and **.NET 6 / 8 / 9+**.

## Quick Start

```bash
dotnet add package SurveyObstaclePlanner
```

```csharp
using System;
using System.Collections.Generic;
using SurveyObstaclePlanner;

var mission = new MissionInput
{
    SurveyPolygon = new List<GeoPoint>
    {
        new GeoPoint(37.9512, 32.5648),
        new GeoPoint(37.9514, 32.5675),
        new GeoPoint(37.9498, 32.5677),
        new GeoPoint(37.9496, 32.5650),
    },
    Obstacles = new List<Obstacle>
    {
        new CircleObstacle(new GeoPoint(37.9505, 32.5663), 18.0, "Tower"),
    },
    Options = new SurveyOptions { Spacing = 18.0, Clearance = 2.0 },
};

OptimizationResult opt = SurveyPlanner.OptimizeSurvey(mission);
Console.WriteLine($"Best angle: {opt.BestAngle} deg | Total: {opt.Result.Stats!.TotalDistance:F2} m");
string qgcPlan = MissionExporter.ExportQgcPlan(opt.Result, mission);
```

## Build, Test & Pack

```bash
dotnet test csharp/tests/SurveyObstaclePlanner.Tests/SurveyObstaclePlanner.Tests.csproj -c Release
dotnet run --project csharp/examples/BasicSurvey/BasicSurvey.csproj -c Release
dotnet pack csharp/src/SurveyObstaclePlanner/SurveyObstaclePlanner.csproj -c Release
```
