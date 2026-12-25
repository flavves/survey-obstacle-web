# Survey Obstacle Planner — Pure C# / .NET Library (`SurveyObstaclePlanner`)

100% pure managed C# (`.NET Standard 2.0`) implementation of the obstacle-avoiding UAV survey mission planner powered by **`Clipper2`** — zero native binaries, compatible with **Mission Planner** (.NET Framework 4.7.2 / 4.8), **Unity**, **MAUI**, **Avalonia/WPF**, and **.NET 6 / 8 / 9+**.

Implements the **[Ökmen Algorithm](https://github.com/flavves/survey-obstacle-web/blob/main/ALGORITHM.md)** by Batuhan Ökmen.

## Quick Start

Download `SurveyObstaclePlanner.<version>.nupkg` directly from [GitHub Releases](https://github.com/flavves/survey-obstacle-web/releases) or install from [GitHub Packages (NuGet)](https://github.com/flavves/survey-obstacle-web/packages):

```bash
# Option A: GitHub Packages NuGet feed
dotnet nuget add source "https://nuget.pkg.github.com/flavves/index.json" --name github-flavves
dotnet add package SurveyObstaclePlanner

# Option B: Direct .nupkg from GitHub Releases (offline / Mission Planner)
dotnet add package SurveyObstaclePlanner --source ./path/to/downloaded-nupkg-folder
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
