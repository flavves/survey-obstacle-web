# Survey Engel Planlayıcı

[![PyPI sürümü](https://img.shields.io/pypi/v/survey-obstacle-planner.svg)](https://pypi.org/project/survey-obstacle-planner/)
[![npm sürümü](https://img.shields.io/npm/v/survey-obstacle-planner.svg)](https://www.npmjs.com/package/survey-obstacle-planner)
[![crates.io sürümü](https://img.shields.io/crates/v/survey-obstacle-planner.svg)](https://crates.io/crates/survey-obstacle-planner)
[![Python sürümleri](https://img.shields.io/pypi/pyversions/survey-obstacle-planner.svg)](https://pypi.org/project/survey-obstacle-planner/)
[![Canlı Web Uygulaması](https://img.shields.io/badge/Canl%C4%B1%20Uygulama-planner.batuhanokmen.com-22c55e)](https://planner.batuhanokmen.com/)
[![Testler](https://github.com/flavves/survey-obstacle-web/actions/workflows/test.yml/badge.svg)](https://github.com/flavves/survey-obstacle-web/actions/workflows/test.yml)
[![Crowdin ile Çevir](https://img.shields.io/badge/Translate-Crowdin-2e3340?logo=crowdin)](https://crowdin.com/project/survey-obstacle-planner)
[![Lisans: MIT](https://img.shields.io/badge/License-MIT-facc15.svg)](LICENSE)

[English](README.md) | **Türkçe** | [Canlı Web Uygulaması](https://planner.batuhanokmen.com/) | [PyPI](https://pypi.org/project/survey-obstacle-planner/) | [npm](https://www.npmjs.com/package/survey-obstacle-planner) | [crates.io](https://crates.io/crates/survey-obstacle-planner) | [Katkıda Bulun](CONTRIBUTING.md) | [Crowdin ile Çevir](https://crowdin.com/project/survey-obstacle-planner)

![Survey Engel Planlayıcı — engelden kaçınan İHA tarama hatları, güvenlik payları ve kaçınma bacakları](https://planner.batuhanokmen.com/og-preview.png)

**Tarayıcı tabanlı web uygulaması** ([planner.batuhanokmen.com](https://planner.batuhanokmen.com/)), **yerel iPhone uygulaması (`ios/`, iOS 17+ SwiftUI)**, **Python kütüphanesi & CLI (`PyPI`)**, **JavaScript / TypeScript paketi (`npm`)**, **Qt bağımsız saf C++20 kütüphanesi (`CMake`)**, **saf güvenli Rust paketi (`rust/`)**, **saf C# / .NET Standard 2.0 kütüphanesi (`csharp/`)** ve **ROS 2 paketi (`ament_python`)** olarak kullanılabilen, İHA tarama (survey) alanlarındaki poligon ve dairesel engellerin etrafından güvenli ve en kısa uçuş rotası üreten açık kaynak planlayıcı.

Planlama motoru, **Batuhan Ökmen** tarafından geliştirilen **[Ökmen Algoritması](ALGORITHM.md)**'dır (tam adıyla Ökmen Tarama Planlama Algoritması, İngilizce *Ökmen Algorithm*). Görünürlük grafı tabanlı engel kaçınmayı, uyarlanabilir tarama açısı seçimini ve rota optimizasyonunu birleştiren, engel duyarlı bir İHA kapsama rotası planlama algoritmasıdır.

Tarama alanınızı ve engellerinizi dünyanın kabul ettiği standart formatlarda (**QGroundControl `.plan`**, **KML 2.2**, **GeoJSON**, **MAVLink WPL 110**) hazırlayın; API, CLI veya tarayıcı üzerinden engelden kaçınan rotayı otomatik en uygun açıyla hesaplayın ve **PX4**, **ArduPilot**, **QGroundControl**, **Mission Planner**, **QGIS**, **Google Earth** ya da **DJI** iş akışlarınıza uygun formatta dışa aktarın.

## Kurulumsuz tarayıcı SDK’sı ve REST API

[Tarayıcıda dene](https://planner.batuhanokmen.com/api-docs/?lang=tr) · [Canlı API ve Swagger](https://survey-obstacle-api.flavves.workers.dev/docs?lang=tr) · [API kılavuzu](https://github.com/flavves/survey-obstacle-web/blob/main/api/README.md)

Tarayıcı SDK’sı rotayı cihazında hesaplar. JSON görevlerinde koordinatları `[enlem, boylam]` olarak gir. GeoJSON ve KML dosyalarında boylam önce gelir.

```html
<script src="https://planner.batuhanokmen.com/sdk.js"></script>
<script>
  SurveyPlanner.plan({
    surveyPolygon: [[39.92, 32.85], [39.921, 32.85], [39.921, 32.852], [39.92, 32.852]],
    altitude: 50, spacing: 20
  }).then(result => console.log(result.route));
</script>
```

REST API dosyayı Cloudflare üzerinde işler. Örneğin, KML gönderip optimize edilmiş DJI KMZ dosyası alabilirsin.

```sh
curl --fail-with-body https://survey-obstacle-api.flavves.workers.dev/v1/plan \
  -F file=@survey.kml -F altitude=50 -F optimize=true -F format=kmz -o survey.kmz
```

## Neden Survey Engel Planlayıcı?

- **Otomatik GeoFence Engel Kaçınma:** İçbükey/dışbükey poligon engeller ve dairesel yasaklı bölgeler etrafında ayarlanabilir güvenlik payıyla tarama hatlarını kırpar, geçişleri engellerin içinden değil güvenli kenarlarından dolaştırır.
- **Otomatik En Uygun Açı & 2-Opt Kısaltma:** Poligon ve engel kenar açılarını `1°` ince aramayla tarar, sınırlı `2-Opt` sıralamasıyla toplam uçuş mesafesini ve batarya tüketimini en aza indirir.
- **Alan Küçültme & Köşe Bazlı Kontrol:** Dış tarama sınırını eşit miktarda içeri daraltın, istediğiniz köşeyi ayrı küçültüp büyütün, başlangıç köşesini seçin veya tek tıkla kaldırın.
- **Otopilot Uyumlu Kamera Tetikleri:** Tarama girişinde (`SURVEY_ENTRY`) `MAV_CMD_DO_SET_CAM_TRIGG_DIST` (`206`) açar, çıkışta (`SURVEY_EXIT`) ve engel dolaşma bacaklarında kapatır.
- **Hafif ve Deterministik:** Tarayıcı/Node.js JavaScript (`planner.js`), Python (`shapely>=2.0`), Qt bağımsız saf C++20 (`Clipper2`), saf güvenli Rust (`clipper2-rust`) ve saf C# `.NET Standard 2.0` (`Clipper2`) birebir aynı sonucu üretir (`pyproj`/GDAL/Qt gerektirmez).

## Desteklenen Formatlar

| Format | Format Adı | Uzantı | Girdi | Çıktı |
| --- | --- | --- | :---: | :---: |
| **QGroundControl Görevi** | `plan`, `qgc` | `.plan` | Evet | Evet |
| **DJI Pilot 2 (WPML 1.0.2)** | `kmz`, `dji`, `wpml` | `.kmz` | — | Evet (çoklu hat) |
| **KML 2.2** (Google Earth / QGIS) | `kml` | `.kml` | Evet (delikli poligon dahil) | Evet |
| **GeoJSON** (RFC 7946) | `geojson`, `json` | `.geojson` | Evet (delikli poligon dahil) | Evet |
| **MAVLink Waypoints** (`QGC WPL 110`) | `waypoints`, `wpl`, `mavlink` | `.waypoints` | Evet | Evet |
| **GPX 1.1** | `gpx` | `.gpx` | — | Evet |
| **CSV** | `csv` | `.csv` | — | Evet |

## Python Kütüphanesi ve CLI

### Kurulum

```bash
pip install survey-obstacle-planner
```

### Hızlı Başlangıç — Standart Görev Dosyasını Düzenleme ve Format Dönüştürme

```python
from survey_obstacle_planner import route_mission, convert_mission

# 1. QGC .plan dosyasını (Survey + GeoFence engelleri) yükle, en kısa mesafeyi veren
#    en uygun açıyı otomatik bul, engellere göre düzenle ve kaydet
routed = route_mission(
    "tarla.plan",
    output_path="tarla_guvenli.plan",
    clearance=2.5,       # engeller etrafındaki güvenlik payı (m)
    boundary_inset=3.0,  # dış tarama alanını içeri küçültme (m)
    auto_optimize=True,  # en kısa mesafeyi veren açıyı otomatik bul
)

print(f"En uygun açı: {routed.optimal_angle:.0f}° (aktif={routed.auto_optimized})")
print(f"Tarama hattı sayısı: {routed.stats.transect_count}")
print(f"Toplam mesafe: {routed.stats.total_distance:.1f} m")
print(f"2-Opt tasarrufu: {routed.stats.saved_by_2opt:.1f} m (%{routed.stats.saved_by_2opt_percent:.1f})")

# Değer değiştirince otomatik optimizasyon pasife düşer; .optimize() ile yeniden en optimize hale döner
ozel = routed.with_options(grid_angle=30.0)           # ozel.auto_optimized -> False
yeniden_opt = ozel.optimize()                         # yeniden_opt.auto_optimized -> True

# Başlangıç köşesi seçme, köşe payı değiştirme ve başlangıç seçimini kaldırma
koseden = yeniden_opt.set_start_vertex(0).set_vertex_offset(0, 6.0)
temiz = koseden.clear_start_vertex().optimize()

# Düzenlenmiş rotayı farklı standart formatlarda dışa aktar
temiz.save("tarla_guvenli.kml")
temiz.save("tarla_guvenli.waypoints")  # MAVLink QGC WPL 110
gpx_xml = temiz.export("gpx")

# 2. Doğrudan format dönüştürme (engelden kaçınma ve opsiyonel otomatik açı optimizasyonuyla)
kml_metni = convert_mission("tarla.plan", to_format="kml", output_path="tarla_guvenli.kml", auto_optimize=True)

# Engelden kaçınma uygulamadan yalnızca format dönüştürme (GeoFence verisi korunur)
ham_wpl = convert_mission("tarla.plan", to_format="waypoints", reroute=False)
```

### Dosyasız (Programatik) Rota Planlama

```python
from survey_obstacle_planner import (
    CircleObstacle,
    GeoPoint,
    PolygonObstacle,
    SurveyOptions,
    plan_survey,
)

survey_polygon = [
    GeoPoint(47.397742, 8.545594),
    GeoPoint(47.397742, 8.546920),
    GeoPoint(47.396843, 8.546920),
    GeoPoint(47.396843, 8.545594),
]

obstacles = [
    PolygonObstacle(
        name="Bina",
        vertices=[
            GeoPoint(47.39745, 8.54605),
            GeoPoint(47.39745, 8.54645),
            GeoPoint(47.39715, 8.54645),
            GeoPoint(47.39715, 8.54605),
        ],
    ),
    CircleObstacle(name="Direk", center=GeoPoint(47.39720, 8.54665), radius=12.0),
]

result = plan_survey(
    survey_polygon=survey_polygon,
    obstacles=obstacles,
    options=SurveyOptions(
        grid_angle=15.0,
        spacing=15.0,
        clearance=2.0,
        boundary_inset=4.0,
        vertex_offsets=[6.0, 0.0, 0.0, 0.0],  # 0. köşeyi ek 6 m içeri çek
        start_vertex_index=0,                 # sürüşü 0. köşeden başlat
        altitude=35.0,
        optimize_order=True,
        lang="tr",
    ),
)

if result.ok:
    for wp in result.waypoints:
        print(wp.seq, wp.coord.lat, wp.coord.lon, wp.coord_type.value)
```

### Komut Satırı Aracı (CLI)

```bash
# QGC .plan dosyasını otomatik en uygun açıyla ve GeoFence engellerinden kaçınarak KML'e aktar
survey-obstacle-planner route tarla.plan -o tarla_guvenli.kml --auto-optimize --clearance 2.5 --inset 3

# KML -> MAVLink WPL 110 dönüşümü (özel hat aralığı, köşe payları ve başlangıç köşesiyle)
survey-obstacle-planner convert tarla.kml -o gorev.waypoints --spacing 18 --vertex-offsets 6,0,0,0 --start-vertex 2

# Mavic 3E kamera bindirme hesabı ve çoklu batarya bölme ile doğrudan DJI Pilot 2 .kmz üretme
survey-obstacle-planner route tarla.plan -o tarla_dji.kmz --altitude 50 --camera mavic3e --front-overlap 80 --side-overlap 70 --max-flight-time 15 --dji-drone mavic3e

# Başlangıç köşesi seçimini kaldırıp en optimize rotayı üretme / engelden kaçınmadan dönüştürme
survey-obstacle-planner route tarla.plan -o optimize.plan --clear-start-vertex --auto-optimize
survey-obstacle-planner convert tarla.plan -o onizleme.geojson --no-reroute
```

## JavaScript / TypeScript Paketi (`npm`)

`planner.js` motorunu otomatik `ClipperLib` başlatma, ESM + CommonJS giriş noktaları ve tam TypeScript tanımlarıyla (`index.d.ts`) sunar:

```bash
npm install survey-obstacle-planner
```

```ts
import { findOptimalSurveyPlan, computeCameraFootprint, exportToDJIKMZ } from "survey-obstacle-planner";

const cam = computeCameraFootprint({ preset: "mavic3e", altitude: 50, frontOverlap: 80, sideOverlap: 70 });
const opt = findOptimalSurveyPlan(
  [
    { lat: 37.9512, lon: 32.5648 },
    { lat: 37.9514, lon: 32.5675 },
    { lat: 37.9498, lon: 32.5677 },
    { lat: 37.9496, lon: 32.5650 },
  ],
  [{ type: "circle", center: { lat: 37.9505, lon: 32.5663 }, radius: 18, name: "Direk" }],
  { spacing: cam.spacing, triggerDistance: cam.triggerDistance, clearance: 2.0, altitude: 50 },
);
const djiKmz = exportToDJIKMZ(opt.result, { options: opt.bestOptions, droneProfile: "mavic3e" });
```

## Saf C++20 Kütüphanesi (Qt Bağımsız)

[`cpp/`](cpp/) altında **sıfır Qt bağımlılığı** ile yazılmış bağımsız C++20 kütüphanesi (`Clipper2` CMake `FetchContent` ile otomatik çekilir veya sistemdeki `find_package(Clipper2)` kullanılır); KML, GeoJSON, QGC `.plan` ve MAVLink WPL 110 dışa aktarıcıları dahildir:

```bash
cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release
cmake --build cpp/build -j
ctest --test-dir cpp/build --output-on-failure
```

Ayrıntılı CMake `FetchContent` ve kullanım örnekleri için [`cpp/README.md`](cpp/README.md) dosyasına bakın.

## ROS 2 Paketi (`survey_obstacle_planner_ros`)

[`ros2/survey_obstacle_planner_ros/`](ros2/survey_obstacle_planner_ros/) altında `survey-obstacle-planner` Python paketini saran standart `ament_python` ROS 2 düğümü; REP-103 ENU `nav_msgs/Path` ve (kuruluysa) `mavros_msgs/WaypointList` yayınlar:

```bash
pip install survey-obstacle-planner
colcon build --packages-select survey_obstacle_planner_ros
ros2 launch survey_obstacle_planner_ros planner.launch.py auto_optimize:=true frame_id:=map
```

Topic şemaları ve örnek çağrılar için [`ros2/survey_obstacle_planner_ros/README.md`](ros2/survey_obstacle_planner_ros/README.md) dosyasına bakın.

## Saf Rust Paketi (`crates.io`)

[`rust/`](rust/) altında **`clipper2-rust`** kullanan %100 güvenli (`#![forbid(unsafe_code)]`) saf Rust uygulaması (C/C++ FFI gerektirmez; Linux, macOS, Windows, ARM ve `wasm32` uyumlu):

```bash
cargo add survey-obstacle-planner
```

Ayrıntılar için [`rust/README.md`](rust/README.md) dosyasına bakın.

## Saf C# / .NET Kütüphanesi (`csharp/`)

[`csharp/`](csharp/) altında **`Clipper2`** kullanan saf yönetilen C# (`.NET Standard 2.0`) kütüphanesi — harici yerel ikili (native DLL) içermez; **Mission Planner** (.NET Framework 4.7.2/4.8), **Unity**, **MAUI**, **Avalonia/WPF** ve **.NET 6 / 8 / 9+** ile doğrudan uyumludur:

```bash
dotnet test csharp/tests/SurveyObstaclePlanner.Tests/SurveyObstaclePlanner.Tests.csproj -c Release
dotnet run --project csharp/examples/BasicSurvey/BasicSurvey.csproj -c Release
```

[GitHub Releases `.nupkg`](https://github.com/flavves/survey-obstacle-web/releases) indirme ve [GitHub Packages (NuGet)](https://github.com/flavves/survey-obstacle-web/packages) kurulum adımları için [`csharp/README.md`](csharp/README.md) dosyasına bakın.

## Yerel iPhone Uygulaması (`ios/`, iOS 17+ SwiftUI)

[`ios/`](ios/) altında **Swift 6**, **SwiftUI**, **MapKit** ve gömülü **JavaScriptCore** ile çalışan çevrimdışı iPhone uygulaması — ana v0.8.0 rota motorunu cihaz içinde çalıştırır; web ile tam `.survey.json` uyumluluğu, KML içe aktarma, çoklu parsel/koridor çizimi, en iyi açı ve rota karşılaştırması, kamera GSD/bindirme hesabı, çoklu batarya bölme ve QGC `.plan` / DJI Pilot 2 `.kmz` / KML / GeoJSON paylaşımı sunar:

```bash
cd ios
./scripts/test.sh        # SurveyCore Swift testleri + JavaScriptCore motor köprü testleri
./scripts/build.sh       # Linux xtool imzasız arm64 IPA (Mac'te ./scripts/xcode.sh)
```

Xcode, USB cihaz kurulumu (`xtool`) ve public depo TestFlight (`ios-release` environment) kurulumu için [`ios/README.tr.md`](ios/README.tr.md) ([English](ios/README.md)) dosyasına bakın.

## Web Uygulaması

Kurulum veya sunucu gerektirmeden doğrudan tarayıcınızdan **[planner.batuhanokmen.com](https://planner.batuhanokmen.com/)** adresini kullanabilirsiniz (masaüstü ve mobil uyumlu):

- **Etkileşimli Harita Çizimi, Yer/Koordinat Arama ve Konumum:** Tarama alanı poligonu, içbükey/dışbükey poligon engeller, dairesel engeller ve Home / RTL noktası ekleyin. İlçe/adres veya koordinat (ondalık/DMS, çevrimdışı uyumlu) arayın, GPS ile kendi konumunuza gidin, engelleri sürükleyip taşıyın, köşeleri düzenleyin veya sağ tıkla silin.
- **Tek Tıkla En Optimize Rota:** **En Optimize Rotayı Oluştur** butonuna bastığınızda algoritma en kısa toplam uçuş mesafesini veren hat açısını ve giriş köşesini otomatik bulup uygular; herhangi bir parametreyi değiştirdiğinizde pasife düşer ve tekrar bastığınızda yeniden en optimize rotayı oluşturur.
- **Kamera Bindirme (GSD) ve Çoklu Batarya Bölme:** Mavic 3E, Phantom 4 RTK, Matrice 30, Sony RX1R II, Sony A6000 veya özel sensör için GSD, hat aralığı ve tetikleme mesafesini otomatik hesaplayın; uzun görevleri engelden kaçınan dönüş/devam bacaklarıyla bataryalara bölüp haritada ayrı ayrı inceleyin ve dışa aktarın.
- **Alan Küçültme, Köşe Payı ve Başlangıç Köşesi:** Dış tarama alanını tüm kenarlardan eşit miktarda içeri küçültün, herhangi bir köşeye tıklayıp yalnızca o köşeyi ek küçültün/büyütün, sürüşü doğrudan o köşeden başlatın veya tek tıkla başlangıç seçimini kaldırın.
- **Canlı Sürüş / Uçuş Simülasyonu:** Aracın hangi noktaya hangi açıyla ve hangi fazda (Tarama, Engel Kaçınma, Dönüş, Yaklaşma, RTL, Hover & Capture) gittiğini canlı izleyin; `1×–10×` hız seçimi, nokta nokta ileri/geri adım, zaman çizelgesi kaydırma çubuğu ve aracı takip etme modu içerir.
- **İçe ve Dışa Aktarma:** KML 2.2 (`.kml`), QGroundControl (`.plan`), **DJI Pilot 2 WPML (`.kmz`)** veya GeoJSON (`.geojson`) indirin; mevcut `.kml` poligonlarını doğrudan haritaya yükleyin.
- **Yerleşik Görsel Rehber & 6 Dil Desteği (`EN` · `TR` · `ES` · `FR` · `AZ` · `DE`):** Üst başlıktaki **Nasıl Kullanılır?** butonuyla adım adım görselli rehberi açın; İngilizce, Türkçe, İspanyolca, Fransızca, Azerbaycanca ve Almanca arasında geçiş yapın ([Crowdin üzerinden çeviriye katkıda bulunun](https://crowdin.com/project/survey-obstacle-planner) veya [`TRANSLATING.md`](TRANSLATING.md)); Uydu, OpenStreetMap ve Çevrimdışı Koyu Izgara katmanları arasında geçiş yapın.

### Görsel Kullanım Rehberi (Adım Adım Demo)

#### 1. Tarama Alanı Çizimi ve Engel Kaçınma Genel Görünümü
Tarama alanını çizin, poligon veya dairesel engeller ekleyin, herhangi bir engeli sürükleyip yerini değiştirin; sarı tarama hatları ile mavi engel kaçınma bacakları anlık güncellenir.

![Tarama alanı, engeller ve engelden kaçınan rota genel görünümü](https://planner.batuhanokmen.com/assets/demos/demo-overview.png)

#### 2. Tek Tıkla En Optimize Rota (`En Optimize Rotayı Oluştur`)
**En Optimize Rotayı Oluştur** butonuna bastığınızda en kısa toplam uçuş mesafesini veren hat açısı otomatik bulunur. Herhangi bir değer değiştirildiğinde buton pasife düşer; tekrar bastığınızda en optimize rotaya geri döner.

![En Optimize Rotayı Oluştur butonunun en kısa açıyı bulmasını ve manuel değişiklikte pasife düşmesini gösteren animasyonlu demo](https://planner.batuhanokmen.com/assets/demos/demo-auto-optimize.gif)

#### 3. Alan Küçültme, Köşe Bazlı Pay ve Başlangıç Seçimini Kaldırma
**Alan Küçültme Payı** ile tüm sınırı içeri daraltın, numaralı bir köşeye tıklayıp sürüşü doğrudan o köşeden başlatın ve o köşeyi ayrı küçültüp büyütün; **Seçimi Kaldır** düğmesiyle başlangıç köşesini istediğiniz an temizleyin.

![Alan küçültme, köşe bazlı küçültme/büyütme ve başlangıç köşesi seçimini kaldırma animasyonlu demosu](https://planner.batuhanokmen.com/assets/demos/demo-corner-controls.gif)

#### 4. Canlı Uçuş / Sürüş Simülasyonu
Alt çubuktan **Simülasyon** butonuna basarak aracın Yaklaşma, Tarama, Engel Kaçınma ve Eve Dönüş (RTL) fazlarındaki hareketini `1×–10×` hızda veya zaman çubuğuyla adım adım izleyip ardından rotayı indirin.

![U-şekilli ve dairesel engeller etrafında canlı İHA sürüş simülasyonu animasyonlu demosu](https://planner.batuhanokmen.com/assets/demos/demo-simulation.gif)

## Algoritma Özeti & Karşılaştırma Ölçümleri

Bu proje, **Ökmen Algoritması** için referans uygulamadır. Matematiksel model, sözde kod, sınırlar ve ilgili çalışmalar [`ALGORITHM.md`](ALGORITHM.md) dosyasındadır (İngilizce). Tarayıcı motoru (`planner.js`) ve Python kütüphanesi (`survey_obstacle_planner`) aynı deterministik adımları izler:

1. **WGS84 → Yerel NED Projeksiyonu:** Coğrafi koordinatlar elipsoidal yerel metrik düzleme taşınır.
2. **2D CSG Engel Genişletme:** Poligon engeller miter birleşimle (`clearance + 0.1 m`) dışa genişletilir; daire engeller uçuş açısına hizalı çevrel sekizgen (`8` kenar) olarak modellenir ve örtüşen tüm engeller tek bir bölgede birleştirilir (JS tarafında `ClipperLib`, Python tarafında `Shapely`).
3. **Alan Küçültme ve Köşe Bazlı Pay:** Dış poligonun tüm kenarlarını eşit içeri alma veya tekil köşeleri açıortay normali boyunca küçültme/büyütme (kendini kesen ters düğüm korumalı).
4. **Parametrik Kırpma (`SurveyPathPlanner.clip`):** Tarama hatları `surveyArea \ obstacles` alanına, dönüş uzantıları `flightArea \ obstacles` alanına göre kırpılır.
5. **Görünürlük Grafı + Dijkstra (`shortest_path`):** Serbest uçuş alanının köşeleri üzerinde tembel (lazy) kurulan görünürlük grafı ile ardışık segmentler arasında garantili en kısa engelsiz geçiş yolu bulunur.
6. **Sınırlı 2-Opt Optimizasyonu (`optimize_order`):** Mesafe önbelleği ve Öklid alt-sınır budamasıyla kırpılmış segmentleri yeniden sıralayarak gereksiz engel dolaşmalarını azaltır. `free_endpoints` (JavaScript'te `freeEndpoints`) açıkken taramanın nerede başlayıp biteceğini de seçebilir. Bu, [ölçümlerimizde](https://github.com/flavves/survey-obstacle-web/blob/main/ALGORITHM.md#gain-from-a-free-start-and-end) rotayı ortalama %1,5 daha kısaltır.
7. **Otomatik Açı Optimizasyonu & Home/RTL Yönlendirmesi:** Kenar doğrultuları ve `1°` ince aramayla en kısa uçuş açısını bulur; Home giriş/çıkış bacaklarını aynı görünürlük grafıyla engellerden dolaştırır.

| Kıyaslama Senaryosu | JS / TS (`npm`) | Python (`PyPI`) | Saf C++20 (`cpp/`) | Saf Rust (`rust/`) | Saf C# (`csharp/`) |
| --- | --- | --- | --- | --- | --- |
| 100×100 m + 80×20 m bariyer (`s=10 m`, `c=2 m`, 2-Opt) | `1092.5 m` · `806.4 m` (**-%24.3**) | `1092.5 m` · `806.4 m` (**-%24.3**) | `1092.5 m` · `806.4 m` (**-%24.3**) | `1092.5 m` · `806.4 m` (**-%24.3**) | `1092.5 m` · `806.4 m` (**-%24.3**) |
| 250×180 m tarla + depo + 22 m ağaç + Home (`auto_optimize`) | `87°` · `3025.86 m` (**-241.5 m**) | `87°` · `3025.86 m` (**-241.5 m**) | `87°` · `3025.86 m` (**-241.5 m**) | `87°` · `3025.86 m` (**-241.5 m**) | `87°` · `3025.86 m` (**-241.5 m**) |

## Sık Sorulan Sorular

**QGroundControl `.plan` dışa aktarımı engel kaçınma rotalarını nasıl korur?**
Üretilen `.plan` dosyaları açık `SimpleItem` `MAV_CMD_NAV_WAYPOINT` (`16`) komutları ve `MAV_CMD_DO_SET_CAM_TRIGG_DIST` (`206`) tetikleri içerir ve tüm `geoFence` verilerini korur; böylece QGC/PX4/ArduPilot düz tarama hattı üretmek yerine birebir engel kaçınma rotasını uçar.

**İçinde delik (hole) bulunan KML veya GeoJSON poligonları destekleniyor mu?**
Evet. Hem `load_kml` (`<innerBoundaryIs>`) hem `load_geojson` (iç halkalar) delikleri otomatik olarak engel (exclusion obstacle) olarak içe aktarır.

**İnternet bağlantısı veya harici CBS kütüphaneleri olmadan çalışır mı?**
Evet. Web uygulaması Leaflet ve ClipperLib'i yerel olarak içerir (çevrimdışı ızgara harita katmanıyla); Python kütüphanesi ise yalnızca `shapely>=2.0` bağımlılığıyla tamamen çevrimdışı çalışır.

## Dokümantasyon ve Atıf

- **Algoritma tanımı:** Ökmen Algoritması için [`ALGORITHM.md`](ALGORITHM.md) dosyasına bakın.
- **Akademik atıf:** [`CITATION.cff`](CITATION.cff) dosyasını veya GitHub üzerindeki **Cite this repository** butonunu kullanabilirsiniz.
- **Değişiklik günlüğü:** [`CHANGELOG.md`](CHANGELOG.md).

## Yerel Geliştirme ve Testler

```bash
# Web uygulamasını yerelde sun ve JavaScript testlerini çalıştır (Node.js 18+)
npm run serve
npm test

# Python + ROS 2 dönüştürücü testleri ve kod denetimi
pip install -e ".[dev]"
pytest -v python/tests ros2/survey_obstacle_planner_ros/test
ruff check python ros2/survey_obstacle_planner_ros

# Qt bağımsız saf C++20 kütüphanesini derle ve test et
cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release
cmake --build cpp/build -j
ctest --test-dir cpp/build --output-on-failure

# Saf Rust paketini test et
cargo test --manifest-path rust/Cargo.toml

# Saf C# / .NET Standard 2.0 kütüphanesini test et
dotnet test csharp/tests/SurveyObstaclePlanner.Tests/SurveyObstaclePlanner.Tests.csproj -c Release
```

## Katkıda Bulunma ve Destek

**Survey Engel Planlayıcı** projesine destek vermek isteyen herkes her zaman katkıda bulunabilir — hata bildirimleri, yeni özellik fikirleri, gerçek saha görev örnekleri, yeni dil çevirileri, dokümantasyon iyileştirmeleri ve her ölçekte Pull Request memnuniyetle karşılanır.

- **Issue Açma:** [Yeni Issue sayfasından](https://github.com/flavves/survey-obstacle-web/issues/new/choose) ihtiyacınıza uygun şablonu seçin: [Hata Bildirimi (Bug Report)](https://github.com/flavves/survey-obstacle-web/issues/new?template=bug_report.yml), [Özellik İsteği (Feature Request)](https://github.com/flavves/survey-obstacle-web/issues/new?template=feature_request.yml), [Çeviri / Dil İsteği](https://github.com/flavves/survey-obstacle-web/issues/new?template=translation_request.yml) veya [Soru / Yardım](https://github.com/flavves/survey-obstacle-web/issues/new?template=question.yml).
- **Pull Request (PR) Açma:** Fork, dal adlandırma, yerel testler (`npm test`, `pytest -v`, `ruff check python`), JS↔Python algoritma eşliği ve Conventional Commits standartları için [`CONTRIBUTING.md`](CONTRIBUTING.md) rehberini izleyin.
- **Çeviriye Katkıda Bulunma:** Tarayıcıdan doğrudan [Crowdin](https://crowdin.com/project/survey-obstacle-planner) üzerinden çevirin veya JSON PR gönderin — ayrıntılar için [`TRANSLATING.md`](TRANSLATING.md).
- **Destek ve Topluluk Politikaları:** [`SUPPORT.md`](SUPPORT.md) · [`CODE_OF_CONDUCT.md`](CODE_OF_CONDUCT.md) · [`SECURITY.md`](SECURITY.md).

## Üçüncü Parti Kütüphaneler

- [QGroundControl](https://github.com/mavlink/qgroundcontrol) — Apache-2.0 / GPL-3.0 çift lisans (temel tarama ızgarası üretimi `SurveyComplexItem` kodundan aktarılmıştır)
- [Shapely](https://shapely.readthedocs.io/) — BSD-3-Clause License (Python geometri motoru)
- [Clipper2](https://github.com/AngusJohnson/Clipper2) — Boost Software License 1.0 (saf C++20 ve C# geometri motoru)
- [clipper2-rust](https://crates.io/crates/clipper2-rust) — Boost Software License 1.0 (saf güvenli Rust geometri motoru)
- [Leaflet](https://leafletjs.com/) — BSD-2-Clause License (`vendor/leaflet.*`, web haritası)
- [clipper-lib](https://sourceforge.net/projects/jsclipper/) — Boost Software License 1.0 (`vendor/clipper.js`, tarayıcı/Node.js geometri motoru)

## Lisans

MIT — ayrıntılar için [LICENSE](LICENSE) dosyasına bakın.

### Yerel proje kayıtları (web)

Düzenlemeler tarayıcıdaki IndexedDB alanına kaydedilir. **Bu cihazdaki projeler** menüsünde ↻ ile işaretli son otomatik kaydı açabilir, **Kopya kaydet** ile kalıcı anlık görüntüler oluşturabilir veya düzenlenebilir bir `.survey.json` dosyası indirebilirsiniz. Otomatik kayıt yeni bir düzenlemede değişir. Tarayıcı verileri silinirse yerel kayıtlar da silinir. Ctrl+Z ve Ctrl+Y düzenlemeleri geri alır ve yineler.

### Fotoğraf kapsaması ve görev kontrolü (web ve JavaScript)

**Fotoğraf kapsaması** paneli her tarama girişinden başlayarak tetik mesafesine göre fotoğraf merkezlerini yerleştirir. Durarak çekimde planlanan durakları kullanır. Düz zemine dik bakan kameranın görüntü genişliği uçuş doğrultusuna dik kabul edilir. Harita etkin alanı örnekler, genişletilmiş engelleri dışarıda bırakır. Renkler fotoğraf sayısını gösterir. Kırmızı bölgeler tahmini boşluklardır. Seçili bataryanın kapsaması da tüm alan üzerinden hesaplanır.

**Boşlukları azalt** üç hat aralığını dener, daha küçük bir eksik alan bulursa ayarları günceller. Değişiklik geri alınabilir. Isı haritasında tüm çekimler hesaba katılır. 500'den fazla çerçeve olduğunda çizimler seyreltilir. 30.000 çekim üzerinde analiz yapılmaz.

Web arayüzü koordinatları, kesişen kenarları, tarama giriş ve çıkışlarını ve rotanın engellerle kesişimini kontrol eder. Arazi, gerçek kamera yönelimi, hava sahası veya araç dinamikleri doğrulanmaz. Uçuş öncesi görev dosyasını hedef yazılımda ayrıca kontrol edin.

### Çoklu alan, koridor ve rota karşılaştırma (v0.8.0)

Yeni görev araçları web uygulaması ve JavaScript/TypeScript paketindedir. Python, Rust, C++ ve C# paketleri ortak sürüm numarasını kullanır. Bu araçları henüz içermezler.

- **Çoklu alan ve koridor** panelinde **Alan ekle** ile ayrı parseller çizin. Ek alanların köşelerini sürükleyebilirsiniz. Geçişler tarama sınırlarının dışına çıkabilir. Geçilmemesi gereken bölgeleri engel olarak işaretleyin. Kamera alanlar arasındaki geçişlerde kapatılır.
- KML dosyasında etiket bulunmadığında ilk poligon alan, diğerleri engel kabul edilir. Tüm dış halkaları alan olarak okumak için içe aktarmadan önce ilgili seçeneği işaretleyin. İç halkalar engel olarak kalır. Düzenlenebilir tüm ayarları korumak için proje JSON dosyasını kullanın.
- **Koridor çiz** seçeneğinde tam genişliği girin, merkez hattını işaretleyin ve çizimi bitirin. Bu işlem mevcut tarama alanlarının yerine düzenlenebilir bir şerit koyar. Mevcut kalkış noktası ve engeller korunur. Başlangıç açısı en uzun parçaya paraleldir. Hatlar şerit sınırında kırpılır. Keskin virajlarda kapsama haritasını inceleyin.
- **Rotaları karşılaştır** mevcut açıyı ve 15° aralıklı açıları değerlendirir. Mesafe tabanlı kapsama eşiğini geçen ve en iyi örneklenmiş kapsamanın bir yüzde puanı içinde kalan seçenekleri kıyaslar. 20° ve üzeri yön değişimleri dönüş sayılır. Ek dönüş süresi sadece bu panelde kullanılır. Seyir ve dönüş gücünü watt cinsinden girerseniz tahmini Wh hesabı da gösterilir. Uygulanan rotada batarya sınırlarını yeniden kontrol edin.
