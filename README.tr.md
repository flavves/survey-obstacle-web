# Survey Engel Planlayıcı

[![PyPI sürümü](https://img.shields.io/pypi/v/survey-obstacle-planner.svg)](https://pypi.org/project/survey-obstacle-planner/)
[![Python sürümleri](https://img.shields.io/pypi/pyversions/survey-obstacle-planner.svg)](https://pypi.org/project/survey-obstacle-planner/)
[![Canlı Web Uygulaması](https://img.shields.io/badge/Canl%C4%B1%20Uygulama-GitHub%20Pages-22c55e)](https://flavves.github.io/survey-obstacle-web/)
[![Testler](https://github.com/flavves/survey-obstacle-web/actions/workflows/test.yml/badge.svg)](https://github.com/flavves/survey-obstacle-web/actions/workflows/test.yml)
[![Lisans: MIT](https://img.shields.io/badge/License-MIT-facc15.svg)](LICENSE)

[English](README.md) | **Türkçe** | [Canlı Web Uygulaması](https://flavves.github.io/survey-obstacle-web/) | [PyPI](https://pypi.org/project/survey-obstacle-planner/) | [Katkıda Bulun](CONTRIBUTING.md) | [Çeviriye Katkıda Bulun](TRANSLATING.md) | [LLM Referansı (`llms.txt`)](https://flavves.github.io/survey-obstacle-web/llms.txt)

![Survey Engel Planlayıcı — engelden kaçınan İHA tarama hatları, güvenlik payları ve kaçınma bacakları](https://flavves.github.io/survey-obstacle-web/og-preview.png)

Hem **tarayıcı tabanlı web uygulaması** ([flavves.github.io/survey-obstacle-web](https://flavves.github.io/survey-obstacle-web/)) hem de **Python kütüphanesi & CLI** (`survey-obstacle-planner`) olarak kullanılabilen, İHA tarama (survey) alanlarındaki poligon ve dairesel engellerin etrafından güvenli ve en kısa uçuş rotası üreten açık kaynak planlayıcı.

Tarama alanınızı ve engellerinizi dünyanın kabul ettiği standart formatlarda (**QGroundControl `.plan`**, **KML 2.2**, **GeoJSON**, **MAVLink WPL 110**) hazırlayın; API, CLI veya tarayıcı üzerinden engelden kaçınan rotayı otomatik en uygun açıyla hesaplayın ve **PX4**, **ArduPilot**, **QGroundControl**, **Mission Planner**, **QGIS**, **Google Earth** ya da **DJI** iş akışlarınıza uygun formatta dışa aktarın.

## Neden Survey Engel Planlayıcı?

- **Otomatik GeoFence Engel Kaçınma:** İçbükey/dışbükey poligon engeller ve dairesel yasaklı bölgeler etrafında ayarlanabilir güvenlik payıyla tarama hatlarını kırpar, geçişleri engellerin içinden değil güvenli kenarlarından dolaştırır.
- **Otomatik En Uygun Açı & 2-Opt Kısaltma:** Poligon ve engel kenar açılarını `1°` ince aramayla tarar, sınırlı `2-Opt` sıralamasıyla toplam uçuş mesafesini ve batarya tüketimini en aza indirir.
- **Alan Küçültme & Köşe Bazlı Kontrol:** Dış tarama sınırını eşit miktarda içeri daraltın, istediğiniz köşeyi ayrı küçültüp büyütün, başlangıç köşesini seçin veya tek tıkla kaldırın.
- **Otopilot Uyumlu Kamera Tetikleri:** Tarama girişinde (`SURVEY_ENTRY`) `MAV_CMD_DO_SET_CAM_TRIGG_DIST` (`206`) açar, çıkışta (`SURVEY_EXIT`) ve engel dolaşma bacaklarında kapatır.
- **Hafif ve Deterministik:** Tarayıcıdaki JavaScript motoru (`planner.js`) ile Python kütüphanesi (`shapely>=2.0` tek bağımlılık; `pyproj`/GDAL/Qt gerektirmez) birebir aynı sonucu üretir.

## Desteklenen Formatlar

| Format | Format Adı | Uzantı | Girdi | Çıktı |
| --- | --- | --- | :---: | :---: |
| **QGroundControl Görevi** | `plan`, `qgc` | `.plan` | Evet | Evet |
| **KML 2.2** (Google Earth / QGIS / DJI) | `kml` | `.kml` | Evet (delikli poligon dahil) | Evet |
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

# Başlangıç köşesi seçimini kaldırıp en optimize rotayı üretme / engelden kaçınmadan dönüştürme
survey-obstacle-planner route tarla.plan -o optimize.plan --clear-start-vertex --auto-optimize
survey-obstacle-planner convert tarla.plan -o onizleme.geojson --no-reroute
```

## Web Uygulaması

Kurulum veya sunucu gerektirmeden doğrudan tarayıcınızdan **[flavves.github.io/survey-obstacle-web](https://flavves.github.io/survey-obstacle-web/)** adresini kullanabilirsiniz:

- **Etkileşimli Harita Çizimi ve Düzenleme:** Tarama alanı poligonu, içbükey veya dışbükey poligon engeller, dairesel engeller ve opsiyonel Home / RTL noktası ekleyin. Herhangi bir engele tıklayıp sürükleyerek yerini anlık değiştirin; köşeleri sürükleyerek şekillendirin, kenar orta noktalarına tıklayarak yeni köşe ekleyin veya sağ tıkla köşe silin.
- **Tek Tıkla En Optimize Rota:** **En Optimize Rotayı Oluştur** butonuna bastığınızda algoritma en kısa toplam uçuş mesafesini veren hat açısını ve giriş köşesini otomatik bulup uygular; herhangi bir parametreyi değiştirdiğinizde pasife düşer ve tekrar bastığınızda yeniden en optimize rotayı oluşturur.
- **Alan Küçültme, Köşe Payı ve Başlangıç Köşesi:** Dış tarama alanını tüm kenarlardan eşit miktarda içeri küçültün, herhangi bir köşeye tıklayıp yalnızca o köşeyi ek küçültün/büyütün, sürüşü doğrudan o köşeden başlatın veya tek tıkla başlangıç seçimini kaldırın.
- **Canlı Sürüş / Uçuş Simülasyonu:** Aracın hangi noktaya hangi açıyla ve hangi fazda (Tarama, Engel Kaçınma, Dönüş, Yaklaşma, RTL, Hover & Capture) gittiğini canlı izleyin; `1×–10×` hız seçimi, nokta nokta ileri/geri adım, zaman çizelgesi kaydırma çubuğu ve aracı takip etme modu içerir.
- **İçe ve Dışa Aktarma:** KML 2.2 (`.kml`), QGroundControl (`.plan`) veya GeoJSON (`.geojson`) indirin; mevcut `.kml` poligonlarını doğrudan haritaya yükleyin.
- **Yerleşik Görsel Rehber & 6 Dil Desteği (`EN` · `TR` · `ES` · `FR` · `AZ` · `DE`):** Üst başlıktaki **Nasıl Kullanılır?** butonuyla adım adım görselli rehberi açın; İngilizce, Türkçe, İspanyolca, Fransızca, Azerbaycanca ve Almanca arasında geçiş yapın ([Crowdin / Weblate ile yeni dil ekleme desteği](TRANSLATING.md)); Uydu, OpenStreetMap ve Çevrimdışı Koyu Izgara katmanları arasında geçiş yapın.

### Görsel Kullanım Rehberi (Adım Adım Demo)

#### 1. Tarama Alanı Çizimi ve Engel Kaçınma Genel Görünümü
Tarama alanını çizin, poligon veya dairesel engeller ekleyin, herhangi bir engeli sürükleyip yerini değiştirin; sarı tarama hatları ile mavi engel kaçınma bacakları anlık güncellenir.

![Tarama alanı, engeller ve engelden kaçınan rota genel görünümü](https://flavves.github.io/survey-obstacle-web/assets/demos/demo-overview.png)

#### 2. Tek Tıkla En Optimize Rota (`En Optimize Rotayı Oluştur`)
**En Optimize Rotayı Oluştur** butonuna bastığınızda en kısa toplam uçuş mesafesini veren hat açısı otomatik bulunur. Herhangi bir değer değiştirildiğinde buton pasife düşer; tekrar bastığınızda en optimize rotaya geri döner.

![En Optimize Rotayı Oluştur butonunun en kısa açıyı bulmasını ve manuel değişiklikte pasife düşmesini gösteren animasyonlu demo](https://flavves.github.io/survey-obstacle-web/assets/demos/demo-auto-optimize.gif)

#### 3. Alan Küçültme, Köşe Bazlı Pay ve Başlangıç Seçimini Kaldırma
**Alan Küçültme Payı** ile tüm sınırı içeri daraltın, numaralı bir köşeye tıklayıp sürüşü doğrudan o köşeden başlatın ve o köşeyi ayrı küçültüp büyütün; **Seçimi Kaldır** düğmesiyle başlangıç köşesini istediğiniz an temizleyin.

![Alan küçültme, köşe bazlı küçültme/büyütme ve başlangıç köşesi seçimini kaldırma animasyonlu demosu](https://flavves.github.io/survey-obstacle-web/assets/demos/demo-corner-controls.gif)

#### 4. Canlı Uçuş / Sürüş Simülasyonu
Alt çubuktan **Simülasyon** butonuna basarak aracın Yaklaşma, Tarama, Engel Kaçınma ve Eve Dönüş (RTL) fazlarındaki hareketini `1×–10×` hızda veya zaman çubuğuyla adım adım izleyip ardından rotayı indirin.

![U-şekilli ve dairesel engeller etrafında canlı İHA sürüş simülasyonu animasyonlu demosu](https://flavves.github.io/survey-obstacle-web/assets/demos/demo-simulation.gif)

## Algoritma Özeti & Karşılaştırma Ölçümleri

Hem tarayıcı motoru (`planner.js`) hem de Python kütüphanesi (`survey_obstacle_planner`) birebir aynı deterministik algoritmayı çalıştırır:

1. **WGS84 → Yerel NED Projeksiyonu:** Coğrafi koordinatlar elipsoidal yerel metrik düzleme taşınır.
2. **2D CSG Engel Genişletme:** Poligon engeller miter birleşimle (`clearance + 0.1 m`) dışa genişletilir; daire engeller uçuş açısına hizalı çevrel sekizgen (`8` kenar) olarak modellenir ve örtüşen tüm engeller tek bir bölgede birleştirilir (JS tarafında `ClipperLib`, Python tarafında `Shapely`).
3. **Alan Küçültme ve Köşe Bazlı Pay:** Dış poligonun tüm kenarlarını eşit içeri alma veya tekil köşeleri açıortay normali boyunca küçültme/büyütme (kendini kesen ters düğüm korumalı).
4. **Parametrik Kırpma (`SurveyPathPlanner.clip`):** Tarama hatları `surveyArea \ obstacles` alanına, dönüş uzantıları `flightArea \ obstacles` alanına göre kırpılır.
5. **Görünürlük Grafı + Dijkstra (`shortest_path`):** Serbest uçuş alanının köşeleri üzerinde tembel (lazy) kurulan görünürlük grafı ile ardışık segmentler arasında garantili en kısa engelsiz geçiş yolu bulunur.
6. **Sınırlı 2-Opt Optimizasyonu (`optimize_order`):** Mesafe önbelleği ve Öklid alt-sınır budamasıyla kırpılmış segmentleri yeniden sıralayarak gereksiz engel dolaşmalarını azaltır.
7. **Otomatik Açı Optimizasyonu & Home/RTL Yönlendirmesi:** Kenar doğrultuları ve `1°` ince aramayla en kısa uçuş açısını bulur; Home giriş/çıkış bacaklarını aynı görünürlük grafıyla engellerden dolaştırır.

| Kıyaslama Senaryosu | JavaScript (`planner.js`) | Python (`survey_obstacle_planner`) |
| --- | --- | --- |
| 100×100 m kare + 80×20 m merkez bariyer (`spacing=10 m`, `clearance=2 m`, 2-Opt) | `1092.5 m` toplam · `806.4 m` tarama · **-%24.3** tasarruf (`40 WP`) | `1092.5 m` toplam · `806.4 m` tarama · **-%24.3** tasarruf (`40 WP`) |
| 250×180 m tarla + depo + 22 m ağaç dairesi + Home (`auto_optimize=True`) | `84°` en uygun · `2485.1 m` (**-697.8 m / -%21.9**, ~`105 ms`) | `84°` en uygun · `2485.1 m` (**-697.8 m / -%21.9**, `38` aday) |

## Sık Sorulan Sorular

**QGroundControl `.plan` dışa aktarımı engel kaçınma rotalarını nasıl korur?**
Üretilen `.plan` dosyaları açık `SimpleItem` `MAV_CMD_NAV_WAYPOINT` (`16`) komutları ve `MAV_CMD_DO_SET_CAM_TRIGG_DIST` (`206`) tetikleri içerir ve tüm `geoFence` verilerini korur; böylece QGC/PX4/ArduPilot düz tarama hattı üretmek yerine birebir engel kaçınma rotasını uçar.

**İçinde delik (hole) bulunan KML veya GeoJSON poligonları destekleniyor mu?**
Evet. Hem `load_kml` (`<innerBoundaryIs>`) hem `load_geojson` (iç halkalar) delikleri otomatik olarak engel (exclusion obstacle) olarak içe aktarır.

**İnternet bağlantısı veya harici CBS kütüphaneleri olmadan çalışır mı?**
Evet. Web uygulaması Leaflet ve ClipperLib'i yerel olarak içerir (çevrimdışı ızgara harita katmanıyla); Python kütüphanesi ise yalnızca `shapely>=2.0` bağımlılığıyla tamamen çevrimdışı çalışır.

## AI Ajanları, Dokümantasyon ve Atıf

- **LLM uyumlu dokümantasyon:** Yapay zeka araçları ve ajanlar için özet ve tam API referansı [`llms.txt`](https://flavves.github.io/survey-obstacle-web/llms.txt) ile [`llms-full.txt`](https://flavves.github.io/survey-obstacle-web/llms-full.txt) adreslerinde sunulur.
- **Akademik atıf:** [`CITATION.cff`](CITATION.cff) dosyasını veya GitHub üzerindeki **Cite this repository** butonunu kullanabilirsiniz.
- **Değişiklik günlüğü:** [`CHANGELOG.md`](CHANGELOG.md).

## Yerel Geliştirme ve Testler

```bash
# Web uygulamasını yerelde sun ve JavaScript testlerini çalıştır (Node.js 18+)
npm run serve
npm test

# Python kütüphanesini geliştirme modunda kur ve test / kod denetimi çalıştır
pip install -e ".[dev]"
pytest -v
ruff check python
```

## Katkıda Bulunma ve Destek

**Survey Engel Planlayıcı** projesine destek vermek isteyen herkes her zaman katkıda bulunabilir — hata bildirimleri, yeni özellik fikirleri, gerçek saha görev örnekleri, yeni dil çevirileri, dokümantasyon iyileştirmeleri ve her ölçekte Pull Request memnuniyetle karşılanır.

- **Issue Açma:** [Yeni Issue sayfasından](https://github.com/flavves/survey-obstacle-web/issues/new/choose) ihtiyacınıza uygun şablonu seçin: [Hata Bildirimi (Bug Report)](https://github.com/flavves/survey-obstacle-web/issues/new?template=bug_report.yml), [Özellik İsteği (Feature Request)](https://github.com/flavves/survey-obstacle-web/issues/new?template=feature_request.yml), [Çeviri / Dil İsteği](https://github.com/flavves/survey-obstacle-web/issues/new?template=translation_request.yml) veya [Soru / Yardım](https://github.com/flavves/survey-obstacle-web/issues/new?template=question.yml).
- **Pull Request (PR) Açma:** Fork, dal adlandırma, yerel testler (`npm test`, `pytest -v`, `ruff check python`), JS↔Python algoritma eşliği ve Conventional Commits standartları için [`CONTRIBUTING.md`](CONTRIBUTING.md) rehberini izleyin.
- **Çeviriye Katkıda Bulunma:** JSON PR, Crowdin veya Hosted Weblate ile yeni dil eklemek / çeviri düzeltmek için [`TRANSLATING.md`](TRANSLATING.md) dosyasına bakın.
- **Destek ve Topluluk Politikaları:** [`SUPPORT.md`](SUPPORT.md) · [`CODE_OF_CONDUCT.md`](CODE_OF_CONDUCT.md) · [`SECURITY.md`](SECURITY.md).

## Üçüncü Parti Kütüphaneler

- [Shapely](https://shapely.readthedocs.io/) — BSD-3-Clause License (Python geometri motoru)
- [Leaflet](https://leafletjs.com/) — BSD-2-Clause License (`vendor/leaflet.*`, web haritası)
- [clipper-lib](https://sourceforge.net/projects/jsclipper/) — Boost Software License 1.0 (`vendor/clipper.js`, tarayıcı geometri motoru)

## Lisans

MIT — ayrıntılar için [LICENSE](LICENSE) dosyasına bakın.
