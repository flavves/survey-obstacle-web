# Survey Engel Planlayıcı

[English](README.md) | **Türkçe**

Hem **tarayıcı tabanlı web uygulaması** ([Canlı Uygulama](https://flavves.github.io/survey-obstacle-web/)) hem de **Python kütüphanesi & CLI** (`survey-obstacle-planner`) olarak kullanılabilen, İHA tarama (survey) alanlarındaki engellerin etrafından güvenli ve optimize uçuş rotası üreten planlayıcı.

Tarama alanınızı ve engellerinizi dünyanın kabul ettiği standart formatlarda (QGroundControl `.plan`, KML, GeoJSON, MAVLink WPL 110) hazırlayın; API veya komut satırıyla engelden kaçınan rotayı hesaplayın ve otopilotunuzun ya da CBS aracınızın istediği standart formatta geri alın.

## Desteklenen Formatlar

| Format | Format Adı | Uzantı | Girdi | Çıktı |
| --- | --- | --- | :---: | :---: |
| **QGroundControl Görevi** | `plan`, `qgc` | `.plan` | Evet | Evet |
| **KML 2.2** (Google Earth / QGIS / DJI) | `kml` | `.kml` | Evet | Evet |
| **GeoJSON** (RFC 7946) | `geojson`, `json` | `.geojson` | Evet | Evet |
| **MAVLink Waypoints** (`QGC WPL 110`) | `waypoints`, `wpl`, `mavlink` | `.waypoints` | Evet | Evet |
| **GPX 1.1** | `gpx` | `.gpx` | — | Evet |
| **CSV** | `csv` | `.csv` | — | Evet |

## Python Kütüphanesi ve CLI

### Kurulum

```bash
pip install survey-obstacle-planner
```

### Hızlı Başlangıç — Standart Görev Dosyasını Düzenleme ve Format Dönüştürme

QGroundControl `.plan`, `.kml`, `.geojson` veya `.waypoints` dosyasını verip engelden kaçınan rotayı istediğiniz formatta alın:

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
- **Canlı Görev Kontrolleri:** Hat açısı, hat aralığı, engel güvenlik payı, dönüş payı, uçuş irtifası, giriş köşesi, 90° çapraz ikinci tarama, atlamalı hatlar, `Hover & Capture` modu ve `2-Opt` rota kısaltmasını anlık görsel geri bildirimle ayarlayın.
- **İçe ve Dışa Aktarma:** KML 2.2 (`.kml`), QGroundControl (`.plan`) veya GeoJSON (`.geojson`) indirin; mevcut `.kml` poligonlarını doğrudan haritaya yükleyin.
- **Çift Dil Desteği (`EN` / `TR`)** ve **Harita Katmanları** (Uydu, OpenStreetMap, Çevrimdışı Koyu Izgara).

## Algoritma Özeti

Hem tarayıcı motoru (`planner.js`) hem de Python kütüphanesi (`survey_obstacle_planner`) birebir aynı deterministik algoritmayı çalıştırır:

1. **WGS84 → Yerel NED Projeksiyonu:** Coğrafi koordinatlar yerel metrik düzleme taşınır.
2. **2D CSG Engel Genişletme:** Poligon engeller miter birleşimle (`clearance + 0.1 m`) dışa genişletilir; daire engeller uçuş açısına hizalı çevrel sekizgen (`8` kenar) olarak modellenir ve örtüşen tüm engeller tek bir bölgede birleştirilir (JS tarafında `ClipperLib`, Python tarafında `Shapely`).
3. **Alan Küçültme ve Köşe Bazlı Pay:** Dış poligonun tüm kenarlarını eşit içeri alma veya tekil köşeleri açıortay normali boyunca küçültme/büyütme (kendini kesen ters düğüm korumalı).
4. **Parametrik Kırpma (`SurveyPathPlanner.clip`):** Tarama hatları `surveyArea \ obstacles` alanına, dönüş uzantıları `flightArea \ obstacles` alanına göre kırpılır.
5. **Görünürlük Grafı + Dijkstra (`shortest_path`):** Serbest uçuş alanının köşeleri üzerinde tembel (lazy) kurulan görünürlük grafı ile ardışık segmentler arasında garantili en kısa engelsiz geçiş yolu bulunur.
6. **Sınırlı 2-Opt Optimizasyonu (`optimize_order`):** Mesafe önbelleği ve Öklid alt-sınır budamasıyla kırpılmış segmentleri yeniden sıralayarak gereksiz engel dolaşmalarını azaltır.
7. **Yaklaşma & Eve Dönüş (RTL) Yönlendirmesi:** Home noktası ile tarama giriş/çıkışı arasındaki geçişler de aynı görünürlük planlayıcısı ile engellerin etrafından dolaştırılır.

## Yerel Geliştirme ve Testler

Web uygulamasını yerel olarak sunmak için:

```bash
npm run serve
```

JavaScript test paketi (Node.js 18+):

```bash
npm test
```

Python kütüphanesi testleri ve kod denetimi:

```bash
pip install -e ".[dev]"
pytest -v
ruff check python
```

## Üçüncü Parti Kütüphaneler

- [Shapely](https://shapely.readthedocs.io/) — BSD-3-Clause License (Python geometri motoru)
- [Leaflet](https://leafletjs.com/) — BSD-2-Clause License (`vendor/leaflet.*`, web haritası)
- [clipper-lib](https://sourceforge.net/projects/jsclipper/) — Boost Software License 1.0 (`vendor/clipper.js`, tarayıcı geometri motoru)

## Lisans

MIT — ayrıntılar için [LICENSE](LICENSE) dosyasına bakın.
