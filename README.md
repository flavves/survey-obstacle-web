# Engelden Kaçınan Survey Rota Planlayıcı

Tarayıcıda tamamen bağımsız çalışan (kurulum veya arka uç gerektirmeyen), İHA tarama (survey) alanlarındaki poligon ve dairesel engellerin etrafından güvenli ve optimize uçuş rotası üreten web uygulaması.

## Özellikler

- **Etkileşimli Harita Çizimi:** Tarama alanı poligonu, içbükey/dışbükey poligon engeller, dairesel engeller ve opsiyonel Home / RTL noktası çizme ve sürükleyerek düzenleme.
- **Canlı Parametre Kontrolü:** Hat açısı (`Grid Angle`), hat aralığı (`Spacing`), engel güvenlik payı (`Clearance`), dönüş payı (`Turnaround`), uçuş irtifası, giriş köşesi seçimi, 90° ikinci tarama (`Refly`), atlamalı hat (`Alternate Transects`), `Hover & Capture` ve `2-Opt` optimizasyon kontrolü.
- **Dışa / İçe Aktarma:**
  - **KML 2.2 (`.kml`)** — Tam uçuş çizgisi, tarama hatları, engel kaçınma bacakları, numaralı waypoint'ler, tarama poligonu ve engeller ayrı klasörlerde (Google Earth / QGIS / DJI Pilot uyumlu).
  - **QGroundControl `.plan`** — Waypoint'ler, kamera tetik komutları ve GeoFence engelleri dahil.
  - **GeoJSON (`.geojson`)** ve **KML Poligon İçe Aktarma**.
- **Harita Katmanları:** Uydu (Esri World Imagery), Sokak (OpenStreetMap) ve çevrimdışı koyu koordinat ızgarası.

## Algoritma Mimarisi

`planner.js` içinde kurulan boru hattı:

1. **WGS84 → Yerel NED Projeksiyonu:** Coğrafi koordinatlar referans köşeye göre yerel metre düzlemine taşınır.
2. **2D CSG Engel Birleştirme (`ClipperLib`):** Poligon engeller güvenlik payıyla (`clearance + 0.1 m`) miter olarak genişletilir; daire engeller `gridAngle`'a hizalı çevrel sekizgen (8 köşe) olarak modellenir ve tüm engeller `union` ile tek bir geometriye dönüştürülür.
3. **Parametrik Kırpma (`SurveyPathPlanner.clip`):** Tarama hatları `surveyArea \ obstacles` alanına, dönüş (turnaround) uzantıları `flightArea \ obstacles` alanına göre kırpılır.
4. **Görünürlük Grafı + Dijkstra (`shortestPath`):** Serbest uçuş alanının köşeleri üzerinde tembel (lazy) kurulan görünürlük grafı ile segmentler arasında garantili en kısa engelsiz geçiş rotaları hesaplanır.
5. **Sınırlı 2-Opt (`optimizeOrder`):** Öklid alt-sınır budamalı ve mesafe önbellekli 2-opt terslemeleriyle gereksiz engel dolaşmaları azaltılır.
6. **Yaklaşma & Eve Dönüş (Home / RTL):** Home noktası ile tarama giriş/çıkışı arasındaki geçiş bacakları da aynı görünürlük grafıyla engellerin etrafından yönlendirilir.

## Yerel Çalıştırma ve Testler

Herhangi bir derleme adımı yoktur. Doğrudan `index.html` dosyasını tarayıcıda açabilir veya yerel sunucu başlatabilirsiniz:

```bash
npm run serve
# Tarayıcıda: http://localhost:8080/
```

Algoritma birim testlerini çalıştırmak için (Node.js 18+):

```bash
npm test
```

## GitHub Pages (`github.io`) Üzerinde Yayınlama

1. GitHub'da yeni bir depo oluşturun (örneğin `survey-obstacle-web`).
2. Bu klasörden uzak depoyu ekleyip `main` dalını gönderin:

```bash
git remote add origin https://github.com/<KULLANICI_ADINIZ>/survey-obstacle-web.git
git push -u origin main
```

3. GitHub depo sayfasında **Settings → Pages** bölümüne gidin:
   - **Source:** `Deploy from a branch`
   - **Branch:** `main` / `/ (root)` seçip **Save** butonuna basın.
4. Birkaç dakika içinde siteniz `https://<KULLANICI_ADINIZ>.github.io/survey-obstacle-web/` adresinde yayında olacaktır.

## Üçüncü Parti Kütüphaneler

- [Leaflet](https://leafletjs.com/) — BSD-2-Clause License (`vendor/leaflet.*`)
- [clipper-lib](https://sourceforge.net/projects/jsclipper/) — Boost Software License 1.0 (`vendor/clipper.js`)
