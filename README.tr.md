# Survey Engel Planlayıcı

[English](README.md) | **Türkçe**

Kurulum, sunucu veya masaüstü yer kontrol istasyonu gerektirmeden tarayıcıda çalışan; İHA tarama (survey) alanlarındaki poligon ve dairesel engellerin etrafından güvenli ve optimize uçuş rotası üreten web uygulaması.

## Özellikler

- **Etkileşimli Harita Çizimi ve Düzenleme:** Tarama alanı poligonu, içbükey veya dışbükey poligon engeller, dairesel engeller ve opsiyonel Home / RTL noktası ekleyin. Herhangi bir engele tıklayıp sürükleyerek yerini anlık değiştirin; köşeleri sürükleyerek şekillendirin, kenar orta noktalarına tıklayarak yeni köşe ekleyin veya sağ tıkla köşe silin.
- **Canlı Sürüş / Uçuş Simülasyonu:** Aracın hangi noktaya hangi açıyla ve hangi fazda (Tarama, Engel Kaçınma, Dönüş, Yaklaşma, RTL, Hover & Capture) gittiğini canlı izleyin; `1×–10×` hız seçimi, nokta nokta ileri/geri adım, zaman çizelgesi kaydırma çubuğu, tamamlanan rota izi, hedef nokta halkası ve aracı takip etme modu içerir.
- **Canlı Görev Kontrolleri:** Hat açısı (`Grid Angle`), hat aralığı (`Spacing`), engel güvenlik payı (`Clearance`), dış tarama alanı içeri küçültme payı (genel veya tıklanan köşeye özel küçültme/büyütme), dönüş payı (`Turnaround`), uçuş irtifası, giriş köşesi (veya poligonun herhangi bir köşesine tıklayarak sürüşü doğrudan o köşeden başlatma), 90° çapraz ikinci tarama (`Refly`), atlamalı hatlar (`Alternate Transects`), `Hover & Capture` modu ve `2-Opt` rota kısaltmasını anlık görsel geri bildirimle ayarlayın.
- **İçe ve Dışa Aktarma:**
  - **KML 2.2 (`.kml`):** Tam uçuş rotası, aktif tarama hatları, engel kaçınma bacakları, numaralı waypoint'ler, tarama alanı ve engelleri ayrı klasörlerde dışa aktarır (Google Earth, QGIS, DJI Pilot ve GCS araçlarıyla uyumlu).
  - **QGroundControl (`.plan`):** MAVLink navigasyon waypoint'leri, kamera tetik komutları ve GeoFence engellerini içerir.
  - **GeoJSON (`.geojson`)** ve **KML Poligon İçe Aktarma** (mevcut `.kml` sınır dosyasını doğrudan haritaya yükleyin).
- **Çift Dil Desteği (`EN` / `TR`):** Üst başlıktan tek tıkla İngilizce ve Türkçe arasında geçiş yapılabilir; seçim tarayıcıda saklanır.
- **Harita Katmanları:** Uydu görüntüsü (Esri World Imagery), Sokak haritası (OpenStreetMap) ve çevrimdışı koyu koordinat ızgarası.

## Nasıl Kullanılır?

1. **Tarama Alanını Belirleyin:** Hazır senaryolardan birini seçin, mevcut bir `.kml` poligonu yükleyin ya da araç çubuğundan **Tarama Alanı** ile haritada kendi sınırınızı çizin.
2. **Engelleri Ekleyin:** **Poligon Engel** veya **Daire Engel** araçlarıyla yapı, ağaç, direk gibi uçulmayacak bölgeleri işaretleyin. İsterseniz **Home** noktası ekleyerek kalkış ve eve dönüş bacaklarının da engellerden kaçınmasını sağlayın.
3. **Parametreleri Ayarlayın:** Yan panelden hat açısı, hat aralığı, güvenlik payı (varsayılan `2.0 m`), dönüş payı, uçuş irtifası ve giriş köşesini seçin.
4. **Rotayı İndirin:** Görev adını girip **KML İndir (`.kml`)**, **QGC `.plan`** veya **GeoJSON** butonuna tıklayın.

## Algoritma Özeti

Tüm geometri ve rota hesaplamaları tarayıcı içinde `planner.js` tarafından yürütülür:

1. **WGS84 → Yerel NED Projeksiyonu:** Coğrafi koordinatlar yerel metrik düzleme taşınır.
2. **2D CSG Engel Genişletme (`ClipperLib`):** Poligon engeller miter birleşimle (`clearance + 0.1 m`) dışa genişletilir; daire engeller uçuş açısına hizalı çevrel sekizgen (`8` kenar) olarak modellenir ve örtüşen tüm engeller `union` ile tek bir bölgeye birleştirilir.
3. **Parametrik Kırpma (`SurveyPathPlanner.clip`):** Tarama hatları `surveyArea \ obstacles` alanına, dönüş uzantıları `flightArea \ obstacles` alanına göre kırpılır; içbükey şekiller, çoklu engeller ve çakışık kenarlar eksiksiz işlenir.
4. **Görünürlük Grafı + Dijkstra (`shortestPath`):** Serbest uçuş alanının köşeleri üzerinde tembel (lazy) kurulan görünürlük grafı ile ardışık segmentler arasında garantili en kısa engelsiz geçiş yolu bulunur.
5. **Sınırlı 2-Opt Optimizasyonu (`optimizeOrder`):** Mesafe önbelleği ve Öklid alt-sınır budamasıyla kırpılmış segmentleri yeniden sıralayarak kapsama alanını ve giriş/çıkış noktalarını korurken gereksiz engel dolaşmalarını azaltır.
6. **Yaklaşma & Eve Dönüş (RTL) Yönlendirmesi:** Home noktası ile tarama giriş/çıkışı arasındaki geçişler de aynı görünürlük planlayıcısı ile engellerin etrafından dolaştırılır.

## Yerel Çalıştırma ve Testler

Herhangi bir derleme adımı gerekmez — `index.html` dosyasını doğrudan tarayıcıda açabilir veya klasörü yerel olarak sunabilirsiniz:

```bash
npm run serve
```

Otomatik algoritma test paketini çalıştırmak için (Node.js 18+):

```bash
npm test
```

## Üçüncü Parti Kütüphaneler

- [Leaflet](https://leafletjs.com/) — BSD-2-Clause License (`vendor/leaflet.*`)
- [clipper-lib](https://sourceforge.net/projects/jsclipper/) — Boost Software License 1.0 (`vendor/clipper.js`)

## Lisans

MIT — ayrıntılar için [LICENSE](LICENSE) dosyasına bakın.
