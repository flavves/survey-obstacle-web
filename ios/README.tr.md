# Survey Planner • iPhone Uygulaması (`ios/`)

[English](README.md) | **Türkçe**

Türkçe iPhone uygulaması **iOS 17 ve üzerini** hedefler. SwiftUI ile ekranlar, MapKit ile harita, Core Location ile isteğe bağlı konum ve JavaScriptCore ile çevrimdışı rota hesabı sağlanır. Planlayıcı, ana depodaki v0.8.0 JavaScript motorunu (`planner.js` + `ClipperLib`) doğrudan cihaz içinde çalıştırır. Harita uydu görüntülerinin yüklenmesi için ağ bağlantısı gerekebilir.

## İlk Görev

1. Uygulama ilk açılışta iki engelli bir örnek tarla gösterir. Üstte görev adına dokunun. **Yeni görev** ile temiz bir harita oluşturun veya **KML veya proje aç** ile Dosyalar’dan içe aktarın.
2. Konum düğmesi haritayı konumunuza taşır. Kalkış noktasını ayrıca **Kalkış** aracıyla işaretleyin.
3. **Alan** ile köşeleri haritada işaretleyin. **Bitir** ile poligonu kapatın. **Ek alan** bağımsız parseller ekler. **Koridor** seçili genişlikte bir merkez hattı çevresinde yeni tarama alanı oluşturur. Alanı veya koridoru yeniden çizdiğinizde eski engeller ve kalkış noktası korunur.
4. **Engel** ile poligon çizin. **Daire** için önce merkezine, sonra çember üzerine dokunun. Üst çubukta geri alma ve yineleme bulunur.
5. Sol alttaki ayarlar simgesinden irtifa, hız, hat aralığı, tetik mesafesi, dur-çek, atlamalı hatlar, kamera, batarya ve DJI profilini düzenleyin. Kamera bindirmelerinden hat aralığı hesaplamak için ilgili düğmeye, ardından **Uygula** seçeneğine dokunun.
6. **En iyi açı** mesafe optimizasyonunu çalıştırır. Grafik simgesinden tahmini kapsamayı, fotoğraf sayısını, süreyi ve alternatif rotaları inceleyin. Sarı çizgiler taramayı, turkuaz kesikli çizgiler geçişleri gösterir.
7. Sağ üstten proje (`.survey.json`), QGC (`.plan`), DJI (`.kmz`), KML veya GeoJSON dosyası paylaşın. Birden çok bataryada KMZ birden çok hat içerir; diğer biçimler batarya başına ayrı dosyalar içeren ZIP olarak verilir.

Son düzenleme uygulama alanına otomatik kaydedilir. Saklamak istediğiniz projeleri ayrıca `.survey.json` olarak paylaşın. Web planlayıcının `survey-planner/1` proje biçimi desteklenir (dosya sınırı 4 MB). KML’de ilk alan dışındaki etiketsiz poligonlar ile iç halkalar engel olarak alınır; planlayıcının etiketlediği ek alanlar korunur ve KML açıldığında kalkış noktası sıfırlanır.

## Linux ve `xtool`

Swift 6, `xtool` ve Darwin SDK kurulu bir sistemde `ios/` dizininde çalıştırın:

```bash
./scripts/check-env.sh
./scripts/test.sh
./scripts/build.sh
./scripts/simulator.sh
```

- `xtool/SurveyPlanner.ipa` imzasız `arm64` cihaz paketidir (doğrudan telefona kurulamaz).
- `dist/SurveyPlanner-Simulator-arm64.zip` Apple Silicon Mac üzerinde iPhone simülatörüne yönelik `.app` içerir.
- Fiziksel telefon için `xtool auth login` oturumu ve USB eşleştirmesi hazırsa `./scripts/device.sh` imzalama ve kurulumu başlatır.
- Swift testlerine ek olarak Linux’ta sistem Python’unda `PyGObject` ve `JavaScriptCore GTK (4.0/4.1)` varsa motor entegrasyonu, dört dışa aktarma formatı, rota karşılaştırması ve KML gidiş-dönüş testi çalışır.

## Mac (Xcode ve Simülatör)

Mac’te Xcode ve XcodeGen kuruluysa:

```bash
./scripts/xcode.sh
open SimWrapper/SurveyPhone.xcodeproj
```

`SurveyPhone` şemasını ve iPhone simülatörünü seçin. Cihaz derlemesi için **Signing & Capabilities** altında kendi takımınızı ve uygulama kimliğinizi seçebilirsiniz (`SimWrapper/Config/Release.xcconfig` yerelde `Automatic` imzaya ayarlıdır).

## Public Repo CI ve TestFlight Secrets Yönetimi

Bu repo herkese açık (public) olduğu için iOS otomasyonu güvenlik ve kaynak tasarrufu ilkelerine göre ayrılmıştır:

- **PR'larda iPhone derlemesi çalışmaz:** Ne `.github/workflows/ios-release.yml` ne de `.github/workflows/ios-test.yml` `pull_request` ile tetiklenir. Böylece dış PR'lar macOS dakikası harcamaz, gereksiz büyük artifact üretmez ve gizli anahtarlara asla erişemez.
- **Hafif Linux çekirdek testi (`ios-test.yml`):** Yalnızca `main` dalında `ios/`, `planner.js`, `vendor/clipper.js` veya `locales/bundle.js` değiştiğinde (ya da elle tetiklendiğinde) `ubuntu-latest` üzerinde `SurveyCore` + JavaScriptCore testlerini çalıştırır.
- **İsteğe bağlı / etiketli iOS derlemesi (`ios-release.yml`):** Yalnızca şu durumlarda çalışır:
  - **Actions → iOS Build & TestFlight → Run workflow** (varsayılan olarak gizli anahtar gerektirmeyen **imzasız Simülatör** derlemesi üretir, artifact 14 gün saklanır).
  - **`ios-v*` etiketi** gönderildiğinde (`git tag ios-v0.1.0 && git push origin ios-v0.1.0`) veya `upload_testflight=true` seçildiğinde, yalnızca ana repoda (`flavves/survey-obstacle-web`) ve **`ios-release` GitHub Environment** koruması altında imzalayıp TestFlight'a yükler.

### GitHub `ios-release` Environment Kurulumu (Yalnızca Proje Sahibi)

İmzalama dosyaları (`.p12`, `.p8`, `.mobileprovision`) asla git'e eklenmez (`.gitignore` engeller). GitHub'da:

1. **Settings → Environments → New environment** üzerinden **`ios-release`** adında bir ortam oluşturun.
2. **Deployment branches and tags** bölümünde yalnızca `main` dalına ve `ios-v*` etiketlerine izin verin. İsterseniz **Required reviewers** seçeneğiyle kendi hesabınızı ekleyerek her TestFlight yüklemesinde manuel onay kilidi koyabilirsiniz.
3. **`ios-release`** ortamına şu **Environment secrets** değerlerini ekleyin:

| Secret Adı | Açıklama |
| --- | --- |
| `BUILD_CERTIFICATE_BASE64` | Base64 kodlanmış `Apple Distribution` `.p12` sertifikası (`base64 -w0 dagitim.p12`) |
| `P12_PASSWORD` | `.p12` dosyasının parolası |
| `BUILD_PROVISION_PROFILE_BASE64` | `com.batuhanokmen.surveyplanner` için Base64 kodlanmış **App Store Connect** `.mobileprovision` profili |
| `KEYCHAIN_PASSWORD` | CI sırasında oluşturulan geçici anahtarlık için rastgele parola (iş bitince silinir) |
| `APP_STORE_CONNECT_API_KEY_ID` | App Store Connect API Anahtar Kimliği |
| `APP_STORE_CONNECT_API_ISSUER_ID` | App Store Connect Issuer UUID |
| `APP_STORE_CONNECT_API_KEY_BASE64` | Base64 kodlanmış `AuthKey_<ID>.p8` özel anahtarı |

> **İpucu (`GocOyunIphone` kullananlar için):** `BUILD_CERTIFICATE_BASE64`, `P12_PASSWORD` ve `APP_STORE_CONNECT_API_*` anahtarları Apple Developer hesabına aittir; yalnızca `BUILD_PROVISION_PROFILE_BASE64` dosyası `com.batuhanokmen.surveyplanner` uygulamasına özel oluşturulur.

## Proje Düzeni

- `Sources/SurveyCore` — Taşınabilir görev verisi, doğrulama, KML okuyucu ve işlem geçmişi.
- `Sources/SurveyPlanner` — SwiftUI ekranları, MapKit harita çizimi, yerel kayıt, Dosyalar paylaşımı ve `JavaScriptCore` köprüsü.
- `SimWrapper` — Xcode ve TestFlight arşivleri için XcodeGen sarmalayıcısı (`project.yml`, `Config/Release.xcconfig`).
- `scripts/prepare.sh` — Ortak motoru, Clipper’ı, dil paketini ve lisansı üst dizinden kaynaklara kopyalar.

> **Uyarı:** Rota ve kapsama tahminleri düz zemin ve dik kamera varsayar. Gerçek uçuş öncesi arazi, hava sahası ve araç davranışını hedef yer kontrol yazılımında mutlaka doğrulayın.
