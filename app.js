/* Interactive Map UI & Controller for Survey Obstacle Planner */
(function () {
  'use strict';

  const P = window.SurveyObstaclePlanner;
  const L = window.L;

  // =========================================================================
  // Internationalization (EN / TR)
  // =========================================================================

  const I18N = {
    en: {
      pageTitle: 'Survey Obstacle Planner — UAV Survey Route Planner with Obstacle Avoidance (Web & Python)',
      pageDescription:
        'Free open-source UAV/drone survey mission planner and Python library (survey-obstacle-planner) with Visibility Graph + Dijkstra + 2-Opt obstacle avoidance, auto-optimal grid angle, and QGroundControl .plan, KML, GeoJSON, MAVLink WPL 110, GPX, and CSV export.',
      appTitle: 'Survey Obstacle Planner',
      projectLinksAria: 'Project links',
      btnGuide: 'How to Use',
      btnGuideTitle: 'Open visual How to Use guide',
      guideTitle: 'How to Use Survey Obstacle Planner',
      guideSubtitle: '4 quick visual steps — from drawing obstacles to exporting a flight-ready mission.',
      guideCloseAria: 'Close guide',
      guideStep1Title: 'Draw Survey Area & Place Obstacles',
      guideStep1Desc:
        'Pick a preset, import a .kml polygon, or draw your own Survey Area, Polygon Obstacles, Circle Obstacles, and Home point from the top toolbar. Drag any obstacle body directly to reposition it, drag corners to reshape, click edge midpoints to insert a vertex, or right-click a corner to delete it.',
      guideStep1Alt:
        'Overview of the interactive map with survey area, polygon and circular obstacles, yellow coverage transects, and cyan obstacle detour routes',
      guideStep2Title: 'Create the Optimal Route in One Click',
      guideStep2Desc:
        'Click Create Optimal Route to automatically search grid angles and entry corners for the shortest collision-free flight distance. If you adjust any slider or move an obstacle, the button switches to inactive; click it again anytime to return to the optimal route.',
      guideStep2Alt:
        'Animated demo showing Create Optimal Route activating, shortening the mission distance automatically, turning passive on manual angle edits, and re-optimizing on click',
      guideStep3Title: 'Boundary Inset, Corner Resize & Start Corner',
      guideStep3Desc:
        'Use Boundary Inset (Shrink) to pull all survey edges inward safely. Click any numbered polygon corner on the map to start the route directly from that corner and shrink or expand just that corner. Click Clear Start or Clear Selection anytime to remove the pinned start corner.',
      guideStep3Alt:
        'Animated demo showing uniform boundary inset shrinking, clicking Corner #1 to adjust its offset individually, and clearing the start corner selection',
      guideStep4Title: 'Simulate the Flight & Export (Web or Python)',
      guideStep4Desc:
        'Press Simulate at the bottom bar to watch the vehicle fly Approach, Survey Coverage, Obstacle Detour, and Return (RTL) legs at 1×–10× speed or scrub the timeline. Export ready-to-fly KML, QGC .plan, or GeoJSON files — or automate conversions in Python.',
      guideStep4Alt:
        'Animated demo of the UAV flight simulation traversing approach, yellow coverage transects, cyan obstacle detours, and return-to-launch',
      guidePythonLabel: 'Python Library & CLI (QGC .plan · KML · GeoJSON · WPL 110 · GPX · CSV)',
      guidePythonAria: 'Python installation and usage example',
      guideDoneBtn: 'Start Planning',
      mapStageAria: 'Interactive mission map',
      mapCanvasAria: 'Survey and obstacle drawing map',
      toolbarAria: 'Map drawing tools',
      drawModesAria: 'Drawing modes',
      viewActionsAria: 'View actions',
      legendAria: 'Map legend',
      basemapAria: 'Base map layer',
      sidebarAria: 'Mission parameters and export',
      langAria: 'Language',
      togglePanelAria: 'Toggle panel',
      statsAria: 'Route statistics',
      quickAnglesAria: 'Quick angles',
      ariaAngle: 'Grid angle degrees',
      ariaSpacing: 'Transect spacing meters',
      ariaClearance: 'Obstacle clearance meters',
      ariaBoundaryInset: 'Survey boundary inward margin meters',
      ariaTurnaround: 'Turnaround distance meters',
      ariaAltitude: 'Flight altitude meters',
      cornerInspectorAria: 'Selected polygon corner controls',
      cornerCloseAria: 'Close corner controls',
      cornerOffsetAria: 'Selected corner shrink or expand meters',
      toolSelect: 'Select',
      toolSelectTitle: 'Select and drag vertices (Esc)',
      toolSurvey: 'Survey Area',
      toolSurveyTitle: 'Draw a new survey area polygon',
      toolObsPoly: 'Polygon Obstacle',
      toolObsPolyTitle: 'Add polygon obstacle (exclusion fence)',
      toolObsCircle: 'Circle Obstacle',
      toolObsCircleTitle: 'Add circular obstacle',
      toolHome: 'Home',
      toolHomeTitle: 'Place takeoff / return (Home) point',
      toolFit: 'Fit',
      toolFitTitle: 'Fit map to mission',
      toolClear: 'Clear',
      toolClearTitle: 'Clear survey area and all obstacles',
      drawUndo: 'Undo',
      drawFinish: 'Finish (Enter)',
      drawCancel: 'Cancel (Esc)',
      legendCoverage: 'Survey Transect',
      legendTransit: 'Obstacle Detour',
      legendObstacle: 'Obstacle',
      legendClearance: 'Clearance',
      legendHome: 'Home / RTL',
      basemapSatellite: 'Satellite',
      basemapStreet: 'Street',
      basemapGrid: 'Grid',
      statTotalDist: 'Total Distance',
      statSplitDist: 'Coverage / Transit',
      statCounts: 'Transects / Waypoints',
      statAreaTime: 'Area / Est. Time',
      secPresets: 'Presets & Import',
      presetField: 'Field + Obstacles',
      presetBarrier: 'Long Barrier (2-Opt)',
      presetCorridor: 'U-Shape & Circle',
      kmlImportLabel: 'Import KML Polygon (.kml)',
      secParams: 'Survey Parameters',
      lblAngle: 'Grid Angle',
      lblSpacing: 'Transect Spacing',
      lblClearance: 'Obstacle Clearance',
      lblBoundaryInset: 'Boundary Inset (Shrink)',
      boundaryInsetHint: 'Click any survey corner to start from it and shrink/expand that corner individually.',
      cornerStartActive: 'Start Point ✓',
      cornerClearStartBtn: 'Clear Start',
      cornerSetStartBtn: 'Set as Start',
      btnClearStartCorner: 'Clear Selection',
      btnAutoOptimize: 'Create Optimal Route',
      autoOptActivePill: 'Active',
      cornerOffsetLabel: 'Corner Inset / Expand',
      cornerExpandBtn: '-5 m Expand',
      cornerResetBtn: '0 m',
      cornerShrinkBtn: '+5 m Shrink',
      cornerResetAllBtn: 'Reset All',
      lblTurnaround: 'Turnaround Distance',
      lblAltitude: 'Flight Altitude (KML / Plan)',
      lblEntry: 'Entry Corner',
      btnRotateEntry: 'Rotate Corner ↻',
      entryTL: 'Top Left',
      entryTR: 'Top Right',
      entryBL: 'Bottom Left',
      entryBR: 'Bottom Right',
      secAdvanced: 'Advanced Algorithm & Display',
      opt2Opt: '2-Opt Route Optimization',
      optRefly: 'Refly at 90° Offset',
      optAlternate: 'Fly Alternate Transects',
      optApproach: 'Route Home → Entry Around Obstacles',
      optReturn: 'Route Exit → Home (RTL) Around Obstacles',
      optHover: 'Hover & Capture Mode',
      lblTrigger: 'Trigger Distance (m)',
      lblSpeed: 'Cruise Speed (m/s)',
      optShowClearance: 'Show Expanded Clearance Halo',
      optShowWp: 'Show Waypoint Numbers',
      secObstacles: 'Obstacles',
      obstacleEmpty: 'Use the map toolbar to add polygon or circular obstacles.',
      secExport: 'Export Route',
      lblMissionName: 'Mission / File Name',
      defaultMissionName: 'survey-route',
      btnExportKml: 'Download KML (.kml)',
      btnExportPlan: 'QGC .plan',
      btnExportGeojson: 'GeoJSON',
      // Simulation UI
      simDockAria: 'Flight simulation controls',
      simPlaybackAria: 'Simulation playback',
      simSpeedAria: 'Playback speed',
      simScrubAria: 'Simulation timeline',
      simPlay: 'Simulate',
      simPause: 'Pause',
      simResume: 'Resume',
      simReplay: 'Replay',
      simPlayTitle: 'Start or pause route simulation',
      simPrevTitle: 'Previous waypoint',
      simNextTitle: 'Next waypoint',
      simStopTitle: 'Reset simulation',
      simFollow: 'Follow',
      simPhaseReady: 'Ready',
      simPhaseDone: 'Completed',
      simPhaseApproach: 'Approach',
      simPhaseCoverage: 'Survey Coverage',
      simPhaseDetour: 'Obstacle Detour',
      simPhaseTurnaround: 'Turnaround',
      simPhaseReturn: 'Return (RTL)',
      simPhaseHover: 'Hover & Capture',
      // Dynamic formatters
      obstacleDragTooltip: (name) => `${name} — Drag to move`,
      polyMoveHandleTooltip: (name) => `${name} — Drag to move entire obstacle`,
      cornerTitle: (n) => `Corner #${n}`,
      cornerStartStatus: (n) => `Active Start: Corner #${n}`,
      cornerTooltip: (n, offset, isStart) => {
        const off = Math.abs(offset) > 1e-6 ? ` (${offset > 0 ? '+' : ''}${offset.toFixed(1)} m)` : '';
        const startTag = isStart ? ' [START]' : '';
        return `Corner #${n}${off}${startTag} — Click: start here & resize, drag: move`;
      },
      annCornerSelected: (n) => `Corner #${n} set as route start point.`,
      annStartCornerCleared: 'Start corner selection cleared.',
      annCornersReset: 'All corner offsets reset.',
      autoOptStatusSaved: (angle, distStr, savedStr) =>
        `Best angle: ${angle}° · ${distStr} (-${savedStr} shorter)`,
      autoOptStatusOptimal: (angle, distStr) =>
        `Best angle: ${angle}° · ${distStr} (shortest route)`,
      annAutoOptApplied: (angle, distStr) =>
        `Optimal route created at ${angle}° (${distStr}).`,
      drawSurveyStart: 'Survey Area: Click vertices on the map (at least 3 points).',
      drawSurveyProgress: (n) => `Survey Area: ${n} vertices — Double-click, click the first vertex, or press Enter to finish.`,
      drawObsStart: 'Polygon Obstacle: Click obstacle vertices on the map (at least 3 points).',
      drawObsProgress: (n) => `Polygon Obstacle: ${n} vertices — Double-click or press Enter to finish.`,
      drawCircleStart: 'Circle Obstacle: Click to place the center point.',
      drawCircleProgress: (r) => `Circle Obstacle: Click again to set the radius (~${r} m).`,
      drawHomePrompt: 'Home / RTL Point: Click on the map to place the takeoff and return point.',
      statCountsVal: (t, w) => `${t} lines · ${w} WP`,
      durationMinSec: (m, s) => `${m}m ${s}s`,
      durationSec: (s) => `${s}s`,
      optSavings: (distStr, pct) => `2-Opt Savings: -${distStr} (${pct}% shorter route)`,
      verticesCount: (n) => `${n} vertices`,
      deleteBtn: 'Delete',
      deleteObsAria: (name) => `Delete obstacle ${name}`,
      radiusLabel: 'Radius',
      radiusAria: (name) => `${name} radius in meters`,
      midpointTooltip: 'Click to insert vertex',
      circleMoveTooltip: (name) => `${name} — Drag to move`,
      circleRadiusTooltip: (r) => `Radius: ${r} m (drag to resize)`,
      homeTooltip: 'Home / RTL (drag to move, right-click to remove)',
      newPolyObstacle: (n) => `Polygon Obstacle #${n}`,
      newCircleObstacle: (n) => `Circle Obstacle #${n}`,
      kmlObstacleName: (n) => `KML Obstacle #${n}`,
      presetNames: {
        barn: 'Barn / Structure',
        trees: 'Tree Cluster',
        barrier: 'Long Barrier',
        uShape: 'U-Shaped Building',
        tower: 'Tower / Pole',
      },
      annSurveyCreated: (n) => `Survey area created with ${n} vertices.`,
      annPolyAdded: 'Polygon obstacle added.',
      annCircleAdded: (r) => `Circular obstacle (${r} m) added.`,
      annHomeUpdated: 'Home point updated.',
      annObsDeleted: (name) => `${name} deleted.`,
      annCleared: 'Map cleared. You can draw a new survey area.',
      annPresetLoaded: 'Preset scenario loaded.',
      annKmlNoPoly: 'No valid <Polygon> was found in the selected KML file.',
      annKmlLoaded: (n) => `KML imported: 1 survey area, ${n} obstacle(s).`,
      annKmlReadError: 'Failed to read the KML file.',
      annDownloaded: (file) => `${file} downloaded.`,
    },
    tr: {
      pageTitle: 'Survey Engel Planlayıcı — Engelden Kaçınan İHA Tarama Rota Planlayıcı (Web & Python)',
      pageDescription:
        'Ücretsiz açık kaynak İHA tarama (survey) rota planlayıcı ve Python kütüphanesi (survey-obstacle-planner). Visibility Graph, Dijkstra, 2-Opt ve otomatik en uygun açı optimizasyonu ile QGC .plan, KML, GeoJSON, MAVLink WPL 110, GPX ve CSV dönüşümü.',
      appTitle: 'Survey Engel Planlayıcı',
      projectLinksAria: 'Proje bağlantıları',
      btnGuide: 'Nasıl Kullanılır?',
      btnGuideTitle: 'Görsel kullanım rehberini aç',
      guideTitle: 'Survey Engel Planlayıcı Nasıl Kullanılır?',
      guideSubtitle: '4 kısa görsel adımda alan çiziminden uçuşa hazır görev dışa aktarımına.',
      guideCloseAria: 'Rehberi kapat',
      guideStep1Title: 'Tarama Alanı Çiz & Engelleri Yerleştir',
      guideStep1Desc:
        'Hazır senaryolardan birini seçin, .kml poligon yükleyin veya üst araç çubuğundan Tarama Alanı, Poligon Engel, Daire Engel ve Home noktası ekleyin. Herhangi bir engelin gövdesinden sürükleyip yerini değiştirin, köşeleri sürükleyerek şekillendirin, kenar orta noktasına tıklayarak yeni köşe ekleyin veya sağ tıkla köşe silin.',
      guideStep1Alt:
        'Tarama alanı, poligon ve dairesel engeller, sarı tarama hatları ve mavi engel kaçınma bacaklarını gösteren etkileşimli harita görünümü',
      guideStep2Title: 'Tek Tıkla En Optimize Rotayı Oluştur',
      guideStep2Desc:
        'En Optimize Rotayı Oluştur butonuna bastığınızda algoritma en kısa toplam uçuş mesafesini veren açıyı ve giriş köşesini otomatik bulup uygular. Herhangi bir değeri değiştirdiğinizde buton pasife düşer; tekrar bastığınızda yeniden en optimize rotaya döner.',
      guideStep2Alt:
        'En Optimize Rotayı Oluştur butonunun aktif olup mesafeyi kısaltmasını, manuel açı değişiminde pasife düşmesini ve tekrar tıklanınca optimize etmesini gösteren animasyonlu demo',
      guideStep3Title: 'Alan Küçültme, Köşe Payı & Başlangıç Noktası',
      guideStep3Desc:
        'Alan Küçültme Payı ile tüm dış kenarları eşit miktarda içeri daraltın. Haritadaki numaralı köşelerden birine tıklayarak sürüşü doğrudan o köşeden başlatın ve yalnızca o köşeyi küçültüp büyütün. İstediğiniz zaman Seçimi Kaldır düğmesiyle başlangıç seçimini temizleyin.',
      guideStep3Alt:
        'Genel alan küçültmeyi, Köşe #1 üzerine tıklayıp tekil küçültme/büyütme yapmayı ve Seçimi Kaldır düğmesiyle başlangıç köşesini temizlemeyi gösteren animasyonlu demo',
      guideStep4Title: 'Uçuşu Simüle Et & Dışa Aktar (Web veya Python)',
      guideStep4Desc:
        'Alt çubuktaki Simülasyon butonuna basarak aracın Yaklaşma, Tarama, Engel Kaçınma ve Eve Dönüş (RTL) bacaklarındaki hareketini 1×–10× hızda izleyin veya zaman çubuğunu sürükleyin. Hazır rotayı KML, QGC .plan ya da GeoJSON indirin — veya Python kütüphanesiyle otomatikleştirin.',
      guideStep4Alt:
        'İHA simülasyonunun yaklaşma, sarı tarama hatları, mavi engel kaçınma bacakları ve eve dönüş boyunca ilerleyişini gösteren animasyonlu demo',
      guidePythonLabel: 'Python Kütüphanesi & CLI (QGC .plan · KML · GeoJSON · WPL 110 · GPX · CSV)',
      guidePythonAria: 'Python kurulum ve kullanım örneği',
      guideDoneBtn: 'Planlamaya Başla',
      mapStageAria: 'Etkileşimli görev haritası',
      mapCanvasAria: 'Survey ve engel çizim haritası',
      toolbarAria: 'Harita çizim araçları',
      drawModesAria: 'Çizim modları',
      viewActionsAria: 'Görünüm eylemleri',
      legendAria: 'Harita göstergesi',
      basemapAria: 'Harita katmanı',
      sidebarAria: 'Görev parametreleri ve dışa aktarma',
      langAria: 'Dil seçimi',
      togglePanelAria: 'Paneli aç veya kapat',
      statsAria: 'Rota istatistikleri',
      quickAnglesAria: 'Hızlı açılar',
      ariaAngle: 'Hat açısı derece',
      ariaSpacing: 'Hat aralığı metre',
      ariaClearance: 'Engel güvenlik payı metre',
      ariaBoundaryInset: 'Tarama alanı içeri küçültme payı metre',
      ariaTurnaround: 'Dönüş payı metre',
      ariaAltitude: 'Uçuş irtifası metre',
      cornerInspectorAria: 'Seçili poligon köşesi kontrolleri',
      cornerCloseAria: 'Köşe kontrol panelini kapat',
      cornerOffsetAria: 'Seçili köşe küçültme veya büyütme metre',
      toolSelect: 'Seç',
      toolSelectTitle: 'Seç ve köşeleri sürükle (Esc)',
      toolSurvey: 'Tarama Alanı',
      toolSurveyTitle: 'Yeni tarama alanı poligonu çiz',
      toolObsPoly: 'Poligon Engel',
      toolObsPolyTitle: 'Poligon engel (exclusion fence) ekle',
      toolObsCircle: 'Daire Engel',
      toolObsCircleTitle: 'Dairesel engel ekle',
      toolHome: 'Home',
      toolHomeTitle: 'Kalkış / Eve Dönüş (Home) noktası koy',
      toolFit: 'Odakla',
      toolFitTitle: 'Haritayı göreve odakla',
      toolClear: 'Temizle',
      toolClearTitle: 'Tüm alanı ve engelleri temizle',
      drawUndo: 'Geri Al',
      drawFinish: 'Bitir (Enter)',
      drawCancel: 'İptal (Esc)',
      legendCoverage: 'Tarama Hattı',
      legendTransit: 'Engel Kaçınma',
      legendObstacle: 'Engel',
      legendClearance: 'Güvenlik Payı',
      legendHome: 'Home / RTL',
      basemapSatellite: 'Uydu',
      basemapStreet: 'Sokak',
      basemapGrid: 'Izgara',
      statTotalDist: 'Toplam Mesafe',
      statSplitDist: 'Tarama / Geçiş',
      statCounts: 'Hat / Waypoint',
      statAreaTime: 'Alan / Süre',
      secPresets: 'Senaryolar & İçe Aktar',
      presetField: 'Tarla + Çoklu Engel',
      presetBarrier: 'Uzun Bariyer (2-Opt)',
      presetCorridor: 'U-Engel & Daire',
      kmlImportLabel: 'KML Poligon Yükle (.kml)',
      secParams: 'Tarama Parametreleri',
      lblAngle: 'Hat Açısı (Grid Angle)',
      lblSpacing: 'Hat Aralığı (Spacing)',
      lblClearance: 'Engel Güvenlik Payı (Clearance)',
      lblBoundaryInset: 'Alan Küçültme Payı (İçeri)',
      boundaryInsetHint: 'Bir köşeye tıklayarak sürüşü o köşeden başlatabilir ve o köşeyi ayrı küçültüp büyütebilirsiniz.',
      cornerStartActive: 'Başlangıç Noktası ✓',
      cornerClearStartBtn: 'Seçimi Kaldır',
      cornerSetStartBtn: 'Başlangıç Yap',
      btnClearStartCorner: 'Seçimi Kaldır',
      btnAutoOptimize: 'En Optimize Rotayı Oluştur',
      autoOptActivePill: 'Aktif',
      cornerOffsetLabel: 'Köşe Küçült / Büyüt',
      cornerExpandBtn: '-5 m Büyüt',
      cornerResetBtn: '0 m',
      cornerShrinkBtn: '+5 m Küçült',
      cornerResetAllBtn: 'Tümünü Sıfırla',
      lblTurnaround: 'Dönüş Payı (Turnaround)',
      lblAltitude: 'Uçuş İrtifası (KML / Plan)',
      lblEntry: 'Giriş Köşesi',
      btnRotateEntry: 'Köşeyi Döndür ↻',
      entryTL: 'Sol Üst',
      entryTR: 'Sağ Üst',
      entryBL: 'Sol Alt',
      entryBR: 'Sağ Alt',
      secAdvanced: 'Gelişmiş Algoritma & Görünüm',
      opt2Opt: '2-Opt Rota Kısaltma',
      optRefly: '90° Çapraz İkinci Tarama (Refly)',
      optAlternate: 'Atlamalı Hatlar (Alternate Transects)',
      optApproach: 'Home → Giriş Engel Kaçınma',
      optReturn: 'Çıkış → Home (RTL) Engel Kaçınma',
      optHover: 'Hover & Capture Modu',
      lblTrigger: 'Tetik Aralığı (m)',
      lblSpeed: 'Hız (m/s)',
      optShowClearance: 'Genişletilmiş Engel Halesini Göster',
      optShowWp: 'Waypoint Numaralarını Göster',
      secObstacles: 'Engeller',
      obstacleEmpty: 'Haritadaki araç çubuğundan Poligon veya Daire engel ekleyebilirsiniz.',
      secExport: 'Rotayı İndir',
      lblMissionName: 'Görev / Dosya Adı',
      defaultMissionName: 'survey-rotasi',
      btnExportKml: 'KML İndir (.kml)',
      btnExportPlan: 'QGC .plan',
      btnExportGeojson: 'GeoJSON',
      // Simulation UI
      simDockAria: 'Uçuş simülasyonu kontrolleri',
      simPlaybackAria: 'Simülasyon oynatma',
      simSpeedAria: 'Oynatma hızı',
      simScrubAria: 'Simülasyon zaman çizelgesi',
      simPlay: 'Simülasyon',
      simPause: 'Duraklat',
      simResume: 'Devam Et',
      simReplay: 'Tekrar Oynat',
      simPlayTitle: 'Rota simülasyonunu başlat veya duraklat',
      simPrevTitle: 'Önceki nokta',
      simNextTitle: 'Sonraki nokta',
      simStopTitle: 'Simülasyonu sıfırla',
      simFollow: 'Takip Et',
      simPhaseReady: 'Hazır',
      simPhaseDone: 'Tamamlandı',
      simPhaseApproach: 'Yaklaşma',
      simPhaseCoverage: 'Tarama',
      simPhaseDetour: 'Engel Kaçınma',
      simPhaseTurnaround: 'Dönüş',
      simPhaseReturn: 'Eve Dönüş (RTL)',
      simPhaseHover: 'Hover & Capture',
      // Dynamic formatters
      obstacleDragTooltip: (name) => `${name} — Taşımak için sürükle`,
      polyMoveHandleTooltip: (name) => `${name} — Tüm engeli taşımak için sürükle`,
      cornerTitle: (n) => `Köşe #${n}`,
      cornerStartStatus: (n) => `Aktif Başlangıç: Köşe #${n}`,
      cornerTooltip: (n, offset, isStart) => {
        const off = Math.abs(offset) > 1e-6 ? ` (${offset > 0 ? '+' : ''}${offset.toFixed(1)} m)` : '';
        const startTag = isStart ? ' [BAŞLANGIÇ]' : '';
        return `Köşe #${n}${off}${startTag} — Tıkla: buradan başlat & büyüt/küçült, sürükle: taşı`;
      },
      annCornerSelected: (n) => `Köşe #${n} başlangıç noktası olarak seçildi.`,
      annStartCornerCleared: 'Başlangıç köşesi seçimi kaldırıldı.',
      annCornersReset: 'Tüm köşe payları sıfırlandı.',
      autoOptStatusSaved: (angle, distStr, savedStr) =>
        `En uygun açı: ${angle}° · ${distStr} (-${savedStr} tasarruf)`,
      autoOptStatusOptimal: (angle, distStr) =>
        `En uygun açı: ${angle}° · ${distStr} (en kısa rota)`,
      annAutoOptApplied: (angle, distStr) =>
        `En optimize rota ${angle}° açıyla oluşturuldu (${distStr}).`,
      drawSurveyStart: 'Tarama Alanı: Haritada köşe noktalarına tıklayın (en az 3 nokta).',
      drawSurveyProgress: (n) => `Tarama Alanı: ${n} köşe — Çift tıkla, ilk noktaya tıkla veya Enter ile bitir.`,
      drawObsStart: 'Poligon Engel: Engel köşelerini işaretleyin (en az 3 nokta).',
      drawObsProgress: (n) => `Poligon Engel: ${n} köşe — Bitirmek için çift tıkla veya Enter.`,
      drawCircleStart: 'Daire Engel: Önce merkez noktasına tıklayın.',
      drawCircleProgress: (r) => `Daire Engel: Yarıçapı belirlemek için ikinci kez tıklayın (~${r} m).`,
      drawHomePrompt: 'Home / RTL Noktası: Kalkış ve eve dönüş noktası için haritaya tıklayın.',
      statCountsVal: (t, w) => `${t} hat · ${w} WP`,
      durationMinSec: (m, s) => `${m} dk ${s} sn`,
      durationSec: (s) => `${s} sn`,
      optSavings: (distStr, pct) => `2-Opt Kazancı: -${distStr} (%${pct} daha kısa rota)`,
      verticesCount: (n) => `${n} köşe`,
      deleteBtn: 'Sil',
      deleteObsAria: (name) => `${name} engelini sil`,
      radiusLabel: 'Yarıçap',
      radiusAria: (name) => `${name} yarıçapı metre`,
      midpointTooltip: 'Köşe eklemek için tıkla',
      circleMoveTooltip: (name) => `${name} — Taşımak için sürükle`,
      circleRadiusTooltip: (r) => `Yarıçap: ${r} m (sürükleyerek değiştir)`,
      homeTooltip: 'Home / RTL (taşımak için sürükle, kaldırmak için sağ tıkla)',
      newPolyObstacle: (n) => `Poligon Engel #${n}`,
      newCircleObstacle: (n) => `Daire Engel #${n}`,
      kmlObstacleName: (n) => `KML Engel #${n}`,
      presetNames: {
        barn: 'Depo / Yapı',
        trees: 'Ağaç Kümesi',
        barrier: 'Uzun Bariyer',
        uShape: 'U-Şekilli Yapı',
        tower: 'Yüksek Direk',
      },
      annSurveyCreated: (n) => `Tarama alanı ${n} köşe ile oluşturuldu.`,
      annPolyAdded: 'Poligon engel eklendi.',
      annCircleAdded: (r) => `Daire engel (${r} m) eklendi.`,
      annHomeUpdated: 'Home noktası güncellendi.',
      annObsDeleted: (name) => `${name} silindi.`,
      annCleared: 'Harita temizlendi. Yeni tarama alanı çizebilirsiniz.',
      annPresetLoaded: 'Hazır senaryo yüklendi.',
      annKmlNoPoly: 'Seçilen KML dosyasında geçerli bir <Polygon> bulunamadı.',
      annKmlLoaded: (n) => `KML yüklendi: 1 tarama alanı, ${n} engel.`,
      annKmlReadError: 'KML dosyası okunurken bir hata oluştu.',
      annDownloaded: (file) => `${file} indirildi.`,
    },
  };

  function detectInitialLang() {
    try {
      const saved = localStorage.getItem('survey-obstacle-lang');
      if (saved === 'en' || saved === 'tr') return saved;
    } catch {
      // Ignore storage errors in restricted contexts
    }
    const nav = (navigator.language || '').toLowerCase();
    return nav.startsWith('tr') ? 'tr' : 'en';
  }

  // =========================================================================
  // Application State
  // =========================================================================

  let nextObsId = 1;
  const state = {
    lang: detectInitialLang(),
    mode: 'select', // 'select' | 'survey' | 'obstacle-poly' | 'obstacle-circle' | 'home'
    surveyPolygon: [],
    vertexOffsets: [], // Per-vertex extra inset (+) or expand (-) in meters
    selectedVertexIndex: null,
    obstacles: [], // { id, type:'polygon'|'circle', name, presetKey?, vertices?, center?, radius?, inclusion:false }
    selectedObstacleId: null,
    homePosition: null,
    draftPoints: [],
    draftCircleCenter: null,
    draftCirclePreviewRadius: 0,
    lastResult: null,
    autoOptimize: {
      active: false,
      bestAngle: null,
      bestEntryPoint: null,
      bestDistance: null,
      improvementMeters: 0,
      evaluatedCount: 0,
    },
    options: {
      gridAngle: 0,
      spacing: 15,
      clearance: 2.0,
      boundaryInset: 0,
      startVertexIndex: null,
      turnaroundDistance: 0,
      altitude: 30,
      entryPoint: 0,
      optimizeOrder: true,
      refly90Degrees: false,
      flyAlternateTransects: false,
      routeApproach: true,
      routeReturn: true,
      hoverAndCapture: false,
      triggerDistance: 15,
      speed: 6,
      showClearance: true,
      showWaypoints: true,
    },
  };

  function t() {
    return I18N[state.lang] || I18N.en;
  }

  function obstacleDisplayName(obs) {
    if (obs.presetKey && t().presetNames[obs.presetKey]) {
      return t().presetNames[obs.presetKey];
    }
    return obs.name;
  }

  // =========================================================================
  // Built-in Demo Presets
  // =========================================================================

  function buildPreset(name) {
    const names = t().presetNames;
    if (name === 'barrier') {
      const origin = { lat: 37.8746, lon: 32.4932 };
      const p0 = origin;
      const p1 = P.geoAtDistanceAndAzimuth(p0, 100, 90);
      const p2 = P.geoAtDistanceAndAzimuth(p1, 100, 180);
      const p3 = P.geoAtDistanceAndAzimuth(p2, 100, 270);
      const proj = P.makeLocalProjection(origin);
      const barrier = [
        [10, -60],
        [90, -60],
        [90, -40],
        [10, -40],
      ].map(([x, y]) => proj.toGeo({ x, y }));
      return {
        surveyPolygon: [p0, p1, p2, p3],
        obstacles: [{ id: nextObsId++, type: 'polygon', presetKey: 'barrier', name: names.barrier, vertices: barrier, inclusion: false }],
        homePosition: proj.toGeo({ x: -35, y: -50 }),
        options: { gridAngle: 0, spacing: 10, turnaroundDistance: 0, clearance: 2.0, entryPoint: 0, refly90Degrees: false },
      };
    }

    if (name === 'corridor') {
      const origin = { lat: 39.8915, lon: 32.7842 };
      const proj = P.makeLocalProjection(origin);
      const surveyPolygon = [
        [0, 0],
        [220, 15],
        [210, -155],
        [-10, -145],
      ].map(([x, y]) => proj.toGeo({ x, y }));
      const uObstacle = [
        [55, -35],
        [125, -35],
        [125, -110],
        [55, -110],
        [55, -92],
        [104, -92],
        [104, -53],
        [55, -53],
      ].map(([x, y]) => proj.toGeo({ x, y }));
      return {
        surveyPolygon,
        obstacles: [
          { id: nextObsId++, type: 'polygon', presetKey: 'uShape', name: names.uShape, vertices: uObstacle, inclusion: false },
          { id: nextObsId++, type: 'circle', presetKey: 'tower', name: names.tower, center: proj.toGeo({ x: 165, y: -78 }), radius: 18, inclusion: false },
        ],
        homePosition: proj.toGeo({ x: -38, y: -70 }),
        options: { gridAngle: 15, spacing: 16, turnaroundDistance: 6, clearance: 2.0, entryPoint: 0, refly90Degrees: false },
      };
    }

    const origin = { lat: 37.9512, lon: 32.5648 };
    const proj = P.makeLocalProjection(origin);
    const surveyPolygon = [
      [0, 0],
      [240, 22],
      [255, -150],
      [25, -175],
      [-18, -80],
    ].map(([x, y]) => proj.toGeo({ x, y }));
    const barn = [
      [62, -45],
      [118, -40],
      [114, -84],
      [58, -88],
    ].map(([x, y]) => proj.toGeo({ x, y }));
    return {
      surveyPolygon,
      obstacles: [
        { id: nextObsId++, type: 'polygon', presetKey: 'barn', name: names.barn, vertices: barn, inclusion: false },
        { id: nextObsId++, type: 'circle', presetKey: 'trees', name: names.trees, center: proj.toGeo({ x: 178, y: -96 }), radius: 22, inclusion: false },
      ],
      homePosition: proj.toGeo({ x: -45, y: -25 }),
      options: { gridAngle: 5, spacing: 18, turnaroundDistance: 5, clearance: 2.0, entryPoint: 0, refly90Degrees: false },
    };
  }

  // =========================================================================
  // Leaflet Map & Layer Setup
  // =========================================================================

  const map = L.map('map', {
    center: [37.9504, 32.5662],
    zoom: 17,
    maxZoom: 21,
    doubleClickZoom: false,
    zoomControl: true,
  });

  const baseLayers = {
    satellite: L.tileLayer(
      'https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}',
      { maxZoom: 21, maxNativeZoom: 19, attribution: 'Esri World Imagery' }
    ),
    osm: L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', {
      maxZoom: 21,
      maxNativeZoom: 19,
      attribution: '&copy; OpenStreetMap',
    }),
    grid: L.layerGroup(),
  };
  let activeBasemap = 'satellite';
  baseLayers.satellite.addTo(map);

  const layers = {
    survey: L.layerGroup().addTo(map),
    clearance: L.layerGroup().addTo(map),
    obstacles: L.layerGroup().addTo(map),
    route: L.layerGroup().addTo(map),
    simTrail: L.layerGroup().addTo(map),
    waypoints: L.layerGroup().addTo(map),
    handles: L.layerGroup().addTo(map),
    simVehicle: L.layerGroup().addTo(map),
    draft: L.layerGroup().addTo(map),
  };

  let obstacleDrag = null;

  const sim = {
    track: null,
    running: false,
    active: false,
    elapsedSec: 0,
    speedMultiplier: 5,
    followVehicle: false,
    rafId: null,
    lastFrameMs: 0,
  };

  // =========================================================================
  // DOM References
  // =========================================================================

  const el = {
    mapContainer: document.getElementById('map'),
    toolbar: document.getElementById('draw-toolbar'),
    toolButtons: Array.from(document.querySelectorAll('#draw-toolbar [data-mode]')),
    langButtons: Array.from(document.querySelectorAll('.lang-switcher [data-lang]')),
    drawBanner: document.getElementById('draw-banner'),
    drawBannerText: document.getElementById('draw-banner-text'),
    btnDrawUndo: document.getElementById('btn-draw-undo'),
    btnDrawFinish: document.getElementById('btn-draw-finish'),
    btnDrawCancel: document.getElementById('btn-draw-cancel'),
    btnFit: document.getElementById('btn-fit'),
    btnClearAll: document.getElementById('btn-clear-all'),
    basemapBtns: Array.from(document.querySelectorAll('[data-basemap]')),
    presetBtns: Array.from(document.querySelectorAll('[data-preset]')),
    kmlImport: document.getElementById('kml-import'),
    errorBox: document.getElementById('obstacle-error'),
    statTotalDist: document.getElementById('stat-total-dist'),
    statSplitDist: document.getElementById('stat-split-dist'),
    statCounts: document.getElementById('stat-counts'),
    statAreaTime: document.getElementById('stat-area-time'),
    statOptBadge: document.getElementById('stat-opt-badge'),
    inputAngle: document.getElementById('input-angle'),
    numAngle: document.getElementById('num-angle'),
    inputSpacing: document.getElementById('input-spacing'),
    numSpacing: document.getElementById('num-spacing'),
    inputClearance: document.getElementById('input-clearance'),
    numClearance: document.getElementById('num-clearance'),
    inputBoundaryInset: document.getElementById('input-boundary-inset'),
    numBoundaryInset: document.getElementById('num-boundary-inset'),
    cornerBanner: document.getElementById('corner-banner'),
    cornerBannerTitle: document.getElementById('corner-banner-title'),
    cornerStartBadge: document.getElementById('corner-start-badge'),
    btnCornerToggleStart: document.getElementById('btn-corner-toggle-start'),
    btnCornerClose: document.getElementById('btn-corner-close'),
    inputCornerOffset: document.getElementById('input-corner-offset'),
    numCornerOffset: document.getElementById('num-corner-offset'),
    cornerDeltaBtns: Array.from(document.querySelectorAll('[data-corner-delta]')),
    cornerResetOneBtn: document.querySelector('[data-corner-reset="one"]'),
    btnCornersResetAll: document.getElementById('btn-corners-reset-all'),
    startCornerStatus: document.getElementById('start-corner-status'),
    startCornerStatusText: document.getElementById('start-corner-status-text'),
    btnClearStartCorner: document.getElementById('btn-clear-start-corner'),
    btnAutoOptimize: document.getElementById('btn-auto-optimize'),
    autoOptimizePill: document.getElementById('auto-optimize-pill'),
    autoOptimizeStatus: document.getElementById('auto-optimize-status'),
    inputTurnaround: document.getElementById('input-turnaround'),
    numTurnaround: document.getElementById('num-turnaround'),
    inputAltitude: document.getElementById('input-altitude'),
    numAltitude: document.getElementById('num-altitude'),
    quickAngleBtns: Array.from(document.querySelectorAll('[data-angle]')),
    entryBtns: Array.from(document.querySelectorAll('[data-entry]')),
    btnRotateEntry: document.getElementById('btn-rotate-entry'),
    chk2Opt: document.getElementById('chk-2opt'),
    chkRefly: document.getElementById('chk-refly'),
    chkAlternate: document.getElementById('chk-alternate'),
    chkApproach: document.getElementById('chk-approach'),
    chkReturn: document.getElementById('chk-return'),
    chkHover: document.getElementById('chk-hover'),
    numTrigger: document.getElementById('num-trigger'),
    numSpeed: document.getElementById('num-speed'),
    chkShowClearance: document.getElementById('chk-show-clearance'),
    chkShowWp: document.getElementById('chk-show-wp'),
    obstacleCount: document.getElementById('obstacle-count'),
    obstacleList: document.getElementById('obstacle-list'),
    obstacleEmpty: document.getElementById('obstacle-empty'),
    inputMissionName: document.getElementById('input-mission-name'),
    btnExportKml: document.getElementById('btn-export-kml'),
    btnExportPlan: document.getElementById('btn-export-plan'),
    btnExportGeojson: document.getElementById('btn-export-geojson'),
    statusRegion: document.getElementById('status-region'),
    btnToggleSidebar: document.getElementById('btn-toggle-sidebar'),
    btnOpenGuide: document.getElementById('btn-open-guide'),
    guideDialog: document.getElementById('guide-dialog'),
    controlPanel: document.querySelector('.control-panel'),
    simDock: document.getElementById('sim-dock'),
    btnSimPlay: document.getElementById('btn-sim-play'),
    iconSimPlay: document.getElementById('icon-sim-play'),
    iconSimPause: document.getElementById('icon-sim-pause'),
    simPlayLabel: document.getElementById('sim-play-label'),
    btnSimPrev: document.getElementById('btn-sim-prev'),
    btnSimNext: document.getElementById('btn-sim-next'),
    btnSimStop: document.getElementById('btn-sim-stop'),
    simPhaseBadge: document.getElementById('sim-phase-badge'),
    simLegText: document.getElementById('sim-leg-text'),
    simMetaText: document.getElementById('sim-meta-text'),
    simSpeedBtns: Array.from(document.querySelectorAll('[data-sim-speed]')),
    chkSimFollow: document.getElementById('chk-sim-follow'),
    simScrubber: document.getElementById('sim-scrubber'),
    simPercent: document.getElementById('sim-percent'),
  };

  function announce(msg) {
    el.statusRegion.textContent = '';
    requestAnimationFrame(() => {
      el.statusRegion.textContent = msg;
    });
  }

  // =========================================================================
  // Apply Language to DOM
  // =========================================================================

  function applyLanguage(newLang, persist = true) {
    const prevDefaultName = t().defaultMissionName;
    state.lang = newLang === 'tr' ? 'tr' : 'en';
    const dict = t();

    if (persist) {
      try {
        localStorage.setItem('survey-obstacle-lang', state.lang);
      } catch {
        // Ignore storage errors
      }
    }

    document.documentElement.lang = state.lang;
    document.title = dict.pageTitle;
    const metaDesc = document.querySelector('meta[name="description"]');
    if (metaDesc) metaDesc.setAttribute('content', dict.pageDescription);

    document.querySelectorAll('[data-i18n]').forEach((node) => {
      const key = node.dataset.i18n;
      if (typeof dict[key] === 'string') {
        node.textContent = dict[key];
      }
    });
    document.querySelectorAll('[data-i18n-title]').forEach((node) => {
      const key = node.dataset.i18nTitle;
      if (typeof dict[key] === 'string') {
        node.setAttribute('title', dict[key]);
      }
    });
    document.querySelectorAll('[data-i18n-aria]').forEach((node) => {
      const key = node.dataset.i18nAria;
      if (typeof dict[key] === 'string') {
        node.setAttribute('aria-label', dict[key]);
      }
    });
    document.querySelectorAll('[data-i18n-alt]').forEach((node) => {
      const key = node.dataset.i18nAlt;
      if (typeof dict[key] === 'string') {
        node.setAttribute('alt', dict[key]);
      }
    });

    el.langButtons.forEach((btn) => {
      btn.setAttribute('aria-pressed', btn.dataset.lang === state.lang ? 'true' : 'false');
    });

    // Update default mission filename only if user hasn't customized it
    if (!el.inputMissionName.value || el.inputMissionName.value === prevDefaultName) {
      el.inputMissionName.value = dict.defaultMissionName;
    }

    // Update preset obstacle display names
    state.obstacles.forEach((obs) => {
      if (obs.presetKey && dict.presetNames[obs.presetKey]) {
        obs.name = dict.presetNames[obs.presetKey];
      }
    });

    updateDrawBanner();
    updateCornerBanner();
    updateAutoOptimizeUI();
    if (state.surveyPolygon.length > 0 || state.lastResult) {
      recomputeAndRender();
    } else {
      updateSimControlsUI();
    }
  }

  el.langButtons.forEach((btn) => {
    btn.addEventListener('click', () => applyLanguage(btn.dataset.lang, true));
  });

  // =========================================================================
  // Toolbar Keyboard Navigation Fallback (when focusgroup unsupported)
  // =========================================================================

  if (!('focusGroup' in HTMLElement.prototype)) {
    const items = Array.from(el.toolbar.querySelectorAll('button'));
    items.forEach((btn, i) => btn.setAttribute('tabindex', i === 0 ? '0' : '-1'));
    el.toolbar.addEventListener('focusin', (e) => {
      const target = e.target.closest('button');
      if (!target || !items.includes(target)) return;
      items.forEach((btn) => btn.setAttribute('tabindex', btn === target ? '0' : '-1'));
    });
    el.toolbar.addEventListener('keydown', (e) => {
      const idx = items.indexOf(document.activeElement);
      if (idx < 0) return;
      let next = -1;
      if (e.key === 'ArrowRight') next = (idx + 1) % items.length;
      else if (e.key === 'ArrowLeft') next = (idx - 1 + items.length) % items.length;
      else if (e.key === 'Home') next = 0;
      else if (e.key === 'End') next = items.length - 1;
      if (next >= 0) {
        e.preventDefault();
        items[next].focus();
      }
    });
  }

  // =========================================================================
  // Mode Management & Drawing Workflow
  // =========================================================================

  function setMode(newMode) {
    state.mode = newMode;
    state.draftPoints = [];
    state.draftCircleCenter = null;
    state.draftCirclePreviewRadius = 0;
    if (newMode !== 'select') {
      state.selectedObstacleId = null;
      state.selectedVertexIndex = null;
    }
    layers.draft.clearLayers();

    el.toolButtons.forEach((btn) => {
      btn.setAttribute('aria-pressed', btn.dataset.mode === newMode ? 'true' : 'false');
    });

    el.mapContainer.classList.toggle('mode-draw', newMode !== 'select');
    updateDrawBanner();
    updateCornerBanner();
    if (state.lastResult) {
      renderMap(state.lastResult);
    } else {
      renderHandles();
    }
  }

  function updateDrawBanner() {
    if (state.mode === 'select') {
      el.drawBanner.hidden = true;
      return;
    }
    const dict = t();
    el.drawBanner.hidden = false;
    el.btnDrawUndo.hidden = state.mode === 'home' || state.mode === 'obstacle-circle';
    el.btnDrawFinish.hidden = state.mode === 'home' || state.mode === 'obstacle-circle';

    if (state.mode === 'survey') {
      el.drawBannerText.textContent =
        state.draftPoints.length === 0
          ? dict.drawSurveyStart
          : dict.drawSurveyProgress(state.draftPoints.length);
      el.btnDrawFinish.setAttribute('aria-disabled', state.draftPoints.length < 3 ? 'true' : 'false');
    } else if (state.mode === 'obstacle-poly') {
      el.drawBannerText.textContent =
        state.draftPoints.length === 0
          ? dict.drawObsStart
          : dict.drawObsProgress(state.draftPoints.length);
      el.btnDrawFinish.setAttribute('aria-disabled', state.draftPoints.length < 3 ? 'true' : 'false');
    } else if (state.mode === 'obstacle-circle') {
      el.drawBannerText.textContent = !state.draftCircleCenter
        ? dict.drawCircleStart
        : dict.drawCircleProgress(Math.max(3, Math.round(state.draftCirclePreviewRadius)));
    } else if (state.mode === 'home') {
      el.drawBannerText.textContent = dict.drawHomePrompt;
    }
  }

  function finishDraftPolygon() {
    if (state.draftPoints.length < 3) return;
    const dict = t();
    deactivateAutoOptimize();
    if (state.mode === 'survey') {
      state.surveyPolygon = state.draftPoints.map((p) => ({ lat: p.lat, lon: p.lon }));
      state.vertexOffsets = new Array(state.surveyPolygon.length).fill(0);
      state.selectedVertexIndex = null;
      state.options.startVertexIndex = null;
      announce(dict.annSurveyCreated(state.surveyPolygon.length));
    } else if (state.mode === 'obstacle-poly') {
      state.obstacles.push({
        id: nextObsId++,
        type: 'polygon',
        name: dict.newPolyObstacle(state.obstacles.length + 1),
        vertices: state.draftPoints.map((p) => ({ lat: p.lat, lon: p.lon })),
        inclusion: false,
      });
      announce(dict.annPolyAdded);
    }
    setMode('select');
    recomputeAndRender();
  }

  function renderDraft(cursorLatLng) {
    layers.draft.clearLayers();
    if (state.mode === 'survey' || state.mode === 'obstacle-poly') {
      const color = state.mode === 'survey' ? '#3b82f6' : '#ef4444';
      const pts = state.draftPoints.map((p) => [p.lat, p.lon]);
      if (pts.length >= 2) {
        L.polygon(pts, { color, weight: 2, dashArray: '6 4', fillOpacity: 0.14 }).addTo(layers.draft);
      }
      if (pts.length >= 1 && cursorLatLng) {
        L.polyline([pts[pts.length - 1], [cursorLatLng.lat, cursorLatLng.lng]], {
          color,
          weight: 2,
          dashArray: '4 4',
        }).addTo(layers.draft);
      }
      state.draftPoints.forEach((p, idx) => {
        const marker = L.circleMarker([p.lat, p.lon], {
          radius: idx === 0 && state.draftPoints.length >= 3 ? 7 : 5,
          color: '#fff',
          weight: 2,
          fillColor: idx === 0 ? '#facc15' : color,
          fillOpacity: 1,
        }).addTo(layers.draft);
        if (idx === 0 && state.draftPoints.length >= 3) {
          marker.on('click', (ev) => {
            L.DomEvent.stopPropagation(ev);
            finishDraftPolygon();
          });
        }
      });
    } else if (state.mode === 'obstacle-circle' && state.draftCircleCenter) {
      const center = state.draftCircleCenter;
      const r = Math.max(3, state.draftCirclePreviewRadius || 15);
      L.circle([center.lat, center.lon], {
        radius: r,
        color: '#ef4444',
        weight: 2,
        dashArray: '6 4',
        fillColor: '#ef4444',
        fillOpacity: 0.2,
      }).addTo(layers.draft);
      L.circleMarker([center.lat, center.lon], {
        radius: 5,
        color: '#fff',
        fillColor: '#ef4444',
        fillOpacity: 1,
      }).addTo(layers.draft);
    }
  }

  function startObstacleBodyDrag(obs, e) {
    if (state.mode !== 'select') return;
    if (e.originalEvent && e.originalEvent.button !== 0) return;
    L.DomEvent.stopPropagation(e);
    if (sim.running) pauseSim();
    state.selectedObstacleId = obs.id;
    obstacleDrag = {
      obs,
      startLatLng: e.latlng,
      origVertices: obs.type === 'polygon' ? obs.vertices.map((v) => ({ lat: v.lat, lon: v.lon })) : null,
      origCenter: obs.type === 'circle' ? { lat: obs.center.lat, lon: obs.center.lon } : null,
      moved: false,
    };
    map.dragging.disable();
    el.mapContainer.classList.add('dragging-obstacle');
    layers.handles.clearLayers();
    renderObstacleList();
  }

  function finishObstacleBodyDrag() {
    if (!obstacleDrag) return;
    const wasMoved = obstacleDrag.moved;
    obstacleDrag = null;
    map.dragging.enable();
    el.mapContainer.classList.remove('dragging-obstacle');
    if (wasMoved) deactivateAutoOptimize();
    recomputeAndRender();
    if (wasMoved) {
      // Suppress accidental map click right after drag release
      ignoreNextMapClick = true;
      setTimeout(() => {
        ignoreNextMapClick = false;
      }, 60);
    }
  }

  let ignoreNextMapClick = false;
  window.addEventListener('mouseup', finishObstacleBodyDrag);

  map.on('click', (e) => {
    if (ignoreNextMapClick) return;
    const coord = { lat: e.latlng.lat, lon: e.latlng.lng };
    if (state.mode === 'select') {
      let changed = false;
      if (state.selectedObstacleId !== null) {
        state.selectedObstacleId = null;
        changed = true;
      }
      if (state.selectedVertexIndex !== null) {
        state.selectedVertexIndex = null;
        changed = true;
      }
      if (changed) {
        updateCornerBanner();
        if (state.lastResult) renderMap(state.lastResult);
        renderObstacleList();
      }
      return;
    }
    if (state.mode === 'survey' || state.mode === 'obstacle-poly') {
      if (state.draftPoints.length >= 3) {
        const firstPx = map.latLngToContainerPoint([state.draftPoints[0].lat, state.draftPoints[0].lon]);
        const currPx = map.latLngToContainerPoint(e.latlng);
        if (firstPx.distanceTo(currPx) < 14) {
          finishDraftPolygon();
          return;
        }
      }
      state.draftPoints.push(coord);
      updateDrawBanner();
      renderDraft(e.latlng);
    } else if (state.mode === 'obstacle-circle') {
      if (!state.draftCircleCenter) {
        state.draftCircleCenter = coord;
        state.draftCirclePreviewRadius = 15;
        updateDrawBanner();
        renderDraft(e.latlng);
      } else {
        const radius = Math.max(3, Math.round(P.geoDistance(state.draftCircleCenter, coord)));
        deactivateAutoOptimize();
        state.obstacles.push({
          id: nextObsId++,
          type: 'circle',
          name: t().newCircleObstacle(state.obstacles.length + 1),
          center: state.draftCircleCenter,
          radius,
          inclusion: false,
        });
        announce(t().annCircleAdded(radius));
        setMode('select');
        recomputeAndRender();
      }
    } else if (state.mode === 'home') {
      deactivateAutoOptimize();
      state.homePosition = coord;
      announce(t().annHomeUpdated);
      setMode('select');
      recomputeAndRender();
    }
  });

  map.on('mousemove', (e) => {
    if (obstacleDrag) {
      const dLat = e.latlng.lat - obstacleDrag.startLatLng.lat;
      const dLon = e.latlng.lng - obstacleDrag.startLatLng.lng;
      if (Math.abs(dLat) > 1e-8 || Math.abs(dLon) > 1e-8) {
        obstacleDrag.moved = true;
        deactivateAutoOptimize();
      }
      if (obstacleDrag.obs.type === 'polygon') {
        obstacleDrag.obs.vertices = obstacleDrag.origVertices.map((v) => ({
          lat: v.lat + dLat,
          lon: v.lon + dLon,
        }));
      } else if (obstacleDrag.obs.type === 'circle') {
        obstacleDrag.obs.center = {
          lat: obstacleDrag.origCenter.lat + dLat,
          lon: obstacleDrag.origCenter.lon + dLon,
        };
      }
      recomputeAndRenderLight();
      return;
    }
    if (state.mode === 'survey' || state.mode === 'obstacle-poly') {
      if (state.draftPoints.length > 0) renderDraft(e.latlng);
    } else if (state.mode === 'obstacle-circle' && state.draftCircleCenter) {
      state.draftCirclePreviewRadius = P.geoDistance(state.draftCircleCenter, {
        lat: e.latlng.lat,
        lon: e.latlng.lng,
      });
      updateDrawBanner();
      renderDraft(e.latlng);
    }
  });

  map.on('dblclick', (e) => {
    if (state.mode === 'survey' || state.mode === 'obstacle-poly') {
      L.DomEvent.stopPropagation(e);
      if (state.draftPoints.length > 3) {
        const a = state.draftPoints[state.draftPoints.length - 1];
        const b = state.draftPoints[state.draftPoints.length - 2];
        if (P.geoDistance(a, b) < 0.5) state.draftPoints.pop();
      }
      finishDraftPolygon();
    }
  });

  document.addEventListener('keydown', (e) => {
    if (e.target && ['INPUT', 'TEXTAREA'].includes(e.target.tagName)) return;
    if (e.key === 'Escape' && state.mode !== 'select') {
      setMode('select');
    } else if (e.key === 'Enter' && (state.mode === 'survey' || state.mode === 'obstacle-poly')) {
      finishDraftPolygon();
    } else if ((e.key === 'Backspace' || (e.ctrlKey && e.key.toLowerCase() === 'z')) && state.draftPoints.length > 0) {
      e.preventDefault();
      state.draftPoints.pop();
      updateDrawBanner();
      renderDraft(null);
    }
  });

  // =========================================================================
  // Core Recompute & Map Rendering
  // =========================================================================

  function ensureVertexOffsetsAligned() {
    const n = state.surveyPolygon.length;
    while (state.vertexOffsets.length < n) state.vertexOffsets.push(0);
    if (state.vertexOffsets.length > n) state.vertexOffsets.length = n;
    if (state.selectedVertexIndex !== null && state.selectedVertexIndex >= n) {
      state.selectedVertexIndex = null;
    }
    if (state.options.startVertexIndex !== null && state.options.startVertexIndex >= n) {
      state.options.startVertexIndex = null;
    }
  }

  function updateAutoOptimizeUI() {
    const dict = t();
    const canOptimize = state.surveyPolygon.length >= 3;
    el.btnAutoOptimize.setAttribute('aria-disabled', canOptimize ? 'false' : 'true');
    const active = Boolean(state.autoOptimize.active && canOptimize);
    el.btnAutoOptimize.setAttribute('aria-pressed', active ? 'true' : 'false');
    el.autoOptimizePill.hidden = !active;

    if (active && state.autoOptimize.bestDistance !== null) {
      el.autoOptimizeStatus.hidden = false;
      const distStr = formatDist(state.autoOptimize.bestDistance);
      if (state.autoOptimize.improvementMeters > 0.5) {
        el.autoOptimizeStatus.textContent = dict.autoOptStatusSaved(
          state.autoOptimize.bestAngle,
          distStr,
          formatDist(state.autoOptimize.improvementMeters)
        );
      } else {
        el.autoOptimizeStatus.textContent = dict.autoOptStatusOptimal(state.autoOptimize.bestAngle, distStr);
      }
    } else {
      el.autoOptimizeStatus.hidden = true;
    }
  }

  function deactivateAutoOptimize() {
    if (!state.autoOptimize.active) return;
    state.autoOptimize.active = false;
    updateAutoOptimizeUI();
  }

  function runAutoOptimize() {
    if (state.surveyPolygon.length < 3) return;
    ensureVertexOffsetsAligned();
    const opt = P.findOptimalSurveyPlan({
      surveyPolygon: state.surveyPolygon,
      obstacles: state.obstacles,
      options: {
        ...state.options,
        vertexOffsets: state.vertexOffsets,
        lang: state.lang,
        homePosition: state.homePosition,
      },
    });
    if (!opt.ok) {
      deactivateAutoOptimize();
      recomputeAndRender();
      return;
    }

    state.options.gridAngle = opt.bestAngle;
    if (state.options.startVertexIndex === null) {
      state.options.entryPoint = opt.bestEntryPoint;
    }
    state.options.optimizeOrder = true;
    syncControlsFromOptions();

    state.autoOptimize = {
      active: true,
      bestAngle: opt.bestAngle,
      bestEntryPoint: opt.bestEntryPoint,
      bestDistance: opt.result.stats.totalDistance,
      improvementMeters: opt.improvementMeters,
      evaluatedCount: opt.evaluatedCount,
    };
    updateAutoOptimizeUI();
    recomputeAndRender();
    announce(t().annAutoOptApplied(opt.bestAngle, formatDist(opt.result.stats.totalDistance)));
  }

  function clearStartCorner() {
    if (state.options.startVertexIndex === null) return;
    state.options.startVertexIndex = null;
    deactivateAutoOptimize();
    announce(t().annStartCornerCleared);
    recomputeAndRender();
  }

  function updateCornerBanner() {
    ensureVertexOffsetsAligned();
    const dict = t();

    // Sync sidebar entry-corner status
    const startIdx = state.options.startVertexIndex;
    if (startIdx !== null && startIdx < state.surveyPolygon.length) {
      el.startCornerStatus.hidden = false;
      el.startCornerStatusText.textContent = dict.cornerStartStatus(startIdx + 1);
      el.entryBtns.forEach((b) => b.setAttribute('aria-pressed', 'false'));
    } else {
      el.startCornerStatus.hidden = true;
      el.entryBtns.forEach((b) =>
        b.setAttribute('aria-pressed', Number(b.dataset.entry) === state.options.entryPoint ? 'true' : 'false')
      );
    }

    const idx = state.selectedVertexIndex;
    if (state.mode !== 'select' || idx === null || idx < 0 || idx >= state.surveyPolygon.length) {
      el.cornerBanner.hidden = true;
      return;
    }

    el.cornerBanner.hidden = false;
    el.cornerBannerTitle.textContent = dict.cornerTitle(idx + 1);
    const isStartCorner = state.options.startVertexIndex === idx;
    el.cornerStartBadge.hidden = !isStartCorner;
    el.btnCornerToggleStart.dataset.action = isStartCorner ? 'clear' : 'set';
    el.btnCornerToggleStart.textContent = isStartCorner ? dict.cornerClearStartBtn : dict.cornerSetStartBtn;

    const val = Number(state.vertexOffsets[idx]) || 0;
    el.inputCornerOffset.value = String(Math.max(-25, Math.min(30, val)));
    el.numCornerOffset.value = String(val);

    const anyCustom = state.vertexOffsets.some((o) => Math.abs(o) > 1e-6);
    el.btnCornersResetAll.hidden = !anyCustom;
  }

  function renderSurveyLayers(result) {
    if (state.surveyPolygon.length < 3) return;
    if (result && result.boundaryAdjusted) {
      // Original outer polygon shown as subtle dashed frame
      L.polygon(
        state.surveyPolygon.map((c) => [c.lat, c.lon]),
        {
          color: '#60a5fa',
          weight: 1.8,
          dashArray: '6 5',
          fillColor: '#3b82f6',
          fillOpacity: 0.05,
          interactive: false,
        }
      ).addTo(layers.survey);

      // Effective shrunk/expanded inner area
      if (result.effectiveSurveyRingsGeo) {
        for (const ring of result.effectiveSurveyRingsGeo) {
          if (ring.length < 3) continue;
          L.polygon(
            ring.map((c) => [c.lat, c.lon]),
            {
              color: '#2dd4bf',
              weight: 2.3,
              fillColor: '#14b8a6',
              fillOpacity: 0.14,
              interactive: false,
            }
          ).addTo(layers.survey);
        }
      }

      // Corner shift connector ticks
      if (result.adjustedVerticesGeo && result.adjustedVerticesGeo.length === state.surveyPolygon.length) {
        for (let i = 0; i < state.surveyPolygon.length; ++i) {
          const orig = state.surveyPolygon[i];
          const adj = result.adjustedVerticesGeo[i];
          if (P.geoDistance(orig, adj) > 0.15) {
            L.polyline(
              [
                [orig.lat, orig.lon],
                [adj.lat, adj.lon],
              ],
              {
                color: '#2dd4bf',
                weight: 1.4,
                dashArray: '3 3',
                opacity: 0.85,
                interactive: false,
              }
            ).addTo(layers.survey);
          }
        }
      }
    } else {
      L.polygon(
        state.surveyPolygon.map((c) => [c.lat, c.lon]),
        {
          color: '#60a5fa',
          weight: 2.2,
          fillColor: '#3b82f6',
          fillOpacity: 0.14,
          interactive: false,
        }
      ).addTo(layers.survey);
    }
  }

  function recomputeAndRender() {
    ensureVertexOffsetsAligned();
    const planOptions = {
      ...state.options,
      vertexOffsets: state.vertexOffsets,
      lang: state.lang,
      homePosition: state.homePosition,
    };
    const result = P.planSurvey({
      surveyPolygon: state.surveyPolygon,
      obstacles: state.obstacles,
      options: planOptions,
    });
    state.lastResult = result;

    renderMap(result);
    renderStats(result);
    renderObstacleList();
    updateCornerBanner();
    updateAutoOptimizeUI();
    updateExportState(result);
    syncSimulationTrack(result);
  }

  function renderMap(result) {
    layers.survey.clearLayers();
    layers.clearance.clearLayers();
    layers.obstacles.clearLayers();
    layers.route.clearLayers();
    layers.waypoints.clearLayers();

    renderSurveyLayers(result);

    if (state.options.showClearance && result.expandedObstacleRingsGeo) {
      for (const ring of result.expandedObstacleRingsGeo) {
        if (ring.length < 3) continue;
        L.polygon(
          ring.map((c) => [c.lat, c.lon]),
          {
            color: '#f59e0b',
            weight: 1.5,
            dashArray: '5 4',
            fillColor: '#f59e0b',
            fillOpacity: 0.1,
            interactive: false,
          }
        ).addTo(layers.clearance);
      }
    }

    const canDragObs = state.mode === 'select';
    const dict = t();
    for (const obs of state.obstacles) {
      const label = obstacleDisplayName(obs);
      const isSelected = obs.id === state.selectedObstacleId;
      const strokeColor = isSelected ? '#facc15' : obs.inclusion ? '#22c55e' : '#ef4444';
      const fillColor = obs.inclusion ? '#22c55e' : '#ef4444';
      const commonStyle = {
        color: strokeColor,
        weight: isSelected ? 3.2 : 2.2,
        fillColor,
        fillOpacity: isSelected ? 0.44 : obs.inclusion ? 0.1 : 0.34,
        interactive: canDragObs,
        className: canDragObs ? 'obstacle-draggable' : '',
      };

      if (obs.type === 'polygon' && obs.vertices.length >= 3) {
        const shape = L.polygon(
          obs.vertices.map((c) => [c.lat, c.lon]),
          commonStyle
        )
          .bindTooltip(canDragObs ? dict.obstacleDragTooltip(label) : label, { sticky: true })
          .addTo(layers.obstacles);
        if (canDragObs) {
          shape.on('mousedown', (e) => startObstacleBodyDrag(obs, e));
          shape.on('click', (e) => L.DomEvent.stopPropagation(e));
        }
      } else if (obs.type === 'circle' && obs.center && obs.radius > 0) {
        const shape = L.circle([obs.center.lat, obs.center.lon], {
          radius: obs.radius,
          ...commonStyle,
        })
          .bindTooltip(canDragObs ? `${dict.obstacleDragTooltip(label)} (r=${obs.radius} m)` : `${label} (r=${obs.radius} m)`, {
            sticky: true,
          })
          .addTo(layers.obstacles);
        if (canDragObs) {
          shape.on('mousedown', (e) => startObstacleBodyDrag(obs, e));
          shape.on('click', (e) => L.DomEvent.stopPropagation(e));
        }
      }
    }

    if (result.ok && result.waypoints.length >= 2) {
      if (state.homePosition && state.options.routeApproach && result.approachPoints.length >= 2) {
        L.polyline(
          result.approachPoints.map((c) => [c.lat, c.lon]),
          { color: '#22c55e', weight: 2.8, dashArray: '7 5', opacity: 0.9 }
        ).addTo(layers.route);
      }

      for (const seg of result.transitSegments) {
        L.polyline(
          [
            [seg[0].lat, seg[0].lon],
            [seg[1].lat, seg[1].lon],
          ],
          { color: '#38bdf8', weight: 2.8, dashArray: '6 5', opacity: 0.95 }
        ).addTo(layers.route);
      }

      for (const seg of result.coverageSegments) {
        L.polyline(
          [
            [seg[0].lat, seg[0].lon],
            [seg[1].lat, seg[1].lon],
          ],
          { color: '#facc15', weight: 3.6, opacity: 1 }
        ).addTo(layers.route);
      }

      if (state.homePosition && state.options.routeReturn && result.departurePoints.length >= 2) {
        L.polyline(
          result.departurePoints.map((c) => [c.lat, c.lon]),
          { color: '#22c55e', weight: 2.4, dashArray: '4 6', opacity: 0.85 }
        ).addTo(layers.route);
      }

      if (state.options.showWaypoints) {
        const step = result.waypoints.length > 260 ? Math.ceil(result.waypoints.length / 260) : 1;
        for (let i = 0; i < result.waypoints.length; i += step) {
          const wp = result.waypoints[i];
          const extraClass =
            wp.coordType === P.CoordType.Interior
              ? 'wp-detour'
              : wp.coordType === P.CoordType.Turnaround
              ? 'wp-turnaround'
              : '';
          const icon = L.divIcon({
            className: '',
            html: `<div class="wp-badge ${extraClass}">${wp.seq}</div>`,
            iconSize: [22, 22],
            iconAnchor: [11, 11],
          });
          L.marker([wp.coord.lat, wp.coord.lon], { icon, interactive: true })
            .bindTooltip(`WP ${wp.seq} — ${P.coordTypeLabel(wp.coordType, state.lang)}`)
            .addTo(layers.waypoints);
        }
      }
    }

    renderHandles();
  }

  function renderHandles() {
    layers.handles.clearLayers();
    if (state.mode !== 'select') return;
    const dict = t();

    const makeIcon = (cls, size = 12) =>
      L.divIcon({ className: '', html: `<div class="${cls}"></div>`, iconSize: [size, size], iconAnchor: [size / 2, size / 2] });

    if (state.surveyPolygon.length >= 3) {
      ensureVertexOffsetsAligned();
      const poly = state.surveyPolygon;
      for (let i = 0; i < poly.length; ++i) {
        const isStart = state.options.startVertexIndex === i;
        const isSelected = state.selectedVertexIndex === i;
        const offset = Number(state.vertexOffsets[i]) || 0;
        const classes = ['vertex-handle'];
        if (isStart) classes.push('vertex-start');
        if (isSelected) classes.push('vertex-selected');
        if (Math.abs(offset) > 1e-6) classes.push('vertex-has-offset');

        const cornerIcon = L.divIcon({
          className: '',
          html: `<div class="${classes.join(' ')}">${i + 1}</div>`,
          iconSize: [20, 20],
          iconAnchor: [10, 10],
        });

        const marker = L.marker([poly[i].lat, poly[i].lon], {
          draggable: true,
          icon: cornerIcon,
          zIndexOffset: isSelected ? 680 : isStart ? 620 : 500,
        })
          .bindTooltip(dict.cornerTooltip(i + 1, offset, isStart))
          .addTo(layers.handles);

        let wasDragged = false;
        marker.on('dragstart', () => {
          wasDragged = false;
          if (sim.running) pauseSim();
        });
        marker.on('drag', (e) => {
          wasDragged = true;
          deactivateAutoOptimize();
          const ll = e.target.getLatLng();
          poly[i] = { lat: ll.lat, lon: ll.lng };
          recomputeAndRenderLight();
        });
        marker.on('dragend', () => {
          recomputeAndRender();
          setTimeout(() => {
            wasDragged = false;
          }, 50);
        });
        marker.on('click', (e) => {
          L.DomEvent.stopPropagation(e);
          if (wasDragged) return;
          state.selectedObstacleId = null;
          state.selectedVertexIndex = i;
          if (state.options.startVertexIndex !== i) {
            deactivateAutoOptimize();
            state.options.startVertexIndex = i;
            announce(dict.annCornerSelected(i + 1));
          }
          recomputeAndRender();
        });
        marker.on('contextmenu', (e) => {
          L.DomEvent.stopPropagation(e);
          if (poly.length > 3) {
            deactivateAutoOptimize();
            poly.splice(i, 1);
            state.vertexOffsets.splice(i, 1);
            if (state.selectedVertexIndex === i) state.selectedVertexIndex = null;
            else if (state.selectedVertexIndex !== null && state.selectedVertexIndex > i) state.selectedVertexIndex--;
            if (state.options.startVertexIndex === i) state.options.startVertexIndex = null;
            else if (state.options.startVertexIndex !== null && state.options.startVertexIndex > i) {
              state.options.startVertexIndex--;
            }
            recomputeAndRender();
          }
        });

        const next = poly[(i + 1) % poly.length];
        const mid = { lat: (poly[i].lat + next.lat) * 0.5, lon: (poly[i].lon + next.lon) * 0.5 };
        const midMarker = L.marker([mid.lat, mid.lon], {
          icon: makeIcon('vertex-handle vertex-midpoint', 9),
          zIndexOffset: 400,
        })
          .bindTooltip(dict.midpointTooltip)
          .addTo(layers.handles);
        midMarker.on('click', (e) => {
          L.DomEvent.stopPropagation(e);
          deactivateAutoOptimize();
          poly.splice(i + 1, 0, mid);
          state.vertexOffsets.splice(i + 1, 0, 0);
          if (state.selectedVertexIndex !== null && state.selectedVertexIndex > i) state.selectedVertexIndex++;
          if (state.options.startVertexIndex !== null && state.options.startVertexIndex > i) {
            state.options.startVertexIndex++;
          }
          recomputeAndRender();
        });
      }
    }

    for (const obs of state.obstacles) {
      const label = obstacleDisplayName(obs);
      if (obs.type === 'polygon') {
        // Centroid drag handle to move the entire polygon obstacle (touch & mouse friendly)
        if (obs.vertices.length >= 3) {
          let sumLat = 0;
          let sumLon = 0;
          for (const v of obs.vertices) {
            sumLat += v.lat;
            sumLon += v.lon;
          }
          const centroid = { lat: sumLat / obs.vertices.length, lon: sumLon / obs.vertices.length };
          let moveStart = null;
          let origVerts = null;
          const moveIcon = L.divIcon({
            className: '',
            html: '<div class="poly-move-handle" aria-hidden="true">✥</div>',
            iconSize: [22, 22],
            iconAnchor: [11, 11],
          });
          const moveMarker = L.marker([centroid.lat, centroid.lon], {
            draggable: true,
            icon: moveIcon,
            zIndexOffset: 640,
          })
            .bindTooltip(dict.polyMoveHandleTooltip(label))
            .addTo(layers.handles);

          moveMarker.on('dragstart', (e) => {
            if (sim.running) pauseSim();
            state.selectedObstacleId = obs.id;
            el.mapContainer.classList.add('dragging-obstacle');
            moveStart = e.target.getLatLng();
            origVerts = obs.vertices.map((v) => ({ lat: v.lat, lon: v.lon }));
          });
          moveMarker.on('drag', (e) => {
            if (!moveStart || !origVerts) return;
            deactivateAutoOptimize();
            const ll = e.target.getLatLng();
            const dLat = ll.lat - moveStart.lat;
            const dLon = ll.lng - moveStart.lng;
            obs.vertices = origVerts.map((v) => ({ lat: v.lat + dLat, lon: v.lon + dLon }));
            recomputeAndRenderLight();
          });
          moveMarker.on('dragend', () => {
            moveStart = null;
            origVerts = null;
            el.mapContainer.classList.remove('dragging-obstacle');
            recomputeAndRender();
          });
        }

        for (let i = 0; i < obs.vertices.length; ++i) {
          const m = L.marker([obs.vertices[i].lat, obs.vertices[i].lon], {
            draggable: true,
            icon: makeIcon('vertex-handle vertex-obstacle', 12),
            zIndexOffset: 600,
          }).addTo(layers.handles);
          m.on('dragstart', () => {
            if (sim.running) pauseSim();
            state.selectedObstacleId = obs.id;
          });
          m.on('drag', (e) => {
            deactivateAutoOptimize();
            const ll = e.target.getLatLng();
            obs.vertices[i] = { lat: ll.lat, lon: ll.lng };
            recomputeAndRenderLight();
          });
          m.on('dragend', () => recomputeAndRender());
          m.on('contextmenu', (e) => {
            L.DomEvent.stopPropagation(e);
            if (obs.vertices.length > 3) {
              deactivateAutoOptimize();
              obs.vertices.splice(i, 1);
              recomputeAndRender();
            }
          });
        }
      } else if (obs.type === 'circle') {
        const centerMarker = L.marker([obs.center.lat, obs.center.lon], {
          draggable: true,
          icon: makeIcon('circle-center-handle', 14),
          zIndexOffset: 650,
        })
          .bindTooltip(dict.circleMoveTooltip(label))
          .addTo(layers.handles);
        centerMarker.on('dragstart', () => {
          if (sim.running) pauseSim();
          state.selectedObstacleId = obs.id;
          el.mapContainer.classList.add('dragging-obstacle');
        });
        centerMarker.on('drag', (e) => {
          deactivateAutoOptimize();
          const ll = e.target.getLatLng();
          obs.center = { lat: ll.lat, lon: ll.lng };
          recomputeAndRenderLight();
        });
        centerMarker.on('dragend', () => {
          el.mapContainer.classList.remove('dragging-obstacle');
          recomputeAndRender();
        });

        const edgeCoord = P.geoAtDistanceAndAzimuth(obs.center, obs.radius, 90);
        const radiusMarker = L.marker([edgeCoord.lat, edgeCoord.lon], {
          draggable: true,
          icon: makeIcon('circle-radius-handle', 12),
          zIndexOffset: 660,
        })
          .bindTooltip(dict.circleRadiusTooltip(obs.radius))
          .addTo(layers.handles);
        radiusMarker.on('drag', (e) => {
          deactivateAutoOptimize();
          const ll = e.target.getLatLng();
          obs.radius = Math.max(2, Math.round(P.geoDistance(obs.center, { lat: ll.lat, lon: ll.lng })));
          recomputeAndRenderLight();
        });
        radiusMarker.on('dragend', () => recomputeAndRender());
      }
    }

    if (state.homePosition) {
      const homeIcon = L.divIcon({
        className: '',
        html: '<div class="home-marker">H</div>',
        iconSize: [28, 28],
        iconAnchor: [14, 14],
      });
      const hm = L.marker([state.homePosition.lat, state.homePosition.lon], {
        draggable: true,
        icon: homeIcon,
        zIndexOffset: 700,
      })
        .bindTooltip(dict.homeTooltip)
        .addTo(layers.handles);
      hm.on('drag', (e) => {
        deactivateAutoOptimize();
        const ll = e.target.getLatLng();
        state.homePosition = { lat: ll.lat, lon: ll.lng };
        recomputeAndRenderLight();
      });
      hm.on('dragend', () => recomputeAndRender());
      hm.on('contextmenu', (e) => {
        L.DomEvent.stopPropagation(e);
        deactivateAutoOptimize();
        state.homePosition = null;
        recomputeAndRender();
      });
    }
  }

  let rafPending = false;
  function recomputeAndRenderLight() {
    if (rafPending) return;
    rafPending = true;
    requestAnimationFrame(() => {
      rafPending = false;
      const result = P.planSurvey({
        surveyPolygon: state.surveyPolygon,
        obstacles: state.obstacles,
        options: {
          ...state.options,
          vertexOffsets: state.vertexOffsets,
          lang: state.lang,
          homePosition: state.homePosition,
        },
      });
      state.lastResult = result;

      layers.survey.clearLayers();
      layers.clearance.clearLayers();
      layers.obstacles.clearLayers();
      layers.route.clearLayers();
      layers.waypoints.clearLayers();
      clearSimMapOverlay();

      renderSurveyLayers(result);
      if (state.options.showClearance && result.expandedObstacleRingsGeo) {
        for (const ring of result.expandedObstacleRingsGeo) {
          if (ring.length >= 3) {
            L.polygon(ring.map((c) => [c.lat, c.lon]), {
              color: '#f59e0b',
              weight: 1.5,
              dashArray: '5 4',
              fillColor: '#f59e0b',
              fillOpacity: 0.1,
              interactive: false,
            }).addTo(layers.clearance);
          }
        }
      }
      for (const obs of state.obstacles) {
        const isSelected = obs.id === state.selectedObstacleId;
        const strokeColor = isSelected ? '#facc15' : obs.inclusion ? '#22c55e' : '#ef4444';
        if (obs.type === 'polygon' && obs.vertices.length >= 3) {
          L.polygon(obs.vertices.map((c) => [c.lat, c.lon]), {
            color: strokeColor,
            weight: isSelected ? 3.2 : 2.2,
            fillColor: obs.inclusion ? '#22c55e' : '#ef4444',
            fillOpacity: isSelected ? 0.44 : obs.inclusion ? 0.1 : 0.34,
            interactive: false,
          }).addTo(layers.obstacles);
        } else if (obs.type === 'circle' && obs.center && obs.radius > 0) {
          L.circle([obs.center.lat, obs.center.lon], {
            radius: obs.radius,
            color: strokeColor,
            weight: isSelected ? 3.2 : 2.2,
            fillColor: obs.inclusion ? '#22c55e' : '#ef4444',
            fillOpacity: isSelected ? 0.44 : obs.inclusion ? 0.1 : 0.34,
            interactive: false,
          }).addTo(layers.obstacles);
        }
      }
      if (result.ok && result.waypoints.length >= 2) {
        if (state.homePosition && state.options.routeApproach && result.approachPoints.length >= 2) {
          L.polyline(result.approachPoints.map((c) => [c.lat, c.lon]), {
            color: '#22c55e',
            weight: 2.8,
            dashArray: '7 5',
          }).addTo(layers.route);
        }
        for (const seg of result.transitSegments) {
          L.polyline([[seg[0].lat, seg[0].lon], [seg[1].lat, seg[1].lon]], {
            color: '#38bdf8',
            weight: 2.8,
            dashArray: '6 5',
          }).addTo(layers.route);
        }
        for (const seg of result.coverageSegments) {
          L.polyline([[seg[0].lat, seg[0].lon], [seg[1].lat, seg[1].lon]], {
            color: '#facc15',
            weight: 3.6,
          }).addTo(layers.route);
        }
        if (state.homePosition && state.options.routeReturn && result.departurePoints.length >= 2) {
          L.polyline(result.departurePoints.map((c) => [c.lat, c.lon]), {
            color: '#22c55e',
            weight: 2.4,
            dashArray: '4 6',
          }).addTo(layers.route);
        }
      }
      renderStats(result);
      updateExportState(result);
    });
  }

  // =========================================================================
  // Stats, Obstacle List & Export UI
  // =========================================================================

  function formatDist(m) {
    if (!Number.isFinite(m)) return '—';
    return m >= 1000 ? `${(m / 1000).toFixed(2)} km` : `${m.toFixed(1)} m`;
  }

  function formatDuration(sec) {
    if (!Number.isFinite(sec)) return '—';
    const mins = Math.floor(sec / 60);
    const rem = Math.round(sec % 60);
    return mins > 0 ? t().durationMinSec(mins, rem) : t().durationSec(rem);
  }

  function formatArea(sqM) {
    if (!Number.isFinite(sqM)) return '—';
    return sqM >= 10000 ? `${(sqM / 10000).toFixed(2)} ha` : `${Math.round(sqM)} m²`;
  }

  function renderStats(result) {
    if (!result.ok) {
      el.errorBox.hidden = false;
      el.errorBox.textContent = result.error;
      el.statTotalDist.textContent = '—';
      el.statSplitDist.textContent = '—';
      el.statCounts.textContent = '—';
      el.statAreaTime.textContent = '—';
      el.statOptBadge.hidden = true;
      return;
    }

    const dict = t();
    el.errorBox.hidden = true;
    const s = result.stats;
    el.statTotalDist.textContent = formatDist(s.totalDistance);
    el.statSplitDist.textContent = `${formatDist(s.coverageDistance)} / ${formatDist(s.transitDistance)}`;
    el.statCounts.textContent = dict.statCountsVal(s.transectCount, s.waypointCount);
    el.statAreaTime.textContent = `${formatArea(s.effectiveAreaSqM)} · ${formatDuration(s.estimatedTimeSeconds)}`;

    if (s.savedBy2Opt > 1) {
      el.statOptBadge.hidden = false;
      el.statOptBadge.textContent = dict.optSavings(formatDist(s.savedBy2Opt), s.savedBy2OptPercent.toFixed(1));
    } else {
      el.statOptBadge.hidden = true;
    }
  }

  function renderObstacleList() {
    const dict = t();
    el.obstacleCount.textContent = String(state.obstacles.length);
    el.obstacleEmpty.hidden = state.obstacles.length > 0;
    el.obstacleList.innerHTML = '';

    state.obstacles.forEach((obs) => {
      const label = obstacleDisplayName(obs);
      const li = document.createElement('li');
      li.className = obs.id === state.selectedObstacleId ? 'obstacle-item selected' : 'obstacle-item';
      li.addEventListener('click', (ev) => {
        if (ev.target && ev.target.closest('button, input')) return;
        state.selectedObstacleId = obs.id;
        if (state.lastResult) renderMap(state.lastResult);
        renderObstacleList();
      });

      const top = document.createElement('div');
      top.className = 'obstacle-item-top';

      const title = document.createElement('span');
      title.className = 'obstacle-title';
      const dot = document.createElement('i');
      dot.className = 'obs-dot';
      const nameText = document.createElement('span');
      nameText.textContent =
        obs.type === 'circle' ? `${label} (${obs.radius} m)` : `${label} (${dict.verticesCount(obs.vertices.length)})`;
      title.append(dot, nameText);

      const actions = document.createElement('div');
      actions.className = 'obstacle-actions';

      const delBtn = document.createElement('button');
      delBtn.type = 'button';
      delBtn.className = 'tiny-btn';
      delBtn.textContent = dict.deleteBtn;
      delBtn.setAttribute('aria-label', dict.deleteObsAria(label));
      delBtn.addEventListener('click', () => {
        deactivateAutoOptimize();
        state.obstacles = state.obstacles.filter((o) => o.id !== obs.id);
        if (state.selectedObstacleId === obs.id) state.selectedObstacleId = null;
        announce(dict.annObsDeleted(label));
        recomputeAndRender();
      });
      actions.append(delBtn);

      top.append(title, actions);
      li.append(top);

      if (obs.type === 'circle') {
        const radiusRow = document.createElement('div');
        radiusRow.className = 'obstacle-radius-row';
        const lbl = document.createElement('label');
        lbl.textContent = dict.radiusLabel;
        const slider = document.createElement('input');
        slider.type = 'range';
        slider.min = '2';
        slider.max = '100';
        slider.step = '1';
        slider.value = String(obs.radius);
        slider.setAttribute('aria-label', dict.radiusAria(label));
        const valSpan = document.createElement('span');
        valSpan.textContent = `${obs.radius} m`;

        slider.addEventListener('input', () => {
          deactivateAutoOptimize();
          obs.radius = Number(slider.value);
          valSpan.textContent = `${obs.radius} m`;
          nameText.textContent = `${label} (${obs.radius} m)`;
          recomputeAndRenderLight();
        });
        slider.addEventListener('change', () => recomputeAndRender());

        radiusRow.append(lbl, slider, valSpan);
        li.append(radiusRow);
      }

      el.obstacleList.append(li);
    });
  }

  function updateExportState(result) {
    const disabled = !result || !result.ok || result.waypoints.length < 2;
    [el.btnExportKml, el.btnExportPlan, el.btnExportGeojson].forEach((btn) => {
      btn.setAttribute('aria-disabled', disabled ? 'true' : 'false');
    });
  }

  function fitToMission() {
    const pts = [...state.surveyPolygon];
    if (state.homePosition) pts.push(state.homePosition);
    for (const obs of state.obstacles) {
      if (obs.type === 'polygon') pts.push(...obs.vertices);
      else if (obs.type === 'circle' && obs.center) pts.push(obs.center);
    }
    if (pts.length === 0) return;
    const bounds = L.latLngBounds(pts.map((c) => [c.lat, c.lon]));
    map.fitBounds(bounds.pad(0.18));
  }

  function downloadBlob(content, filename, mimeType) {
    const blob = new Blob([content], { type: mimeType });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    a.remove();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  }

  function sanitizeFilename(raw) {
    const clean = String(raw || '')
      .trim()
      .replace(/[^a-zA-Z0-9_\-ğüşıöçĞÜŞİÖÇ ]+/g, '')
      .replace(/\s+/g, '-');
    return clean || t().defaultMissionName;
  }

  // =========================================================================
  // Flight / Drive Simulation Controller
  // =========================================================================

  const SIM_PHASE_COLORS = {
    coverage: '#fde047',
    detour: '#38bdf8',
    turnaround: '#c084fc',
    approach: '#4ade80',
    return: '#4ade80',
    hover: '#fb923c',
  };

  function phaseLabel(phase) {
    const dict = t();
    switch (phase) {
      case 'approach':
        return dict.simPhaseApproach;
      case 'coverage':
        return dict.simPhaseCoverage;
      case 'detour':
        return dict.simPhaseDetour;
      case 'turnaround':
        return dict.simPhaseTurnaround;
      case 'return':
        return dict.simPhaseReturn;
      case 'hover':
        return dict.simPhaseHover;
      case 'done':
        return dict.simPhaseDone;
      default:
        return dict.simPhaseReady;
    }
  }

  function clearSimMapOverlay() {
    layers.simTrail.clearLayers();
    layers.simVehicle.clearLayers();
  }

  function updateSimControlsUI(sample = null) {
    const dict = t();
    const hasTrack = Boolean(sim.track && sim.track.legs.length > 0);
    [el.btnSimPlay, el.btnSimPrev, el.btnSimNext, el.btnSimStop].forEach((btn) => {
      btn.setAttribute('aria-disabled', hasTrack ? 'false' : 'true');
    });
    el.simScrubber.disabled = !hasTrack;

    const atEnd = hasTrack && sim.active && sim.elapsedSec >= sim.track.totalTime - 1e-4;
    el.iconSimPlay.hidden = sim.running;
    el.iconSimPause.hidden = !sim.running;
    if (sim.running) {
      el.simPlayLabel.textContent = dict.simPause;
    } else if (atEnd) {
      el.simPlayLabel.textContent = dict.simReplay;
    } else if (sim.active && sim.elapsedSec > 0) {
      el.simPlayLabel.textContent = dict.simResume;
    } else {
      el.simPlayLabel.textContent = dict.simPlay;
    }

    if (!hasTrack) {
      el.simPhaseBadge.dataset.phase = 'idle';
      el.simPhaseBadge.textContent = dict.simPhaseReady;
      el.simLegText.textContent = '—';
      el.simMetaText.textContent = '0.0 m · 0°';
      el.simScrubber.value = '0';
      el.simPercent.textContent = '0%';
      return;
    }

    if (!sim.active || !sample) {
      el.simPhaseBadge.dataset.phase = 'idle';
      el.simPhaseBadge.textContent = dict.simPhaseReady;
      const firstLeg = sim.track.legs[0];
      el.simLegText.textContent = `${firstLeg.from.label} → ${firstLeg.to.label}`;
      el.simMetaText.textContent = `0.0 / ${formatDist(sim.track.totalDistance)}`;
      el.simScrubber.value = '0';
      el.simPercent.textContent = '0%';
      return;
    }

    const displayPhase = atEnd ? 'done' : sample.phase;
    el.simPhaseBadge.dataset.phase = displayPhase;
    el.simPhaseBadge.textContent = phaseLabel(displayPhase);
    el.simLegText.textContent = sample.holding
      ? `${sample.fromPoint.label}`
      : `${sample.fromPoint.label} → ${sample.toPoint.label}`;
    el.simMetaText.textContent = `${formatDist(sample.traveledDistance)} / ${formatDist(sim.track.totalDistance)} · ${Math.round(sample.bearing)}°`;
    const pct = Math.round(sample.progress * 100);
    el.simScrubber.value = String(Math.round(sample.progress * 1000));
    el.simPercent.textContent = `${pct}%`;
  }

  function renderSimFrame(sample) {
    clearSimMapOverlay();
    if (!sim.track || !sample) return;

    // 1. Completed legs trail
    for (let i = 0; i < sample.legIndex; ++i) {
      const leg = sim.track.legs[i];
      L.polyline(
        [
          [leg.from.coord.lat, leg.from.coord.lon],
          [leg.to.coord.lat, leg.to.coord.lon],
        ],
        {
          color: SIM_PHASE_COLORS[leg.phase] || '#fde047',
          weight: leg.phase === 'coverage' ? 5.2 : 4.2,
          opacity: 0.95,
          interactive: false,
        }
      ).addTo(layers.simTrail);
    }

    // 2. Active leg: remaining highlight + traveled portion
    const leg = sample.leg;
    if (leg) {
      // Bright dashed guide to next waypoint
      L.polyline(
        [
          [sample.coord.lat, sample.coord.lon],
          [leg.to.coord.lat, leg.to.coord.lon],
        ],
        {
          color: '#ffffff',
          weight: 3,
          dashArray: '5 6',
          opacity: 0.85,
          interactive: false,
        }
      ).addTo(layers.simTrail);

      // Traveled portion of active leg
      if (sample.legProgress > 0) {
        L.polyline(
          [
            [leg.from.coord.lat, leg.from.coord.lon],
            [sample.coord.lat, sample.coord.lon],
          ],
          {
            color: SIM_PHASE_COLORS[leg.phase] || '#fde047',
            weight: leg.phase === 'coverage' ? 5.2 : 4.2,
            opacity: 1,
            interactive: false,
          }
        ).addTo(layers.simTrail);
      }

      // 3. Pulsing target halo around upcoming waypoint
      const targetIcon = L.divIcon({
        className: '',
        html: '<div class="sim-target-ring"></div>',
        iconSize: [32, 32],
        iconAnchor: [16, 16],
      });
      L.marker([sample.toPoint.coord.lat, sample.toPoint.coord.lon], {
        icon: targetIcon,
        interactive: false,
        zIndexOffset: 900,
      }).addTo(layers.simVehicle);
    }

    // 4. Rotated vehicle marker with heading arrow
    const angle = sample.bearing;
    const vehicleIcon = L.divIcon({
      className: '',
      html: `<div class="sim-vehicle-wrap" data-phase="${sample.phase}">
        <div class="sim-vehicle-aura"></div>
        <svg class="sim-vehicle-svg" style="transform: rotate(${angle.toFixed(1)}deg)" viewBox="0 0 28 28" width="24" height="24" aria-hidden="true">
          <path d="M14 2 L24 23 L14 18 L4 23 Z" fill="#ffffff" stroke="#0b111b" stroke-width="2" stroke-linejoin="round"/>
        </svg>
      </div>`,
      iconSize: [38, 38],
      iconAnchor: [19, 19],
    });
    L.marker([sample.coord.lat, sample.coord.lon], {
      icon: vehicleIcon,
      interactive: false,
      zIndexOffset: 1000,
    }).addTo(layers.simVehicle);

    if (sim.followVehicle) {
      map.panTo([sample.coord.lat, sample.coord.lon], { animate: false });
    }

    updateSimControlsUI(sample);
  }

  function simTick(nowMs) {
    if (!sim.running || !sim.track) return;
    const dt = sim.lastFrameMs ? Math.min(0.1, (nowMs - sim.lastFrameMs) / 1000) : 0;
    sim.lastFrameMs = nowMs;
    sim.elapsedSec = Math.min(sim.track.totalTime, sim.elapsedSec + dt * sim.speedMultiplier);

    const sample = P.sampleSimulationTrack(sim.track, sim.elapsedSec);
    renderSimFrame(sample);

    if (sim.elapsedSec >= sim.track.totalTime - 1e-4) {
      sim.running = false;
      sim.rafId = null;
      updateSimControlsUI(sample);
      return;
    }
    sim.rafId = requestAnimationFrame(simTick);
  }

  function startSim() {
    if (!sim.track || sim.track.legs.length === 0) return;
    if (sim.elapsedSec >= sim.track.totalTime - 1e-4) {
      sim.elapsedSec = 0;
    }
    sim.active = true;
    sim.running = true;
    sim.lastFrameMs = 0;
    const sample = P.sampleSimulationTrack(sim.track, sim.elapsedSec);
    renderSimFrame(sample);
    sim.rafId = requestAnimationFrame(simTick);
  }

  function pauseSim() {
    sim.running = false;
    if (sim.rafId) {
      cancelAnimationFrame(sim.rafId);
      sim.rafId = null;
    }
    const sample = sim.active && sim.track ? P.sampleSimulationTrack(sim.track, sim.elapsedSec) : null;
    updateSimControlsUI(sample);
  }

  function stopSim() {
    sim.running = false;
    sim.active = false;
    sim.elapsedSec = 0;
    if (sim.rafId) {
      cancelAnimationFrame(sim.rafId);
      sim.rafId = null;
    }
    clearSimMapOverlay();
    updateSimControlsUI(null);
  }

  function stepSimWaypoint(delta) {
    if (!sim.track || sim.track.points.length < 2) return;
    pauseSim();
    sim.active = true;
    const pts = sim.track.points;
    let targetTime = 0;
    if (delta > 0) {
      const nextPt = pts.find((p) => p.arrivalTime > sim.elapsedSec + 1e-3);
      targetTime = nextPt ? nextPt.arrivalTime : sim.track.totalTime;
    } else {
      let prevPt = pts[0];
      for (let i = 0; i < pts.length; ++i) {
        if (pts[i].arrivalTime < sim.elapsedSec - 1e-3) {
          prevPt = pts[i];
        } else {
          break;
        }
      }
      targetTime = prevPt.arrivalTime;
    }
    sim.elapsedSec = targetTime;
    const sample = P.sampleSimulationTrack(sim.track, sim.elapsedSec);
    renderSimFrame(sample);
  }

  function syncSimulationTrack(result) {
    const wasRunning = sim.running;
    if (wasRunning) pauseSim();
    sim.track = P.buildSimulationTrack(result, {
      ...state.options,
      homePosition: state.homePosition,
    });
    if (!sim.track) {
      stopSim();
      return;
    }
    if (sim.active) {
      sim.elapsedSec = Math.max(0, Math.min(sim.track.totalTime, sim.elapsedSec));
      const sample = P.sampleSimulationTrack(sim.track, sim.elapsedSec);
      renderSimFrame(sample);
    } else {
      clearSimMapOverlay();
      updateSimControlsUI(null);
    }
  }

  el.btnSimPlay.addEventListener('click', () => {
    if (el.btnSimPlay.getAttribute('aria-disabled') === 'true') return;
    if (sim.running) pauseSim();
    else startSim();
  });

  el.btnSimStop.addEventListener('click', () => {
    if (el.btnSimStop.getAttribute('aria-disabled') === 'true') return;
    stopSim();
  });

  el.btnSimPrev.addEventListener('click', () => {
    if (el.btnSimPrev.getAttribute('aria-disabled') === 'true') return;
    stepSimWaypoint(-1);
  });

  el.btnSimNext.addEventListener('click', () => {
    if (el.btnSimNext.getAttribute('aria-disabled') === 'true') return;
    stepSimWaypoint(1);
  });

  el.simSpeedBtns.forEach((btn) => {
    btn.addEventListener('click', () => {
      sim.speedMultiplier = Number(btn.dataset.simSpeed) || 5;
      el.simSpeedBtns.forEach((b) =>
        b.setAttribute('aria-pressed', Number(b.dataset.simSpeed) === sim.speedMultiplier ? 'true' : 'false')
      );
    });
  });

  el.chkSimFollow.addEventListener('change', () => {
    sim.followVehicle = el.chkSimFollow.checked;
  });

  el.simScrubber.addEventListener('input', () => {
    if (!sim.track) return;
    const raw = Number(el.simScrubber.value);
    pauseSim();
    sim.active = true;
    sim.elapsedSec = (raw / 1000) * sim.track.totalTime;
    const sample = P.sampleSimulationTrack(sim.track, sim.elapsedSec);
    renderSimFrame(sample);
  });

  // =========================================================================
  // Control Event Wiring
  // =========================================================================

  function bindRangePair(rangeEl, numEl, optionKey) {
    const apply = (val) => {
      const n = Number(val);
      if (!Number.isFinite(n)) return;
      deactivateAutoOptimize();
      state.options[optionKey] = n;
      rangeEl.value = String(n);
      numEl.value = String(n);
      recomputeAndRender();
    };
    rangeEl.addEventListener('input', () => apply(rangeEl.value));
    numEl.addEventListener('change', () => apply(numEl.value));
  }

  bindRangePair(el.inputAngle, el.numAngle, 'gridAngle');
  bindRangePair(el.inputSpacing, el.numSpacing, 'spacing');
  bindRangePair(el.inputClearance, el.numClearance, 'clearance');
  bindRangePair(el.inputBoundaryInset, el.numBoundaryInset, 'boundaryInset');
  bindRangePair(el.inputTurnaround, el.numTurnaround, 'turnaroundDistance');
  bindRangePair(el.inputAltitude, el.numAltitude, 'altitude');

  function applySelectedCornerOffset(val) {
    const idx = state.selectedVertexIndex;
    if (idx === null || idx < 0 || idx >= state.surveyPolygon.length) return;
    const n = Number(val);
    if (!Number.isFinite(n)) return;
    deactivateAutoOptimize();
    ensureVertexOffsetsAligned();
    state.vertexOffsets[idx] = Math.max(-50, Math.min(80, n));
    el.inputCornerOffset.value = String(Math.max(-25, Math.min(30, state.vertexOffsets[idx])));
    el.numCornerOffset.value = String(state.vertexOffsets[idx]);
    recomputeAndRender();
  }

  el.inputCornerOffset.addEventListener('input', () => applySelectedCornerOffset(el.inputCornerOffset.value));
  el.numCornerOffset.addEventListener('change', () => applySelectedCornerOffset(el.numCornerOffset.value));

  el.cornerDeltaBtns.forEach((btn) => {
    btn.addEventListener('click', () => {
      const idx = state.selectedVertexIndex;
      if (idx === null) return;
      const delta = Number(btn.dataset.cornerDelta) || 0;
      applySelectedCornerOffset((Number(state.vertexOffsets[idx]) || 0) + delta);
    });
  });

  el.cornerResetOneBtn.addEventListener('click', () => applySelectedCornerOffset(0));

  el.btnCornersResetAll.addEventListener('click', () => {
    deactivateAutoOptimize();
    state.vertexOffsets = new Array(state.surveyPolygon.length).fill(0);
    announce(t().annCornersReset);
    recomputeAndRender();
  });

  el.btnCornerToggleStart.addEventListener('click', () => {
    const idx = state.selectedVertexIndex;
    if (idx === null || idx < 0 || idx >= state.surveyPolygon.length) return;
    if (state.options.startVertexIndex === idx) {
      clearStartCorner();
    } else {
      deactivateAutoOptimize();
      state.options.startVertexIndex = idx;
      announce(t().annCornerSelected(idx + 1));
      recomputeAndRender();
    }
  });

  el.btnClearStartCorner.addEventListener('click', () => clearStartCorner());

  el.btnAutoOptimize.addEventListener('click', () => {
    if (el.btnAutoOptimize.getAttribute('aria-disabled') === 'true') return;
    runAutoOptimize();
  });

  el.btnCornerClose.addEventListener('click', () => {
    state.selectedVertexIndex = null;
    updateCornerBanner();
    if (state.lastResult) renderMap(state.lastResult);
  });

  el.quickAngleBtns.forEach((btn) => {
    btn.addEventListener('click', () => {
      const ang = Number(btn.dataset.angle);
      deactivateAutoOptimize();
      state.options.gridAngle = ang;
      el.inputAngle.value = String(ang);
      el.numAngle.value = String(ang);
      recomputeAndRender();
    });
  });

  function setEntryPoint(entry) {
    deactivateAutoOptimize();
    state.options.entryPoint = entry;
    state.options.startVertexIndex = null;
    el.entryBtns.forEach((b) => b.setAttribute('aria-pressed', Number(b.dataset.entry) === entry ? 'true' : 'false'));
    recomputeAndRender();
  }

  el.entryBtns.forEach((btn) => {
    btn.addEventListener('click', () => setEntryPoint(Number(btn.dataset.entry)));
  });
  el.btnRotateEntry.addEventListener('click', () => setEntryPoint((state.options.entryPoint + 1) % 4));

  function bindCheckbox(chk, key, affectsRoute = true) {
    chk.addEventListener('change', () => {
      if (affectsRoute) deactivateAutoOptimize();
      state.options[key] = chk.checked;
      recomputeAndRender();
    });
  }
  bindCheckbox(el.chk2Opt, 'optimizeOrder', true);
  bindCheckbox(el.chkRefly, 'refly90Degrees', true);
  bindCheckbox(el.chkAlternate, 'flyAlternateTransects', true);
  bindCheckbox(el.chkApproach, 'routeApproach', true);
  bindCheckbox(el.chkReturn, 'routeReturn', true);
  bindCheckbox(el.chkHover, 'hoverAndCapture', true);
  bindCheckbox(el.chkShowClearance, 'showClearance', false);
  bindCheckbox(el.chkShowWp, 'showWaypoints', false);

  el.numTrigger.addEventListener('change', () => {
    deactivateAutoOptimize();
    state.options.triggerDistance = Math.max(1, Number(el.numTrigger.value) || 15);
    recomputeAndRender();
  });
  el.numSpeed.addEventListener('change', () => {
    deactivateAutoOptimize();
    state.options.speed = Math.max(0.5, Number(el.numSpeed.value) || 6);
    recomputeAndRender();
  });

  el.toolButtons.forEach((btn) => {
    btn.addEventListener('click', () => setMode(btn.dataset.mode));
  });
  el.btnDrawUndo.addEventListener('click', () => {
    state.draftPoints.pop();
    updateDrawBanner();
    renderDraft(null);
  });
  el.btnDrawFinish.addEventListener('click', () => {
    if (el.btnDrawFinish.getAttribute('aria-disabled') === 'true') return;
    finishDraftPolygon();
  });
  el.btnDrawCancel.addEventListener('click', () => setMode('select'));
  el.btnFit.addEventListener('click', () => fitToMission());

  el.btnClearAll.addEventListener('click', () => {
    stopSim();
    deactivateAutoOptimize();
    state.surveyPolygon = [];
    state.vertexOffsets = [];
    state.selectedVertexIndex = null;
    state.selectedObstacleId = null;
    state.options.startVertexIndex = null;
    state.obstacles = [];
    state.homePosition = null;
    setMode('survey');
    recomputeAndRender();
    announce(t().annCleared);
  });

  el.basemapBtns.forEach((btn) => {
    btn.addEventListener('click', () => {
      const next = btn.dataset.basemap;
      if (next === activeBasemap) return;
      map.removeLayer(baseLayers[activeBasemap]);
      activeBasemap = next;
      baseLayers[activeBasemap].addTo(map);
      el.basemapBtns.forEach((b) => b.setAttribute('aria-pressed', b.dataset.basemap === next ? 'true' : 'false'));
    });
  });

  function syncControlsFromOptions() {
    el.inputAngle.value = el.numAngle.value = String(state.options.gridAngle);
    el.inputSpacing.value = el.numSpacing.value = String(state.options.spacing);
    el.inputClearance.value = el.numClearance.value = String(state.options.clearance);
    el.inputBoundaryInset.value = el.numBoundaryInset.value = String(state.options.boundaryInset || 0);
    el.inputTurnaround.value = el.numTurnaround.value = String(state.options.turnaroundDistance);
    el.inputAltitude.value = el.numAltitude.value = String(state.options.altitude);
    el.entryBtns.forEach((b) =>
      b.setAttribute(
        'aria-pressed',
        state.options.startVertexIndex === null && Number(b.dataset.entry) === state.options.entryPoint ? 'true' : 'false'
      )
    );
    el.chkRefly.checked = state.options.refly90Degrees;
    el.chk2Opt.checked = state.options.optimizeOrder;
  }

  function loadPreset(name) {
    stopSim();
    deactivateAutoOptimize();
    state.selectedObstacleId = null;
    state.selectedVertexIndex = null;
    const preset = buildPreset(name);
    state.surveyPolygon = preset.surveyPolygon;
    state.vertexOffsets = new Array(state.surveyPolygon.length).fill(0);
    state.obstacles = preset.obstacles;
    state.homePosition = preset.homePosition;
    Object.assign(state.options, { boundaryInset: 0, startVertexIndex: null }, preset.options);
    syncControlsFromOptions();
    setMode('select');
    recomputeAndRender();
    fitToMission();
    announce(t().annPresetLoaded);
  }

  el.presetBtns.forEach((btn) => {
    btn.addEventListener('click', () => loadPreset(btn.dataset.preset));
  });

  el.kmlImport.addEventListener('change', async () => {
    const file = el.kmlImport.files && el.kmlImport.files[0];
    if (!file) return;
    const dict = t();
    try {
      const text = await file.text();
      const polygons = P.parseKMLPolygons(text);
      if (polygons.length === 0) {
        announce(dict.annKmlNoPoly);
        el.errorBox.hidden = false;
        el.errorBox.textContent = dict.annKmlNoPoly;
        return;
      }
      deactivateAutoOptimize();
      state.surveyPolygon = polygons[0];
      state.vertexOffsets = new Array(state.surveyPolygon.length).fill(0);
      state.selectedVertexIndex = null;
      state.selectedObstacleId = null;
      state.options.startVertexIndex = null;
      state.obstacles = polygons.slice(1).map((verts, i) => ({
        id: nextObsId++,
        type: 'polygon',
        name: dict.kmlObstacleName(i + 1),
        vertices: verts,
        inclusion: false,
      }));
      el.inputMissionName.value = file.name.replace(/\.kml$/i, '');
      setMode('select');
      recomputeAndRender();
      fitToMission();
      announce(dict.annKmlLoaded(state.obstacles.length));
    } catch {
      el.errorBox.hidden = false;
      el.errorBox.textContent = dict.annKmlReadError;
    } finally {
      el.kmlImport.value = '';
    }
  });

  el.btnExportKml.addEventListener('click', () => {
    if (el.btnExportKml.getAttribute('aria-disabled') === 'true') return;
    const baseName = sanitizeFilename(el.inputMissionName.value);
    const kml = P.exportToKML({
      name: el.inputMissionName.value || t().appTitle,
      surveyPolygon: state.surveyPolygon,
      obstacles: state.obstacles,
      options: { ...state.options, lang: state.lang, homePosition: state.homePosition },
      result: state.lastResult,
    });
    downloadBlob(kml, `${baseName}.kml`, 'application/vnd.google-earth.kml+xml;charset=utf-8');
    announce(t().annDownloaded(`${baseName}.kml`));
  });

  el.btnExportPlan.addEventListener('click', () => {
    if (el.btnExportPlan.getAttribute('aria-disabled') === 'true') return;
    const baseName = sanitizeFilename(el.inputMissionName.value);
    const planJson = P.exportToQGCPlan({
      surveyPolygon: state.surveyPolygon,
      obstacles: state.obstacles,
      options: { ...state.options, lang: state.lang, homePosition: state.homePosition },
      result: state.lastResult,
    });
    downloadBlob(planJson, `${baseName}.plan`, 'application/json;charset=utf-8');
    announce(t().annDownloaded(`${baseName}.plan`));
  });

  el.btnExportGeojson.addEventListener('click', () => {
    if (el.btnExportGeojson.getAttribute('aria-disabled') === 'true') return;
    const baseName = sanitizeFilename(el.inputMissionName.value);
    const geojson = P.exportToGeoJSON({
      surveyPolygon: state.surveyPolygon,
      obstacles: state.obstacles,
      options: { ...state.options, lang: state.lang, homePosition: state.homePosition },
      result: state.lastResult,
    });
    downloadBlob(geojson, `${baseName}.geojson`, 'application/geo+json;charset=utf-8');
    announce(t().annDownloaded(`${baseName}.geojson`));
  });

  el.btnToggleSidebar.addEventListener('click', () => {
    const collapsed = el.controlPanel.classList.toggle('collapsed');
    el.btnToggleSidebar.setAttribute('aria-expanded', collapsed ? 'false' : 'true');
    el.btnToggleSidebar.textContent = collapsed ? '▴' : '▾';
    setTimeout(() => map.invalidateSize(), 60);
  });

  if (el.btnOpenGuide && el.guideDialog) {
    el.btnOpenGuide.addEventListener('click', () => {
      if (typeof el.guideDialog.showModal === 'function') {
        el.guideDialog.showModal();
      } else {
        el.guideDialog.setAttribute('open', '');
      }
    });
    // Light-dismiss backdrop fallback for browsers without closedby="any"
    el.guideDialog.addEventListener('click', (ev) => {
      if (ev.target === el.guideDialog && typeof el.guideDialog.close === 'function') {
        el.guideDialog.close();
      }
    });
  }

  // Boot with detected language + realistic default scenario
  applyLanguage(state.lang, false);
  loadPreset('field');
})();
