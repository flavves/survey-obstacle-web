#if os(iOS)
import SwiftUI
import SurveyCore

struct MissionSettings: View {
    @ObservedObject var session: Session
    @State var draft: Mission
    @Environment(\.dismiss) private var dismiss
    @State private var message = ""

    var body: some View {
        NavigationStack {
            Form {
                Section("Görev") {
                    TextField("Görev adı", text: $draft.name)
                    number("İrtifa", $draft.options.altitude, 2...400, "m")
                    number("Hız", $draft.options.speed, 0.5...30, "m/sn", 0.5)
                    number("Hat açısı", $draft.options.gridAngle, -180...180, "°")
                    number("Hat aralığı", $draft.options.spacing, 2...150, "m", 0.5)
                    number("Tetik mesafesi", $draft.options.triggerDistance, 1...200, "m", 0.5)
                    number("Engel payı", $draft.options.clearance, 0...30, "m", 0.5)
                    number("Kenar payı", $draft.options.boundaryInset, 0...100, "m", 0.5)
                    number("Dönüş payı", $draft.options.turnaroundDistance, 0...50, "m")
                    Toggle("Çapraz tarama", isOn: $draft.options.refly90Degrees)
                    Toggle("Atlamalı hatlar", isOn: $draft.options.flyAlternateTransects)
                    Toggle("Dur-çek (Hover & Capture)", isOn: $draft.options.hoverAndCapture)
                    Toggle("2-Opt sıralama", isOn: $draft.options.optimizeOrder)
                    Toggle("Engel paylarını göster", isOn: $draft.options.showClearance)
                }
                Section("Kamera") {
                    Picker("Sensör", selection: $draft.camera.preset) {
                        Text("Mavic 3E").tag("mavic3e")
                        Text("Phantom 4 RTK").tag("p4rtk")
                        Text("Matrice 30").tag("matrice30")
                        Text("Sony RX1R II").tag("sony_rx1r2")
                        Text("Sony A6000").tag("sony_a6000")
                        Text("Özel").tag("custom")
                    }
                    if draft.camera.preset == "custom" {
                        number("Genişlik", $draft.camera.sensorWidthMm, 1...100, "mm", 0.1)
                        number("Yükseklik", $draft.camera.sensorHeightMm, 1...100, "mm", 0.1)
                        number("Odak", $draft.camera.focalLengthMm, 1...300, "mm", 0.1)
                        number("Görüntü", $draft.camera.imageWidthPx, 320...20000, "px", 10)
                    }
                    number("Ön bindirme", $draft.camera.frontOverlap, 0...95, "%", 5)
                    number("Yan bindirme", $draft.camera.sideOverlap, 0...95, "%", 5)
                    Button("Hat ve tetik aralıklarını hesapla") {
                        Task { await calculate() }
                    }
                    if !message.isEmpty { Text(message).font(.footnote) }
                    Picker("DJI KMZ profili", selection: $draft.djiDrone) {
                        Text("Mavic 3E").tag("mavic3e")
                        Text("Mavic 3T").tag("mavic3t")
                        Text("Mavic 3M").tag("mavic3m")
                        Text("Matrice 30").tag("matrice30")
                        Text("M300/350 P1").tag("m300_p1")
                    }
                }
                Section("Batarya") {
                    Toggle("Görevi böl", isOn: $draft.battery.enabled)
                    if draft.battery.enabled {
                        number("Uçuş süresi", $draft.battery.maxMinutes, 2...120, "dk")
                        number("Rezerv", $draft.battery.reservePercent, 0...50, "%", 5)
                        Text("Kalkış noktası gereklidir. Çoklu görevler KMZ içinde veya ZIP arşivi olarak paylaşılır.").font(.caption)
                    }
                }
                Section("Geometri") {
                    if draft.homePosition != nil {
                        Toggle("Kalkıştan alana git", isOn: $draft.options.routeApproach)
                        Toggle("Kalkışa dön", isOn: $draft.options.routeReturn)
                        Button("Kalkış noktasını kaldır", role: .destructive) { draft.homePosition = nil }
                    }
                    if !draft.options.additionalPolygons.isEmpty {
                        Button("Son ek alanı kaldır (\(draft.options.additionalPolygons.count))", role: .destructive) {
                            draft.options.additionalPolygons.removeLast()
                        }
                    }
                    ForEach(draft.obstacles) { obstacle in
                        HStack {
                            Text(obstacle.name)
                            Spacer()
                            Button(role: .destructive) { draft.obstacles.removeAll { $0.id == obstacle.id } }
                            label: { Image(systemName: "trash") }.accessibilityLabel("Engeli kaldır")
                        }
                    }
                }
            }
            .navigationTitle("Görev ayarları").navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .cancellationAction) { Button("Vazgeç") { dismiss() } }
                ToolbarItem(placement: .confirmationAction) {
                    Button("Uygula") {
                        draft.name = String(draft.name.prefix(120))
                        session.set(draft)
                        dismiss()
                    }
                }
            }
        }.tint(.sun)
    }

    private func number(_ label: String, _ value: Binding<Double>, _ range: ClosedRange<Double>,
                        _ unit: String, _ step: Double = 1) -> some View {
        Stepper(value: value, in: range, step: step) {
            HStack {
                Text(label).lineLimit(1).minimumScaleFactor(0.75)
                Spacer()
                Text("\(value.wrappedValue.formatted(.number.precision(.fractionLength(0...2)))) \(unit)")
                    .foregroundStyle(.secondary).monospacedDigit().font(.subheadline)
            }
        }
    }

    private func calculate() async {
        do {
            var copy = draft
            copy.name = String(copy.name.prefix(120))
            guard let fp = try await session.engine.run(Request(action: "camera", mission: copy)).camera else {
                throw MissionError.engine
            }
            draft.options.spacing = min(150, max(2, fp.spacing))
            draft.options.triggerDistance = min(200, max(1, fp.triggerDistance))
            draft.camera.sensorWidthMm = fp.sensorWidthMm
            draft.camera.sensorHeightMm = fp.sensorHeightMm
            draft.camera.focalLengthMm = fp.focalLengthMm
            draft.camera.imageWidthPx = fp.imageWidthPx
            draft.camera.imageHeightPx = fp.imageHeightPx
            message = String(format: "Hat %.1f m · Tetik %.1f m · GSD %.2f cm/px", draft.options.spacing, draft.options.triggerDistance, fp.gsdCmPerPx)
        } catch { message = error.localizedDescription }
    }
}
#endif
