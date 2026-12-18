#if os(iOS)
import SwiftUI
import UniformTypeIdentifiers
import SurveyCore

private struct ShareView: UIViewControllerRepresentable {
    let url: URL
    func makeUIViewController(context: Context) -> UIActivityViewController {
        UIActivityViewController(activityItems: [url], applicationActivities: nil)
    }
    func updateUIViewController(_ viewController: UIActivityViewController, context: Context) {}
}

private enum Panel: String, Identifiable {
    case settings, analysis
    var id: String { rawValue }
}

extension Color {
    static let night = Color(red: 0.046, green: 0.074, blue: 0.12)
    static let sun = Color(red: 1, green: 0.81, blue: 0.12)
}

private func distance(_ meters: Double) -> String {
    meters >= 1000 ? String(format: "%.2f km", meters / 1000) : String(format: "%.0f m", meters)
}

private func duration(_ seconds: Double) -> String {
    let value = Int(seconds.rounded())
    return String(format: "%d:%02d", value / 60, value % 60)
}

struct PlannerView: View {
    @StateObject private var session = Session()
    @State private var panel: Panel?
    @State private var importing = false
    @State private var reset = false
    @Environment(\.verticalSizeClass) private var verticalSize

    var body: some View {
        VStack(spacing: 0) {
            header
            if verticalSize == .compact {
                HStack(spacing: 0) {
                    map
                    ScrollView { controls }.frame(width: 288)
                }
            } else {
                map
                controls
            }
        }
        .background(Color.night.ignoresSafeArea())
        .tint(.sun)
        .sheet(item: $panel) { selected in
            switch selected {
            case .settings: MissionSettings(session: session, draft: session.mission)
            case .analysis: analysis
            }
        }
        .sheet(item: $session.shared, onDismiss: { session.shared = nil }) { item in
            ShareView(url: item.url).presentationDetents([.medium, .large])
        }
        .onChange(of: session.alert) { _, value in
            if value != nil { panel = nil }
        }
        .fileImporter(isPresented: $importing, allowedContentTypes: [.data]) { result in
            switch result {
            case .success(let url): session.open(url)
            case .failure(let error): session.alert = error.localizedDescription
            }
        }
        .alert("Survey Planner", isPresented: Binding(get: { session.alert != nil },
            set: { if !$0 { session.alert = nil } })) {
            Button("Tamam") { session.alert = nil }
        } message: { Text(session.alert ?? "") }
        .confirmationDialog("Çalışma alanı temizlensin mi?", isPresented: $reset, titleVisibility: .visible) {
            Button("Yeni görev oluştur", role: .destructive) { session.set(Mission()) }
        }
    }

    private var header: some View {
        HStack(spacing: 8) {
            Menu {
                Button("KML veya proje aç", systemImage: "folder") { importing = true }
                Button("Proje dosyasını paylaş", systemImage: "doc.badge.arrow.up") { session.export("project") }
                Button("Örnek tarla", systemImage: "map") { session.set(.demo, focus: true) }
                Button("Yeni görev", systemImage: "plus") { reset = true }
            } label: {
                HStack(spacing: 8) {
                    Image(systemName: "point.topleft.down.to.point.bottomright.curvepath").foregroundStyle(Color.sun)
                    Text(session.mission.name.isEmpty ? "Görev" : session.mission.name).font(.headline).lineLimit(1)
                    Image(systemName: "chevron.down").font(.caption2)
                }.foregroundStyle(.white).frame(minHeight: 44)
            }
            Spacer(minLength: 0)
            Button(action: session.undo) { icon("arrow.uturn.backward", "Geri al") }.disabled(session.history.past.isEmpty)
            Button(action: session.redo) { icon("arrow.uturn.forward", "Yinele") }.disabled(session.history.future.isEmpty)
            Menu {
                Button("Proje (.survey.json)") { session.export("project") }
                Section("Rota dosyaları") {
                    Button("QGroundControl (.plan)") { session.export("plan") }
                    Button("DJI Pilot 2 (.kmz)") { session.export("kmz") }
                    Button("Google Earth (.kml)") { session.export("kml") }
                    Button("GeoJSON") { session.export("geojson") }
                }.disabled(session.preview == nil || session.warning != nil)
            } label: { icon("square.and.arrow.up", "Dışa aktar") }
        }
        .foregroundStyle(.white)
        .padding(.horizontal, 14).padding(.vertical, 4)
        .disabled(session.busy || session.tool != nil)
    }

    private func icon(_ symbol: String, _ label: String) -> some View {
        Image(systemName: symbol).frame(width: 40, height: 44).contentShape(Rectangle()).accessibilityLabel(label)
    }

    private var map: some View {
        SurveyMap(session: session)
            .overlay(alignment: .topTrailing) {
                VStack(spacing: 0) {
                    Button { session.satellite.toggle() } label: {
                        icon(session.satellite ? "map" : "globe.europe.africa", "Harita türünü değiştir")
                    }
                    Divider().frame(width: 28)
                    Button { session.fit = UUID() } label: { icon("viewfinder", "Alana odaklan") }
                    Divider().frame(width: 28)
                    Button { session.locate += 1 } label: { icon("location", "Konumuma git") }
                }
                .foregroundStyle(.white).background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 14))
                .padding(10)
            }
            .overlay(alignment: .bottom) {
                if session.busy {
                    ProgressView("Hesaplanıyor…").padding().background(.regularMaterial, in: RoundedRectangle(cornerRadius: 16)).padding()
                }
            }
    }

    @ViewBuilder private var controls: some View {
        if let tool = session.tool {
            VStack(alignment: .leading, spacing: 8) {
                Text(tool.hint).font(.subheadline)
                if tool == .corridor {
                    Stepper("Genişlik · \(Int(session.width)) m", value: $session.width, in: 5...1000, step: 5)
                }
                HStack {
                    Button("Vazgeç", action: session.cancelDrawing)
                    Spacer()
                    Button { _ = session.points.popLast() } label: { icon("delete.left", "Son noktayı sil") }
                        .disabled(session.points.isEmpty)
                    Button("Bitir · \(session.points.count)", action: session.finish)
                        .buttonStyle(.borderedProminent).foregroundStyle(.black)
                        .disabled(session.points.count < tool.minimum)
                }
            }.padding().disabled(session.busy)
        } else {
            VStack(spacing: 12) {
                if let warning = session.warning {
                    Text(warning).font(.footnote).foregroundStyle(.orange).frame(maxWidth: .infinity, alignment: .leading)
                } else if let result = session.preview {
                    Button { panel = .analysis } label: {
                        HStack {
                            metric("Mesafe", distance(result.distance))
                            metric("Süre · dk:sn", duration(result.duration))
                            metric("Alan", String(format: "%.2f ha", result.area / 10000))
                            Image(systemName: "chevron.right").font(.caption)
                        }.contentShape(Rectangle())
                    }.buttonStyle(.plain)
                    if session.mission.homePosition == nil {
                        Text("Kalkış noktası yok. Gidiş ve dönüş hesaplanmadı.").font(.caption).foregroundStyle(.orange)
                    }
                } else if !session.busy {
                    Text("Alan çizerek veya bir proje açarak başlayın.").font(.subheadline)
                }
                ScrollView(.horizontal, showsIndicators: false) {
                    HStack {
                        ForEach(Tool.allCases, id: \.self) { tool in
                            Button { session.start(tool) } label: {
                                Label(tool.rawValue, systemImage: tool.symbol)
                                    .font(.subheadline.weight(.medium)).padding(.horizontal, 12).frame(height: 42)
                                    .background(.white.opacity(0.09), in: Capsule())
                            }.disabled(tool == .parcel && session.mission.surveyPolygon.isEmpty)
                        }
                    }
                }
                HStack {
                    Button { panel = .settings } label: { icon("slider.horizontal.3", "Görev ayarları") }
                    Button(action: session.optimize) {
                        Label("En iyi açı", systemImage: "wand.and.stars")
                            .font(.headline).frame(maxWidth: .infinity, minHeight: 46)
                            .background(Color.sun, in: RoundedRectangle(cornerRadius: 14)).foregroundStyle(Color.night)
                    }.disabled(session.mission.surveyPolygon.isEmpty)
                    Button { panel = .analysis } label: { icon("chart.bar", "Görev analizi") }
                        .disabled(session.preview == nil)
                }
            }.padding(.horizontal, 16).padding(.vertical, 12).disabled(session.busy)
        }
    }

    private func metric(_ title: String, _ value: String) -> some View {
        VStack(alignment: .leading, spacing: 3) {
            Text(title).font(.caption).foregroundStyle(.secondary)
            Text(value).font(.headline.monospacedDigit()).lineLimit(1).minimumScaleFactor(0.72)
        }.frame(maxWidth: .infinity, alignment: .leading)
    }

    private var analysis: some View {
        NavigationStack {
            List {
                if let p = session.preview {
                    Section("Tarama") {
                        LabeledContent("Mesafe", value: distance(p.distance))
                        LabeledContent("Süre (dk:sn)", value: duration(p.duration))
                        LabeledContent("Fotoğraf", value: String(p.shots))
                        LabeledContent("GSD", value: String(format: "%.2f cm/px", p.camera.gsdCmPerPx))
                        if let percent = p.percent, let missed = p.missed {
                            LabeledContent("Tahmini kapsama", value: String(format: "%.2f%%", percent))
                            LabeledContent("Eksik alan", value: String(format: "%.1f m²", missed))
                        }
                    }
                    if !p.batteries.isEmpty {
                        Section("Batarya başına süre") {
                            ForEach(p.batteries.indices, id: \.self) { i in
                                LabeledContent("Batarya \(i + 1)", value: duration(p.batteries[i]))
                            }
                        }
                    }
                    Section {
                        if session.busy { ProgressView() }
                        else { Button("Rotaları karşılaştır", action: session.compare).disabled(p.issue != nil) }
                        ForEach(session.alternatives) { row in
                            Button {
                                session.apply(angle: row.angle)
                                panel = nil
                            } label: {
                                VStack(alignment: .leading, spacing: 4) {
                                    Text("\(objective(row.objective)) · \(Int(row.angle))°").bold()
                                    Text("\(distance(row.distance)) · \(duration(row.seconds)) · \(row.turns) dönüş · \(row.coverage, specifier: "%.1f")%")
                                        .font(.caption).foregroundStyle(.secondary)
                                }
                            }
                        }
                        if let issue = session.warning { Text(issue).foregroundStyle(.orange) }
                    } footer: {
                        Text("Karşılaştırma tek rotada dönüş başına 2 sn ekler. Bir seçeneğe dokunarak açıyı uygulayın. Kapsama hesabı düz zemin ve dik kamera varsayar. Arazi ve hava sahası kontrol edilmez. Uçuştan önce dosyayı hedef yazılımda inceleyin.")
                    }
                }
            }
            .navigationTitle("Görev analizi").navigationBarTitleDisplayMode(.inline)
            .toolbar { Button("Kapat") { panel = nil } }
        }.tint(.sun)
    }

    private func objective(_ key: String) -> String {
        ["distance": "En kısa", "time": "En hızlı", "turns": "En az dönüş",
         "coverage": "En fazla kapsama", "balanced": "Dengeli"][key] ?? key
    }
}
#endif
