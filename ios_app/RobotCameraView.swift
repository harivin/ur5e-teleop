import SwiftUI
import WebKit

/// Displays the robot PC camera by hosting the server's receiver page in a
/// WKWebView. WebKit performs the WebRTC handshake and hardware-decodes the
/// video; this wrapper only supplies the URL and surfaces load failures.
///
/// Receiving over plain http:// is fine here: only camera *capture* requires a
/// secure context, and this side never captures.
struct RobotCameraView: View {
    let host: String
    let port: Int

    @State private var loadFailed = false
    @State private var isLoading = false
    @State private var reloadToken = 0

    /// The `@Environment(\.scenePhase)` value recorded when the view was first
    /// shown. On first appearance scenePhase is already `.active`, so we
    /// initialize `lastScenePhase` to `.active` and only trigger a reload when
    /// the phase *transitions to* `.active` — preventing a double first load.
    @Environment(\.scenePhase) private var scenePhase
    @State private var lastScenePhase: ScenePhase = .active

    /// Builds the camera URL using URLComponents so the port cannot be silently
    /// absorbed into a URL path segment (a risk with string interpolation).
    ///
    /// Rejects any host containing `/`, `?`, `#`, or `@` (which Foundation would
    /// treat as path/query/fragment/userinfo separators, silently dropping or
    /// replacing the port). Also rejects a bare `:` in non-bracketed hosts,
    /// which would be parsed as a scheme separator (e.g. "http://1.2.3.4" →
    /// host="http"). Bracketed IPv6 literals like `[fe80::1]` are accepted.
    private var url: URL? {
        let isBracketedIPv6 = host.hasPrefix("[") && host.hasSuffix("]")
        let forbidden: Set<Character> = ["/", "?", "#", "@"]
        if host.contains(where: { forbidden.contains($0) }) { return nil }
        if !isBracketedIPv6 && host.contains(":") { return nil }

        var comps = URLComponents()
        comps.scheme = "http"
        if isBracketedIPv6 {
            // URLComponents.percentEncodedHost accepts bracket-wrapped IPv6 literals
            // directly; setting .host for a raw IPv6 string produces nil.
            comps.percentEncodedHost = host
        } else {
            comps.host = host
        }
        comps.port = port
        comps.path = "/receiver.html"
        return comps.url
    }

    var body: some View {
        ZStack {
            Color.black

            if let url {
                WebView(url: url,
                        reloadToken: reloadToken,
                        loadFailed: $loadFailed,
                        isLoading: $isLoading)
            } else {
                message("Invalid camera server address: \(host):\(port)")
            }

            // Loading spinner — shown while the page is in flight.
            // The Coordinator clears isLoading in didFinish, didFail, and
            // didFailProvisionalNavigation, so the spinner cannot get stuck
            // as long as at least one of those callbacks fires. If the web
            // content process is jetsammed and the view reloads via
            // webViewWebContentProcessDidTerminate, the spinner starts again
            // for the reload cycle.
            if isLoading && !loadFailed {
                ProgressView()
                    .progressViewStyle(CircularProgressViewStyle(tint: .white))
                    .scaleEffect(1.5)
            }

            if loadFailed {
                VStack(spacing: 16) {
                    Text("Cannot reach the camera server")
                        .font(.headline)
                        .foregroundColor(.white)
                    Text("Check that the server is running on \(host):\(port).")
                        .font(.caption)
                        .foregroundColor(.white.opacity(0.7))
                        .multilineTextAlignment(.center)
                    Button("Retry") {
                        loadFailed = false
                        reloadToken += 1
                    }
                    .padding(.horizontal, 24)
                    .padding(.vertical, 10)
                    .background(Color.blue)
                    .foregroundColor(.white)
                    .cornerRadius(8)
                }
                .padding(32)
                .background(Color.black.opacity(0.85))
            }
        }
        // Reload when returning to foreground. We guard against `.inactive`
        // and `.background` (app-switcher transition) to avoid reloading a
        // suspended web view, which is wasted work. We also guard against the
        // initial `.active` state on first appearance to prevent a double load:
        // makeUIView already issues the first load, and `lastScenePhase` is
        // initialised to `.active` so the first onChange never fires a reload.
        .onChange(of: scenePhase) { newPhase in
            if newPhase == .active && lastScenePhase != .active {
                reloadToken += 1
            }
            lastScenePhase = newPhase
        }
    }

    private func message(_ text: String) -> some View {
        Text(text)
            .font(.caption)
            .foregroundColor(.white.opacity(0.7))
            .multilineTextAlignment(.center)
            .padding(32)
    }
}

private struct WebView: UIViewRepresentable {
    let url: URL
    let reloadToken: Int
    @Binding var loadFailed: Bool
    @Binding var isLoading: Bool

    func makeCoordinator() -> Coordinator {
        Coordinator(loadFailed: $loadFailed, isLoading: $isLoading)
    }

    func makeUIView(context: Context) -> WKWebView {
        let config = WKWebViewConfiguration()
        // Without these two, <video autoplay> silently refuses to start.
        config.allowsInlineMediaPlayback = true
        config.mediaTypesRequiringUserActionForPlayback = []
        // Non-persistent so an edited receiver page is never served from cache.
        config.websiteDataStore = .nonPersistent()

        let webView = WKWebView(frame: .zero, configuration: config)
        webView.navigationDelegate = context.coordinator
        webView.isOpaque = false
        webView.backgroundColor = .black
        webView.scrollView.isScrollEnabled = false
        webView.load(URLRequest(url: url))
        context.coordinator.lastLoadedURL = url
        // Record the initial URL so that updateUIView's urlChanged guard fires
        // correctly on a subsequent host/port change, but NOT on first layout.
        return webView
    }

    func updateUIView(_ webView: WKWebView, context: Context) {
        let tokenChanged = context.coordinator.lastReloadToken != reloadToken
        let urlChanged = context.coordinator.lastLoadedURL != url
        guard tokenChanged || urlChanged else { return }
        context.coordinator.lastReloadToken = reloadToken
        context.coordinator.lastLoadedURL = url
        webView.load(URLRequest(url: url))
    }

    final class Coordinator: NSObject, WKNavigationDelegate {
        @Binding var loadFailed: Bool
        @Binding var isLoading: Bool
        var lastReloadToken = 0
        var lastLoadedURL: URL?

        init(loadFailed: Binding<Bool>, isLoading: Binding<Bool>) {
            _loadFailed = loadFailed
            _isLoading = isLoading
        }

        // MARK: - WKNavigationDelegate

        func webView(_ webView: WKWebView,
                     didStartProvisionalNavigation navigation: WKNavigation!) {
            isLoading = true
        }

        func webView(_ webView: WKWebView,
                     didFailProvisionalNavigation navigation: WKNavigation!,
                     withError error: Error) {
            isLoading = false
            loadFailed = true
        }

        func webView(_ webView: WKWebView,
                     didFail navigation: WKNavigation!,
                     withError error: Error) {
            isLoading = false
            loadFailed = true
        }

        func webView(_ webView: WKWebView, didFinish navigation: WKNavigation!) {
            isLoading = false
            loadFailed = false
        }

        // MARK: - Jetsam recovery

        /// Called when iOS kills the web content process for memory (jetsam).
        /// `didFailProvisionalNavigation` is NOT called in this case, so without
        /// this hook the pane turns blank and `loadFailed` stays false — leaving
        /// no Retry button. We re-issue the original URLRequest rather than
        /// calling `reload()` because after a process kill the back-forward list
        /// is lost and `reload()` may produce a blank page; a fresh load of the
        /// same URL is safer and mirrors what the user would do with Retry.
        func webViewWebContentProcessDidTerminate(_ webView: WKWebView) {
            if let url = lastLoadedURL {
                isLoading = true
                webView.load(URLRequest(url: url))
            }
        }
    }
}
