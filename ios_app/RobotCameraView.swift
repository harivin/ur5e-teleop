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
    @State private var reloadToken = 0

    private var url: URL? {
        URL(string: "http://\(host):\(port)/receiver.html")
    }

    var body: some View {
        ZStack {
            Color.black

            if let url {
                WebView(url: url, reloadToken: reloadToken, loadFailed: $loadFailed)
            } else {
                message("Invalid camera server address: \(host):\(port)")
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

    func makeCoordinator() -> Coordinator {
        Coordinator(loadFailed: $loadFailed)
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
        var lastReloadToken = 0
        var lastLoadedURL: URL?

        init(loadFailed: Binding<Bool>) {
            _loadFailed = loadFailed
        }

        func webView(_ webView: WKWebView,
                     didFailProvisionalNavigation navigation: WKNavigation!,
                     withError error: Error) {
            loadFailed = true
        }

        func webView(_ webView: WKWebView,
                     didFail navigation: WKNavigation!,
                     withError error: Error) {
            loadFailed = true
        }

        func webView(_ webView: WKWebView, didFinish navigation: WKNavigation!) {
            loadFailed = false
        }
    }
}
