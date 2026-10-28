import SwiftUI
import ARKit
import Darwin
internal import Combine

class ARSessionManager: NSObject, ObservableObject, ARSessionDelegate {
    var message: String = "<Start> Initializing...!"

    @Published var startTrack: Bool = false
    @Published var startTrackPrevious: Bool = false
    @Published var experimentRunning: Bool = false
    @Published var rotLocked: Bool = false
    @Published var controlMode: String

    private var seqNum: Int = 0
    private var lastFrameTime: Double = 0
    private var droppedFrames: Int = 0
    private var totalFrames: Int = 0
    private var lastTrackingState: String = ""

    var session: ARSession = ARSession()
    private var initialPoseSent: Bool = false

    static var appVersion: String {
        let info = Bundle.main.infoDictionary
        let short = info?["CFBundleShortVersionString"] as? String ?? "?"
        let build = info?["CFBundleVersion"] as? String ?? "?"
        return "\(short)+\(build)"
    }

    private var udpSocket: Int32 = -1

    static let defaultIP = "10.31.159.60"
    static let ipKey = "robot_ip"
    static let controlModeKey = "control_mode"
    static let defaultControlMode = "Intermediate"
    static let controlModes = ["Beginner", "Intermediate", "Expert", "Pro"]
    static let cameraPortKey = "camera_port"
    static let defaultCameraPort = 3000
    static let cameraEnabledKey = "camera_enabled"

    var cameraPort: Int {
        get {
            let stored = UserDefaults.standard.integer(forKey: Self.cameraPortKey)
            return stored > 0 ? stored : Self.defaultCameraPort
        }
        set { UserDefaults.standard.set(newValue, forKey: Self.cameraPortKey) }
    }

    var robotIP: String {
        get { UserDefaults.standard.string(forKey: Self.ipKey) ?? Self.defaultIP }
        set { UserDefaults.standard.set(newValue, forKey: Self.ipKey) }
    }

    override init() {
        controlMode = UserDefaults.standard.string(forKey: Self.controlModeKey) ?? Self.defaultControlMode
        super.init()
        session.delegate = self
        setupARSession()
        initializeSocket()
        sendControlMode(controlMode)
    }

    deinit {
        if udpSocket >= 0 { Darwin.close(udpSocket) }
    }

    func setupARSession() {
        let configuration = ARWorldTrackingConfiguration()
        session.run(configuration)
    }

    func initializeSocket() {
        if udpSocket >= 0 { Darwin.close(udpSocket) }

        udpSocket = Darwin.socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP)
        guard udpSocket >= 0 else {
            print("[UDP] Failed to create socket: \(errno)")
            return
        }

        var addr = sockaddr_in()
        addr.sin_family = sa_family_t(AF_INET)
        addr.sin_port = in_port_t(6789).bigEndian
        addr.sin_addr.s_addr = inet_addr(robotIP)
        addr.sin_len = UInt8(MemoryLayout<sockaddr_in>.size)

        let result = withUnsafePointer(to: &addr) {
            $0.withMemoryRebound(to: sockaddr.self, capacity: 1) {
                Darwin.connect(udpSocket, $0, socklen_t(MemoryLayout<sockaddr_in>.size))
            }
        }

        if result != 0 {
            print("[UDP] connect() failed: \(errno)")
        } else {
            print("[UDP] POSIX socket connected to \(robotIP):6789")
            sendAppVersion()
        }
    }

    // Recorded in the episode metadata so a dataset can be traced to a phone build.
    func sendAppVersion() {
        sendData("<AppVersion:\(Self.appVersion)>")
    }

    func sendData(_ data: String) {
        guard udpSocket >= 0, let payload = data.data(using: .utf8) else { return }
        payload.withUnsafeBytes { ptr in
            let bytesSent = Darwin.send(udpSocket, ptr.baseAddress!, ptr.count, 0)
            if bytesSent < 0 {
                print("[UDP ERROR] Darwin.send failed! Errno: \(errno)")
            }
        }
    }

    func setControlMode(_ mode: String) {
        guard Self.controlModes.contains(mode) else { return }
        controlMode = mode
        UserDefaults.standard.set(mode, forKey: Self.controlModeKey)
        sendControlMode(mode)
        print("Control mode set to \(mode)")
    }

    func sendControlMode(_ mode: String) {
        guard Self.controlModes.contains(mode) else { return }
        let command = "<ControlMode:\(mode)>"
        sendData(command)
        DispatchQueue.main.asyncAfter(deadline: .now() + 0.05) {
            self.sendData(command)
        }
        DispatchQueue.main.asyncAfter(deadline: .now() + 0.15) {
            self.sendData(command)
        }
    }

    func startExperiment() {
        experimentRunning = true
        // Re-sent per episode: the PC may have started listening after app launch.
        sendAppVersion()
        sendData("<ExpStart>")
        print("Experiment started")
    }

    func stopExperiment() {
        experimentRunning = false
        sendData("<ExpStop>")
        print("Experiment stopped")
    }

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        let now = Date().timeIntervalSince1970
        totalFrames += 1

        let gap = lastFrameTime > 0 ? now - lastFrameTime : 0
        if gap > 0.05 && lastFrameTime > 0 {
            print("[DIAG] Frame gap: \(String(format: "%.3f", gap))s - totalFrames=\(totalFrames) dropped=\(droppedFrames)")
        }
        lastFrameTime = now

        let trackingState: String
        switch frame.camera.trackingState {
        case .normal:
            trackingState = "normal"
        case .limited(let reason):
            switch reason {
            case .initializing: trackingState = "limited:initializing"
            case .relocalizing: trackingState = "limited:relocalizing"
            case .excessiveMotion: trackingState = "limited:excessiveMotion"
            case .insufficientFeatures: trackingState = "limited:insufficientFeatures"
            @unknown default: trackingState = "limited:unknown"
            }
        case .notAvailable:
            trackingState = "notAvailable"
        @unknown default:
            trackingState = "unknown"
        }

        let camera = frame.camera
        let pose = camera.transform
        let translation = SIMD3<Float>(pose.columns.3.x, pose.columns.3.y, pose.columns.3.z)
        let rotation = simd_quatf(pose)

        let command: String
        if !startTrack && !startTrackPrevious {
            command = "<Idle>"
        } else if !initialPoseSent {
            command = "<Start>"
        } else if startTrackPrevious && !startTrack {
            command = "<End>"
        } else {
            command = "<Track>"
        }

        seqNum += 1
        let poseData = "\(command) \(translation.x) \(translation.y) \(translation.z) \(rotation.vector.w) \(rotation.vector.x) \(rotation.vector.y) \(rotation.vector.z)"
        //message = poseData

        // Every frame goes on the wire carrying its tracking label, including
        // frames ARKit does not trust. The PC refuses those for control but
        // records them, so tracking loss no longer looks like network loss.
        let packet = "<seq:\(seqNum)> [\(trackingState)] [t:\(frame.timestamp),\(now)] \(poseData)"
        sendData(packet)

        if !isTrackingAccurate(frame) {
            droppedFrames += 1
        }
        if trackingState != lastTrackingState {
            print("[DIAG] Tracking \(lastTrackingState.isEmpty ? "init" : lastTrackingState) -> \(trackingState) seq=\(seqNum)")
            lastTrackingState = trackingState
        }

        if command == "<Start>" {
            initialPoseSent = true
        }

        startTrackPrevious = startTrack
        if !startTrack {
            initialPoseSent = false
        }
    }

    func isTrackingAccurate(_ frame: ARFrame) -> Bool {
        switch frame.camera.trackingState {
        case .normal:
            return true
        default:
            return false
        }
    }
}

struct SettingsSheet: View {
    @EnvironmentObject var arSessionManager: ARSessionManager
    @Environment(\.dismiss) var dismiss
    @State private var ipInput: String = ""
    @State private var controlModeInput: String = ARSessionManager.defaultControlMode
    @State private var cameraPortInput: String = ""

    var body: some View {
        NavigationView {
            Form {
                Section(header: Text("Robot IP Address")) {
                    TextField("e.g. 192.168.0.100", text: $ipInput)
                        .keyboardType(.decimalPad)
                        .autocorrectionDisabled()
                }
                Section {
                    Text("Current: \(arSessionManager.robotIP)")
                        .foregroundColor(.secondary)
                }
                Section(header: Text("Control Mode")) {
                    ForEach(ARSessionManager.controlModes, id: \.self) { mode in
                        Button(action: {
                            controlModeInput = mode
                        }) {
                            HStack {
                                Text(mode)
                                    .foregroundColor(.primary)
                                Spacer()
                                if controlModeInput == mode {
                                    Image(systemName: "checkmark")
                                        .foregroundColor(.blue)
                                }
                            }
                        }
                    }
                    Text("Lower modes reduce translation and rotation sensitivity for new users.")
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
                Section(header: Text("Camera Server")) {
                    HStack {
                        Text("Host")
                        Spacer()
                        Text(arSessionManager.robotIP)
                            .foregroundColor(.secondary)
                    }
                    TextField("Port, e.g. 3000", text: $cameraPortInput)
                        .keyboardType(.numberPad)
                    Text("The camera server runs on the robot PC at the same IP address as the robot.")
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
                Section(header: Text("Permissions")) {
                    Button("Request Local Network Permission") {
                        guard let url = URL(string: "http://\(arSessionManager.robotIP)") else { return }
                        let config = URLSessionConfiguration.default
                        config.timeoutIntervalForRequest = 1.0
                        URLSession(configuration: config).dataTask(with: URLRequest(url: url)).resume()
                    }
                    Text("Tap once on a fresh device to allow local network access.")
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
            }
            .navigationTitle("Settings")
            .navigationBarItems(
                leading: Button("Cancel") { dismiss() },
                trailing: Button("Save") {
                    let trimmed = ipInput.trimmingCharacters(in: .whitespaces)
                    if !trimmed.isEmpty {
                        arSessionManager.robotIP = trimmed
                        arSessionManager.initializeSocket()
                    }
                    arSessionManager.setControlMode(controlModeInput)
                    if let port = Int(cameraPortInput.trimmingCharacters(in: .whitespaces)),
                       port > 0, port < 65536 {
                        arSessionManager.cameraPort = port
                    }
                    dismiss()
                }
            )
        }
        .onAppear {
            ipInput = arSessionManager.robotIP
            controlModeInput = arSessionManager.controlMode
            cameraPortInput = String(arSessionManager.cameraPort)
        }
    }
}

struct ContentView: View {
    @StateObject private var arSessionManager = ARSessionManager()
    @State private var showSettings = false
    @State private var showCamera = UserDefaults.standard.bool(
        forKey: ARSessionManager.cameraEnabledKey)

    var body: some View {
        ZStack {
            ARViewContainer(session: arSessionManager.session, isHidden: showCamera)
                .edgesIgnoringSafeArea(.all)

            // Instantiated only when enabled, so a device that never turns the
            // camera on never opens a web view or retries against a server
            // that was never started.
            if showCamera {
                RobotCameraView(host: arSessionManager.robotIP,
                                port: arSessionManager.cameraPort)
                    .edgesIgnoringSafeArea(.all)
            }

            VStack {
                HStack {
                    ExperimentButton()
                        .padding(.leading)
                    Spacer()
                    Button(action: {
                        showCamera.toggle()
                        UserDefaults.standard.set(
                            showCamera, forKey: ARSessionManager.cameraEnabledKey)
                    }) {
                        Image(systemName: showCamera
                              ? "video.fill" : "video.slash.fill")
                            .font(.title2)
                            .padding()
                            .foregroundColor(showCamera ? .green : .white)
                    }
                    Button(action: { showSettings = true }) {
                        Image(systemName: "gearshape.fill")
                            .font(.title2)
                            .padding()
                            .foregroundColor(.white)
                    }
                }
                ControlButtons()
                    .padding(.top, 48)
                Spacer()
                StartTeleopButton()
                    .padding(.bottom, 384)
            }
        }
        .environmentObject(arSessionManager)
        .sheet(isPresented: $showSettings) {
            SettingsSheet()
                .environmentObject(arSessionManager)
        }
    }
}

struct ARViewContainer: UIViewRepresentable {
    let session: ARSession
    var isHidden: Bool = false

    func makeUIView(context: Context) -> ARSCNView {
        let view = ARSCNView()
        view.session = session
        return view
    }

    // Hidden rather than removed: the ARSession must keep running so pose
    // packets continue, but a covered view should not waste GPU drawing frames
    // nobody sees.
    func updateUIView(_ uiView: ARSCNView, context: Context) {
        uiView.isHidden = isHidden
    }
}

struct ExperimentButton: View {
    @EnvironmentObject var arSessionManager: ARSessionManager
    @State private var elapsedSeconds: Int = 0
    @State private var timer: Timer? = nil

    var timeString: String {
        let m = elapsedSeconds / 60
        let s = elapsedSeconds % 60
        return String(format: "%02d:%02d", m, s)
    }

    var body: some View {
        Button(action: {
            if arSessionManager.experimentRunning {
                timer?.invalidate()
                timer = nil
                elapsedSeconds = 0
                arSessionManager.stopExperiment()
            } else {
                elapsedSeconds = 0
                timer = Timer.scheduledTimer(withTimeInterval: 1.0, repeats: true) { _ in
                    elapsedSeconds += 1
                }
                arSessionManager.startExperiment()
            }
        }) {
            HStack(spacing: 6) {
                Circle()
                    .fill(arSessionManager.experimentRunning ? Color.red : Color.green)
                    .frame(width: 10, height: 10)
                if arSessionManager.experimentRunning {
                    Text(timeString)
                        .monospacedDigit()
                        .foregroundColor(.white)
                        .fontWeight(.semibold)
                } else {
                    Text("Record")
                        .foregroundColor(.white)
                        .fontWeight(.semibold)
                }
            }
            .padding(.horizontal, 12)
            .padding(.vertical, 8)
            .background(Color.black.opacity(0.5))
            .cornerRadius(20)
        }
    }
}

struct StartTeleopButton: View {
    @EnvironmentObject var arSessionManager: ARSessionManager
    @State private var isPressed = false

    var body: some View {
        Button(action: {}) {
            Text("Start Teleop")
                .fontWeight(.semibold)
                .frame(width: 200, height: 100)
                // Translucent so the robot camera behind it stays visible. Held
                // state is made more opaque rather than just recoloured, because
                // over live video a colour change alone reads poorly.
                .background(
                    (isPressed ? Color.gray : Color.blue)
                        .opacity(isPressed ? 0.75 : 0.42)
                )
                .foregroundColor(.white)
                .cornerRadius(10)
                // Video content is unpredictable, so without a border the
                // button's edges can vanish against a light or busy frame.
                .overlay(
                    RoundedRectangle(cornerRadius: 10)
                        .stroke(Color.white.opacity(0.8), lineWidth: 1.5)
                        // Purely decorative: never let it absorb a touch, since
                        // this button gates whether pose packets are sent.
                        .allowsHitTesting(false)
                )
                .shadow(color: .black.opacity(0.5), radius: 3, x: 0, y: 1)
                .scaleEffect(isPressed ? 0.9 : 1.0)
        }
        .simultaneousGesture(
            DragGesture(minimumDistance: 0)
                .onChanged { _ in
                    if !arSessionManager.startTrack {
                        arSessionManager.startTrack = true
                        print("Start Teleop button pressed")
                        withAnimation(.easeInOut(duration: 0.1)) {
                            isPressed = true
                        }
                    }
                }
                .onEnded { _ in
                    if arSessionManager.startTrack {
                        arSessionManager.startTrack = false
                        print("Start Teleop button released")
                        withAnimation(.easeInOut(duration: 0.1)) {
                            isPressed = false
                        }
                    }
                }
        )
    }
}

struct ControlButtons: View {
    @EnvironmentObject var arSessionManager: ARSessionManager
    @State private var gripperState: String = "Close Gripper"

    var body: some View {
        VStack {
            Button(action: {
                if gripperState == "Close Gripper" {
                    print("Closing Gripper")
                    gripperState = "Open Gripper"
                    arSessionManager.sendData("<Gripper>")
                } else {
                    print("Opening Gripper")
                    gripperState = "Close Gripper"
                    arSessionManager.sendData("<Gripper>")
                }
            }) {
                Text(gripperState)
            }
            .padding()

            Button(action: {
                arSessionManager.sendData("<Reset>")
            }) {
                Text("Reset")
            }
            .padding()

            Button(action: {
                arSessionManager.rotLocked.toggle()
                arSessionManager.sendData("<LockRot>")
            }) {
                Text(arSessionManager.rotLocked ? "Unlock Rotation" : "Lock Rotation")
                    .foregroundColor(arSessionManager.rotLocked ? .orange : .primary)
            }
            .padding()
        }
    }
}

@main
struct TeleoperationApp: App {
    var body: some Scene {
        WindowGroup {
            ContentView()
        }
    }
}
