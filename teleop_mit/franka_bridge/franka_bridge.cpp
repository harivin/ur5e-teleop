// Franka Panda bridge for the iPhone teleop.
//
// Runs libfranka's 1 kHz torque loop with a Cartesian impedance controller (compliant, so contact
// is soft) and follows a target pose that the Python side (UR/franka_core.py) sends over localhost
// UDP at ~125 Hz. The 1 kHz loop never waits on Python: targets are smoothed here (low-pass +
// speed limit), and a missing/late target just means "hold where you are".
//
//   franka_bridge <robot-ip> [--rt] [--no-gripper] [--home-gripper]
//                 [--k-trans N/m] [--k-rot Nm/rad] [--ki-trans] [--ki-rot] [--filter-tau s]
//                 [--z-min 0.01] [--port-in 7100] [--port-out 7101]
//
// Protocol (little-endian doubles):
//   in  (Python -> bridge, 12): seq, px py pz, qx qy qz qw, mode (0 hold, 1 track, 2 home), gripper
//                               press count (-1 none; each change toggles), max_v (m/s), max_w (rad/s)
//   out (bridge -> Python, 20): seq, px py pz, qx qy qz qw, gripper_width, gripper_grasped,
//                               robot_mode, fault_count, control_running, q1..q7
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstring>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>

#include <Eigen/Dense>

#include <franka/exception.h>
#include <franka/gripper.h>
#include <franka/model.h>
#include <franka/robot.h>

namespace {

std::atomic<bool> g_stop{false};
void onSignal(int) { g_stop = true; }

double nowSec() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// Hard safety limits (the Python side may ask for less, never more)
constexpr double kMaxLinearSpeed = 1.0;    // m/s
constexpr double kMaxAngularSpeed = 2.5;   // rad/s (wrist joints are guarded by the speed brake)
constexpr double kStaleTargetSec = 0.3;    // no target for this long -> hold
constexpr double kMaxTargetJump = 0.25;    // m between setpoint and new target -> hold
// Base-frame box the target is clamped to; the floor (z) is set with --z-min. The gripper TCP is
// between the fingertips, so z-min 0.01 lets it grab objects on the surface the base sits on.
Eigen::Vector3d g_workspace_min(0.20, -0.60, 0.01);
const Eigen::Vector3d kWorkspaceMax(0.85, 0.60, 0.90);
const std::array<double, 7> kTorqueLimit{{87, 87, 87, 87, 12, 12, 12}};
// Franka's standard "ready" pose (as in libfranka's examples): centered, gripper pointing down
const std::array<double, 7> kHomeJoints{{0.0, -M_PI_4, 0.0, -3.0 * M_PI_4, 0.0, M_PI_2, M_PI_4}};
// Home is a joint-space move (like the UR's moveJ): it works from any pose, including a stretched
// arm where moving the gripper in a straight line gets stuck. Gains from franka_ros's joint
// impedance example; all joints arrive together on a smooth cosine profile.
constexpr double kHomeJointSpeed = 0.4;  // rad/s peak for the joint moving furthest
const std::array<double, 7> kHomeK{{600, 600, 600, 600, 250, 150, 50}};
const std::array<double, 7> kHomeD{{50, 50, 50, 50, 30, 25, 15}};
constexpr double kTorqueLimitFraction = 0.85;  // of the limit, including the arm's own gravity load
// The spring pulls at most this hard: if the target is unreachable (pressing into the table) it
// must not keep winding up force until a torque-limit stop
constexpr double kMaxPosError = 0.03;    // m   -> <= ~36 N at 1200 N/m
constexpr double kMaxRotError = 0.25;    // rad -> <= 30 Nm at 120 Nm/rad (joint torque caps apply)
constexpr double kFeedforwardTau = 0.01; // s, smoothing of the velocity feed-forward
// The robot faults (joint_velocity_violation) at its joint speed limits; brake softly from 70% on
const std::array<double, 7> kJointSpeedLimit{{2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61}};
const std::array<double, 7> kJointSpeedBrakeGain{{40, 40, 40, 40, 8, 8, 8}};  // Nm per rad/s over
constexpr double kJointSpeedBrakeFraction = 0.7;
// Panda joint ranges; the impedance controller doesn't know them, so cushion the last ~8.6 deg
// before each end-stop instead of driving into it (joint_position_limits_violation)
const std::array<double, 7> kJointMin{{-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973}};
const std::array<double, 7> kJointMax{{2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973}};
const std::array<double, 7> kJointLimitGain{{150, 150, 150, 150, 60, 60, 60}};  // Nm/rad into margin
const std::array<double, 7> kJointLimitDamping{{5, 5, 5, 5, 1, 1, 1}};          // Nm per rad/s toward it
constexpr double kJointLimitMargin = 0.15;  // rad

struct Target {
  Eigen::Vector3d p{0, 0, 0};
  Eigen::Quaterniond q{1, 0, 0, 0};
  int mode = 0;  // 0 hold, 1 track, 2 home
  double max_v = 0.5;
  double max_w = 1.0;
  double t_recv = 0.0;
  double seq = -1;
};

struct Published {
  Eigen::Vector3d p{0, 0, 0};
  Eigen::Quaterniond q{1, 0, 0, 0};
  std::array<double, 7> joints{};
  int robot_mode = 0;
  bool valid = false;
};

std::mutex g_target_mutex;
Target g_target;

std::mutex g_pub_mutex;
Published g_pub;

std::atomic<int> g_fault_count{0};
std::atomic<bool> g_control_running{false};
// After a safety stop, ignore "track" until Python sends a "hold" (operator released/re-pressed)
std::atomic<bool> g_armed{true};
std::atomic<bool> g_clamped{false};  // target is being held at the workspace limit

// Gripper state shared with the publisher; commands go to the gripper thread
std::atomic<double> g_gripper_width{0.0};
std::atomic<bool> g_gripper_grasped{false};
std::mutex g_gripper_mutex;
std::condition_variable g_gripper_cv;
// The phone only says "button pressed"; this side decides open vs close from the hand's real state
// (it alone knows the homed max width), so a stale or differing guess elsewhere can't block it.
int g_gripper_pending = 0;      // toggles requested but not yet executed
long g_gripper_presses = -1;    // last press count seen from Python

int openUdp(int port, bool bind_it) {
  int fd = socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) throw std::runtime_error("socket() failed");
  if (bind_it) {
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0)
      throw std::runtime_error("bind() failed on port " + std::to_string(port));
    timeval tv{0, 200000};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  }
  return fd;
}

void receiverThread(int port) {
  int fd = openUdp(port, true);
  double buf[12];
  while (!g_stop) {
    ssize_t n = recv(fd, buf, sizeof(buf), 0);
    if (n != static_cast<ssize_t>(sizeof(buf))) continue;
    Eigen::Quaterniond q(buf[7], buf[4], buf[5], buf[6]);  // (w, x, y, z)
    if (!std::isfinite(q.norm()) || q.norm() < 0.5) continue;
    {
      std::lock_guard<std::mutex> lock(g_target_mutex);
      g_target.seq = buf[0];
      g_target.p = Eigen::Vector3d(buf[1], buf[2], buf[3]);
      g_target.q = q.normalized();
      g_target.mode = static_cast<int>(std::lround(buf[8]));
      if (g_target.mode != 1) g_armed = true;
      g_target.max_v = std::min(std::max(buf[10], 0.0), kMaxLinearSpeed);
      g_target.max_w = std::min(std::max(buf[11], 0.0), kMaxAngularSpeed);
      g_target.t_recv = nowSec();
    }
    const long presses = std::lround(buf[9]);
    if (presses >= 0) {
      std::lock_guard<std::mutex> lock(g_gripper_mutex);
      if (g_gripper_presses >= 0 && presses > g_gripper_presses) {
        g_gripper_pending += static_cast<int>(presses - g_gripper_presses);
        g_gripper_cv.notify_one();
      }
      g_gripper_presses = presses;
    }
  }
  close(fd);
}

void publisherThread(int port) {
  int fd = openUdp(port, false);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  double seq = 0;
  double last_clamp_msg = 0.0;
  while (!g_stop) {
    if (g_clamped && nowSec() - last_clamp_msg > 2.0) {
      std::cout << "[bridge] Holding at workspace limit (floor z >= " << g_workspace_min.z()
                << " m, x " << g_workspace_min.x() << ".." << kWorkspaceMax.x() << ", y +/-"
                << kWorkspaceMax.y() << ")" << std::endl;
      last_clamp_msg = nowSec();
    }
    Published s;
    {
      std::lock_guard<std::mutex> lock(g_pub_mutex);
      s = g_pub;
    }
    if (s.valid) {
      double out[20] = {seq++,     s.p.x(),     s.p.y(),       s.p.z(),
                        s.q.x(),   s.q.y(),     s.q.z(),       s.q.w(),
                        g_gripper_width.load(), g_gripper_grasped.load() ? 1.0 : 0.0,
                        static_cast<double>(s.robot_mode), static_cast<double>(g_fault_count.load()),
                        g_control_running.load() ? 1.0 : 0.0};
      for (int i = 0; i < 7; ++i) out[13 + i] = s.joints[i];
      sendto(fd, out, sizeof(out), 0, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));  // 100 Hz
  }
  close(fd);
}

void gripperThread(const std::string& ip, bool home) {
  // Never let one failed gripper call end gripper control for the session: every call is guarded,
  // and if the connection to the hand breaks we reconnect.
  while (!g_stop) {
    try {
      franka::Gripper gripper(ip);
      // Homing (opening to the end-stop to learn the finger range) is needed once per power-up;
      // redoing it on every start risks a bad calibration whenever something is near the fingers
      if (home || gripper.readOnce().max_width < 0.01) {
        std::cout << "[bridge] Homing gripper (fingers will open and close)..." << std::endl;
        gripper.homing();
      }
      home = false;
      {
        // Always start open: the app's button starts as "Close Gripper" and only flips its own label
        franka::GripperState gs0 = gripper.readOnce();
        if (gs0.is_grasped || gs0.width < gs0.max_width - 0.005) {
          gripper.stop();
          gripper.move(std::max(0.0, gs0.max_width - 0.002), 0.1);
        }
        franka::GripperState ready = gripper.readOnce();
        std::cout << "[bridge] Gripper ready, open (" << ready.width * 1000 << " mm of max "
                  << ready.max_width * 1000 << " mm)" << std::endl;
        if (ready.max_width < 0.075)
          std::cerr << "[bridge] WARNING: homing measured only " << ready.max_width * 1000
                    << " mm max width (the Franka Hand opens ~80 mm). Something blocked the fingers"
                    << " while homing: clear them and restart the teleop to re-home." << std::endl;
      }
      while (!g_stop) {
        bool toggle = false;
        {
          std::unique_lock<std::mutex> lock(g_gripper_mutex);
          g_gripper_cv.wait_for(lock, std::chrono::milliseconds(100),
                                [] { return g_gripper_pending > 0 || g_stop.load(); });
          if (g_gripper_pending > 0) {
            toggle = true;
            g_gripper_pending = 0;  // presses made while the hand was busy collapse into one
          }
        }
        if (toggle) {
          franka::GripperState before{};
          bool closing = false;
          try {
            before = gripper.readOnce();
            closing = !before.is_grasped && before.width > before.max_width - 0.005;  // it's open
            if (closing) {
              // grasp anything between fully closed and fully open, 20 N
              gripper.grasp(0.0, 0.1, 20.0, 0.08, 0.08);
            } else {
              gripper.stop();  // release a held grasp first; the hand refuses to move while squeezing
              gripper.move(std::max(0.0, before.max_width - 0.002), 0.1);
            }
            franka::GripperState after = gripper.readOnce();
            std::cout << "[bridge] Gripper " << (closing ? "close" : "open") << ": width "
                      << after.width * 1000 << " mm" << (after.is_grasped ? ", holding" : "") << std::endl;
          } catch (const franka::Exception& e) {
            std::cerr << "[bridge] Gripper " << (closing ? "close" : "open") << " failed: " << e.what()
                      << " (width " << before.width << ", max " << before.max_width << ", grasped "
                      << before.is_grasped << ")" << std::endl;
          }
        }
        franka::GripperState gs = gripper.readOnce();  // a failure here reconnects (outer catch)
        g_gripper_width = gs.width;
        g_gripper_grasped = gs.is_grasped;
      }
    } catch (const franka::Exception& e) {
      if (g_stop) break;
      std::cerr << "[bridge] Gripper connection error: " << e.what() << " -> reconnecting in 1 s"
                << std::endl;
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }
  }
}

double argValue(int argc, char** argv, const std::string& name, double fallback) {
  for (int i = 1; i + 1 < argc; ++i)
    if (name == argv[i]) return std::stod(argv[i + 1]);
  return fallback;
}

bool argFlag(int argc, char** argv, const std::string& name) {
  for (int i = 1; i < argc; ++i)
    if (name == argv[i]) return true;
  return false;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "Usage: " << argv[0] << " <robot-ip> [--rt] [--no-gripper] [--home-gripper (force; else only if not homed)]"
              << " [--k-trans 1200] [--k-rot 120] [--d-trans] [--d-rot 5] [--ki-trans 1500] [--ki-rot 20] [--filter-tau 0.015]" << std::endl;
    return 1;
  }
  const std::string ip = argv[1];
  const bool enforce_rt = argFlag(argc, argv, "--rt");
  const double k_trans = argValue(argc, argv, "--k-trans", 1200.0);
  const double k_rot = argValue(argc, argv, "--k-rot", 120.0);
  // Damping per axis group: 2*sqrt(K) assumes ~1 kg/1 kgm^2, which badly over-damps the light
  // wrist (sluggish, "underwater" rotation), so rotation gets its own, much lower value.
  const double d_trans = argValue(argc, argv, "--d-trans", 2.0 * std::sqrt(k_trans));
  const double d_rot = argValue(argc, argv, "--d-rot", 5.0);
  // Slow integral correction cancels the steady offset a pure spring leaves (weight-model error,
  // friction). Capped so it can never add more than a few N / Nm against whatever it touches.
  const double ki_trans = argValue(argc, argv, "--ki-trans", 1500.0);  // N/(m s)
  const double ki_rot = argValue(argc, argv, "--ki-rot", 20.0);        // Nm/(rad s)
  const double i_max_force = 8.0;                                     // N
  const double i_max_torque = 1.0;                                    // Nm
  const double k_null = 10.0;
  const double filter_tau = argValue(argc, argv, "--filter-tau", 0.015);
  g_workspace_min.z() = argValue(argc, argv, "--z-min", 0.01);
  const int port_in = static_cast<int>(argValue(argc, argv, "--port-in", 7100));
  const int port_out = static_cast<int>(argValue(argc, argv, "--port-out", 7101));

  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
  prctl(PR_SET_PDEATHSIG, SIGTERM);  // if the Python teleop dies, stop commanding the robot

  Eigen::Matrix<double, 6, 6> K = Eigen::Matrix<double, 6, 6>::Zero();
  Eigen::Matrix<double, 6, 6> D = Eigen::Matrix<double, 6, 6>::Zero();
  K.topLeftCorner<3, 3>() = k_trans * Eigen::Matrix3d::Identity();
  K.bottomRightCorner<3, 3>() = k_rot * Eigen::Matrix3d::Identity();
  D.topLeftCorner<3, 3>() = d_trans * Eigen::Matrix3d::Identity();
  D.bottomRightCorner<3, 3>() = d_rot * Eigen::Matrix3d::Identity();

  try {
    franka::Robot robot(ip, enforce_rt ? franka::RealtimeConfig::kEnforce
                                       : franka::RealtimeConfig::kIgnore);
    robot.automaticErrorRecovery();  // clear a leftover reflex from before we started
    // A person can push the arm around without tripping a reflex (that locks it rigid, and it then
    // stays where it was pushed). Safe because our own command can never exceed ~45 N (error cap +
    // integral cap); a real crash still trips it.
    robot.setCollisionBehavior({{60, 60, 60, 60, 60, 60, 60}}, {{90, 90, 90, 90, 90, 90, 90}},
                               {{60, 60, 60, 60, 60, 60}}, {{90, 90, 90, 90, 90, 90}});
    franka::Model model = robot.loadModel();
    franka::RobotState s0 = robot.readOnce();
    const Eigen::Affine3d home_tf(Eigen::Matrix4d::Map(
        model.pose(franka::Frame::kEndEffector, kHomeJoints, s0.F_T_EE, s0.EE_T_K).data()));
    const Eigen::Vector3d p_home = home_tf.translation();
    const Eigen::Quaterniond q_home(home_tf.rotation());
    const Eigen::Matrix<double, 7, 1> q_null_home =
        Eigen::Map<const Eigen::Matrix<double, 7, 1>>(kHomeJoints.data());
    std::cout << "[bridge] Ready pose: gripper at " << p_home.transpose() << " m" << std::endl;
    std::cout << "[bridge] Connected to " << ip << " (realtime "
              << (enforce_rt ? "enforced" : "not enforced") << ", K " << k_trans << " N/m, "
              << k_rot << " Nm/rad, D " << d_trans << "/" << d_rot << ", integral " << ki_trans << "/" << ki_rot << ", smoothing " << filter_tau * 1000 << " ms, floor z " << g_workspace_min.z() << " m)" << std::endl;

    std::thread receiver(receiverThread, port_in);
    std::thread publisher(publisherThread, port_out);
    std::thread gripper_worker;
    if (!argFlag(argc, argv, "--no-gripper"))
      gripper_worker = std::thread(gripperThread, ip, argFlag(argc, argv, "--home-gripper"));

    int rc = 0;
    try {
    while (!g_stop) {
      // (Re)start the torque loop, holding the current pose until a target arrives
      franka::RobotState start = robot.readOnce();
      Eigen::Affine3d start_tf(Eigen::Matrix4d::Map(start.O_T_EE.data()));
      Eigen::Vector3d p_sp = start_tf.translation();
      Eigen::Quaterniond q_sp(start_tf.rotation());
      Eigen::Matrix<double, 7, 1> q_null = Eigen::Map<const Eigen::Matrix<double, 7, 1>>(start.q.data());
      Target target;
      target.p = p_sp;
      target.q = q_sp;
      Eigen::Matrix<double, 6, 1> wrench_i = Eigen::Matrix<double, 6, 1>::Zero();
      Eigen::Vector3d v_ff = Eigen::Vector3d::Zero();  // setpoint linear velocity, base frame
      Eigen::Vector3d w_ff = Eigen::Vector3d::Zero();  // setpoint angular velocity, base frame
      bool homing = false;
      Eigen::Matrix<double, 7, 1> home_q0 = Eigen::Matrix<double, 7, 1>::Zero();
      double home_t = 0.0, home_T = 0.0;

      auto callback = [&](const franka::RobotState& rs, franka::Duration period) -> franka::Torques {
        const double dt = std::max(period.toSec(), 0.001);
        const double now = nowSec();
        {
          std::unique_lock<std::mutex> lock(g_target_mutex, std::try_to_lock);
          if (lock.owns_lock()) target = g_target;  // otherwise keep last copy; never block here
        }

        std::array<double, 7> coriolis_a = model.coriolis(rs);
        std::array<double, 42> jac_a = model.zeroJacobian(franka::Frame::kEndEffector, rs);
        Eigen::Map<const Eigen::Matrix<double, 7, 1>> coriolis(coriolis_a.data());
        Eigen::Map<const Eigen::Matrix<double, 6, 7>> J(jac_a.data());
        Eigen::Map<const Eigen::Matrix<double, 7, 1>> q(rs.q.data());
        Eigen::Map<const Eigen::Matrix<double, 7, 1>> dq(rs.dq.data());
        Eigen::Affine3d tf(Eigen::Matrix4d::Map(rs.O_T_EE.data()));
        Eigen::Vector3d p = tf.translation();
        Eigen::Quaterniond o(tf.rotation());
        Eigen::Matrix<double, 7, 1> tau;

        if (target.mode == 2 && now - target.t_recv < kStaleTargetSec) {
          // ---- Home: joint-space move to the ready pose
          if (!homing) {
            homing = true;
            home_q0 = q;
            home_t = 0.0;
            home_T = std::max(2.0, M_PI_2 * (q_null_home - home_q0).cwiseAbs().maxCoeff() / kHomeJointSpeed);
          }
          home_t += dt;
          const double s_home = home_t >= home_T ? 1.0 : 0.5 - 0.5 * std::cos(M_PI * home_t / home_T);
          const Eigen::Matrix<double, 7, 1> q_d = home_q0 + s_home * (q_null_home - home_q0);
          for (int i = 0; i < 7; ++i) tau[i] = kHomeK[i] * (q_d[i] - q[i]) - kHomeD[i] * dq[i];
          tau += coriolis;
          // Keep the Cartesian setpoint on the arm so handing back to teleop is seamless
          p_sp = p;
          q_sp = o;
          v_ff.setZero();
          w_ff.setZero();
          wrench_i.setZero();
          q_null = q_null_home;
          g_clamped = false;
        } else {
        homing = false;
        // Where the setpoint should head: the target if fresh and sane, else stay put
        Eigen::Vector3d p_goal = p_sp;
        Eigen::Quaterniond q_goal = q_sp;
        bool clamped = false;
        if (target.mode == 1 && g_armed && now - target.t_recv < kStaleTargetSec) {
          Eigen::Vector3d p_clamped = target.p.cwiseMax(g_workspace_min).cwiseMin(kWorkspaceMax);
          clamped = (p_clamped - target.p).norm() > 1e-4;
          if ((p_clamped - p_sp).norm() < kMaxTargetJump) {
            p_goal = p_clamped;
            q_goal = target.q;
          }
        }

        g_clamped = clamped;

        // Smooth the setpoint toward the goal: low-pass, then a speed limit
        const double alpha = 1.0 - std::exp(-dt / filter_tau);
        Eigen::Vector3d step = alpha * (p_goal - p_sp);
        const double max_step = target.max_v * dt;
        if (step.norm() > max_step) step *= max_step / step.norm();
        p_sp += step;
        // Feed the setpoint's velocity to the damper, so the arm doesn't trail ~D/K (60 ms) behind
        v_ff += (1.0 - std::exp(-dt / kFeedforwardTau)) * (step / dt - v_ff);
        if (q_goal.coeffs().dot(q_sp.coeffs()) < 0.0) q_goal.coeffs() *= -1.0;
        const double angle = q_sp.angularDistance(q_goal);
        Eigen::Vector3d w_now = Eigen::Vector3d::Zero();
        if (angle > 1e-9) {
          const double rot_step = std::min(alpha * angle, target.max_w * dt);
          const Eigen::Quaterniond q_prev = q_sp;
          q_sp = q_sp.slerp(rot_step / angle, q_goal).normalized();
          Eigen::AngleAxisd d(q_sp * q_prev.inverse());
          w_now = d.axis() * d.angle() / dt;
        }
        w_ff += (1.0 - std::exp(-dt / kFeedforwardTau)) * (w_now - w_ff);

        // Cartesian impedance around the setpoint (same law as libfranka's example) + null space
        Eigen::Matrix<double, 6, 1> err;
        err.head<3>() = p - p_sp;
        if (q_sp.coeffs().dot(o.coeffs()) < 0.0) o.coeffs() *= -1.0;
        Eigen::Quaterniond e_q(o.inverse() * q_sp);
        err.tail<3>() << e_q.x(), e_q.y(), e_q.z();
        err.tail<3>() = -tf.rotation() * err.tail<3>();
        if (err.head<3>().norm() > kMaxPosError) err.head<3>() *= kMaxPosError / err.head<3>().norm();
        if (err.tail<3>().norm() > kMaxRotError) err.tail<3>() *= kMaxRotError / err.tail<3>().norm();

        for (int i = 0; i < 6; ++i) {
          const double ki = i < 3 ? ki_trans : ki_rot;
          const double cap = i < 3 ? i_max_force : i_max_torque;
          wrench_i[i] = std::max(-cap, std::min(cap, wrench_i[i] - ki * err[i] * dt));
        }
        Eigen::Matrix<double, 6, 1> v_ref = Eigen::Matrix<double, 6, 1>::Zero();
        v_ref.head<3>() = v_ff;
        v_ref.tail<3>() = w_ff;
        Eigen::Matrix<double, 7, 1> tau_task = J.transpose() * (-K * err - D * (J * dq - v_ref) + wrench_i);
        // Null-space projector N = I - J^T (J J^T)^-1 J keeps the elbow near its start posture.
        // Damped (+ 1e-4 I) so it stays sane near a stretched-out, singular arm.
        Eigen::Matrix<double, 6, 6> JJt = J * J.transpose() + 1e-4 * Eigen::Matrix<double, 6, 6>::Identity();
        Eigen::Matrix<double, 6, 7> JJt_inv_J = JJt.ldlt().solve(J);
        Eigen::Matrix<double, 7, 7> N = Eigen::Matrix<double, 7, 7>::Identity() - J.transpose() * JJt_inv_J;
        Eigen::Matrix<double, 7, 1> tau_null = N * (k_null * (q_null - q) - 2.0 * std::sqrt(k_null) * dq);
        tau = tau_task + tau_null + coriolis;
        }  // end teleop (Cartesian) branch

        for (int i = 0; i < 7; ++i) {
          const double lo = kJointMin[i] + kJointLimitMargin, hi = kJointMax[i] - kJointLimitMargin;
          if (q[i] < lo) {
            tau[i] += kJointLimitGain[i] * (lo - q[i]) - (dq[i] < 0.0 ? kJointLimitDamping[i] * dq[i] : 0.0);
          } else if (q[i] > hi) {
            tau[i] -= kJointLimitGain[i] * (q[i] - hi) + (dq[i] > 0.0 ? kJointLimitDamping[i] * dq[i] : 0.0);
          }
        }
        for (int i = 0; i < 7; ++i) {
          const double excess = std::abs(dq[i]) - kJointSpeedBrakeFraction * kJointSpeedLimit[i];
          if (excess > 0.0) tau[i] -= kJointSpeedBrakeGain[i] * excess * (dq[i] > 0.0 ? 1.0 : -1.0);
        }

        // The robot adds gravity on top of our command; keep the total inside the joint limits
        std::array<double, 7> gravity = model.gravity(rs);
        std::array<double, 7> tau_out{};
        for (int i = 0; i < 7; ++i) {
          const double lim = kTorqueLimitFraction * kTorqueLimit[i];
          tau_out[i] = std::max(-lim - gravity[i], std::min(lim - gravity[i], tau[i]));
        }

        {
          std::unique_lock<std::mutex> lock(g_pub_mutex, std::try_to_lock);
          if (lock.owns_lock()) {
            g_pub.p = p;
            g_pub.q = o;
            g_pub.joints = rs.q;
            g_pub.robot_mode = static_cast<int>(rs.robot_mode);
            g_pub.valid = true;
          }
        }
        franka::Torques torques(tau_out);
        if (g_stop) return franka::MotionFinished(torques);
        return torques;
      };

      try {
        g_control_running = true;
        robot.control(callback);
        g_control_running = false;
      } catch (const franka::ControlException& e) {
        g_control_running = false;
        ++g_fault_count;
        std::cerr << "[bridge] Safety stop: " << e.what() << " -> recovering" << std::endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        while (!g_stop) {
          try {
            robot.automaticErrorRecovery();
            std::cerr << "[bridge] Recovered; holding current pose" << std::endl;
            break;
          } catch (const franka::Exception& e2) {
            std::cerr << "[bridge] Recovery failed (" << e2.what()
                      << "); is the activation device pressed? retrying in 1 s" << std::endl;
            std::this_thread::sleep_for(std::chrono::seconds(1));
          }
        }
        g_armed = false;  // no chasing an old target after a stop
      }
    }

    } catch (const franka::Exception& e) {
      std::cerr << "[bridge] " << e.what() << std::endl;
      rc = 2;
    }

    g_stop = true;
    g_gripper_cv.notify_all();
    receiver.join();
    publisher.join();
    if (gripper_worker.joinable()) gripper_worker.join();
    if (rc != 0) return rc;
  } catch (const franka::Exception& e) {
    std::cerr << "[bridge] " << e.what() << std::endl;
    return 2;
  }
  std::cout << "[bridge] Stopped" << std::endl;
  return 0;
}
