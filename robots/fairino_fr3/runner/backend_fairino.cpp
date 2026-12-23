// FAIRINO 제어기에 SDK(FRRobot)로 직접 붙는 연결. 이동 명령과 정지를 보내고, 읽은 관절값을 /<ns>/joint_states 로 낸다.
// 2026-12-23 SimMachine v4.0.2 (FR3 V6.0) 에서 잰 것에 맞춰 만들었다 (docs/05 의 3절).
#include "backend_fairino.h"

#include "config.h"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <thread>

#include <robot.h>  // FAIRINO SDK
#include <sensor_msgs/msg/joint_state.hpp>
#include <mujoco_ros2_control_msgs/srv/set_free_joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

FrInfo load_fr_info(const std::string& robot_yaml) {
    const YAML::Node y = YAML::LoadFile(robot_yaml);
    FrInfo info;
    info.ns = y["ns"].as<std::string>();
    info.joints = y["joints"].as<std::vector<std::string>>();
    const auto lower = y["joint_limits"]["lower"].as<std::vector<double>>(), upper = y["joint_limits"]["upper"].as<std::vector<double>>();
    if (info.joints.size() != 6 || lower.size() != 6 || upper.size() != 6) throw std::runtime_error(robot_yaml + ": joints 와 joint_limits 는 6개씩");
    std::copy(lower.begin(), lower.end(), info.lower.begin());
    std::copy(upper.begin(), upper.end(), info.upper.begin());
    info.deny = y["connect"]["deny"].as<std::vector<std::string>>();
    info.tool = y["tool"].as<int>();
    info.user = y["user"].as<int>();
    info.follow = y["sim"]["follow"].as<bool>();
    info.global = y["speed"]["global"].as<double>();
    info.joint_max = y["speed"]["joint_max"].as<double>();
    info.linear_max = y["speed"]["linear_max"].as<double>();
    info.ovl = y["speed"]["ovl"].as<double>();
    if (const YAML::Node l = y["limits"]; l && l["x"] && l["y"] && l["z"] && l["travel_z"]) {
        info.has_limits = true;
        for (int i = 0; i < 2; ++i) info.x[i] = l["x"][i].as<double>(), info.y[i] = l["y"][i].as<double>(), info.z[i] = l["z"][i].as<double>();
        info.travel_z = l["travel_z"].as<double>();
    }
    const YAML::Node chain = y["chain"];
    info.chain = {chain["d1"].as<double>(), chain["a2"].as<double>(), chain["a3"].as<double>(),
                  chain["d4"].as<double>(), chain["d5"].as<double>(), chain["d6"].as<double>()};
    const YAML::Node cam = y["sim"]["camera"];
    info.camera_position = cam["position"].as<std::array<double, 3>>();
    info.camera_right = cam["right"].as<std::array<double, 3>>();
    info.camera_down = cam["down"].as<std::array<double, 3>>();
    if (const YAML::Node sc = y["scene"]) {
        FrInfo::Scene s;
        s.frames = sc["frames"].as<std::vector<std::string>>();
        s.table_top = sc["table"]["top"].as<double>();
        s.fixed_position = sc["fixed_camera"]["position"].as<std::array<double, 3>>();
        s.fixed_right = sc["fixed_camera"]["right"].as<std::array<double, 3>>();
        s.fixed_down = sc["fixed_camera"]["down"].as<std::array<double, 3>>();
        for (int i = 0; i < 2; ++i) {
            s.table_x[i] = sc["table"]["x"][i].as<double>();
            s.table_y[i] = sc["table"]["y"][i].as<double>();
            s.reset_x[i] = sc["reset"]["x"][i].as<double>();
            s.reset_y[i] = sc["reset"]["y"][i].as<double>();
            s.reset_yaw[i] = sc["reset"]["yaw"][i].as<double>();
        }
        s.reset_gap = sc["reset"]["gap"].as<double>();
        info.scene = s;
    }
    if (y["tool_offset"]) info.tool_offset = y["tool_offset"].as<std::array<double, 6>>();
    if (y["observe"]) info.observe = y["observe"].as<std::array<double, 6>>();
    if (y["home"]) info.home = y["home"].as<std::array<double, 6>>();
    if (const YAML::Node g = y["sim"]["gripper"]) {
        info.gripper.command = g["command"].as<std::string>();
        info.gripper.joint = g["joint"].as<std::string>();
        info.gripper.open = g["open"].as<double>();
        info.gripper.close = g["close"].as<double>();
        info.gripper.timeout = g["timeout"].as<double>();
    }
    const size_t slash = robot_yaml.find_last_of('/');
    info.rules = (slash == std::string::npos ? std::string(".") : robot_yaml.substr(0, slash)) + "/rules.yaml";
    if (const YAML::Node l = YAML::LoadFile(info.rules)["limits"]["lift_speed"]) info.lift_speed = l.as<double>();
    if (!(info.global >= 1 && info.global <= 100)) throw std::runtime_error(robot_yaml + ": speed.global 은 1~100");
    return info;
}

namespace {
using Mat3 = std::array<std::array<double, 3>, 3>;
Mat3 times(const Mat3& a, const Mat3& b) {
    Mat3 c{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k) c[i][j] += a[i][k] * b[k][j];
    return c;
}
Mat3 rot_z(double a) { return {{{std::cos(a), -std::sin(a), 0}, {std::sin(a), std::cos(a), 0}, {0, 0, 1}}}; }
const Mat3 kRotX90 = {{{1, 0, 0}, {0, 0, -1}, {0, 1, 0}}};  // x 축 둘레로 +90도

// 관절 각도 [rad] → 팔꿈치(forearm_link), 손목(wrist2_link)의 자리와 손목의 방향. 좌표계는 frcobot_ros2 의
// fairino3_v6.urdf 와 같다 (MuJoCo 모델도 그 URDF 로 만든다). 2026-12-23 에 가상 제어기의 GetForwardKin 과 맞는 것을 확인
ArmPose fr_arm_pose(const std::array<double, 6>& chain, const std::array<double, 6>& q) {
    const double d1 = chain[0], a2 = chain[1], a3 = chain[2], d4 = chain[3];
    Mat3 r = rot_z(q[0]);
    std::array<double, 3> p{};
    const auto move = [&](double x, double y, double z) {
        for (int i = 0; i < 3; ++i) p[i] += r[i][0] * x + r[i][1] * y + r[i][2] * z;
    };
    move(0, 0, d1);
    r = times(times(r, kRotX90), rot_z(q[1]));
    move(-a2, 0, 0);
    r = times(r, rot_z(q[2]));
    ArmPose out{};
    out.elbow = p;
    move(-a3, 0, 0);
    r = times(r, rot_z(q[3]));
    move(0, 0, d4);
    r = times(times(r, kRotX90), rot_z(q[4]));
    out.wrist = p;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) out.rot[i][j] = r[i][j];
    return out;
}
}  // namespace

void apply_fr_config(const FrInfo& info, Config& cfg) {
    const auto chain = info.chain;
    cfg.arm.pose = [chain](const std::array<double, 6>& rad) { return fr_arm_pose(chain, rad); };
    for (int i = 0; i < 6; ++i) cfg.arm.joint_names[i] = info.joints[i];
    cfg.arm.lower = info.lower, cfg.arm.upper = info.upper;
    // wrist2_link 기준: 6번 관절의 축은 (0, y, d5) 를 지나는 +y 방향이고 플랜지 면은 y = d6, 손끝은 그 앞
    cfg.arm.tip = {0, chain[5] + info.tool_offset[2], chain[4]};
    cfg.arm.camera_right = info.camera_right, cfg.arm.camera_down = info.camera_down;
    const auto& x = info.camera_right, & y = info.camera_down;
    cfg.arm.camera_front = {x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]};
    cfg.camera_in_link5 = info.camera_position;
    cfg.joint_topic = "/" + info.ns + "/mj/joint_states";
    cfg.tcp_offset_z = info.tool_offset[2];
    if (info.has_limits) {
        cfg.limits.x = {info.x[0], info.x[1]}, cfg.limits.y = {info.y[0], info.y[1]}, cfg.limits.z = {info.z[0], info.z[1]};
        cfg.limits.travel_z = info.travel_z;
    }
    if (info.home) cfg.home = *info.home;
    if (info.observe) cfg.observe = *info.observe;
    if (!info.scene) {
        if (cfg.frames) throw std::runtime_error("robot.yaml 에 scene 이 없어 틀 장면을 쓸 수 없음");
        return;
    }
    const FrInfo::Scene& s = *info.scene;
    cfg.fixed_pos = s.fixed_position, cfg.fixed_x = s.fixed_right, cfg.fixed_y = s.fixed_down;
    cfg.reset.table_z = s.table_top;
    cfg.reset.table_x = {s.table_x[0], s.table_x[1]}, cfg.reset.table_y = {s.table_y[0], s.table_y[1]};
    if (!cfg.frames) return;
    FramesConfig& f = *cfg.frames;
    // 이 장면에 놓인 틀만 쓴다 (frames.yaml 에는 다른 장면의 틀도 있다)
    for (auto it = f.frames.begin(); it != f.frames.end();)
        it = std::find(s.frames.begin(), s.frames.end(), it->first) == s.frames.end() ? f.frames.erase(it) : std::next(it);
    if (f.frames.size() != s.frames.size()) throw std::runtime_error("robot.yaml 의 scene.frames 에 frames.yaml 에 없는 틀이 있음");
    f.fixed_pos = s.fixed_position, f.fixed_x = s.fixed_right, f.fixed_y = s.fixed_down;
    f.reset.x = {s.reset_x[0], s.reset_x[1]}, f.reset.y = {s.reset_y[0], s.reset_y[1]}, f.reset.yaw = {s.reset_yaw[0], s.reset_yaw[1]};
    f.reset.gap = s.reset_gap;
    f.reset.object_z += s.table_top - f.reset.frame_z;  // 테이블 윗면이 달라진 만큼
    f.reset.frame_z = s.table_top;
}

std::string fr_tool_mismatch(void* robot, const FrInfo& info) {
    FRRobot& sdk = *static_cast<FRRobot*>(robot);
    int id = -1;
    DescPose off{};
    if (sdk.GetActualTCPNum(0, &id) != 0 || sdk.GetTCPOffset(0, &off) != 0) return "제어기의 공구 좌표를 읽지 못함";
    const double got[6] = {off.tran.x, off.tran.y, off.tran.z, off.rpy.rx, off.rpy.ry, off.rpy.rz};
    bool same = id == info.tool;
    for (int i = 0; i < 6; ++i) same = same && std::abs(got[i] - info.tool_offset[i]) < 0.05;
    if (same) return "";
    char why[300];
    std::snprintf(why, sizeof why, "제어기의 공구 좌표가 robot.yaml 과 다름: 제어기 %d번 [%g %g %g %g %g %g], robot.yaml %d번 [%g %g %g %g %g %g]", id,
                  got[0], got[1], got[2], got[3], got[4], got[5], info.tool, info.tool_offset[0], info.tool_offset[1], info.tool_offset[2],
                  info.tool_offset[3], info.tool_offset[4], info.tool_offset[5]);
    return why;
}

namespace {

constexpr double kAngleTolerance = 1;  // 도착 판정 [deg]. 두산 연결과 같은 값
constexpr double kFollowed = 0.05;     // MuJoCo 팔이 다 왔다고 보는 차이 [deg]. 두산 연결과 같은 값
constexpr double kFingerStill = 0.002;  // 그리퍼 관절이 이보다 적게 바뀌면 그대로인 것으로 본다 [rad]
constexpr auto kFingerStart = 500ms;    // 명령 뒤 움직이기 시작할 때까지 주는 틈
constexpr auto kFingerSettle = 500ms;   // 이만큼 그대로면 멈춘 것
constexpr auto kJointPeriod = 10ms;    // 관절값을 내는 주기 (100 Hz)
// 바로 돌아오는 이동을 보낸 뒤 상태가 "움직이는 중" 으로 바뀌기까지 약 10 ms 가 걸린다. 이만큼 기다려도
// 바뀌지 않으면 움직일 거리가 없던 명령으로 본다
constexpr auto kStartWait = 150ms;
// 끝났다고 나온 뒤에도 읽히는 관절값이 목표에 조금 못 미친다. 이만큼까지 기다려 도착을 확인한다
constexpr auto kSettleWait = 1000ms;

class FairinoBackend : public Backend {
public:
    FairinoBackend(rclcpp::Node::SharedPtr node, const FrInfo& info, const std::string& host) : node_(std::move(node)), info_(info) {
        if (host.empty()) throw std::runtime_error("붙을 주소가 없음 (--robot-host)");
        if (std::find(info.deny.begin(), info.deny.end(), host) != info.deny.end())
            throw std::runtime_error(host + " 는 실기의 기본 주소라서 붙지 않음 (robot.yaml 의 connect.deny)");
        // SDK 객체는 없애지 않는다. 닫은 뒤에도 SDK 의 스레드가 잠깐 살아 있어, 없애는 순간 죽는 일이 있다
        sdk_ = new FRRobot;
        sdk_->SetLoggerLevel(1);
        if (const errno_t r = sdk_->RPC(host.c_str()); r != 0) throw std::runtime_error("FAIRINO " + host + " 에 붙지 못함 (RPC " + std::to_string(r) + ")");
        std::printf("FAIRINO %s 연결\n", host.c_str());
        char model[64] = {0}, web[64] = {0}, ctrl[64] = {0}, hw[8][128] = {{0}};
        sdk_->GetSoftwareVersion(model, web, ctrl);
        if (sdk_->GetHardwareVersion(hw[0], hw[1], hw[2], hw[3], hw[4], hw[5], hw[6], hw[7]) != 0 || std::strcmp(hw[0], "/") != 0) {
            close();
            throw std::runtime_error(std::string("가상 제어기의 값이 아니라서 시작하지 않음 (하드웨어 버전 '") + hw[0] + "')");
        }
        std::printf("FAIRINO 모델 %s, 제어기 %s\n", model, ctrl);
        {
            ROBOT_STATE_PKG before{};
            std::this_thread::sleep_for(100ms);  // 상태가 한 번은 들어오게
            sdk_->GetRobotRealTimeState(&before);
            std::printf("FAIRINO 붙었을 때 모드 %d (0 자동, 1 수동), 사용 설정 %d\n", int(before.robot_mode), int(before.rbtEnableState));
        }
        // 속도 인자(%)를 mm/s, deg/s 로 바꾸려면 전역 속도가 정해져 있어야 한다. 읽을 수는 없어 여기서 정한다
        if (sdk_->Mode(0) != 0 || sdk_->RobotEnable(1) != 0 || sdk_->SetSpeed(int(info.global)) != 0) {
            close();
            throw std::runtime_error("자동 모드, 사용 설정, 전역 속도를 맞추지 못함");
        }
        sdk_->ResetAllError();
        // 생성 코드와 limits 는 손끝 기준이다. 제어기의 공구 좌표가 다르면 모든 좌표가 어긋난다
        if (const std::string why = fr_tool_mismatch(sdk_, info); !why.empty()) {
            close();
            throw std::runtime_error(why + " (가상 제어기라면 fr_set_tool 로 맞춘다)");
        }
        joint_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>("/" + info.ns + "/joint_states", 10);
        publisher_ = std::thread([this] { publish_joints(); });
        // MuJoCo 가 내는 관절값. 이름으로 찾아 robot.yaml 의 joints 순서로 둔다 (그리퍼 관절이 섞여 온다)
        if (info.follow || !info.gripper.command.empty())
            mujoco_joints_ = node_->create_subscription<sensor_msgs::msg::JointState>(
                "/" + info.ns + "/mj/joint_states", rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::JointState& m) {
                    int found = 0;
                    for (size_t k = 0; k < m.name.size() && k < m.position.size(); ++k) {
                        for (int i = 0; i < 6; ++i)
                            if (m.name[k] == info_.joints[i]) actual_[i] = m.position[k] * 180 / M_PI, ++found;
                        if (m.name[k] == info_.gripper.joint) finger_ = m.position[k], ++finger_count_;
                    }
                    if (found == 6) ++actual_count_;
                });
        if (info.follow) std::printf("FAIRINO 이동이 끝나면 MuJoCo 팔(/%s/mj/joint_states)이 따라왔는지도 봄\n", info.ns.c_str());
        place_ = node_->create_client<PlaceObjects>("/" + info.ns + "/mj/mujoco_ros2_control_node/set_free_joint_state");
        if (!info.gripper.command.empty())
            grip_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>("/" + info.ns + "/mj/" + info.gripper.command + "/commands", 10);
    }

    ~FairinoBackend() override {
        quit_ = true;
        if (publisher_.joinable()) publisher_.join();
        {
            const std::lock_guard<std::mutex> lock(call_);
            sdk_->StopMotion();
        }
        close();
    }

    int movej(const double* j, double vel, double, const KeepGoing& ok) override {
        JointPos q(j[0], j[1], j[2], j[3], j[4], j[5]);
        ExaxisPos axis{};
        DescPose offset{};
        const float percent = float(std::clamp(vel / info_.joint_full() * 100, 1.0, 100.0));
        return run("MoveJ", [&] { return sdk_->MoveJ(&q, info_.tool, info_.user, percent, 100, float(info_.ovl), &axis, 0, 0, &offset); },
                   Arrive::Joint, j, ok);
    }

    // pose: x, y, z [mm], rx, ry, rz [deg, 고정축 XYZ]. vel 은 mm/s
    int movel(const double* p, double vel, double, const KeepGoing& ok) override {
        DescPose d(p[0], p[1], p[2], p[3], p[4], p[5]);
        ExaxisPos axis{};
        DescPose offset{};
        const float percent = float(std::clamp(vel / info_.linear_full() * 100, 1.0, 100.0));
        return run("MoveL", [&] { return sdk_->MoveL(&d, info_.tool, info_.user, percent, 100, float(info_.ovl), 0, 0, &axis, 0, 0, &offset); },
                   Arrive::Pose, p, ok);
    }

    // 지금 자세 그대로 곧게 올린다
    int lift(double dz, const KeepGoing& ok) override {
        double p[6];
        if (!pose(p)) {
            error = "현재 위치를 읽지 못함";
            return 1;
        }
        p[2] += dz;
        return movel(p, info_.lift_speed, 0, ok);
    }

    // 그리퍼는 MuJoCo 쪽에만 있다 (가상 제어기에는 없다). 명령을 내고 손가락 관절이 멈출 때까지 기다린다.
    // 기다리는 시간을 정해 두지 않는 까닭: 물체를 잡으면 일찍 멈추고, 걸리는 시간이 모델마다 다르다
    int gripper(int close, const KeepGoing& ok) override {
        const FrInfo::Gripper& g = info_.gripper;
        if (!grip_) {
            error = "robot.yaml 에 sim.gripper 가 없음";
            return 1;
        }
        std_msgs::msg::Float64MultiArray msg;
        msg.data = {close ? g.close : g.open};
        grip_->publish(msg);
        const auto start = Clock::now();
        auto still = start;
        const long seen = finger_count_;
        double last = finger_;
        for (;;) {
            rclcpp::spin_some(node_);
            const auto now = Clock::now();
            if (std::abs(finger_ - last) > kFingerStill) last = finger_, still = now;
            // 명령이 닿아 움직이기 시작할 틈을 준 뒤, 한동안 그대로면 끝난 것이다
            if (finger_count_ != seen && now - start > kFingerStart && now - still > kFingerSettle) return 0;
            if (now - start > std::chrono::duration<double>(g.timeout)) {
                error = finger_count_ == seen ? "MuJoCo 의 그리퍼 관절값을 받지 못함" : "그리퍼가 멈추지 않음";
                return 1;
            }
            if (!ok()) {
                error = "멈춤";
                return 1;
            }
            std::this_thread::sleep_for(10ms);
        }
    }

    // 시뮬레이션의 물체를 옮긴다 (리셋). 두산 연결과 같은 서비스이고 이름공간만 다르다
    bool place_objects(const std::map<std::string, std::array<double, 4>>& objects) override {
        auto req = std::make_shared<PlaceObjects::Request>();
        for (const auto& [name, p] : objects) {
            mujoco_ros2_control_msgs::msg::FreeJointState s;  // 속도는 0 (기본값)
            s.name = name;
            s.pose.header.frame_id = "world";  // 월드 원점 = 로봇 베이스
            s.pose.pose.position.x = p[0] / 1000;
            s.pose.pose.position.y = p[1] / 1000;
            s.pose.pose.position.z = p[2] / 1000;
            s.pose.pose.orientation.z = std::sin(p[3] * M_PI / 360);
            s.pose.pose.orientation.w = std::cos(p[3] * M_PI / 360);
            req->free_joints.push_back(s);
        }
        // 응답이 사라지는 일이 있어 다시 보낸다. 여러 번 보내도 결과는 같다
        for (int i = 0; i < 2; ++i) {
            if (place_->wait_for_service(10s)) {
                auto future = place_->async_send_request(req);
                if (rclcpp::spin_until_future_complete(node_, future, 5s) == rclcpp::FutureReturnCode::SUCCESS) {
                    if (future.get()->success) return true;
                    error = future.get()->message;
                    continue;
                }
            }
            error = "물체를 옮기는 서비스가 응답하지 않음";
        }
        return false;
    }

    bool tip(double* xyz) override {
        ROBOT_STATE_PKG s{};
        if (sdk_->GetRobotRealTimeState(&s) != 0) return false;
        std::copy(s.tl_cur_pos, s.tl_cur_pos + 3, xyz);
        return true;
    }

    bool stop() override {
        const std::lock_guard<std::mutex> lock(call_);
        motion_ = Motion{};
        // 2026-12-23 시험에서 StopMotion 을 보냈는데 팔이 목표까지 간 일이 한 번 있었다 (15번쯤 가운데 한 번, 원인 모름).
        // 그래서 보낸 뒤 정말 멈췄는지 보고, 아니면 다시 보낸다. 멈추는 데는 65 ms 쯤 걸린다
        for (int attempt = 0; attempt < 4; ++attempt) {
            const errno_t r = sdk_->StopMotion();
            if (r != 0 || attempt > 0) std::printf("FAIRINO StopMotion %d번째 (반환 %d)\n", attempt + 1, int(r));
            for (int i = 0; i < 6; ++i) {
                std::this_thread::sleep_for(50ms);
                ROBOT_STATE_PKG s{};
                if (i > 0 && sdk_->GetRobotRealTimeState(&s) == 0 && s.motion_done == 1) return true;
            }
        }
        std::printf("FAIRINO 정지 명령을 네 번 보냈는데 멈추지 않음\n");
        return false;
    }

    bool joints(double* q) override {
        ROBOT_STATE_PKG s{};
        if (sdk_->GetRobotRealTimeState(&s) != 0) return false;
        std::copy(s.jt_cur_pos, s.jt_cur_pos + 6, q);
        return true;
    }

    bool tip_pose_at(const double* j, double* pose) override {
        JointPos q(j[0], j[1], j[2], j[3], j[4], j[5]);
        DescPose p{};
        const std::lock_guard<std::mutex> lock(call_);
        if (sdk_->GetForwardKin(&q, &p) != 0) return false;
        const double v[6] = {p.tran.x, p.tran.y, p.tran.z, p.rpy.rx, p.rpy.ry, p.rpy.rz};
        std::copy(v, v + 6, pose);
        return true;
    }

    bool connected() override {
        ROBOT_STATE_PKG s{};
        return sdk_->GetRobotRealTimeState(&s) == 0;
    }
    // 가상 제어기에만 붙는다 (생성자에서 확인)
    bool is_virtual() override { return true; }

    SdkLink sdk() override { return {sdk_, &call_}; }

    bool pose(double* p) override {
        ROBOT_STATE_PKG s{};
        if (sdk_->GetRobotRealTimeState(&s) != 0) return false;
        std::copy(s.tl_cur_pos, s.tl_cur_pos + 6, p);
        return true;
    }

    // send: 바로 돌아오는 꼴(blendT, blendR 이 0 이상)의 이동 명령을 보낸다
    bool motion_begin(const std::function<bool()>& send, Arrive kind, const double* target) override {
        motion_ = Motion{};
        if (!connected()) {
            error = "로봇 제어기와 연결이 끊김";
            return false;
        }
        if (!send()) {
            if (error.empty()) error = "이동 명령을 보내지 못함";
            return false;
        }
        motion_.phase = Motion::Start;
        motion_.kind = kind;
        if (target) std::copy(target, target + 6, motion_.target);
        motion_.since = Clock::now();
        return true;
    }

    int motion_poll() override {
        Motion& m = motion_;
        if (m.phase == Motion::None) return 0;
        const auto fail = [&](const std::string& why) {
            error = why;
            m.phase = Motion::None;
            return -1;
        };
        ROBOT_STATE_PKG s{};
        if (sdk_->GetRobotRealTimeState(&s) != 0) return fail("로봇 제어기와 연결이 끊김");
        const auto now = Clock::now();
        const bool idle = s.motion_done == 1 && s.robot_state == 1;
        if (m.phase == Motion::Start) {
            // 보낸 직후에는 아직 멈춘 것으로 보인다. 움직이기 시작한 것을 본 뒤에야 "끝" 을 믿는다
            if (!idle) m.phase = Motion::Moving;
            else if (now - m.since > kStartWait) m.phase = Motion::Settle, m.since = now;
            return 2;
        }
        if (m.phase == Motion::Moving) {
            if (idle) m.phase = Motion::Settle, m.since = now;
            return 2;
        }
        // 멈췄다. 목표에 왔는지 본다
        bool there = m.kind == Arrive::None || m.phase == Motion::Follow;
        if (m.kind == Arrive::Joint) {
            double off = 0;
            for (int i = 0; i < 6; ++i) off = std::max(off, std::abs(s.jt_cur_pos[i] - m.target[i]));
            there = off < kAngleTolerance;
        } else if (m.kind == Arrive::Pose) {
            there = std::hypot(s.tl_cur_pos[0] - m.target[0], s.tl_cur_pos[1] - m.target[1], s.tl_cur_pos[2] - m.target[2]) < 1;
        }
        if (!there) {
            if (now - m.since < kSettleWait) return 2;
            return fail("목표에 도착하지 못함 (도중에 멈췄거나 제어기가 거부)");
        }
        if (!info_.follow) {
            m.phase = Motion::None;
            return 0;
        }
        // 제어기는 멈췄다. MuJoCo 팔이 그 관절값까지 따라왔는지 본다 (두산 연결의 follow 와 같은 판정)
        if (m.phase != Motion::Follow) {
            std::copy(s.jt_cur_pos, s.jt_cur_pos + 6, m.want);
            m.phase = Motion::Follow;
            m.seen = actual_count_;
            m.best = 1e9;
            m.since = now;
        }
        rclcpp::spin_some(node_);
        double e = 1e9;
        if (actual_count_ != m.seen) {  // 지금부터 받은 값만 본다
            e = 0;
            for (int i = 0; i < 6; ++i) e = std::max(e, std::abs(actual_[i] - m.want[i]));
        }
        if (e < kFollowed) {
            m.phase = Motion::None;
            return 0;
        }
        if (e < m.best - 0.02) m.best = e, m.since = now;
        if (now - m.since < 1s) return 2;
        if (e < kAngleTolerance) {
            m.phase = Motion::None;
            return 0;
        }
        char why[100];
        std::snprintf(why, sizeof why, "팔이 목표까지 가지 못함 (관절 오차 %.1f deg, 무언가에 막혔을 수 있음)", e);
        return fail(actual_count_ == m.seen ? "MuJoCo 의 관절 자세를 받지 못함" : why);
    }

    bool motion_active() override { return motion_.phase != Motion::None; }

private:
    struct Motion {
        enum { None, Start, Moving, Settle, Follow } phase = None;
        Arrive kind = Arrive::None;
        double target[6] = {};
        Clock::time_point since;
        double want[6] = {};   // Follow: 제어기가 멈춘 관절값 [deg]
        long seen = 0;         // Follow 를 시작할 때까지 받은 MuJoCo 관절값의 개수
        double best = 1e9;
    };

    // 바로 돌아오는 꼴의 이동을 보내고 끝날 때까지 기다린다
    int run(const char* name, const std::function<errno_t()>& call, Arrive kind, const double* target, const KeepGoing& ok) {
        errno_t r = 0;
        const bool sent = motion_begin(
            [&] {
                const std::lock_guard<std::mutex> lock(call_);
                r = call();
                if (r != 0) sdk_->ResetAllError();  // 거부한 뒤에는 풀기 전까지 다음 명령도 받지 않는다
                return r == 0;
            },
            kind, target);
        if (!sent) {
            if (r != 0) error = std::string(name) + " 를 제어기가 거부 (" + std::to_string(r) + ")";
            return 1;
        }
        for (;;) {
            const int p = motion_poll();
            if (p == 0) return 0;
            if (p < 0) return 1;
            if (!ok()) {
                error = "멈춤";
                return 1;
            }
            std::this_thread::sleep_for(5ms);
        }
    }

    int later(const char* what) {
        error = std::string("FAIRINO 연결에는 아직 ") + what + " 이 없음";
        return 1;
    }

    void close() {
        sdk_->CloseRPC();
        std::this_thread::sleep_for(2s);  // SDK 의 스레드가 다 끝날 때까지
    }

    // 관절값을 계속 읽어 낸다. 상태는 SDK 가 8 ms 마다 받아 두므로 읽기는 통신을 하지 않는다
    void publish_joints() {
        sensor_msgs::msg::JointState m;
        m.name = info_.joints;
        m.position.resize(6);
        for (auto next = Clock::now(); !quit_; std::this_thread::sleep_until(next)) {
            next = std::max(next + kJointPeriod, Clock::now());
            ROBOT_STATE_PKG s{};
            if (sdk_->GetRobotRealTimeState(&s) != 0) continue;
            // 연결이 끊기면 SDK 가 상태를 0 으로 지운다. 그 값은 내지 않는다
            if (s.robotTime.year == 0) continue;
            for (int i = 0; i < 6; ++i) m.position[i] = s.jt_cur_pos[i] * M_PI / 180;
            m.header.stamp = node_->now();
            joint_pub_->publish(m);
        }
    }

    rclcpp::Node::SharedPtr node_;
    FrInfo info_;
    FRRobot* sdk_ = nullptr;
    std::mutex call_;  // SDK 의 명령 함수를 한 번에 하나씩 부른다
    Motion motion_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr mujoco_joints_;
    double actual_[6] = {};   // MuJoCo 팔의 관절값 [deg]. 받는 것도 읽는 것도 motion_poll 을 부르는 스레드
    long actual_count_ = 0;
    using PlaceObjects = mujoco_ros2_control_msgs::srv::SetFreeJointState;
    rclcpp::Client<PlaceObjects>::SharedPtr place_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr grip_;
    double finger_ = 0;       // MuJoCo 의 그리퍼 관절값 [rad]
    long finger_count_ = 0;
    std::thread publisher_;
    std::atomic<bool> quit_{false};
};

}  // namespace

std::unique_ptr<Backend> make_fairino_backend(rclcpp::Node::SharedPtr node, const FrInfo& info, const std::string& host) {
    return std::make_unique<FairinoBackend>(std::move(node), info, host);
}
