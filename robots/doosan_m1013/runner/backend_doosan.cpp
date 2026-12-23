// 두산 컨트롤러(지금은 에뮬레이터)에 DRFL 로 직접 연결한다. 두산 ROS2 제어기(dsr_controller2)를 거치지 않는다.
// 이동 명령과 정지를 보내고, 읽은 관절값을 /dsr01/joint_states 로 낸다. MuJoCo 팔은 그 값을 따라온다.
// 그리퍼와 물체 옮기기는 MuJoCo 쪽 토픽과 서비스를 쓴다.
//
// 2026-12-18 에 에뮬레이터 3.0.1 로 확인한 것:
// - amovej, amovel 은 바로 돌아오고, 끝났는지는 check_motion() 으로 본다 (이동 중 2, 끝나면 0)
// - 닿지 않는 좌표나 관절 한계 밖이어도 true 를 돌려주고 움직이지 않는다. 이유는 알람 콜백으로 온다
// - 관절값은 약 0.1초마다 바뀐다
// - jog_h2r 뒤에 hold2run 이 끊기면 약 0.5초 뒤 스스로 멈춘다
// - 이 프로그램이 죽으면 로봇이 멈추고 서보가 꺼진다. 다시 연결해 서보를 켜면 된다
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <stdexcept>
#include <thread>

#include <DRFLEx.h>
#include <mujoco_ros2_control_msgs/srv/set_free_joint_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "backend_doosan.h"

namespace {

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

constexpr double kGripperOpen = 0.0;
constexpr double kGripperClose = 0.8;
constexpr auto kGripperWait = 4000ms;  // MuJoCo 2F-85 는 40mm 큐브까지 닫는 데 약 3.5초
constexpr auto kSettleWait = 500ms;    // 흔들림이 멎을 때까지 집기/놓기 전에 기다린다
constexpr float kCondNone = -10000;    // DR_COND_NONE: 회전 속도는 제어기가 정한다
constexpr double kPosTolerance = 2;    // 도착 판정 [mm]
constexpr double kAngleTolerance = 1;  // 도착 판정 [deg]
constexpr double kFollowed = 0.05;     // 실제 관절이 다 왔다고 보는 차이 [deg]
constexpr auto kJointPeriod = 10ms;    // 관절값을 내는 주기 (100 Hz)
constexpr double kJump = 10;           // 한 주기에 이보다 크게 바뀐 관절값은 바로 믿지 않는다 [deg]
constexpr const char* kJointTopic = "/dsr01/joint_states";

double rad(double deg) { return deg * M_PI / 180; }

// 두 ZYZ 자세 사이의 회전각 [deg]. b=180 이면 a, c 값이 달라도 같은 자세일 수 있어 회전 행렬로 비교한다
double angle_between(const double* p, const double* q) {
    const auto matrix = [](const double* e, double (&m)[3][3]) {
        const double ca = cos(rad(e[0])), sa = sin(rad(e[0])), cb = cos(rad(e[1])), sb = sin(rad(e[1])),
                     cc = cos(rad(e[2])), sc = sin(rad(e[2]));
        const double r[3][3] = {{ca * cb * cc - sa * sc, -ca * cb * sc - sa * cc, ca * sb},
                                {sa * cb * cc + ca * sc, -sa * cb * sc + ca * cc, sa * sb},
                                {-sb * cc, sb * sc, cb}};
        std::copy(&r[0][0], &r[0][0] + 9, &m[0][0]);
    };
    double a[3][3], b[3][3], trace = 0;
    matrix(p, a);
    matrix(q, b);
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) trace += a[i][j] * b[i][j];
    return std::acos(std::clamp((trace - 1) / 2, -1.0, 1.0)) * 180 / M_PI;
}

// DRFL 의 콜백은 함수 포인터라서 연결과 그 상태를 하나만 둔다. 콜백에서는 값만 적는다
struct Drfl : DRAFramework::CDRFLEx {
    void* handle() { return _rbtCtrl; }  // DRFL 코드 실행이 C 함수를 직접 부를 때 쓴다
} g_drfl;
constexpr const char* kTcpName = "motion_tip";
std::atomic<int> g_access{-1}, g_system{-1};
std::atomic<bool> g_disconnected{false};
std::mutex g_alarm_mutex;
std::string g_alarm;  // 마지막 이동 명령 뒤에 온 알람

class DrflBackend : public Backend {
    using PlaceObjects = mujoco_ros2_control_msgs::srv::SetFreeJointState;

public:
    DrflBackend(rclcpp::Node::SharedPtr node, double tcp_offset_z, const std::string& mujoco_joint_topic,
                const std::string& host, int port)
        : node_(std::move(node)), tcp_offset_z_(tcp_offset_z) {
        connect(host, port);
        try {
            // 실제 로봇에 붙었으면 아무것도 보내지 않고 끝낸다. 가상/실제는 읽기만 하고 바꾸지 않는다
            if (g_drfl.get_robot_system() != ROBOT_SYSTEM_VIRTUAL) throw std::runtime_error("가상 로봇이 아니라서 시작하지 않음");
            g_system = ROBOT_SYSTEM_VIRTUAL;
            take_control();
            clear_tip();  // 앞서 띄운 실행기가 DRFL 코드를 돌리다 죽었으면 손끝 등록이 남아 있다
            if (!g_drfl.set_robot_mode(ROBOT_MODE_AUTONOMOUS)) throw std::runtime_error("set_robot_mode 실패");
            g_drfl.set_auto_servo_off(false, 5.0f);  // 5분 쉬면 서보가 꺼지는 기능을 끈다
            std::this_thread::sleep_for(300ms);      // 서보를 켠 직후에는 관절값이 0 으로 읽히는 일이 있다
            double q[6];
            if (!read_joints(q)) throw std::runtime_error("관절값을 읽지 못함");
        } catch (...) {
            g_drfl.close_connection();
            throw;
        }

        mujoco_joints_ = node_->create_subscription<sensor_msgs::msg::JointState>(
            mujoco_joint_topic, rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::JointState& m) {
                for (size_t i = 0; i < m.name.size() && i < m.position.size(); ++i)
                    if (m.name[i].size() == 7 && m.name[i].rfind("joint_", 0) == 0 && m.name[i][6] >= '1' && m.name[i][6] <= '6')
                        actual_[m.name[i][6] - '1'] = m.position[i] * 180 / M_PI;
                ++joint_count_;
            });
        place_ = node_->create_client<PlaceObjects>("/dsr01/mj/mujoco_ros2_control_node/set_free_joint_state");
        grip_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(
            "/dsr01/mj/left_knuckle_position_controller/commands", 10);
        joint_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(kJointTopic, 10);
        publisher_ = std::thread([this] { publish_joints(); });
    }

    ~DrflBackend() override {
        quit_ = true;
        if (publisher_.joinable()) publisher_.join();
        g_drfl.stop(STOP_TYPE_QUICK);
        g_drfl.close_connection();
    }

    int movej(const double* j, double vel, double acc, const KeepGoing& ok) override {
        float target[6];
        std::copy(j, j + 6, target);
        const auto arrived = [&] {
            double now[6], error = 0;
            if (!read_joints(now)) return false;
            for (int i = 0; i < 6; ++i) error = std::max(error, std::abs(now[i] - j[i]));
            return error < kAngleTolerance;
        };
        if (const int r = move([&] { return g_drfl.amovej(target, float(vel), float(acc)); }, arrived, ok)) return r;
        return follow(ok);
    }

    int movel(const double* p, double vel, double acc, const KeepGoing& ok) override {
        double flange[6];
        std::copy(p, p + 6, flange);
        flange[2] += tcp_offset_z_;  // 손끝 → 플랜지. 그리퍼가 아래로 향한 자세(b = 180)에서만 맞다
        return line(flange, vel, acc, ok);
    }

    int lift(double dz, const KeepGoing& ok) override {
        double p[6];
        if (!pose(p)) {
            error = "현재 위치를 읽지 못함";
            return 1;
        }
        p[2] += dz;
        return line(p, 50, 50, ok);
    }

    int gripper(int close, const KeepGoing& ok) override {
        if (!wait(kSettleWait, ok)) return -1;
        std_msgs::msg::Float64MultiArray msg;
        msg.data = {close ? kGripperClose : kGripperOpen};
        grip_->publish(msg);
        return wait(kGripperWait, ok) ? 0 : -1;
    }

    bool tip(double* xyz) override {
        double p[6];
        if (!pose(p)) return false;
        // 손끝을 등록하지 않았으면 읽은 것은 플랜지다. 플랜지 z 축 방향으로 tcp_offset_z 만큼 나간 곳이 손끝
        const double out = tool_on_ ? 0 : tcp_offset_z_;
        xyz[0] = p[0] + out * std::cos(rad(p[3])) * std::sin(rad(p[4]));
        xyz[1] = p[1] + out * std::sin(rad(p[3])) * std::sin(rad(p[4]));
        xyz[2] = p[2] + out * std::cos(rad(p[4]));
        return true;
    }

    // DRFL 코드를 실행하는 동안에만 손끝을 컨트롤러의 TCP 로 등록한다. 그동안 좌표는 모두 손끝 기준이다.
    // 평소에는 등록하지 않아 조그와 기존 이동이 로봇(플랜지) 기준으로 동작한다 (사용자 결정 2026-12-18)
    bool tool_begin() override {
        if (tool_on_) return true;
        if (!ready()) return false;
        const auto start = Clock::now();
        float tcp[6] = {0, 0, float(tcp_offset_z_), 0, 0, 0};
        bool ok = g_drfl.set_robot_mode(ROBOT_MODE_MANUAL);
        std::this_thread::sleep_for(300ms);
        ok = ok && g_drfl.add_tcp(kTcpName, tcp);
        std::this_thread::sleep_for(300ms);
        ok = ok && g_drfl.set_tcp(kTcpName);
        std::this_thread::sleep_for(300ms);
        ok = ok && g_drfl.get_tcp() == kTcpName;
        tool_on_ = ok;
        if (!ok) clear_tip();
        if (!g_drfl.set_robot_mode(ROBOT_MODE_AUTONOMOUS)) ok = false;
        std::this_thread::sleep_for(100ms);
        if (!ok) error = "손끝(TCP)을 컨트롤러에 등록하지 못함";
        std::printf("TCP %s z=%g mm 등록 %s (%.1f s)\n", kTcpName, tcp_offset_z_, ok ? "함" : "실패",
                    std::chrono::duration<double>(Clock::now() - start).count());
        return ok;
    }

    void tool_end() override {
        if (!tool_on_) return;
        // 정지 명령 직후일 수 있어 로봇이 멈출 때까지 기다린다
        const auto start = Clock::now();
        for (int i = 0; i < 40 && in_motion(); ++i) std::this_thread::sleep_for(50ms);
        clear_tip();
        g_drfl.set_robot_mode(ROBOT_MODE_AUTONOMOUS);
        std::this_thread::sleep_for(100ms);
        tool_on_ = false;
        std::printf("TCP 지움 (%.1f s), 남은 TCP '%s'\n", std::chrono::duration<double>(Clock::now() - start).count(),
                    g_drfl.get_tcp().c_str());
    }

    DrflLink drfl() override { return {g_drfl.handle(), &query_}; }

    bool motion_begin(const std::function<bool()>& send, Arrive kind, const double* target) override {
        motion_ = Motion{};
        if (!ready()) return false;
        {
            const std::lock_guard<std::mutex> lock(g_alarm_mutex);
            g_alarm.clear();
        }
        if (!send()) {
            error = "이동 명령을 보내지 못함";
            return false;
        }
        motion_.phase = Motion::Controller;
        motion_.kind = kind;
        std::copy(target, target + 6, motion_.target);
        motion_.idle_since = Clock::now();
        return true;
    }

    // move() 와 follow() 를 한 번에 한 걸음씩 하는 것
    int motion_poll() override {
        Motion& m = motion_;
        const auto fail = [&](const std::string& why) {
            error = why;
            m.phase = Motion::None;
            return -1;
        };
        if (m.phase == Motion::None) return 0;
        const auto now = Clock::now();
        if (m.phase == Motion::Controller) {
            if (in_motion()) {
                m.idle_since = now;
                return 2;
            }
            // 명령 직후 잠깐은 아직 움직이지 않는 것으로 보일 수 있어, 멈춘 뒤 0.3초까지는 다시 본다
            const bool waited = now - m.idle_since > 300ms;
            if (m.kind == Arrive::None ? !waited : !arrived(m)) {
                if (!waited) return 2;
                const std::lock_guard<std::mutex> lock(g_alarm_mutex);
                return fail("목표에 도착하지 못함 (닿지 않는 좌표이거나 제어기가 거부)" + (g_alarm.empty() ? "" : ": " + g_alarm));
            }
            if (m.kind == Arrive::None) {
                // 목표를 모르는 이동은 컨트롤러가 알람을 냈으면 실패로 본다
                const std::lock_guard<std::mutex> lock(g_alarm_mutex);
                if (!g_alarm.empty()) return fail("제어기가 거부: " + g_alarm);
            }
            if (!read_joints(m.want)) return fail("관절값을 읽지 못함");
            m.phase = Motion::Follow;
            m.seen = joint_count_;
            m.best = 1e9;
            m.progress = now;
        }
        rclcpp::spin_some(node_);
        double e = 1e9;
        if (joint_count_ != m.seen) {  // 지금부터 받은 값만 본다
            e = 0;
            for (int i = 0; i < 6; ++i) e = std::max(e, std::abs(actual_[i] - m.want[i]));
        }
        if (e < kFollowed) {
            m.phase = Motion::None;
            return 0;
        }
        if (e < m.best - 0.02) {
            m.best = e;
            m.progress = now;
        }
        if (now - m.progress < 1s) return 2;
        if (e < kAngleTolerance) {
            m.phase = Motion::None;
            return 0;
        }
        char why[100];
        std::snprintf(why, sizeof why, "팔이 목표까지 가지 못함 (관절 오차 %.1f deg, 무언가에 막혔을 수 있음)", e);
        return fail(joint_count_ == m.seen ? "MuJoCo 의 관절 자세를 받지 못함" : why);
    }

    bool motion_active() override { return motion_.phase != Motion::None; }

    // 지금 자세 x, y, z [mm], a, b, c [deg]. 베이스 기준. 손끝을 등록한 동안은 손끝, 아니면 플랜지
    bool pose(double* p) override {
        const std::lock_guard<std::mutex> lock(query_);
        const LPROBOT_TASK_POSE x = g_drfl.get_current_posx();
        if (!x) return false;
        std::copy(x->_fTargetPos, x->_fTargetPos + 6, p);
        return true;
    }

    bool joints(double* deg) override { return read_joints(deg); }

    bool tip_pose_at(const double* joints, double* p) override {
        const std::lock_guard<std::mutex> lock(query_);
        float q[6];
        std::copy(joints, joints + 6, q);
        const LPROBOT_POSE x = g_drfl.fkin(q, COORDINATE_SYSTEM_BASE);
        if (!x) return false;
        std::copy(x->_fPosition, x->_fPosition + 6, p);
        for (int i = 0; i < 6; ++i)
            if (!std::isfinite(p[i])) return false;
        // 손끝을 등록하지 않았으면 구한 것은 플랜지다 (tip() 과 같은 계산)
        const double out = tool_on_ ? 0 : tcp_offset_z_;
        p[0] += out * std::cos(rad(p[3])) * std::sin(rad(p[4]));
        p[1] += out * std::sin(rad(p[3])) * std::sin(rad(p[4]));
        p[2] += out * std::cos(rad(p[4]));
        return true;
    }

    bool place_objects(const std::map<std::string, std::array<double, 4>>& objects) override {
        auto req = std::make_shared<PlaceObjects::Request>();
        for (const auto& [name, p] : objects) {
            mujoco_ros2_control_msgs::msg::FreeJointState s;  // 속도는 0 (기본값)
            s.name = name;
            s.pose.header.frame_id = "world";  // 월드 원점 = 로봇 베이스
            s.pose.pose.position.x = p[0] / 1000;
            s.pose.pose.position.y = p[1] / 1000;
            s.pose.pose.position.z = p[2] / 1000;
            s.pose.pose.orientation.z = std::sin(rad(p[3]) / 2);
            s.pose.pose.orientation.w = std::cos(rad(p[3]) / 2);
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

    // 다른 스레드가 이동을 기다리는 중에 불러도 된다
    bool stop() override {
        const bool sent = g_drfl.stop(STOP_TYPE_QUICK);
        motion_.phase = Motion::None;
        std::printf("STOP drfl stop %s\n", sent ? "성공" : "실패");
        return sent;
    }

    bool jog_start(int axis, int reference, double speed) override {
        if (!ready()) return false;
        if (g_drfl.jog_h2r(JOG_AXIS(axis), MOVE_REFERENCE(reference), float(speed))) return true;
        error = "조그 명령을 보내지 못함";
        return false;
    }

    void jog_keep() override { g_drfl.hold2run(); }

    bool connected() override { return !g_disconnected && g_access == MONITORING_ACCESS_CONTROL_GRANT; }
    bool is_virtual() override { return g_system == ROBOT_SYSTEM_VIRTUAL; }

private:
    void connect(const std::string& host, int port) {
        g_drfl.set_on_monitoring_access_control([](const MONITORING_ACCESS_CONTROL a) { g_access = a; });
        g_drfl.set_on_monitoring_robot_system([](const ROBOT_SYSTEM s) { g_system = s; });
        g_drfl.set_on_disconnected([] { g_disconnected = true; });
        g_drfl.set_on_log_alarm([](LPLOG_ALARM a) {
            const std::lock_guard<std::mutex> lock(g_alarm_mutex);
            a->_szParam[0][sizeof a->_szParam[0] - 1] = 0;
            g_alarm = a->_szParam[0];
        });
        // 에뮬레이터가 막 뜨는 중일 수 있어 30초까지 다시 해 본다
        for (int i = 0; i < 60; ++i) {
            if (g_drfl.open_connection(host, port)) {
                std::printf("DRFL %s:%d 연결\n", host.c_str(), port);
                return;
            }
            g_drfl.close_connection();
            std::this_thread::sleep_for(500ms);
        }
        throw std::runtime_error("로봇 컨트롤러(" + host + ":" + std::to_string(port) + ")에 연결하지 못함");
    }

    // 제어권을 얻고 서보를 켠다
    void take_control() {
        for (int i = 0; i < 30; ++i, std::this_thread::sleep_for(500ms)) {
            if (g_access != MONITORING_ACCESS_CONTROL_GRANT) g_drfl.manage_access_control(MANAGE_ACCESS_CONTROL_FORCE_REQUEST);
            else if (g_drfl.get_robot_state() != STATE_STANDBY) g_drfl.set_robot_control(CONTROL_SERVO_ON);
            else return;
        }
        throw std::runtime_error("제어권을 얻지 못했거나 로봇이 대기 상태가 되지 않음");
    }

    // 움직이는 명령을 보내도 되는지. 서보가 꺼져 있으면 켠다
    bool ready() {
        if (!connected()) error = "로봇 컨트롤러와 연결이 끊겼거나 제어권이 없음";
        else if (!is_virtual()) error = "가상 로봇이 아님";
        else {
            for (int i = 0; i < 20; ++i, std::this_thread::sleep_for(100ms)) {
                const ROBOT_STATE state = g_drfl.get_robot_state();
                if (state == STATE_STANDBY) return true;
                if (state != STATE_MOVING) g_drfl.set_robot_control(CONTROL_SERVO_ON);
            }
            error = "로봇이 대기 상태가 아님 (state=" + std::to_string(int(g_drfl.get_robot_state())) + ")";
        }
        return false;
    }

    // DRFL 은 자기 안의 버퍼를 가리키는 포인터를 돌려주므로 한 번에 하나씩 묻고 바로 복사한다
    bool read_joints(double* deg) {
        const std::lock_guard<std::mutex> lock(query_);
        const LPROBOT_POSE p = g_drfl.get_current_posj();
        if (!p) return false;
        std::copy(p->_fPosition, p->_fPosition + 6, deg);
        return true;
    }

    // 등록된 손끝(TCP)이 있으면 지운다. 수동 모드에서만 되므로 모드를 바꾼다. 부른 쪽이 자동 모드로 되돌린다.
    // 기다리는 시간이 짧으면 지워지지 않고, 그 TCP 에 남은 상태(movesx 뒤 직선 이동이 1 mm 어긋나는 것)가 이어진다
    void clear_tip() {
        if (g_drfl.get_tcp().empty()) return;
        g_drfl.set_robot_mode(ROBOT_MODE_MANUAL);
        std::this_thread::sleep_for(300ms);
        g_drfl.set_tcp("");
        std::this_thread::sleep_for(300ms);
        g_drfl.del_tcp(kTcpName);
        std::this_thread::sleep_for(300ms);
        if (!g_drfl.get_tcp().empty()) std::printf("TCP 손끝 등록을 지우지 못함\n");
    }

    struct Motion {
        enum { None, Controller, Follow } phase = None;
        Arrive kind = Arrive::None;
        double target[6] = {}, want[6] = {}, best = 0;
        unsigned seen = 0;
        Clock::time_point idle_since, progress;
    };
    bool arrived(const Motion& m) {
        double at[6];
        if (m.kind == Arrive::Joint) {
            double off = 0;
            if (!read_joints(at)) return false;
            for (int i = 0; i < 6; ++i) off = std::max(off, std::abs(at[i] - m.target[i]));
            return off < kAngleTolerance;
        }
        return pose(at) && std::hypot(at[0] - m.target[0], at[1] - m.target[1], at[2] - m.target[2]) < kPosTolerance &&
               angle_between(&at[3], &m.target[3]) < kAngleTolerance;
    }

    bool in_motion() {
        const std::lock_guard<std::mutex> lock(query_);
        return g_drfl.check_motion() != 0;
    }

    // 관절값을 계속 읽어 낸다. 명령을 처리하는 스레드가 이동을 기다리는 동안에도 나간다
    void publish_joints() {
        sensor_msgs::msg::JointState m;
        m.name = {"joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"};
        m.position.resize(6);
        double last[6], odd[6];
        bool have = false;
        int odd_count = 0;
        for (auto next = Clock::now(); !quit_; std::this_thread::sleep_until(next)) {
            next = std::max(next + kJointPeriod, Clock::now());
            double q[6];
            if (g_disconnected || !read_joints(q)) continue;
            // 잘못 읽힌 값 하나에 MuJoCo 팔이 튀지 않게, 크게 바뀐 값은 다섯 번 이어서 같을 때만 쓴다
            const auto far = [&](const double* a) {
                double e = 0;
                for (int i = 0; i < 6; ++i) e = std::max(e, std::abs(q[i] - a[i]));
                return e > kJump;
            };
            if (have && far(last)) {
                odd_count = odd_count > 0 && !far(odd) ? odd_count + 1 : 1;
                std::copy(q, q + 6, odd);
                if (odd_count < 5) continue;
                std::printf("JOINTS 관절값이 한 번에 %g deg 넘게 바뀜\n", kJump);
            }
            odd_count = 0;
            have = true;
            std::copy(q, q + 6, last);
            m.header.stamp = node_->now();
            for (int i = 0; i < 6; ++i) m.position[i] = rad(q[i]);
            joint_pub_->publish(m);
        }
    }

    // p 로 직선 이동. 손끝을 등록한 동안은 손끝, 아니면 플랜지의 좌표
    int line(const double* p, double vel, double acc, const KeepGoing& ok) {
        float target[6], v[2] = {float(vel), kCondNone}, a[2] = {float(acc), kCondNone};
        std::copy(p, p + 6, target);
        const auto arrived = [&] {
            double at[6];
            return pose(at) && std::hypot(at[0] - p[0], at[1] - p[1], at[2] - p[2]) < kPosTolerance &&
                   angle_between(&at[3], &p[3]) < kAngleTolerance;
        };
        if (const int r = move([&] { return g_drfl.amovel(target, v, a); }, arrived, ok)) return r;
        return follow(ok);
    }

    // 바로 돌아오는 이동 명령을 보내고, 끝날 때까지 기다리는 동안 ok 를 계속 확인한다.
    // 닿지 않는 좌표나 관절 한계 밖이어도 컨트롤러는 true 를 돌려주므로 목표에 왔는지 직접 확인한다
    int move(const std::function<bool()>& send, const std::function<bool()>& arrived, const KeepGoing& ok) {
        if (!ready()) return 1;
        {
            const std::lock_guard<std::mutex> lock(g_alarm_mutex);
            g_alarm.clear();
        }
        if (!send()) {
            error = "이동 명령을 보내지 못함";
            return 1;
        }
        // 명령 직후 잠깐은 아직 움직이지 않는 것으로 보일 수 있어, 멈춘 뒤 0.3초까지는 다시 본다
        auto idle_since = Clock::now();
        while (true) {
            if (!ok()) return -1;
            if (in_motion()) {
                idle_since = Clock::now();
            } else {
                if (arrived()) return 0;
                if (Clock::now() - idle_since > 300ms) break;
            }
            std::this_thread::sleep_for(5ms);
        }
        const std::lock_guard<std::mutex> lock(g_alarm_mutex);
        error = "목표에 도착하지 못함 (닿지 않는 좌표이거나 제어기가 거부)";
        if (!g_alarm.empty()) error += ": " + g_alarm;
        return 1;
    }

    // MuJoCo 팔은 관절마다 초당 약 15도까지만 낼 수 있어 에뮬레이터보다 늦게 온다. 실제 관절이 다 올 때까지 기다린다.
    // 무언가에 막혀 더 가지 못하면 실패
    int follow(const KeepGoing& ok) {
        double want[6];
        if (!read_joints(want)) {
            error = "관절값을 읽지 못함";
            return 1;
        }
        const auto off = [&] {
            double e = 0;
            for (int i = 0; i < 6; ++i) e = std::max(e, std::abs(actual_[i] - want[i]));
            return e;
        };
        const unsigned seen = joint_count_;
        double best = 1e9;
        auto progress = Clock::now();
        while (true) {
            if (!ok()) return -1;
            spin(5ms);
            const double e = joint_count_ == seen ? 1e9 : off();  // 지금부터 받은 값만 본다
            if (e < kFollowed) return 0;
            const auto now = Clock::now();
            if (e < best - 0.02) {
                best = e;
                progress = now;
            }
            if (now - progress < 1s) continue;
            if (e < kAngleTolerance) return 0;
            char why[100];
            std::snprintf(why, sizeof why, "팔이 목표까지 가지 못함 (관절 오차 %.1f deg, 무언가에 막혔을 수 있음)", e);
            error = joint_count_ == seen ? "MuJoCo 의 관절 자세를 받지 못함" : why;
            return 1;
        }
    }

    void spin(std::chrono::milliseconds t) {
        rclcpp::spin_some(node_);
        std::this_thread::sleep_for(t);
    }

    bool wait(std::chrono::milliseconds t, const KeepGoing& ok) {
        const auto end = Clock::now() + t;
        while (Clock::now() < end) {
            if (!ok()) return false;
            spin(20ms);
        }
        return true;
    }

    rclcpp::Node::SharedPtr node_;
    double tcp_offset_z_;
    bool tool_on_ = false;  // 손끝을 TCP 로 등록해 둔 동안
    std::mutex query_;
    Motion motion_;
    rclcpp::Client<PlaceObjects>::SharedPtr place_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr grip_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr mujoco_joints_;
    std::array<double, 6> actual_{};  // MuJoCo 의 관절 [deg]
    unsigned joint_count_ = 0;
    std::thread publisher_;
    std::atomic<bool> quit_{false};
};

}  // namespace

std::unique_ptr<Backend> make_drfl_backend(rclcpp::Node::SharedPtr node, double tcp_offset_z,
                                           const std::string& mujoco_joint_topic, const std::string& host, int port) {
    return std::make_unique<DrflBackend>(std::move(node), tcp_offset_z, mujoco_joint_topic, host, port);
}
