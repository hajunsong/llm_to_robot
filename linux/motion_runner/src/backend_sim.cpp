// 시뮬레이션(두산 에뮬레이터 + MuJoCo)의 로봇 서비스와 그리퍼 토픽에 연결한다.
// 대기 시간과 손끝 변환은 linux/robot/skills.py 와 같다.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <thread>

#include <dsr_msgs2/srv/get_current_posj.hpp>
#include <dsr_msgs2/srv/get_current_posx.hpp>
#include <dsr_msgs2/srv/get_robot_system.hpp>
#include <dsr_msgs2/srv/move_joint.hpp>
#include <dsr_msgs2/srv/move_line.hpp>
#include <dsr_msgs2/srv/move_stop.hpp>
#include <dsr_msgs2/srv/set_robot_mode.hpp>
#include <mujoco_ros2_control_msgs/srv/set_free_joint_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "backend_sim.h"

namespace {

using namespace std::chrono_literals;
namespace srv = dsr_msgs2::srv;

constexpr double kGripperOpen = 0.0;
constexpr double kGripperClose = 0.8;
constexpr auto kGripperWait = 4000ms;  // MuJoCo 2F-85 는 40mm 큐브까지 닫는 데 약 3.5초
constexpr auto kSettleWait = 500ms;    // 흔들림이 멎을 때까지 집기/놓기 전에 기다린다
constexpr double kCondNone = -10000;   // DR_COND_NONE: 회전 속도는 제어기가 정한다
constexpr int kQuickStop = 1;          // DR_QSTOP
constexpr double kPosTolerance = 2;    // 도착 판정 [mm]
constexpr double kAngleTolerance = 1;  // 도착 판정 [deg]
constexpr double kFollowed = 0.05;      // 실제 관절이 다 왔다고 보는 차이 [deg]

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

class SimBackend : public Backend {
    using PlaceObjects = mujoco_ros2_control_msgs::srv::SetFreeJointState;

public:
    SimBackend(rclcpp::Node::SharedPtr node, double tcp_offset_z, const std::string& joint_topic)
        : node_(std::move(node)), tcp_offset_z_(tcp_offset_z) {
        joints_ = node_->create_subscription<sensor_msgs::msg::JointState>(
            joint_topic, rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::JointState& m) {
                for (size_t i = 0; i < m.name.size() && i < m.position.size(); ++i)
                    if (m.name[i].size() == 7 && m.name[i].rfind("joint_", 0) == 0 && m.name[i][6] >= '1' && m.name[i][6] <= '6')
                        actual_[m.name[i][6] - '1'] = m.position[i] * 180 / M_PI;
                ++joint_count_;
            });
        movej_ = node_->create_client<srv::MoveJoint>("/dsr01/motion/move_joint");
        movel_ = node_->create_client<srv::MoveLine>("/dsr01/motion/move_line");
        stop_ = node_->create_client<srv::MoveStop>("/dsr01/motion/move_stop");
        posj_ = node_->create_client<srv::GetCurrentPosj>("/dsr01/aux_control/get_current_posj");
        posx_ = node_->create_client<srv::GetCurrentPosx>("/dsr01/aux_control/get_current_posx");
        place_ = node_->create_client<PlaceObjects>("/dsr01/mj/mujoco_ros2_control_node/set_free_joint_state");
        grip_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(
            "/dsr01/mj/left_knuckle_position_controller/commands", 10);

        // 실기에 붙었으면 시작하지 않는다
        const auto sys = call(node_->create_client<srv::GetRobotSystem>("/dsr01/system/get_robot_system"),
                              std::make_shared<srv::GetRobotSystem::Request>());
        if (!sys->success || sys->robot_system != 1) throw std::runtime_error("가상 로봇이 아니라서 시작하지 않음");
        auto mode = std::make_shared<srv::SetRobotMode::Request>();
        mode->robot_mode = 1;  // ROBOT_MODE_AUTONOMOUS
        if (!call(node_->create_client<srv::SetRobotMode>("/dsr01/system/set_robot_mode"), mode)->success)
            throw std::runtime_error("set_robot_mode 실패");
        if (!movej_->wait_for_service(10s) || !movel_->wait_for_service(10s) || !stop_->wait_for_service(10s))
            throw std::runtime_error("동작 서비스가 없음");
    }

    int movej(const double* j, double vel, double acc, const KeepGoing& ok) override {
        auto req = std::make_shared<srv::MoveJoint::Request>();
        std::copy(j, j + 6, req->pos.begin());
        req->vel = vel;
        req->acc = acc;
        if (const int r = move(movej_, req, ok)) return r;
        const auto now = call(posj_, std::make_shared<srv::GetCurrentPosj::Request>());
        double error = 0;
        for (int i = 0; i < 6; ++i) error = std::max(error, std::abs(now->pos[i] - j[i]));
        if (const int r = arrived(now->success && error < kAngleTolerance)) return r;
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
        if (!flange(p)) return arrived(false);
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
        if (!flange(p)) return false;
        // 플랜지 z 축 방향으로 tcp_offset_z 만큼 나간 곳
        xyz[0] = p[0] + tcp_offset_z_ * std::cos(rad(p[3])) * std::sin(rad(p[4]));
        xyz[1] = p[1] + tcp_offset_z_ * std::sin(rad(p[3])) * std::sin(rad(p[4]));
        xyz[2] = p[2] + tcp_offset_z_ * std::cos(rad(p[4]));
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
        for (int i = 0; i < 2; ++i)
            if (const auto res = call(place_, req); res->success) return true;
            else error = res->message.empty() ? "물체를 옮기는 서비스가 응답하지 않음" : res->message;
        return false;
    }

    bool stop() override {
        auto req = std::make_shared<srv::MoveStop::Request>();
        req->stop_mode = kQuickStop;
        auto future = stop_->async_send_request(req);
        const bool answered = rclcpp::spin_until_future_complete(node_, future, 3s) == rclcpp::FutureReturnCode::SUCCESS;
        const bool sent = answered && future.get()->success;  // get() 은 한 번만 부를 수 있다
        std::printf("STOP move_stop %s\n", answered ? (sent ? "성공" : "실패") : "응답 없음");
        // 보내 둔 이동 명령이 끝날 때까지 기다려야 다음 so 와 섞이지 않는다
        for (int i = 0; moving_ && i < 100; ++i) spin(50ms);
        if (moving_) std::printf("STOP 이동 명령이 아직 끝나지 않음\n");
        return sent;
    }

private:
    // 플랜지를 p 로 직선 이동
    int line(const double* p, double vel, double acc, const KeepGoing& ok) {
        auto req = std::make_shared<srv::MoveLine::Request>();
        std::copy(p, p + 6, req->pos.begin());
        req->vel = {vel, kCondNone};
        req->acc = {acc, kCondNone};
        if (const int r = move(movel_, req, ok)) return r;
        double at[6];
        if (const int r = arrived(flange(at) && std::hypot(at[0] - p[0], at[1] - p[1], at[2] - p[2]) < kPosTolerance &&
                                  angle_between(&at[3], &p[3]) < kAngleTolerance))
            return r;
        return follow(ok);
    }

    // MuJoCo 팔은 관절마다 초당 약 15도까지만 낼 수 있어 에뮬레이터보다 늦게 온다. 실제 관절이 다 올 때까지 기다린다.
    // 무언가에 막혀 더 가지 못하면 실패
    int follow(const KeepGoing& ok) {
        const auto want = call(posj_, std::make_shared<srv::GetCurrentPosj::Request>());
        if (!want->success) return arrived(false);
        const auto off = [&] {
            double e = 0;
            for (int i = 0; i < 6; ++i) e = std::max(e, std::abs(actual_[i] - want->pos[i]));
            return e;
        };
        const unsigned seen = joint_count_;
        double best = 1e9;
        auto progress = std::chrono::steady_clock::now();
        while (true) {
            if (!ok()) return -1;
            spin(5ms);
            const double e = joint_count_ == seen ? 1e9 : off();  // 지금부터 받은 값만 본다
            if (e < kFollowed) return 0;
            const auto now = std::chrono::steady_clock::now();
            if (e < best - 0.02) {
                best = e;
                progress = now;
            }
            if (now - progress < 1s) continue;
            if (e < kAngleTolerance) return 0;
            char why[100];
            std::snprintf(why, sizeof why, "팔이 목표까지 가지 못함 (관절 오차 %.1f deg, 무언가에 막혔을 수 있음)", e);
            error = joint_count_ == seen ? "관절 자세를 받지 못함" : why;
            return 1;
        }
    }

    // 지금 플랜지 위치 x, y, z [mm], a, b, c [deg]
    bool flange(double* p) {
        const auto now = call(posx_, std::make_shared<srv::GetCurrentPosx::Request>());  // ref 0: DR_BASE
        if (!now->success || now->task_pos_info.empty() || now->task_pos_info[0].data.size() < 6) return false;
        std::copy_n(now->task_pos_info[0].data.begin(), 6, p);
        return true;
    }

    void spin(std::chrono::milliseconds t) {
        rclcpp::spin_some(node_);
        std::this_thread::sleep_for(t);
    }

    bool wait(std::chrono::milliseconds t, const KeepGoing& ok) {
        const auto end = std::chrono::steady_clock::now() + t;
        while (std::chrono::steady_clock::now() < end) {
            if (!ok()) return false;
            spin(20ms);
        }
        return true;
    }

    template <class S>
    typename S::Response::SharedPtr call(const std::shared_ptr<rclcpp::Client<S>>& client,
                                         const std::shared_ptr<typename S::Request>& req) {
        if (client->wait_for_service(10s)) {
            auto future = client->async_send_request(req);
            if (rclcpp::spin_until_future_complete(node_, future, 5s) == rclcpp::FutureReturnCode::SUCCESS)
                return future.get();
        }
        std::printf("ERROR %s 응답 없음\n", client->get_service_name());
        return std::make_shared<typename S::Response>();  // success = false
    }

    // 닿지 않는 좌표나 관절 한계를 넘는 명령은 제어기가 움직이지 않으면서도 success=true 를 돌려준다.
    // 그래서 목표에 왔는지 직접 확인한다
    int arrived(bool ok) {
        if (!ok) error = "목표에 도착하지 못함 (닿지 않는 좌표이거나 제어기가 거부)";
        return ok ? 0 : 1;
    }

    // 이동이 끝나면 돌아오는 서비스를 부르고, 기다리는 동안 계속 확인한다
    template <class S>
    int move(const std::shared_ptr<rclcpp::Client<S>>& client, const typename S::Request::SharedPtr& req,
             const KeepGoing& ok) {
        moving_ = true;
        client->async_send_request(req, [this](typename rclcpp::Client<S>::SharedFuture f) {
            result_ = f.get()->success ? 0 : 1;
            moving_ = false;
        });
        while (moving_) {
            if (!ok()) return -1;
            spin(5ms);
        }
        return result_;
    }

    rclcpp::Node::SharedPtr node_;
    double tcp_offset_z_;
    rclcpp::Client<srv::MoveJoint>::SharedPtr movej_;
    rclcpp::Client<srv::MoveLine>::SharedPtr movel_;
    rclcpp::Client<srv::MoveStop>::SharedPtr stop_;
    rclcpp::Client<srv::GetCurrentPosj>::SharedPtr posj_;
    rclcpp::Client<srv::GetCurrentPosx>::SharedPtr posx_;
    rclcpp::Client<PlaceObjects>::SharedPtr place_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr grip_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
    std::array<double, 6> actual_{};  // 실제 관절 [deg]
    unsigned joint_count_ = 0;
    bool moving_ = false;
    int result_ = 0;
};

}  // namespace

std::unique_ptr<Backend> make_sim_backend(rclcpp::Node::SharedPtr node, double tcp_offset_z, const std::string& joint_topic) {
    return std::make_unique<SimBackend>(std::move(node), tcp_offset_z, joint_topic);
}
