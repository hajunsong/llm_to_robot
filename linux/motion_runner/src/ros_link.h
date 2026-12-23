// 모델PC 와의 ROS2 연결. 모두 std_msgs/String 이고 내용은 JSON.
//   /motion/scene   (보냄) 물체·위치 좌표와 제한
//   /motion/request (받음) {"id", "so", "expect"} 모델PC 가 빌드한 so (base64). expect 는 틀 장면에서만: 코드를 만들 때 칸의 상태
//   /motion/reset   (받음) {"id"} 시뮬레이션의 물체를 무작위로 옮기기. 회신은 /motion/status
//   /motion/status  (보냄) {"id", "stage", "detail"}
//   /motion/stop    (받음) {"id"}
// 로봇을 붙였을 때(attach_robot. DRFL 연결과 가짜 로봇)만:
//   /motion/robot      (보냄) {"virtual", "connected", "state", "robot"} 0.5초마다. robot 은 실행기를 띄울 때의 --robot 값.
//                      0.5초마다, state 가 바뀌면 바로. state: idle, busy, move, jog
//   /motion/move_joint (받음) {"id", "joints", "speed"} 관절 이동 [deg, deg/s]. 회신은 /motion/status
//   /motion/jog        (받음) {"id", "axis", "reference", "speed"} 누르는 동안 되풀이해서 온다. best_effort.
//                             speed 0 이거나 200 ms 끊기면 멈춘다. 끝나면 /motion/status 로 한 번 알린다
//   /motion/stopped    (보냄) {"id", "ok"} /motion/stop 의 회신. 쉬는 중에 온 정지도 로봇에 보낸다
//   /motion/set_observe (받음) {"id", "joints"} 관찰 자세 바꾸기 [deg]. 로봇은 움직이지 않고 다음 이동부터 쓴다
//   /motion/observe     (보냄) {"joints", "id", "error"} 지금 쓰는 관찰 자세와 마지막 요청의 결과
//   /perception/objects (받음, 큐브 장면) {"stamp", "camera": "wrist"|"fixed", "objects", "places"} 카메라 기준 [mm]
//   /perception/frames  (받음, 틀 장면) {"stamp", "camera": "wrist"|"fixed", "frames", "missing"} 카메라 기준 [mm]
#pragma once
#include <json/json.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>

#include <atomic>
#include <chrono>
#include <deque>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>

#include "backend.h"
#include "config.h"
#include "frames.h"
#include "layout.h"
#include "scene.h"

struct MotionRequest {
    std::string id, so;  // so 는 base64
    std::optional<SlotStates> expect;  // 움직이기 전에 칸의 상태가 이것과 같은지 확인한다
    bool reset = false;  // true 면 so 없이 물체만 옮긴다
};

struct MoveJointRequest {
    std::string id;
    std::array<double, 6> joints;  // [deg]
    double speed;                  // [deg/s]
};

struct JogRequest {
    std::string id;
    int axis, reference;
    double speed;  // [%], 부호가 방향
};

class RosLink {
public:
    // cubes 나 frames 가운데 쓰는 장면만 준다. 둘 다 없으면 설정 파일의 고정 좌표를 쓴다
    // observe_file: 바꾼 관찰 자세를 저장하고 다음에 띄울 때 읽는 파일
    RosLink(rclcpp::Node::SharedPtr node, Config& cfg, CameraScene* cubes, FrameScene* frames, std::string observe_file);
    ~RosLink();
    // 로봇 상태를 내고, 관절 이동·조그를 받고, 정지를 로봇에 바로 보내기 시작한다
    void attach_robot(Backend* robot);
    void detach_robot();  // 로봇을 없애기 전에 부른다
    void poll();
    std::optional<MotionRequest> take_request();
    std::optional<MoveJointRequest> take_move();
    std::optional<JogRequest> take_jog();
    bool jog_released() const { return jog_released_; }  // 누르던 것을 뗐다
    double jog_silent() const;                           // 마지막 조그 신호 뒤로 지난 시간 [s]
    void end_jog();                                      // 이 조그의 id 로 늦게 오는 신호는 무시한다
    const std::optional<CameraModel>& camera_model() const { return camera_model_; }
    bool take_stop();              // 정지 요청이 와 있었으면 true
    void set_busy(bool busy);      // true 인 동안 온 요청은 "busy" 로 거부한다
    void set_running(bool running) { running_ = running; }  // true 인 동안 인식 결과를 받지 않는다
    void status(const std::string& id, const std::string& stage, const std::string& detail);

private:
    using String = std_msgs::msg::String;
    using Clock = std::chrono::steady_clock;
    void on_request(const std::string& text, bool reset);
    void on_stop(const std::string& text);
    void on_move(const std::string& text);
    void on_jog(const std::string& text);
    bool begin(const std::string& id, const char* state);  // 쉬는 중이면 일을 시작한 것으로 적고 true
    void set_state(const char* state);
    void publish_robot();
    void on_perception(const std::string& text);
    void on_frames(const std::string& text);
    void load_observe();
    void on_set_observe(const std::string& text);
    void publish_observe(const std::string& id, const std::string& error);
    void publish_scene();
    void publish_cubes(const Scene& scene);
    void publish_frames(const Frames& scene);
    Json::Value limits();
    void send_scene(const Json::Value& scene);

    rclcpp::Node::SharedPtr node_;
    Config& cfg_;
    CameraScene* cubes_;
    FrameScene* frames_;
    SceneTracker* tracker_;  // 둘 가운데 쓰는 것
    std::string observe_file_;
    rclcpp::Publisher<String>::SharedPtr scene_, status_, observe_;
    rclcpp::Subscription<String>::SharedPtr request_, stop_, perception_, set_observe_, reset_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_;
    std::optional<CameraModel> camera_model_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
    std::optional<MotionRequest> waiting_;
    std::set<std::string> seen_;
    bool busy_ = false, running_ = false, stop_requested_ = false;

    Backend* robot_ = nullptr;
    // so 가 시작될 때의 손끝 자세(관찰 자세에서의 값)와, 그것을 구한 관절값. 관찰 자세가 바뀌면 다시 구한다
    std::optional<std::array<double, 6>> start_tip_, start_tip_for_;
    rclcpp::Publisher<String>::SharedPtr robot_state_, stopped_;
    rclcpp::Subscription<String>::SharedPtr move_, jog_;
    std::optional<MoveJointRequest> waiting_move_;
    std::optional<JogRequest> waiting_jog_;
    std::string jog_id_;                 // 지금 하는 조그
    bool jog_released_ = false;
    Clock::time_point jog_seen_;
    std::deque<std::string> jog_ended_;  // 끝났거나 거부한 조그. 같은 id 가 되풀이해서 오므로 기억해 둔다
    // /motion/robot 을 내는 스레드와 같이 쓰는 것
    std::thread reporter_;
    std::atomic<bool> quit_{false};
    std::atomic<Clock::rep> polled_{0};  // 명령 처리 루프가 마지막으로 돈 시각
    std::mutex state_mutex_;
    std::string state_ = "busy";         // 시작할 때 관찰 자세로 가는 동안은 busy
};
