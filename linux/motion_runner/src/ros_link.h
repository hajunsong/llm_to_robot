// 모델PC 와의 ROS2 연결. 모두 std_msgs/String 이고 내용은 JSON.
//   /motion/scene   (보냄) 물체·위치 좌표와 제한
//   /motion/request (받음) {"id", "so", "expect"} 모델PC 가 빌드한 so (base64). expect 는 틀 장면에서만: 코드를 만들 때 칸의 상태
//   /motion/reset   (받음) {"id"} 시뮬레이션의 물체를 무작위로 옮기기. 회신은 /motion/status
//   /motion/status  (보냄) {"id", "stage", "detail"}
//   /motion/stop    (받음) {"id"}
//   /motion/set_observe (받음) {"id", "joints"} 관찰 자세 바꾸기 [deg]. 로봇은 움직이지 않고 다음 이동부터 쓴다
//   /motion/observe     (보냄) {"joints", "id", "error"} 지금 쓰는 관찰 자세와 마지막 요청의 결과
//   /perception/objects (받음, 큐브 장면) {"stamp", "objects", "places"} 카메라 기준 [mm]
//   /perception/frames  (받음, 틀 장면) {"stamp", "camera": "wrist"|"fixed", "frames", "missing"} 카메라 기준 [mm]
#pragma once
#include <json/json.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>

#include <optional>
#include <set>
#include <string>

#include "config.h"
#include "frames.h"
#include "layout.h"
#include "scene.h"

struct MotionRequest {
    std::string id, so;  // so 는 base64
    std::optional<SlotStates> expect;  // 움직이기 전에 칸의 상태가 이것과 같은지 확인한다
    bool reset = false;  // true 면 so 없이 물체만 옮긴다
};

class RosLink {
public:
    // cubes 나 frames 가운데 쓰는 장면만 준다. 둘 다 없으면 설정 파일의 고정 좌표를 쓴다
    // observe_file: 바꾼 관찰 자세를 저장하고 다음에 띄울 때 읽는 파일
    RosLink(rclcpp::Node::SharedPtr node, Config& cfg, CameraScene* cubes, FrameScene* frames, std::string observe_file);
    void poll();
    std::optional<MotionRequest> take_request();
    const std::optional<CameraModel>& camera_model() const { return camera_model_; }
    bool take_stop();              // 정지 요청이 와 있었으면 true
    void set_busy(bool busy) { busy_ = busy; }  // true 인 동안 온 요청은 "busy" 로 거부한다
    void set_running(bool running) { running_ = running; }  // true 인 동안 인식 결과를 받지 않는다
    void status(const std::string& id, const std::string& stage, const std::string& detail);

private:
    using String = std_msgs::msg::String;
    void on_request(const std::string& text, bool reset);
    void on_perception(const std::string& text);
    void on_frames(const std::string& text);
    void load_observe();
    void on_set_observe(const std::string& text);
    void publish_observe(const std::string& id, const std::string& error);
    void publish_scene();
    void publish_cubes(const Scene& scene);
    void publish_frames(const Frames& scene);
    Json::Value limits() const;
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
};
