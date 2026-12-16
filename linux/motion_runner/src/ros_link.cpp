#include "ros_link.h"

#include <json/json.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>

namespace {

std::string to_text(const Json::Value& v) {
    Json::StreamWriterBuilder w;
    w["indentation"] = "";
    w["emitUTF8"] = true;
    w["precision"] = 10;  // 549.2 가 549.20000000000005 로 나가지 않게
    return Json::writeString(w, v);
}

bool parse(const std::string& text, Json::Value& v) {
    const std::unique_ptr<Json::CharReader> r(Json::CharReaderBuilder().newCharReader());
    return r->parse(text.data(), text.data() + text.size(), &v, nullptr) && v.isObject();
}

// 길이를 줄이고, 글자 중간에서 잘렸거나 잘못된 UTF-8 은 ? 로 바꾼다
std::string clean(const std::string& s, size_t max = 2000) {
    std::string out;
    for (size_t i = 0; i < s.size() && out.size() < max;) {
        const unsigned char c = s[i];
        size_t n = c < 0x80 ? 1 : c >= 0xC2 && c < 0xE0 ? 2 : c >= 0xE0 && c < 0xF0 ? 3 : c >= 0xF0 && c < 0xF5 ? 4 : 0;
        bool ok = n > 0 && i + n <= s.size();
        for (size_t k = 1; ok && k < n; ++k) ok = (s[i + k] & 0xC0) == 0x80;
        if (ok) out.append(s, i, n);
        else out += '?';
        i += ok ? n : 1;
    }
    return out;
}

Json::Value range(const Range& r) {
    Json::Value v(Json::arrayValue);
    v.append(r.min);
    v.append(r.max);
    return v;
}

// {"joints": [6개]} 를 읽는다. 쓸 수 없으면 이유
std::string read_joints(const Config& cfg, const Json::Value& v, std::array<double, 6>& out) {
    const Json::Value& j = v["joints"];
    if (!j.isArray() || j.size() != 6) return "joints 는 숫자 6개여야 함";
    for (int i = 0; i < 6; ++i) {
        if (!j[i].isNumeric() || !std::isfinite(j[i].asDouble())) return "joints 는 숫자 6개여야 함";
        out[i] = j[i].asDouble();
    }
    return check_observe(cfg, out);
}

}  // namespace

RosLink::RosLink(rclcpp::Node::SharedPtr node, Config& cfg, CameraScene* camera, std::string observe_file)
    : node_(std::move(node)), cfg_(cfg), camera_(camera), observe_file_(std::move(observe_file)) {
    const auto qos = rclcpp::QoS(10).reliable();
    status_ = node_->create_publisher<String>("/motion/status", qos);
    scene_ = node_->create_publisher<String>("/motion/scene", rclcpp::QoS(10).reliable().transient_local());
    request_ = node_->create_subscription<String>("/motion/request", qos,
                                                  [this](const String& m) { on_request(m.data, false); });
    reset_ = node_->create_subscription<String>("/motion/reset", qos,
                                                [this](const String& m) { on_request(m.data, true); });
    stop_ = node_->create_subscription<String>("/motion/stop", qos, [this](const String&) {
        // 늦게 도착했거나 id 가 다른 정지 요청이라도 멈추는 쪽이 안전하다
        if (busy_) stop_requested_ = true;
    });

    observe_ = node_->create_publisher<String>("/motion/observe", rclcpp::QoS(1).reliable().transient_local());
    set_observe_ = node_->create_subscription<String>("/motion/set_observe", qos,
                                                      [this](const String& m) { on_set_observe(m.data); });
    load_observe();
    publish_observe("", "");

    if (!camera_) {
        publish_scene({cfg.objects, cfg.places});
        return;
    }
    publish_scene({});  // 인식 결과가 오기 전에는 이름이 없다
    perception_ = node_->create_subscription<String>("/perception/objects", qos,
                                                     [this](const String& m) { on_perception(m.data); });
    info_ = node_->create_subscription<sensor_msgs::msg::CameraInfo>(
        cfg.info_topic, rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::CameraInfo& m) {
            camera_model_ = CameraModel{m.k[0], m.k[4], m.k[2], m.k[5], int(m.width), int(m.height)};
        });
    joints_ = node_->create_subscription<sensor_msgs::msg::JointState>(
        cfg.joint_topic, rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::JointState& m) {
            std::array<double, 6> q{};
            int n = 0;
            for (size_t i = 0; i < m.name.size() && i < m.position.size(); ++i)
                if (m.name[i].size() == 7 && m.name[i].rfind("joint_", 0) == 0 && m.name[i][6] >= '1' &&
                    m.name[i][6] <= '6') {
                    q[m.name[i][6] - '1'] = m.position[i];
                    ++n;
                }
            if (n == 6) camera_->on_joints(rclcpp::Time(m.header.stamp).seconds(), q);
        });
}

void RosLink::poll() {
    rclcpp::spin_some(node_);
    if (camera_ && camera_->take_changed()) publish_scene(camera_->latest());
}

void RosLink::on_perception(const std::string& text) {
    if (running_) return;  // 동작 중에 잠깐 멈춘 순간의 결과는 쓰지 않는다
    Json::Value v;
    if (!parse(text, v) || !v["stamp"].isNumeric()) return;
    Scene seen;
    for (const auto& [key, out] : {std::pair{"objects", &seen.objects}, std::pair{"places", &seen.places}}) {
        if (!v[key].isObject()) return;
        for (const std::string& name : v[key].getMemberNames()) {
            const Json::Value& p = v[key][name];
            if (!p.isArray() || p.size() != 3 || !p[0].isNumeric() || !p[1].isNumeric() || !p[2].isNumeric()) return;
            (*out)[name] = {p[0].asDouble(), p[1].asDouble(), p[2].asDouble()};
        }
    }
    camera_->on_detection(v["stamp"].asDouble(), seen);
}

void RosLink::load_observe() {
    std::ifstream file(observe_file_);
    if (!file) return;
    std::ostringstream text;
    text << file.rdbuf();
    Json::Value v;
    std::array<double, 6> joints;
    const std::string why = parse(text.str(), v) ? read_joints(cfg_, v, joints) : "JSON 이 아님";
    if (why.empty()) cfg_.observe = joints;
    else std::printf("ERROR %s 를 쓰지 않고 기본 관찰 자세를 씀: %s\n", observe_file_.c_str(), why.c_str());
}

void RosLink::on_set_observe(const std::string& text) {
    Json::Value v;
    if (!parse(text, v)) return publish_observe("", "JSON 이 아님");
    const std::string id = v["id"].isString() ? clean(v["id"].asString(), 100) : "";
    if (busy_) return publish_observe(id, "로봇이 일하는 중");
    std::array<double, 6> joints;
    if (const std::string why = read_joints(cfg_, v, joints); !why.empty()) return publish_observe(id, why);

    Json::Value saved;
    for (double j : joints) saved["joints"].append(j);
    const std::string tmp = observe_file_ + ".tmp";
    std::ofstream file(tmp);
    file << to_text(saved) << "\n";
    file.close();
    std::error_code failed;
    if (file) std::filesystem::rename(tmp, observe_file_, failed);
    if (!file || failed) return publish_observe(id, "파일에 저장하지 못함");
    cfg_.observe = joints;
    publish_observe(id, "");
}

void RosLink::publish_observe(const std::string& id, const std::string& error) {
    Json::Value v;
    for (double j : cfg_.observe) v["joints"].append(j);
    v["id"] = id;
    v["error"] = error;
    String m;
    m.data = to_text(v);
    observe_->publish(m);
    std::printf("OBSERVE_POSE %s\n", m.data.c_str());
}

void RosLink::publish_scene(const Scene& s) {
    Json::Value scene(Json::objectValue);
    for (const auto& [key, group] : {std::pair{"objects", &s.objects}, std::pair{"places", &s.places}}) {
        scene[key] = Json::objectValue;
        for (const auto& [name, p] : *group)
            for (double v : p) scene[key][name].append(v);
    }
    const Limits& l = cfg_.limits;
    Json::Value& out = scene["limits"];
    out["x"] = range(l.x);
    out["y"] = range(l.y);
    out["z"] = range(l.z);
    out["travel_z"] = l.travel_z;
    out["linear_speed"] = l.linear_speed;
    out["joint_speed"] = l.joint_speed;
    String m;
    m.data = to_text(scene);
    scene_->publish(m);
    std::printf("SCENE %s\n", m.data.c_str());
}

void RosLink::on_request(const std::string& text, bool reset) {
    Json::Value v;
    if (!parse(text, v) || !v["id"].isString() || v["id"].asString().empty() || v["id"].asString().size() > 100) {
        std::printf("ERROR 형식이 잘못된 요청을 무시함\n");
        return;
    }
    const std::string id = clean(v["id"].asString());
    if (!seen_.insert(id).second) return;  // 같은 요청이 두 번 왔다
    const bool source = v["source"].isString(), so = v["so"].isString();
    if (!reset && source == so) return status(id, "failed", so ? "so 와 source 를 함께 보냄" : "so 나 source 가 없음");
    if (busy_) return status(id, "busy", "다른 요청을 처리하는 중");
    busy_ = true;
    stop_requested_ = false;
    if (reset) waiting_ = MotionRequest{id, MotionRequest::Reset, ""};
    else if (so) waiting_ = MotionRequest{id, MotionRequest::So, v["so"].asString()};
    else waiting_ = MotionRequest{id, MotionRequest::Source, v["source"].asString()};
}

std::optional<MotionRequest> RosLink::take_request() {
    auto r = std::move(waiting_);
    waiting_.reset();
    return r;
}

bool RosLink::take_stop() {
    const bool s = stop_requested_;
    stop_requested_ = false;
    return s;
}

void RosLink::status(const std::string& id, const std::string& stage, const std::string& detail) {
    Json::Value v;
    v["id"] = id;
    v["stage"] = stage;
    v["detail"] = clean(detail);
    String m;
    m.data = to_text(v);
    status_->publish(m);
    std::printf("STATUS %s\n", m.data.c_str());
}
