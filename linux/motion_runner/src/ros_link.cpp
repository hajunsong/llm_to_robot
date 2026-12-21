#include "ros_link.h"

#include <algorithm>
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

// {"left": "blue", "right": null} 을 읽는다
bool read_slots(const Json::Value& v, Slots& out) {
    if (!v.isObject()) return false;
    for (const std::string& slot : v.getMemberNames()) {
        if (!v[slot].isNull() && !v[slot].isString()) return false;
        out[slot] = v[slot].isNull() ? std::nullopt : std::optional(v[slot].asString());
    }
    return true;
}

}  // namespace

RosLink::RosLink(rclcpp::Node::SharedPtr node, Config& cfg, CameraScene* cubes, FrameScene* frames, std::string observe_file)
    : node_(std::move(node)), cfg_(cfg), cubes_(cubes), frames_(frames),
      tracker_(frames ? static_cast<SceneTracker*>(frames) : cubes), observe_file_(std::move(observe_file)) {
    const auto qos = rclcpp::QoS(10).reliable();
    status_ = node_->create_publisher<String>("/motion/status", qos);
    scene_ = node_->create_publisher<String>("/motion/scene", rclcpp::QoS(10).reliable().transient_local());
    request_ = node_->create_subscription<String>("/motion/request", qos,
                                                  [this](const String& m) { on_request(m.data, false); });
    reset_ = node_->create_subscription<String>("/motion/reset", qos,
                                                [this](const String& m) { on_request(m.data, true); });
    stop_ = node_->create_subscription<String>("/motion/stop", qos, [this](const String& m) { on_stop(m.data); });

    observe_ = node_->create_publisher<String>("/motion/observe", rclcpp::QoS(1).reliable().transient_local());
    set_observe_ = node_->create_subscription<String>("/motion/set_observe", qos,
                                                      [this](const String& m) { on_set_observe(m.data); });
    load_observe();
    publish_observe("", "");

    if (!tracker_) {
        publish_cubes({cfg.objects, cfg.places});
        return;
    }
    publish_scene();  // 인식 결과가 오기 전에는 이름이 없다
    if (cubes_)
        perception_ = node_->create_subscription<String>("/perception/objects", qos,
                                                         [this](const String& m) { on_perception(m.data); });
    else
        perception_ = node_->create_subscription<String>("/perception/frames", qos,
                                                         [this](const String& m) { on_frames(m.data); });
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
            if (n == 6) tracker_->on_joints(rclcpp::Time(m.header.stamp).seconds(), q);
        });
}

RosLink::~RosLink() { detach_robot(); }

void RosLink::detach_robot() {
    quit_ = true;
    if (reporter_.joinable()) reporter_.join();
    move_.reset();
    jog_.reset();
    robot_ = nullptr;
}

void RosLink::attach_robot(Backend* robot) {
    robot_ = robot;
    const auto qos = rclcpp::QoS(10).reliable();
    robot_state_ = node_->create_publisher<String>("/motion/robot", qos);
    stopped_ = node_->create_publisher<String>("/motion/stopped", qos);
    move_ = node_->create_subscription<String>("/motion/move_joint", qos, [this](const String& m) { on_move(m.data); });
    jog_ = node_->create_subscription<String>("/motion/jog", rclcpp::QoS(10).best_effort(),
                                              [this](const String& m) { on_jog(m.data); });
    polled_ = Clock::now().time_since_epoch().count();
    if (tracker_) publish_scene();  // 로봇이 있어야 limits 의 start_tip 을 구할 수 있다
    reporter_ = std::thread([this] {
        for (int tick = 0; !quit_; ++tick, std::this_thread::sleep_for(std::chrono::milliseconds(50)))
            if (tick % 10 == 0) publish_robot();
    });
}

// 명령 처리 루프가 멈춰도 이 스레드는 살아 있을 수 있다. 그때는 connected 를 false 로 내 GUI 가 알게 한다
void RosLink::publish_robot() {
    const std::lock_guard<std::mutex> lock(state_mutex_);
    const auto idle = Clock::now().time_since_epoch() - Clock::duration(polled_.load());
    Json::Value v;
    v["virtual"] = robot_->is_virtual();
    v["connected"] = robot_->connected() && idle < std::chrono::seconds(2);
    v["state"] = state_;
    String m;
    m.data = to_text(v);
    robot_state_->publish(m);
}

void RosLink::set_state(const char* state) {
    {
        const std::lock_guard<std::mutex> lock(state_mutex_);
        if (state_ == state) return;
        state_ = state;
    }
    if (robot_) publish_robot();  // 다음 주기를 기다리지 않고 바로 알린다
}

void RosLink::set_busy(bool busy) {
    busy_ = busy;
    set_state(busy ? "busy" : "idle");
}

bool RosLink::begin(const std::string& id, const char* state) {
    if (busy_) {
        status(id, "busy", "다른 요청을 처리하는 중");
        return false;
    }
    busy_ = true;
    stop_requested_ = false;
    set_state(state);
    return true;
}

void RosLink::on_stop(const std::string& text) {
    // 늦게 도착했거나 id 가 다른 정지 요청이라도 멈추는 쪽이 안전하다
    if (busy_) stop_requested_ = true;
    if (!robot_) return;
    // 쉬는 중이어도 로봇에 정지를 보낸다. 기억해 두지 않으므로 다음 요청에는 영향이 없다
    Json::Value v, reply;
    reply["id"] = parse(text, v) && v["id"].isString() ? clean(v["id"].asString(), 100) : "";
    reply["ok"] = robot_->stop();
    String m;
    m.data = to_text(reply);
    stopped_->publish(m);
    std::printf("STOPPED %s\n", m.data.c_str());
}

void RosLink::on_move(const std::string& text) {
    Json::Value v;
    if (!parse(text, v) || !v["id"].isString() || v["id"].asString().empty() || v["id"].asString().size() > 100) {
        std::printf("ERROR 형식이 잘못된 관절 이동 요청을 무시함\n");
        return;
    }
    const std::string id = clean(v["id"].asString());
    if (!seen_.insert(id).second) return;
    MoveJointRequest req{id, {}, 0};
    const Json::Value& j = v["joints"];
    bool ok = j.isArray() && j.size() == 6 && v["speed"].isNumeric() && std::isfinite(v["speed"].asDouble());
    for (int i = 0; ok && i < 6; ++i) {
        ok = j[i].isNumeric() && std::isfinite(j[i].asDouble());
        if (ok) req.joints[i] = j[i].asDouble();
    }
    if (!ok) return status(id, "failed", "joints 는 숫자 6개, speed 는 숫자여야 함");
    req.speed = v["speed"].asDouble();
    if (begin(id, "move")) waiting_move_ = req;
}

void RosLink::on_jog(const std::string& text) {
    Json::Value v;
    if (!parse(text, v) || !v["id"].isString() || v["id"].asString().empty() || v["id"].asString().size() > 100 ||
        !v["speed"].isNumeric())
        return;
    const std::string id = clean(v["id"].asString());
    const double speed = v["speed"].asDouble();
    if (id == jog_id_) {  // 누르고 있는 동안 되풀이해서 온다
        if (speed == 0) jog_released_ = true;
        else jog_seen_ = Clock::now();
        return;
    }
    // 끝난 조그의 신호가 늦게 왔거나, 시작한 적 없는 조그를 뗐다
    if (speed == 0 || std::find(jog_ended_.begin(), jog_ended_.end(), id) != jog_ended_.end()) return;
    jog_ended_.push_back(id);  // 아래에서 거부하면 같은 id 에는 다시 답하지 않는다
    if (jog_ended_.size() > 100) jog_ended_.pop_front();
    if (!v["axis"].isInt() || v["axis"].asInt() < 0 || v["axis"].asInt() > 11 || !v["reference"].isInt() ||
        v["reference"].asInt() < 0 || v["reference"].asInt() > 2 || !(std::abs(speed) <= 100))
        return status(id, "failed", "axis 는 0~11, reference 는 0~2, speed 는 -100~100 이어야 함");
    if (!begin(id, "jog")) return;
    jog_ended_.pop_back();
    jog_id_ = id;
    jog_released_ = false;
    jog_seen_ = Clock::now();
    waiting_jog_ = JogRequest{id, v["axis"].asInt(), v["reference"].asInt(), speed};
}

std::optional<MoveJointRequest> RosLink::take_move() {
    auto r = std::move(waiting_move_);
    waiting_move_.reset();
    return r;
}

std::optional<JogRequest> RosLink::take_jog() {
    auto r = std::move(waiting_jog_);
    waiting_jog_.reset();
    return r;
}

double RosLink::jog_silent() const { return std::chrono::duration<double>(Clock::now() - jog_seen_).count(); }

void RosLink::end_jog() {
    jog_ended_.push_back(jog_id_);
    if (jog_ended_.size() > 100) jog_ended_.pop_front();
    jog_id_.clear();
}

void RosLink::poll() {
    polled_ = Clock::now().time_since_epoch().count();
    rclcpp::spin_some(node_);
    if (tracker_ && tracker_->take_changed()) publish_scene();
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
    // "camera" 가 없으면 손목 카메라 (예전 인식 Node)
    if (v["camera"].isString() && v["camera"].asString() == "fixed") cubes_->on_fixed(v["stamp"].asDouble(), seen);
    else cubes_->on_detection(v["stamp"].asDouble(), seen);
}

void RosLink::on_frames(const std::string& text) {
    if (running_) return;
    Json::Value v;
    if (!parse(text, v) || !v["stamp"].isNumeric() || !v["camera"].isString() || !v["frames"].isObject() ||
        !v["missing"].isObject())
        return;
    const auto point = [](const Json::Value& p, std::array<double, 3>& out) {
        if (!p.isArray() || p.size() != 3) return false;
        for (int i = 0; i < 3; ++i)
            if (!p[i].isNumeric()) return false;
            else out[i] = p[i].asDouble();
        return true;
    };
    FrameScene::Seen seen;
    FrameScene::Missing missing;
    for (const std::string& name : v["frames"].getMemberNames()) {
        const Json::Value& f = v["frames"][name];  // const 라서 없는 열쇠를 읽어도 안전하다
        SeenFrame frame;
        if (!cfg_.frames->frames.count(name) || !f.isObject() || !point(f["origin"], frame.origin) ||
            !point(f["x"], frame.x) || !read_slots(f["slots"], frame.slots) || frame.slots.size() != cfg_.frames->slots.size())
            return;
        for (const auto& [slot, color] : frame.slots) {
            if (!cfg_.frames->slots.count(slot)) return;
            if (!color) continue;
            const Json::Value& c = f["centers"][slot];
            if (!c.isArray() || c.size() != 2 || !c[0].isNumeric() || !c[1].isNumeric()) return;
            frame.centers[slot] = {c[0].asDouble(), c[1].asDouble()};
        }
        seen[name] = frame;
    }
    for (const std::string& name : v["missing"].getMemberNames())
        if (v["missing"][name].isString()) missing[name] = clean(v["missing"][name].asString(), 200);
    if (v["camera"].asString() == "wrist") frames_->on_wrist(v["stamp"].asDouble(), seen, missing);
    else frames_->on_fixed(v["stamp"].asDouble(), seen);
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
    if (tracker_) publish_scene();  // limits 의 start_joint, start_tip 이 새 관찰 자세의 값으로 나가게 한다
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

void RosLink::publish_scene() {
    if (cubes_) publish_cubes(cubes_->latest());
    else publish_frames(frames_->latest());
}

void RosLink::publish_frames(const Frames& s) {
    Json::Value scene;
    scene["kind"] = "frames";
    for (const char* key : {"frames", "missing", "objects", "places"}) scene[key] = Json::objectValue;
    for (const auto& [name, frame] : s.frames) {
        Json::Value& out = scene["frames"][name];
        out["color"] = cfg_.frames->frames.at(name).color;
        for (const auto& [slot, color] : frame.slots) out["slots"][slot] = color ? Json::Value(*color) : Json::Value();
    }
    for (const auto& [name, why] : s.missing) scene["missing"][name] = why;
    for (const auto& [name, p] : s.places(*cfg_.frames))
        for (double v : p) scene["places"][name].append(v);
    scene["limits"] = limits();
    for (double j : cfg_.home) scene["limits"]["home"].append(j);
    send_scene(scene);
}

void RosLink::publish_cubes(const Scene& s) {
    Json::Value scene(Json::objectValue);
    for (const auto& [key, group] : {std::pair{"objects", &s.objects}, std::pair{"places", &s.places}}) {
        scene[key] = Json::objectValue;
        for (const auto& [name, p] : *group)
            for (double v : p) scene[key][name].append(v);
    }
    scene["limits"] = limits();
    send_scene(scene);
}

Json::Value RosLink::limits() {
    const Limits& l = cfg_.limits;
    Json::Value out;
    out["x"] = range(l.x);
    out["y"] = range(l.y);
    out["z"] = range(l.z);
    out["travel_z"] = l.travel_z;
    out["linear_speed"] = l.linear_speed;
    out["joint_speed"] = l.joint_speed;
    // so 가 시작될 때의 자세: 실행기는 so 를 돌리기 전에 언제나 관찰 자세로 간다.
    // 모델PC 의 모의 실행이 "지금 위치에서" 로 시작하는 동작을 판단하는 데 쓴다. 손끝 자세를 구하지 못하면 둘 다 넣지 않는다
    if (tracker_ && robot_) {
        if (start_tip_for_ != cfg_.observe) {
            std::array<double, 6> p{};
            start_tip_ = robot_->tip_pose_at(cfg_.observe.data(), p.data()) ? std::optional(p) : std::nullopt;
            start_tip_for_ = cfg_.observe;
        }
        if (start_tip_) {
            for (double j : cfg_.observe) out["start_joint"].append(j);
            for (double v : *start_tip_) out["start_tip"].append(std::round(v * 1000) / 1000);
        }
    }
    return out;
}

void RosLink::send_scene(const Json::Value& scene) {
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
    if (!reset && !v["so"].isString()) return status(id, "failed", "so 가 없음");
    std::optional<SlotStates> expect;
    if (!reset && !v["expect"].isNull()) {
        if (!frames_) return status(id, "failed", "expect 는 틀 장면에서만 쓸 수 있음");
        expect.emplace();
        if (!v["expect"].isObject()) return status(id, "failed", "expect 의 형식이 잘못됨");
        for (const std::string& name : v["expect"].getMemberNames())
            if (!read_slots(v["expect"][name], (*expect)[name])) return status(id, "failed", "expect 의 형식이 잘못됨");
    }
    if (!begin(id, "busy")) return;
    waiting_ = MotionRequest{id, reset ? "" : v["so"].asString(), expect, reset};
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
