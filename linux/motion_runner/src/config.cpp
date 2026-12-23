#include "config.h"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstdio>
#include <stdexcept>

#include "scene.h"

namespace {

Range range(const YAML::Node& n) { return {n[0].as<double>(), n[1].as<double>()}; }

// NaN 이면 false 가 되도록 쓴다
bool in(const Range& r, double v) { return v >= r.min && v <= r.max; }
bool speed_ok(double v, double max) { return v > 0 && v <= max; }

template <class... Args>
std::string format(const char* f, Args... args) {
    char buf[256];
    std::snprintf(buf, sizeof buf, f, args...);
    return buf;
}

}  // namespace

Config load_config(const std::string& objects, const std::string& runner) {
    const YAML::Node y = YAML::LoadFile(objects), r = YAML::LoadFile(runner);
    Config c;
    for (const auto& [group, height, out] :
         {std::tuple{"objects", "grasp_z", &c.objects}, std::tuple{"places", "release_z", &c.places}})
        for (const auto& item : y[group])
            (*out)[item.first.as<std::string>()] = {item.second["position"][0].as<double>(),
                                                    item.second["position"][1].as<double>(),
                                                    item.second[height].as<double>()};
    c.home = y["home_joints"].as<std::array<double, 6>>();
    c.tcp_offset_z = y["tcp_offset_z"].as<double>();
    const YAML::Node l = r["limits"];
    c.limits = {range(l["x"]), range(l["y"]), range(l["z"]), l["travel_z"].as<double>(),
                l["linear_speed"].as<double>(), l["joint_speed"].as<double>()};
    const YAML::Node cam = r["perception"];
    c.observe = cam["observe_joints"].as<std::array<double, 6>>();
    c.tip_above_top = cam["tip_above_top"].as<std::map<std::string, double>>();
    c.camera_in_link5 = cam["camera_in_link5"].as<std::array<double, 3>>();
    c.joint_topic = cam["joint_topic"].as<std::string>();
    // 두산 M1013. link_5 → 플랜지 121 mm, 영상 오른쪽 = -z, 아래 = +x, 앞 = -y
    c.arm.pose = arm_pose;
    for (int i = 0; i < 6; ++i) c.arm.joint_names[i] = "joint_" + std::to_string(i + 1);
    c.arm.upper = {360, 360, 160, 360, 360, 360};
    for (int i = 0; i < 6; ++i) c.arm.lower[i] = -c.arm.upper[i];
    c.arm.tip = {0, -(121 + c.tcp_offset_z), 0};
    c.arm.camera_right = {0, 0, -1}, c.arm.camera_down = {1, 0, 0}, c.arm.camera_front = {0, -1, 0};
    c.info_topic = cam["info_topic"].as<std::string>();
    c.agree = cam["agree"].as<double>();
    const YAML::Node fixed = r["frames"]["fixed_camera"];
    c.fixed_pos = fixed["position"].as<std::array<double, 3>>();
    c.fixed_x = fixed["right"].as<std::array<double, 3>>();
    c.fixed_y = fixed["down"].as<std::array<double, 3>>();
    const YAML::Node reset = r["reset"];
    const auto mm = [&](const char* key) { return reset[key].as<double>(); };
    c.reset = {{}, range(reset["table_x"]), range(reset["table_y"]), mm("item_height"), mm("table_z"),
               mm("table_margin"), mm("cube_gap"), mm("hole_gap"), mm("limit_margin")};
    for (const auto& item : reset["items"])
        c.reset.items.push_back({item.first.as<std::string>(), item.second["size"].as<double>(),
                                 item.second["origin_z"].as<double>()});
    return c;
}

void load_frames(Config& cfg, const std::string& frames, const std::string& runner) {
    const YAML::Node y = YAML::LoadFile(frames), r = YAML::LoadFile(runner)["frames"];
    FramesConfig f;
    for (const auto& item : y["frames"])
        f.frames[item.first.as<std::string>()] = {item.second["color"].as<std::string>(),
                                                  item.second["markers"].as<std::array<int, 3>>()};
    f.slots = y["slots"].as<std::map<std::string, std::array<double, 2>>>();
    f.size = y["size"].as<std::array<double, 2>>();
    f.object_height = y["object"]["height"].as<double>();
    const double width = y["object"]["diameter"].as<double>();
    const auto drop = y["finger"]["drop"].as<std::vector<std::array<double, 2>>>();
    if (drop.size() < 2 || width < drop.front()[0] || width > drop.back()[0])
        throw std::runtime_error(format("frames.yaml: 지름 %g 은 finger.drop 의 범위 밖이라 집는 높이를 정할 수 없음", width));
    size_t i = 1;
    while (drop[i][0] < width) ++i;
    const double share = (width - drop[i - 1][0]) / (drop[i][0] - drop[i - 1][0]);
    f.tip_height = y["markers"]["top"].as<double>() + y["finger"]["clearance"].as<double>() + drop[i - 1][1] +
                   share * (drop[i][1] - drop[i - 1][1]);
    const YAML::Node cam = r["fixed_camera"], reset = r["reset"];
    f.fixed_pos = cam["position"].as<std::array<double, 3>>();
    f.fixed_x = cam["right"].as<std::array<double, 3>>();
    f.fixed_y = cam["down"].as<std::array<double, 3>>();
    f.agree = r["agree"].as<double>();
    f.reset = {range(reset["x"]), range(reset["y"]), range(reset["yaw"]), reset["gap"].as<double>(),
               cfg.reset.table_z, cfg.reset.table_z + f.object_height / 2 + 0.2,
               reset["objects"].as<std::map<std::string, std::string>>()};
    cfg.observe = r["observe_joints"].as<std::array<double, 6>>();
    cfg.limits.travel_z = r["travel_z"].as<double>();
    cfg.frames = f;
}

std::string check_movej(const Config& cfg, const double* joint, double vel, double acc) {
    for (int i = 0; i < 6; ++i)
        if (!(std::abs(joint[i] - cfg.home[i]) < 0.01)) return "제한: movej 는 홈 자세로만 갈 수 있음";
    const double max = cfg.limits.joint_speed;
    if (!speed_ok(vel, max)) return format("제한: 관절 속도 %g 이 범위 0~%g deg/s 밖", vel, max);
    if (!speed_ok(acc, max)) return format("제한: 관절 가속도 %g 이 범위 0~%g deg/s^2 밖", acc, max);
    return "";
}

std::string check_movel(const Config& cfg, const double* from, const double* p, double vel, double acc) {
    const Limits& l = cfg.limits;
    const Range* r[3] = {&l.x, &l.y, &l.z};
    for (int i = 0; i < 3; ++i)
        if (!in(*r[i], p[i])) return format("제한: %c=%g 이 범위 %g~%g mm 밖", "xyz"[i], p[i], r[i]->min, r[i]->max);
    if (!(std::abs(p[3]) <= 90) || p[4] != 180 || p[5] != 0)
        return "제한: 그리퍼는 아래로 향해야 함 (회전각 -90~90, 180, 0)";
    if (!speed_ok(vel, l.linear_speed)) return format("제한: 직선 속도 %g 이 범위 0~%g mm/s 밖", vel, l.linear_speed);
    if (!speed_ok(acc, l.linear_speed))
        return format("제한: 직선 가속도 %g 이 범위 0~%g mm/s^2 밖", acc, l.linear_speed);
    const double side = std::hypot(p[0] - from[0], p[1] - from[1]);
    if (!(side <= 5) && !(from[2] >= l.travel_z && p[2] >= l.travel_z))
        return format("제한: 옆으로 %.0f mm 움직이려면 시작(z=%.0f)과 끝(z=%.0f)의 높이가 %g mm 이상이어야 함", side,
                      from[2], p[2], l.travel_z);
    return "";
}
