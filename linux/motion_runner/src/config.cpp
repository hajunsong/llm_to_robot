#include "config.h"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstdio>
#include <stdexcept>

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
    c.info_topic = cam["info_topic"].as<std::string>();
    const YAML::Node reset = r["reset"];
    const auto mm = [&](const char* key) { return reset[key].as<double>(); };
    c.reset = {{}, range(reset["table_x"]), range(reset["table_y"]), mm("item_height"), mm("table_z"),
               mm("table_margin"), mm("cube_gap"), mm("hole_gap")};
    for (const auto& item : reset["items"])
        c.reset.items.push_back({item.first.as<std::string>(), item.second["size"].as<double>(),
                                 item.second["origin_z"].as<double>()});
    return c;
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
    if (p[3] != 0 || p[4] != 180 || p[5] != 0) return "제한: 그리퍼는 아래로 향해야 함 (0, 180, 0)";
    if (!speed_ok(vel, l.linear_speed)) return format("제한: 직선 속도 %g 이 범위 0~%g mm/s 밖", vel, l.linear_speed);
    if (!speed_ok(acc, l.linear_speed))
        return format("제한: 직선 가속도 %g 이 범위 0~%g mm/s^2 밖", acc, l.linear_speed);
    const double side = std::hypot(p[0] - from[0], p[1] - from[1]);
    if (!(side <= 5) && !(from[2] >= l.travel_z && p[2] >= l.travel_z))
        return format("제한: 옆으로 %.0f mm 움직이려면 시작(z=%.0f)과 끝(z=%.0f)의 높이가 %g mm 이상이어야 함", side,
                      from[2], p[2], l.travel_z);
    return "";
}
