// 자식이 보낸 DRFL 호출을 규칙과 대조하고 컨트롤러에 넘긴다. 호출을 풀고 묶는 부분은 빌드할 때 두산 헤더에서
// 만든다 (tools/gen_drfl.py → drfl_dispatch.inc). 손으로 쓴 것은 규칙 읽기, 이름 붙은 검사, 이동 9개의 비동기 짝이다.
#include "drfl_pass.h"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <map>
#include <set>
#include <type_traits>

#include <DRFLEx.h>

#include "drfl_wire.h"
#include "scene.h"

using namespace DRAFramework;

namespace {

const char* const kNames[] = {
#include "drfl_names.inc"
};
constexpr int kCount = sizeof kNames / sizeof *kNames;
const std::map<std::string, double> kEnums = {
#include "drfl_enums.inc"
};
// 끝난 뒤 돌아오는 이동. tools/gen_drfl.py 의 SYNC_MOTIONS 와 같아야 한다
const std::set<std::string> kMotions = {"movej", "movel", "movejx", "movec", "movesj", "movesx", "moveb", "move_spiral", "move_periodic"};

std::string format(const char* f, ...) __attribute__((format(printf, 1, 2)));
std::string format(const char* f, ...) {
    char text[300];
    va_list a;
    va_start(a, f);
    std::vsnprintf(text, sizeof text, f, a);
    va_end(a);
    return text;
}

// 호출 하나의 인자를 이름으로 찾을 수 있게 숫자로 모은 것. 구조체와 문자열은 들어가지 않는다
struct Args {
    std::vector<std::pair<const char*, std::vector<double>>> list;
    void number(const char* name, double v) { list.push_back({name, {v}}); }
    template <typename T>
    void array(const char* name, const T* p, size_t n) { list.push_back({name, std::vector<double>(p, p + n)}); }
    const std::vector<double>* find(const std::string& name) const {
        for (const auto& a : list)
            if (name == a.first) return &a.second;
        return nullptr;
    }
    std::string text() const {
        std::string out;
        for (const auto& [name, values] : list) {
            out += std::string(" ") + name + "=";
            if (values.size() == 1) out += format("%g", values[0]);
            else {
                out += "[";
                for (size_t i = 0; i < values.size() && i < 12; ++i) out += format(i ? " %g" : "%g", values[i]);
                out += values.size() > 12 ? " ...]" : "]";
            }
        }
        return out;
    }
};

struct Rep : DrflBuf {
    void ok() { put(&kDrflOk, 1); }
};

}  // namespace

struct ArgRule {
    std::string arg;
    int index;    // -1 이면 배열의 모든 값
    enum Kind { Max, Equals, InRange } kind;  // Max: 0 보다 크고 value 이하. Equals: value 와 같음. InRange: low 이상 value 이하
    double value;
    double low;
    std::string value_name;
};
struct FunctionRule {
    std::vector<ArgRule> args;
    std::vector<std::string> before, checks;
};
struct DrflRules {
    std::set<std::string> allow;
    std::map<std::string, FunctionRule> functions;
    std::optional<Limits> limits;
    // 그리퍼가 아래를 향한다고 보는 범위: 수직에서 벗어난 각 [deg] 과 수직축 둘레의 회전각 [deg]
    double tilt_max = 0;
    Range yaw{-90, 90};
};

std::shared_ptr<const DrflRules> load_drfl_rules(const std::string& path, const std::string& scene) {
    const YAML::Node root = YAML::LoadFile(path);
    auto rules = std::make_shared<DrflRules>();
    std::map<std::string, double> named;  // limits 의 숫자 하나짜리 값
    if (const YAML::Node l = root["limits"]) {
        Limits lim{};
        const auto range = [&](const char* key) { return Range{l[key][0].as<double>(), l[key][1].as<double>()}; };
        lim.x = range("x"), lim.y = range("y"), lim.z = range("z");
        const YAML::Node tz = l["travel_z"];
        lim.travel_z = tz.IsMap() ? tz[scene == "frames" ? "frames" : "cubes"].as<double>() : tz.as<double>();
        lim.linear_speed = l["linear_speed"].as<double>();
        lim.joint_speed = l["joint_speed"].as<double>();
        rules->limits = lim;
        if (l["tilt_max"]) rules->tilt_max = l["tilt_max"].as<double>();
        if (l["yaw"]) rules->yaw = range("yaw");
        named = {{"travel_z", lim.travel_z}, {"linear_speed", lim.linear_speed}, {"joint_speed", lim.joint_speed}};
    }
    for (const auto& group : root["allow"])
        for (const auto& name : group.second["functions"]) rules->allow.insert(name.as<std::string>());
    if (rules->allow.empty()) throw std::runtime_error(path + ": allow 가 비어 있음");
    const auto value_of = [&](const YAML::Node& n, ArgRule& r) {
        r.value_name = n.as<std::string>();
        if (const auto it = named.find(r.value_name); it != named.end()) r.value = it->second;
        else if (const auto e = kEnums.find(r.value_name); e != kEnums.end()) r.value = e->second;
        else r.value = n.as<double>();  // 숫자가 아니면 예외
    };
    for (const auto& f : root["args"]) {
        FunctionRule& rule = rules->functions[f.first.as<std::string>()];
        for (const auto& item : f.second) {
            const std::string key = item.first.as<std::string>();
            if (key == "before" || key == "checks") {
                for (const auto& n : item.second) (key == "before" ? rule.before : rule.checks).push_back(n.as<std::string>());
                continue;
            }
            ArgRule r{key, -1, ArgRule::Max, 0, 0, ""};
            if (const size_t open = key.find('['); open != std::string::npos) {
                r.arg = key.substr(0, open);
                r.index = std::stoi(key.substr(open + 1));
            }
            for (const auto& cond : item.second) {
                const std::string kind = cond.first.as<std::string>();
                if (kind == "range") {  // [a, b]: a 이상 b 이하. 0 도 되는 값(해 번호 등)에 쓴다
                    if (!cond.second.IsSequence() || cond.second.size() != 2)
                        throw std::runtime_error(path + ": " + key + " 의 range 는 [a, b] 여야 함");
                    r.kind = ArgRule::InRange;
                    r.low = cond.second[0].as<double>();
                    r.value = cond.second[1].as<double>();
                    rule.args.push_back(r);
                    continue;
                }
                if (kind != "max" && kind != "equals") throw std::runtime_error(path + ": 모르는 조건 " + kind);
                r.kind = kind == "max" ? ArgRule::Max : ArgRule::Equals;
                value_of(cond.second, r);
                rule.args.push_back(r);
            }
        }
    }
    for (const std::string& m : kMotions)
        if (rules->allow.count(m) && !rules->functions.count(m)) throw std::runtime_error(path + ": 이동 함수 " + m + " 의 규칙이 없음");
    return rules;
}

struct DrflPass::Impl {
    Backend& robot;
    Config cfg;  // 제한은 규칙 파일의 값으로 바꾼 것
    std::shared_ptr<const DrflRules> rules;
    KeepGoing ok;
    std::function<int()> lift_if_low;
    Backend::DrflLink link;
    std::string why, current, last_motion;
    bool tool = false;  // 손끝을 TCP 로 등록했는지. 첫 DRFL 호출 때 등록하고 실행이 끝나면 지운다

    Impl(Backend& r, const Config& c, std::shared_ptr<const DrflRules> ru, KeepGoing k, std::function<int()> lift)
        : robot(r), cfg(c), rules(std::move(ru)), ok(std::move(k)), lift_if_low(std::move(lift)), link(r.drfl()) {
        if (rules->limits) cfg.limits = *rules->limits;
    }

    LPROBOTCONTROL handle() const { return link.handle; }
    template <typename F>
    auto locked(F&& call) {
        const std::lock_guard<std::mutex> lock(*link.mutex);
        return call();
    }

    bool deny(Rep& out, const std::string& text) {
        why = current + ": " + text;
        std::printf("DENY %s\n", why.c_str());
        out.b.assign(1, kDrflDenied);
        return false;
    }
    void failed(Rep& out) {
        // 이동이 끝나기를 묻는 중이었으면 그 이동의 이름으로 남긴다
        why = (current == "check_motion" && !last_motion.empty() ? last_motion : current) + ": " + (robot.error.empty() ? "실패" : robot.error);
        std::printf("FAIL %s\n", why.c_str());
        out.b.assign(1, kDrflFailed);
    }
    void no_value(Rep& out) {
        why = current + ": 값을 읽지 못함";
        std::printf("FAIL %s\n", why.c_str());
        out.b.assign(1, kDrflFailed);
    }

    // ---- 이름 붙은 검사. 해도 되면 빈 문자열 ----
    // 인자에서 점 n 개 (점 하나에 값 6개). 개수 인자(nPosCount)가 있으면 그만큼만
    static std::vector<std::array<double, 6>> points(const Args& args, const char* name = "fTargetPos") {
        std::vector<std::array<double, 6>> out;
        const auto* v = args.find(name);
        if (!v) return out;
        size_t n = v->size() / 6;
        if (const auto* count = args.find("nPosCount")) n = std::min(n, size_t(std::max(0.0, (*count)[0])));
        for (size_t i = 0; i < n; ++i) {
            std::array<double, 6> p;
            std::copy(v->begin() + i * 6, v->begin() + i * 6 + 6, p.begin());
            out.push_back(p);
        }
        return out;
    }
    std::string in_workspace(const std::array<double, 6>& p) const {
        const Limits& l = cfg.limits;
        const Range* r[3] = {&l.x, &l.y, &l.z};
        for (int i = 0; i < 3; ++i)
            if (!(p[i] >= r[i]->min && p[i] <= r[i]->max))
                return format("제한: %c=%g 이 범위 %g~%g mm 밖", "xyz"[i], p[i], r[i]->min, r[i]->max);
        return "";
    }
    // 그리퍼가 아래를 향하는지를 방향으로 본다 (사용자 결정 2026-12-18). 자세는 ZYZ, R = Rz(a) Ry(b) Rz(c).
    // b = 180 이면 a, c 는 차만 의미가 있어서, 읽은 자세를 그대로 넣어도 통과해야 한다
    std::string down(const std::array<double, 6>& p) const {
        const double a = p[3] * M_PI / 180, b = p[4] * M_PI / 180, c = p[5] * M_PI / 180;
        const double tilt = std::acos(std::clamp(-std::cos(b), -1.0, 1.0)) * 180 / M_PI;  // 손끝 축이 수직 아래에서 벗어난 각
        if (!(tilt <= rules->tilt_max)) return format("제한: 그리퍼는 아래로 향해야 함 (수직에서 %.1f 도 기울어짐, %g 도까지)", tilt, rules->tilt_max);
        const double r00 = std::cos(a) * std::cos(b) * std::cos(c) - std::sin(a) * std::sin(c);
        const double r10 = std::sin(a) * std::cos(b) * std::cos(c) + std::cos(a) * std::sin(c);
        const double yaw = std::atan2(-r10, -r00) * 180 / M_PI;
        if (!(yaw >= rules->yaw.min - 1e-6 && yaw <= rules->yaw.max + 1e-6))
            return format("제한: 그리퍼의 회전각 %.1f 도가 범위 %g~%g 밖", yaw, rules->yaw.min, rules->yaw.max);
        return "";
    }
    std::string check(const std::string& name, const Args& args) {
        const Limits& l = cfg.limits;
        const auto target = points(args);
        if (name == "workspace" || name == "gripper_down") {
            if (target.empty()) return "목표가 없음";
            for (const auto& p : target)
                if (const std::string w = name == "workspace" ? in_workspace(p) : down(p); !w.empty()) return w;
            return "";
        }
        if (name == "no_low_sideways") {
            double from[3];
            if (target.empty()) return "목표가 없음";
            if (!robot.tip(from)) return "현재 위치를 읽지 못함";
            const auto& p = target[0];
            const double side = std::hypot(p[0] - from[0], p[1] - from[1]);
            if (!(side <= 5) && !(from[2] >= l.travel_z && p[2] >= l.travel_z))
                return format("제한: 옆으로 %.0f mm 움직이려면 시작(z=%.0f)과 끝(z=%.0f)의 높이가 %g mm 이상이어야 함", side, from[2],
                              p[2], l.travel_z);
            return "";
        }
        if (name == "joint_path") {
            std::array<double, 6> from;
            if (target.empty()) return "목표가 없음";
            if (!robot.joints(from.data())) return "현재 관절값을 읽지 못함";
            std::vector<std::array<double, 6>> joints = target;
            if (current == "movejx") {
                // 목표가 좌표라서 컨트롤러에 관절값을 물어본다
                const auto* sol = args.find("iSolutionSpace");
                if (!link.handle || !sol) return "관절 목표를 구할 수 없음";
                float pos[6];
                std::copy(target[0].begin(), target[0].end(), pos);
                const bool found = locked([&] {
                    const LPROBOT_POSE q = _ikin(handle(), pos, static_cast<unsigned char>((*sol)[0]), COORDINATE_SYSTEM_BASE);
                    if (q) std::copy(q->_fPosition, q->_fPosition + 6, joints[0].begin());
                    return q != nullptr;
                });
                if (!found) return "목표 좌표의 관절값을 구하지 못함";
                std::printf("IKIN [%g %g %g %g %g %g]\n", joints[0][0], joints[0][1], joints[0][2], joints[0][3], joints[0][4], joints[0][5]);
            }
            std::string from_name = "지금 자세";
            for (const auto& p : joints) {
                if (const std::string w = check_joint_path(cfg, from, p, from_name); !w.empty()) return w;
                from = p, from_name = "앞 점";
            }
            return "";
        }
        if (name == "curve_in_workspace") {
            if (current == "moveb") return "";  // 점이 구조체 배열이라 start_moveb 에서 본다
            if (target.empty()) return "목표가 없음";
            if (current == "movec") {
                for (const char* angle : {"fTargetAngle1", "fTargetAngle2"})
                    if (const auto* v = args.find(angle); v && (*v)[0] != 0) return "제한: 원호의 각도는 줄 수 없음 (끝점까지만)";
                if (target.size() != 2) return "원호의 점이 2개가 아님";
            }
            return curve(target, current == "movec");
        }
        if (name == "envelope_in_workspace" || name == "periodic_speed") {
            double side = 0, up = 0;  // 지금 자리에서 옆과 위아래로 벗어나는 최대 거리 [mm]
            if (current == "move_spiral") {
                const auto *axis = args.find("eTaskAxis"), *radius = args.find("fMaximuRadius"), *length = args.find("fMaximumLength");
                if (!axis || !radius || !length) return "나선의 인자를 읽지 못함";
                const double r = std::abs((*radius)[0]), len = std::abs((*length)[0]);
                // 그리퍼가 아래를 향하므로 Z 축 나선은 수평으로 돌고 위아래로 나아간다. 다른 축은 넉넉하게 잡는다
                if ((*axis)[0] == double(TASK_AXIS_Z)) side = r, up = len;
                else side = up = std::max(r, len);
            } else {
                const auto *amp = args.find("fAmplitude"), *period = args.find("fPeriodic");
                if (!amp || !period || amp->size() < 6 || period->size() < 6) return "주기 운동의 인자를 읽지 못함";
                if (name == "periodic_speed") {
                    for (int i = 3; i < 6; ++i)
                        if ((*amp)[i] != 0) return "제한: 주기 운동의 회전 진폭은 0 이어야 함";
                    for (int i = 0; i < 3; ++i) {
                        const double a = std::abs((*amp)[i]), t = (*period)[i];
                        if (a == 0) continue;
                        if (!(t > 0) || !(2 * M_PI * a / t <= l.linear_speed))
                            return format("제한: 주기 운동의 최고 속도 %.0f 이 범위 0~%g mm/s 밖", t > 0 ? 2 * M_PI * a / t : 0.0, l.linear_speed);
                    }
                    return "";
                }
                side = std::hypot((*amp)[0], (*amp)[1]), up = std::abs((*amp)[2]);
            }
            double at[6];
            if (!robot.pose(at)) return "현재 위치를 읽지 못함";
            const double tilt = std::acos(std::clamp(-std::cos(at[4] * M_PI / 180), -1.0, 1.0)) * 180 / M_PI;
            if (!(tilt <= rules->tilt_max)) return "제한: 그리퍼가 아래를 향한 자세에서만 할 수 있음";
            for (const double dx : {-side, side})
                for (const double dy : {-side, side})
                    for (const double dz : {-up, up}) {
                        const std::array<double, 6> corner = {at[0] + dx, at[1] + dy, at[2] + dz, 0, 180, 0};
                        if (const std::string w = in_workspace(corner); !w.empty()) return w + " (움직이는 범위의 끝)";
                    }
            if (!(at[2] - up >= l.travel_z))
                return format("제한: 움직이는 동안 손끝이 z=%.0f 까지 내려감. %g mm 이상이어야 함", at[2] - up, l.travel_z);
            return "";
        }
        return "모르는 검사 " + name;
    }

    // 지금 자리에서 점들을 차례로 지나는 곡선. 원호면 점은 경유점과 끝점이고, 세 점으로 정한 원을 따라 잘게 나눈 점도 본다
    std::string curve(const std::vector<std::array<double, 6>>& through, bool arc) {
        const Limits& l = cfg.limits;
        double at[6];
        if (!robot.pose(at)) return "현재 위치를 읽지 못함";
        std::vector<std::array<double, 6>> all = {{at[0], at[1], at[2], 0, 180, 0}};
        for (const auto& p : through) {
            if (const std::string w = down(p); !w.empty()) return w;
            all.push_back(p);
        }
        if (arc) {
            using V = std::array<double, 3>;
            const auto sub = [](const V& a, const V& b) { return V{a[0] - b[0], a[1] - b[1], a[2] - b[2]}; };
            const auto dot = [](const V& a, const V& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
            const auto cross = [](const V& a, const V& b) { return V{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; };
            const V p0 = {at[0], at[1], at[2]}, p1 = {through[0][0], through[0][1], through[0][2]}, p2 = {through[1][0], through[1][1], through[1][2]};
            const V a = sub(p1, p0), b = sub(p2, p0), n = cross(a, b);
            const double nn = dot(n, n);
            if (!(nn > 1e-6 * dot(a, a) * dot(b, b)) || !(nn > 1e-9)) return "제한: 원호의 세 점이 한 직선 위에 있음";
            // 외접원의 중심
            const V ca = cross(n, a), cb = cross(b, n);
            V center;
            for (int i = 0; i < 3; ++i) center[i] = p0[i] + (dot(b, b) * ca[i] + dot(a, a) * cb[i]) / (2 * nn);
            const V u = sub(p0, center);
            const double radius = std::sqrt(dot(u, u)), nl = std::sqrt(nn);
            const V w = cross(V{n[0] / nl, n[1] / nl, n[2] / nl}, u);  // u 에서 경유점 쪽으로 도는 방향
            const auto angle = [&](const V& p) {
                const V d = sub(p, center);
                double t = std::atan2(dot(d, w), dot(d, u));
                return t < 0 ? t + 2 * M_PI : t;
            };
            const double end = angle(p2);  // n 을 a x b 로 잡았으므로 경유점은 0 과 end 사이에 있다
            all.clear();
            for (int i = 0; i <= 60; ++i) {
                const double t = end * i / 60;
                all.push_back({center[0] + std::cos(t) * u[0] + std::sin(t) * w[0], center[1] + std::cos(t) * u[1] + std::sin(t) * w[1],
                               center[2] + std::cos(t) * u[2] + std::sin(t) * w[2], 0, 180, 0});
            }
            if (!(radius < 2000)) return "제한: 원호가 너무 큼";
        }
        for (size_t i = 0; i < all.size(); ++i) {
            const char* where = i == 0 ? "시작점" : arc ? "원호 위의 점" : "지나는 점";
            if (i > 0)
                if (const std::string w = in_workspace(all[i]); !w.empty()) return w + " (" + where + ")";
            if (!(all[i][2] >= l.travel_z)) return format("제한: %s의 손끝 높이 z=%.0f 이 %g mm 보다 낮음", where, all[i][2], l.travel_z);
        }
        return "";
    }

    bool permit(const char* name, const Args& args, Rep& out) {
        current = name;
        const bool quiet = current == "check_motion";
        if (!quiet) std::printf("CALL drfl %s%s\n", name, args.text().c_str());
        if (!rules->allow.count(current)) return deny(out, "허용 목록에 없는 함수");
        if (!tool) {
            robot.error.clear();
            if (!robot.tool_begin()) return deny(out, robot.error);
            tool = true;
        }
        const bool motion = kMotions.count(current);
        if (!link.handle && !motion && !quiet) return deny(out, "로봇 컨트롤러에 DRFL 로 연결했을 때만 부를 수 있음");
        const auto it = rules->functions.find(current);
        if (it == rules->functions.end()) return motion ? deny(out, "이동 함수인데 규칙이 없음") : true;
        const FunctionRule& rule = it->second;
        for (const ArgRule& r : rule.args) {
            const auto* values = args.find(r.arg);
            if (!values) continue;  // 이 함수에 없는 인자의 규칙은 건너뛴다
            if (r.index >= int(values->size())) return deny(out, "규칙의 인자 " + r.arg + " 의 번호가 범위 밖");
            for (int i = r.index < 0 ? 0 : r.index; i < (r.index < 0 ? int(values->size()) : r.index + 1); ++i) {
                const double v = (*values)[i];
                if (r.kind == ArgRule::InRange) {
                    if (!(v >= r.low && v <= r.value))
                        return deny(out, format("제한: %s=%g 이 범위 %g~%g 밖", r.arg.c_str(), v, r.low, r.value));
                } else if (r.kind == ArgRule::Max ? !(v > 0 && v <= r.value) : v != r.value) {
                    return deny(out, r.kind == ArgRule::Max ? format("제한: %s=%g 이 범위 0~%g 밖", r.arg.c_str(), v, r.value)
                                                            : format("제한: %s=%g 은 %s 이어야 함", r.arg.c_str(), v, r.value_name.c_str()));
                }
            }
        }
        robot.error.clear();
        const bool joint_path = std::find(rule.checks.begin(), rule.checks.end(), "joint_path") != rule.checks.end();
        if (joint_path && current != "movejx") {
            // 올리기 전에 한 번 봐서, 갈 수 없는 목표면 움직이지 않는다
            for (const auto& p : points(args))
                if (const std::string w = check_joint_path(cfg, p, p, ""); !w.empty()) return deny(out, w);
        }
        for (const std::string& b : rule.before) {
            if (b != "lift_if_low") return deny(out, "모르는 준비 동작 " + b);
            if (lift_if_low() != 0) return deny(out, "올리지 못함: " + robot.error);
        }
        for (const std::string& c : rule.checks)
            if (const std::string w = check(c, args); !w.empty()) return deny(out, w);
        return true;
    }

    // ---- 이동: 비동기 짝을 보내고 바로 돌아온다. 끝났는지는 자식이 check_motion 으로 묻는다 ----
    bool begin(const std::function<bool()>& send, Backend::Arrive kind, const float* target) {
        last_motion = current;
        if (!link.handle) return true;  // 가짜 로봇: 규칙만 본 것으로 끝
        double t[6] = {};
        if (target) std::copy(target, target + 6, t);
        return robot.motion_begin(send, target ? kind : Backend::Arrive::None, t);
    }
    bool start_movej(float* p, float v, float a, float t, MOVE_MODE m, float, BLENDING_SPEED_TYPE b) {
        return begin([&] { return _amovej(handle(), p, v, a, t, m, b); }, Backend::Arrive::Joint, p);
    }
    bool start_movel(float* p, float* v, float* a, float t, MOVE_MODE m, MOVE_REFERENCE r, float, BLENDING_SPEED_TYPE b, DR_MV_APP app) {
        return begin([&] { return _amovel(handle(), p, v, a, t, m, r, b, app); }, Backend::Arrive::Pose, p);
    }
    bool start_movejx(float* p, unsigned char sol, float v, float a, float t, MOVE_MODE m, MOVE_REFERENCE r, float, BLENDING_SPEED_TYPE b) {
        return begin([&] { return _amovejx(handle(), p, sol, v, a, t, m, r, b); }, Backend::Arrive::Pose, p);
    }
    bool start_movec(float (*p)[NUM_TASK], float* v, float* a, float t, MOVE_MODE m, MOVE_REFERENCE r, float a1, float a2, float,
                     BLENDING_SPEED_TYPE b) {
        // 각도를 주면 끝점이 두 번째 점이 아니다
        return begin([&] { return _amovec(handle(), p, v, a, t, m, r, a1, a2, b); }, Backend::Arrive::Pose,
                     p && a1 == 0 && a2 == 0 ? p[1] : nullptr);
    }
    bool start_movesj(float (*p)[NUM_JOINT], unsigned char n, float v, float a, float t, MOVE_MODE m) {
        if (!p || n < 1 || n > MAX_SPLINE_POINT) {
            robot.error = "점의 개수가 범위 밖";
            return false;
        }
        return begin([&] { return _amovesj(handle(), p, n, v, a, t, m); }, Backend::Arrive::Joint, p && n > 0 ? p[n - 1] : nullptr);
    }
    bool start_movesx(float (*p)[NUM_TASK], unsigned char n, float* v, float* a, float t, MOVE_MODE m, MOVE_REFERENCE r,
                      SPLINE_VELOCITY_OPTION o) {
        if (!p || n < 1 || n > MAX_SPLINE_POINT) {
            robot.error = "점의 개수가 범위 밖";
            return false;
        }
        return begin([&] { return _amovesx(handle(), p, n, v, a, t, m, r, o); }, Backend::Arrive::Pose, p && n > 0 ? p[n - 1] : nullptr);
    }
    bool start_moveb(MOVE_POSB* p, unsigned char n, float* v, float* a, float t, MOVE_MODE m, MOVE_REFERENCE r, DR_MV_APP app) {
        // 구간마다 직선이면 점 하나, 원호면 경유점과 끝점. 구간 사이는 반경만큼 둥글게 이어지므로 점들보다 바깥으로 나가지 않는다
        std::vector<std::array<double, 6>> through;
        if (n > MAX_MOVEB_POINT) n = 0;
        for (int i = 0; p && i < n; ++i)
            for (int k = 0; k < (p[i]._iBlendType == 0 ? 1 : 2); ++k) {
                std::array<double, 6> q;
                std::copy(p[i]._fTargetPos[k], p[i]._fTargetPos[k] + 6, q.begin());
                through.push_back(q);
            }
        if (through.empty()) robot.error = "목표가 없음";
        else robot.error = curve(through, false);
        if (!robot.error.empty()) return false;
        return begin([&] { return _amoveb(handle(), p, n, v, a, t, m, r, app); }, Backend::Arrive::Pose, p[n - 1]._fTargetPos[p[n - 1]._iBlendType == 0 ? 0 : 1]);
    }
    bool start_move_spiral(TASK_AXIS axis, float rev, float radius, float length, float* v, float* a, float t, MOVE_REFERENCE r) {
        return begin([&] { return _amove_spiral(handle(), axis, rev, radius, length, v, a, t, r); }, Backend::Arrive::None, nullptr);
    }
    bool start_move_periodic(float* amp, float* period, float accel, unsigned char repeat, MOVE_REFERENCE r) {
        return begin([&] { return _amove_periodic(handle(), amp, period, accel, repeat, r); }, Backend::Arrive::None, nullptr);
    }
    // 보낸 이동이 있으면 컨트롤러가 끝나고 MuJoCo 팔이 따라오고 도착까지 확인된 뒤에 0. 실패하면 -1
    int check_motion() {
        if (robot.motion_active()) return robot.motion_poll();
        if (!link.handle) return 0;
        return locked([&] { return _check_motion(handle()); });
    }

    void dispatch(int32_t id, DrflBuf& in, Rep& out) {
        Impl& pass = *this;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
        switch (id) {
#include "drfl_dispatch.inc"
            default:
                current = "?";
                deny(out, "모르는 함수 번호");
        }
#pragma GCC diagnostic pop
    }
};

DrflPass::DrflPass(Backend& robot, const Config& cfg, std::shared_ptr<const DrflRules> rules, KeepGoing ok,
                   std::function<int()> lift_if_low)
    : impl_(std::make_unique<Impl>(robot, cfg, std::move(rules), std::move(ok), std::move(lift_if_low))) {}
DrflPass::~DrflPass() {
    if (impl_->tool) impl_->robot.tool_end();
}

void DrflPass::handle(const char* data, size_t size, std::vector<char>& reply) {
    DrflBuf in;
    in.b.assign(data, data + size);
    int32_t id = -1;
    in.get(&id, sizeof id);
    Rep out;
    impl_->dispatch(id >= 0 && id < kCount ? id : -1, in, out);
    reply = std::move(out.b);
}
const std::string& DrflPass::why() const { return impl_->why; }
bool DrflPass::moving() const { return impl_->robot.motion_active(); }
