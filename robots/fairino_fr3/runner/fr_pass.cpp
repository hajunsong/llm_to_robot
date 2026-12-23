// 자식이 보낸 FRRobot 호출을 풀어, 규칙과 대조하고, 진짜 SDK 함수를 부른다. 푸는 코드는 gen_fairino.py 가 만든다.
//
// 이동: 생성 코드는 끝날 때까지 기다리는 꼴(blendT, blendR = -1)로 부른다. 그대로 넘기면 SDK 안에서 기다려
// 실행기가 정지 요청을 받지 못하므로, 바로 돌아오는 꼴(0)로 바꿔 보내고 끝을 실행기가 기다린다.
// 그동안 자식에게는 "움직이는 중" 이라고 답하고, 자식이 다시 물을 때마다 한 걸음씩 확인한다.
#include "fr_pass.h"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <functional>
#include <map>
#include <regex>
#include <typeinfo>

#include <robot.h>  // FAIRINO SDK
#include <yaml-cpp/yaml.h>

#include "fr_wire.h"

namespace {

constexpr double kHeightSlack = 2;  // 높이를 견줄 때 봐주는 차이 [mm]
constexpr int kPathSamples = 12;    // 관절 이동의 길을 보는 점의 개수

const char* const kNames[] = {
#include "fr_names.inc"
};
constexpr int kCount = sizeof kNames / sizeof kNames[0];

std::string format(const char* f, ...) {
    char buf[400];
    va_list ap;
    va_start(ap, f);
    std::vsnprintf(buf, sizeof buf, f, ap);
    va_end(ap);
    return buf;
}

// 호출 하나의 인자. 푸는 코드가 이름을 붙여 넣는다. 값은 푸는 코드의 변수를 가리키므로 여기서 고치면 호출에 반영된다
struct FrArgs {
    struct Num {
        std::string name;
        std::function<double()> get;
        std::function<void(double)> set;
    };
    struct Obj {
        std::string name;
        void* p;
        const std::type_info* type;
    };
    std::vector<Num> nums;
    std::vector<Obj> objs;
    std::map<std::string, std::vector<double>> arrs;

    template <class T> void num(const char* name, T* p) {
        nums.push_back({name, [p] { return double(*p); }, [p](double v) { *p = T(v); }});
    }
    template <class T> void obj(const char* name, T* p) { objs.push_back({name, p, &typeid(T)}); }
    template <class T> void arr(const char* name, const T* p, size_t n) { arrs[name].assign(p, p + n); }

    Num* find(const std::string& name) {
        for (Num& n : nums)
            if (n.name == name) return &n;
        return nullptr;
    }
    template <class T> T* get(const std::string& name) {
        for (Obj& o : objs)
            if (o.name == name && *o.type == typeid(T)) return static_cast<T*>(o.p);
        return nullptr;
    }
    std::string text() const {
        std::string s;
        for (const Num& n : nums) s += " " + n.name + "=" + format("%g", n.get());
        for (const Obj& o : objs) {
            if (*o.type == typeid(JointPos)) {
                const double* j = static_cast<JointPos*>(o.p)->jPos;
                s += " " + o.name + format("=[%g %g %g %g %g %g]", j[0], j[1], j[2], j[3], j[4], j[5]);
            } else if (*o.type == typeid(DescPose)) {
                const DescPose& p = *static_cast<DescPose*>(o.p);
                s += " " + o.name + format("=[%g %g %g %g %g %g]", p.tran.x, p.tran.y, p.tran.z, p.rpy.rx, p.rpy.ry, p.rpy.rz);
            }
        }
        return s;
    }
};

// 답. 첫 바이트가 상태
struct Rep : DrflBuf {
    Rep() { b.assign(1, kFrOk); }
    void status(char s) { b.assign(1, s); }
};

// robots/<묶음>/rules.yaml. 꼴은 그 파일의 머리말에 있다
struct FrRules {
    std::map<std::string, double> limits;  // linear_speed, joint_speed, tilt_max
    double yaw[2] = {-180, 180};
    std::map<std::string, std::string> allow;  // 열쇠 → 묶음 (motion, read, math)
    struct Deny {
        std::string reason;
        std::vector<std::string> functions;
        std::vector<std::regex> match;
    };
    std::vector<Deny> deny;  // 파일에 적힌 순서
    struct Arg {
        std::string name, max_speed;
        bool has_equals = false;
        double equals = 0;
    };
    struct Fn {
        std::vector<Arg> args;
        std::vector<std::string> checks, before;
    };
    std::map<std::string, Fn> args;

    // 금지한 까닭. 위에서부터 처음 맞는 묶음
    std::string reason(const std::string& key) const {
        const std::string name = key.substr(0, key.find('/'));
        for (const Deny& d : deny) {
            if (std::find(d.functions.begin(), d.functions.end(), key) != d.functions.end()) return d.reason;
            for (const std::regex& m : d.match)
                if (std::regex_search(name, m)) return d.reason;
        }
        return "allow 에 없음";
    }
};

const char* const kChecks[] = {"joint_path", "workspace", "gripper_down", "no_low_sideways"};
const char* const kBefore[] = {"lift_if_low"};

// 모르는 낱말이 있으면 예외: 뜻을 모르는 규칙을 건너뛰고 통과시키지 않는다
FrRules load_rules(const std::string& path, const FrInfo& info) {
    const YAML::Node y = YAML::LoadFile(path);
    const auto bad = [&](const std::string& what) { return std::runtime_error(path + ": " + what); };
    FrRules r;
    for (const auto& l : y["limits"]) {
        if (l.first.as<std::string>() == "yaw") r.yaw[0] = l.second[0].as<double>(), r.yaw[1] = l.second[1].as<double>();
        else r.limits[l.first.as<std::string>()] = l.second.as<double>();
    }
    for (const auto& g : y["allow"])
        for (const auto& f : g.second["functions"]) r.allow[f.as<std::string>()] = g.first.as<std::string>();
    for (const auto& g : y["deny"]) {
        FrRules::Deny d;
        d.reason = g.second["reason"].as<std::string>();
        for (const auto& f : g.second["functions"]) d.functions.push_back(f.as<std::string>());
        for (const auto& m : g.second["match"]) d.match.emplace_back(m.as<std::string>());
        r.deny.push_back(std::move(d));
    }
    const auto known = [](const std::string& w, const auto& list) {
        return std::any_of(std::begin(list), std::end(list), [&](const char* k) { return w == k; });
    };
    for (const auto& f : y["args"]) {
        const std::string key = f.first.as<std::string>();
        FrRules::Fn fn;
        for (const auto& a : f.second) {
            const std::string name = a.first.as<std::string>();
            if (name == "checks" || name == "before") {
                for (const auto& c : a.second) {
                    const std::string w = c.as<std::string>();
                    if (!(name == "checks" ? known(w, kChecks) : known(w, kBefore))) throw bad(key + " 의 " + name + " 에 모르는 이름 " + w);
                    (name == "checks" ? fn.checks : fn.before).push_back(w);
                }
                continue;
            }
            FrRules::Arg arg;
            arg.name = name;
            for (const auto& w : a.second) {
                const std::string word = w.first.as<std::string>(), value = w.second.as<std::string>();
                if (word == "equals") {
                    arg.has_equals = true;
                    arg.equals = value == "tool" ? info.tool : value == "user" ? info.user : w.second.as<double>();
                } else if (word == "max_speed") {
                    if ((value != "joint_speed" && value != "linear_speed") || !r.limits.count(value)) throw bad(key + " 의 max_speed 에 모르는 이름 " + value);
                    arg.max_speed = value;
                } else {
                    throw bad(key + " 의 " + name + " 에 모르는 낱말 " + word);
                }
            }
            fn.args.push_back(std::move(arg));
        }
        r.args[key] = std::move(fn);
    }
    for (const char* need : {"linear_speed", "joint_speed", "tilt_max"})
        if (!r.limits.count(need)) throw bad(std::string("limits 에 ") + need + " 가 없음");
    return r;
}

// 실행기가 끝을 기다릴 줄 아는 이동. 이름으로 찾는다 (인자 개수가 달라도 목표와 blend 인자의 이름은 같다)
struct MoveKind {
    const char* name;
    bool joint;         // 목표가 관절값(joint_pos)인가 손끝 자세(desc_pos)인가
    const char* blend;  // 끝날 때까지 기다림(-1)과 바로 돌아옴(0)을 가르는 인자
};
const MoveKind kMoves[] = {{"MoveJ", true, "blendT"}, {"MoveL", false, "blendR"}, {"MoveCart", false, "blendT"}};
const MoveKind* move_kind(const std::string& key) {
    for (const MoveKind& m : kMoves)
        if (key.substr(0, key.find('/')) == m.name) return &m;
    return nullptr;
}

double rad(double deg) { return deg * M_PI / 180; }

}  // namespace

struct FairinoPass::Impl {
    Backend& robot;
    const Config& cfg;
    FrInfo info;
    FrRules rules;
    KeepGoing ok;
    FRRobot* sdk_object;
    std::mutex* call;
    std::string why;
    std::string current;
    bool failed_now = false;     // 이번 호출이 실패해 실행을 끝내야 한다
    bool started = false;        // 이번 호출이 이동을 보냈다
    std::vector<char> pending;   // 이동이 끝나면 자식에게 줄 답

    Impl(Backend& r, const Config& c, const FrInfo& i, KeepGoing k)
        : robot(r), cfg(c), info(i), rules(load_rules(i.rules, i)), ok(std::move(k)), sdk_object(static_cast<FRRobot*>(r.sdk().object)), call(r.sdk().mutex) {}

    bool deny(Rep& out, const std::string& reason) {
        why = reason;
        std::printf("FAIL %s\n", why.c_str());
        out.status(kFrDenied);
        return false;
    }

    // 인자 규칙(equals, max_speed). 통과하면 빈 문자열
    std::string check_args(const std::string& key, const FrRules::Fn& fn, FrArgs& args) {
        for (const FrRules::Arg& a : fn.args) {
            FrArgs::Num* n = args.find(a.name);
            if (!n) return "규칙 파일의 인자 이름 " + a.name + " 이 " + key + " 에 없음";
            const double v = n->get();
            if (a.has_equals && v != a.equals) return format("제한: %s 는 %g 만 됨 (받은 값 %g)", a.name.c_str(), a.equals, v);
            if (!a.max_speed.empty()) {
                // 규칙은 deg/s, mm/s 로 적고 SDK 의 인자는 % 다
                const double limit = rules.limits.at(a.max_speed);
                const bool joint = a.max_speed == "joint_speed";
                const double max_percent = limit / (joint ? info.joint_full() : info.linear_full()) * 100;
                if (!(v > 0 && v <= max_percent + 1e-6))
                    return format("제한: %s %g %% 가 범위 0~%.1f %% (%g %s) 밖", a.name.c_str(), v, max_percent, limit, joint ? "deg/s" : "mm/s");
            }
        }
        return "";
    }

    std::string check_workspace(const DescPose& p) {
        if (!info.has_limits) return "";  // 장면의 값이 아직 없다
        const double v[3] = {p.tran.x, p.tran.y, p.tran.z};
        const double* range[3] = {info.x, info.y, info.z};
        for (int i = 0; i < 3; ++i)
            if (!(v[i] >= range[i][0] && v[i] <= range[i][1]))
                return format("제한: 손끝 목표 %c=%g 가 범위 %g~%g mm 밖", "xyz"[i], v[i], range[i][0], range[i][1]);
        return "";
    }

    // R = Rz(rz)·Ry(ry)·Rx(rx). 손끝 축은 R 의 셋째 열, 수직축 둘레의 회전각은 첫째 열의 방향
    std::string check_gripper_down(const DescPose& p) {
        const double rx = rad(p.rpy.rx), ry = rad(p.rpy.ry), rz = rad(p.rpy.rz);
        const double down = -std::cos(ry) * std::cos(rx);  // 셋째 열과 (0, 0, -1) 의 내적
        const double tilt = std::acos(std::clamp(down, -1.0, 1.0)) * 180 / M_PI;
        if (!(tilt <= rules.limits.at("tilt_max")))
            return format("제한: 그리퍼가 아래를 향하지 않음 (수직에서 %.1f deg, 허용 %g)", tilt, rules.limits.at("tilt_max"));
        const double yaw = std::atan2(std::sin(rz) * std::cos(ry), std::cos(rz) * std::cos(ry)) * 180 / M_PI;
        if (!(yaw >= rules.yaw[0] - 1e-6 && yaw <= rules.yaw[1] + 1e-6))
            return format("제한: 수직축 회전 %.1f deg 가 범위 %g~%g 밖", yaw, rules.yaw[0], rules.yaw[1]);
        return "";
    }

    std::string check_no_low_sideways(const DescPose& p) {
        if (!info.has_limits) return "";
        double now[6];
        if (!robot.pose(now)) return "현재 자세를 읽지 못함";
        if (std::hypot(p.tran.x - now[0], p.tran.y - now[1]) <= 5) return "";
        if (now[2] < info.travel_z - kHeightSlack || p.tran.z < info.travel_z - kHeightSlack)
            return format("제한: 옆으로 움직이려면 손끝 높이가 %g mm 이상이어야 함 (지금 %.0f, 목표 %.0f)", info.travel_z, now[2], p.tran.z);
        return "";
    }

    // 목표 관절값이 한계 안이고, 가는 동안 손끝이 travel_z 아래로 내려가지 않는다.
    // 아직 손끝만 본다: 카메라·손목·팔꿈치는 robot.yaml 의 chain 으로 계산하는 것을 만든 뒤에 더한다
    std::string check_joint_path(const JointPos& target) {
        for (int i = 0; i < 6; ++i)
            if (!(target.jPos[i] >= info.lower[i] && target.jPos[i] <= info.upper[i]))
                return format("제한: %d번 관절 목표 %g 가 범위 %g~%g deg 밖", i + 1, target.jPos[i], info.lower[i], info.upper[i]);
        if (!info.has_limits) return "";
        double now[6];
        if (!robot.joints(now)) return "현재 관절값을 읽지 못함";
        const std::lock_guard<std::mutex> lock(*call);
        for (int k = 0; k <= kPathSamples; ++k) {
            JointPos q;
            for (int i = 0; i < 6; ++i) q.jPos[i] = now[i] + (target.jPos[i] - now[i]) * k / kPathSamples;
            DescPose tip;
            if (sdk_object->GetForwardKin(&q, &tip) != 0) return "가는 길의 손끝 자리를 계산하지 못함";
            if (tip.tran.z < info.travel_z - kHeightSlack)
                return format("제한: 관절 이동 도중 손끝이 %.0f mm 로 내려감 (최저 %g mm)", tip.tran.z, info.travel_z);
        }
        return "";
    }

    // 규칙과 대조한다. 거부하면 false
    bool permit(const char* key, FrArgs& args, Rep& out) {
        current = key;
        failed_now = started = false;
        std::printf("CALL fr %s%s\n", key, args.text().c_str());
        if (!sdk_object || !call) return deny(out, "FAIRINO 연결이 아님");
        const auto allowed = rules.allow.find(key);
        if (allowed == rules.allow.end()) return deny(out, std::string("금지된 함수 ") + key + ": " + rules.reason(key));
        const bool motion = allowed->second == "motion";
        const MoveKind* kind = move_kind(key);
        if (motion && !kind) return deny(out, std::string(key) + " 는 실행기가 끝을 기다릴 줄 모르는 이동");
        if (motion && robot.motion_active()) return deny(out, "앞의 이동이 끝나지 않았음");
        const auto fn = rules.args.find(key);
        if (motion && fn == rules.args.end()) return deny(out, std::string(key) + " 의 인자 규칙이 없음");
        if (fn == rules.args.end()) return true;
        if (const std::string w = check_args(key, fn->second, args); !w.empty()) return deny(out, w);
        if (fn->second.checks.empty() && fn->second.before.empty()) return true;

        // 목표. 손끝 자세를 받는 관절 이동(MoveCart)은 제어기가 고를 관절값을 먼저 구한다
        const JointPos* joint = args.get<JointPos>("joint_pos");
        const DescPose* pose = args.get<DescPose>("desc_pos");
        if (kind && (kind->joint ? !joint : !pose)) return deny(out, "이동 목표가 없음");
        const auto has = [&](const char* name) {
            return std::find(fn->second.checks.begin(), fn->second.checks.end(), name) != fn->second.checks.end();
        };
        if (has("workspace") || has("gripper_down") || has("no_low_sideways"))
            if (!pose) return deny(out, std::string(key) + " 에 손끝 목표(desc_pos)가 없어 검사할 수 없음");
        if (has("workspace"))
            if (const std::string w = check_workspace(*pose); !w.empty()) return deny(out, w);
        if (has("gripper_down"))
            if (const std::string w = check_gripper_down(*pose); !w.empty()) return deny(out, w);
        // 준비 동작은 값 검사를 통과한 뒤에 한다 (거부할 호출 때문에 팔이 움직이지 않게)
        for (const std::string& b : fn->second.before) {
            if (b != "lift_if_low" || !info.has_limits) continue;
            double tip[3];
            if (!robot.tip(tip)) return deny(out, "현재 위치를 읽지 못함");
            if (tip[2] >= info.travel_z - kHeightSlack) continue;
            std::printf("LIFT %.0f -> %.0f mm\n", tip[2], info.travel_z);
            robot.error.clear();
            if (robot.lift(info.travel_z - tip[2], ok) != 0) return deny(out, "먼저 올리기 실패: " + robot.error);
        }
        if (has("no_low_sideways"))
            if (const std::string w = check_no_low_sideways(*pose); !w.empty()) return deny(out, w);
        if (has("joint_path")) {
            JointPos target;
            if (joint) {
                target = *joint;
            } else {
                DescPose p = *pose;
                errno_t r;
                {
                    const std::lock_guard<std::mutex> lock(*call);
                    r = sdk_object->GetInverseKin(0, &p, -1, &target);
                }
                if (r != 0) return deny(out, format("제한: 손끝 목표에 닿는 관절값이 없음 (%d)", int(r)));
            }
            if (const std::string w = check_joint_path(target); !w.empty()) return deny(out, w);
        }
        return true;
    }

    // 진짜 함수를 부른다. fn 은 푸는 코드가 만든 호출이다
    errno_t invoke(const char* key, FrArgs& args, const std::function<errno_t()>& fn) {
        errno_t r = 0;
        if (rules.allow.at(key) == "motion") {
            const MoveKind& kind = *move_kind(key);
            args.find(kind.blend)->set(0);  // 바로 돌아오는 꼴로
            double target[6] = {};
            if (kind.joint) {
                std::copy(args.get<JointPos>("joint_pos")->jPos, args.get<JointPos>("joint_pos")->jPos + 6, target);
            } else {
                const DescPose& p = *args.get<DescPose>("desc_pos");
                target[0] = p.tran.x, target[1] = p.tran.y, target[2] = p.tran.z;
            }
            robot.error.clear();
            started = robot.motion_begin(
                [&] {
                    const std::lock_guard<std::mutex> lock(*call);
                    r = fn();
                    // 거부한 뒤에는 풀기 전까지 다음 명령도 받지 않는다 (14 를 돌려준다)
                    if (r != 0) sdk_object->ResetAllError();
                    return r == 0;
                },
                kind.joint ? Backend::Arrive::Joint : Backend::Arrive::Pose, target);
            if (!started) {
                failed_now = true;
                why = r != 0 ? format("%s 를 제어기가 거부 (%d)", key, int(r)) : robot.error;
            }
            return r;
        }
        {
            const std::lock_guard<std::mutex> lock(*call);
            r = fn();
        }
        // 읽기 함수의 양수(제어기의 오류 번호)는 생성 코드에 그대로 돌려준다. 음수는 통신 오류라 끝낸다
        if (r < 0) {
            failed_now = true;
            why = format("%s 통신 오류 (%d)", key, int(r));
        }
        return r;
    }

    bool stopped(Rep& out) {
        if (!failed_now) return false;
        std::printf("FAIL %s\n", why.c_str());
        out.status(kFrFailed);
        return true;
    }

    void dispatch(int32_t id, DrflBuf& in, Rep& out) {
        Impl& pass = *this;
        FRRobot& sdk = *sdk_object;
        switch (id) {
#include "fr_dispatch.inc"
            default:
                deny(out, "모르는 함수 번호");
        }
    }

    // 보낸 이동이 끝났는지 한 걸음 본다
    void poll(Rep& out) {
        if (pending.empty()) return out.status(kFrFailed);
        const int p = robot.motion_poll();
        if (p == 2) return out.status(kFrMoving);
        if (p == 0) {
            out.b = std::move(pending);
        } else {
            why = robot.error;
            std::printf("FAIL %s\n", why.c_str());
            out.status(kFrFailed);
        }
        pending.clear();
    }
};

void check_fr_rules(const FrInfo& info) {
    const FrRules r = load_rules(info.rules, info);
    std::printf("FR_RULES %s: 허용 %zu개, 금지 묶음 %zu개, 장면 limits %s\n", info.rules.c_str(), r.allow.size(), r.deny.size(),
                info.has_limits ? "있음" : "없음 (workspace, travel_z 검사는 건너뜀)");
}

FairinoPass::FairinoPass(Backend& robot, const Config& cfg, const FrInfo& info, KeepGoing ok)
    : impl_(std::make_unique<Impl>(robot, cfg, info, std::move(ok))) {}
FairinoPass::~FairinoPass() = default;

void FairinoPass::handle(const char* data, size_t size, std::vector<char>& reply) {
    DrflBuf in;
    in.b.assign(data, data + size);
    int32_t id = -2;
    in.get(&id, sizeof id);
    Rep out;
    if (id == kFrPoll) {
        impl_->poll(out);
    } else {
        impl_->dispatch(id >= 0 && id < kCount ? id : -2, in, out);
        if (impl_->started && out.b[0] == kFrOk) {
            impl_->pending = std::move(out.b);
            out = Rep();
            out.status(kFrMoving);
        }
    }
    reply = std::move(out.b);
}
const std::string& FairinoPass::why() const { return impl_->why; }
bool FairinoPass::moving() const { return impl_->robot.motion_active(); }
