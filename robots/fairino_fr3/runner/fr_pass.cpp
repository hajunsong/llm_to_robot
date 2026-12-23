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
#include <typeinfo>

#include <robot.h>  // FAIRINO SDK

#include "fr_wire.h"

namespace {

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

// rules.yaml 이 생기기 전까지 쓰는 임시 허용 목록 (docs/05 의 1단계: 세로 한 줄). 열쇠는 이름/인자 개수.
// rules.yaml 이 오면 이 표는 그 파일을 읽는 코드로 바뀐다
enum class Kind { Read, MoveJoint };
const std::map<std::string, Kind> kAllow = {
    {"MoveJ/10", Kind::MoveJoint},
    {"MoveJ/11", Kind::MoveJoint},
    {"GetActualJointPosDegree/2", Kind::Read},
    {"GetActualTCPPose/2", Kind::Read},
    {"GetActualToolFlangePose/2", Kind::Read},
    {"GetForwardKin/2", Kind::Read},
    {"GetInverseKin/4", Kind::Read},
    {"GetJointSoftLimitDeg/3", Kind::Read},
    {"GetRobotMotionDone/1", Kind::Read},
};

}  // namespace

struct FairinoPass::Impl {
    Backend& robot;
    const Config& cfg;
    FrInfo info;
    KeepGoing ok;
    FRRobot* sdk_object;
    std::mutex* call;
    std::string why;
    std::string current;
    bool failed_now = false;     // 이번 호출이 실패해 실행을 끝내야 한다
    bool started = false;        // 이번 호출이 이동을 보냈다
    std::vector<char> pending;   // 이동이 끝나면 자식에게 줄 답

    Impl(Backend& r, const Config& c, const FrInfo& i, KeepGoing k)
        : robot(r), cfg(c), info(i), ok(std::move(k)), sdk_object(static_cast<FRRobot*>(r.sdk().object)), call(r.sdk().mutex) {}

    bool deny(Rep& out, const std::string& reason) {
        why = reason;
        std::printf("FAIL %s\n", why.c_str());
        out.status(kFrDenied);
        return false;
    }

    std::string check_move_joint(FrArgs& args) {
        const JointPos* q = args.get<JointPos>("joint_pos");
        if (!q) return "관절 목표가 없음";
        for (int i = 0; i < 6; ++i)
            if (!(q->jPos[i] >= info.lower[i] && q->jPos[i] <= info.upper[i]))
                return format("제한: %d번 관절 목표 %g 가 범위 %g~%g deg 밖", i + 1, q->jPos[i], info.lower[i], info.upper[i]);
        const auto value = [&](const char* name) {
            FrArgs::Num* n = args.find(name);
            return n ? n->get() : NAN;
        };
        // 규칙은 deg/s 로 적고, SDK 의 인자는 % 다 (docs/05 의 4.2)
        const double max_percent = cfg.limits.joint_speed / info.joint_full() * 100;
        if (!(value("vel") > 0 && value("vel") <= max_percent + 1e-6))
            return format("제한: vel %g %% 가 범위 0~%.1f %% (%g deg/s) 밖", value("vel"), max_percent, cfg.limits.joint_speed);
        if (value("ovl") != info.ovl) return format("제한: ovl 은 %g 만 됨", info.ovl);
        if (value("tool") != info.tool || value("user") != info.user)
            return format("제한: tool 과 user 는 %d, %d 만 됨", info.tool, info.user);
        if (value("offset_flag") != 0) return "제한: offset_flag 는 0 만 됨";
        if (value("blendT") != -1) return "제한: blendT 는 -1 (끝날 때까지 기다림)만 됨";
        return "";
    }

    // 규칙과 대조한다. 거부하면 false
    bool permit(const char* key, FrArgs& args, Rep& out) {
        current = key;
        failed_now = started = false;
        std::printf("CALL fr %s%s\n", key, args.text().c_str());
        if (!sdk_object || !call) return deny(out, "FAIRINO 연결이 아님");
        const auto it = kAllow.find(key);
        if (it == kAllow.end()) return deny(out, std::string("허용되지 않은 함수 ") + key);
        if (it->second == Kind::MoveJoint) {
            if (robot.motion_active()) return deny(out, "앞의 이동이 끝나지 않았음");
            if (const std::string w = check_move_joint(args); !w.empty()) return deny(out, w);
        }
        return true;
    }

    // 진짜 함수를 부른다. fn 은 푸는 코드가 만든 호출이다
    errno_t invoke(const char* key, FrArgs& args, const std::function<errno_t()>& fn) {
        const Kind kind = kAllow.at(key);
        errno_t r = 0;
        if (kind == Kind::MoveJoint) {
            args.find("blendT")->set(0);  // 바로 돌아오는 꼴로
            const JointPos target = *args.get<JointPos>("joint_pos");
            robot.error.clear();
            started = robot.motion_begin(
                [&] {
                    const std::lock_guard<std::mutex> lock(*call);
                    r = fn();
                    // 거부한 뒤에는 풀기 전까지 다음 명령도 받지 않는다 (14 를 돌려준다)
                    if (r != 0) sdk_object->ResetAllError();
                    return r == 0;
                },
                Backend::Arrive::Joint, target.jPos);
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
