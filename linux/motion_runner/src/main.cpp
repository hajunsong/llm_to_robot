// 계속 떠 있는 실행기. 로봇 연결을 가지고, so 하나마다 자식 프로세스(motion_child)를 띄운다.
// 명령은 ROS2 토픽(ros_link.h)과 표준 입력으로 받는다. 표준 입력은 한 줄에 하나씩:
//   run <so 경로>   so 를 실행
//   stop            실행 중인 so 를 멈춤
//   quit            끝냄
// 결과는 "RESULT <so> <상태> <이유>" 한 줄로 낸다.
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <optional>
#include <random>
#include <string>

#include "backend.h"
#include "config.h"
#include "frames.h"
#include "layout.h"
#include "protocol.h"
#include "scene.h"
#include "so_file.h"
#ifdef WITH_ROS
#include "backend_doosan.h"
#include "pass_doosan.h"
#include "ros_link.h"
#endif
#ifdef WITH_FAIRINO
#include "backend_fairino.h"
#include "pass_fairino.h"
#endif

namespace {

using Clock = std::chrono::steady_clock;

volatile sig_atomic_t g_quit = 0;
double g_idle_timeout = 10;    // so 가 함수 호출 없이 계산만 할 수 있는 시간 [s]
double g_total_timeout = 300;  // so 하나의 전체 실행 시간 [s]
constexpr double kSceneTimeout = 10;  // 쓸 수 있는 인식 결과를 기다리는 시간 [s]
std::filesystem::path g_exe_dir;

// ---- 명령 입력 ----
std::string g_buf;
std::deque<std::string> g_lines;
bool g_eof = false;

void read_stdin(int timeout_ms) {
    if (g_eof) {
        if (timeout_ms > 0) usleep(timeout_ms * 1000);
        return;
    }
    pollfd p{STDIN_FILENO, POLLIN, 0};
    if (poll(&p, 1, timeout_ms) <= 0) return;
    char tmp[4096];
    const ssize_t n = read(STDIN_FILENO, tmp, sizeof tmp);
    if (n <= 0) {
        g_eof = true;
        return;
    }
    g_buf.append(tmp, n);
    for (size_t pos; (pos = g_buf.find('\n')) != std::string::npos; g_buf.erase(0, pos + 1))
        g_lines.push_back(g_buf.substr(0, pos));
}

bool take_stop() {
    for (auto it = g_lines.begin(); it != g_lines.end(); ++it)
        if (*it == "stop") {
            g_lines.erase(it);
            return true;
        }
    return false;
}

#ifdef WITH_ROS
RosLink* g_link = nullptr;
std::shared_ptr<const DrflRules> g_drfl_rules;  // DRFL 함수를 그대로 쓰는 코드의 규칙. 파일이 없으면 비어 있다
#endif
#ifdef WITH_FAIRINO
std::optional<FrInfo> g_fairino;  // --robot 이 FAIRINO 묶음일 때 그 묶음의 값
#endif

// 실행이나 빌드를 멈춰야 하면 이유, 아니면 빈 문자열
std::string stop_reason() {
    read_stdin(0);
    bool stop = take_stop();
#ifdef WITH_ROS
    if (g_link) {
        g_link->poll();
        stop = g_link->take_stop() || stop;
    }
#endif
    return stop ? "stopped" : g_quit ? "실행기 종료" : "";
}

double seconds_since(Clock::time_point t) { return std::chrono::duration<double>(Clock::now() - t).count(); }

struct Result {
    std::string state;   // ok, failed, crashed, killed, error
    std::string detail;
};

// 낮은 곳에서 바로 관절 이동을 하면 옆의 물체를 칠 수 있어 먼저 곧게 올린다. 그리퍼는 그대로 둔다
int lift_if_low(Backend& robot, const Config& cfg, const KeepGoing& ok) {
    double tip[3];
    if (!robot.tip(tip)) {
        robot.error = "현재 위치를 읽지 못함";
        return 1;
    }
    if (tip[2] >= cfg.limits.travel_z) return 0;
    std::printf("LIFT %.0f -> %.0f mm\n", tip[2], cfg.limits.travel_z);
    return robot.lift(cfg.limits.travel_z - tip[2], ok);
}

#ifdef WITH_ROS
// 관찰 자세로 간다. 도중에 끊기면 로봇을 멈추고 false
bool go_observe(Backend& robot, const Config& cfg, const KeepGoing& ok) {
    robot.error.clear();
    std::printf("OBSERVE\n");
    const double speed = cfg.limits.joint_speed;
    if (lift_if_low(robot, cfg, ok) == 0 && robot.movej(cfg.observe.data(), speed, speed, ok) == 0) return true;
    if (!ok()) robot.stop();
    return false;
}

// GUI 의 "관찰 자세로 이동": 지금 자세에서 주어진 관절 자세로 간다. 손끝이 낮으면 먼저 곧게 올린다
Result move_joint(Backend& robot, const Config& cfg, const MoveJointRequest& req) {
    std::string stop;
    const KeepGoing ok = [&] {
        if (stop.empty()) stop = stop_reason();
        return stop.empty();
    };
    const auto fail = [&](const std::string& why) {
        if (!stop.empty()) robot.stop();
        return Result{"failed", stop.empty() ? why : stop};
    };
    robot.error.clear();
    const double max = cfg.limits.joint_speed;
    if (!(req.speed > 0 && req.speed <= max))
        return fail("제한: 관절 속도가 범위 0~" + std::to_string(int(max)) + " deg/s 밖");
    std::array<double, 6> now;
    // 올리기 전에 한 번 봐서, 갈 수 없는 목표면 움직이지 않는다
    if (const std::string why = check_joint_path(cfg, req.joints, req.joints, ""); !why.empty()) return fail(why);
    if (lift_if_low(robot, cfg, ok) != 0) return fail("올리지 못함: " + robot.error);
    if (!robot.joints(now.data())) return fail("현재 관절값을 읽지 못함");
    if (const std::string why = check_joint_path(cfg, now, req.joints, "지금 자세"); !why.empty()) return fail(why);
    if (robot.movej(req.joints.data(), req.speed, req.speed, ok) != 0) return fail(robot.error);
    return {"done", ""};
}

// 조그: GUI 가 신호를 보내는 동안만 움직인다. 높이·범위 제한은 걸지 않는다 (사용자 결정 2026-12-17)
Result jog(Backend& robot, RosLink& link, const JogRequest& req) {
    constexpr double kSilent = 0.2;  // 신호가 이만큼 끊기면 멈춘다 [s]
    robot.error.clear();
    std::printf("JOG_START axis=%d reference=%d speed=%g\n", req.axis, req.reference, req.speed);
    if (!robot.jog_start(req.axis, req.reference, req.speed)) return {"failed", robot.error};
    std::string why;
    while (why.empty()) {
        why = stop_reason();  // ROS2 에서 온 것도 여기서 받는다
        if (!why.empty()) break;
        if (link.jog_released()) why = "released";
        else if (link.jog_silent() > kSilent) why = "조그 신호가 끊김";
        else if (!robot.connected()) why = "로봇 컨트롤러와 연결이 끊김";
        else {
            robot.jog_keep();  // 이 신호가 끊기면 컨트롤러도 약 0.5초 뒤 스스로 멈춘다
            usleep(10000);
        }
    }
    const bool stopped = robot.stop();
    std::printf("JOG_END %s\n", why.c_str());
    return {stopped && why != "로봇 컨트롤러와 연결이 끊김" ? "done" : "failed", why};
}

// 이 뒤에 찍은 인식 결과가 올 때까지 기다린다. 빈 문자열이면 성공
std::string wait_scene(SceneTracker& camera, const KeepGoing& ok) {
    camera.forget();
    std::string why;
    for (const auto start = Clock::now(); !(why = camera.why_not_ready()).empty(); usleep(5000)) {
        if (!ok()) return "멈춤";
        if (seconds_since(start) > kSceneTimeout) return "물체 위치를 알 수 없음: " + why;
    }
    return "";
}

using Objects = std::map<std::string, std::array<double, 4>>;  // 씬의 물체 이름 → x, y, z [mm], 방향 [deg]

std::string at(double x, double y) { return " (" + std::to_string(int(x)) + ", " + std::to_string(int(y)) + ")"; }

// 리셋할 새 배치. check: 카메라에 놓은 대로 보이면 빈 문자열
struct NewLayout {
    Objects objects;
    std::string text;
    std::function<std::string()> check;
};

std::optional<NewLayout> new_cubes(const Config& cfg, const CameraScene& camera, const CameraModel& model, std::mt19937& rng) {
    const auto layout = random_layout(cfg, model, rng);
    if (!layout) return std::nullopt;
    NewLayout out;
    for (const ResetItem& item : cfg.reset.items) {
        const auto& p = layout->at(item.name);
        out.objects[item.name] = {p[0], p[1], item.origin_z, 0};
        out.text += (out.text.empty() ? "" : ", ") + item.name + at(p[0], p[1]);
    }
    out.check = [&camera, layout] {
        const Scene& seen = camera.latest();
        for (const auto& [name, p] : *layout) {
            const Positions& group = seen.objects.count(name) ? seen.objects : seen.places;
            const auto it = group.find(name);
            if (it == group.end()) return name + " 이 보이지 않음";
            if (!(std::hypot(it->second[0] - p[0], it->second[1] - p[1]) < 10)) return name + " 이 놓은 자리에 없음";
        }
        return camera.disagreement();
    };
    return out;
}

std::optional<NewLayout> new_frames(const Config& cfg, const FrameScene& camera, const CameraModel& model, std::mt19937& rng) {
    const auto layout = random_frames(cfg, model, rng);
    if (!layout) return std::nullopt;
    const FramesConfig& f = *cfg.frames;
    NewLayout out;
    Frames want;
    for (const auto& [name, p] : layout->frames) {
        FrameState& frame = want.frames[name] = {{p[0], p[1], f.reset.frame_z}, p[2], {}, {}};
        for (const auto& slot : f.slots) frame.slots[slot.first] = std::nullopt;
        out.objects["frame_" + name] = {p[0], p[1], f.reset.frame_z, p[2]};
        out.text += (out.text.empty() ? "" : ", ") + name + at(p[0], p[1]) + " " + std::to_string(int(p[2])) + "도";
    }
    for (const auto& [object, where] : layout->objects) {
        FrameState& frame = want.frames.at(where.first);
        const auto p = frame.at(f.slots.at(where.second));
        out.objects[object] = {p[0], p[1], f.reset.object_z, 0};
        frame.slots[where.second] = f.reset.objects.at(object);
        out.text += ", " + f.reset.objects.at(object) + " " + where.first + "_" + where.second;
    }
    out.check = [&camera, want] {
        for (const auto& [name, frame] : want.frames) {
            const auto it = camera.latest().frames.find(name);
            if (it == camera.latest().frames.end()) return name + " 틀이 보이지 않음";
            const auto& p = it->second.origin;
            if (!(std::hypot(p[0] - frame.origin[0], p[1] - frame.origin[1]) < 3)) return name + " 틀이 놓은 자리에 없음";
            if (it->second.slots != frame.slots) return name + " 틀의 칸이 놓은 것과 다름";
        }
        return camera.disagreement();
    };
    return out;
}

// 시뮬레이션의 물체를 무작위로 옮기고, 카메라에 모두 제자리로 보이는지 확인한다
Result reset_items(Backend& robot, const Config& cfg, SceneTracker& camera, const std::optional<CameraModel>& model,
                   const std::function<std::optional<NewLayout>(const CameraModel&, std::mt19937&)>& make) {
    std::string stop;
    const KeepGoing ok = [&] {
        if (stop.empty()) stop = stop_reason();
        return stop.empty();
    };
    const auto fail = [&](const std::string& why) { return Result{"failed", stop.empty() ? why : stop}; };
    static std::mt19937 rng{std::random_device{}()};

    robot.error.clear();
    if (robot.gripper(0, ok) != 0) return fail("그리퍼를 열지 못함");
    if (!go_observe(robot, cfg, ok)) return fail("관찰 자세로 가지 못함: " + robot.error);
    if (const std::string why = wait_scene(camera, ok); !why.empty()) return fail(why);  // 팔이 다 멈출 때까지
    if (!model) return fail("카메라 정보를 받지 못함");

    std::string why;
    for (int attempt = 0; attempt < 5; ++attempt) {
        const auto layout = make(*model, rng);
        if (!layout) return fail("지금 관찰 자세에서 조건에 맞는 자리를 찾지 못함. 아무것도 옮기지 않음");
        std::printf("RESET %s\n", layout->text.c_str());
        // 한 번에 옮기므로 홀이나 칸에 있던 물체와 새 자리의 물체가 겹치는 순간이 없다
        if (!robot.place_objects(layout->objects)) return fail("물체를 옮기지 못함: " + robot.error);

        // 놓은 자리에 모두 보일 때까지. 그리퍼에 가리는 등으로 안 보이면 다른 자리로 다시 한다
        if (why = wait_scene(camera, ok); !why.empty()) return fail(why);
        for (const auto start = Clock::now(); seconds_since(start) < 3; usleep(5000)) {
            if (!ok()) return fail("");
            why = layout->check();
            if (why.empty()) {
                stop_reason();  // 새 /motion/scene 이 done 보다 먼저 나가게 한다
                return {"done", layout->text};
            }
        }
    }
    return fail("물체를 옮겼지만 확인하지 못함: " + why);
}
#endif

// ---- so 실행 ----
// poses: 이 실행 동안 locate 가 돌려줄 값. 도중에 바뀌지 않는다
Result run_so(Backend& robot, const Config& cfg, const Poses& poses, const std::string& so) {
    const std::string child_exe = g_exe_dir / "motion_child";
    int sv[2];
    if (socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, sv) != 0) return {"error", "socketpair 실패"};

    const pid_t parent = getpid();
    const pid_t pid = fork();
    if (pid < 0) return {"error", "fork 실패"};
    if (pid == 0) {
        // exec 전이므로 async-signal-safe 함수만 쓴다
        setpgid(0, 0);
        prctl(PR_SET_PDEATHSIG, SIGKILL);  // main 이 죽으면 같이 끝난다
        if (getppid() != parent) _exit(127);
        if (sv[1] == kSocketFd) fcntl(kSocketFd, F_SETFD, 0);
        else dup2(sv[1], kSocketFd);
        const int null = open("/dev/null", O_RDONLY);
        dup2(null, STDIN_FILENO);  // so 가 main 의 명령 입력을 읽지 못하게 한다
        dup2(STDERR_FILENO, STDOUT_FILENO);  // so 의 출력이 실행기의 결과 줄과 섞이지 않게 한다
        execl(child_exe.c_str(), child_exe.c_str(), so.c_str(), nullptr);
        _exit(127);
    }
    setpgid(pid, pid);
    close(sv[1]);

    const auto start = Clock::now();
    auto last_call = start;

    bool reaped = false;
    int status = 0;
    std::string abort;  // main 이 멈춘 이유
    std::string why;    // 마지막 실패 이유나 so 가 남긴 기록
    bool moving = false;
    const auto child_dead = [&] {
        if (!reaped && waitpid(pid, &status, WNOHANG) == pid) reaped = true;
        return reaped;
    };
    // 동작을 기다리는 동안에도 계속 확인한다
    const KeepGoing keep_going = [&] {
        if (abort.empty()) abort = stop_reason();
        if (abort.empty() && seconds_since(start) > g_total_timeout) abort = "전체 시간 초과";
        return abort.empty() && !child_dead();
    };

#ifdef WITH_ROS
    // so 가 DRFL 함수를 그대로 쓰는 코드일 때 (run_drfl), 그 호출을 규칙과 대조해 넘긴다
    std::unique_ptr<RobotPass> pass;
    if (g_drfl_rules)
        pass = std::make_unique<DrflPass>(robot, cfg, g_drfl_rules, keep_going, [&] { return lift_if_low(robot, cfg, keep_going); });
#ifdef WITH_FAIRINO
    if (g_fairino) pass = std::make_unique<FairinoPass>(robot, cfg, *g_fairino, keep_going);
#endif
#endif
    std::vector<char> message(sizeof(Request) > 65536 ? sizeof(Request) : 65536), answer;
    bool drfl_stopped = false;  // DRFL 호출을 거부했거나 호출이 실패했다

    bool done = false;
    int run_result = 0;
    while (!done && keep_going()) {
        pollfd p{sv[0], POLLIN, 0};
        if (poll(&p, 1, 50) <= 0) {
            if (seconds_since(last_call) > g_idle_timeout) {
                abort = "함수 호출 없이 시간 초과 (무한 루프?)";
                break;
            }
            continue;
        }
        Request req{};
        const ssize_t got = recv(sv[0], message.data(), message.size(), 0);
        if (got >= ssize_t(sizeof(Op))) std::memcpy(&req.op, message.data(), sizeof(Op));
        if (got > ssize_t(sizeof(Op)) && req.op == Op::Drfl) {
            answer.assign(1, 0);  // 거부
#ifdef WITH_ROS
            if (pass) {
                moving = true;
                pass->handle(message.data() + sizeof(Op), got - sizeof(Op), answer);
            } else {
                why = "규칙 파일(robots/doosan_m1013/rules.yaml)이 없어 DRFL 코드를 실행할 수 없음";
            }
            // 답의 첫 바이트: 0 거부, 1 성공, 2 실패, 3 이동 중 (robot_pass.h)
            if (pass && answer.size() >= 1 && answer[0] != 1 && answer[0] != 3) why = pass->why();
#else
            why = "이 실행기는 DRFL 코드를 실행할 수 없음";
#endif
            if (!abort.empty() || child_dead()) break;
#ifdef WITH_ROS
            moving = pass && pass->moving();  // 보낸 이동이 끝나기 전에 자식이 사라지면 로봇을 멈춘다
#endif
            drfl_stopped = answer.empty() || (answer[0] != 1 && answer[0] != 3);
            send(sv[0], answer.data(), answer.size(), MSG_NOSIGNAL);
            last_call = Clock::now();
            continue;
        }
        if (got != sizeof req) {
            usleep(20000);  // 소켓이 닫혔다: 자식이 끝나는 중
            continue;
        }
        std::memcpy(&req, message.data(), sizeof req);
        req.text[sizeof req.text - 1] = 0;
        Reply rep{};
        switch (req.op) {
            case Op::MoveJ:
            case Op::MoveL: {
                const bool linear = req.op == Op::MoveL;
                const double *v = req.v, vel = req.v[6], acc = req.v[7];
                std::printf("CALL %s [%g %g %g %g %g %g] vel=%g acc=%g\n", linear ? "movel" : "movej", v[0], v[1],
                            v[2], v[3], v[4], v[5], vel, acc);
                robot.error.clear();
                double from[3] = {0, 0, 0};
                if (!linear && check_movej(cfg, v, vel, acc).empty()) {
                    moving = true;
                    rep.result = lift_if_low(robot, cfg, keep_going);
                    if (rep.result != 0) {
                        why = robot.error.empty() ? "홈으로 가기 전에 올리지 못함" : robot.error;
                        break;
                    }
                }
                if (!linear) robot.error = check_movej(cfg, v, vel, acc);
                else if (!robot.tip(from)) robot.error = "현재 위치를 읽지 못함";
                else robot.error = check_movel(cfg, from, v, vel, acc);
                if (robot.error.empty()) {
                    moving = true;
                    rep.result = linear ? robot.movel(v, vel, acc, keep_going) : robot.movej(v, vel, acc, keep_going);
                } else {
                    rep.result = 1;
                }
                if (rep.result != 0) {
                    why = robot.error.empty() ? "이동 실패" : robot.error;
                    if (abort.empty() && !reaped) std::printf("FAIL %s\n", why.c_str());
                }
                break;
            }
            case Op::Gripper:
                std::printf("CALL gripper %s\n", req.arg ? "close" : "open");
                rep.result = robot.gripper(req.arg, keep_going);
                break;
            case Op::Locate:
                std::printf("CALL locate %s\n", req.text);
                rep.result = 1;
                if (const auto it = poses.find(req.text); it != poses.end()) {
                    std::copy(it->second.begin(), it->second.end(), rep.pose);
                    rep.result = 0;
                }
                break;
            case Op::Log:
                std::printf("LOG %s\n", req.text);
                // 이동 실패 이유가 이미 있으면 so 의 "movel 실패" 보다 그쪽이 자세하다
                if (why.empty()) why = req.text;
                break;
            case Op::Done:
                done = true;
                run_result = req.arg;
                break;
            default:
                rep.result = -1;
        }
        if (!abort.empty() || (!done && child_dead())) break;  // 동작 도중 끊겼다
        moving = false;
        send(sv[0], &rep, sizeof rep, MSG_NOSIGNAL);
        last_call = Clock::now();
    }

    if (moving) robot.stop();
    if (!reaped) {
        if (!done) kill(-pid, SIGKILL);
        // Done 뒤에는 바로 끝나야 한다. 2초 안에 안 끝나면 강제 종료
        for (int i = 0; i < 100 && !child_dead(); ++i) usleep(20000);
        if (!reaped) {
            kill(-pid, SIGKILL);
            waitpid(pid, &status, 0);
        }
    }
    kill(-pid, SIGKILL);  // so 가 따로 띄운 프로세스가 있으면 같이 정리
    close(sv[0]);

    if (!abort.empty()) return {"killed", abort};
    if (done) {
        if (run_result == 0) return {"ok", "run=0"};
        if (run_result == 1) return {"failed", "run=1 " + (why.empty() ? "동작 실패로 중단" : why)};
        if (run_result == 2) return {"failed", "run=2 버전 불일치"};
        return {"failed", "run=" + std::to_string(run_result)};
    }
    if (WIFSIGNALED(status)) {
        const int s = WTERMSIG(status);
        return {"crashed", "signal=" + std::to_string(s) + " " + strsignal(s)};
    }
    switch (WEXITSTATUS(status)) {
        case kExitDlopenFailed: return {"error", "so 를 읽지 못함: " + why};
        case kExitNoRunSymbol: return {"error", "so 에 run 이 없음"};
        case kExitSandboxFailed: return {"error", "자식 프로세스의 접근 제한을 걸지 못함"};
        case kExitNoDrfl: return {"error", "이 실행기는 DRFL 코드를 실행할 수 없음"};
        case kExitDrflStopped: return {"failed", why.empty() || !drfl_stopped ? "DRFL 호출 실패" : why};
        case 127: return {"error", "자식 프로세스를 띄우지 못함"};
        default: return {"crashed", "exit=" + std::to_string(WEXITSTATUS(status)) + " run 이 끝나기 전에 종료"};
    }
}

#ifdef WITH_ROS
// 받은 so 를 확인하고 파일로 저장한다. 다음에 받을 때 덮어쓴다. 성공하면 state 가 ok 이고 detail 이 so 경로
Result save_so(const std::string& base64) {
    std::string bytes;
    if (const std::string why = decode_so(base64, bytes); !why.empty()) return {"failed", why};
    const std::filesystem::path path = g_exe_dir / "so/received.so", tmp = g_exe_dir / "so/received.so.tmp";
    std::error_code failed;
    std::filesystem::create_directories(path.parent_path(), failed);
    std::ofstream file(tmp, std::ios::binary);
    file << bytes;
    file.close();
    if (file) std::filesystem::rename(tmp, path, failed);
    if (!file || failed) return {"failed", "so 를 저장하지 못함"};
    return {"ok", path};
}
#endif

void report(const std::string& so, const Result& r) {
    std::printf("RESULT %s %s %s\n", std::filesystem::path(so).filename().c_str(), r.state.c_str(), r.detail.c_str());
}

std::string option(int argc, char** argv, const std::string& name, const std::string& fallback) {
    for (int i = 1; i + 1 < argc; ++i)
        if (argv[i] == name) return argv[i + 1];
    return fallback;
}

}  // namespace

int main(int argc, char** argv) try {
    setvbuf(stdout, nullptr, _IOLBF, 0);
    g_idle_timeout = std::stod(option(argc, argv, "--idle-timeout", "10"));
    g_total_timeout = std::stod(option(argc, argv, "--total-timeout", "300"));
    const double fake_move_time = std::stod(option(argc, argv, "--fake-move-time", "0"));
    g_exe_dir = std::filesystem::read_symlink("/proc/self/exe").parent_path();
    const std::filesystem::path shared = g_exe_dir.parent_path().parent_path() / "config";
    const std::string runner_yaml = option(argc, argv, "--config", g_exe_dir.parent_path() / "config/runner.yaml");
    Config cfg = load_config(option(argc, argv, "--objects", shared / "objects.yaml"), runner_yaml);

    std::unique_ptr<Backend> robot;
#ifdef WITH_ROS
    // 정지 처리는 여기서 하므로 rclcpp 의 신호 처리는 끈다
    rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    // drfl: 두산 컨트롤러에 DRFL 로 직접 (기본값). fake: 로봇 없이. 그 밖: 저장소의 robots/<이름> 묶음 (docs/05)
    const std::string robot_mode = option(argc, argv, "--robot", "drfl");
    cfg.robot_name = robot_mode;
    const std::filesystem::path bundle = g_exe_dir.parent_path().parent_path().parent_path() / "robots" / robot_mode;
    std::string ns = "dsr01";
#ifdef WITH_FAIRINO
    if (robot_mode.rfind("fairino", 0) == 0) {
        g_fairino = load_fr_info(option(argc, argv, "--robot-yaml", bundle / "robot.yaml"));
        check_fr_rules(*g_fairino);
        ns = g_fairino->ns;
    }
#endif
    const auto node = std::make_shared<rclcpp::Node>("motion_runner", ns);
    if (robot_mode == "drfl")
        robot = make_drfl_backend(node, cfg.tcp_offset_z, cfg.joint_topic, option(argc, argv, "--drfl-host", "127.0.0.1"),
                                  std::stoi(option(argc, argv, "--drfl-port", "12345")));
    else if (robot_mode == "fake") robot = make_fake_backend(fake_move_time);
#ifdef WITH_FAIRINO
    // 붙을 주소는 저장소에 적지 않고 띄울 때 준다. 가상 제어기의 주소만 준다
    else if (g_fairino) robot = make_fairino_backend(node, *g_fairino, option(argc, argv, "--robot-host", ""));
#endif
    else throw std::runtime_error("--robot 은 drfl, fake, 또는 이 실행기에 빌드해 넣은 robots/ 의 묶음 이름");
    // frames: 틀 장면을 카메라 두 대로 (기본값). cubes: 큐브 장면을 카메라로. fixed: 큐브 장면을 설정 파일의 고정 좌표로
    std::string scene_mode = option(argc, argv, "--scene", "frames");
    if (scene_mode == "camera") scene_mode = "cubes";  // 예전 이름
    if (scene_mode != "cubes" && scene_mode != "frames" && scene_mode != "fixed")
        throw std::runtime_error("--scene 은 cubes, frames, fixed 가운데 하나");
    const bool use_frames = scene_mode == "frames", use_camera = scene_mode != "fixed";
    // GUI 에서 바꾼 관찰 자세를 저장하는 파일은 로봇마다 따로 둔다 (두산의 자세를 다른 로봇이 읽지 않게)
    const std::string observe_tag = robot_mode == "drfl" || robot_mode == "fake" ? "" : "_" + robot_mode;
    if (use_frames) load_frames(cfg, option(argc, argv, "--frames", shared / "frames.yaml"), runner_yaml);
#ifdef WITH_FAIRINO
    if (g_fairino) apply_fr_config(*g_fairino, cfg);  // 두산의 값(팔 치수, 범위, 자세, 카메라, 틀)을 묶음의 값으로
#endif
    CameraScene cubes(cfg);
    FrameScene frames(cfg);
    SceneTracker& camera = use_frames ? static_cast<SceneTracker&>(frames) : cubes;
    RosLink link(node, cfg, scene_mode == "cubes" ? &cubes : nullptr, use_frames ? &frames : nullptr,
                 option(argc, argv, "--observe-file",
                        g_exe_dir.parent_path() / ("config/observe_joints" + std::string(use_frames ? "_frames" : "") + observe_tag + ".json")));
    g_link = &link;
    link.attach_robot(robot.get());
    {
        const std::string rules = option(argc, argv, "--drfl-rules", g_exe_dir.parent_path().parent_path().parent_path() / "robots/doosan_m1013/rules.yaml");
        if (robot_mode != "drfl" && robot_mode != "fake") std::printf("DRFL_RULES 쓰지 않음 (--robot %s)\n", robot_mode.c_str());
        else if (std::filesystem::exists(rules)) g_drfl_rules = load_drfl_rules(rules, scene_mode);
        else std::printf("DRFL_RULES 없음 (%s). DRFL 함수를 그대로 쓰는 코드는 실행하지 않는다\n", rules.c_str());
    }
#else
    robot = make_fake_backend(fake_move_time);
#endif
    signal(SIGINT, [](int) { g_quit = 1; });
    signal(SIGTERM, [](int) { g_quit = 1; });

    const Poses fixed = Scene{cfg.objects, cfg.places}.poses();
    const auto run = [&](const std::string& so, [[maybe_unused]] const std::optional<SlotStates>& expect = {}) -> Result {
#ifdef WITH_ROS
        if (use_camera) {
            // 관찰 자세에서, 이 뒤에 찍은 결과가 올 때까지 기다린다
            std::string stop;
            const KeepGoing ok = [&] {
                if (stop.empty()) stop = stop_reason();
                return stop.empty();
            };
            if (!go_observe(*robot, cfg, ok)) {
                if (!stop.empty()) return {"killed", stop};
                return {"error", "관찰 자세로 가지 못함: " + robot->error};
            }
            if (const std::string why = wait_scene(camera, ok); !why.empty())
                return stop.empty() ? Result{"error", why} : Result{"killed", stop};
            if (use_frames) {
                std::string why = frames.disagreement();
                if (why.empty() && expect) why = check_expect(frames.latest(), *expect);
                if (!why.empty()) return {"error", why};
            } else if (const std::string why = cubes.disagreement(); !why.empty()) {
                return {"error", why};
            }
            const Poses frozen = camera.poses();
            link.set_running(true);
            const Result r = run_so(*robot, cfg, frozen, so);
            link.set_running(false);
            // 끝까지 수행했으면 돌아가서 테이블을 본다. 실패했거나 멈췄으면 그 자리에 둔다
            if (r.state == "ok" && !go_observe(*robot, cfg, ok))
                std::printf("ERROR 관찰 자세로 돌아가지 못함: %s\n", stop.empty() ? robot->error.c_str() : stop.c_str());
            return r;
        }
#endif
        return run_so(*robot, cfg, fixed, so);
    };

#ifdef WITH_ROS
    if (use_camera) {
        link.set_busy(true);
        // 저장된 자세로 못 가더라도 계속 떠 있어야 자세를 다시 바꿀 수 있다
        if (!go_observe(*robot, cfg, [] { return stop_reason().empty(); }))
            std::printf("ERROR 관찰 자세로 가지 못함: %s\n", robot->error.c_str());
    }
    link.set_busy(false);
#endif
    std::printf("READY pid=%d\n", getpid());
    while (!g_quit) {
#ifdef WITH_ROS
        link.poll();
        if (const auto req = link.take_request()) {
            Result r;
            if (req->reset) {
                link.status(req->id, "running", "");
                r = use_camera ? reset_items(*robot, cfg, camera, link.camera_model(),
                                             [&](const CameraModel& model, std::mt19937& rng) {
                                                 return use_frames ? new_frames(cfg, frames, model, rng)
                                                                   : new_cubes(cfg, cubes, model, rng);
                                             })
                               : Result{"failed", "고정 좌표(--scene fixed)로 돌 때는 물체를 옮길 수 없음"};
            } else if (r = save_so(req->so); r.state == "ok") {
                link.status(req->id, "running", "");
                const std::string so = r.detail;
                r = run(so, req->expect);
                report(so, r);
                r.state = r.state == "ok" ? "done" : "failed";
            }
            link.status(req->id, r.state, r.detail);
            link.set_busy(false);
            continue;
        }
        if (const auto req = link.take_move()) {
            link.status(req->id, "running", "");
            const Result r = move_joint(*robot, cfg, *req);
            link.status(req->id, r.state, r.detail);
            link.set_busy(false);
            continue;
        }
        if (const auto req = link.take_jog()) {
            const Result r = jog(*robot, link, *req);
            link.end_jog();
            link.status(req->id, r.state, r.detail);
            link.set_busy(false);
            continue;
        }
        if (g_eof) usleep(20000);  // 표준 입력 없이 띄웠으면 ROS2 요청만 받는다
#else
        if (g_eof && g_lines.empty()) break;
#endif
        if (g_lines.empty()) {
            read_stdin(20);
            continue;
        }
        const std::string line = g_lines.front();
        g_lines.pop_front();
        if (line == "quit") break;
        if (line.rfind("run ", 0) == 0) {
#ifdef WITH_ROS
            link.set_busy(true);
#endif
            const std::string so = std::filesystem::absolute(line.substr(4));
            report(so, run(so));
#ifdef WITH_ROS
            link.set_busy(false);
#endif
        } else if (!line.empty() && line != "stop") {
            std::printf("ERROR 모르는 명령: %s\n", line.c_str());
        }
    }
#ifdef WITH_ROS
    usleep(300000);  // 마지막 상태가 나갈 시간
    link.detach_robot();
    robot.reset();
    rclcpp::shutdown();
#endif
    std::printf("BYE\n");
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr, "시작 실패: %s\n", e.what());
    return 1;
}
