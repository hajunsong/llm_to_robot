#include "frames.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace {

constexpr double kMaxShift = 4;  // [mm]. 칸과 물체의 틈(한쪽 8)의 절반

double rad(double deg) { return deg * M_PI / 180; }

// 두 방향의 차이 [deg], -180~180
double turn(double from, double to) { return std::remainder(to - from, 360); }

// 그리퍼 회전각: 0 이면 손가락이 베이스 x 방향으로 벌어진다. 틀의 y 방향으로 벌어지게 돌린다.
// 180도 돌려도 같은 자세라 0 에 가까운 쪽을 고른다
double grip_yaw(double frame_yaw) { return std::remainder(frame_yaw - 90, 180); }

bool same_slots(const Frames& a, const Frames& b) {
    return a.frames.size() == b.frames.size() &&
           std::equal(a.frames.begin(), a.frames.end(), b.frames.begin(),
                      [](const auto& x, const auto& y) { return x.first == y.first && x.second.slots == y.second.slots; });
}

bool moved(const Frames& a, const Frames& b) {  // 틀의 이름은 같아야 한다
    for (const auto& [name, f] : a.frames) {
        const FrameState& g = b.frames.at(name);
        if (std::hypot(f.origin[0] - g.origin[0], f.origin[1] - g.origin[1], f.origin[2] - g.origin[2]) > 1 ||
            std::abs(turn(f.yaw, g.yaw)) > 0.5)
            return true;
        for (const auto& [slot, p] : f.centers)
            if (const auto q = g.centers.find(slot); q == g.centers.end() || std::hypot(p[0] - q->second[0], p[1] - q->second[1]) > 1)
                return true;
    }
    return false;
}

std::string text(const std::optional<std::string>& color) { return color ? *color : "빈 칸"; }

using Corners = std::array<std::array<double, 2>, 4>;

Corners corners(const std::array<double, 3>& frame, const std::array<double, 2>& size, double margin) {
    const FrameState f{{frame[0], frame[1], 0}, frame[2], {}, {}};
    const double x = size[0] / 2 + margin, y = size[1] / 2 + margin;
    Corners out;
    int i = 0;
    for (const auto& [sx, sy] : {std::pair{-1, -1}, std::pair{1, -1}, std::pair{1, 1}, std::pair{-1, 1}}) {
        const auto p = f.at({sx * x, sy * y});
        out[i++] = {p[0], p[1]};
    }
    return out;
}

// 두 직사각형이 겹치나: 어느 한 변의 방향으로 보아 떨어져 있으면 겹치지 않는다
bool overlap(const Corners& a, const Corners& b) {
    for (const Corners* box : {&a, &b})
        for (int i = 0; i < 2; ++i) {
            const double dx = (*box)[i + 1][0] - (*box)[i][0], dy = (*box)[i + 1][1] - (*box)[i][1];
            const auto span = [&](const Corners& c) {
                Range r{1e18, -1e18};
                for (const auto& p : c) {
                    const double v = p[0] * dx + p[1] * dy;
                    r = {std::min(r.min, v), std::max(r.max, v)};
                }
                return r;
            };
            const Range p = span(a), q = span(b);
            if (p.max < q.min || q.max < p.min) return false;
        }
    return true;
}

}  // namespace

std::array<double, 3> FrameState::at(const std::array<double, 2>& p) const {
    const double c = std::cos(rad(yaw)), s = std::sin(rad(yaw));
    return {origin[0] + c * p[0] - s * p[1], origin[1] + s * p[0] + c * p[1], origin[2]};
}

Poses Frames::places(const FramesConfig& cfg) const {
    const auto round = [](double v) { return std::round(v * 100) / 100; };
    Poses out;
    for (const auto& [name, frame] : frames)
        for (const auto& [slot, center] : cfg.slots) {
            // 물체가 치우쳐 있으면 물체 쪽으로 옮기되 kMaxShift 까지만. 같은 실행 안에서 비운 칸에 다시 놓을 때도
            // 이 좌표를 쓰므로, 벽에 붙은 물체의 중심을 그대로 주면 다음 물체가 벽에 걸릴 수 있다
            std::array<double, 2> at = center;
            if (const auto object = frame.centers.find(slot); object != frame.centers.end())
                for (int i = 0; i < 2; ++i) at[i] += std::clamp(object->second[i] - center[i], -kMaxShift, kMaxShift);
            const auto p = frame.at(at);
            out[name + "_" + slot] = {round(p[0]), round(p[1]), round(p[2] + cfg.tip_height), round(grip_yaw(frame.yaw))};
        }
    return out;
}

Frames FrameScene::convert(const CameraPose& camera, const Seen& seen) const {
    Frames out;
    for (const auto& [name, f] : seen) {
        const auto x = camera.turn(f.x);
        out.frames[name] = {camera.at(f.origin), std::atan2(x[1], x[0]) * 180 / M_PI, f.slots, f.centers};
    }
    return out;
}

void FrameScene::on_wrist(double stamp, const Seen& seen, const Missing& missing) {
    const auto camera = wrist_camera(stamp);
    if (!camera) return;
    Frames now = convert(*camera, seen);
    now.missing = missing;
    repeats_ = same_slots(now, candidate_) ? repeats_ + 1 : 1;
    candidate_ = now;
    if (repeats_ < kRepeats) return;
    scene_ = now;
    scene_stamp_ = stamp;
    if (!same_slots(scene_, published_) || scene_.missing != published_.missing || moved(scene_, published_)) {
        published_ = scene_;
        changed_ = true;
    }
}

void FrameScene::on_fixed(double stamp, const Seen& seen) {
    if (stamp < not_before_) return;
    const FramesConfig& f = *cfg_.frames;
    CameraPose camera;
    camera.pos = f.fixed_pos;
    for (int i = 0; i < 3; ++i) {
        const int j = (i + 1) % 3, k = (i + 2) % 3;
        camera.rot[i][0] = f.fixed_x[i];
        camera.rot[i][1] = f.fixed_y[i];
        camera.rot[i][2] = f.fixed_x[j] * f.fixed_y[k] - f.fixed_x[k] * f.fixed_y[j];
    }
    fixed_ = convert(camera, seen);
    fixed_stamp_ = stamp;
}

std::string FrameScene::why_not_ready() const {
    if (const std::string why = SceneTracker::why_not_ready(); !why.empty()) return why;
    if (fixed_stamp_ < not_before_ || !(std::abs(joints_.back().first - fixed_stamp_) < kMaxAge))
        return "고정 카메라의 인식 결과를 받지 못함";
    return "";
}

std::string FrameScene::disagreement() const {
    for (const auto& [name, frame] : scene_.frames) {
        const auto other = fixed_.frames.find(name);
        if (other == fixed_.frames.end()) continue;  // 팔에 가리는 등으로 고정 카메라에 안 보일 수 있다
        for (const auto& [slot, center] : cfg_.frames->slots) {
            const auto p = frame.at(center), q = other->second.at(center);
            const double apart = std::hypot(p[0] - q[0], p[1] - q[1]);
            char why[200] = "";
            if (!(apart <= cfg_.frames->agree))
                std::snprintf(why, sizeof why, "%s 틀: 손목과 고정 카메라가 잰 위치가 %.1f mm 다름", name.c_str(), apart);
            else if (frame.slots.at(slot) != other->second.slots.at(slot))
                std::snprintf(why, sizeof why, "%s_%s: 손목 카메라는 %s, 고정 카메라는 %s 로 봄", name.c_str(), slot.c_str(),
                              text(frame.slots.at(slot)).c_str(), text(other->second.slots.at(slot)).c_str());
            if (*why) return why;
        }
    }
    return "";
}

std::string check_expect(const Frames& now, const SlotStates& expect) {
    const std::string changed = "코드를 만든 뒤 장면이 바뀜: ";
    for (const auto& [name, slots] : expect) {
        const auto frame = now.frames.find(name);
        if (frame == now.frames.end()) {
            const auto why = now.missing.find(name);
            return changed + name + " 틀을 쓸 수 없음 (" + (why == now.missing.end() ? "없는 틀" : why->second) + ")";
        }
        for (const auto& [slot, color] : slots) {
            const auto is = frame->second.slots.find(slot);
            if (is == frame->second.slots.end()) return name + "_" + slot + " 은 없는 칸";
            if (is->second != color) 
                return changed + name + "_" + slot + " (그때 " + text(color) + ", 지금 " + text(is->second) + ")";
        }
    }
    return "";
}

std::optional<FrameLayout> random_frames(const Config& cfg, const CameraModel& camera, std::mt19937& rng) {
    const FramesConfig& f = *cfg.frames;
    const FrameReset& r = f.reset;
    const ResetConfig& table = cfg.reset;
    const auto pick = [&](const Range& range) {
        return std::round(std::uniform_real_distribution<double>(range.min, range.max)(rng) * 10) / 10;
    };
    for (int attempt = 0; attempt < 2000; ++attempt) {
        FrameLayout out;
        for (const auto& item : f.frames) {
            for (int i = 0; i < 50 && !out.frames.count(item.first); ++i) {
                const std::array<double, 3> p = {pick(r.x), pick(r.y), pick(r.yaw)};
                bool ok = true;
                for (const auto& c : corners(p, f.size, 0))
                    ok = ok && c[0] >= table.table_x.min + table.table_margin && c[0] <= table.table_x.max - table.table_margin &&
                         c[1] >= table.table_y.min + table.table_margin && c[1] <= table.table_y.max - table.table_margin &&
                         point_in_view(cfg, camera, {c[0], c[1], table.table_z + f.object_height});
                for (const auto& other : out.frames)
                    ok = ok && !overlap(corners(p, f.size, r.gap / 2), corners(other.second, f.size, r.gap / 2));
                if (ok) out.frames[item.first] = p;
            }
            if (!out.frames.count(item.first)) break;  // 이 배치로는 안 된다. 처음부터 다시
        }
        if (out.frames.size() != f.frames.size()) continue;
        std::vector<std::pair<std::string, std::string>> slots;
        for (const auto& frame : f.frames)
            for (const auto& slot : f.slots) slots.emplace_back(frame.first, slot.first);
        std::shuffle(slots.begin(), slots.end(), rng);
        for (const auto& object : r.objects) {
            out.objects[object.first] = slots.back();
            slots.pop_back();
        }
        return out;
    }
    return std::nullopt;
}
