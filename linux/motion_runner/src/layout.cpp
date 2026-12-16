#include "layout.h"

#include <algorithm>
#include <cmath>

#include "scene.h"

bool in_view(const Config& cfg, const CameraModel& camera, double x, double y, double size) {
    constexpr double kEdge = 8;  // 화면 끝에서 띄우는 거리 [px]
    std::array<double, 6> rad;
    for (int i = 0; i < 6; ++i) rad[i] = cfg.observe[i] * M_PI / 180;
    const ArmPose arm = arm_pose(rad);
    const std::array<double, 3> eye = arm.at(cfg.camera_in_link5);
    const double half = size / 2;
    for (double dx : {-half, half})
        for (double dy : {-half, half})
            for (double z : {cfg.reset.table_z, cfg.reset.table_z + cfg.reset.item_height}) {
                const double d[3] = {x + dx - eye[0], y + dy - eye[1], z - eye[2]};
                double c[3];  // link_5 기준 방향
                for (int i = 0; i < 3; ++i) c[i] = arm.rot[0][i] * d[0] + arm.rot[1][i] * d[1] + arm.rot[2][i] * d[2];
                // 영상 오른쪽 = +z, 아래 = -x, 앞 = -y
                const double depth = -c[1];
                if (!(depth > 0)) return false;
                const double u = camera.cx + camera.fx * c[2] / depth, v = camera.cy - camera.fy * c[0] / depth;
                if (!(u >= kEdge && u <= camera.width - kEdge && v >= kEdge && v <= camera.height - kEdge)) return false;
            }
    return true;
}

std::optional<Layout> random_layout(const Config& cfg, const CameraModel& camera, std::mt19937& rng) {
    const ResetConfig& r = cfg.reset;
    const auto overlap = [](const Range& a, const Range& b, double edge) {
        return Range{std::max(a.min, b.min + edge), std::min(a.max, b.max - edge)};
    };
    for (int attempt = 0; attempt < 100; ++attempt) {
        Layout out;
        for (const ResetItem& item : r.items) {
            const double edge = item.size / 2 + r.table_margin;
            const Range x = overlap(cfg.limits.x, r.table_x, edge), y = overlap(cfg.limits.y, r.table_y, edge);
            if (!(x.min < x.max && y.min < y.max)) return std::nullopt;
            std::uniform_real_distribution<double> pick_x(x.min, x.max), pick_y(y.min, y.max);
            for (int i = 0; i < 200 && !out.count(item.name); ++i) {
                const std::array<double, 2> p = {std::round(pick_x(rng)), std::round(pick_y(rng))};
                // x 나 y 한쪽으로만 충분히 떨어져 있으면 된다
                const bool apart = std::all_of(r.items.begin(), r.items.end(), [&](const ResetItem& other) {
                    const auto it = out.find(other.name);
                    if (it == out.end()) return true;
                    const double gap = item.hole() || other.hole() ? r.hole_gap : r.cube_gap;
                    return std::max(std::abs(p[0] - it->second[0]), std::abs(p[1] - it->second[1])) >= gap;
                });
                if (apart && in_view(cfg, camera, p[0], p[1], item.size)) out[item.name] = p;
            }
            if (!out.count(item.name)) break;  // 이 배치로는 안 된다. 처음부터 다시
        }
        if (out.size() == r.items.size()) return out;
    }
    return std::nullopt;
}
