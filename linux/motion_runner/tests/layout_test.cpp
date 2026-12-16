// 무작위 자리 고르기 시험: 관찰 자세마다 여러 번 뽑아 조건을 따로 계산해 확인한다
// 사용: layout_test objects.yaml runner.yaml
#include <cmath>
#include <cstdio>

#include "layout.h"
#include "scene.h"

int main(int argc, char** argv) {
    if (argc != 3) return 2;
    Config cfg = load_config(argv[1], argv[2]);
    const CameraModel camera{617.159, 617.159, 320, 240, 640, 480};
    std::mt19937 rng(1);
    int fails = 0;
    const struct {
        std::array<double, 6> observe;
        bool possible;
    } cases[] = {{{0, -22, 66, 0, 114, 90}, true},
                 {{8.66, -22, 66, 0, 114, 90}, true},
                 {{0, 0, 90, 0, 90, 90}, true},
                 {{180, -22, 66, 0, 114, 90}, false}};  // 테이블이 안 보인다
    for (const auto& c : cases) {
        cfg.observe = c.observe;
        int made = 0, bad = 0;
        Range x{1e9, -1e9}, y{1e9, -1e9};
        for (int i = 0; i < 500; ++i) {
            const auto layout = random_layout(cfg, camera, rng);
            if (!layout) continue;
            ++made;
            for (const auto& [name, p] : *layout) {
                x = {std::min(x.min, p[0]), std::max(x.max, p[0])};
                y = {std::min(y.min, p[1]), std::max(y.max, p[1])};
                const auto hole = [](const std::string& n) { return n.find("_hole") != std::string::npos; };
                const double half = hole(name) ? 60 : 20;
                bool ok = p[0] - half >= 370 && p[0] + half <= 930 && p[0] <= 900 && std::abs(p[1]) + half <= 430 &&
                          in_view(cfg, camera, p[0], p[1], 2 * half);
                for (const auto& [other, q] : *layout) {
                    const double gap = hole(name) || hole(other) ? 150 : 110;
                    if (other != name) ok = ok && (std::abs(p[0] - q[0]) >= gap || std::abs(p[1] - q[1]) >= gap);
                }
                bad += !ok;
            }
            if (layout->size() != 5) ++bad;
        }
        const bool pass = bad == 0 && (c.possible ? made == 500 : made == 0);
        fails += !pass;
        std::printf("%s observe [%g %g %g %g %g %g]: %d/500, x %g~%g, y %g~%g, 조건 위반 %d\n", pass ? "PASS" : "FAIL",
                    c.observe[0], c.observe[1], c.observe[2], c.observe[3], c.observe[4], c.observe[5], made, x.min, x.max,
                    y.min, y.max, bad);
    }
    return fails != 0;
}
