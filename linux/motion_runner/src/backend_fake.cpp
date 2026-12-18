// 로봇 없이 동작을 흉내만 낸다. movel 의 z 가 정확히 599 면 실패를 돌려준다 (시험용).
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <thread>

#include "backend.h"

namespace {

class FakeBackend : public Backend {
public:
    explicit FakeBackend(double move_time) : move_time_(move_time) {}
    int movej(const double* j, double, double, const KeepGoing& ok) override {
        const double home[3] = {559, 34.5, 495};
        std::copy(home, home + 3, tip_);
        if (const int r = wait(ok)) return r;
        std::copy(j, j + 6, joints_);
        return 0;
    }
    int movel(const double* p, double, double, const KeepGoing& ok) override {
        if (p[2] == 599) {
            error = "가짜 로봇의 실패";
            return 1;
        }
        std::copy(p, p + 3, tip_);
        return wait(ok);
    }
    int gripper(int, const KeepGoing& ok) override { return wait(ok); }
    int lift(double dz, const KeepGoing& ok) override {
        tip_[2] += dz;
        return wait(ok);
    }
    bool tip(double* xyz) override {
        std::copy(tip_, tip_ + 3, xyz);
        return true;
    }
    bool stop() override {
        std::printf("STOP\n");
        return true;
    }
    bool joints(double* deg) override {
        std::copy(joints_, joints_ + 6, deg);
        return true;
    }
    bool jog_start(int axis, int reference, double speed) override {
        std::printf("JOG axis=%d reference=%d speed=%g\n", axis, reference, speed);
        return true;
    }

private:
    int wait(const KeepGoing& ok) {
        const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(move_time_);
        while (std::chrono::steady_clock::now() < end) {
            if (!ok()) return -1;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return 0;
    }
    double move_time_;
    double tip_[3] = {0, 0, 1000};
    double joints_[6] = {0, 0, 0, 0, 0, 0};
};

}  // namespace

std::unique_ptr<Backend> make_fake_backend(double move_time) { return std::make_unique<FakeBackend>(move_time); }
