// 실행기(main)와 생성된 so 사이의 약속. C 형식만 쓴다.
// 실행기는 아래 함수 목록을 채워 so 의 run() 에 넘긴다. so 는 ROS2 나 두산 라이브러리를 링크하지 않는다.
// 항목을 바꾸거나 더하면 MOTION_ABI_VERSION 을 올린다.
#ifndef MOTION_ABI_H
#define MOTION_ABI_H

#define MOTION_ABI_VERSION 2

#ifdef _WIN32
#define MOTION_EXPORT __declspec(dllexport)
#else
#define MOTION_EXPORT __attribute__((visibility("default")))
#endif

extern "C" {

// 모든 함수는 동작이 끝난 뒤 돌아오고, 성공하면 0, 실패하면 0 이 아닌 값을 돌려준다.
struct MotionApi {
    int version;  // MOTION_ABI_VERSION
    void* ctx;    // 실행기가 쓰는 값. so 는 각 함수의 첫 인자로 그대로 돌려준다

    // 관절 이동. joint[6]: deg, vel: deg/s, acc: deg/s^2
    int (*movej)(void* ctx, const double* joint, double vel, double acc);
    // 직선 이동. pose[6]: 로봇 베이스 기준 손끝(tip) x, y, z [mm], a, b, c [deg, ZYZ].
    // 손끝 → 플랜지 변환(tcp_offset_z)은 실행기가 한다. vel: mm/s, acc: mm/s^2
    int (*movel)(void* ctx, const double* pose, double vel, double acc);
    // 그리퍼. close 가 0 이면 열기, 1 이면 닫기
    int (*gripper)(void* ctx, int close);
    // 이름으로 좌표 조회. pose[4]: 로봇 베이스 기준 손끝 x, y, z [mm], 그리퍼의 회전각 yaw [deg].
    // z 는 물체면 집을 때, 놓을 위치면 놓을 때의 손끝 높이. yaw 는 -90~90, 돌릴 필요가 없으면 0. 없는 이름이면 실패
    int (*locate)(void* ctx, const char* name, double* pose);
    // 기록 남기기
    void (*log)(void* ctx, const char* text);
};

// so 가 내보내는 유일한 함수 "run" 의 형식. 0: 끝까지 수행, 1: 동작 실패로 중단, 2: 버전 불일치
typedef int (*MotionRunFn)(const struct MotionApi* api);

}  // extern "C"

#endif
