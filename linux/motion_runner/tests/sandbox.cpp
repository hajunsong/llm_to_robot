// 자식 프로세스가 파일, 네트워크, 새 프로세스, 다른 프로세스에 손대지 못하는지 확인한다
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cstdlib>

#include "motion.h"

static void must_fail(bool failed, const char* what) {
    if (!failed) throw std::runtime_error(std::string("막히지 않음: ") + what);
}

void motion(Robot& robot, Gripper&, Cam&) {
    must_fail(open("/etc/passwd", O_RDONLY) < 0, "파일 읽기");
    must_fail(open("/tmp/motion_sandbox_test", O_WRONLY | O_CREAT, 0644) < 0, "파일 쓰기");
    must_fail(socket(AF_INET, SOCK_DGRAM, 0) < 0, "네트워크");
    must_fail(fork() < 0, "새 프로세스");
    must_fail(system("true") != 0, "명령 실행");
    must_fail(kill(getppid(), 0) < 0, "main 에 신호 보내기");
    must_fail(malloc(2ul << 30) == nullptr, "메모리 2GB");
    struct stat st;
    for (int fd = 4; fd < 1024; ++fd) must_fail(fstat(fd, &st) < 0, "실행기가 열어 둔 파일이나 소켓");
    robot.movej(posj(0, 0, 90, 0, 90, 0), 60, 60);
}
