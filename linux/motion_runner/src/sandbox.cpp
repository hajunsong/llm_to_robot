#include "sandbox.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/audit.h>
#include <linux/filter.h>
#include <linux/landlock.h>
#include <linux/seccomp.h>
#include <stddef.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <vector>

namespace {

bool allow_read(int ruleset, const char* path) {
    const int fd = open(path, O_PATH | O_CLOEXEC);
    if (fd < 0) return false;
    struct stat st;
    fstat(fd, &st);
    landlock_path_beneath_attr rule{};
    rule.parent_fd = fd;
    rule.allowed_access = LANDLOCK_ACCESS_FS_READ_FILE;
    if (S_ISDIR(st.st_mode)) rule.allowed_access |= LANDLOCK_ACCESS_FS_READ_DIR;
    const bool ok = syscall(SYS_landlock_add_rule, ruleset, LANDLOCK_RULE_PATH_BENEATH, &rule, 0) == 0;
    close(fd);
    return ok;
}

bool limit_files(const char* so_path) {
    landlock_ruleset_attr attr{};
    attr.handled_access_fs = (LANDLOCK_ACCESS_FS_MAKE_SYM << 1) - 1;  // ABI 1 의 모든 파일 접근
    const int ruleset = syscall(SYS_landlock_create_ruleset, &attr, sizeof attr, 0);
    if (ruleset < 0) return false;
    const bool ok = allow_read(ruleset, "/usr") && allow_read(ruleset, "/etc/ld.so.cache") &&
                    allow_read(ruleset, so_path) && syscall(SYS_landlock_restrict_self, ruleset, 0) == 0;
    close(ruleset);
    return ok;
}

// 허용한 시스템 호출만 남기고 나머지는 EPERM
bool limit_syscalls() {
    const int allowed[] = {
        SYS_read,     SYS_write,    SYS_writev,    SYS_pread64,       SYS_lseek,      SYS_openat,
        SYS_close,    SYS_fstat,    SYS_newfstatat, SYS_mmap,         SYS_mprotect,   SYS_munmap,
        SYS_mremap,   SYS_madvise,  SYS_brk,       SYS_futex,         SYS_sendto,     SYS_recvfrom,
        SYS_exit,     SYS_exit_group, SYS_rt_sigreturn, SYS_rt_sigprocmask, SYS_rt_sigaction, SYS_getpid,
        SYS_gettid,   SYS_getrandom, SYS_clock_gettime, SYS_clock_nanosleep, SYS_nanosleep, SYS_sched_yield};
    std::vector<sock_filter> f;
    const auto load = [&](size_t offset) { f.push_back(BPF_STMT(BPF_LD | BPF_W | BPF_ABS, (unsigned)offset)); };
    const auto ret = [&](unsigned v) { f.push_back(BPF_STMT(BPF_RET | BPF_K, v)); };
    load(offsetof(seccomp_data, arch));
    f.push_back(BPF_JUMP(BPF_JMP | BPF_JEQ | BPF_K, AUDIT_ARCH_X86_64, 1, 0));
    ret(SECCOMP_RET_KILL_PROCESS);
    load(offsetof(seccomp_data, nr));
    for (int nr : allowed) {
        f.push_back(BPF_JUMP(BPF_JMP | BPF_JEQ | BPF_K, (unsigned)nr, 0, 1));
        ret(SECCOMP_RET_ALLOW);
    }
    // abort() 가 쓰는 tgkill 은 자기 자신에게만
    f.push_back(BPF_JUMP(BPF_JMP | BPF_JEQ | BPF_K, SYS_tgkill, 0, 3));
    load(offsetof(seccomp_data, args[0]));
    f.push_back(BPF_JUMP(BPF_JMP | BPF_JEQ | BPF_K, (unsigned)getpid(), 0, 1));
    ret(SECCOMP_RET_ALLOW);
    ret(SECCOMP_RET_ERRNO | EPERM);
    const sock_fprog prog{(unsigned short)f.size(), f.data()};
    return prctl(PR_SET_SECCOMP, SECCOMP_MODE_FILTER, &prog) == 0;
}

}  // namespace

bool enter_sandbox(const char* so_path) {
    const rlimit memory{1ul << 30, 1ul << 30};
    return setrlimit(RLIMIT_AS, &memory) == 0 && prctl(PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0) == 0 &&
           limit_files(so_path) && limit_syscalls();
}
