// anti_detect.c —— tersafe 检测面清理（v4：彻底不碰 dlsym）
//
// v3 及之前的致命 bug（已从崩溃日志确认）：
//   fake_dlopen 内部调 dlsym(RTLD_DEFAULT,"dlopen") 取原始函数，
//   而 smoba 主线程正用 dlopen 加载 UnityFramework。
//   dlopen 过程中再进 dlsym → dyld 的 ExportsTrie 还是半初始化状态
//   → 直接 SIGSEGV（崩溃日志里 far=0x137，栈落在 mach_o::GenericTrie::find）。
//
// 因此 v4 的原则：**fake 函数内部一次 dlsym 都不做**。
//   需要转发的，一律走 syscall() 直通内核，绕开 dyld 符号解析。

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <dlfcn.h>
#include <sys/syscall.h>
#include <sys/types.h>
#include <sys/sysctl.h>
#include <mach/mach.h>
#include <Security/Security.h>

#include "fishhook/fishhook.h"

// Darwin arm64 系统调用号
#ifndef SYS_sysctl
#define SYS_sysctl 202
#endif
#ifndef SYS_access
#define SYS_access 33
#endif

// ── 1. ptrace：吞掉 PT_DENY_ATTACH，不做转发（无需 dlsym）
static int fake_ptrace(int request, pid_t pid, caddr_t addr, int data) {
    (void)pid; (void)addr; (void)data;
    if (request == 31) return 0;          // PT_DENY_ATTACH
    return 0;
}

// ── 2. sysctl：目标分支清零 P_TRACED，其余走 syscall 直通
static int fake_sysctl(int *name, u_int namelen, void *oldp, size_t *oldlenp,
                       void *newp, size_t newlen) {
    if (namelen == 4 && name && name[0] == CTL_KERN && name[1] == KERN_PROC
        && name[2] == KERN_PROC_PID) {
        if (oldp && oldlenp) {
            struct kinfo_proc *kp = (struct kinfo_proc *)oldp;
            memset(oldp, 0, *oldlenp);
            kp->kp_proc.p_flag = 0;       // 抹掉 P_TRACED / CS_DEBUGGED
        }
        return 0;
    }
    return (int)syscall(SYS_sysctl, name, namelen, oldp, oldlenp, newp, newlen);
}

// ── 3. access：屏蔽越狱路径探测，其余 syscall 直通
static int fake_access(const char *path, int mode) {
    if (path && (strstr(path, "/var/jb") || strstr(path, "/Library/MobileSubstrate")
                 || strstr(path, "libsubstrate") || strstr(path, "frida")))
        return -1;
    return (int)syscall(SYS_access, path, mode);
}

// ── 4. entitlement 校验：返回与包名一致的合法值
static CFTypeRef fake_SecTaskCopyValueForEntitlement(void *task, CFStringRef key,
                                                     CFErrorRef *error) {
    (void)task; (void)error;
    if (!key) return NULL;
    if (CFStringCompare(key, CFSTR("application-identifier"), 0) == kCFCompareEqualTo)
        return CFSTR("1586101358.com.tencent.smoba");
    if (CFStringCompare(key, CFSTR("com.apple.developer.team-identifier"), 0) == kCFCompareEqualTo)
        return CFSTR("1586101358");
    return CFSTR("1");
}

// ── 装载：只做四项，且全部无 dlsym ──────────────────────
// 刻意移除的三项（v3 有、v4 删）：
//   dlopen 探测   —— 内部 dlsym，正是崩溃元凶
//   getenv 清洗   —— 内部 dlsym；且我们走 LC_LOAD_DYLIB，不产生 DYLD_* 环境变量
//   dyld 镜像枚举 —— 内部 dlsym；收益低于风险
static int g_anti_installed = 0;

void anti_detect_install(void) {
    if (g_anti_installed) return;
    g_anti_installed = 1;

    struct rebinding rebinds[] = {
        { "ptrace",                         (void *)fake_ptrace,                          NULL },
        { "sysctl",                         (void *)fake_sysctl,                          NULL },
        { "access",                         (void *)fake_access,                          NULL },
        { "SecTaskCopyValueForEntitlement", (void *)fake_SecTaskCopyValueForEntitlement,  NULL },
    };
    rebind_symbols(rebinds, sizeof(rebinds) / sizeof(rebinds[0]));
    printf("[esp] anti-detect v4 生效（4 项，无 dlsym 递归）\n");
}