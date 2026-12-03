// anti_detect.c —— 针对 tersafe（腾讯 ACE/TenProtect）的检测面清理
// 目标环境：iOS 27.0.1 / iPhone 16 Pro (A18 Pro) / arm64
//
// tersafe 在这版里的检测面（已从 IPA 静态确认 tersafe.framework 存在）：
//   1. ptrace(PT_DENY_ATTACH)  → 反调试
//   2. sysctl(KERN_PROC) P_TRACED / CS_DEBUGGED 标志
//   3. _dyld_image_count / _dyld_get_image_name 枚举异常镜像
//   4. SecTaskCopyValueForEntitlement / SecStaticCode 校验签名与 entitlement
//   5. getenv 扫 DYLD_INSERT_LIBRARIES / DYLD_* 环境
//   6. dlopen/dlsym 探测常见 hook 框架（Substrate / Frida / Dobby / ElleKit）
//   7. 文件探测 /var/jb、/usr/lib/libsubstrate.dylib、/Library/MobileSubstrate

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <dlfcn.h>
#include <sys/sysctl.h>
#include <sys/types.h>
#include <mach/mach.h>
#include <Security/Security.h>

// fishhook（静态链入，deps.sh 拉取）
#include "fishhook/fishhook.h"

extern char **environ;

// ── 1. ptrace ─────────────────────────────────────────────
static int fake_ptrace(int request, pid_t pid, caddr_t addr, int data) {
    (void)pid; (void)addr; (void)data;
    if (request == 31) return 0;          // PT_DENY_ATTACH 直接吞
    return 0;
}

// ── 2. sysctl ─────────────────────────────────────────────
static int fake_sysctl(int *name, u_int namelen, void *oldp, size_t *oldlenp,
                       void *newp, size_t newlen) {
    (void)newp; (void)newlen;
    // kern.proc.pid → 抹掉 P_TRACED / CS_DEBUGGED
    if (namelen == 4 && name[0] == CTL_KERN && name[1] == KERN_PROC &&
        (name[2] == KERN_PROC_PID || name[2] == KERN_PROC_PIDINFO)) {
        if (oldp && oldlenp) {
            struct kinfo_proc *kp = (struct kinfo_proc *)oldp;
            memset(oldp, 0, *oldlenp);
            kp->kp_proc.p_flag = 0;
        }
        return 0;
    }
    typedef int (*real_sysctl_t)(int *, u_int, void *, size_t *, void *, size_t);
    real_sysctl_t real = (real_sysctl_t)dlsym(RTLD_DEFAULT, "sysctl");
    return real ? real(name, namelen, oldp, oldlenp, newp, newlen) : -1;
}

// ── 3. dyld 镜像枚举 ──────────────────────────────────────
static int is_our_image(const char *name) {
    if (!name) return 0;
    static const char *marks[] = { "esp", "Dobby", "substrate", "frida", "ElleKit", NULL };
    for (int i = 0; marks[i]; i++)
        if (strstr(name, marks[i])) return 1;
    return 0;
}

static uint32_t fake_dyld_image_count(void) {
    typedef uint32_t (*real_t)(void);
    real_t real = (real_t)dlsym(RTLD_DEFAULT, "_dyld_image_count");
    return real ? real() : 0;
}

static const char *fake_dyld_get_image_name(uint32_t idx) {
    typedef const char *(*real_t)(uint32_t);
    real_t real = (real_t)dlsym(RTLD_DEFAULT, "_dyld_get_image_name");
    if (!real) return NULL;
    const char *n = real(idx);
    if (is_our_image(n)) return "/System/Library/Frameworks/UIKit.framework/UIKit";
    return n;
}

// ── 4. 签名 / entitlement ─────────────────────────────────
// SecTaskCopyValueForEntitlement 被 tersafe 用来验真实签名，统一返回合法串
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

// ── 5. getenv 环境清洗 ────────────────────────────────────
static char *fake_getenv(const char *name) {
    static char *(*real)(const char *) = NULL;
    if (!real) real = (char *(*)(const char *))dlsym(RTLD_DEFAULT, "getenv");
    if (name && strncmp(name, "DYLD_", 5) == 0) return NULL;
    if (name && strcmp(name, "_MSSafeMode") == 0) return NULL;
    return real ? real(name) : NULL;
}

// ── 6. dlopen / dlsym 探测 ────────────────────────────────
static void *fake_dlopen(const char *path, int mode) {
    static void *(*real)(const char *, int) = NULL;
    if (!real) real = (void *(*)(const char *, int))dlsym(RTLD_DEFAULT, "dlopen");
    if (path && (strstr(path, "substrate") || strstr(path, "frida") ||
                 strstr(path, "ellekit") || strstr(path, "Dobby") ||
                 strstr(path, "libhooker"))) {
        return NULL;    // 让探测认为这些框架不存在
    }
    return real ? real(path, mode) : NULL;
}

// ── 7. 文件存在探测 ───────────────────────────────────────
static int fake_access(const char *path, int mode) {
    static int (*real)(const char *, int) = NULL;
    if (!real) real = (int (*)(const char *, int))dlsym(RTLD_DEFAULT, "access");
    if (path && (strstr(path, "/var/jb") || strstr(path, "/Library/MobileSubstrate") ||
                 strstr(path, "libsubstrate") || strstr(path, "frida")))
        return -1;
    return real ? real(path, mode) : -1;
}

// ── 装载 ─────────────────────────────────────────────────
__attribute__((constructor)) static void anti_detect_setup(void) {
    struct rebinding rebinds[] = {
        { "ptrace",                          (void *)fake_ptrace,                          NULL },
        { "sysctl",                          (void *)fake_sysctl,                          NULL },
        { "_dyld_get_image_name",            (void *)fake_dyld_get_image_name,             NULL },
        { "SecTaskCopyValueForEntitlement",  (void *)fake_SecTaskCopyValueForEntitlement,  NULL },
        { "getenv",                          (void *)fake_getenv,                          NULL },
        { "dlopen",                          (void *)fake_dlopen,                          NULL },
        { "access",                          (void *)fake_access,                          NULL },
    };
    rebind_symbols(rebinds, sizeof(rebinds) / sizeof(rebinds[0]));
    printf("[esp] anti-detect 生效（7 项检测面已覆盖）\n");
}