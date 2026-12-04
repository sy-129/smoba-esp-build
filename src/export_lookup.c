// export_lookup.c —— 直接读 Mach-O 的 exports trie
//
// 为什么不用 dlsym：
//   smoba 主线程在 dlopen(UnityFramework) 的过程中，dyld 的 exports trie
//   处于半初始化状态。这时候任何线程进 dlsym(RTLD_DEFAULT,…) 都会让 dyld
//   再走一遍 mach_o::ExportsTrie::find，读到还没写好的节点 → SIGSEGV。
//   崩溃日志里 far=0x137 / 栈落在 ExportsTrie 就是这个。
//
// 我们改成「镜像已经在内存里，就自己按格式把导出表读出来」：
//   纯内存读 + 边界检查，不碰 dyld 的锁，任何时刻都安全。

#include "export_lookup.h"
#include <mach-o/loader.h>
#include <mach-o/dyld.h>
#include <stdint.h>
#include <string.h>
#include <mach/mach.h>
#include <mach/mach_vm.h>
#include <mach/vm_region.h>

static const uint8_t *g_trie;
static size_t         g_trieLen;
static uintptr_t      g_imgBase;

static uint64_t read_uleb(const uint8_t **p, const uint8_t *end) {
    uint64_t v = 0;
    int shift = 0;
    while (*p < end) {
        uint8_t b = *(*p)++;
        v |= (uint64_t)(b & 0x7f) << shift;
        if (!(b & 0x80)) break;
        shift += 7;
        if (shift > 63) break;
    }
    return v;
}


// v24：动内存之前先问内核这段区间在不在、可不可读。
// SIGBUS 就是这么来的：导出表指针落进了未映射的页（unused __TEXT 空洞）。
static int range_readable(uintptr_t start, size_t len) {
    if (!len) return 0;
    uintptr_t want = start + len;
    if (want < start) return 0;
    vm_address_t addr = (vm_address_t)start;
    while (addr < want) {
        vm_size_t sz = 0;
        vm_region_basic_info_data_64_t bi;
        mach_msg_type_number_t cnt = VM_REGION_BASIC_INFO_COUNT_64;
        mach_port_t obj = MACH_PORT_NULL;
        kern_return_t kr = vm_region_64(mach_task_self(), &addr, &sz,
                                        VM_REGION_BASIC_INFO_64,
                                        (vm_region_info_t)&bi, &cnt, &obj);
        if (kr != KERN_SUCCESS || sz == 0) return 0;
        if (!(bi.protection & VM_PROT_READ)) return 0;
        if (addr + sz <= addr) return 0;
        addr += sz;
    }
    return 1;
}

static int g_steps;

static void *trie_walk(uint32_t nodeOff, char *acc, size_t accLen,
                       const char *target, size_t targetLen, int depth) {
    // 三道刹车：深度、步数、偏移。任何一道触发就放弃这个分支，
    // 绝不再出现「递归一路沉到栈保护页」那种崩溃。
    if (depth > 128) return NULL;
    if (++g_steps > 400000) return NULL;
    if (nodeOff >= g_trieLen) return NULL;

    const uint8_t *p = g_trie + nodeOff;
    const uint8_t *end = g_trie + g_trieLen;

    uint64_t termSize = read_uleb(&p, end);
    if (termSize > (uint64_t)(end - p)) return NULL;
    const uint8_t *termEnd = p + termSize;

    if (termSize > 0) {
        const uint8_t *tp = p;
        uint64_t flags = read_uleb(&tp, termEnd);
        uint64_t addr = 0;
        int reexport = (flags & 0x08) != 0;
        int stub     = (flags & 0x10) != 0;
        if (!reexport) addr = read_uleb(&tp, termEnd);
        if (!reexport && !stub && accLen == targetLen && memcmp(acc, target, targetLen) == 0)
            return (void *)(g_imgBase + (uintptr_t)addr);
    }

    p = termEnd;
    if (p >= end) return NULL;
    uint8_t childCount = *p++;
    for (int i = 0; i < childCount; i++) {
        size_t nl = 0;
        while (p < end && *p != 0 && accLen + nl < 4090) { acc[accLen + nl] = (char)*p; p++; nl++; }
        if (p >= end) return NULL;
        p++;                                  // 跳过结尾 0
        uint64_t child = read_uleb(&p, end);

        size_t newLen = accLen + nl;
        // 精确前缀剪枝：累积名必须是被查名字的前缀，一旦长过目标就整支放弃。
        // 老代码只比较 min(长度)，累积名越过目标后仍然往下走，遇到畸形 trie 就无限下沉。
        if (newLen > targetLen) continue;
        acc[newLen] = 0;
        if (newLen && memcmp(acc, target, newLen) != 0) continue;

        void *r = trie_walk((uint32_t)child, acc, newLen, target, targetLen, depth + 1);
        if (r) return r;
    }
    return NULL;
}

void *esp_find_export(const char *imageSubstr, const char *symbol) {
    if (!symbol) return NULL;
    uint32_t count = _dyld_image_count();
    for (uint32_t i = 0; i < count; i++) {
        const char *nm = _dyld_get_image_name(i);
        if (!nm) continue;
        if (imageSubstr) {
            if (!strstr(nm, imageSubstr)) continue;
        } else {
            // 只扫「装进 App 包里」的镜像。
            // 系统库全在 dyld shared cache 里，那些镜像的 __LINKEDIT 是 cache 内偏移，
            // 用 vmaddr - fileoff 换算会指到未映射内存 —— 直接 SIGSEGV。
            if (!strstr(nm, "/Bundle/Application/")) continue;
            if (!strstr(nm, "UnityFramework") && !strstr(nm, "smoba")) continue;
        }

        const struct mach_header_64 *mh = (const struct mach_header_64 *)_dyld_get_image_header(i);
        if (!mh || mh->magic != MH_MAGIC_64) continue;
        intptr_t slide = _dyld_get_image_vmaddr_slide(i);

        uint64_t segVm = 0, segOff = 0;
        int haveSeg = 0, haveExp = 0;
        uint32_t expOff = 0, expSize = 0;

        const uint8_t *c = (const uint8_t *)(mh + 1);
        for (uint32_t k = 0; k < mh->ncmds; k++) {
            const struct load_command *lc = (const struct load_command *)c;
            if (lc->cmdsize == 0) break;
            if (lc->cmd == LC_SEGMENT_64) {
                const struct segment_command_64 *sg = (const struct segment_command_64 *)lc;
                if (strcmp(sg->segname, "__LINKEDIT") == 0) {
                    segVm = sg->vmaddr; segOff = sg->fileoff; haveSeg = 1;
                }
            } else if (lc->cmd == LC_DYLD_INFO_ONLY || lc->cmd == LC_DYLD_INFO) {
                const struct dyld_info_command *di = (const struct dyld_info_command *)lc;
                if (di->export_size) { expOff = di->export_off; expSize = di->export_size; haveExp = 1; }
            } else if (lc->cmd == LC_DYLD_EXPORTS_TRIE) {
                const struct linkedit_data_command *ld = (const struct linkedit_data_command *)lc;
                if (ld->datasize) { expOff = ld->dataoff; expSize = ld->datasize; haveExp = 1; }
            }
            c += lc->cmdsize;
        }
        if (!haveSeg || !haveExp || expSize < 2) continue;

        uintptr_t base = (uintptr_t)mh + (uintptr_t)slide;
        const uint8_t *cand = (const uint8_t *)(base + (uintptr_t)segVm - (uintptr_t)segOff) + expOff;
        if (!range_readable((uintptr_t)cand, expSize)) continue;   // 未映射/不可读就跳过，绝不硬读
        g_trie = cand;
        g_trieLen = expSize;
        g_imgBase = base;

        char acc[4096];
        memset(acc, 0, sizeof(acc));
        g_steps = 0;
        void *r = trie_walk(0, acc, 0, symbol, strlen(symbol), 0);
        if (r) return r;
    }
    return NULL;
}
