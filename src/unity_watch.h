// unity_watch.h —— 事件驱动的 UnityFramework 加载门闸
//
// 为什么不用定时器 / 不用 _dyld_image_count 轮询：
//   smoba 主二进制里没有 LC_LOAD_DYLIB("UnityFramework")，
//   只有字符串 "/Frameworks/UnityFramework.framework" —— 说明它是运行时
//   自己 dlopen 出来的。dlopen 进行中，该镜像的 exports trie 还没建好，
//   这个时候任何对它的符号读取（dlsym 或自解析）都会 SIGSEGV。
//
// _dyld_register_func_for_add_image 的回调在镜像「已完整映射」之后才触发，
// 这是 dyld 官方保证的时机，比 wall-clock 猜 8 秒 / 12 秒可靠。

#ifndef UNITY_WATCH_H
#define UNITY_WATCH_H

// 安装回调（幂等）。若 UnityFramework 已在内存中，立即置位。
void esp_watch_install(void);

// 阻塞等待 UnityFramework 被加载，超时返回 0。
int  esp_wait_unity_loaded(int timeout_ms);

// 当前是否已加载（非阻塞）。
int  esp_unity_loaded(void);

#endif