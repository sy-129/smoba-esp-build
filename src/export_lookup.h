// export_lookup.h —— 自己解析 Mach-O 导出表，全程不用 dlsym
#ifndef EXPORT_LOOKUP_H
#define EXPORT_LOOKUP_H

// 在镜像名含 imageSubstr 的镜像里找符号；imageSubstr 为 NULL 时扫全部镜像
void *esp_find_export(const char *imageSubstr, const char *symbol);

#endif
