// il2cpp_api.mm —— 导出表绑定实现（不用 dlsym）
#include "il2cpp_api.h"
#include <dlfcn.h>
#include <string.h>
#include <stdio.h>
#include "export_lookup.h"

Il2CppDomain*   (*fn_il2cpp_domain_get)(void) = NULL;
Il2CppAssembly** (*fn_il2cpp_domain_get_assemblies)(const Il2CppDomain*, size_t*) = NULL;
Il2CppImage*    (*fn_il2cpp_assembly_get_image)(const Il2CppAssembly*) = NULL;
const char*     (*fn_il2cpp_image_get_name)(const Il2CppImage*) = NULL;
Il2CppClass*    (*fn_il2cpp_class_from_name)(const Il2CppImage*, const char*, const char*) = NULL;
MethodInfo*     (*fn_il2cpp_class_get_method_from_name)(Il2CppClass*, const char*, int) = NULL;
const char*     (*fn_il2cpp_method_get_name)(const MethodInfo*) = NULL;
int             (*fn_il2cpp_method_get_param_count)(const MethodInfo*) = NULL;
Il2CppObject*   (*fn_il2cpp_runtime_invoke)(const MethodInfo*, void*, void**, Il2CppObject**) = NULL;
Il2CppObject*   (*fn_il2cpp_object_new)(Il2CppClass*) = NULL;
Il2CppString*   (*fn_il2cpp_string_new)(const char*) = NULL;
Il2CppClass*    (*fn_il2cpp_object_get_class)(Il2CppObject*) = NULL;
void*           (*fn_il2cpp_thread_attach)(Il2CppDomain*) = NULL;
void*           (*fn_il2cpp_thread_detach)(void*) = NULL;
size_t          (*fn_il2cpp_field_get_offset)(void*) = NULL;
void*           (*fn_il2cpp_class_get_field_from_name)(Il2CppClass*, const char*) = NULL;
Il2CppClass*    (*fn_il2cpp_class_get_parent)(Il2CppClass*) = NULL;
const void*      (*fn_il2cpp_class_get_type)(Il2CppClass*) = NULL;
Il2CppObject*    (*fn_il2cpp_type_get_object)(const void*) = NULL;
int32_t (*fn_il2cpp_array_length)(Il2CppArray*) = NULL;
void (*fn_il2cpp_field_static_get_value)(void* field, void* value) = NULL;

const char*     (*fn_il2cpp_class_get_name)(Il2CppClass*) = NULL;

// 先从 UnityFramework 的导出表里取；取不到再扫全部镜像。
// 全程不调 dlsym / dlopen —— 这是 v3 崩在 ExportsTrie 的根因。
static void *bind_sym(const char *name) {
    // Mach-O 里 C 函数的导出名带下划线：_il2cpp_domain_get
    char u[256];
    snprintf(u, sizeof(u), "_%s", name);
    void *p = esp_find_export("UnityFramework", u);
    if (!p) p = esp_find_export(NULL, u);
    if (!p) p = esp_find_export("UnityFramework", name);   // 万一哪天符号不带前缀
    return p;
}

#define BIND(sym) do { \
    *(void**)&fn_##sym = bind_sym(#sym); \
    if (!fn_##sym) { missing++; miss = #sym; } \
} while (0)

int il2cpp_api_init(void) {
    int missing = 0; const char* miss = NULL;

    // v5：枚举对象用，缺了不算致命
    *(void**)&fn_il2cpp_class_get_type = bind_sym("il2cpp_class_get_type");
    *(void**)&fn_il2cpp_type_get_object = bind_sym("il2cpp_type_get_object");
    *(void**)&fn_il2cpp_array_length = bind_sym("il2cpp_array_length");
    *(void**)&fn_il2cpp_field_static_get_value = bind_sym("il2cpp_field_static_get_value");

    BIND(il2cpp_domain_get);
    BIND(il2cpp_domain_get_assemblies);
    BIND(il2cpp_assembly_get_image);
    BIND(il2cpp_image_get_name);
    BIND(il2cpp_class_from_name);
    BIND(il2cpp_class_get_method_from_name);
    BIND(il2cpp_method_get_name);
    BIND(il2cpp_method_get_param_count);
    BIND(il2cpp_runtime_invoke);
    BIND(il2cpp_object_new);
    BIND(il2cpp_string_new);
    BIND(il2cpp_object_get_class);
    BIND(il2cpp_thread_attach);
    BIND(il2cpp_field_get_offset);
    BIND(il2cpp_class_get_field_from_name);
    BIND(il2cpp_class_get_parent);
    BIND(il2cpp_class_get_name);
    // v5 追加
    // thread_detach 可缺，Unity 有的版本没导
    *(void**)&fn_il2cpp_thread_detach = bind_sym("il2cpp_thread_detach");

    if (missing) { printf("[esp] il2cpp 缺符号: %s\n", miss); return 0; }
    return 1;
}

Il2CppClass* il2cpp_find_class(const char* ns, const char* name) {
    if (!fn_il2cpp_domain_get_assemblies || !fn_il2cpp_assembly_get_image) return NULL;
    Il2CppDomain* dom = fn_il2cpp_domain_get();
    if (!dom) return NULL;
    size_t n = 0;
    Il2CppAssembly** asms = fn_il2cpp_domain_get_assemblies(dom, &n);
    if (!asms) return NULL;
    for (size_t i = 0; i < n; i++) {
        Il2CppImage* img = fn_il2cpp_assembly_get_image(asms[i]);
        if (!img) continue;
        Il2CppClass* k = fn_il2cpp_class_from_name(img, ns, name);
        if (k) return k;
    }
    return NULL;
}

void* il2cpp_method_pointer(MethodInfo* mi) {
    if (!mi) return NULL;
    // Il2CppMethodInfo 首字段即 Il2CppMethodPointer
    return *(void**)mi;
}