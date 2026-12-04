// il2cpp_api.h —— 运行时 dlsym 版 il2cpp API，不写死任何 RVA，热更不失效
#ifndef IL2CPP_API_H
#define IL2CPP_API_H

#include <stdint.h>
#include <stddef.h>

typedef struct Il2CppDomain Il2CppDomain;
typedef struct Il2CppAssembly Il2CppAssembly;
typedef struct Il2CppImage Il2CppImage;
typedef struct Il2CppClass Il2CppClass;
typedef struct MethodInfo MethodInfo;
typedef struct Il2CppObject Il2CppObject;
typedef struct Il2CppString Il2CppString;
typedef struct Il2CppReflectionType Il2CppReflectionType;

typedef struct { float x, y, z; } Vec3;
typedef struct { float x, y, z; } Il2CppVector3;   // Unity Vector3 同布局
typedef struct { float x, y; } Il2CppVector2;
typedef struct { float m[16]; } Il2CppMatrix4x4;   // 列主序

extern Il2CppDomain*   (*fn_il2cpp_domain_get)(void);
extern Il2CppAssembly** (*fn_il2cpp_domain_get_assemblies)(const Il2CppDomain*, size_t*);
extern Il2CppImage*    (*fn_il2cpp_assembly_get_image)(const Il2CppAssembly*);
extern const char*     (*fn_il2cpp_image_get_name)(const Il2CppImage*);
extern Il2CppClass*    (*fn_il2cpp_class_from_name)(const Il2CppImage*, const char* ns, const char* name);
extern MethodInfo*     (*fn_il2cpp_class_get_method_from_name)(Il2CppClass*, const char* name, int argsCount);
extern const char*     (*fn_il2cpp_method_get_name)(const MethodInfo*);
extern int             (*fn_il2cpp_method_get_param_count)(const MethodInfo*);
extern Il2CppObject*   (*fn_il2cpp_runtime_invoke)(const MethodInfo*, void* obj, void** params, Il2CppObject** exc);
extern Il2CppObject*   (*fn_il2cpp_object_new)(Il2CppClass*);
extern Il2CppString*   (*fn_il2cpp_string_new)(const char*);
extern Il2CppClass*    (*fn_il2cpp_object_get_class)(Il2CppObject*);
extern void*           (*fn_il2cpp_thread_attach)(Il2CppDomain*);
extern void*           (*fn_il2cpp_thread_detach)(void*);
extern size_t          (*fn_il2cpp_field_get_offset)(void* field);
extern void*           (*fn_il2cpp_class_get_field_from_name)(Il2CppClass*, const char*);
extern Il2CppClass*    (*fn_il2cpp_class_get_parent)(Il2CppClass*);
extern const char*     (*fn_il2cpp_class_get_name)(Il2CppClass*);

// 解析 UnityFramework 里的 il2cpp_* 导出；返回 0 表示没能全拿到（Unity 还没 dlopen）
int il2cpp_api_init(void);

// 在全部 assembly 里按 (namespace, class) 找类型；任一为 NULL 视为通配
Il2CppClass* il2cpp_find_class(const char* ns, const char* name);

// 取 MethodInfo 的编译后入口地址（MethodInfo 首字段就是 methodPointer）
void* il2cpp_method_pointer(MethodInfo* mi);


// v5 追加：对象枚举相关
typedef struct Il2CppArray Il2CppArray;
extern const void*      (*fn_il2cpp_class_get_type)(Il2CppClass*);   // 元数据 Il2CppType*
extern Il2CppObject*    (*fn_il2cpp_type_get_object)(const void*);   // 元数据 → System.Type 托管对象
extern int32_t (*fn_il2cpp_array_length)(Il2CppArray*);
extern void (*fn_il2cpp_field_static_get_value)(void* field, void* value);

#endif