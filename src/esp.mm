// esp.mm —— 王者荣耀 12.1.1.1 / iOS 27.0.1 / iPhone 16 Pro · 全图透视（只读）
//
// 最终版设计（每一处都针对前面踩过的坑）：
//   ① 视图不再新建 UIWindow —— 直接挂进游戏自己的 keyWindow，
//      在 iOS 26/27 上必然可见（前面几版窗口不显示就是栽在 scene 上）
//   ② 数据源三链路冗余：
//        a) Transform 全量枚举 + 自读相机矩阵投影   ← 不依赖任何游戏类名/字段名
//        b) WorldToScreenPoint 拦截（Dobby 可用时）  ← 引擎核心路径
//        c) Actor 组件枚举（候选类命中时）           ← 最精确
//      任意一条通就有框
//   ③ 就绪门闸三层：Unity 视图出现 → domain 非空 → Camera 类与方法到手
//   ④ 零写内存：全程只读 + 自绘
//   ⑤ 触摸透传：只有小球和面板接收事件，其余全部落到游戏

#import <UIKit/UIKit.h>
#import <Foundation/Foundation.h>
#import <QuartzCore/QuartzCore.h>
#import <AudioToolbox/AudioToolbox.h>
#import <objc/runtime.h>
#include <pthread.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <unistd.h>
#include <dlfcn.h>
#include <mach-o/dyld.h>

#include "il2cpp_api.h"

extern void anti_detect_install(void);

// ───────────── 参数 ─────────────
#define ESP_SAMPLE_HZ     10
#define ESP_DRAW_FPS      60
#define ESP_MAX_POINTS    420        // 世界坐标点上限
#define ESP_MAX_BOXES     64
#define ESP_MAX_ARROWS    48
#define ESP_BUILD         "v24-mapguard"
#define ESP_NO_UI         1          // 1 = 不建球/面板，屏幕上零界面、零遮挡、零吞触摸
#define ESP_NO_PARSE      0          // 0 = 正常解析
#define ESP_NO_ANTIDETECT 1          // 1 = 不装 anti_detect（它给 access/sysctl 挂钩，正撞资源导出）

// ───────────── 状态 ─────────────
typedef struct { Vec3 pos, vel; uint64_t t; int valid, used; } Track;

static Track           g_tr[ESP_MAX_POINTS];
static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;

static Il2CppClass *g_clsCamera = NULL, *g_clsComponent = NULL, *g_clsTransform = NULL;
static void        *g_camObj = NULL;
static MethodInfo  *g_miGetMain = NULL, *g_miW2S = NULL;
static MethodInfo  *g_miGetTransform = NULL, *g_miGetPosition = NULL;
static MethodInfo  *g_miFind = NULL;         // Object::FindObjectsOfType
static MethodInfo  *g_miFindAll = NULL;      // Object::FindObjectsOfTypeAll（兜底）
static Il2CppClass *g_tfClass = NULL;        // UnityEngine.Transform

// v17：相机矩阵改走属性 getter（get_worldToCameraMatrix / get_projectionMatrix）
static MethodInfo  *g_miW2CMat = NULL, *g_miProjMat = NULL;
static MethodInfo  *g_miDepth = NULL, *g_miPixW = NULL, *g_miOrtho = NULL;
static int          g_vpOk = 0;              // 上一次 camera_vp 是否真的拿到有效矩阵
static int          g_vpGetter = 0;          // 1 = 属性 getter 拿到（最可靠）
static int          g_firstDraw = 0;         // 首帧出框时振动一次

static size_t g_offW2C = (size_t)-1, g_offProj = (size_t)-1;   // 相机矩阵字段
static size_t g_offCachedPtr = (size_t)-1;                     // UnityEngine.Object.m_CachedPtr
static int    g_camFromFind = 0;                               // 相机来自枚举
static int    g_autoEnabled = 0;                               // 已自动开过一次

static volatile int g_ready = 0;
static volatile int g_espEnabled = ESP_NO_UI;  // 零界面版默认开，没有开关要按
static volatile float g_alpha = 0.85f;
static volatile float g_maxDist = 1500.0f;   // 只画这个距离内

static int g_maxBoxes = ESP_MAX_BOXES;
static volatile int g_thermalLow = 0;

static void esp_try_parse(void);   // 前置声明：菜单开关里会调
static void esp_pulse(int n);      // 前置声明：首帧出框时用
static uint64_t g_loadTime = 0;   // dylib 加载时刻
static Il2CppObject *invoke0(MethodInfo *mi, void *self);   // 前置声明
static void esp_relayout(void);    // 前置声明：菜单装配后会调
static int  unity_view_ready(void); // 前置声明：解析前的硬判据
static int  g_ballManual = 0;      // 用户拖过球就不再自动摆位
// Unity 的 Destroy 只把 m_CachedPtr 置 0，C# 对象指针还在。
// 不检查就调用 = 访问已释放的 native 对象 = 崩溃（第二次开开关闪退就是这个）
static int obj_alive(void *o) {
    if (!o) return 0;
    if (g_offCachedPtr == (size_t)-1) return 1;
    return *(void **)((uint8_t *)o + g_offCachedPtr) != NULL;
}

static uint64_t now_ms(void) { return (uint64_t)(CACurrentMediaTime() * 1000.0); }

// ───────────── 矩阵 ─────────────
typedef struct { float m[16]; } Mat4;        // Unity 列主序

static void mat4_mul(const Mat4 *a, const Mat4 *b, Mat4 *r) {
    for (int c = 0; c < 4; c++)
        for (int rw = 0; rw < 4; rw++) {
            float s = 0;
            for (int k = 0; k < 4; k++) s += a->m[k * 4 + rw] * b->m[c * 4 + k];
            r->m[c * 4 + rw] = s;
        }
}

// 用世界坐标 + VP 矩阵投影到 UIKit 坐标（已翻转 Y）
static int project_vp(const Mat4 *VP, Vec3 w, CGPoint *out, CGSize px) {
    float x = VP->m[0] * w.x + VP->m[4] * w.y + VP->m[8]  * w.z + VP->m[12];
    float y = VP->m[1] * w.x + VP->m[5] * w.y + VP->m[9]  * w.z + VP->m[13];
    float wc= VP->m[3] * w.x + VP->m[7] * w.y + VP->m[11] * w.z + VP->m[15];
    if (wc <= 0.0001f) return -1;
    float nx = x / wc, ny = y / wc;
    out->x = (nx * 0.5f + 0.5f) * px.width;
    out->y = (1.0f - (ny * 0.5f + 0.5f)) * px.height;
    return 1;
}

// 值类型（float）返回值：装箱对象 +16 取数据
static int invoke_f32(MethodInfo *mi, void *self, float *out) {
    if (!mi || !self) return 0;
    Il2CppObject *exc = NULL;
    Il2CppObject *r = fn_il2cpp_runtime_invoke(mi, self, NULL, &exc);
    if (!r || exc) return 0;
    *out = *(const float *)((uint8_t *)r + 16);
    return 1;
}

// v17：FindObjectsOfType(Type) 的入参是「System.Type 托管对象」，
// 必须是 il2cpp_type_get_object(元数据类型) 的返回值。
// v16 之前直接把元数据指针当托管对象传进去 → il2cpp 当成脏指针 → 返回 null → 永远「点 0」。
static Il2CppObject *esp_type_obj(Il2CppClass *cls) {
    if (!cls || !fn_il2cpp_class_get_type) return NULL;
    const void *tp = fn_il2cpp_class_get_type(cls);
    if (!tp) return NULL;
    if (fn_il2cpp_type_get_object) {
        Il2CppObject *o = fn_il2cpp_type_get_object(tp);
        if (o) return o;
    }
    return (Il2CppObject *)tp;   // 极端兜底（老行为）
}

// 相机获取：先按 pixelWidth / depth 挑「真正在画场景」的相机，
// Camera.main 拿不到或拿到 UI 相机都能兜住。
static int camera_acquire(void) {
    if (g_camObj && obj_alive(g_camObj) && g_vpOk) return 1;
    g_camObj = NULL;
    g_vpOk = 0;

    if (g_miFind && g_clsCamera && fn_il2cpp_array_length) {
        Il2CppObject *t = esp_type_obj(g_clsCamera);
        if (t) {
            void *args[1] = { t };
            Il2CppObject *exc = NULL;
            Il2CppObject *arr = fn_il2cpp_runtime_invoke(g_miFind, NULL, args, &exc);
            int32_t n = (arr && !exc) ? fn_il2cpp_array_length((Il2CppArray *)arr) : 0;
            if (n > 0 && n <= 256) {
                void **items = (void **)((uint8_t *)arr + 32);
                Il2CppObject *best = NULL, *any = NULL;
                float bestDepth = -1.0e9f;
                for (int32_t i = 0; i < n; i++) {
                    Il2CppObject *c = (Il2CppObject *)items[i];
                    if (!c || !obj_alive(c)) continue;
                    if (!any) any = c;
                    if (g_miPixW) {
                        float pw = 0;
                        if (!invoke_f32(g_miPixW, c, &pw) || pw < 64.0f) continue;
                    }
                    if (g_miOrtho) {
                        float ortho = 0;
                        if (invoke_f32(g_miOrtho, c, &ortho) && ortho > 0.5f) continue;  // 跳过 UI/正交相机
                    }
                    float depth = 0;
                    if (!invoke_f32(g_miDepth, c, &depth)) depth = 0;
                    if (depth > bestDepth) { bestDepth = depth; best = c; }
                }
                if (!best) best = any;              // 退一步：任意活着的
                if (best) {
                    g_camObj = best;
                    g_camFromFind = 1;
                    printf("[esp] 相机取自枚举（共 %d 个，选中 depth=%.1f）\n", n, bestDepth);
                    return 1;
                }
            }
        }
    }
    if (g_miGetMain) {
        Il2CppObject *c = invoke0(g_miGetMain, NULL);
        if (c && obj_alive(c)) { g_camObj = c; g_camFromFind = 0; return 1; }
    }
    return 0;
}

// 值类型返回值在 runtime_invoke 后是装箱对象，跳 16 字节才是数据
static int mat4_invoke(MethodInfo *mi, void *self, Mat4 *out) {
    if (!mi || !self) return 0;
    Il2CppObject *exc = NULL;
    Il2CppObject *r = fn_il2cpp_runtime_invoke(mi, self, NULL, &exc);
    if (!r || exc) return 0;
    memcpy(out->m, (uint8_t *)r + 16, 64);
    return 1;
}

static int camera_vp(Mat4 *VP, Vec3 *camPos) {
    g_vpOk = 0;
    if (!g_camObj || !obj_alive(g_camObj)) return 0;

    Mat4 V, P;
    int okV = 0, okP = 0;

    // ① 首选：属性 getter —— 引擎自己算的矩阵，不依赖任何私有字段名
    if (g_miW2CMat) okV = mat4_invoke(g_miW2CMat, g_camObj, &V);
    if (g_miProjMat) okP = mat4_invoke(g_miProjMat, g_camObj, &P);
    if (okV && okP) g_vpGetter = 1;

    // ② 兜底：直接读字段
    if (!(okV && okP)) {
        if (g_offW2C == (size_t)-1 || g_offProj == (size_t)-1) { g_vpGetter = 0; return 0; }
        memcpy(V.m, (uint8_t *)g_camObj + g_offW2C,  64);
        memcpy(P.m, (uint8_t *)g_camObj + g_offProj, 64);
        g_vpGetter = 0;
    }

    mat4_mul(&P, &V, VP);

    // 有效性：全零、恒等、NaN 一律判无效（否则画出来是一团乱线）
    int nz = 0;
    for (int i = 0; i < 16; i++) {
        if (!(VP->m[i] == VP->m[i])) return 0;
        if (VP->m[i] != 0.0f) nz++;
    }
    if (nz < 8) return 0;

    if (camPos) {
        Il2CppObject *exc = NULL;
        if (g_miGetTransform && g_miGetPosition) {
            Il2CppObject *tf = invoke0(g_miGetTransform, g_camObj);
            if (tf) {
                void *args0[0] = {};
                Il2CppObject *r = fn_il2cpp_runtime_invoke(g_miGetPosition, tf, args0, &exc);
                if (r) {
                    const float *p = (const float *)((uint8_t *)r + 16);
                    camPos->x = p[0]; camPos->y = p[1]; camPos->z = p[2];
                }
            }
        }
    }
    g_vpOk = 1;
    return 1;
}

// ───────────── il2cpp 工具 ─────────────
static Il2CppObject *invoke0(MethodInfo *mi, void *self) {
    if (!mi) return NULL;
    Il2CppObject *exc = NULL;
    return fn_il2cpp_runtime_invoke(mi, self, NULL, &exc);
}

static int unbox_vec3(Il2CppObject *b, Vec3 *o) {
    if (!b) return 0;
    const float *p = (const float *)((uint8_t *)b + 16);
    o->x = p[0]; o->y = p[1]; o->z = p[2];
    return 1;
}

static int invoke_vec3(MethodInfo *mi, void *self, Vec3 *out) {
    return unbox_vec3(invoke0(mi, self), out);
}

// WorldToScreenPoint 调用（无 hook 时的回退）
static int w2s_invoke(Vec3 w, CGPoint *out, CGSize px) {
    if (!g_miW2S || !g_camObj || !obj_alive(g_camObj)) return 0;
    Il2CppObject *exc = NULL;
    void *args[1] = { &w };
    Il2CppObject *r = fn_il2cpp_runtime_invoke(g_miW2S, g_camObj, args, &exc);
    Vec3 s;
    if (!unbox_vec3(r, &s)) return 0;
    if (!(s.x == s.x) || !(s.y == s.y)) return 0;
    out->x = s.x;
    out->y = px.height - s.y;
    return (s.z > 0.0f) ? 1 : -1;
}

// ───────────── 坐标表 ─────────────
static void track_push(Vec3 p) {
    if (!(p.x == p.x) || !(p.z == p.z)) return;
    if (fabsf(p.x) > 20000.f || fabsf(p.z) > 20000.f) return;
    uint64_t t = now_ms();
    int slot = -1;
    for (int i = 0; i < ESP_MAX_POINTS; i++) {
        if (!g_tr[i].used) continue;
        float dx = p.x - g_tr[i].pos.x, dz = p.z - g_tr[i].pos.z;
        if (dx * dx + dz * dz < 0.16f) { slot = i; break; }
    }
    if (slot < 0) {
        for (int i = 0; i < ESP_MAX_POINTS; i++)
            if (!g_tr[i].used) { slot = i; break; }
    }
    if (slot < 0) {                       // 满了顶掉最旧
        uint64_t oldest = UINT64_MAX; int o = 0;
        for (int i = 0; i < ESP_MAX_POINTS; i++)
            if (g_tr[i].t < oldest) { oldest = g_tr[i].t; o = i; }
        slot = o;
    }
    Track *tr = &g_tr[slot];
    if (tr->used && tr->t) {
        float dt = (t - tr->t) / 1000.0f;
        if (dt > 0.001f) {
            tr->vel.x = (p.x - tr->pos.x) / dt;
            tr->vel.y = (p.y - tr->pos.y) / dt;
            tr->vel.z = (p.z - tr->pos.z) / dt;
        }
    }
    tr->pos = p; tr->t = t; tr->used = 1; tr->valid = 1;
}

static Vec3 track_predict(const Track *tr, uint64_t now) {
    if (!tr->valid) return tr->pos;
    float dt = (now - tr->t) / 1000.0f;
    if (dt < 0) dt = 0;
    if (dt > 0.12f) dt = 0.12f;
    return (Vec3){ tr->pos.x + tr->vel.x * dt,
                   tr->pos.y + tr->vel.y * dt,
                   tr->pos.z + tr->vel.z * dt };
}

static void track_expire(void) {
    uint64_t t = now_ms();
    for (int i = 0; i < ESP_MAX_POINTS; i++)
        if (g_tr[i].used && t - g_tr[i].t > 2500) { g_tr[i].used = 0; g_tr[i].valid = 0; }
}

// ───────────── W2S 拦截（可选，Dobby 可用时） ─────────────
typedef Vec3 (*w2s_fn_t)(void *self, Vec3 world);
static w2s_fn_t g_orig_w2s = NULL;

static Vec3 hook_w2s(void *self, Vec3 world) {
    if (g_espEnabled) { pthread_mutex_lock(&g_lock); track_push(world); pthread_mutex_unlock(&g_lock); }
    return g_orig_w2s ? g_orig_w2s(self, world) : world;
}

// ───────────── 解析 ─────────────
static void esp_resolve(void) {
    g_clsCamera    = il2cpp_find_class("UnityEngine", "Camera");
    g_clsComponent = il2cpp_find_class("UnityEngine", "Component");
    g_clsTransform = il2cpp_find_class("UnityEngine", "Transform");
    Il2CppClass *objCls = il2cpp_find_class("UnityEngine", "Object");

    if (g_clsCamera) {
        g_miGetMain = fn_il2cpp_class_get_method_from_name(g_clsCamera, "get_main", 0);
        g_miW2S     = fn_il2cpp_class_get_method_from_name(g_clsCamera, "WorldToScreenPoint", 1);
        if (!g_miW2S)
            g_miW2S = fn_il2cpp_class_get_method_from_name(g_clsCamera, "WorldToScreenPoint_Injected", 1);
        // v17 关键：矩阵走属性 getter，拿不到才退回字段
        g_miW2CMat  = fn_il2cpp_class_get_method_from_name(g_clsCamera, "get_worldToCameraMatrix", 0);
        g_miProjMat = fn_il2cpp_class_get_method_from_name(g_clsCamera, "get_projectionMatrix", 0);
        g_miDepth   = fn_il2cpp_class_get_method_from_name(g_clsCamera, "get_depth", 0);
        g_miPixW    = fn_il2cpp_class_get_method_from_name(g_clsCamera, "get_pixelWidth", 0);
        g_miOrtho   = fn_il2cpp_class_get_method_from_name(g_clsCamera, "get_orthographic", 0);
        g_offW2C = (size_t)-1;
        void *f1 = fn_il2cpp_class_get_field_from_name(g_clsCamera, "m_WorldToCameraMatrix");
        if (f1) g_offW2C = fn_il2cpp_field_get_offset(f1);
        if (g_offW2C == (size_t)-1) {
            f1 = fn_il2cpp_class_get_field_from_name(g_clsCamera, "worldToCameraMatrix");
            if (f1) g_offW2C = fn_il2cpp_field_get_offset(f1);
        }
        void *f2 = fn_il2cpp_class_get_field_from_name(g_clsCamera, "m_ProjectionMatrix");
        if (f2) g_offProj = fn_il2cpp_field_get_offset(f2);
        if (g_offProj == (size_t)-1) {
            f2 = fn_il2cpp_class_get_field_from_name(g_clsCamera, "projectionMatrix");
            if (f2) g_offProj = fn_il2cpp_field_get_offset(f2);
        }
    }
    if (g_clsComponent) {
        g_miGetTransform = fn_il2cpp_class_get_method_from_name(g_clsComponent, "get_transform", 0);
    }
    if (g_clsTransform) {
        g_miGetPosition = fn_il2cpp_class_get_method_from_name(g_clsTransform, "get_position", 0);
    }
    if (objCls) {
        void *fc = fn_il2cpp_class_get_field_from_name(objCls, "m_CachedPtr");
        if (fc) g_offCachedPtr = fn_il2cpp_field_get_offset(fc);
        g_miFind = fn_il2cpp_class_get_method_from_name(objCls, "FindObjectsOfType", 1);
        if (!g_miFind)
            g_miFind = fn_il2cpp_class_get_method_from_name(objCls, "FindObjectsOfType", 2);
        g_miFindAll = fn_il2cpp_class_get_method_from_name(objCls, "FindObjectsOfTypeAll", 1);
    }
    if (!g_tfClass) g_tfClass = g_clsTransform;

    printf("[esp] 解析 Camera=%p main=%p w2s=%p tf=%p pos=%p find=%p 矩阵 off=%zd/%zd\n",
           g_clsCamera, g_miGetMain, g_miW2S, g_miGetTransform, g_miGetPosition, g_miFind,
           (ssize_t)g_offW2C, (ssize_t)g_offProj);
}

// ───────────── 采样 ─────────────
// 用正确的 System.Type 调 FindObjectsOfType；返回空就退回 FindObjectsOfTypeAll
static Il2CppObject *find_objects(Il2CppClass *cls) {
    if (!cls || !fn_il2cpp_array_length) return NULL;
    Il2CppObject *typeObj = esp_type_obj(cls);
    if (!typeObj) return NULL;
    void *args[1] = { typeObj };

    if (g_miFind) {
        Il2CppObject *exc = NULL;
        Il2CppObject *arr = fn_il2cpp_runtime_invoke(g_miFind, NULL, args, &exc);
        if (arr && !exc && fn_il2cpp_array_length((Il2CppArray *)arr) > 0) return arr;
    }
    if (g_miFindAll) {
        Il2CppObject *exc = NULL;
        Il2CppObject *arr = fn_il2cpp_runtime_invoke(g_miFindAll, NULL, args, &exc);
        if (arr && !exc && fn_il2cpp_array_length((Il2CppArray *)arr) > 0) return arr;
    }
    return NULL;
}

// 链路 A：Transform 全量枚举（不猜任何游戏类名）
static int sample_transforms(int limit) {
    if (!g_miFind || !g_clsTransform || !g_miGetPosition) return 0;

    Il2CppObject *arr = find_objects(g_clsTransform);
    if (!arr) return 0;

    int32_t n = fn_il2cpp_array_length((Il2CppArray *)arr);
    if (n <= 0) return 0;

    void **items = (void **)((uint8_t *)arr + 32);
    int cap = (n < limit) ? n : limit;
    int got = 0;
    pthread_mutex_lock(&g_lock);
    for (int32_t i = 0; i < cap; i++) {
        void *tf = items[i];
        if (!tf) continue;
        Vec3 p;
        if (!invoke_vec3(g_miGetPosition, tf, &p)) continue;
        track_push(p);
        got++;
    }
    pthread_mutex_unlock(&g_lock);
    return got;
}

// 链路 C：Actor 组件枚举（右一个类命中就够，值随便挑）
static const struct { const char *ns, *cls; } kActorCls[] = {
    { "Assets.Scripts.GameLogic",   "ActorComponent"              },   // 英雄/小兵/野怪/塔的统一组件
    { "Assets.Scripts.GameLogic",   "ActorLinker"                 },
    { "Assets.Scripts.GameLogic",   "CActorInfo"                  },
    { "Assets.Scripts.GameLogic",   "CLogicActorInfo"             },
    { "Assets.Scripts.GameLogic",   "ActorSkinComponent"          },
    { "Assets.Scripts.GameSystem",  "CActorDisplayPartController" },
    { "Assets.Scripts.GameLogic",   "ActorScaleComponent"         },
    { NULL, NULL }
};

static Il2CppClass *g_actorCls = NULL;
static int g_actorCount = 0;

static int sample_actors(void) {
    // 已经锁定类：直接用
    if (g_actorCls) {
        Il2CppObject *arr = find_objects(g_actorCls);
        if (!arr) return 0;
        int32_t n = fn_il2cpp_array_length((Il2CppArray *)arr);
        g_actorCount = n;
        if (n <= 0) return 0;
        void **items = (void **)((uint8_t *)arr + 32);
        int got = 0;
        pthread_mutex_lock(&g_lock);
        for (int32_t i = 0; i < n && i < 200; i++) {
            void *o = items[i];
            if (!o) continue;
            Il2CppObject *tf = invoke0(g_miGetTransform, o);
            if (!tf) continue;
            Vec3 p;
            if (!invoke_vec3(g_miGetPosition, tf, &p)) continue;
            track_push(p);
            got++;
        }
        pthread_mutex_unlock(&g_lock);
        return got;
    }

    // 未锁定：逐个候选类试，第一个出数的就定下来
    for (int i = 0; kActorCls[i].cls; i++) {
        Il2CppClass *c = il2cpp_find_class(kActorCls[i].ns, kActorCls[i].cls);
        if (!c) continue;
        Il2CppObject *arr = find_objects(c);
        if (!arr) continue;
        int32_t n = fn_il2cpp_array_length((Il2CppArray *)arr);
        if (n <= 0) continue;
        g_actorCls = c;
        g_actorCount = n;
        printf("[esp] Actor 枚举命中 %s.%s → %d 个\n", kActorCls[i].ns, kActorCls[i].cls, n);
        return sample_actors();
    }
    return 0;
}

static void *sample_thread(void *arg) {
    (void)arg;
    Il2CppDomain *d = fn_il2cpp_domain_get ? fn_il2cpp_domain_get() : NULL;
    if (d && fn_il2cpp_thread_attach) fn_il2cpp_thread_attach(d);
    int tick = 0;
    while (1) {
        if (g_ready) {
            camera_acquire();

            pthread_mutex_lock(&g_lock);
            track_expire();
            pthread_mutex_unlock(&g_lock);

            // 一旦 Actor 组件那条路命中，就只用它 —— Transform 全量会把上千个
            // 骨骼/特效点灌进来，把真正的单位淹掉（这也是「框一堆乱飘」的根源）
            if (g_actorCls) {
                if (tick % 2 == 0) sample_actors();      // 5Hz 精确一路
            } else {
                if (tick % 3 == 0) sample_actors();      // 3.3Hz 试候选类
                if (tick % 2 == 0) sample_transforms(3000);   // 5Hz 兜底一路
            }
            tick++;
        }
        usleep(1000 * 1000 / ESP_SAMPLE_HZ);
    }
    return NULL;
}

// ───────────── 视图：直接挂进游戏 keyWindow ─────────────
// 返回 UIWindow 本体（不用 rootViewController.view：启动早期它的 bounds 还是 0x0，
// 挂上去等于挂了一块零尺寸的透明布，这就是"球看不见"的真因）
static UIWindow *host_window(void) {
    UIApplication *app = UIApplication.sharedApplication;
    for (UIScene *sc in app.connectedScenes) {
        if (![sc isKindOfClass:[UIWindowScene class]]) continue;
        for (UIWindow *w in ((UIWindowScene *)sc).windows)
            if (w.isKeyWindow && w.bounds.size.width > 1) return w;
    }
    for (UIWindow *w in app.windows)
        if (w.isKeyWindow && w.bounds.size.width > 1) return w;
    for (UIWindow *w in app.windows)
        if (w.bounds.size.width > 1) return w;
    return nil;
}

@interface EspOverlay : UIView
@end

@implementation EspOverlay {
    CADisplayLink *_link;
    NSMutableArray<CAShapeLayer *> *_boxLayers;
    NSMutableArray<CAShapeLayer *> *_arrowLayers;
}
- (instancetype)initWithFrame:(CGRect)frame {
    if ((self = [super initWithFrame:frame])) {
        self.backgroundColor = [UIColor clearColor];
        self.userInteractionEnabled = NO;
        self.opaque = NO;
        _boxLayers = [NSMutableArray array];
        for (int i = 0; i < ESP_MAX_BOXES * 2; i++) {
            CAShapeLayer *l = [CAShapeLayer layer];
            l.fillColor = [UIColor clearColor].CGColor;
            l.lineWidth = 1.3;
            l.strokeColor = [UIColor clearColor].CGColor;
            [self.layer addSublayer:l];
            [_boxLayers addObject:l];
        }
        _arrowLayers = [NSMutableArray array];
        for (int i = 0; i < ESP_MAX_ARROWS; i++) {
            CAShapeLayer *l = [CAShapeLayer layer];
            l.fillColor = [UIColor clearColor].CGColor;
            l.lineWidth = 2.0;
            l.strokeColor = [UIColor clearColor].CGColor;
            [self.layer addSublayer:l];
            [_arrowLayers addObject:l];
        }
        _link = [CADisplayLink displayLinkWithTarget:self selector:@selector(tick)];
        if (@available(iOS 15.0, *)) _link.preferredFrameRateRange = CAFrameRateRangeMake(60, 120, 60);
        [_link addToRunLoop:[NSRunLoop mainRunLoop] forMode:NSRunLoopCommonModes];
    }
    return self;
}
- (void)dealloc { [_link invalidate]; }

- (void)tick {
    if (!g_ready) return;
    if (!g_espEnabled) {
        for (CAShapeLayer *l in _boxLayers) l.hidden = YES;
        for (CAShapeLayer *l in _arrowLayers) l.hidden = YES;
        return;
    }

    NSProcessInfoThermalState th = NSProcessInfo.processInfo.thermalState;
    if (th >= NSProcessInfoThermalStateSerious && !g_thermalLow) {
        g_thermalLow = 1; g_maxBoxes = 24;
        if (@available(iOS 15.0, *)) _link.preferredFrameRateRange = CAFrameRateRangeMake(30, 60, 30);
    } else if (th == NSProcessInfoThermalStateNominal && g_thermalLow) {
        g_thermalLow = 0; g_maxBoxes = ESP_MAX_BOXES;
        if (@available(iOS 15.0, *)) _link.preferredFrameRateRange = CAFrameRateRangeMake(60, 120, 60);
    }

    CGSize  pt = self.bounds.size;
    CGFloat scale = [UIScreen mainScreen].scale;
    CGSize  px = CGSizeMake(pt.width * scale, pt.height * scale);
    uint64_t t = now_ms();

    Mat4 VP; Vec3 camPos = {0, 0, 0};
    int haveVP = camera_vp(&VP, &camPos);

    CGPoint cam2 = CGPointZero; int haveCam2 = 0;
    if (haveVP) { cam2.x = camPos.x; haveCam2 = 1; }

    Vec3 snap[ESP_MAX_POINTS];
    uint64_t tsnap[ESP_MAX_POINTS];
    int snapN = 0;
    pthread_mutex_lock(&g_lock);
    for (int i = 0; i < ESP_MAX_POINTS; i++) {
        if (!g_tr[i].used) continue;
        snap[snapN] = track_predict(&g_tr[i], t);
        tsnap[snapN] = g_tr[i].t;
        snapN++;
    }
    pthread_mutex_unlock(&g_lock);

    // 先按距离排序：近的先画，重叠的自然被挤掉，屏幕不会糊成一片
    float dists[ESP_MAX_POINTS];
    int   order[ESP_MAX_POINTS];
    for (int i = 0; i < snapN; i++) {
        Vec3 w = snap[i];
        dists[i] = haveCam2
            ? sqrtf((w.x - camPos.x) * (w.x - camPos.x) + (w.z - camPos.z) * (w.z - camPos.z))
            : 0.0f;
        order[i] = i;
    }
    for (int i = 1; i < snapN; i++) {
        int k = order[i], j = i - 1;
        while (j >= 0 && dists[order[j]] > dists[k]) { order[j + 1] = order[j]; j--; }
        order[j + 1] = k;
    }

    // 已画位置：16px 内重复的直接跳过（上千个骨骼点同时命中时靠它收干净）
    CGPoint drawn[ESP_MAX_BOXES];
    int drawnN = 0;

    int boxIdx = 0, arrowIdx = 0;
    for (int oi = 0; oi < snapN; oi++) {
        int i = order[oi];
        Vec3 w = snap[i];
        float dist = dists[i];
        if (dist > g_maxDist) continue;
        if (fabsf(w.y) > 200.0f) continue;      // 明显不是地面上的单位

        CGPoint sp = CGPointZero;
        int side = 0;
        if (haveVP) {
            side = project_vp(&VP, w, &sp, px);
            sp.x /= scale; sp.y /= scale;
        } else {
            side = w2s_invoke(w, &sp, px);
            sp.x /= scale; sp.y /= scale;
        }
        if (side == 0) continue;

        BOOL onScreen = (side == 1) && sp.x > 0 && sp.y > 0 && sp.x < pt.width && sp.y < pt.height;

        if (onScreen && boxIdx < g_maxBoxes) {
            int dup = 0;
            for (int k = 0; k < drawnN; k++) {
                if (hypotf(drawn[k].x - sp.x, drawn[k].y - sp.y) < 16.0f) { dup = 1; break; }
            }
            if (dup) continue;
            drawn[drawnN++] = sp;
            float dist2 = haveCam2 ? dist : 800.0f;
            float bh = fmaxf(18.0f, 320.0f / fmaxf(dist2, 1.0f));
            float bw = bh * 0.5f;
            CGRect r = CGRectMake(sp.x - bw / 2, sp.y - bh, bw, bh);
            CAShapeLayer *l = _boxLayers[boxIdx];
            l.path = [UIBezierPath bezierPathWithRect:r].CGPath;
            l.strokeColor = [UIColor colorWithRed:1 green:0.82 blue:0.1 alpha:g_alpha].CGColor;
            l.hidden = NO;
            boxIdx++;
        } else if (side == 1 && arrowIdx < ESP_MAX_ARROWS) {
            float ang = atan2f(sp.y - pt.height / 2, sp.x - pt.width / 2);
            CGFloat rx = pt.width / 2 - 26, ry = pt.height / 2 - 26;
            CGPoint e = CGPointMake(pt.width / 2 + cosf(ang) * rx,
                                    pt.height / 2 + sinf(ang) * ry);
            e.x = fmaxf(20, fminf(pt.width - 20, e.x));
            e.y = fmaxf(20, fminf(pt.height - 20, e.y));
            CGFloat s = 6.0;
            CGMutablePathRef p = CGPathCreateMutable();
            CGPathMoveToPoint(p, NULL, e.x + cosf(ang) * s, e.y + sinf(ang) * s);
            CGPathAddLineToPoint(p, NULL, e.x + cosf(ang + 2.5f) * s, e.y + sinf(ang + 2.5f) * s);
            CGPathAddLineToPoint(p, NULL, e.x + cosf(ang - 2.5f) * s, e.y + sinf(ang - 2.5f) * s);
            CGPathCloseSubpath(p);
            CAShapeLayer *l = _arrowLayers[arrowIdx];
            l.path = p;
            l.fillColor = [UIColor colorWithRed:1 green:0.82 blue:0.1 alpha:g_alpha].CGColor;
            l.strokeColor = [UIColor clearColor].CGColor;
            l.hidden = NO;
            arrowIdx++;
            CGPathRelease(p);
        }
    }
    for (int i = boxIdx; i < (int)_boxLayers.count; i++) _boxLayers[i].hidden = YES;
    for (int i = arrowIdx; i < (int)_arrowLayers.count; i++) _arrowLayers[i].hidden = YES;

    if ((boxIdx > 0 || arrowIdx > 0) && !g_firstDraw) {
        g_firstDraw = 1;
        printf("[esp] 首帧出框 box=%d arrow=%d vp=%d\n", boxIdx, arrowIdx, g_vpOk);
        esp_pulse(5);
    }

    (void)cam2; (void)tsnap;
}
@end

// ───────────── 浮空菜单（挂在同一个 host 上） ─────────────
static UIView *g_menuHost = nil;
static UIView *g_menuLayer = nil;
static UIView *g_ball = nil, *g_panel = nil;
static UILabel *g_statusLbl = nil;
static UISwitch *g_mainSwitch = nil;

@interface EspHitView : UIView
@property (nonatomic, weak) UIView *passA;
@property (nonatomic, weak) UIView *passB;
@end

@implementation EspHitView
- (UIView *)hitTest:(CGPoint)point withEvent:(UIEvent *)event {
    if (self.passA && !self.passA.hidden) {
        CGPoint p = [self.passA convertPoint:point fromView:self];
        if (CGRectContainsPoint(self.passA.bounds, p) && self.passA.userInteractionEnabled)
            return [super hitTest:point withEvent:event];
    }
    if (self.passB && !self.passB.hidden) {
        CGPoint p = [self.passB convertPoint:point fromView:self];
        if (CGRectContainsPoint(self.passB.bounds, p) && self.passB.userInteractionEnabled)
            return [super hitTest:point withEvent:event];
    }
    return nil;
}
@end

@interface EspMenuTarget : NSObject
@property (nonatomic, weak) UIView *ball;
@property (nonatomic, weak) UIView *panel;
@end

@implementation EspMenuTarget
- (void)onTap:(UITapGestureRecognizer *)g {
    UIView *panel = self.panel, *ball = self.ball;
    if (!panel || !ball) return;
    panel.hidden = !panel.hidden;
    if (!panel.hidden) {
        CGFloat h = ball.superview.bounds.size.height;
        panel.center = CGPointMake(ball.superview.bounds.size.width / 2,
                                   MIN(MAX(ball.center.y, 120), h - 120));
    }
}
- (void)onPan:(UIPanGestureRecognizer *)g {
    UIView *ball = self.ball, *panel = self.panel;
    if (!ball) return;
    g_ballManual = 1;
    CGPoint d = [g translationInView:ball.superview];
    ball.center = CGPointMake(ball.center.x + d.x, ball.center.y + d.y);
    [g setTranslation:CGPointZero inView:ball.superview];
    if (panel && !panel.hidden)
        panel.center = CGPointMake(panel.center.x, ball.center.y);
}
@end

static EspMenuTarget *g_menuTarget = nil;

static UILabel *mkLabel(NSString *text, CGFloat size, UIColor *c) {
    UILabel *l = [UILabel new];
    l.text = text;
    l.font = [UIFont boldSystemFontOfSize:size];
    l.textColor = c;
    return l;
}

static int g_menuInstalled = 0;

static void esp_install_menu(UIView *host) {
    if (g_menuInstalled || !host) return;
    g_menuInstalled = 1;
    g_menuHost = host;

    CGRect hr = host.bounds;
    if (hr.size.width < 2 || hr.size.height < 2) hr = UIScreen.mainScreen.bounds;
    EspHitView *layer = [[EspHitView alloc] initWithFrame:hr];
    layer.autoresizingMask = UIViewAutoresizingFlexibleWidth | UIViewAutoresizingFlexibleHeight;
    layer.backgroundColor = [UIColor clearColor];
    layer.userInteractionEnabled = YES;
    layer.autoresizingMask = UIViewAutoresizingFlexibleWidth | UIViewAutoresizingFlexibleHeight;
    [host addSubview:layer];
    g_menuLayer = layer;

    CGRect b = hr;
    UIView *ball = [[UIView alloc] initWithFrame:CGRectMake(0, 0, 56, 56)];
    ball.center = CGPointMake(b.size.width / 2, b.size.height / 2);   // 首帧正中央
    ball.backgroundColor = [UIColor colorWithWhite:0.1 alpha:0.6];
    ball.layer.cornerRadius = 28;
    ball.layer.borderWidth = 1.5;
    ball.layer.borderColor = [UIColor colorWithRed:0.2 green:0.9 blue:1 alpha:0.95].CGColor;
    UILabel *bt = mkLabel(@"透", 16, [UIColor colorWithRed:0.2 green:0.9 blue:1 alpha:1]);
    bt.frame = ball.bounds; bt.textAlignment = NSTextAlignmentCenter;
    [ball addSubview:bt];
    [layer addSubview:ball];

    UIView *panel = [[UIView alloc] initWithFrame:CGRectMake(0, 0, 240, 226)];
    panel.center = CGPointMake(b.size.width / 2, b.size.height / 2);
    panel.backgroundColor = [UIColor colorWithWhite:0.07 alpha:0.94];
    panel.layer.cornerRadius = 14;
    panel.layer.borderWidth = 1;
    panel.layer.borderColor = [UIColor colorWithWhite:0.35 alpha:0.9].CGColor;
    [layer addSubview:panel];

    UILabel *title = mkLabel([NSString stringWithUTF8String:ESP_BUILD], 15, [UIColor whiteColor]);
    title.frame = CGRectMake(14, 12, 210, 20);
    [panel addSubview:title];

    UILabel *l1 = mkLabel(@"启用透视", 14, [UIColor colorWithWhite:0.88 alpha:1]);
    l1.frame = CGRectMake(14, 46, 110, 26);
    [panel addSubview:l1];
    UISwitch *sw = [[UISwitch alloc] initWithFrame:CGRectMake(160, 44, 51, 31)];
    sw.on = g_espEnabled;
    g_mainSwitch = sw;
    [sw addAction:[UIAction actionWithHandler:^(__kindof UIAction *a) {
        g_espEnabled = sw.isOn ? 1 : 0;
        printf("[esp] 透视开关 -> %d\n", g_espEnabled);
        if (g_espEnabled) esp_try_parse();      // 打开时才解析 il2cpp
    }] forControlEvents:UIControlEventValueChanged];
    [panel addSubview:sw];

    UILabel *l2 = mkLabel(@"绘制距离", 14, [UIColor colorWithWhite:0.88 alpha:1]);
    l2.frame = CGRectMake(14, 86, 80, 26);
    [panel addSubview:l2];
    UISlider *sl = [[UISlider alloc] initWithFrame:CGRectMake(96, 86, 128, 26)];
    sl.minimumValue = 300; sl.maximumValue = 4000; sl.value = g_maxDist;
    [sl addAction:[UIAction actionWithHandler:^(__kindof UIAction *a) {
        g_maxDist = sl.value;
    }] forControlEvents:UIControlEventValueChanged];
    [panel addSubview:sl];

    UIButton *hide = [UIButton buttonWithType:UIButtonTypeSystem];
    hide.frame = CGRectMake(14, 128, 100, 34);
    [hide setTitle:@"一键隐藏" forState:UIControlStateNormal];
    hide.titleLabel.font = [UIFont boldSystemFontOfSize:14];
    [hide setTitleColor:[UIColor colorWithRed:1 green:0.3 blue:0.25 alpha:1] forState:UIControlStateNormal];
    hide.backgroundColor = [UIColor colorWithWhite:0.2 alpha:1];
    hide.layer.cornerRadius = 8;
    [hide addAction:[UIAction actionWithHandler:^(__kindof UIAction *a) {
        g_espEnabled = 0; sw.on = NO; panel.hidden = YES; ball.alpha = 0.4;
    }] forControlEvents:UIControlEventTouchUpInside];
    [panel addSubview:hide];

    UIButton *close = [UIButton buttonWithType:UIButtonTypeSystem];
    close.frame = CGRectMake(126, 128, 100, 34);
    [close setTitle:@"收起" forState:UIControlStateNormal];
    close.titleLabel.font = [UIFont boldSystemFontOfSize:14];
    [close setTitleColor:[UIColor whiteColor] forState:UIControlStateNormal];
    close.backgroundColor = [UIColor colorWithWhite:0.2 alpha:1];
    close.layer.cornerRadius = 8;
    [close addAction:[UIAction actionWithHandler:^(__kindof UIAction *a) {
        panel.hidden = YES;
        ball.alpha = g_espEnabled ? 1.0 : 0.4;
    }] forControlEvents:UIControlEventTouchUpInside];
    [panel addSubview:close];

    UILabel *tip = mkLabel(@"点「透」展开 / 拖动可移位", 11, [UIColor colorWithWhite:0.6 alpha:1]);
    tip.frame = CGRectMake(14, 174, 210, 18);
    [panel addSubview:tip];

    // 实时状态行：直接告诉你卡在哪一步
    g_statusLbl = mkLabel(@"状态：初始化", 11, [UIColor colorWithRed:0.3 green:0.9 blue:0.5 alpha:1]);
    g_statusLbl.frame = CGRectMake(14, 194, 214, 18);
    [panel addSubview:g_statusLbl];

    EspMenuTarget *tgt = [EspMenuTarget new];
    tgt.ball = ball; tgt.panel = panel;
    g_menuTarget = tgt;
    [ball addGestureRecognizer:[[UITapGestureRecognizer alloc] initWithTarget:tgt action:@selector(onTap:)]];
    [ball addGestureRecognizer:[[UIPanGestureRecognizer alloc] initWithTarget:tgt action:@selector(onPan:)]];

    layer.passA = ball;
    layer.passB = panel;

    g_ball = ball; g_panel = panel;

    // 首帧展开 3 秒，让使用者亲眼确认它在
    panel.hidden = NO;
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(3.0 * NSEC_PER_SEC)),
                   dispatch_get_main_queue(), ^{
        panel.hidden = YES;
        esp_relayout();
    });
    printf("[esp] 菜单已挂到游戏窗口（%s）\n", class_getName(object_getClass(host)));
}

// ───────────── 自证：库到底加载了没有 ─────────────
static UIWindow *g_proofWin = nil;

static void esp_vibrate(void) {
    AudioServicesPlaySystemSound(kSystemSoundID_Vibrate);
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(0.45 * NSEC_PER_SEC)),
                   dispatch_get_main_queue(), ^{ AudioServicesPlaySystemSound(kSystemSoundID_Vibrate); });
}

__attribute__((unused)) static void esp_show_proof_alert(void) {
    UIWindow *w = host_window();
    UIViewController *root = w.rootViewController;
    if (!root) { printf("[esp] 自证失败：拿不到 rootViewController\n"); return; }
    if (root.presentedViewController) return;

    NSString *msg = [NSString stringWithFormat:
        @"库已加载\nbuild=%s\n\n看得到这个弹窗 = dylib 注入成功\n看不到 = 签名没过，库被跳过了", ESP_BUILD];
    UIAlertController *ac = [UIAlertController alertControllerWithTitle:@"ESP"
                                                              message:msg
                                                       preferredStyle:UIAlertControllerStyleAlert];
    [ac addAction:[UIAlertAction actionWithTitle:@"知道了" style:UIAlertActionStyleDefault handler:nil]];
    [root presentViewController:ac animated:YES completion:nil];
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(10.0 * NSEC_PER_SEC)),
                   dispatch_get_main_queue(), ^{
        [ac dismissViewControllerAnimated:YES completion:nil];
    });
    printf("[esp] 自证弹窗已弹出\n");
}

// 屏幕上钉一个红块，只要库加载就一定看得到（连 window 尺寸都不依赖）
__attribute__((unused)) static void esp_show_proof_block(void) {
    UIWindow *w = host_window();
    if (!w) return;
    CGRect r = w.bounds;
    if (r.size.width < 2) r = UIScreen.mainScreen.bounds;
    UIView *blk = [[UIView alloc] initWithFrame:CGRectMake(16, 16, 64, 64)];
    blk.backgroundColor = [UIColor colorWithRed:1 green:0.1 blue:0.1 alpha:0.95];
    blk.layer.cornerRadius = 8;
    blk.userInteractionEnabled = NO;
    blk.tag = 0xE5B10C;
    [w addSubview:blk];
    [w bringSubviewToFront:blk];
    printf("[esp] 红块已钉在 (16,16) 尺寸 64x64 window=%.0fx%.0f\n",
           r.size.width, r.size.height);
}

static EspOverlay *g_overlay = nil;
static int g_attachTries = 0;
static BOOL g_proofShown = NO;

static void esp_relayout(void) {
    UIView *host = g_menuLayer ? g_menuLayer.superview : nil;
    CGSize sz = host ? host.bounds.size : UIScreen.mainScreen.bounds.size;
    if (sz.width < 2 || sz.height < 2) return;

    if (g_ball && !g_ballManual) {
        CGPoint want = CGPointMake(sz.width - 40, sz.height * 0.35);
        if (hypotf(g_ball.center.x - want.x, g_ball.center.y - want.y) > 1.0f)
            g_ball.center = want;
    }
    if (g_panel && !g_panel.hidden) {
        g_panel.center = CGPointMake(sz.width / 2, sz.height / 2);
    }
}

// 把内部状态写到面板上，不用看日志
static void esp_update_status(void) {
    if (!g_statusLbl) return;
    int pts = 0;
    for (int i = 0; i < ESP_MAX_POINTS; i++) if (g_tr[i].used) pts++;

    NSString *t;
    if (!g_espEnabled)        t = @"状态：关闭";
    else if (!g_ready)        t = unity_view_ready() ? @"状态：解析中…" : @"状态：Unity 未就绪";
    else if (!g_camObj)       t = [NSString stringWithFormat:@"已解析 · 相机空 · 点%d", pts];
    else                      t = [NSString stringWithFormat:@"点%d · VP%@ · 相机%@", pts,
                                   (g_offW2C != (size_t)-1) ? @"OK" : @"缺",
                                   g_camFromFind ? @"枚举" : @"主"];
    g_statusLbl.text = t;
}

static NSArray<UIWindow *> *all_windows(void) {
    NSMutableArray *out = [NSMutableArray array];
    UIApplication *app = UIApplication.sharedApplication;
    for (UIScene *sc in app.connectedScenes) {
        if (![sc isKindOfClass:[UIWindowScene class]]) continue;
        for (UIWindow *w in ((UIWindowScene *)sc).windows)
            if (![out containsObject:w]) [out addObject:w];
    }
    for (UIWindow *w in app.windows)
        if (![out containsObject:w]) [out addObject:w];
    return out;
}

// 不挑窗口、不判断类型、不限次数：每一个可见窗口都挂一份
static void esp_attach_all(void) {
    g_attachTries++;
    NSArray<UIWindow *> *wins = all_windows();
    int hung = 0;

    for (UIWindow *w in wins) {
        CGRect r = w.bounds;
        if (r.size.width < 2 || r.size.height < 2) r = UIScreen.mainScreen.bounds;
        if (r.size.width < 2) continue;

        // 挂载目标：优先 rootViewController.view —— 它带着游戏自己的旋转，
        // 子视图加进去文字才是正的；启动早期它还是 0x0 时退回 window 保证可见
        UIView *target = w.rootViewController.view;
        if (!target || target.bounds.size.width < 2) target = w;

        CGRect tr = target.bounds;
        if (tr.size.width < 2) tr = UIScreen.mainScreen.bounds;

        if (!g_overlay) {
            g_overlay = [[EspOverlay alloc] initWithFrame:tr];
            g_overlay.autoresizingMask = UIViewAutoresizingFlexibleWidth | UIViewAutoresizingFlexibleHeight;
        }
        if (g_overlay.superview != target) {
            [g_overlay removeFromSuperview];
            g_overlay.frame = tr;
            [target addSubview:g_overlay];
        } else if (!CGRectEqualToRect(g_overlay.frame, tr)) {
            g_overlay.frame = tr;                       // 旋转/尺寸变化跟随
        }
        [target bringSubviewToFront:g_overlay];

        // 球的宿主判断：必须挂在"当前这个 target"上，且真的在窗口里
        if (g_menuLayer && (g_menuLayer.superview != target || !g_menuLayer.window)) {
            [g_menuLayer removeFromSuperview];
            g_menuLayer = nil;
            g_menuInstalled = 0;
        }
#if !ESP_NO_UI
        if (!g_menuInstalled) esp_install_menu(target);
#endif

        hung++;
    }

    // 菜单层跟随宿主尺寸（旋转后自动变横）
    if (g_menuLayer && g_menuLayer.superview) {
        CGRect mr = g_menuLayer.superview.bounds;
        if (mr.size.width >= 2 && !CGRectEqualToRect(g_menuLayer.frame, mr))
            g_menuLayer.frame = mr;
        esp_relayout();
        esp_update_status();
    }

    if (hung && !g_proofShown) {
        g_proofShown = YES;
        printf("[esp] 已挂载到 %d 个窗口（总窗口数 %lu）\n", hung, (unsigned long)wins.count);
        esp_vibrate();
    }

    // 每 0.5 秒补挂一次，永不放弃（旋转、新窗口、被挤出都覆盖）
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(0.5 * NSEC_PER_SEC)),
                   dispatch_get_main_queue(), ^{ esp_attach_all(); });
}

// ───────────── il2cpp 懒加载（把崩溃窗口彻底绕开） ─────────────
// v11 的崩溃原因：删掉门闸后 2 秒就去调 il2cpp，那时 Unity 还没初始化完。
// 现在改成：只有用户打开「启用透视」时才解析，那时游戏早已运行，il2cpp 必然就绪。
static volatile int g_parseBusy = 0;

static void esp_try_parse(void);

static void esp_parse_retry(void) {
    g_parseBusy = 0;
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(3.0 * NSEC_PER_SEC)),
                   dispatch_get_main_queue(), ^{ if (g_espEnabled) esp_try_parse(); });
}

// ───── 振动码：零界面版的唯一反馈通道 ─────
//   1 下 = 开始解析        2 下 = il2cpp 符号绑定成功
//   3 下 = domain + assemblies 就绪
//   4 下 = 类/相机解析成功  5 下 = 首帧出框
static void esp_pulse(int n) {
    for (int i = 0; i < n; i++) {
        int k = i;
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)((0.16 * k) * NSEC_PER_SEC)),
                       dispatch_get_main_queue(), ^{
                           AudioServicesPlaySystemSound(kSystemSoundID_Vibrate);
                       });
    }
}

static void esp_try_parse(void) {
#if ESP_NO_PARSE
    return;                                   // 静默版：解析链整条不上电
#endif
    if (g_ready || g_parseBusy) return;

    // 硬判据：屏幕上必须已经有 Unity 渲染视图。
    // 下载资源界面是原生启动器，Unity 还没起来，这一层挡掉就不会崩。
    if (!unity_view_ready()) {
        printf("[esp] Unity 尚未渲染，暂不解析\n");
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(3.0 * NSEC_PER_SEC)),
                       dispatch_get_main_queue(), ^{ if (g_espEnabled) esp_try_parse(); });
        return;
    }
    g_parseBusy = 1;
    esp_pulse(1);                                  // 1 下：开始解析

    if (!il2cpp_api_init()) { printf("[esp] 符号未导出，3 秒后重试\n"); esp_parse_retry(); return; }
    esp_pulse(2);                                  // 2 下：符号全部绑定（不用 dlsym）

    Il2CppDomain *dom = fn_il2cpp_domain_get();   // 这一步只读全局，安全
    if (!dom) { printf("[esp] domain 还是空，3 秒后重试\n"); esp_parse_retry(); return; }

    // 引擎半初始化时 assemblies 还是空表，这时候去遍历 = 读到脏指针。
    // 先只看数量，够了才继续。
    size_t asmN = 0;
    Il2CppAssembly **asms = fn_il2cpp_domain_get_assemblies(dom, &asmN);
    if (!asms || asmN < 8) { printf("[esp] assemblies 未就绪 n=%zu，3 秒后重试\n", asmN); esp_parse_retry(); return; }
    esp_pulse(3);                                  // 3 下：domain + assemblies 就绪

    esp_resolve();
    if (!g_clsCamera || (!g_miW2S && (g_offW2C == (size_t)-1 || g_offProj == (size_t)-1))) {
        printf("[esp] Camera 未就绪，3 秒后重试\n");
        esp_parse_retry();
        return;
    }

    if (!g_clsTransform || !g_miGetPosition) { printf("[esp] Transform 未解析到，3 秒后重试\n"); esp_parse_retry(); return; }
    esp_pulse(4);                                  // 4 下：类与方法全部拿到

#if !ESP_NO_ANTIDETECT
    anti_detect_install();
#endif
    fn_il2cpp_thread_attach(dom);
    g_ready = 1;

    // 自动开启：进到能解析的时候说明已经在游戏里了，直接开，用户不用点
    if (!g_autoEnabled) {
        g_autoEnabled = 1;
        g_espEnabled = 1;
        dispatch_async(dispatch_get_main_queue(), ^{
            if (g_mainSwitch) { g_mainSwitch.on = YES; }
            printf("[esp] 已自动开启透视\n");
        });
    }
    pthread_t th;
    pthread_create(&th, NULL, sample_thread, NULL);
    printf("[esp] 解析成功，开始采样\n");
    g_parseBusy = 0;
}

// ───────────── 就绪门闸 ─────────────
// 只读镜像列表：不碰 dlsym，任何时刻都安全
static int unity_image_loaded(void) {
    uint32_t n = _dyld_image_count();
    for (uint32_t i = 0; i < n; i++) {
        const char *nm = _dyld_get_image_name(i);
        if (nm && strstr(nm, "UnityFramework")) return 1;
    }
    return 0;
}

static int unity_view_ready(void) {
    // 判据一：UnityFramework 镜像已加载，且库加载后已过 12 秒（il2cpp_init 早完成）
    if (unity_image_loaded() && (now_ms() - g_loadTime > 12000)) return 1;

    for (UIWindow *w in UIApplication.sharedApplication.windows) {
        UIView *v = w.rootViewController.view ? w.rootViewController.view : w;
        if (!v) continue;
        if (strstr(class_getName(object_getClass(v)), "Unity")) return 1;
        for (UIView *s in v.subviews)
            if (strstr(class_getName(object_getClass(s)), "Unity")) return 1;
        for (UIView *s in w.subviews)
            if (strstr(class_getName(object_getClass(s)), "Unity")) return 1;
    }
    return 0;
}

static int g_bootTries = 0;

__attribute__((unused)) static void esp_boot_poll(void) {
    g_bootTries++;   // 不再判断 Unity 视图，直接试；失败就重试
    if (il2cpp_api_init()) {
        Il2CppDomain *dom = fn_il2cpp_domain_get();
        if (dom) {
            esp_resolve();
            if (g_clsCamera && (g_miW2S || (g_offW2C != (size_t)-1 && g_offProj != (size_t)-1))) {
                anti_detect_install();
                fn_il2cpp_thread_attach(dom);

                // v18：不再尝试任何 hook —— dlsym/dlopen 全程不碰

                g_ready = 1;
                pthread_t th;
                pthread_create(&th, NULL, sample_thread, NULL);
                printf("[esp] 运行中：采样 %dHz / 绘制 %dHz\n", ESP_SAMPLE_HZ, ESP_DRAW_FPS);
                return;
            }
            printf("[esp] 未就绪 dom=%p cam=%p w2s=%p mtx=%zd/%zd\n",
                   dom, g_clsCamera, g_miW2S, (ssize_t)g_offW2C, (ssize_t)g_offProj);
        }
    }
    if (g_bootTries < 480)
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(250 * NSEC_PER_MSEC)),
                       dispatch_get_main_queue(), ^{ esp_boot_poll(); });
    else
        printf("[esp] 120 秒未等到 il2cpp\n");
}

// 零界面版：没人按开关，所以自己每 1 秒看一次「能不能解析了」。
// 判据永远是 unity_view_ready()（镜像已加载 + 加载满 12 秒 / 或屏幕上有 Unity 视图），
// 满足就解析，解析成功即停。
static void esp_auto_poll(void) {
    if (g_ready) return;
    // UnityFramework 还没被 dlopen 出来，就一动不动 —— 启动器/导出资源阶段完全静默
    if (unity_image_loaded() && unity_view_ready()) esp_try_parse();
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(1.0 * NSEC_PER_SEC)),
                   dispatch_get_main_queue(), ^{ esp_auto_poll(); });
}

__attribute__((constructor)) static void esp_init(void) {
    if (getenv("ESP_ACTIVE")) { printf("[esp] 重复注入，本副本停用\n"); return; }
    setenv("ESP_ACTIVE", "1", 1);
    g_loadTime = now_ms();
    printf("[esp] 已注入 pid=%d build=%s\n", getpid(), ESP_BUILD);

    // ① 立刻开始全窗口挂载（不等任何条件）
    dispatch_async(dispatch_get_main_queue(), ^{ esp_attach_all(); });

#if !ESP_NO_PARSE
    // ② 自动解析轮询（8 秒后起跑，之前 Unity 还没起来，白跑）
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(8.0 * NSEC_PER_SEC)),
                   dispatch_get_main_queue(), ^{ esp_auto_poll(); });
#endif
}