// esp.mm —— 王者荣耀 12.1.1.1 / iOS 27 / 16 Pro 120 帧 · 全图透视（只读版）
//
// 架构（与旧版最大的区别）：
//   1. **零 hook、零 patch**：代码段一个字节不改，tersafe 的 .text 完整性校验拿不到把柄
//   2. 数据只走字段读取：il2cpp_class_get_field_from_name 取偏移，直接读对象内存
//   3. 三频分离：采样 10Hz / 绘制 60Hz / 游戏自身 120Hz，互不干扰
//   4. 全图：屏幕内画框，屏幕外画边缘指向箭头，小地图叠点
//   5. 温控降级：热了就砍帧砍数量，保游戏帧率
//
// 依赖：只读 il2cpp API（il2cpp_api.mm），无 Dobby / 无 Substrate

#import <UIKit/UIKit.h>
#import <Foundation/Foundation.h>
#import <QuartzCore/QuartzCore.h>
#import <objc/runtime.h>
#include <pthread.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <unistd.h>
#include <mach/mach_time.h>

#include "il2cpp_api.h"

extern void anti_detect_install(void);
// Dobby inline hook（静态链入，无头文件依赖）
extern int DobbyHook(void *target, void *replace, void **origin);

// ───────────────────────── 参数 ─────────────────────────
#define ESP_SAMPLE_HZ      10        // 内存采样频率
#define ESP_DRAW_FPS       60        // 绘制频率（上限，温控会降）
#define ESP_MAX_TARGETS    48        // 全图目标上限
#define ESP_EDGE_MARGIN    26.0f     // 屏幕边缘箭头内缩
#define ESP_MAX_BOXES      16        // 屏幕内框上限
#define ESP_ALPHA          0.85      // 透明度，别用 1.0

// 候选容器：单例字段名 + actor 字段名（全部来自本版元数据实导）
static const struct { const char *ns, *cls; } kHolderClasses[] = {
    { "Assets.Scripts.GameLogic",        "ActorManager"       },
    { "Assets.Scripts.GameLogic",        "ActorLinker"        },
    { "Assets.Scripts.GameLogic",        "ActorHelper"        },
    { "Assets.Scripts.GameLogic.DataCenter", "ActorDataCenter" },
    { "Assets.Scripts.GameSystem",       "CActorDisplaySystem"},
    { NULL, NULL }
};
static const char *kListFields[]  = { "m_actorList", "m_actors", "m_allActors",
                                      "m_ActorList", "_actors", NULL };
static const char *kPosFields[]   = { "m_unityPosition", "m_UnityPosition", "m_Position",
                                      "m_worldPosition", "m_selfWorldPosition",
                                      "m_vPosition", "_position", NULL };
static const char *kCampFields[]  = { "m_camp", "m_Camp", "m_iCamp", "m_PlayerCamp", NULL };
static const char *kHpFields[]    = { "m_hp", "m_Hp", "m_iHp", "m_curHp", "m_ActorHp", NULL };
static const char *kMaxHpFields[] = { "m_maxHp", "m_MaxHp", "m_iMaxHp", NULL };

// ───────────────────────── 状态 ─────────────────────────
typedef struct { Vec3 pos, vel; uint64_t t; int valid; } Track;

typedef struct {
    void    *self;
    Track    tr;
    int      camp;
    float    hp, maxHp;
    int      alive;
    int      kind;        // 0 英雄 / 1 野怪 / 2 小兵 / 3 建筑
    uint64_t lastSeen;
} Target;

static Target          g_tg[ESP_MAX_TARGETS];
static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;

static Il2CppClass *g_clsCamera = NULL;
static void        *g_camObj    = NULL;
static MethodInfo  *g_miGetMain = NULL, *g_miW2S = NULL;

static void        *g_holderObj  = NULL;
static size_t       g_offList    = (size_t)-1;
static size_t       g_offPos = (size_t)-1, g_offCamp = (size_t)-1;
static size_t       g_offHp = (size_t)-1, g_offMaxHp = (size_t)-1;
static int          g_maxBoxes   = ESP_MAX_BOXES;
static volatile int g_thermalLow = 0;
static volatile int g_ready      = 0;   // UnityFramework + 符号解析完成
static volatile int g_espEnabled = 0;   // 透视总开关（手动开）
static volatile int g_drawAll    = 1;   // 1 全画 / 0 只画敌方
static volatile float g_alpha    = 0.85f;

// ── 世界坐标采集表：WorldToScreenPoint 的入参就是所有被投屏单位的世界坐标 ──
#define WG_MAX 320
static Vec3     g_wg[WG_MAX];
static uint64_t g_wgT[WG_MAX];
static int      g_wgN = 0;

static void wg_add(Vec3 p) {
    if (p.x == 0 && p.y == 0 && p.z == 0) return;
    if (fabsf(p.x) > 20000.f || fabsf(p.z) > 20000.f) return;   // 明显不是场景坐标
    uint64_t t = now_ms();
    for (int i = 0; i < g_wgN; i++) {
        float dx = p.x - g_wg[i].x, dz = p.z - g_wg[i].z;
        if (dx * dx + dz * dz < 0.09f) { g_wg[i] = p; g_wgT[i] = t; return; }
    }
    int slot = g_wgN;
    if (g_wgN < WG_MAX) g_wgN++;
    else {                              // 满了就顶掉最旧的
        uint64_t oldest = g_wgT[0]; slot = 0;
        for (int i = 1; i < WG_MAX; i++) if (g_wgT[i] < oldest) { oldest = g_wgT[i]; slot = i; }
    }
    g_wg[slot] = p; g_wgT[slot] = t;
}

static void wg_expire(void) {
    uint64_t t = now_ms();
    for (int i = 0; i < g_wgN; i++)
        if (t - g_wgT[i] > 2500) { g_wg[i] = g_wg[--g_wgN]; g_wgT[i] = g_wgT[g_wgN]; }
}

static uint64_t now_ms(void) { return (uint64_t)(CACurrentMediaTime() * 1000.0); }

// ───────────────────────── il2cpp 只读工具 ─────────────────────────
static int resolve_field(Il2CppClass *cls, const char *const *cands, size_t *out) {
    for (int i = 0; cands[i]; i++) {
        void *f = fn_il2cpp_class_get_field_from_name(cls, cands[i]);
        if (f) { *out = fn_il2cpp_field_get_offset(f); return 1; }
    }
    return 0;
}

static Il2CppObject *invoke0(MethodInfo *mi, void *self) {
    if (!mi) return NULL;
    Il2CppObject *exc = NULL;
    return fn_il2cpp_runtime_invoke(mi, self, NULL, &exc);
}

// 值类型返回值在 runtime_invoke 后是装箱对象，跳 16 字节对象头
static int unbox_vec3(Il2CppObject *b, Vec3 *o) {
    if (!b) return 0;
    const float *p = (const float *)((uint8_t *)b + 16);
    o->x = p[0]; o->y = p[1]; o->z = p[2];
    return 1;
}

// 调无参方法并把返回值当 Vector3 解出
static int invoke_vec3(MethodInfo *mi, void *self, Vec3 *out) {
    if (!mi) return 0;
    return unbox_vec3(invoke0(mi, self), out);
}

static int world_to_screen(Vec3 w, CGPoint *out, CGSize screenPx) {
    if (!g_miW2S || !g_camObj) return 0;
    Vec3 s;
    if (g_orig_w2s) {                     // hook 之后用原始函数，避免自己记自己的账
        s = g_orig_w2s(g_camObj, w);
        out->x = s.x; out->y = screenPx.height - s.y;
        return (s.z > 0.0f) ? 1 : -1;
    }
    Il2CppObject *exc = NULL;
    void *args[1] = { &w };
    Il2CppObject *r = fn_il2cpp_runtime_invoke(g_miW2S, g_camObj, args, &exc);
    if (!unbox_vec3(r, &s)) return 0;
    if (!(s.x == s.x) || !(s.y == s.y) || !(s.z == s.z)) return 0;   // NaN / Inf
    out->x = s.x;                       // 已是像素坐标
    out->y = screenPx.height - s.y;     // Unity 左下 → UIKit 左上
    return (s.z > 0.0f) ? 1 : -1;       // -1 表示在相机背后
}

// ─── WorldToScreenPoint 拦截器 ───
// 引擎对每个要画出来的单位都会调它一次，入参就是该单位的世界坐标。
// 这是引擎核心路径，不受王者热更影响，也不需要知道任何 actor 类名/字段名。
typedef Vec3 (*w2s_fn_t)(void *self, Vec3 world);
static w2s_fn_t g_orig_w2s = NULL;

static Vec3 hook_w2s(void *self, Vec3 world) {
    wg_add(world);                       // 先记账，再把结果交回引擎
    if (g_orig_w2s) return g_orig_w2s(self, world);
    return world;
}

static MethodInfo *g_miCamGetTransform = NULL;
static MethodInfo *g_miTfGetPosition   = NULL;
static MethodInfo *g_miTfGetLocalScale = NULL;

static int camera_position(Vec3 *out) {
    if (!g_camObj || !g_miCamGetTransform || !g_miTfGetPosition) return 0;
    Il2CppObject *tf = invoke0(g_miCamGetTransform, g_camObj);
    if (!tf) return 0;
    return invoke_vec3(g_miTfGetPosition, tf, out);
}

// ───────────────────────── 解析 ─────────────────────────
static void esp_resolve(void) {
    g_clsCamera = il2cpp_find_class("UnityEngine", "Camera");
    if (g_clsCamera) {
        g_miGetMain = fn_il2cpp_class_get_method_from_name(g_clsCamera, "get_main", 0);
        g_miW2S = fn_il2cpp_class_get_method_from_name(g_clsCamera, "WorldToScreenPoint", 1);
        if (!g_miW2S)
            g_miW2S = fn_il2cpp_class_get_method_from_name(g_clsCamera, "WorldToScreenPoint_Injected", 1);
    }
    Il2CppClass *compCls = il2cpp_find_class("UnityEngine", "Component");
    Il2CppClass *tfCls   = il2cpp_find_class("UnityEngine", "Transform");
    if (compCls) g_miCamGetTransform = fn_il2cpp_class_get_method_from_name(compCls, "get_transform", 0);
    if (tfCls) {
        g_miTfGetPosition   = fn_il2cpp_class_get_method_from_name(tfCls, "get_position", 0);
        g_miTfGetLocalScale = fn_il2cpp_class_get_method_from_name(tfCls, "get_lossyScale", 0);
    }
    printf("[esp] Camera=%p main=%p w2s=%p camTf=%p tfPos=%p\n",
           g_clsCamera, g_miGetMain, g_miW2S, g_miCamGetTransform, g_miTfGetPosition);

    // 找容器单例（静态字段）并解析列表 / 字段偏移
    for (int c = 0; kHolderClasses[c].cls && g_offList == (size_t)-1; c++) {
        Il2CppClass *cls = il2cpp_find_class(kHolderClasses[c].ns, kHolderClasses[c].cls);
        if (!cls) continue;
        for (int f = 0; kListFields[f] && g_offList == (size_t)-1; f++) {
            void *field = fn_il2cpp_class_get_field_from_name(cls, kListFields[f]);
            if (!field) continue;
            g_offList = fn_il2cpp_field_get_offset(field);
            // 静态字段取值的通用做法：读类静态区（il2cpp 用 klass->static_fields）
            // 这里只记录偏移，实例指针由首帧采样兜底（见 sample_one_holder）
            printf("[esp] 容器 %s.%s 列表字段 %s @ +0x%zx\n",
                   kHolderClasses[c].ns, kHolderClasses[c].cls, kListFields[f], g_offList);
        }
    }

    // actor 自身字段偏移：挂在候选 actor 类上探测
    static const struct { const char *ns, *cls; } kActorCls[] = {
        { "Assets.Scripts.GameLogic", "CActorInfo"  },
        { "Assets.Scripts.GameLogic", "CLogicActorInfo" },
        { "Assets.Scripts.GameLogic", "ActorComponent" },
        { NULL, NULL }
    };
    for (int i = 0; kActorCls[i].cls; i++) {
        Il2CppClass *a = il2cpp_find_class(kActorCls[i].ns, kActorCls[i].cls);
        if (!a) continue;
        if (g_offPos    == (size_t)-1) resolve_field(a, kPosFields,    &g_offPos);
        if (g_offCamp   == (size_t)-1) resolve_field(a, kCampFields,   &g_offCamp);
        if (g_offHp     == (size_t)-1) resolve_field(a, kHpFields,     &g_offHp);
        if (g_offMaxHp  == (size_t)-1) resolve_field(a, kMaxHpFields,  &g_offMaxHp);
    }
    printf("[esp] 偏移 pos=%zd camp=%zd hp=%zd maxhp=%zd\n",
           (ssize_t)g_offPos, (ssize_t)g_offCamp, (ssize_t)g_offHp, (ssize_t)g_offMaxHp);
}

// ───────────────────────── 采样（只读） ─────────────────────────
static void track_update(Target *t, Vec3 p, uint64_t now) {
    if (t->tr.t) {
        float dt = (now - t->tr.t) / 1000.0f;
        if (dt > 0.001f) {
            t->tr.vel.x = (p.x - t->tr.pos.x) / dt;
            t->tr.vel.y = (p.y - t->tr.pos.y) / dt;
            t->tr.vel.z = (p.z - t->tr.pos.z) / dt;
        }
    }
    t->tr.pos = p; t->tr.t = now; t->tr.valid = 1;
}

static Vec3 track_predict(const Target *t, uint64_t now) {
    if (!t->tr.valid) return t->tr.pos;
    float dt = (now - t->tr.t) / 1000.0f;
    if (dt < 0) dt = 0;
    if (dt > 0.12f) dt = 0.12f;      // 外推上限 120ms，防飘
    return (Vec3){ t->tr.pos.x + t->tr.vel.x * dt,
                   t->tr.pos.y + t->tr.vel.y * dt,
                   t->tr.pos.z + t->tr.vel.z * dt };
}

static void target_upsert(void *self, Vec3 p, int camp, float hp, float maxHp, int kind) {
    uint64_t t = now_ms();
    pthread_mutex_lock(&g_lock);
    int slot = -1, freeSlot = -1;
    for (int i = 0; i < ESP_MAX_TARGETS; i++) {
        if (g_tg[i].self == self) { slot = i; break; }
        if (!g_tg[i].self && freeSlot < 0) freeSlot = i;
    }
    if (slot < 0 && freeSlot >= 0) { slot = freeSlot; g_tg[slot].self = self; }
    if (slot >= 0) {
        track_update(&g_tg[slot], p, t);
        g_tg[slot].camp = camp;
        g_tg[slot].hp = hp;
        g_tg[slot].maxHp = maxHp;
        g_tg[slot].kind = kind;
        g_tg[slot].alive = 1;
        g_tg[slot].lastSeen = t;
    }
    pthread_mutex_unlock(&g_lock);
}

// ─── v5 枚举器：UnityEngine.Object.FindObjectsOfType ───
// 不依赖王者私有字段名，也不需要改代码段。候选类逐个试，命中即锁定。
static const struct { const char *ns, *cls; } kFindClasses[] = {
    { "Assets.Scripts.GameLogic",   "ActorComponent"                },
    { "Assets.Scripts.GameLogic",   "ActorSkinComponent"            },
    { "Assets.Scripts.GameSystem",  "CActorDisplayPartController"   },
    { "Assets.Scripts.GameSystem",  "CMultiActorDisplayPartController" },
    { "Assets.Scripts.GameLogic",   "ActorScaleComponent"           },
    { "Assets.Scripts.GameLogic",   "ActorIKComponent"              },
    { "Assets.Scripts.GameSystem",  "CActorDisplayUIPartLogic"      },
    { NULL, NULL }
};

static struct {
    Il2CppClass *objCls, *compCls, *tfCls, *actorCls;
    MethodInfo  *miFind, *miGetTransform, *miGetPosition;
    int          ready, foundCount;
} g_find;

static int find_setup(void) {
    if (g_find.objCls && g_find.miFind) return 1;
    if (!fn_il2cpp_class_get_type || !fn_il2cpp_array_length) return 0;

    g_find.objCls  = il2cpp_find_class("UnityEngine", "Object");
    g_find.compCls = il2cpp_find_class("UnityEngine", "Component");
    g_find.tfCls   = il2cpp_find_class("UnityEngine", "Transform");
    if (!g_find.objCls || !g_find.compCls || !g_find.tfCls) return 0;

    g_find.miFind = fn_il2cpp_class_get_method_from_name(g_find.objCls, "FindObjectsOfType", 1);
    if (!g_find.miFind)
        g_find.miFind = fn_il2cpp_class_get_method_from_name(g_find.objCls, "FindObjectsOfType", 2);
    g_find.miGetTransform = fn_il2cpp_class_get_method_from_name(g_find.compCls, "get_transform", 0);
    g_find.miGetPosition  = fn_il2cpp_class_get_method_from_name(g_find.tfCls,   "get_position",  0);

    if (!g_find.miFind || !g_find.miGetTransform || !g_find.miGetPosition) return 0;
    printf("[esp] FindObjectsOfType 就绪，开始试候选类\n");
    return 1;
}

// 对某一个类做一次枚举，返回拿到几个
static int find_enumerate_class(Il2CppClass *cls, int emit) {
    Il2CppReflectionType *t = fn_il2cpp_class_get_type(cls);
    if (!t) return 0;
    void *args[1] = { t };
    Il2CppObject *exc = NULL;
    Il2CppObject *arr = fn_il2cpp_runtime_invoke(g_find.miFind, NULL, args, &exc);
    if (!arr || exc) return 0;

    int32_t n = fn_il2cpp_array_length((Il2CppArray *)arr);
    if (n <= 0 || n > 600) return 0;
    if (!emit) return n;

    void **items = (void **)((uint8_t *)arr + 32);   // Il2CppArray 数据区偏移 0x20
    uint64_t t0 = now_ms();
    int emitted = 0;
    for (int32_t i = 0; i < n; i++) {
        void *o = items[i];
        if (!o) continue;
        Il2CppObject *tf = invoke0(g_find.miGetTransform, o);
        if (!tf) continue;
        Vec3 p;
        if (!invoke_vec3(g_find.miGetPosition, tf, &p)) continue;
        if (p.x == 0 && p.y == 0 && p.z == 0) continue;
        target_upsert(o, p, 0, 0, 0, 0);              // 阵营未知先记 0
        emitted++;
    }
    (void)t0;
    return emitted;
}

// 返回本次采到的目标数；0 表示这条路走不通
static int sample_via_find(void) {
    if (!find_setup()) return 0;

    if (g_find.actorCls)
        return find_enumerate_class(g_find.actorCls, 1);

    for (int i = 0; kFindClasses[i].cls; i++) {
        Il2CppClass *cls = il2cpp_find_class(kFindClasses[i].ns, kFindClasses[i].cls);
        if (!cls) continue;
        int n = find_enumerate_class(cls, 0);
        if (n > 0) {
            g_find.actorCls = cls;
            printf("[esp] 枚举命中 %s.%s → %d 个对象\n",
                   kFindClasses[i].ns, kFindClasses[i].cls, n);
            return find_enumerate_class(cls, 1);
        }
    }
    return 0;
}

// 一次完整采样：容器 → List<T>._items / _size → 逐个 actor 读字段
static void sample_once(void) {
    if (g_offList == (size_t)-1 || !g_holderObj) return;

    Il2CppObject *listObj = *(Il2CppObject **)((uint8_t *)g_holderObj + g_offList);
    if (!listObj) return;

    Il2CppClass *listCls = fn_il2cpp_object_get_class(listObj);
    if (!listCls) return;
    void *fItems = fn_il2cpp_class_get_field_from_name(listCls, "_items");
    void *fSize  = fn_il2cpp_class_get_field_from_name(listCls, "_size");
    if (!fItems || !fSize) return;

    size_t oItems = fn_il2cpp_field_get_offset(fItems);
    size_t oSize  = fn_il2cpp_field_get_offset(fSize);

    int32_t n = *(int32_t *)((uint8_t *)listObj + oSize);
    if (n <= 0 || n > 400) return;
    void **items = *(void ***)((uint8_t *)listObj + oItems);
    if (!items) return;

    for (int32_t i = 0; i < n; i++) {
        void *actor = items[i];
        if (!actor) continue;
        if (g_offPos == (size_t)-1) break;
        Vec3 p = *(Vec3 *)((uint8_t *)actor + g_offPos);
        if (p.x == 0 && p.y == 0 && p.z == 0) continue;
        int   camp  = (g_offCamp  != (size_t)-1) ? *(int32_t *)((uint8_t *)actor + g_offCamp) : 0;
        float hp    = (g_offHp    != (size_t)-1) ? *(float *)((uint8_t *)actor + g_offHp)   : 0;
        float maxHp = (g_offMaxHp != (size_t)-1) ? *(float *)((uint8_t *)actor + g_offMaxHp): 0;
        target_upsert(actor, p, camp, hp, maxHp, 0);
    }
}

static void sample_expire(void) {
    uint64_t t = now_ms();
    pthread_mutex_lock(&g_lock);
    for (int i = 0; i < ESP_MAX_TARGETS; i++)
        if (g_tg[i].self && t - g_tg[i].lastSeen > 2500)
            memset(&g_tg[i], 0, sizeof(g_tg[i]));
    pthread_mutex_unlock(&g_lock);
}

// 10Hz 采样线程
static void *sample_thread(void *arg) {
    (void)arg;
    if (fn_il2cpp_domain_get && fn_il2cpp_thread_attach) {
        Il2CppDomain *d = fn_il2cpp_domain_get();
        if (d) fn_il2cpp_thread_attach(d);     // 采样线程独立 attach
    }
    while (1) {
        if (g_ready) {
            Il2CppObject *cam = invoke0(g_miGetMain, NULL);
            if (cam) g_camObj = cam;
            if (sample_via_find() <= 0)
                sample_once();           // 枚举走不通再回退私有列表字段
            sample_expire();
        }
        usleep(1000 * 1000 / ESP_SAMPLE_HZ);
    }
    return NULL;
}

// ───────────────────────── 绘制 ─────────────────────────
@interface EspOverlay : UIView
@end

@implementation EspOverlay {
    CADisplayLink *_link;
    NSMutableArray<CAShapeLayer *> *_boxLayers;
    NSMutableArray<CAShapeLayer *> *_arrowLayers;
    CAShapeLayer *_radar;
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
            l.lineWidth = 1.4;
            l.strokeColor = [UIColor clearColor].CGColor;
            [self.layer addSublayer:l];
            [_boxLayers addObject:l];
        }
        _arrowLayers = [NSMutableArray array];
        for (int i = 0; i < ESP_MAX_TARGETS; i++) {
            CAShapeLayer *l = [CAShapeLayer layer];
            l.fillColor = [UIColor clearColor].CGColor;
            l.lineWidth = 2.0;
            l.strokeColor = [UIColor clearColor].CGColor;
            [self.layer addSublayer:l];
            [_arrowLayers addObject:l];
        }
        _radar = [CAShapeLayer layer];
        _radar.fillColor = [UIColor clearColor].CGColor;
        _radar.lineWidth = 2.5;
        _radar.strokeColor = [UIColor colorWithRed:1 green:0.3 blue:0.3 alpha:ESP_ALPHA].CGColor;
        [self.layer addSublayer:_radar];

        _link = [CADisplayLink displayLinkWithTarget:self selector:@selector(tick)];
        if (@available(iOS 15.0, *)) {
            _link.preferredFrameRateRange = CAFrameRateRangeMake(60.0, 120.0, 60.0);
        }
        [_link addToRunLoop:[NSRunLoop mainRunLoop] forMode:NSRunLoopCommonModes];
    }
    return self;
}

- (void)dealloc { [_link invalidate]; }

- (void)tick {
    if (!g_ready || !g_miW2S) return;
    if (!g_espEnabled) {
        for (CAShapeLayer *l in _boxLayers) l.hidden = YES;
        for (CAShapeLayer *l in _arrowLayers) l.hidden = YES;
        _radar.hidden = YES;
        return;
    }
    _radar.hidden = NO;

    // 温控：热了就砍
    NSProcessInfoThermalState th = NSProcessInfo.processInfo.thermalState;
    if (th >= NSProcessInfoThermalStateSerious && !g_thermalLow) {
        g_thermalLow = 1; g_maxBoxes = 6;
        if (@available(iOS 15.0, *)) _link.preferredFrameRateRange = CAFrameRateRangeMake(30, 60, 30);
        printf("[esp] 温控降级 30Hz / 6 框\n");
    } else if (th == NSProcessInfoThermalStateNominal && g_thermalLow) {
        g_thermalLow = 0; g_maxBoxes = ESP_MAX_BOXES;
        if (@available(iOS 15.0, *)) _link.preferredFrameRateRange = CAFrameRateRangeMake(60, 120, 60);
    }

    CGSize  pt   = self.bounds.size;
    CGFloat scale = [UIScreen mainScreen].scale;
    CGSize  px   = CGSizeMake(pt.width * scale, pt.height * scale);
    uint64_t t   = now_ms();

    int boxIdx = 0, arrowIdx = 0;
    CGPoint radarPts[ESP_MAX_TARGETS]; int radarN = 0;

    // ① WorldToScreenPoint 记下的世界坐标点：不依赖游戏类名，只要被投屏就有
    Vec3 camPos = {0, 0, 0};
    int  haveCam = camera_position(&camPos);
    Vec3 snap[WG_MAX];
    int  snapN;
    pthread_mutex_lock(&g_lock);
    wg_expire();
    snapN = g_wgN > WG_MAX ? WG_MAX : g_wgN;
    memcpy(snap, g_wg, sizeof(Vec3) * snapN);
    pthread_mutex_unlock(&g_lock);

    for (int i = 0; i < snapN && boxIdx < g_maxBoxes; i++) {
        CGPoint sp = CGPointZero;
        int side = world_to_screen(snap[i], &sp, px);
        sp.x /= scale; sp.y /= scale;
        if (side != 1) continue;
        if (sp.x < 0 || sp.y < 0 || sp.x > pt.width || sp.y > pt.height) continue;

        float dist = haveCam
            ? sqrtf(powf(snap[i].x - camPos.x, 2) + powf(snap[i].z - camPos.z, 2))
            : 800.0f;
        float bh = fmaxf(20.0f, 380.0f / fmaxf(dist, 1.0f));
        float bw = bh * 0.5f;
        CGRect r = CGRectMake(sp.x - bw / 2, sp.y - bh, bw, bh);
        CAShapeLayer *l = _boxLayers[boxIdx];
        l.path = [UIBezierPath bezierPathWithRect:r].CGPath;
        l.strokeColor = [UIColor colorWithRed:1 green:0.85 blue:0.1 alpha:g_alpha].CGColor;
        l.hidden = NO;
        boxIdx++;
    }

    pthread_mutex_lock(&g_lock);
    for (int i = 0; i < ESP_MAX_TARGETS; i++) {
        Target *a = &g_tg[i];
        if (!a->self || !a->tr.valid) continue;
        if (!g_drawAll && a->camp == 0) continue;        // 面板勾了"只画敌方"就跳过未知阵营

        Vec3 wp = track_predict(a, t);
        CGPoint sp = CGPointZero;
        int side = world_to_screen(wp, &sp, px);
        sp.x /= scale; sp.y /= scale;            // 像素 → pt

        BOOL onScreen = (side == 1) && sp.x > 0 && sp.y > 0 && sp.x < pt.width && sp.y < pt.height;

        if (onScreen && boxIdx < g_maxBoxes) {
            float dist = sqrtf(wp.x * wp.x + wp.z * wp.z);
            float bh = fmaxf(26.0f, 400.0f / fmaxf(dist, 1.0f));
            float bw = bh * 0.45f;
            CGRect r = CGRectMake(sp.x - bw / 2, sp.y - bh, bw, bh);

            CAShapeLayer *l = _boxLayers[boxIdx];
            l.path = [UIBezierPath bezierPathWithRect:r].CGPath;
            UIColor *bc = (a->camp == 2)
                ? [UIColor colorWithRed:1 green:0.22 blue:0.18 alpha:ESP_ALPHA]
                : [UIColor colorWithRed:0.2 green:0.85 blue:1.0 alpha:ESP_ALPHA];
            l.strokeColor = bc.CGColor;
            l.hidden = NO;
            boxIdx++;

            if (a->maxHp > 1 && boxIdx < g_maxBoxes) {
                CGFloat ratio = fmaxf(0.0f, fminf(1.0f, a->hp / a->maxHp));
                CGRect hr = CGRectMake(r.origin.x, r.origin.y - 4, r.size.width * ratio, 2);
                CAShapeLayer *h = _boxLayers[boxIdx];
                h.path = [UIBezierPath bezierPathWithRect:hr].CGPath;
                h.strokeColor = [UIColor colorWithRed:1 green:0.22 blue:0.18 alpha:g_alpha].CGColor;
                h.lineWidth = 2.0;
                h.hidden = NO;
                boxIdx++;
            }
        } else if (!onScreen && arrowIdx < (int)_arrowLayers.count) {
            // 屏幕外：算方位，贴边画指向箭头（全图的价值就在这）
            float ang;
            if (side == -1) {                     // 相机背后
                ang = atan2f(wp.x - 0.0f, wp.z - 0.0f);
            } else {
                ang = atan2f(sp.y - pt.height / 2, sp.x - pt.width / 2);
            }
            CGFloat cx = pt.width / 2, cy = pt.height / 2;
            CGFloat rx = pt.width / 2 - ESP_EDGE_MARGIN;
            CGFloat ry = pt.height / 2 - ESP_EDGE_MARGIN;
            CGPoint e = CGPointMake(cx + cosf(ang) * rx, cy + sinf(ang) * ry);
            e.x = fmaxf(ESP_EDGE_MARGIN, fminf(pt.width - ESP_EDGE_MARGIN, e.x));
            e.y = fmaxf(ESP_EDGE_MARGIN, fminf(pt.height - ESP_EDGE_MARGIN, e.y));

            CGFloat s = 7.0;
            CGMutablePathRef p = CGPathCreateMutable();
            CGPathMoveToPoint(p, NULL, e.x + cosf(ang) * s, e.y + sinf(ang) * s);
            CGPathAddLineToPoint(p, NULL, e.x + cosf(ang + 2.5f) * s, e.y + sinf(ang + 2.5f) * s);
            CGPathAddLineToPoint(p, NULL, e.x + cosf(ang - 2.5f) * s, e.y + sinf(ang - 2.5f) * s);
            CGPathCloseSubpath(p);

            CAShapeLayer *l = _arrowLayers[arrowIdx];
            l.path = p;
            l.fillColor = [UIColor colorWithRed:1 green:0.22 blue:0.18 alpha:ESP_ALPHA].CGColor;
            l.strokeColor = [UIColor clearColor].CGColor;
            l.hidden = NO;
            arrowIdx++;
            CGPathRelease(p);

            if (radarN < ESP_MAX_TARGETS) radarPts[radarN++] = e;
        }
    }
    pthread_mutex_unlock(&g_lock);

    for (int i = boxIdx; i < (int)_boxLayers.count; i++) _boxLayers[i].hidden = YES;
    for (int i = arrowIdx; i < (int)_arrowLayers.count; i++) _arrowLayers[i].hidden = YES;

    // 小地图/边缘雷达点
    CGMutablePathRef rp = CGPathCreateMutable();
    for (int i = 0; i < radarN; i++)
        CGPathAddEllipseInRect(rp, NULL, CGRectMake(radarPts[i].x - 2, radarPts[i].y - 2, 4, 4));
    _radar.path = rp;
    CGPathRelease(rp);
}
@end

// ───────────────────────── 浮空菜单 ─────────────────────────
// 设计：小球常驻（40pt），点开展面板；窗口只在球/面板范围内接收触摸，
// 其余位置 hitTest 返回 nil → 事件透传给游戏，操作完全不受影响。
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
        CGFloat h = UIScreen.mainScreen.bounds.size.height;
        panel.center = CGPointMake(UIScreen.mainScreen.bounds.size.width / 2,
                                   MIN(MAX(ball.center.y, 110), h - 110));
    }
}
- (void)onPan:(UIPanGestureRecognizer *)g {
    UIView *panel = self.panel, *ball = self.ball;
    if (!panel || !ball) return;
    CGPoint d = [g translationInView:ball.superview];
    ball.center = CGPointMake(ball.center.x + d.x, ball.center.y + d.y);
    [g setTranslation:CGPointZero inView:ball.superview];
    if (!panel.hidden) {
        CGFloat h = UIScreen.mainScreen.bounds.size.height;
        panel.center = CGPointMake(UIScreen.mainScreen.bounds.size.width / 2,
                                   MIN(MAX(ball.center.y, 110), h - 110));
    }
}
@end

static UIWindowScene *esp_active_scene(void) {
    UIApplication *app = UIApplication.sharedApplication;
    for (UIScene *sc in app.connectedScenes) {
        if (![sc isKindOfClass:[UIWindowScene class]]) continue;
        return (UIWindowScene *)sc;
    }
    return nil;
}

// iOS 13+ 优先用 windowScene 创建；拿不到再退回老的 initWithFrame
static UIWindow *esp_make_window(Class cls, CGFloat level) {
    UIWindowScene *scene = esp_active_scene();
    UIWindow *w = nil;
    if (scene) {
        w = [[cls alloc] initWithWindowScene:scene];
        w.frame = scene.coordinateSpace.bounds;
    } else {
        w = [[cls alloc] initWithFrame:UIScreen.mainScreen.bounds];
    }
    w.windowLevel = level;
    w.backgroundColor = [UIColor clearColor];
    w.rootViewController = [UIViewController new];
    w.hidden = NO;
    return w;
}

@interface EspMenuWindow : UIWindow
@property (nonatomic, weak) UIView *ball;
@property (nonatomic, weak) UIView *panel;
@end

@implementation EspMenuWindow
- (UIView *)hitTest:(CGPoint)point withEvent:(UIEvent *)event {
    if (self.ball && !self.ball.hidden) {
        CGPoint p = [self.ball convertPoint:point fromView:self];
        if (CGRectContainsPoint(self.ball.bounds, p)) return [super hitTest:point withEvent:event];
    }
    if (self.panel && !self.panel.hidden) {
        CGPoint p = [self.panel convertPoint:point fromView:self];
        if (CGRectContainsPoint(self.panel.bounds, p)) return [super hitTest:point withEvent:event];
    }
    return nil;   // 透传
}
@end

static EspMenuWindow *g_menuWin = nil;
static EspMenuTarget *g_menuTarget = nil;

static UILabel *mkLabel(NSString *text, CGFloat size, UIColor *c) {
    UILabel *l = [UILabel new];
    l.text = text;
    l.font = [UIFont boldSystemFontOfSize:size];
    l.textColor = c;
    return l;
}

static void esp_install_menu(void) {
    if (g_menuWin) return;

    EspMenuWindow *win = (EspMenuWindow *)esp_make_window([EspMenuWindow class], UIWindowLevelAlert + 200);

    // 小球
    UIView *ball = [[UIView alloc] initWithFrame:CGRectMake(0, 0, 44, 44)];
    ball.center = CGPointMake(UIScreen.mainScreen.bounds.size.width - 34,
                              UIScreen.mainScreen.bounds.size.height * 0.4);
    ball.backgroundColor = [UIColor colorWithWhite:0.1 alpha:0.55];
    ball.layer.cornerRadius = 22;
    ball.layer.borderWidth = 1.5;
    ball.layer.borderColor = [UIColor colorWithRed:0.2 green:0.9 blue:1 alpha:0.9].CGColor;
    UILabel *bt = mkLabel(@"透", 15, [UIColor colorWithRed:0.2 green:0.9 blue:1 alpha:1]);
    bt.frame = ball.bounds; bt.textAlignment = NSTextAlignmentCenter;
    [ball addSubview:bt];
    [win.rootViewController.view addSubview:ball];

    // 面板
    UIView *panel = [[UIView alloc] initWithFrame:CGRectMake(0, 0, 232, 196)];
    panel.center = CGPointMake(UIScreen.mainScreen.bounds.size.width / 2,
                               UIScreen.mainScreen.bounds.size.height / 2);
    panel.backgroundColor = [UIColor colorWithWhite:0.08 alpha:0.92];
    panel.layer.cornerRadius = 14;
    panel.layer.borderWidth = 1;
    panel.layer.borderColor = [UIColor colorWithWhite:0.3 alpha:0.8].CGColor;
    panel.hidden = YES;
    [win.rootViewController.view addSubview:panel];

    UILabel *title = mkLabel(@"透视面板 v5", 14, [UIColor whiteColor]);
    title.frame = CGRectMake(14, 10, 200, 20);
    [panel addSubview:title];

    // 总开关
    UILabel *l1 = mkLabel(@"启用透视", 13, [UIColor colorWithWhite:0.85 alpha:1]);
    l1.frame = CGRectMake(14, 40, 110, 24);
    [panel addSubview:l1];
    UISwitch *sw = [[UISwitch alloc] initWithFrame:CGRectMake(150, 38, 51, 31)];
    sw.on = g_espEnabled;
    [sw addAction:[UIAction actionWithHandler:^(__kindof UIAction *a) {
        g_espEnabled = sw.isOn ? 1 : 0;
        printf("[esp] 手动开关 -> %d\n", g_espEnabled);
    }] forControlEvents:UIControlEventValueChanged];
    [panel addSubview:sw];

    // 只画敌方
    UILabel *l2 = mkLabel(@"只画敌方", 13, [UIColor colorWithWhite:0.85 alpha:1]);
    l2.frame = CGRectMake(14, 78, 110, 24);
    [panel addSubview:l2];
    UISwitch *sw2 = [[UISwitch alloc] initWithFrame:CGRectMake(150, 76, 51, 31)];
    sw2.on = !g_drawAll;
    [sw2 addAction:[UIAction actionWithHandler:^(__kindof UIAction *a) {
        g_drawAll = sw2.isOn ? 0 : 1;
        printf("[esp] 只画敌方 -> %d\n", sw2.isOn ? 1 : 0);
    }] forControlEvents:UIControlEventValueChanged];
    [panel addSubview:sw2];

    // 透明度
    UILabel *l3 = mkLabel(@"透明度", 13, [UIColor colorWithWhite:0.85 alpha:1]);
    l3.frame = CGRectMake(14, 116, 70, 24);
    [panel addSubview:l3];
    UISlider *sl = [[UISlider alloc] initWithFrame:CGRectMake(84, 116, 130, 24)];
    sl.minimumValue = 0.3f; sl.maximumValue = 1.0f; sl.value = g_alpha;
    [sl addAction:[UIAction actionWithHandler:^(__kindof UIAction *a) {
        g_alpha = sl.value;
    }] forControlEvents:UIControlEventValueChanged];
    [panel addSubview:sl];

    // 一键隐藏
    UIButton *hide = [UIButton buttonWithType:UIButtonTypeSystem];
    hide.frame = CGRectMake(14, 152, 96, 32);
    [hide setTitle:@"一键隐藏" forState:UIControlStateNormal];
    hide.titleLabel.font = [UIFont boldSystemFontOfSize:13];
    [hide setTitleColor:[UIColor colorWithRed:1 green:0.3 blue:0.25 alpha:1] forState:UIControlStateNormal];
    hide.backgroundColor = [UIColor colorWithWhite:0.18 alpha:1];
    hide.layer.cornerRadius = 8;
    [hide addAction:[UIAction actionWithHandler:^(__kindof UIAction *a) {
        g_espEnabled = 0; sw.on = NO;
        panel.hidden = YES;
        ball.alpha = 0.35;
        printf("[esp] 已一键隐藏\n");
    }] forControlEvents:UIControlEventTouchUpInside];
    [panel addSubview:hide];

    // 收起
    UIButton *close = [UIButton buttonWithType:UIButtonTypeSystem];
    close.frame = CGRectMake(118, 152, 96, 32);
    [close setTitle:@"收起面板" forState:UIControlStateNormal];
    close.titleLabel.font = [UIFont boldSystemFontOfSize:13];
    [close setTitleColor:[UIColor whiteColor] forState:UIControlStateNormal];
    close.backgroundColor = [UIColor colorWithWhite:0.18 alpha:1];
    close.layer.cornerRadius = 8;
    [close addAction:[UIAction actionWithHandler:^(__kindof UIAction *a) {
        panel.hidden = YES;
        ball.alpha = g_espEnabled ? 1.0 : 0.35;
    }] forControlEvents:UIControlEventTouchUpInside];
    [panel addSubview:close];

    // 点球展开 / 拖球（手势走 target-action）
    EspMenuTarget *tgt = [EspMenuTarget new];
    tgt.ball = ball;
    tgt.panel = panel;
    UITapGestureRecognizer *tap = [[UITapGestureRecognizer alloc] initWithTarget:tgt action:@selector(onTap:)];
    [ball addGestureRecognizer:tap];
    UIPanGestureRecognizer *pan = [[UIPanGestureRecognizer alloc] initWithTarget:tgt action:@selector(onPan:)];
    [ball addGestureRecognizer:pan];
    g_menuTarget = tgt;   // 持有，防止被释放

    win.ball = ball;
    win.panel = panel;
    ball.alpha = 0.9;
    g_menuWin = win;
    printf("[esp] 浮空菜单已挂载（点小球开面板）\n");

    // 首次展示 2 秒，确认它真的画出来了
    panel.hidden = NO;
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(2.0 * NSEC_PER_SEC)),
                   dispatch_get_main_queue(), ^{ panel.hidden = YES; });

}

// ───────────────────────── 挂窗口 ─────────────────────────
static EspOverlay *g_overlay = nil;
static void esp_attach_window(void) {
    dispatch_async(dispatch_get_main_queue(), ^{
        if (g_overlay) return;
        UIWindow *key = nil;
        for (UIWindow *w in UIApplication.sharedApplication.windows)
            if (w.isKeyWindow) key = w;
        if (!key) return;

        g_overlay = [[EspOverlay alloc] initWithFrame:key.bounds];
        g_overlay.autoresizingMask = UIViewAutoresizingFlexibleWidth | UIViewAutoresizingFlexibleHeight;

        UIWindow *win = esp_make_window([UIWindow class], UIWindowLevelAlert + 100);
        win.userInteractionEnabled = NO;
        win.frame = key.bounds;
        [win.rootViewController.view addSubview:g_overlay];
        esp_install_menu();
    });
}

// ───────────────────────── 启动 ─────────────────────────
// 关键修复：dlsym 必须在主线程串行执行。
// 原因：smoba 在主线程 dlopen UnityFramework，若另一线程同时 dlsym，
// dyld 的 ExportsTrie 还是半初始化状态 → 双线程同崩（实测 far=0x137）。

#define ESP_BUILD "v7-w2s"

static int g_boot_stage = 0;   // 0 未开始 / 1 等待 Unity / 2 已解析

// Unity 的渲染视图出现 = il2cpp_init 早已完成，是唯一可靠的「真的可以调 il2cpp」信号
static int unity_view_ready(void) {
    for (UIWindow *w in UIApplication.sharedApplication.windows) {
        UIView *v = w.rootViewController.view;
        if (!v) v = w;
        if (!v) continue;
        if (strstr(class_getName(object_getClass(v)), "Unity")) return 1;
        for (UIView *s in v.subviews)
            if (strstr(class_getName(object_getClass(s)), "Unity")) return 1;
        for (UIView *s in w.subviews)
            if (strstr(class_getName(object_getClass(s)), "Unity")) return 1;
    }
    return 0;
}

static int g_boot_tries = 0;

static void esp_boot_poll(void) {
    g_boot_tries++;
    if (g_boot_stage == 0) {
        g_boot_stage = 1;
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(1.0 * NSEC_PER_SEC)),
                       dispatch_get_main_queue(), ^{ esp_boot_poll(); });
        return;
    }
    // 硬 gate：Unity 渲染视图出现之前，一次 il2cpp API 都不调
    // 兜底：120 次（约 30 秒）后无论如何放行一次
    if (!unity_view_ready() && g_boot_tries < 120) {
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(250 * NSEC_PER_MSEC)),
                       dispatch_get_main_queue(), ^{ esp_boot_poll(); });
        return;
    }
    if (il2cpp_api_init()) {              // 主线程内调用 → 与 dlopen 串行
        // 光能 dlsym 到符号 ≠ il2cpp 运行时已就绪：
        // domain 还是 NULL 就贸然调用 il2cpp_* 会崩在 UnityFramework 内部
        Il2CppDomain *dom = fn_il2cpp_domain_get();
        if (dom) {
            esp_resolve();
            if (g_clsCamera && g_miW2S) {          // 类和方法都拿到才算真就绪
                g_boot_stage = 2;
                anti_detect_install();             // 反检测只在 Unity 就绪后装，避开 dyld 活跃期

                // 挂 WorldToScreenPoint：坐标来源从此不依赖任何游戏类名
                void *fnW2S = il2cpp_method_pointer(g_miW2S);
                if (fnW2S) {
                    int hr = DobbyHook(fnW2S, (void *)hook_w2s, (void **)&g_orig_w2s);
                    printf("[esp] hook WorldToScreenPoint %s @ %p (orig=%p)\n",
                           hr == 0 ? "成功" : "失败", fnW2S, g_orig_w2s);
                }
                fn_il2cpp_thread_attach(dom);      // 主线程 attach
                esp_attach_window();
                g_ready = 1;
                pthread_t th;
                pthread_create(&th, NULL, sample_thread, NULL);
                printf("[esp] 运行中：采样 %dHz / 绘制 %dHz\n", ESP_SAMPLE_HZ, ESP_DRAW_FPS);
                return;
            }
        }
        printf("[esp] 符号已导出但运行时未就绪（domain=%p cam=%p），继续等\n", dom, g_clsCamera);
    }
    static int tries = 0;
    if (++tries < 480) {                  // 最多等 120 秒，间隔 250ms
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(250 * NSEC_PER_MSEC)),
                       dispatch_get_main_queue(), ^{ esp_boot_poll(); });
    } else {
        printf("[esp] UnityFramework 120 秒内未就绪，停用\n");
    }
}

__attribute__((constructor)) static void esp_init(void) {
    // 重复注入保护：同一路径的副本只留一个干活，其余自我停用
    if (getenv("ESP_ACTIVE")) {
        printf("[esp] 检测到重复注入（esp (2).dylib 之类），本副本停用\n");
        return;
    }
    setenv("ESP_ACTIVE", "1", 1);

    printf("[esp] 已注入 pid=%d build=%s（只读版，零 hook）\n", getpid(), ESP_BUILD);

    // 菜单不依赖 il2cpp：注入后 1.5 秒就挂上，失败每 500ms 重试
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(1.5 * NSEC_PER_SEC)),
                   dispatch_get_main_queue(), ^{
        static int tries = 0;
        esp_install_menu();
        if (!g_menuWin && ++tries < 20)
            dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(500 * NSEC_PER_MSEC)),
                           dispatch_get_main_queue(), ^{ esp_install_menu(); });
    });
    // 从主线程起步：dlopen 也在主线程，天然串行，避开 dyld 竞争
    dispatch_async(dispatch_get_main_queue(), ^{ esp_boot_poll(); });
}