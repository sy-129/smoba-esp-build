# 王者荣耀 12.1.1.1 · iOS 27 透视注入工程

目标：`com.tencent.smoba` 12.1.1.1（2026-09-22 上线），iPhone 16 Pro / iOS 27.0.1。
本工程只动**可执行层**，`Data/` 下 408 个资源文件（含 1.07GB 的 `9_0.db`）一个字节不碰。

## 静态事实（本次实测，不是猜的）

| 项 | 值 |
|---|---|
| bundleId | `com.tencent.smoba` |
| 主二进制 | `Payload/smoba.app/smoba`，**1,776,912 字节**，thin **arm64**（cputype 0x100000C, sub 0） |
| 加密 | `LC_ENCRYPTION_INFO_64` 的 cryptoff/cryptsize 全是 **0** → 已脱壳，可直接静态分析 |
| 引擎 | `Frameworks/UnityFramework.framework/UnityFramework`，**374,880,544 字节**，thin arm64 |
| 加载方式 | smoba 的 21 条 `LC_LOAD_DYLIB` 里**没有** UnityFramework → 运行时 `dlopen`，注入后必须等它 |
| il2cpp | `Data/Managed/Metadata/global-metadata.dat`，**58,671,028 字节**，version **29** |
| 规模 | 类型 **64,086** / 方法 **416,601** / 字段 **442,384** / 字符串 2,911,097 |
| 安全组件 | `Frameworks/tersafe.framework`（腾讯 ACE/TenProtect）+ `cimgui.framework` |

## 关键符号（从 v29 元数据实导）

类（命名空间已确认）：
- `Assets.Scripts.GameLogic.ActorManager` / `ActorLinker` / `ActorHelper` / `CActorInfo` / `CLogicActorInfo`
- `Assets.Scripts.GameLogic.DataCenter.ActorDataCenter`
- `Assets.Scripts.GameSystem.CActorDisplaySystem` / `CActorDisplaySupportImpl`
- `Assets.Scripts.GameLogic.Dimension.DimensionActorMgr`

成员名（全量串表命中）：
`get_UnityPosition`、`get_worldPosition`、`get_Position`、`get_IsAlive`、`get_isAlive`、
`get_PlayerCamp`、`get_Camp`、`get_CampType`、`get_ActorHp`、`get_actorHp`、`get_MaxHp`、
`get_HpRatio`、`get_LogicVisible`、`get_LastVisibleLocation`、`get_LastVisibleFrameNo`、
`get_PositionInCamera`、`get_MiniMapVisible`、`WorldToScreenPoint`、`WorldToScreenPoint_Injected`

> 王者对 `global-metadata.dat` 做过偏移扰动：字符串段的偏移表普遍右漂 1~5 字节，
> 方法表的 `methodStart` 在头部类型里是 `0xFFFFFFFF`。所以**不要靠硬编码 RVA / 静态 dump 出的偏移**，
> 一律走 `il2cpp_class_get_method_from_name` 运行时按名解析 —— 这也是 `src/esp.mm` 的设计前提。

## 文件

```
src/esp.mm              主注入体：相机投影 + 实体采集 + CAShapeLayer 绘制
src/il2cpp_api.h/.mm    dlsym 版 il2cpp API，零硬编码 RVA
src/hook.h/.mm          Dobby / Substrate 双后端 inline hook
src/anti_detect.c       7 项检测面清理（ptrace/sysctl/dyld/entitlement/getenv/dlopen/access）
inject.sh               insert_dylib + ldid 全量重签 + 打回 IPA
Makefile                theos（rootless 可切）+ `make dylib` 裸 dylib 双出口
deps.sh                 fishhook / Dobby / insert_dylib / ldid 一键拉齐
Entitlements.plist      签名用 entitlement（含 skip-library-validation / dynamic-codesigning）
scan/il2cpp_dump.py     v29 元数据离线解析器（类名 / 命名空间 / 字段）
```

## 开工顺序

```bash
# 0) 只做一次：拉依赖（macOS 上）
./deps.sh

# 1) 出 dylib
make dylib            # → build/esp.dylib（arm64）
#   或走 theos 打包
THEOS=/opt/theos make package

# 2) 注入 + 重签 + 打包
chmod +x inject.sh
./inject.sh com.tencent.smoba_12.1.1.1-decrypted.ipa build/esp.dylib smoba_esp.ipa

# 3) 装到 16 Pro（AltStore / 爱思 / Xcode 均可）
```

## 运行期行为

1. `__attribute__((constructor))` 立刻起后台线程等 UnityFramework（最多 60 秒）。
2. `il2cpp_api_init()` 用 `dlsym(RTLD_DEFAULT, ...)` 拿 17 个导出，缺一个就重试。
3. `il2cpp_thread_attach(domain)` —— **不 attach 直接崩**，这条最容易漏。
4. 解析 `UnityEngine.Camera` 的 `get_main` / `WorldToScreenPoint`，每帧刷新相机实例（观战/切镜头会变）。
5. 遍历 `kActorClasses` 找第一个能挂钩的坐标 getter，挂上后：`this` 做去重键，顺手取阵营/血量/存活。
6. `CADisplayLink` 60Hz 重绘，`UIWindow(windowLevel: Alert+100)` + `userInteractionEnabled = NO`，不挡操作。

## 16 Pro 适配点

- 逻辑分辨率 402×874 pt @3x（1206×2622 物理像素）。投影结果必须除以 `UIScreen.mainScreen.scale` 再画。
- `WorldToScreenPoint` 返回的是**像素坐标、左下原点**，所以要 `y = height - y`（代码里已做）。
- 横屏 Dynamic Island 在左侧：要贴边的元素加 `safeAreaInsets.left` 偏移。
- 框高用 `420 / 距离` 拟合，随距离衰减；实机微调这一个常量就够。

## 反检测覆盖（tersafe）

| 检测手法 | 处理 |
|---|---|
| `ptrace(PT_DENY_ATTACH)` | 吞掉 request==31 |
| `sysctl(KERN_PROC*)` | 清零 `kp_proc.p_flag`（抹 P_TRACED / CS_DEBUGGED） |
| `_dyld_get_image_name` | 命中 esp/Dobby/substrate/frida 的路径改报 UIKit |
| `SecTaskCopyValueForEntitlement` | 返回 `1586101358.com.tencent.smoba` |
| `getenv("DYLD_*")` | 一律 NULL |
| `dlopen("...substrate/frida/Dobby")` | 返回 NULL，让探测认为无框架 |
| `access("/var/jb" ...)` | 返回 -1 |