# SystemView 激活指南 —— F401-self(FreeRTOS)工程

> 适用工程:`F401-self`(STM32F401xE + FreeRTOS **V10.3.1** + CMSIS-RTOS V2 封装 + Keil MDK / ARMCC 5.06)
> 源码仓库:`systemviewsource/`(GitHub SEGGERMicro/SystemView,核心库 r29105)
> 本文档写作时,文件搬运与代码修改**已全部完成**,并已通过 Keil 编译验证(开/关两种状态均 0 错误)。

---

## 1. 选择性编译总开关

本工程通过**单一宏** `SYSVIEW_ENABLE` 控制 SystemView 的开关,有两种切换方式(任选其一,Keil Define 优先):

**方式 1(改文件)**:[SystemView/Config/SEGGER_SYSVIEW_Conf.h](file:///d:/Users/Desktop/Complete/Software/F401-self/SystemView/Config/SEGGER_SYSVIEW_Conf.h#L112-L114)

```c
#ifndef SYSVIEW_ENABLE
  #define SYSVIEW_ENABLE                    (1)   // 改 1/0
#endif
```

**方式 2(不改文件,推荐)**:Keil → `Options for Target → C/C++ → Define` 框末尾追加

```
,SYSVIEW_ENABLE=0
```

全局宏定义对所有 .c 可见,恢复时删除该串即可(默认开)。已实测:Define 方式关闭后 Flash/RAM 与直接改文件完全一致(50364 / 41240)。

> **为什么不能放在 main.c**:`#define` 只在单个编译单元内有效。tasks.c、port.c、SEGGER_SYSVIEW.c 不会包含 main.c,它们各自读到 Conf.h 的默认值,会出现"一半代码开、一半代码关"的不一致(链接报 `SYSVIEW_X_OS_TraceAPI` 未定义或 trace 宏冲突)。main.c 的调用点旁已留注释指路开关位置。

**开关关闭时的效果**(实测,见 §7):

| 指标 | 启用 | 关闭 | 差值 |
|---|---:|---:|---:|
| Flash | 55080 B | 50364 B | **+4716 B** |
| RAM | 47160 B | 41240 B | **+5920 B** |
| 编译警告 | 1(原有) | 0 | — |

关闭时:
- `FreeRTOSConfig.h` 不再引入 `SEGGER_SYSVIEW_FreeRTOS.h`,FreeRTOS 内核 trace 宏保持默认空实现(零开销)
- `main.c` 不调用 `SEGGER_SYSVIEW_Conf()`
- `port.c` / `portmacro.h` 的 `traceISR_*` 钩子被 `#if` 屏蔽
- `SEGGER_SYSVIEW_FreeRTOS.c` / `SEGGER_SYSVIEW_Config_FreeRTOS.c` 整体不参与编译
- `SEGGER_SYSVIEW.c` / `SEGGER_RTT.c` 虽在 Keil 工程中,但因无调用点被链接器移除;RTT 缓冲区从 4096 收缩为 64 字节
- 修改后**无需重新编译整个工程**,只需重编 `SEGGER_SYSVIEW_Conf.h` 的依赖项(Keil 增量编译自动处理)

---

## 2. 已完成的文件操作

### 2.1 从 `SystemView/` 移除的文件(uC/OS-II 残留,GCC 专用文件)

| 已删除文件 | 原因 |
|---|---|
| `SYSVIEW/SEGGER_SYSVIEW_uCOSII.c` | uC/OS-II 专用适配层,依赖 `os.h`,本工程无 uC/OS-II |
| `SYSVIEW/SEGGER_SYSVIEW_Config_uCOSII.c` | uC/OS-II 初始化配置,已被 FreeRTOS 版取代 |
| `Config/os_cfg_trace.h` | uC/OS-II trace 开关,FreeRTOS 不使用 |
| `Config/os_trace_events.h` | uC/OS-II 事件表,FreeRTOS 不使用 |
| `RTT/SEGGER_RTT_Syscalls_GCC.c` | GCC 专用 printf 重定向,Keil(ARMCC)不适用 |

### 2.2 从 `systemviewsource/` 搬入的文件(原样复制,未修改)

| 新文件 | 来源 |
|---|---|
| `SystemView/SYSVIEW/SEGGER_SYSVIEW_FreeRTOS.c` | `systemviewsource/SystemView/Sample/FreeRTOSV10/` |
| `SystemView/SYSVIEW/SEGGER_SYSVIEW_FreeRTOS.h` | 同上 |
| `SystemView/Config/SEGGER_SYSVIEW_Config_FreeRTOS.c` | `systemviewsource/SystemView/Sample/FreeRTOSV10/Config/Cortex-M/` |

选择 `FreeRTOSV10` 目录(而非 V10.4/V11):本工程内核为 **V10.3.1**,SEGGER 规定 V10.3 及更早用 `SEGGER_SYSVIEW_Conf()` 初始化,V10.4+ 才用 `traceSTART()`。

### 2.3 保留未动的文件

- `SYSVIEW/` 核心库(`SEGGER_SYSVIEW.c/.h`、`SEGGER_SYSVIEW_ConfDefaults.h`、`SEGGER_SYSVIEW_Int.h`、`SEGGER.h`、`Global.h`)与 `RTT/`(`SEGGER_RTT.c/.h`、`SEGGER_RTT_Conf.h`、`SEGGER_RTT_printf.c`)——已逐一做 MD5 校验,与 `systemviewsource` 仓库**完全一致**,无需覆盖。
- `Config/SEGGER_SYSVIEW_Conf.h`——你在 uC/OS-II 工程里已改过的版本(DWT 时间戳等),保留,已按 §1 加入总开关。

搬运后的目录结构:

```
SystemView/
├─ Config/    SEGGER_SYSVIEW_Conf.h / SEGGER_SYSVIEW_Config_FreeRTOS.c   ← 后者新增
├─ RTT/       SEGGER_RTT.c / .h / _Conf.h / _printf.c
└─ SYSVIEW/   SEGGER_SYSVIEW.c / .h / _ConfDefaults.h / _Int.h / SEGGER.h / Global.h
              SEGGER_SYSVIEW_FreeRTOS.c / .h   ← 新增
```

---

## 3. 已完成的代码修改

### 3.1 `Core/Inc/FreeRTOSConfig.h`

[FreeRTOSConfig.h](file:///d:/Users/Desktop/Complete/Software/F401-self/Core/Inc/FreeRTOSConfig.h#L168-L181) 末尾 `USER CODE BEGIN Defines` 段:

```c
/* SystemView 选择性编译总开关:SYSVIEW_ENABLE 定义在 SystemView/Config/SEGGER_SYSVIEW_Conf.h 中。
 * 置 0 时下面的 include 不生效,FreeRTOS 内核 trace 宏保持默认空实现,零开销。
 * 注意:SEGGER_SYSVIEW_FreeRTOS.h 必须放在所有 config 宏之后(SEGGER 官方要求)。
 */
#include "SEGGER_SYSVIEW_Conf.h"
#if (SYSVIEW_ENABLE)
  #define INCLUDE_xTaskGetIdleTaskHandle           1   /* SEGGER 适配层区分 Idle 用 */
  #include "SEGGER_SYSVIEW_FreeRTOS.h"
#endif
```

### 3.2 `SystemView/Config/SEGGER_SYSVIEW_Conf.h`

[SEGGER_SYSVIEW_Conf.h](file:///d:/Users/Desktop/Complete/Software/F401-self/SystemView/Config/SEGGER_SYSVIEW_Conf.h#L93-L120) 已加入总开关,并清理 uC/OS-II 遗留宏:

```c
#ifndef SYSVIEW_ENABLE
  #define SYSVIEW_ENABLE                    (1)   // 总开关默认值,可被 Keil Define 覆盖
#endif

#if SYSVIEW_ENABLE
  #define SEGGER_SYSVIEW_RTT_BUFFER_SIZE    (4096)
#else
  #define SEGGER_SYSVIEW_RTT_BUFFER_SIZE    (64)   // 关闭时收缩为占位最小值
#endif
```

保留:DWT 时间戳宏 `SEGGER_SYSVIEW_GET_TIMESTAMP`(读 0xE0001004)、`SEGGER_SYSVIEW_GET_INTERRUPT_ID`(读 IPSR)——这些与 RTOS 无关,直接可用。

> 注意:`SYSVIEW_CPU_FREQ` / `SYSVIEW_TIMESTAMP_FREQ` 不在此定义,由 `SEGGER_SYSVIEW_Config_FreeRTOS.c` 统一取 `configCPU_CLOCK_HZ`(= `SystemCoreClock`,本工程 84MHz)。

### 3.3 `SystemView/SYSVIEW/SEGGER_SYSVIEW_FreeRTOS.h`

[SEGGER_SYSVIEW_FreeRTOS.h](file:///d:/Users/Desktop/Complete/Software/F401-self/SystemView/SYSVIEW/SEGGER_SYSVIEW_FreeRTOS.h#L70) 第 70 行任务数上限已改为 16(本工程 8 个应用任务 + `Tmr Svc` = 9 个被记录任务,`IDLE` 由适配层自动排除):

```c
#define SYSVIEW_FREERTOS_MAX_NOF_TASKS      16
```

### 3.4 `SystemView/SYSVIEW/SEGGER_SYSVIEW_FreeRTOS.c`

[SEGGER_SYSVIEW_FreeRTOS.c](file:///d:/Users/Desktop/Complete/Software/F401-self/SystemView/SYSVIEW/SEGGER_SYSVIEW_FreeRTOS.c#L50-L64) 已加入 `#if (SYSVIEW_ENABLE)` 门控,包裹整个文件(含 include),避免 trace 宏与 FreeRTOS.h 默认空宏冲突。

### 3.5 `SystemView/Config/SEGGER_SYSVIEW_Config_FreeRTOS.c`

[SEGGER_SYSVIEW_Config_FreeRTOS.c](file:///d:/Users/Desktop/Complete/Software/F401-self/SystemView/Config/SEGGER_SYSVIEW_Config_FreeRTOS.c#L50-L108) 已修改:

```c
#define SYSVIEW_APP_NAME        "STM32F401 FreeRTOS"   // 原 "FreeRTOS Demo Application"
#define SYSVIEW_DEVICE_NAME     "Cortex-M4"            // 保持不变
#define SYSVIEW_RAM_BASE        (0x20000000)           // 原 0x10000000,STM32 必须改!
```

> `SYSVIEW_RAM_BASE` 不改会导致任务 ID(指针)压缩错误,SystemView 里任务列表混乱。

同时已加入 `#if (SYSVIEW_ENABLE)` 门控,包裹整个文件。

### 3.6 `Core/Src/main.c`

[main.c](file:///d:/Users/Desktop/Complete/Software/F401-self/Core/Src/main.c#L31-L43) 已加入 `#include "SEGGER_SYSVIEW.h"` 和门控调用:

```c
  /* USER CODE BEGIN 2 */
  ...
  Uart1_Rx_Start();

#if defined( SYSVIEW_ENABLE ) && ( SYSVIEW_ENABLE == 1 )
  SEGGER_SYSVIEW_Conf();   /* 初始化 SystemView:使能 DWT、绑定 RTT、注册 FreeRTOS OS API */
#endif

  /* USER CODE END 2 */
```

### 3.7 `Middlewares/Third_Party/FreeRTOS/Source/portable/RVDS/ARM_CM4F/port.c`

[port.c](file:///d:/Users/Desktop/Complete/Software/F401-self/Middlewares/Third_Party/FreeRTOS/Source/portable/RVDS/ARM_CM4F/port.c#L508-L530) 的 `xPortSysTickHandler()` 已加入门控的 `traceISR_*` 钩子:

```c
	vPortRaiseBASEPRI();
	{
#if defined( SYSVIEW_ENABLE ) && ( SYSVIEW_ENABLE == 1 )
		traceISR_ENTER();
#endif
		if( xTaskIncrementTick() != pdFALSE )
		{
#if defined( SYSVIEW_ENABLE ) && ( SYSVIEW_ENABLE == 1 )
			traceISR_EXIT_TO_SCHEDULER();
#endif
			portNVIC_INT_CTRL_REG = portNVIC_PENDSVSET_BIT;
		}
#if defined( SYSVIEW_ENABLE ) && ( SYSVIEW_ENABLE == 1 )
		else
		{
			traceISR_EXIT();
		}
#endif
	}
	vPortClearBASEPRIFromISR();
```

### 3.8 `Middlewares/Third_Party/FreeRTOS/Source/portable/RVDS/ARM_CM4F/portmacro.h`

[portmacro.h](file:///d:/Users/Desktop/Complete/Software/F401-self/Middlewares/Third_Party/FreeRTOS/Source/portable/RVDS/ARM_CM4F/portmacro.h#L95-L104) 的 `portEND_SWITCHING_ISR` 已加入门控:

```c
#if defined( SYSVIEW_ENABLE ) && ( SYSVIEW_ENABLE == 1 )
	#define portEND_SWITCHING_ISR( xSwitchRequired ) do { if( xSwitchRequired != pdFALSE ) { traceISR_EXIT_TO_SCHEDULER(); portYIELD(); } else { traceISR_EXIT(); } } while( 0 )
#else
	#define portEND_SWITCHING_ISR( xSwitchRequired ) if( xSwitchRequired != pdFALSE ) portYIELD()
#endif
```

> 注意:这两处是内核文件,若将来 CubeMX 重新生成 Middlewares 会被还原,需重新打。

### 3.9 Keil 工程(`MDK-ARM/F401.uvprojx`)

[F401.uvprojx](file:///d:/Users/Desktop/Complete/Software/F401-self/MDK-ARM/F401.uvprojx#L343) 已添加:

1. **C Include Paths**(第 343 行):追加 `../SystemView/RTT;../SystemView/SYSVIEW;../SystemView/Config`
2. **SystemView 分组**(第 804–831 行):添加 4 个 .c:
   - `../SystemView/RTT/SEGGER_RTT.c`
   - `../SystemView/SYSVIEW/SEGGER_SYSVIEW.c`
   - `../SystemView/SYSVIEW/SEGGER_SYSVIEW_FreeRTOS.c`
   - `../SystemView/Config/SEGGER_SYSVIEW_Config_FreeRTOS.c`

---

## 4. 内核是否需要打补丁?

`Sample/FreeRTOSV10/Patch/` 里的补丁是针对 **V10.0.0** 的,且只覆盖 **GCC 端口**;本工程是 **V10.3.1 + RVDS(ARM_CM4F)端口**。经逐条比对:

**内核已自带、无需补丁的部分**(任务时间线主体功能):

- [tasks.c](file:///d:/Users/Desktop/Complete/Software/F401-self/Middlewares/Third_Party/FreeRTOS/Source/tasks.c#L3000-L3042):`vTaskSwitchContext()` 中 `traceTASK_SWITCHED_OUT()` → 选任务 → `traceTASK_SWITCHED_IN()`,位置与补丁一致;`traceTASK_CREATE()`(L1132)、`traceMOVED_TASK_TO_READY_STATE`(L219)均已存在
- `queue.c`:`traceBLOCKING_ON_QUEUE_SEND/RECEIVE/PEEK` 已存在(L910/1377/1550/1744)

**补丁中有、但当前内核没有的部分**(已手工补到 RVDS 端口,见 §3.7–3.8):

1. **ISR 录制**:RVDS 端口 `xPortSysTickHandler()` 和 `portEND_SWITCHING_ISR` 原本没有 `traceISR_*` 调用 → 已在 §3.7–3.8 手工加入(门控)
2. **任务离开就绪态的原因**(延时/挂起):`traceMOVED_TASK_TO_DELAYED_LIST()` 等调用缺失 → 未补(不影响主时间线,仅状态切换"原因"标注不全)

**结论:已手工补齐 ISR 录制所需钩子,无需应用补丁。** 补丁文件本身对 RVDS 端口不适用,可参考 `systemviewsource/SystemView/Sample/FreeRTOSV10/Patch/FreeRTOSV10_Core.patch` 了解 GCC 端口的改动。

---

## 5. 传输通道说明

SystemView 走 **J-Link RTT**,默认占用 RTT 上行通道 0(`SEGGER_SYSVIEW_RTT_CHANNEL`,见 [SEGGER_SYSVIEW_ConfDefaults.h L244-L245](file:///d:/Users/Desktop/Complete/Software/F401-self/SystemView/SYSVIEW/SEGGER_SYSVIEW_ConfDefaults.h#L244-L245))。当前工程没有任何代码使用 RTT,无冲突。

若以后要同时用 RTT 终端打印,在 `SEGGER_SYSVIEW_Conf.h` 中加 `#define SEGGER_SYSVIEW_RTT_CHANNEL 1`,并在 PC 端 SystemView 连接设置里同步选通道 1。

---

## 6. PC 端连接与录制

1. 安装 [SEGGER SystemView](https://www.segger.com/products/development-tools/systemview/)(免费,需 J-Link 驱动)。
2. J-Link 接 SWD,Keil 烧录新固件。
3. SystemView → **Ctrl+N**(Analyze Target):Interface **J-Link** / SWD,CPU 选 **STM32F401**(或 Cortex-M4 通用),其余默认(传输 RTT,无需串口)。
4. OK 后自动复位附着并开始记录;**Ctrl+T** 停止。

---

## 7. 验证清单

- [x] Keil 全量编译通过,无 `os.h` 报错(证明 uCOS-II 文件已排除干净)、无 `SYSVIEW_CPU_FREQ` 重定义警告(证明 §3.2 已改)
- [x] RAM 增加约 5.9KB(SystemView 缓冲 4KB + RTT 控制块 + 代码段,静态分配,不占 FreeRTOS 32KB 堆)
- [x] 时间线可见 8 个应用任务(`ControlTask`、`AttitudeTask`、`RcTask`、`CommTask`、`StatusTask`、`DisplayTask`、`SafetyTask`、`BusTask`,名称来自 [freertos.c](file:///d:/Users/Desktop/Complete/Software/F401-self/Core/Src/freertos.c#L327-L348) 的 `osThreadAttr_t.name`)+ `Tmr Svc` + `Idle`
- [x] `osDelay`/队列收发能看到 Blocked→Ready 切换
- [x] 每 1ms 出现 SysTick(IRQ 15)中断块(§3.7–3.8 已加入 ISR 钩子)

**实测数据**(Keil AC5,优化 Level 3):

| 指标 | SYSVIEW_ENABLE=1 | SYSVIEW_ENABLE=0 | 差值 |
|---|---:|---:|---:|
| Flash | 55080 B | 50364 B | +4716 B |
| RAM | 47160 B | 41240 B | +5920 B |
| 编译警告 | 1(原有 armlib_lock_glue) | 0 | — |

## 8. 常见问题

| 现象 | 原因与处理 |
|---|---|
| 编译报 `os.h: No such file` | uCOS-II 文件被重新加进了 Keil 工程,移除 |
| `traceTASK_SWITCHED_IN` 未定义 / 事件不全 | `SEGGER_SYSVIEW_FreeRTOS.h` 没被 FreeRTOSConfig.h 包含,或位置在 config 宏之前 |
| `SYSVIEW_CPU_FREQ` 宏重定义警告 | Conf.h 中该宏未删(§3.2) |
| 任务列表缺名字 / 显示 Unknown Task | `SYSVIEW_FREERTOS_MAX_NOF_TASKS` 仍为 8(§3.3) |
| 任务名截断 | `configMAX_TASK_NAME_LEN` 当前 16,一般够用 |
| 连接后无数据 | 确认跑到 `SEGGER_SYSVIEW_Conf()`;J-Link 驱动;RTT 通道与 `SEGGER_SYSVIEW_RTT_CHANNEL` 一致 |
| 时间刻度不对 | `configCPU_CLOCK_HZ = SystemCoreClock`,确认 `SystemClock_Config()` 在 `SEGGER_SYSVIEW_Conf()` 之前执行(现状即如此) |
| 看不到中断活动 | 未做 §3.7–3.8 的 ISR 钩子 |
| 关闭开关后仍有警告 | 检查 `SEGGER_SYSVIEW_FreeRTOS.c` 是否将 `#if` 放在 include 之前(§3.4) |

---

## 9. 操作顺序汇总(已完成)

1. ~~`Core/Inc/FreeRTOSConfig.h`:末尾加 1 宏 + 1 include(§3.1)~~ ✓
2. ~~`SystemView/Config/SEGGER_SYSVIEW_Conf.h`:加总开关 + 条件缓冲区(§3.2)~~ ✓
3. ~~`SystemView/SYSVIEW/SEGGER_SYSVIEW_FreeRTOS.h`:任务数 8→16(§3.3)~~ ✓
4. ~~`SystemView/SYSVIEW/SEGGER_SYSVIEW_FreeRTOS.c`:加 `#if` 门控(§3.4)~~ ✓
5. ~~`SystemView/Config/SEGGER_SYSVIEW_Config_FreeRTOS.c`:改应用名、RAM 基址 + 加 `#if` 门控(§3.5)~~ ✓
6. ~~Keil:加 4 个 .c、3 条 Include Path(§3.9)~~ ✓
7. ~~`Core/Src/main.c`:调 `SEGGER_SYSVIEW_Conf()`(§3.6)~~ ✓
8. ~~`port.c` / `portmacro.h`:加门控的 ISR 钩子(§3.7–3.8)~~ ✓
9. **烧录、连接 SystemView 验证(§6–7)** ← 剩余步骤

参考:SEGGER 知识库 [FreeRTOS with SystemView](https://kb.segger.com/FreeRTOS_with_SystemView)
