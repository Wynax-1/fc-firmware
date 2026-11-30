/*********************************************************************
*                    SEGGER Microcontroller GmbH                     *
*                        The Embedded Experts                        *
**********************************************************************
*                                                                    *
*            (c) 1995 - 2024 SEGGER Microcontroller GmbH             *
*                                                                    *
*       www.segger.com     Support: support@segger.com               *
*                                                                    *
**********************************************************************
*                                                                    *
*       SEGGER SystemView * Real-time application analysis           *
*                                                                    *
**********************************************************************
*                                                                    *
* All rights reserved.                                               *
*                                                                    *
* SEGGER strongly recommends to not make any changes                 *
* to or modify the source code of this software in order to stay     *
* compatible with the SystemView and RTT protocol, and J-Link.       *
*                                                                    *
* Redistribution and use in source and binary forms, with or         *
* without modification, are permitted provided that the following    *
* condition is met:                                                  *
*                                                                    *
* o Redistributions of source code must retain the above copyright   *
*   notice, this condition and the following disclaimer.             *
*                                                                    *
* THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND             *
* CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,        *
* INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF           *
* MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE           *
* DISCLAIMED. IN NO EVENT SHALL SEGGER Microcontroller BE LIABLE FOR *
* ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR           *
* CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT  *
* OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;    *
* OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF      *
* LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT          *
* (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE  *
* USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH   *
* DAMAGE.                                                            *
*                                                                    *
**********************************************************************
-------------------------- END-OF-HEADER -----------------------------

File    : SEGGER_SYSVIEW_Conf.h
Purpose : SEGGER SystemView configuration file.
          Set defines which deviate from the defaults (see SEGGER_SYSVIEW_ConfDefaults.h) here.
Revision: $Rev: 21292 $

Additional information:
  Required defines which must be set are:
    SEGGER_SYSVIEW_GET_TIMESTAMP
    SEGGER_SYSVIEW_GET_INTERRUPT_ID
  For known compilers and cores, these might be set to good defaults
  in SEGGER_SYSVIEW_ConfDefaults.h.

  SystemView needs a (nestable) locking mechanism.
  If not defined, the RTT locking mechanism is used,
  which then needs to be properly configured.
*/

#ifndef SEGGER_SYSVIEW_CONF_H
#define SEGGER_SYSVIEW_CONF_H

// 包含CMSIS头文件以使用 __get_IPSR() 等内联函数
#include "stm32f4xx.h"

/*********************************************************************
*
*       Defines, configurable
*
**********************************************************************
*/

/*********************************************************************
*
*       Define: SEGGER_SYSVIEW_SECTION
*
*  Description
*    Section to place the SystemView RTT Buffer into.
*  Default
*    undefined: Do not place into a specific section.
*  Notes
*    If SEGGER_RTT_SECTION is defined, the default changes to use
*    this section for the SystemView RTT Buffer, too.
*/
#if !(defined SEGGER_SYSVIEW_SECTION) && (defined SEGGER_RTT_BUFFER_SECTION)
  #define SEGGER_SYSVIEW_SECTION                  SEGGER_RTT_BUFFER_SECTION
#endif


/*********************************************************************
*       SystemView 总开关（选择性编译的唯一开关）
*
*  (1) = 将 SystemView 功能编译进固件
*  (0) = 完全关闭：FreeRTOSConfig.h 不引入 trace 宏定义，main.c 不调用
*      SEGGER_SYSVIEW_Conf()，port.c/portmacro.h 的 ISR 钩子失效；
*      SystemView 的 .c 虽仍留在 Keil 工程中，但因无调用点被链接器
*      整体移除，缓冲区同时收缩为占位大小，RAM/ROM 开销基本归零。
*
*  两种修改方式（任选其一，Keil Define 优先级更高）：
*    1) 改下面的默认值 1 -> 0
*    2) 不改文件：Keil -> Options for Target -> C/C++ -> Define 框末尾
*       追加  ,SYSVIEW_ENABLE=0  （全局宏定义，所有 .c 都能看到；
*       恢复时删除即可，默认就是开）
*
*  注意：不能放在 main.c 里——宏只在单个编译单元内有效，
*  内核文件（tasks.c/port.c）和 SEGGER_SYSVIEW.c 看不到，会导致门控不一致。
**********************************************************************
*/
#ifndef SYSVIEW_ENABLE
  #define SYSVIEW_ENABLE                    (1)   /* 默认开启，可被 Keil Define 覆盖 */
#endif

/*********************************************************************
* TODO: Add your defines here.                                       *
**********************************************************************
*/

// SystemView 缓冲区大小（建议 2KB-4KB；开关关闭时收缩为占位最小值，省 4KB RAM）
#if SYSVIEW_ENABLE
  #define SEGGER_SYSVIEW_RTT_BUFFER_SIZE    (4096)
#else
  #define SEGGER_SYSVIEW_RTT_BUFFER_SIZE    (64)
#endif

// 启用静态缓冲区模式
#define SEGGER_SYSVIEW_USE_STATIC_BUFFER    (1)

// 禁用 POST-MORTEM 模式（使用实时记录模式）
#define SEGGER_SYSVIEW_POST_MORTEM_MODE     (0)

// 定义时间戳获取宏（使用 ARM Cortex-M DWT 周期计数器）
#ifndef SEGGER_SYSVIEW_GET_TIMESTAMP
  #define SEGGER_SYSVIEW_GET_TIMESTAMP()    (*(volatile unsigned int *)0xE0001004)
#endif

// 定义中断ID获取宏（读取 IPSR 寄存器）
#ifndef SEGGER_SYSVIEW_GET_INTERRUPT_ID
  #define SEGGER_SYSVIEW_GET_INTERRUPT_ID() ((__get_IPSR()) & 0x1FF)
#endif

#endif  // SEGGER_SYSVIEW_CONF_H

/*************************** End of file ****************************/
