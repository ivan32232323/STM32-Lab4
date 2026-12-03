/**
 * FreeRTOSConfig.h — ЛР4: конфігурація ядра FreeRTOS-Kernel V11.1.0
 * для STM32C031C6 (Cortex-M0+, 48 МГц, 32 КБ flash, 12 КБ RAM).
 *
 * Порт GCC/ARM_CM0: у Cortex-M0+ немає FPU і BASEPRI, тому ARM_CM4F тут
 * не підходить; критичні секції ядра маскують УСІ переривання (PRIMASK),
 * configMAX_SYSCALL_INTERRUPT_PRIORITY на ARMv6-M не існує.
 *
 * Значення, змінені відносно типових, позначено [*] (пояснення — docs/rtos-design.md §3).
 * Частина параметрів задається з Makefile, щоб збирати варіанти для сценаріїв ЛР4 §7.2:
 *   TICK_HZ (1000/100), OS_HEAP (байт), STACK_CHECK (0/2).
 */
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#ifndef TICK_HZ
#define TICK_HZ 1000
#endif
#ifndef OS_HEAP
#define OS_HEAP 7168
#endif
#ifndef STACK_CHECK
#define STACK_CHECK 2
#endif

/* ---------------------------------------------------------------- планувальник */
#define configUSE_PREEMPTION                     1
#define configUSE_TIME_SLICING                   1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION  0      /* на ARMv6-M немає CLZ */
#define configUSE_TICKLESS_IDLE                  0
#define configCPU_CLOCK_HZ                       48000000UL
#define configTICK_RATE_HZ                       TICK_HZ
#define configMAX_PRIORITIES                     6      /* [*] 0 idle … 5 btn: рівно стільки, скільки потрібно */
#define configMINIMAL_STACK_SIZE                 64     /* [*] слів; стек idle (виміряно: див. TASK IDLE) */
#define configMAX_TASK_NAME_LEN                  8      /* [*] економія RAM у TCB */
#define configTICK_TYPE_WIDTH_IN_BITS            TICK_TYPE_WIDTH_32_BITS
#define configIDLE_SHOULD_YIELD                  1
#define configTASK_NOTIFICATION_ARRAY_ENTRIES    1
#define configQUEUE_REGISTRY_SIZE                0
#define configENABLE_BACKWARD_COMPATIBILITY      0
#define configNUM_THREAD_LOCAL_STORAGE_POINTERS  0
#define configUSE_MINI_LIST_ITEM                 1
#define configSTACK_DEPTH_TYPE                   uint16_t
#define configMESSAGE_BUFFER_LENGTH_TYPE         size_t
#define configUSE_NEWLIB_REENTRANT               0      /* malloc не використовується; snprintf у newlib-nano — реентерабельний для рядків */
#define configENABLE_MPU                         0      /* у C031 немає MPU-конфігурації для ядра */

/* ---------------------------------------------------------------- пам'ять */
#define configSUPPORT_STATIC_ALLOCATION          0
#define configSUPPORT_DYNAMIC_ALLOCATION         1
#define configTOTAL_HEAP_SIZE                    OS_HEAP /* [*] heap_4; виміряно total − min_ever_free */
#define configAPPLICATION_ALLOCATED_HEAP         0
#define configHEAP_CLEAR_MEMORY_ON_FREE          0

/* ---------------------------------------------------------------- хуки і діагностика */
#define configUSE_IDLE_HOOK                      0
#define configUSE_TICK_HOOK                      0
#define configCHECK_FOR_STACK_OVERFLOW           STACK_CHECK /* [*] 2: перевірка шаблону в кінці стека при кожному перемиканні */
#define configUSE_MALLOC_FAILED_HOOK             1      /* [*] */
#define configUSE_DAEMON_TASK_STARTUP_HOOK       0
#define configGENERATE_RUN_TIME_STATS            1      /* [*] завантаження за задачами */
#define configRUN_TIME_COUNTER_TYPE              uint32_t
#define configUSE_TRACE_FACILITY                 1      /* [*] uxTaskGetSystemState, номери задач для trace */
#define configUSE_STATS_FORMATTING_FUNCTIONS     0      /* власне форматування (команда tasks) — менше flash */

/* ---------------------------------------------------------------- можливості ядра */
#define configUSE_CO_ROUTINES                    0
#define configUSE_TIMERS                         0      /* [*] програмні таймери не потрібні — економія flash і задачі Tmr Svc */
#define configUSE_EVENT_GROUPS                   0
#define configUSE_STREAM_BUFFERS                 0      /* [*] прийом UART: власне кільце 128 Б (з ЛР3) + сповіщення */
#define configUSE_MUTEXES                        1
#define configUSE_RECURSIVE_MUTEXES              0
#define configUSE_COUNTING_SEMAPHORES            0
#define configUSE_QUEUE_SETS                     0
#define configUSE_TASK_NOTIFICATIONS             1

#define INCLUDE_vTaskPrioritySet                 0
#define INCLUDE_uxTaskPriorityGet                0
#define INCLUDE_vTaskDelete                      0
#define INCLUDE_vTaskSuspend                     1
#define INCLUDE_xTaskDelayUntil                  1
#define INCLUDE_vTaskDelay                       1
#define INCLUDE_xTaskGetSchedulerState           1
#define INCLUDE_xTaskGetCurrentTaskHandle        1
#define INCLUDE_uxTaskGetStackHighWaterMark      1
#define INCLUDE_xTaskGetIdleTaskHandle           1
#define INCLUDE_eTaskGetState                    0
#define INCLUDE_xTaskResumeFromISR               0
#define INCLUDE_xTimerPendFunctionCall           0
#define INCLUDE_xTaskAbortDelay                  0
#define INCLUDE_xTaskGetHandle                   0

/* ---------------------------------------------------------------- обробники порту */
#define vPortSVCHandler     SVC_Handler
#define xPortPendSVHandler  PendSV_Handler
/* SysTick_Handler — у Core/Src/stm32c0xx_it.c: HAL_IncTick() + xPortSysTickHandler() */

#if !defined(__ASSEMBLER__) && !defined(__ASSEMBLY__)
#include <stdint.h>
void     app_assert_failed(int line);
uint32_t plat_cycles(void);
void     trace_switch_in(uint8_t id);
#endif

/* pdMS_TO_TICKS за замовчуванням ділить 64-бітно (__aeabi_uldivmod на M0+, ≈ 0.5 КБ): тут вистачає 32 біт */
#define pdMS_TO_TICKS(ms) ((TickType_t)(((uint32_t)(ms) * (uint32_t)configTICK_RATE_HZ) / 1000u))

/* configASSERT — лише у збірці make OS_ASSERT=1 (≈ 0.3 КБ flash; у штатній збірці місця немає) */
#ifdef OS_ASSERT
#define configASSERT(x) do { if (!(x)) app_assert_failed(__LINE__); } while (0)
#endif

/* Лічильник для run-time stats — той самий лічильник тактів 48 МГц, що й у ЛР3
 * (SysTick VAL + uwTick; на M0+ немає DWT). 32 біти: переповнення кожні 89.5 с,
 * тому статистику знімаємо як різницю двох знімків (команда tasks / tasks reset). */
#define portCONFIGURE_TIMER_FOR_RUN_TIME_STATS()
#define portGET_RUN_TIME_COUNTER_VALUE()         plat_cycles()

/* Хронологія перемикань контексту: номер задачі + такти в кільці (команда trace) */
/* ЛР4, проблема «btn завис»: у моделі Wokwi переривання (EXTI/USART/SysTick) зрідка виконується
 * всередині vTaskSwitchContext, хоча PendSV викликає її під cpsid i (PRIMASK=1 перевірено).
 * Тоді вибір задачі перезаписує uxTopReadyPriority меншим значенням, ніж у щойно розбудженої
 * задачі, — і задача btn (пріор. 5) лишається «Ready», але не виконується ніколи.
 * Самовідновлення: після вибору перевірити старші списки готовності; якщо непорожній —
 * виправити uxTopReadyPriority, повторно запросити PendSV і порахувати випадок (CNT os_heal=). */
extern volatile uint32_t g_os_heal;
#define traceTASK_SWITCHED_IN()                                                              \
  do {                                                                                     \
    for (UBaseType_t _p = configMAX_PRIORITIES - 1u; _p > uxTopReadyPriority; _p--)        \
      if (listCURRENT_LIST_LENGTH(&pxReadyTasksLists[_p]) != 0u) {                          \
        uxTopReadyPriority = _p; g_os_heal++;                                               \
        *(volatile uint32_t *)0xE000ED04u = (1uL << 28);  /* ICSR.PENDSVSET */              \
        break;                                                                              \
      }                                                                                     \
    trace_switch_in((uint8_t)pxCurrentTCB->uxTaskNumber);                                   \
  } while (0)

#endif
