# ЛР4 — проєкт прошивки на FreeRTOS: задачі, пріоритети, взаємодія

Продукт той самий, що в ЛР3 (Motion-Mirroring Teleoperator, PRD), плата та сама — Nucleo-C031C6
(STM32C031C6, Cortex-M0+, 48 МГц, 32 КБ flash, 12 КБ RAM), форма B (Wokwi). Драйвери (MPU-6050, W25Q64),
прикладна логіка (attitude, servo_map, traj, selftest, cli, perf, evlog) і командний інтерфейс — з ЛР3;
змінено організацію виконання: `firmware/App/app.c`. Super loop ЛР3 збирається з того самого дерева
(`make SUPERLOOP=1`, `firmware/App_superloop/app.c`) і з тегу `lab3`.

## 1. Задачі

| Задача | Пріор. | Запуск | Період / дедлайн | Стек, слів (виміряно: зайнято) | Що робить | FR |
|---|---|---|---|---|---|---|
| `btn` | 5 | `xTaskNotifyFromISR` з EXTI + тайм-аут 10 мс | реакція ≤ 50 мс | 96 (≤ 48) | реакція на кнопку: антидребезг, пін EVT, подія, запит зміни режиму; вимір `ctxsw` | FR-07 |
| `ctrl` | 4 | `xTaskDelayUntil`, 20 мс | 20 ± 1 мс, fusion ≤ 5 мс | 128 (≤ 77) | ADC, IMU, fusion, серво, запис/відтворення (лише зразки) | FR-01…06, 09, 11 |
| `cmd` | 3 | сповіщення з USART2 ISR + тайм-аут 10 мс | відповідь ≤ 100 мс | 320 (≤ 293) | розбір команд, відповіді, `stats`, `tasks`, `trace` | — |
| `store` | 3 | черга `qStore` | сторінка за ≤ 1.24 с | 112 (≤ 67) | стирання секторів траєкторії, запис/читання сторінок W25Q64 | FR-11 |
| `log` | 2 | черга `qEv` або тайм-аут до TEL | 1 рядок/с | 232 (≤ 189) | рядки EVT, MODE, ALARM, телеметрія TEL, обчислення LOAD | FR-10 |
| `hog` | 2 | сповіщення | — | 48 (≤ 39) | лише для експериментів §7.2 (середня задача в інверсії, голодування) | — |
| `long` | 1 | черга `qLong` | без дедлайну | 256 (≤ 238) | `dump`, `erase n`, `rec check`, `st`, експеримент `inv` | FR-08, FR-11 |
| `IDLE` | 0 | ядро | — | 64 (≤ 21) | простій; з його часу рахується LOAD | — |

Числа «зайнято» — максимум за всі прогони (`STACK task=… free_min_words=…` у `docs/metrics/lab4/run_*.log`);
розміри підібрано за цими вимірюваннями (проблеми 2, 3, 9 у журналі звіту).

**Обґрунтування пріоритетів (deadline-monotonic):**
* `btn` найвищий: найжорсткіший дедлайн реакції (FR-07, ≤ 50 мс) і найкоротша робота (≈ 0.2 мс) — нікому не заважає.
* `ctrl` вище за все, крім кнопки: період 20 ± 1 мс (FR-04) і латентність IMU -> PWM < 50 мс (FR-03) — головна функція
  продукту; у ЛР3 її зупиняли довгі операції (обмеження 1).
* `cmd` і `store` — 3: людина чекає відповіді, але мілісекунди не критичні; `store` мусить записати сторінку раніше,
  ніж `ctrl` заповнить наступну (1.24 с), інакше втрата зразків. Однаковий пріоритет — time slicing між ними.
* `log` — 2: телеметрію й події можна відкласти; у ЛР3 саме блокувальний вивід TEL (9.4 мс) давав джитер ±4–5 мс
  (обмеження 3) — тепер його витісняє `ctrl`.
* `long` — найнижчий робочий: `dump` (3–4 с) і стирання (46 мс/сектор) мають поступатися всім (обмеження 1, 2, 5).

## 2. Взаємодія

```
EXTI4_15 ISR ──notify(NB_BTN)──▶ [btn] ──qMode──▶ [ctrl] ──qStore──▶ [store] ──mFlash──▶ W25Q64 (SPI1)
USART2 ISR ──кільце 128 Б + notify──▶ [cmd] ──qLong──▶ [long] ──mFlash──┘
                                        │ ──qMode──▶ [ctrl]
[ctrl] [btn] [store] [long] [cmd] ──ev()/qEv──▶ [log] ──mUart──▶ USART2 TX
[cmd] [long] [store] ──mUart (рядок цілком)──▶ USART2 TX
тік ОС ──xTaskDelayUntil──▶ [ctrl];  тік ──тайм-аут qEv──▶ [log]
```

| Від | До | Механізм | Що передається | Чому так |
|---|---|---|---|---|
| EXTI ISR | `btn` | сповіщення задачі (біти) | факт натискання; мітка часу — у Platform (як у ЛР3) | один відомий отримувач — найлегший механізм |
| USART2 ISR | `cmd` | кільце 128 Б з ЛР3 + `vTaskNotifyGiveFromISR` на кінці рядка / половині кільця | байти | stream buffer коштував би ≈ 1.2 КБ flash, якого немає (обмеження 7) |
| `btn`, `cmd` | `ctrl` | черга `qMode` (4 × 1 Б) | новий режим | режим і стан серво змінює лише `ctrl` — один власник, без м'ютексу |
| `ctrl` | `store` | черга `qStore` (4 × 6 Б) | «стерти», «записати буфер b як сторінку n», «прочитати наступну» | повільна SPI-операція не в контурі |
| `cmd` | `long` | черга `qLong` (4 × 2 Б) | довга операція | операції виконуються по черзі, як у ЛР3 (`erase` після `dump`) |
| усі | `log` | черга `qEv` (32 × 12 Б), `xQueueSend(…, 0)` | подія з міткою МК | неблокувально; переповнення -> `ev_drop` |
| `store`, `long` | SPI-flash | м'ютекс `mFlash` (сторінка / сектор) | право на шину | спільний ресурс, успадкування пріоритету |
| `cmd`, `log`, `long`, `store` | UART TX | м'ютекс `mUart` (рядок) | право на передавач | рядки не перемішуються; `ctrl` і `btn` UART не чіпають (MODE/ALARM друкує `log`) |
| `long` | `store` | `invMutex` / `invSem` | — | лише сценарій інверсії §7.2.1 |

I²C має одного власника — `ctrl` (команда `st` на час self-test призупиняє `ctrl`, `vTaskSuspend`), тому м'ютексу шини
I²C немає. Буфери сторінок траєкторії `g_buf[2]` — подвійна буферизація: поки `store` програмує одну сторінку, `ctrl`
заповнює іншу; при відтворенні `store` читає наступну сторінку наперед.

## 3. Ядро і конфігурація

* FreeRTOS-Kernel **V11.1.0** (тег, коміт `dbf70559`), копія у `firmware/Middlewares/FreeRTOS` (`VERSION.txt`),
  без CubeMX/CMSIS-RTOS. Файли: `tasks.c`, `queue.c`, `list.c`, `portable/MemMang/heap_4.c`.
* **Порт `GCC/ARM_CM0`**, а не `ARM_CM4F` з методички: у Cortex-M0+ немає FPU, BASEPRI і DWT. Наслідки:
  критичні секції ядра маскують усі переривання (PRIMASK); `configMAX_SYSCALL_INTERRUPT_PRIORITY` не існує, тож
  FromISR-функції можна викликати з будь-якого переривання (USART2 — пріоритет 0, EXTI — 1, SysTick — 3, PendSV — 3); `NVIC_PRIORITYGROUP_4`
  на ARMv6-M немає (2 біти пріоритету).
* **Тік і HAL.** SysTick спільний: `SysTick_Handler` (Core/Src/stm32c0xx_it.c) викликає `HAL_IncTick()`, а після старту
  ядра — `xPortSysTickHandler()` (у порту обробник перейменовано `-DSysTick_Handler=xPortSysTickHandler`). Період той
  самий (1 мс, LOAD = 47999), тому HAL_GetTick і лічильник тактів ЛР3 (`plat_cycles` = uwTick + SysTick->VAL) працюють
  без змін. Окремий таймер для HAL не потрібен. При тіку 100 Гц (сценарій §7.2.6) HAL додає 10 мс за тік
  (`uwTickFreq`, `plat_os_tick_rate`). `HAL_Delay` після старту ядра не використовується — `plat_delay_ms` -> `vTaskDelay`.
* Run-time stats: лічильник — `plat_cycles()` (48 МГц, 32 біти, переповнення кожні 89.5 с), статистику команда `tasks`
  рахує як різницю двох знімків (`tasks reset`). Trace: `traceTASK_SWITCHED_IN` пише номер задачі й такти в кільце
  (`trace on|off`).
* **Переривання при PRIMASK = 1 у Wokwi (проблема 11 у звіті).** Модель Wokwi зрідка входить в обробник EXTI
  тоді, коли PRIMASK = 1, тобто посеред критичної секції ядра (лічильник `CNT isr_masked=`: 285 входів за S1+S2;
  на реальному Cortex-M0+ так не буває). Виклик `xTaskNotifyFromISR` у такий момент псує стан ядра: розбуджена
  задача `btn` лишалась Ready, але `uxTopReadyPriority` уже був перезаписаний меншим значенням, і вона не
  виконувалась ніколи. Захист у три рівні: (1) хуки ISR (`plat_btn_isr_hook`, `plat_rx_isr_hook`) не чіпають ядро,
  якщо PRIMASK = 1; (2) `btn` і `cmd` чекають сповіщення з тайм-аутом 10 мс і самі забирають подію з Platform —
  найгірша затримка 10 мс замість «назавжди» (FR-07: ≤ 50 мс); (3) `traceTASK_SWITCHED_IN` після вибору задачі
  перевіряє старші списки готовності й виправляє `uxTopReadyPriority` (лічильник `CNT os_heal=`). Відкладати
  тік ОС так само виявилось шкідливо (S3: ctrl стояв 4.7 с) — ця спроба відкочена.

| Параметр | Значення | Типове | Чому |
|---|---|---|---|
| `configTICK_RATE_HZ` | 1000 (100 для §7.2.6) | 1000 | роздільність 1 мс, той самий SysTick, що в HAL/ЛР3 |
| `configMAX_PRIORITIES` | 6 | 5–7 | рівно 0…5 |
| `configMINIMAL_STACK_SIZE` | 64 слова | 128 | стек IDLE; виміряно ≤ 21 слово |
| `configTOTAL_HEAP_SIZE` | 7168 Б | — | 7 задач + 4 черги + 4 м'ютекси/семафори; min_ever_free 168 Б |
| heap | heap_4 | — | є `xPortGetMinimumEverFreeHeapSize`; heap_1 її не має |
| `configMAX_TASK_NAME_LEN` | 8 | 16 | економія RAM у TCB |
| `configCHECK_FOR_STACK_OVERFLOW` | 2 | 0 | перевірка шаблону при кожному перемиканні; спрацювала 4 рази під час розробки |
| `configUSE_MALLOC_FAILED_HOOK` | 1 | 0 | спрацював при heap 6144 Б |
| `configGENERATE_RUN_TIME_STATS` | 1 | 0 | завантаження за задачами |
| `configUSE_TRACE_FACILITY` | 1 | 0 | `uxTaskGetSystemState`, номери задач для trace |
| `configUSE_STATS_FORMATTING_FUNCTIONS` | 0 | 0 | власне форматування (`tasks`) — менше flash |
| `configUSE_TIMERS`, event groups, stream buffers | 0 | 1 | не потрібні; кожен — сотні байтів flash |
| `configUSE_MUTEXES` | 1 | 0 | `mUart`, `mFlash`, сценарій інверсії |
| `configASSERT` | лише `make OS_ASSERT=1` | — | у штатній збірці ≈ 0.3 КБ flash немає |
| `pdMS_TO_TICKS` | 32-бітна версія | 64-бітна | 64-бітне ділення на M0+ — ≈ 0.5 КБ flash |
| `configENABLE_MPU` | 0 | — | обов'язковий параметр порту V11 |

## 4. Правила для переривань (дотримано)

* ISR лише фіксують подію: мітка часу (`plat_cycles`) + `…FromISR` + `portYIELD_FROM_ISR`; уся робота — у задачах.
* FromISR-виклики — лише після старту ядра (`xTaskGetSchedulerState`), бо UART RX увімкнено ще до `vTaskStartScheduler`,
  і лише коли PRIMASK = 0 (див. §3, особливість Wokwi).
* Хуки `vApplicationStackOverflowHook`, `vApplicationMallocFailedHook`, `HardFault_Handler` друкують `FATAL …` напряму
  в TDR (`plat_puts_raw`), минаючи HAL: якщо збій стався посеред `HAL_UART_Transmit` іншої задачі, HAL відповів би BUSY
  і повідомлення зникло б (проблема 8).

## 5. Пам'ять

| Складова | Байт | Примітка |
|---|---|---|
| Flash, усього | 32 696 з 32 768 | super loop на тих самих драйверах — 24 420 (`make SUPERLOOP=1`), тег `lab3` — 30 952 |
| Ядро (tasks, queue, list, port, heap_4) у flash | 7 319 без LTO (tasks 4281, queue 1464, list 240, port 802, heap_4 532) | з LTO частина вбудовується; див. звіт §6 |
| RAM статично (data + bss, разом із heap ОС і MSP) | 11 856 з 12 288 | super loop — 6 496 (з резервом MSP 4 096) |
| heap ОС (`ucHeap`) | 7 168 | використано 7 000 (min_ever_free 168) |
| з нього стеки задач | 5 024 | 1 256 слів (сума таблиці §1) |
| MSP (main до старту ядра + ISR) | 1 536 | виміряно 936 |
| керування ядра (TCB, списки, черги) | 272 + у heap | `pxReadyTasksLists`, `xDelayedTaskList…` |
