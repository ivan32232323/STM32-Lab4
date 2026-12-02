/**
 * cli.h — командний інтерфейс UART (ЛР3). Парсер — чиста функція (тести на хості).
 *
 *   help                     список команд
 *   st                       self-test (FR-08)
 *   mode [manual|mirror|record|play]  без аргументу — наступний режим (як кнопка)
 *   tel on|off | telp <ms>   телеметрія FR-10 і її період
 *   rate <hz>                частота ctrl_task (1000 % hz == 0) — пошук точки зламу
 *   stats | stats reset      STAT/JIT/HIST/LOAD/CNT/STACK/HEAP
 *   ping                     PONG — затримка «команда -> відповідь»
 *   dump [sm]                траєкторія на хост: блокувально або машиною станів
 *   erase <n> [sm]           стерти n секторів тестової області (1..16)
 *   rec check                перевірити цілісність запису (CRC сторінок)
 *   fault on|off             фікстура: утримувати SDA на GND (відмова I²C)
 *   stim on|off              фікстура: генератор натискань кнопки
 *   btn mode|test            реакція кнопки: перемикати режим | лише виміряти
 *   uart irq|poll            прийом UART: переривання + буфер | опитування з циклу
 *   evlog on|off             вивід рядків EVT
 *   i2c hw|sw                шина MPU-6050
 *   reset                    програмний скид МК
 */
#ifndef CLI_H
#define CLI_H

#include <stdint.h>

typedef enum {
  CMD_NONE = 0, CMD_UNKNOWN, CMD_HELP, CMD_SELFTEST,
  CMD_MODE,       /* arg: 0 = наступний, 1..4 = manual/mirror/record/play */
  CMD_TEL,        /* arg 0/1 */
  CMD_TELP,       /* arg мс */
  CMD_RATE,       /* arg Гц */
  CMD_STATS,      /* arg 0 = вивести, 1 = скинути */
  CMD_PING,
  CMD_DUMP,       /* arg 0 = блок., 1 = SM */
  CMD_ERASE,      /* arg = n | CLI_SM_FLAG */
  CMD_REC_CHECK,
  CMD_FAULT,      /* arg 0/1 */
  CMD_STIM,       /* arg 0/1 */
  CMD_BTN,        /* arg 0 = mode, 1 = test */
  CMD_UART,       /* arg 0 = poll, 1 = irq */
  CMD_EVLOG,      /* arg 0/1 */
  CMD_I2C,        /* arg 0 = hw, 1 = sw */
  CMD_RESET,
  /* ЛР4 — нові команди (старі не змінено) */
  CMD_TASKS,      /* arg 0 = вивести, 1 = знімок для нового вікна */
  CMD_TRACE,      /* arg 1 = почати запис перемикань, 0 = зупинити і вивести */
  CMD_CTXSW,      /* виміряти перемикання контексту cmd -> btn (100 разів) */
  CMD_INV,        /* arg 0 = м'ютекс, 1 = двійковий семафор (інверсія пріоритетів) */
  CMD_STARVE,     /* arg 0/1 — hog не блокується */
  CMD_EVFLOOD     /* arg = кількість подій у чергу EVT */
} cli_cmd_t;

#define CLI_SM_FLAG 0x100

typedef struct {
  cli_cmd_t cmd;
  int32_t   arg;
} cli_result_t;

/* Розбір одного рядка (без \r\n). */
cli_result_t cli_parse(const char *line);

/* Накопичення символів у рядок; повертає 1, коли рядок завершено (\r або \n). */
typedef struct { char buf[32]; unsigned len; } cli_line_t;
int cli_feed(cli_line_t *l, int ch);

#endif
