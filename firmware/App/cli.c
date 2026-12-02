#include "cli.h"
#include <string.h>

static const char *skip_ws(const char *s) { while (*s == ' ' || *s == '\t') s++; return s; }

/* Порівняти слово w на початку s; повертає хвіст після слова або NULL */
static const char *word(const char *s, const char *w)
{
  s = skip_ws(s);
  size_t n = strlen(w);
  if (strncmp(s, w, n) != 0) return NULL;
  if (s[n] != '\0' && s[n] != ' ' && s[n] != '\t') return NULL;
  return s + n;
}

/* Ціле без знака на початку s; *rest — хвіст. 0 — немає числа або завелике. */
static int parse_uint(const char *s, int32_t *out, const char **rest)
{
  s = skip_ws(s);
  if (*s < '0' || *s > '9') return 0;
  int32_t v = 0;
  while (*s >= '0' && *s <= '9') {
    if (v > 100000) return 0;
    v = v * 10 + (*s++ - '0');
  }
  *out = v;
  *rest = s;
  return 1;
}

static int at_end(const char *t) { return t && *skip_ws(t) == '\0'; }

/* «on|off» -> 1/0, -1 — інше */
static int onoff(const char *t)
{
  if (at_end(word(t, "on"))) return 1;
  if (at_end(word(t, "off"))) return 0;
  return -1;
}

typedef struct { const char *w; cli_cmd_t cmd; } simple_t;
static const simple_t SIMPLE[] = {
  { "help", CMD_HELP }, { "st", CMD_SELFTEST }, { "ping", CMD_PING }, { "reset", CMD_RESET },
  { "ctxsw", CMD_CTXSW },
};
typedef struct { const char *w; cli_cmd_t cmd; } onoff_t;
static const onoff_t ONOFF[] = {
  { "tel", CMD_TEL }, { "fault", CMD_FAULT }, { "stim", CMD_STIM }, { "evlog", CMD_EVLOG },
  { "trace", CMD_TRACE }, { "starve", CMD_STARVE },
};
/* команда з двома словами-варіантами: arg 0 / arg 1 */
typedef struct { const char *w, *a0, *a1; cli_cmd_t cmd; } pair_t;
static const pair_t PAIRS[] = {
  { "btn", "mode", "test", CMD_BTN }, { "uart", "poll", "irq", CMD_UART }, { "i2c", "hw", "sw", CMD_I2C },
  { "inv", "mutex", "sem", CMD_INV },
};
static const char *const MODES[] = { "manual", "mirror", "record", "play" };

cli_result_t cli_parse(const char *line)
{
  cli_result_t r = { CMD_UNKNOWN, 0 };
  const char *t, *rest;
  int32_t v;
  if (at_end(line)) { r.cmd = CMD_NONE; return r; }

  for (unsigned i = 0; i < sizeof SIMPLE / sizeof SIMPLE[0]; i++)
    if (at_end(word(line, SIMPLE[i].w))) { r.cmd = SIMPLE[i].cmd; return r; }

  for (unsigned i = 0; i < sizeof ONOFF / sizeof ONOFF[0]; i++)
    if ((t = word(line, ONOFF[i].w)) != NULL) {
      int o = onoff(t);
      if (o >= 0) { r.cmd = ONOFF[i].cmd; r.arg = o; }
      return r;
    }

  for (unsigned i = 0; i < sizeof PAIRS / sizeof PAIRS[0]; i++)
    if ((t = word(line, PAIRS[i].w)) != NULL) {
      if (at_end(word(t, PAIRS[i].a0)))      { r.cmd = PAIRS[i].cmd; r.arg = 0; }
      else if (at_end(word(t, PAIRS[i].a1))) { r.cmd = PAIRS[i].cmd; r.arg = 1; }
      return r;
    }

  if ((t = word(line, "mode")) != NULL) {
    if (at_end(t)) { r.cmd = CMD_MODE; return r; }
    for (unsigned i = 0; i < 4; i++)
      if (at_end(word(t, MODES[i]))) { r.cmd = CMD_MODE; r.arg = (int32_t)i + 1; return r; }
    return r;
  }
  if ((t = word(line, "stats")) != NULL) {
    if (at_end(t)) { r.cmd = CMD_STATS; return r; }
    if (at_end(word(t, "reset"))) { r.cmd = CMD_STATS; r.arg = 1; }
    return r;
  }
  if ((t = word(line, "telp")) != NULL) {
    if (parse_uint(t, &v, &rest) && at_end(rest) && v >= 100 && v <= 10000) { r.cmd = CMD_TELP; r.arg = v; }
    return r;
  }
  if ((t = word(line, "rate")) != NULL) {
    if (parse_uint(t, &v, &rest) && at_end(rest) && v >= 10 && v <= 1000 && 1000 % v == 0) { r.cmd = CMD_RATE; r.arg = v; }
    return r;
  }
  if ((t = word(line, "dump")) != NULL) {
    if (at_end(t)) { r.cmd = CMD_DUMP; return r; }
    if (at_end(word(t, "sm"))) { r.cmd = CMD_DUMP; r.arg = 1; }
    return r;
  }
  if ((t = word(line, "erase")) != NULL) {
    if (parse_uint(t, &v, &rest) && v >= 1 && v <= 16) {
      if (at_end(rest)) { r.cmd = CMD_ERASE; r.arg = v; }
      else if (at_end(word(rest, "sm"))) { r.cmd = CMD_ERASE; r.arg = v | CLI_SM_FLAG; }
    }
    return r;
  }
  if ((t = word(line, "tasks")) != NULL) {
    if (at_end(t)) { r.cmd = CMD_TASKS; return r; }
    if (at_end(word(t, "reset"))) { r.cmd = CMD_TASKS; r.arg = 1; }
    return r;
  }
  if ((t = word(line, "evflood")) != NULL) {
    if (parse_uint(t, &v, &rest) && at_end(rest) && v >= 1 && v <= 1000) { r.cmd = CMD_EVFLOOD; r.arg = v; }
    return r;
  }
  if ((t = word(line, "rec")) != NULL) {
    if (at_end(word(t, "check"))) r.cmd = CMD_REC_CHECK;
    return r;
  }
  return r;
}

int cli_feed(cli_line_t *l, int ch)
{
  if (ch < 0) return 0;
  if (ch == '\r' || ch == '\n') {
    l->buf[l->len] = '\0';
    l->len = 0;
    return 1;
  }
  if (ch == 0x08 || ch == 0x7F) { if (l->len) l->len--; return 0; }
  if (l->len < sizeof l->buf - 1) l->buf[l->len++] = (char)ch;
  return 0;
}
