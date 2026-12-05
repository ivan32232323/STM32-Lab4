# STM32 · ЛР4 — той самий продукт на FreeRTOS і порівняння з super loop (форма B, Wokwi)

Продукт **Motion-Mirroring Teleoperator** (`docs/PRD.md`) на **Nucleo-C031C6** у Wokwi: MPU-6050 (I²C), W25Q64 (SPI,
власна модель), потенціометр, 2 серво, кнопка MODE, UART. Прошивка — **FreeRTOS-Kernel V11.1.0** (порт ARM_CM0,
`firmware/Middlewares/FreeRTOS`), 7 задач з пріоритетами, черги, сповіщення, м'ютекси. Super loop ЛР3 — тег `lab3`
і `make SUPERLOOP=1` (той самий цикл на драйверах ЛР4).

* Звіт: `docs/lab4-report.md` (`.docx`, `.pdf`) · Задачі, пріоритети, взаємодія: `docs/rtos-design.md`
* Відеозвіт: https://drive.google.com/file/d/1Zx-qZJVvRERvreXEdaYTF0dVuuUheMXQ/view?usp=sharing
* Порівняльна таблиця і перевірка гіпотез ЛР3: `docs/comparison.md` (`python3 tools/compare_lab4.py`)
* Логи: `docs/metrics/lab4/` (FreeRTOS), `docs/metrics/superloop/`, `docs/metrics/lab3tag/`; записи LA — `docs/captures/lab4/`
* ЛР3 (super loop): `docs/lab3-report.md`, реєстр обмежень `docs/limitations.md`, базова лінія `docs/baseline-lab4.md`

## Швидкий старт

```bash
make -C firmware                         # FreeRTOS -> firmware/build/firmware.{elf,hex}
make -C firmware SUPERLOOP=1 BUILD_DIR=../build-superloop   # super loop ЛР3 на тих самих драйверах
make -C firmware STK_LOG=40 | OS_HEAP=4096 | TICK_HZ=100 | STACK_CHECK=0   # збірки для сценаріїв п. 7.2
make -C tests run                        # хостові тести (Unity)
```
VS Code: відкрити `diagram.json` → ▶ (Wokwi). Далі `Terminal → Run Task`:
* `LR4: FreeRTOS - all scenarios S1-S3, E1-E8 + OS (~15 min)`, `LR4: FreeRTOS - OS scenarios`, `LR4: FreeRTOS - E6 long run 65 min`;
* `LR4: super loop (same tree)`, `LR4: tag lab3 firmware` — ті самі сценарії для super loop;
* `LR4: FreeRTOS - boot of a special build` (спершу задача, потім ▶), `LR4: FreeRTOS - S3 (tick 100 Hz build)`;
* `LR4: FreeRTOS - LA capture` → зупинити симуляцію → `wokwi.vcd` → `python3 tools/la_plot_lab4.py wokwi.vcd docs/lab_4/img`;
* `LR4: screenshot VS Code window (4 s)` — скріншот без панелі задач у `docs/lab_4/img/`.

Після прогонів: `python3 tools/compare_lab4.py`, `python3 tools/make_report4.py` (звіт).

## Команди прошивки (UART 115200)

`help`, `st`, `mode [manual|mirror|record|play]`, `tel on|off`, `telp <мс>`, `rate <Гц>`, `stats`, `stats reset`, `ping`,
`dump [sm]`, `erase <n> [sm]`, `rec check`, `fault on|off`, `stim on|off`, `btn mode|test`, `uart irq|poll`,
`evlog on|off`, `i2c hw|sw`, `reset`; ЛР4: `tasks [reset]`, `trace on|off`, `ctxsw`, `inv mutex|sem`, `starve on|off`,
`evflood <n>`. Формати виводу — `docs/baseline-lab4.md` §3, `docs/rtos-design.md`.

## Розводка (повна — docs/pinout.md; нове в ЛР3 — жирним)

| Сигнал | Пін | Призначення |
|---|---|---|
| VCP TX/RX | PA2 / PA3 | USART2 115200, **RX у перериванні** |
| MPU-6050 SCL/SDA | PB8 / PB9 | I²C bit-bang (`BOARD_I2C_HAL=0`), 0x68 |
| W25Q64 SCK/MISO/MOSI/CS# | PB3 / PB4 / PB5 / PB10 | SPI1, 3 МГц |
| Потенціометр | PA0 | ADC1_IN0 |
| Серво pan / tilt | PA6 / PA7 | TIM3_CH1/CH2, 50 Гц |
| Кнопка MODE | PA10 (D2) | **EXTI10, спад** |
| LED LD4 | PA5 | індикація |
| **Проби LA: CTRL / EVT / LONG** | **PA9 / PA15 / PB0** | ctrl_task, реакція на кнопку, довга операція |
| **Фікстура: STIM_EN / FAULT_SDA** | **PA1 / PA4** | генератор натискань, утримання SDA на GND |
