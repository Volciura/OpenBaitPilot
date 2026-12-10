# OpenBaitPilot

STM32F407VGT6 / DevEBox, HAL, STM32CubeIDE.

- [Документация проекта](OpenBaitPilot_Codex_Docs/README.md)
- [GPS и Power Module: подключение, конфигурация, проверка](docs/GPS_POWER_IMPLEMENTATION.md)
- [RC и телеметрия](docs/RC_TELEMETRY_IMPLEMENTATION.md)

GPS: USART1 PB6/PB7, 9600 8N1, DMA. Power: ADC1 PA0/PA4, коэффициенты 10.1 /17.0 /0.0, Vref 3.3. Общие данные: `autopilot_state.gps` и `.power`. Аппаратная проверка новых датчиков ещё требуется; подробности по ссылке выше.

Для сборки открыть проект в CubeIDE, Refresh, Build. Текущий исходный код не требует предварительной генерации CubeMX. Тесты логики:

```sh
cc -std=c11 -Wall -Wextra -Werror -fsanitize=undefined -ICore/Inc tests/test_gps_power.c Core/Src/gps.c Core/Src/power_monitor.c -o /tmp/openbait-gps-power-test
/tmp/openbait-gps-power-test
cc -std=c11 -Wall -Wextra -Werror -fsanitize=undefined -ICore/Inc tests/test_rc_sens.c Core/Src/rc_mapping.c Core/Src/ibus_sens.c -o /tmp/openbait-rc-test
/tmp/openbait-rc-test
```

## Автопилот — 17.11.2026

Реализованы Smart Course Hold, Save/Go, доставка, RTL, опциональный Home-якорь, сканирование, хранение в W25Q16 и API Android. Якорь после возвращения домой выключен по умолчанию и настраивается из Android (ID65, schema v3): без якоря прибытие Home фиксирует нейтраль до новой команды, без повторного RTL при потере/восстановлении связи или GPS. Добавлены watchdog, RF-failsafe, проверки маршрута и журнал RAM. Напряжение/ток используются только для телеметрии и оповещения, без автоматического RTL/STOP; пороги отключены. Драйвер BNO086 подготовлен, но выключен до установки датчика; эмулятор не допускается к реальному автономному управлению. Аппаратные испытания предстоят.

- [Реализация, подключения и испытания](docs/AUTOPILOT_IMPLEMENTATION.md)
- [Все настройки и протокол будущего Android](docs/AUTOPILOT_ANDROID_SETTINGS.md)
- Все host-тесты: `tests/run_host_tests.sh`.

UART4: PC10 TX / PC11 RX, 115200 8N1; X2 ESP32 должен быть настроен на ту же скорость. W25Q16: SPI1 PB3/PB4/PB5, CS PA15; microSD не используется. Нерабочий PA1 не задействован.

## Проверка failsafe — 30.11.2026

При потере i-BUS во всех режимах, а также аварийной остановке миссии по GPS/ориентации/таймауту габариты PC7 мигают 500 мс ON / 500 мс OFF. Диагностика: `autopilot.failsafe_flags`, `autopilot.marker_on`. Исправлены отмена миссии при восстановлении RC в Go и незапрошенный перезапуск после последовательных отказов ориентации/GPS. Все девять наборов host-тестов проходят; Debug ELF собран, на плату не загружен.

Потеря радиосвязи при продолжающихся валидных i-BUS кадрах пока не распознаётся; watchdog и защита по напряжению/току не реализованы. [Полный результат проверки, условия срабатывания и стендовые проверки](docs/AUTOPILOT_IMPLEMENTATION.md#проверка-failsafe--30112026).
