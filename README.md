# OpenBaitPilot

STM32F407VGT6 / DevEBox, HAL, STM32CubeIDE.

- [Документация проекта](OpenBaitPilot_Codex_Docs/README.md)
- [P7 Nano · заказанная версия с ESP32-S3 Nano](hardware/carrier/rev_b_pcb24_p7_nano/README.md) · [Gerber, BOM и CPL для NextPCB](hardware/carrier/rev_b_pcb24_p7_nano/nextpcb_rev0_smd5/README.md)
- [Плата Rev B · PCB24 P5, заказ и самостоятельная сборка](hardware/carrier/README.md)
- [Комплект для 3D-печати корпусов автопилота и компаса](hardware/OpenBaitPilot-P5-BNO086-print.zip) · [Направляющие P5](hardware/carrier/rev_b_pcb24/case/slide/README.md) · [Компас BNO086](hardware/compass/README.md)
- [GPS и Power Module: подключение, конфигурация, проверка](docs/GPS_POWER_IMPLEMENTATION.md)
- [RC и телеметрия](docs/RC_TELEMETRY_IMPLEMENTATION.md)

GPS: текущие код и .ioc используют USART1 Single Wire RX через PB6, 9600 8N1, DMA. Пользователь подтвердил зелёный TXD → PB6 и жёлтый RXD → PB7; PB7 текущая прошивка не использует. Качество приёма будет проверено на улице. Power: ADC1 PA0/PA4, коэффициенты 10.1 /17.0 /0.0, Vref 3.3. Общие данные: `autopilot_state.gps` и `.power`. Аппаратная проверка новых датчиков ещё требуется; подробности по ссылке выше.

Для сборки открыть проект в CubeIDE, Refresh, Build. Текущий исходный код не требует предварительной генерации CubeMX. Тесты логики:

```sh
cc -std=c11 -Wall -Wextra -Werror -fsanitize=undefined -ICore/Inc tests/test_gps_power.c Core/Src/gps.c Core/Src/power_monitor.c -o /tmp/openbait-gps-power-test
/tmp/openbait-gps-power-test
cc -std=c11 -Wall -Wextra -Werror -fsanitize=undefined -ICore/Inc tests/test_rc_sens.c Core/Src/rc_mapping.c Core/Src/ibus_sens.c -o /tmp/openbait-rc-test
/tmp/openbait-rc-test
```

## Автопилот — 17.11.2026

Реализованы Smart Course Hold, Save/Go, доставка, RTL, опциональный Home-якорь, сканирование, хранение в W25Q16 и API Android. Якорь после возвращения домой выключен по умолчанию и настраивается из Android (ID65, schema v3): без якоря прибытие Home фиксирует нейтраль до новой команды, без повторного RTL при потере/восстановлении связи или GPS. Добавлены watchdog, RF-failsafe, проверки маршрута и журнал RAM. Напряжение/ток используются только для телеметрии и оповещения, без автоматического RTL/STOP; пороги отключены. По запросу пользователя от 10.12.2026 BNO086 включён по умолчанию: PB8 SCL / PB9 SDA, I²C-адрес 0x4A; GY-91 в этой конфигурации не инициализируется; эмулятор не допускается к реальному автономному управлению. Аппаратные испытания предстоят.

- [Реализация, подключения и испытания](docs/AUTOPILOT_IMPLEMENTATION.md)
- [Настройки и действующий протокол Android](docs/AUTOPILOT_ANDROID_SETTINGS.md)
- Все host-тесты: `tests/run_host_tests.sh`.

UART4: PC10 TX / PC11 RX, 115200 8N1; X2 ESP32 должен быть настроен на ту же скорость. W25Q16: SPI1 PB3/PB4/PB5, CS PA15; microSD не используется. Нерабочий PA1 не задействован.

## История проверки failsafe — 30.11.2026

При потере i-BUS во всех режимах, а также аварийной остановке миссии по GPS/ориентации/таймауту габариты PC7 мигают 500 мс ON / 500 мс OFF. Диагностика: `autopilot.failsafe_flags`, `autopilot.marker_on`. Исправлены отмена миссии при восстановлении RC в Go и незапрошенный перезапуск после последовательных отказов ориентации/GPS. Все девять наборов host-тестов проходят; Debug ELF собран, на плату не загружен.

[ИСТОРИЯ] Это ограничение относилось к 30.11.2026. Сейчас есть RF-флаги, настраиваемый sentinel и IWDG; удержанные кадры без RF-признака по-прежнему требуют проверки приёмника. Питание по согласованному контракту остаётся только телеметрией, без автоматического RTL/STOP. [Полный результат проверки, условия срабатывания и стендовые проверки](docs/AUTOPILOT_IMPLEMENTATION.md#проверка-failsafe--30112026).

## Проверка аудита — 10.12.2026

[ПРОВЕРЕНО host-тестами] Команды/нейтраль подтверждаются по новым кадрам iBUS; IDLE-границы сохраняют собственное время. GPS использует согласованные новые эпохи RMC/GGA. Совместный отказ GPS/IMU фиксирует остановку, первоначальный SCH требует 4 м. Автовыбор озера больше не стирает точки; запись новой Home подтверждает замену слота. Статусы принятия точки в RAM и проверки Flash разделены. Все участки скана проверяются до замены миссии; ошибочный переход фиксирует STOP. Усилены валидация PWM/sentinel и защита от старых сессий; выход из симулятора требует нового допуска управления.

[Подробный отчёт по разделам 4–7, тестам и вопросам раздела 8](docs/AUDIT_IMPLEMENTATION_2026-12-10.md). Полная сборка STM32, CubeMX, загрузка платы и испытания механизмов в рамках этой проверки не выполнялись. Форматы сообщений, пины и раскладка пульта сохранены. Запуск всех локальных проверок: `sh tests/run_host_tests.sh`.
