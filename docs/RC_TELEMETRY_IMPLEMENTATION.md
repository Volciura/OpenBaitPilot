# RC and telemetry implementation — history and current contract

## Актуальное состояние — 10.12.2026

[ПРОВЕРЕНО программно] UART SENS, реальные измерения питания/GPS и обработка Save/Go реализованы. Ниже сохранена история ноября; фразы «диагностика без выходов», «calibrated=0», «нет транспорта» и «нет миссий» описывают ранние этапы. Текущие пороги 1300/1700 и нейтраль1480–1520, calibrated=1. Команда считается по нескольким новым пригодным кадрам с неизменной непрерывностью; разные кадры с одинаковыми числами являются допустимым удержанием. Повтор одного кадра, ошибки checksum и тишина не подтверждают CH1/CH2/CH4, режим или нейтраль. Тайм-аут проверяется каждый проход.

[ПРОВЕРЕНО программно] `GPS_STATUS=(satellites<<8)|selected_point` сохранён. Фактическая цель и последний отказ RC-команды доступны отдельно в `autopilot.command_status`; wire-пакеты не расширялись. Существующий сигнал сохранения точки не переименован в подтверждение Flash: это прежнее событие принятия в RAM. Проверенная долговечность имеет отдельные `point_stored_sequence/count`; новые звуковые коды не назначены. Ошибочный запрос новой цели сохраняет действующую миссию.

[УТОЧНИТЬ] Каждый промежуточный пункт скана255 пока создаёт обычное уведомление прибытия; очередь может сохранить устаревшие тройные сигналы при отсутствии опроса. Изменение звуков, TTL очереди и отдельный сигнал завершения скана требуют проверки FS-i6 и согласования. RF-флаги/проверяемый sentinel реализованы, но удержанные значения без признака RF loss неотличимы от неподвижных стиков. Настройку ID62–64 выполнять после записи реальных кадров.

## История реализации 04–05.11.2026

[ПРОВЕРЕНО] Local sources inspected:
- /Users/Admin/Documents/Arduino/my_pixhawk/my_pixhawk.ino (sensor registration and updateTelemetryValues)
- /Users/Admin/Documents/Arduino/libraries/iBUSTelemetry-Arduino-master/iBUSTelemetry.cpp (run, getSensorSize, gpsStateValues)
- /Users/Admin/Documents/Arduino/libraries/iBUSTelemetry-Arduino-master/iBUSSensors.h

Protocol: 115200 8N1, requests are 4 bytes: 04, command|address, checksum LE.
Commands 80 discovery, 90 type, A0 value. Addresses 1..11 for this project.
Checksum = FFFF minus all preceding bytes. Discovery echoes request;
type response is 06 command|address type size checksumLE; value response
is size+4, command|address, valueLE, checksumLE. Types <80 use 2 bytes,
others 4. gpsStateValues(wp,sat) = (sat<<8)|wp.

Legacy slot order (type hex):
1 GPS_STATUS 0B; 2 ARMED 15; 3 FLIGHT_MODE 16; 4 GPS_ALT 82;
5 COG 0A; 6 EXTV 03; 7 BAT_CURR 05; 8 GROUND_SPEED 13;
9 GPS_DIST 14; 10 GPS_LAT 80; 11 GPS_LON 81.
Encoder accepts raw values, exactly as legacy setSensorValue, without FP scaling.
Legacy library delays 100 us before answering; this timing is not yet measured on STM32.

[ПРОВЕРЕНО] rc_mapping is integrated into main, without motor outputs or GPS writes.
rc_config contains measured-endpoint-based trigger boundaries, but calibrated=0. Hardware gestures stay disabled until
measured calibration is populated. Axis low < neutral_low <= neutral_high < high;
positive=+1 means increasing raw value is RIGHT/UP; -1 means decreasing.
Configure SWC acceptance windows and neutral_ms/gesture_ms/mode_ms (>0), then calibrated=1.
Do not enable or change calibration while operating actuators.

CH2 selects 0..9, clamped; CH1 records command and selected point atomically in the
foreground loop. Both sticks need stable neutral after RC loss or mode change.
CH1 is blocked whenever CH2 is not neutral; it must requalify neutral before action.
The wide interval between neutral and trigger thresholds supplies hysteresis;
neutral and extreme positions require stable time. No repeat while held.
Requests are diagnostic only: last_command 1 save right, 2 save left,
3 go right, 4 go left. command_count increments once. These are NOT successful saves
or running missions. Home and missing-GPS policies remain for the mission layer.

[ПЛАН] ibus_sens currently provides a tested protocol encoder only, not UART transport.
No transmission on PB10 is enabled by these changes. No placeholder measurements
are advertised yet. Preserve configured USART3/PB10 open-drain half-duplex.
After electrical verification, implement nonblocking RX/request diagnostics and TX
turnaround, inspect discovery/type/value counters and all 11 slots on the FS-i6.
Use point 0 then 1 with satellite count 0 to verify GPS_STATUS display without
claiming GPS fix; confirm signed coordinate encoding and legacy raw scales separately.

[УТОЧНИТЬ] Measure CH1 left/center/right, CH2 down/center/up and neutral jitter.
Confirm stable-time filtering experimentally. Test sensor display/timing on IA10B.
No pin assignment or transmitter setting changed.

Host tests: cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -ICore/Inc tests/test_rc_sens.c Core/Src/rc_mapping.c Core/Src/ibus_sens.c -o /tmp/openbait-rc-test
Run /tmp/openbait-rc-test. Synthetic calibration in tests is not production calibration.

## Endpoint measurements supplied by user
CH1 left/center/right = 1240/1488/1747, increasing means RIGHT.
CH2 down/center/up = 1006/1500/1996, increasing means UP.
Trigger thresholds are midpoint(center, endpoint): CH1 1364/1617, CH2 1253/1748.
Provisional neutral +/-20 and timing 150/80/100 ms remain unverified; gesture
enabling remains OFF pending neutral jitter measurement. SWC windows are also
provisional around previously observed 1000/1500/2000 positions.

## Superseding user-approved gesture configuration
Both CH1/CH2: low trigger <=1300, high trigger >=1700, neutral inclusive
1480..1520. Increasing means RIGHT/UP. calibrated=1: diagnostic requests enabled.
This supersedes the earlier midpoint thresholds, asymmetric CH1 neutral and
disabled-calibration notes above. Stable neutral 150 ms, gesture 80 ms, mode 100 ms
remain configurable bench-test settings. No GPS saves, motor outputs or missions
are executed. Verify CH1 measured center 1488 reliably returns inside the window.

[РЕШЕНО, 2026-11-05] Stable SWC mode changes reset selected_point to Home 0. Neutral gating remains mandatory. Same-mode recovery after RC loss preserves selection.

## SENS transport added 2026-11-05
[ПЛАН: hardware validation pending] ibus_sens_uart uses USART3 PB10 open-drain
half-duplex, single-byte interrupt reception and interrupt transmission. DWT cycle
counter schedules 100 us turnaround in foreground without busy waiting. Timeout
settings are public configuration variables: 3 ms request gap/stale request, 10 ms TX.
Rearms RX after transmission-complete; errors recover in foreground. Counters:
sens_rx_bytes, sens_requests, sens_responses, sens_checksum_errors, sens_timeouts,
sens_uart_errors, sens_last_uart_error, sens_last_request.
All 11 legacy slots are advertised. Selected point is real, satellites=0, armed=0;
Manual=4, Save=0, Go idle=WAIT 3, invalid RC=ERROR 8. All physical measurements
are zero placeholders, NOT verified zero voltage/current/depth/location. Legacy
protocol here has no verified per-value unavailable marker. Save/Go gestures are
rejected until GPS/storage/missions exist: COG=1000 and ERROR=8 for 1 second,
matching the legacy error convention. No successful-save beep is sent.
Electrical level and pull-up must be verified before wiring; no external pull-up
is assumed or configured by software. Receiver SENS signal to PB10, common GND;
SERVO stays PA3. Do not connect SENS supply to STM32 3V3. No actuators enabled.
Bench test: receiver polling makes requests/responses increase; verify all slots,
point changes, mode changes, no-fix/zero placeholders, errors and reconnection.
UI compatibility, turnaround and recovery still require real IA10B testing.

[РЕШЕНО, 2026-11-05] User requested temporary EXTV battery placeholder 12.1 V to suppress low-battery warning on the bench. Slot 6 uses 1210 (0.01 V units), configurable as sens_battery_placeholder_cv. This is not measured battery voltage; replace with real power-module measurement when available. Other measurement placeholders remain unchanged.

[РЕШЕНО, 2026-11-05] Bench testing: sens_command_error_overlay_enabled=0 suppresses the temporary ERROR/COG error overlay following Save/Go gestures. SWC telemetry stays Manual=4, Save=0, Go idle=WAIT 3. Invalid RC remains ERROR 8. Requests still only register diagnostically: no actual GPS save or mission execution. Set the configuration flag to 1 to restore the overlay.

## Обновление питания на пульте — 19.11.2026

EXTV и BAT_CURR получают согласованный снимок фильтрованных напряжения и тока
раз в 1000 мс. Первое валидное измерение передаётся сразу. При потере valid
выходные поля равны нулю, восстановление обновляет снимок сразу.
Сырой ADC и расчёт фильтра/ёмкости работают с прежней частотой.
