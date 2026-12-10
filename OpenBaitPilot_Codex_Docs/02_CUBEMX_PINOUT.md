# CubeMX / CubeIDE — текущая конфигурация (05.11.2026)

[ПРОВЕРЕНО] STM32F407VGTx LQFP100, STM32CubeIDE на macOS, HAL. SYS Debug = Serial Wire (PA13 SWDIO, PA14 SWCLK). На раннем скриншоте HSE и LSE Disable, система HSI 16 МГц; НЕ предполагать, что PLL уже изменен. CubeMX генерирует отдельные файлы периферии и сохраняет `USER CODE`.

| Интерфейс | Пины | Настройка | Статус |
|---|---|---|---|
| i-BUS SERVO | USART2_RX PA3, USART2_TX PA2 | Asynchronous 115200 8N1 | [ПРОВЕРЕНО] прием на PA3 |
| RX DMA SERVO | DMA1 Stream5 | Peripheral→Memory, Circular, Memory increment, Byte/Byte, High | [ПРОВЕРЕНО] |
| IRQ SERVO | USART2 global, DMA1 Stream5 global | включены | [ПРОВЕРЕНО] |
| i-BUS SENS | USART3_TX PB10 | Single Wire Half-Duplex 115200 8N1 | [ПРОВЕРЕНО пользователем] обмен работает |
| IRQ SENS | USART3 global | включено, priority 0 | [ПРОВЕРЕНО] |
| GPS UART | PB6 TX / PB7 RX, USART1 | 9600 8N1, DMA2 Stream2 Channel4 Circular | [РЕШЕНО] код и .ioc добавлены; на железе не проверено |
| ESP32 UART | TBD | отдельный UART | [УТОЧНИТЬ] |
| Компас | TBD | вероятно I2C, проверить модуль | [УТОЧНИТЬ] |
| ESC/руль/бункер | PA6 / PA7 / PB0 | TIM3 CH1/CH2/CH3, 50 Гц | [РЕШЕНО] реализовано, аппаратная проверка предстоит |
| Фара | PE9 | GPIO → отдельный MOSFET, фара 12 В / 12 Вт | [РЕШЕНО] GPIO_Output, активный высокий, после старта выключен |
| Габариты | PC7 | GPIO → отдельный MOSFET, габариты 5 В | [РЕШЕНО] GPIO_Output, активный высокий, после старта выключен |
| Power module | PA0 ADC1_IN0 voltage / PA4 ADC1_IN4 current | Scan 2 ranks, 12 бит, 480 cycles, DMA2 Stream0 Channel0 Normal | [РЕШЕНО] код и .ioc добавлены; на железе не проверено |
| microSD | проверить разводку платы | SDIO/SPI/FatFS | [УТОЧНИТЬ] |

**КРИТИЧЕСКОЕ РАСХОЖДЕНИЕ:** ранний `autopilot_wiring_v1.md` предлагал SERVO PA10/USART1, SENS PA2/USART2, GPS PB10/PB11/USART3. Это УСТАРЕЛО. В текущей конфигурации SERVO PA3/USART2, SENS PB10/USART3. Не подключать GPS к PB10, пока там SENS.

[ПРОВЕРЕНО] ST-LINK V2 по SWD успешно прошил и верифицировал проект; Debug останавливался в `main`. Ранний билд 0 errors/0 warnings, text=11744, data=12, bss=1740. STLinkUpgrade показывал firmware Unknown и отсутствие DFU, но фактическая прошивка работала. Шаг мигания LED пользователь решил пропустить.

[ПРОВЕРЕНО] Позднее STM32 Debug Live Expressions показывали `ibus_valid_frames=3869`, `ibus_bad_frames=0`, `ibus_channels[0]=1487`, `[1]=1500`, `[8]=1000`; приемник действительно читается. Ранее была ошибка `redefinition of IBUS_Process` — исправлена перед успешным запуском. В исходниках сверить `main.c`, `usart.c`, `dma.c`, `stm32f4xx_it.c`, `.ioc`.

Реализация Circular DMA должна корректно учитывать NDTR, переполнение, ISR/IDLE и таймаут кадров; не писать долгий блокирующий код в IRQ и не разрушать генерацией MX пользовательские функции.

[РЕШЕНО] GPS и ADC IRQ priority 2, существующие SERVO/SENS priority 0. ADC запускается раз в 50 мс. I²C сейчас не включён; PB8/PB9 свободны в .ioc для будущего GY-91. Назначение I²C ещё не реализовано. См. `../docs/GPS_POWER_IMPLEMENTATION.md`.

## Провода пользователя — 05.11.2026

[ПРОВЕРЕНО пользователем] Power Module: коричневый GND → GND, красный VOLTAGE → PA0, жёлтый CURRENT → PA4. Красный — измерение напряжения, не питание.

[ПРОВЕРЕНО по фото] GPS: жёлтый RXD → PB6, зелёный TXD → PB7; красный VCC → стабилизированные +5,0 В (сопоставлено с документацией NXP ReadyToSky M8N и стабилизатором LB33 на фото; аппаратно ещё не проверено). GND → общая земля (чёрный провод скрыт оболочкой, сверить с площадкой). Белый SDA и оранжевый SCL пока не подключать. Подробности и исходное фото: [GPS/Power](../docs/GPS_POWER_IMPLEMENTATION.md#цвета-проводов-конкретных-модулей).

[РЕШЕНО 05.11.2026] CURRENT перенесён с PA1 на PA4 по запросу пользователя; новая распиновка обновлена в коде и .ioc, аппаратная проверка PA4 предстоит. Цвета проводов подтверждены пользователем, PA1 больше не использовать для CURRENT.

[РЕШЕНО пользователем 05.11.2026] PA1 — нерабочий контакт данной платы, исключён из доступных пинов для любых будущих назначений. [ПРОВЕРЕНО пользователем] После переноса CURRENT на PA4 всё работает; точная калибровка тока отложена.

## Назначения 17.11.2026

[РЕШЕНО пользователем] Использовать встроенную W25Q16 вместо microSD; BNO086 планируется вместо GY-91 на тех же I²C-пинах. Пользователь разрешил назначить UART для ESP32.

| Узел | STM32 | Подключение / состояние |
|---|---|---|
| W25Q16 CS | PA15 | Встроенная SPI Flash, GPIO active-low |
| W25Q16 SCK/MISO/MOSI | PB3/PB4/PB5 | SPI1, mode 0, 2 МГц при текущем HSI16 |
| ESP32 TX STM32 | PC10 UART4_TX | → ESP32 X2 GPIO4 RX |
| ESP32 RX STM32 | PC11 UART4_RX | ← ESP32 X2 GPIO5 TX |
| ESP32 UART | UART4, DMA1 Stream2 channel4 RX | 115200 8N1; изменить сохранённый baud X2 на 115200 |
| BNO086, план | PB8 SCL / PB9 SDA | Вместо GY-91; пока программный эмулятор OrientationData |

[ПРОВЕРЕНО программно] Конфликта с ESC PA6, рулём PA7, бункером PB0, ADC PA0/PA4 и SWD PA13/PA14 нет. PB3 занят Flash, SWO недоступен; PC10/PC11 нельзя одновременно использовать для SDIO 4-bit. PA1 не используется. Новые SPI/UART пины внесены в .ioc, реальная инициализация — в w25q16.c и bridge_uart.c. Аппаратная проверка и CubeMX-регенерация не выполнялись.
