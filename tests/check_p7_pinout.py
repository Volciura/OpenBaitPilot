"""Compare CubeMX assignments with the pin and DMA tables of the ordered P7."""
import csv
from pathlib import Path

root = Path(__file__).resolve().parents[1]
p7 = root / "hardware/carrier/rev_b_pcb24_p7_nano"
cfg = {}
for line in (root / "OpenBaitPilot.ioc").read_text().splitlines():
    if "=" in line and not line.startswith("#"):
        key, value = line.split("=", 1)
        assert key not in cfg, key
        cfg[key] = value


def indexed(prefix, count):
    values = [cfg[prefix + str(i)] for i in range(int(cfg[count]))]
    assert len(set(values)) == len(values), prefix
    return values


pins = indexed("Mcu.Pin", "Mcu.PinsNb")
ips = indexed("Mcu.IP", "Mcu.IPNb")
assert {"USART6", "SDIO", "ADC1", "I2C1"} <= set(ips)
assert "UART4" not in ips and "SPI2" not in ips
# CubeMX normally inserts its own startup calls for newly mapped peripherals.
# These drivers own their initialization (notably the delayed SD card probe).
startup = {fields[2]: fields[3] for fields in
           (item.split("-") for item in cfg["ProjectManager.functionlistsort"].split(","))}
for peripheral in ("I2C1", "SDIO", "SPI1", "TIM3", "USART6"):
    assert startup[peripheral] == "true", peripheral
for peripheral in ("GPIO", "DMA", "USART1", "USART2", "USART3", "ADC1"):
    assert startup[peripheral] == "false", peripheral
with (p7 / "signals.csv").open(encoding="utf-8-sig") as f:
    signal = {row["net"]: row["stm32"] for row in csv.DictReader(f)}


def check(net, function, **settings):
    pin = signal[net]
    assert pin in pins, net
    for key, value in dict(settings, Signal=function).items():
        assert cfg.get(pin + "." + key) == value, (net, pin, key, value)


for net in ("WK_UP", "UNUSABLE", "GPS_RX"):
    assert signal[net] not in {pin.split("-")[0] for pin in pins}
check("HEADLIGHT", "GPIO_Output", GPIO_Label="Headlight")
check("MARKER", "GPIO_Output", GPIO_Label="MarkerLights")
check("C3_RX", "USART6_TX")
check("C3_TX", "USART6_RX", GPIO_PuPd="GPIO_PULLUP")
assert cfg["USART6.BaudRate"] == "115200"
for rank, (net, channel) in enumerate([("BAT_V", "10"), ("BAT_I", "4")]):
    check(net, "ADCx_IN" + channel, GPIO_Label=net)
    suffix = "-" + str(rank) + r"\#ChannelRegularConversion"
    assert cfg["ADC1.Channel" + suffix] == "ADC_CHANNEL_" + channel
    assert cfg["ADC1.Rank" + suffix] == str(rank + 1)
for line in ("CMD", "CK", "D0"):
    check("SD_" + line, "SDIO_" + line, Mode="SD_1_bit")
for net in ("SD_D1", "SD_D2", "SD_D3"):
    check(net, "GPIO_Input", GPIO_PuPd="GPIO_PULLUP")
check("S3_NCS", "GPIO_Output", PinState="GPIO_PIN_SET")
check("S3_READY", "GPIO_Input", GPIO_PuPd="GPIO_PULLDOWN")
for net in ("S3_CLK", "S3_MISO", "S3_MOSI"):
    check(net, "GPIO_Analog")
for net, function in (("IMU_SDA", "I2C1_SDA"), ("IMU_SCL", "I2C1_SCL"),
                      ("GPS_TX", "USART1_TX"), ("RC_SERVO", "USART2_RX"),
                      ("RC_SENS", "USART3_TX"), ("MOTOR", "S_TIM3_CH1"),
                      ("RUDDER", "S_TIM3_CH2"), ("HOPPER", "S_TIM3_CH3")):
    check(net, function)

with (p7 / "dma.csv").open(encoding="utf-8-sig") as f:
    streams = {r["request"]: "DMA{controller}_Stream{stream}".format(**r)
               for r in csv.DictReader(f)}
requests = indexed("Dma.Request", "Dma.RequestsNb")
assert set(requests) == {"USART1_RX", "USART2_RX", "USART6_RX", "ADC1", "SDIO"}
assert len(set(streams.values())) == len(streams)
for i, request in enumerate(requests):
    assert cfg[f"Dma.{request}.{i}.Instance"] == streams[request], request
for request in ("USART6_RX", "SDIO"):
    assert not cfg.get("NVIC." + streams[request] + "_IRQn", "").startswith("true")
print("P7 CubeMX pin and DMA assignments match the ordered board")
