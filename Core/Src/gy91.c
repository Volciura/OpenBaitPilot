#include "gy91.h"
#include "main.h"

static I2C_HandleTypeDef bus;
static uint32_t last_poll;
static uint8_t ready;
volatile uint8_t gy91_imu_id, gy91_mag_id;
/* -1 until the AK8963 identity read is attempted; then HAL_StatusTypeDef. */
volatile int32_t gy91_bypass_ok = -1;
volatile int32_t gy91_mag_read_status = -1;
volatile int16_t gy91_mag_raw[3];
volatile uint32_t gy91_samples, gy91_errors;

static HAL_StatusTypeDef read_reg(uint8_t addr, uint8_t reg, uint8_t *data, uint16_t size)
{
    return HAL_I2C_Mem_Read(&bus, addr << 1, reg, I2C_MEMADD_SIZE_8BIT, data, size, 3);
}

static HAL_StatusTypeDef write_reg(uint8_t addr, uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(&bus, addr << 1, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, 3);
}

void GY91_Init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();
    GPIO_InitTypeDef pins = { .Pin = GPIO_PIN_8 | GPIO_PIN_9, .Mode = GPIO_MODE_AF_OD,
        .Pull = GPIO_PULLUP, .Speed = GPIO_SPEED_FREQ_HIGH, .Alternate = GPIO_AF4_I2C1 };
    HAL_GPIO_Init(GPIOB, &pins);
    bus.Instance = I2C1;
    bus.Init.ClockSpeed = 100000;
    bus.Init.DutyCycle = I2C_DUTYCYCLE_2;
    bus.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    if (HAL_I2C_Init(&bus) != HAL_OK) return;

    HAL_Delay(100);
    uint8_t addr, id;
    for (addr = 0x68; addr <= 0x69; ++addr) {
        if (read_reg(addr, 0x75, &id, 1) == HAL_OK) {
            gy91_imu_id = id;
            if (id == 0x70 || id == 0x71 || id == 0x73) break;
        }
    }
    if (addr > 0x69 || write_reg(addr, 0x6b, 1) != HAL_OK) return;
    HAL_Delay(10);
    /* Disable the MPU's internal bus master, then expose the auxiliary bus. */
    if (write_reg(addr, 0x6a, 0) != HAL_OK || write_reg(addr, 0x37, 2) != HAL_OK) return;
    HAL_Delay(10);
    uint8_t user_ctrl, int_pin_cfg;
    if (read_reg(addr, 0x6a, &user_ctrl, 1) != HAL_OK ||
        read_reg(addr, 0x37, &int_pin_cfg, 1) != HAL_OK) return;
    gy91_bypass_ok = !(user_ctrl & 0x20) && (int_pin_cfg & 0x02);
    if (!gy91_bypass_ok) return;
    for (unsigned attempt = 0; attempt < 3; ++attempt) {
        gy91_mag_read_status = read_reg(0x0c, 0, &id, 1);
        if (gy91_mag_read_status == HAL_OK) break;
        if (attempt < 2) HAL_Delay(10);
    }
    if (gy91_mag_read_status != HAL_OK) return;
    gy91_mag_id = id;
    if (id != 0x48 || write_reg(0x0c, 0x0a, 0) != HAL_OK) return;
    HAL_Delay(1);
    ready = write_reg(0x0c, 0x0a, 0x12) == HAL_OK; /* 16-bit continuous, 8 Hz */
}

void GY91_Process(void)
{
    uint32_t now = HAL_GetTick();
    if (!ready || now - last_poll < 150) return;
    last_poll = now;
    uint8_t data[8]; /* ST1, XYZ little-endian, ST2 */
    if (read_reg(0x0c, 0x02, data, sizeof(data)) != HAL_OK) {
        ++gy91_errors;
        ready = 0;
        return;
    }
    if (!(data[0] & 1) || (data[7] & 8)) return;
    for (unsigned axis = 0; axis < 3; ++axis)
        gy91_mag_raw[axis] = (int16_t)(data[1 + 2*axis] | (data[2 + 2*axis] << 8));
    ++gy91_samples;
}
