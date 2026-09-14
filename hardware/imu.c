#include "imu.h"

#include "OLED.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define MPU_WHO_AM_I_REG          0x75U
#define MPU_PWR_MGMT_1_REG        0x6BU
#define MPU_PWR_MGMT_2_REG        0x6CU
#define MPU_SMPLRT_DIV_REG        0x19U
#define MPU_CONFIG_REG            0x1AU
#define MPU_GYRO_CONFIG_REG       0x1BU
#define MPU_ACCEL_CONFIG_REG      0x1CU
#define MPU_ACCEL_CONFIG2_REG     0x1DU
#define MPU_I2C_MST_CTRL_REG      0x24U
#define MPU_I2C_SLV0_ADDR_REG     0x25U
#define MPU_I2C_SLV0_REG_REG      0x26U
#define MPU_I2C_SLV0_CTRL_REG     0x27U
#define MPU_I2C_SLV4_ADDR_REG     0x31U
#define MPU_I2C_SLV4_REG_REG      0x32U
#define MPU_I2C_SLV4_DO_REG       0x33U
#define MPU_I2C_SLV4_CTRL_REG     0x34U
#define MPU_I2C_SLV4_DI_REG       0x35U
#define MPU_I2C_MST_STATUS_REG    0x36U
#define MPU_INT_PIN_CFG_REG       0x37U
#define MPU_INT_ENABLE_REG        0x38U
#define MPU_ACCEL_XOUT_H_REG      0x3BU
#define MPU_EXT_SENS_DATA_00_REG  0x49U
#define MPU_USER_CTRL_REG         0x6AU
#define MPU_SIGNAL_PATH_RESET_REG 0x68U

#define MPU_WHO_AM_I_6500         0x70U
#define MPU_WHO_AM_I_6050         0x68U
#define MPU_WHO_AM_I_9250         0x71U

#define IST8310_I2C_ADDR          0x0EU
#define IST8310_CHIP_ID           0x10U
#define IST8310_REG_WAI           0x00U
#define IST8310_REG_DATA_START    0x03U
#define IST8310_REG_CTRL1         0x0AU
#define IST8310_REG_CTRL2         0x0BU
#define IST8310_REG_AVG_CTRL      0x41U
#define IST8310_REG_SRPD_CTRL     0x42U

#define MPU_ACCEL_SENS_4G         8192.0f
#define MPU_GYRO_SENS_500DPS      65.5f
#define IST8310_UT_PER_LSB        0.3f
#define RAD_TO_DEG                57.2957795f
#define GYRO_CALIBRATION_SAMPLES  200U
#define IMU_SAMPLE_DT_SEC         0.001f
#define MAG_TRIGGER_PERIOD_TICKS  10U
#define MAG_READ_DELAY_TICKS      6U
#define IMU_DISPLAY_PERIOD_TICKS  20U
#define MPU_I2C_SLV_ENABLE        0x80U
#define MPU_I2C_SLV4_DONE_MASK    0x40U
#define IMU_ACCEL_LPF_ALPHA       0.15f
#define IMU_MAG_LPF_ALPHA         0.25f
#define IMU_RP_CORRECTION_GAIN    0.015f
#define IMU_YAW_CORRECTION_GAIN   0.08f
#define IMU_MAG_MIN_VALID_LSB     10
#define IMU_DEFAULT_YAW_SCALE     1.85f  //Y轴 2.0

static IMU_Data_t g_imu;
static float g_gyro_bias[3];
static float g_accel_lpf[3];
static float g_mag_lpf[3];
static float g_gyro_sens_lsb_per_dps;
static float g_yaw_scale;
static uint16_t g_display_divider;
static uint8_t g_mag_tick_divider;
static uint8_t g_mag_wait_ticks;
static bool g_angle_seeded;
static bool g_mag_measure_pending;
static bool g_mag_seeded;

static void IMU_SPI5_Init(void)
{
    __HAL_RCC_SPI5_CLK_ENABLE();

    SPI5->CR1 = 0U;
    SPI5->CR1 = SPI_CR1_MSTR |
                SPI_CR1_SSM |
                SPI_CR1_SSI |
                SPI_CR1_CPOL |
                SPI_CR1_CPHA |
                SPI_CR1_BR_1 |
                SPI_CR1_BR_0;
    SPI5->CR1 |= SPI_CR1_SPE;

    (void)SPI5->SR;
    (void)SPI5->DR;
}

static void IMU_CS_Select(void)
{
    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
}

static void IMU_CS_Release(void)
{
    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
}

static uint8_t IMU_SPI_TransferByte(uint8_t tx)
{
    while ((SPI5->SR & SPI_SR_TXE) == 0U) {
    }
    *(__IO uint8_t *)&SPI5->DR = tx;

    while ((SPI5->SR & SPI_SR_RXNE) == 0U) {
    }

    return *(__IO uint8_t *)&SPI5->DR;
}

static bool IMU_SPI_WriteRegister(uint8_t reg, uint8_t value)
{
    IMU_CS_Select();
    (void)IMU_SPI_TransferByte(reg & 0x7FU);
    (void)IMU_SPI_TransferByte(value);
    while ((SPI5->SR & SPI_SR_BSY) != 0U) {
    }
    IMU_CS_Release();
    return true;
}

static bool IMU_SPI_ReadRegisters(uint8_t reg, uint8_t *buffer, uint16_t length)
{
    if ((buffer == NULL) || (length == 0U)) {
        return false;
    }

    IMU_CS_Select();
    (void)IMU_SPI_TransferByte(reg | 0x80U);
    for (uint16_t i = 0; i < length; ++i) {
        buffer[i] = IMU_SPI_TransferByte(0xFFU);
    }
    while ((SPI5->SR & SPI_SR_BSY) != 0U) {
    }
    IMU_CS_Release();

    return true;
}

static float IMU_WrapAngle(float angle_deg)
{
    while (angle_deg > 180.0f) {
        angle_deg -= 360.0f;
    }
    while (angle_deg < -180.0f) {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

static float IMU_BlendAngle(float predicted_deg, float measured_deg, float gain)
{
    float error_deg = IMU_WrapAngle(measured_deg - predicted_deg);
    return IMU_WrapAngle(predicted_deg + (gain * error_deg));
}

static bool IMU_IsKnownChip(uint8_t chip_id)
{
    return (chip_id == MPU_WHO_AM_I_6500) ||
           (chip_id == MPU_WHO_AM_I_6050) ||
           (chip_id == MPU_WHO_AM_I_9250);
}

static float IMU_GetGyroSensitivityFromConfig(uint8_t gyro_config)
{
    switch ((gyro_config >> 3U) & 0x03U) {
        case 0U:
            return 131.0f;
        case 1U:
            return 65.5f;
        case 2U:
            return 32.8f;
        case 3U:
            return 16.4f;
        default:
            return 65.5f;
    }
}

static void IMU_MapMagAxes(const int16_t raw[3], float mapped_uT[3])
{
    /*
     * IST8310 is mounted with a board rotation relative to MPU6600.
     * This mapping aligns the magnetometer frame to the accel/gyro frame
     * so heading uses the same board axes as roll/pitch/yaw.
     */
    mapped_uT[0] = raw[1] * IST8310_UT_PER_LSB;
    mapped_uT[1] = -raw[0] * IST8310_UT_PER_LSB;
    mapped_uT[2] = raw[2] * IST8310_UT_PER_LSB;
}

static bool IMU_ReadRawBurst(int16_t accel[3], int16_t gyro[3], float *temp_c)
{
    uint8_t data[14];
    int16_t raw_temp;

    if (!IMU_SPI_ReadRegisters(MPU_ACCEL_XOUT_H_REG, data, sizeof(data))) {
        return false;
    }

    accel[0] = (int16_t)(((uint16_t)data[0] << 8U) | data[1]);
    accel[1] = (int16_t)(((uint16_t)data[2] << 8U) | data[3]);
    accel[2] = (int16_t)(((uint16_t)data[4] << 8U) | data[5]);
    raw_temp = (int16_t)(((uint16_t)data[6] << 8U) | data[7]);
    gyro[0] = (int16_t)(((uint16_t)data[8] << 8U) | data[9]);
    gyro[1] = (int16_t)(((uint16_t)data[10] << 8U) | data[11]);
    gyro[2] = (int16_t)(((uint16_t)data[12] << 8U) | data[13]);

    if (temp_c != NULL) {
        *temp_c = 21.0f + ((float)raw_temp / 333.87f);
    }

    return true;
}

static bool IMU_AuxWaitForDone(uint32_t timeout_loops)
{
    uint8_t status = 0;

    while (timeout_loops-- > 0U) {
        if (!IMU_SPI_ReadRegisters(MPU_I2C_MST_STATUS_REG, &status, 1U)) {
            return false;
        }
        if ((status & MPU_I2C_SLV4_DONE_MASK) != 0U) {
            return true;
        }
    }

    return false;
}

static bool IMU_AuxWriteRegister(uint8_t reg, uint8_t value)
{
    if (!IMU_SPI_WriteRegister(MPU_I2C_SLV4_ADDR_REG, IST8310_I2C_ADDR)) {
        return false;
    }
    if (!IMU_SPI_WriteRegister(MPU_I2C_SLV4_REG_REG, reg)) {
        return false;
    }
    if (!IMU_SPI_WriteRegister(MPU_I2C_SLV4_DO_REG, value)) {
        return false;
    }
    if (!IMU_SPI_WriteRegister(MPU_I2C_SLV4_CTRL_REG, MPU_I2C_SLV_ENABLE)) {
        return false;
    }

    return IMU_AuxWaitForDone(3000U);
}

static bool IMU_AuxReadRegister(uint8_t reg, uint8_t *value)
{
    if (value == NULL) {
        return false;
    }

    if (!IMU_SPI_WriteRegister(MPU_I2C_SLV4_ADDR_REG, (uint8_t)(IST8310_I2C_ADDR | 0x80U))) {
        return false;
    }
    if (!IMU_SPI_WriteRegister(MPU_I2C_SLV4_REG_REG, reg)) {
        return false;
    }
    if (!IMU_SPI_WriteRegister(MPU_I2C_SLV4_CTRL_REG, MPU_I2C_SLV_ENABLE)) {
        return false;
    }
    if (!IMU_AuxWaitForDone(3000U)) {
        return false;
    }

    return IMU_SPI_ReadRegisters(MPU_I2C_SLV4_DI_REG, value, 1U);
}

static bool IMU_MagConfigureAutoRead(void)
{
    if (!IMU_SPI_WriteRegister(MPU_I2C_SLV0_ADDR_REG, (uint8_t)(IST8310_I2C_ADDR | 0x80U))) {
        return false;
    }
    if (!IMU_SPI_WriteRegister(MPU_I2C_SLV0_REG_REG, IST8310_REG_DATA_START)) {
        return false;
    }
    if (!IMU_SPI_WriteRegister(MPU_I2C_SLV0_CTRL_REG, (uint8_t)(MPU_I2C_SLV_ENABLE | 0x06U))) {
        return false;
    }

    return true;
}

static bool IMU_MagInit(void)
{
    uint8_t chip_id = 0;

    HAL_GPIO_WritePin(MAG_RST_GPIO_Port, MAG_RST_Pin, GPIO_PIN_RESET);
    HAL_Delay(2);
    HAL_GPIO_WritePin(MAG_RST_GPIO_Port, MAG_RST_Pin, GPIO_PIN_SET);
    HAL_Delay(10);

    if (!IMU_SPI_WriteRegister(MPU_USER_CTRL_REG, 0x30U)) {
        return false;
    }
    if (!IMU_SPI_WriteRegister(MPU_I2C_MST_CTRL_REG, 0x0DU)) {
        return false;
    }

    if (!IMU_AuxWriteRegister(IST8310_REG_CTRL2, 0x01U)) {
        return false;
    }
    HAL_Delay(10);
    if (!IMU_AuxWriteRegister(IST8310_REG_AVG_CTRL, 0x24U)) {
        return false;
    }
    if (!IMU_AuxWriteRegister(IST8310_REG_SRPD_CTRL, 0xC0U)) {
        return false;
    }
    if (!IMU_AuxReadRegister(IST8310_REG_WAI, &chip_id)) {
        return false;
    }

    g_imu.mag_chip_id = chip_id;
    g_imu.mag_online = (chip_id == IST8310_CHIP_ID);
    if (!g_imu.mag_online) {
        return false;
    }

    if (!IMU_MagConfigureAutoRead()) {
        return false;
    }

    if (!IMU_AuxWriteRegister(IST8310_REG_CTRL1, 0x01U)) {
        return false;
    }
    HAL_Delay(10);

    return true;
}

static bool IMU_CalibrateGyro(void)
{
    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    float temp_c;
    int32_t gyro_sum[3] = {0};

    memset(g_gyro_bias, 0, sizeof(g_gyro_bias));

    for (uint16_t i = 0; i < GYRO_CALIBRATION_SAMPLES; ++i) {
        if (!IMU_ReadRawBurst(accel_raw, gyro_raw, &temp_c)) {
            return false;
        }

        gyro_sum[0] += gyro_raw[0];
        gyro_sum[1] += gyro_raw[1];
        gyro_sum[2] += gyro_raw[2];
        HAL_Delay(2);
    }

    g_gyro_bias[0] = (float)gyro_sum[0] / GYRO_CALIBRATION_SAMPLES;
    g_gyro_bias[1] = (float)gyro_sum[1] / GYRO_CALIBRATION_SAMPLES;
    g_gyro_bias[2] = (float)gyro_sum[2] / GYRO_CALIBRATION_SAMPLES;

    return true;
}

static void IMU_UpdateMagneticField(const uint8_t raw_bytes[6])
{
    float mapped_uT[3];

    g_imu.mag_raw[0] = (int16_t)((uint16_t)raw_bytes[0] | ((uint16_t)raw_bytes[1] << 8U));
    g_imu.mag_raw[1] = (int16_t)((uint16_t)raw_bytes[2] | ((uint16_t)raw_bytes[3] << 8U));
    g_imu.mag_raw[2] = (int16_t)((uint16_t)raw_bytes[4] | ((uint16_t)raw_bytes[5] << 8U));

    IMU_MapMagAxes(g_imu.mag_raw, mapped_uT);
    g_imu.mag_uT[0] = mapped_uT[0];
    g_imu.mag_uT[1] = mapped_uT[1];
    g_imu.mag_uT[2] = mapped_uT[2];

    if (!g_mag_seeded) {
        g_mag_lpf[0] = g_imu.mag_uT[0];
        g_mag_lpf[1] = g_imu.mag_uT[1];
        g_mag_lpf[2] = g_imu.mag_uT[2];
        g_mag_seeded = true;
    } else {
        g_mag_lpf[0] += IMU_MAG_LPF_ALPHA * (g_imu.mag_uT[0] - g_mag_lpf[0]);
        g_mag_lpf[1] += IMU_MAG_LPF_ALPHA * (g_imu.mag_uT[1] - g_mag_lpf[1]);
        g_mag_lpf[2] += IMU_MAG_LPF_ALPHA * (g_imu.mag_uT[2] - g_mag_lpf[2]);
    }
}

static bool IMU_ReadMagSample(void)
{
    uint8_t raw_bytes[6];

    if (!IMU_SPI_ReadRegisters(MPU_EXT_SENS_DATA_00_REG, raw_bytes, sizeof(raw_bytes))) {
        return false;
    }
    if ((raw_bytes[0] == 0U) && (raw_bytes[1] == 0U) &&
        (raw_bytes[2] == 0U) && (raw_bytes[3] == 0U) &&
        (raw_bytes[4] == 0U) && (raw_bytes[5] == 0U)) {
        return false;
    }

    IMU_UpdateMagneticField(raw_bytes);
    g_imu.mag_online = true;
    return true;
}

static void IMU_HandleMagStateMachine(void)
{
    if (!g_imu.mag_online) {
        return;
    }

    if (g_mag_measure_pending) {
        g_mag_wait_ticks++;
        if (g_mag_wait_ticks >= MAG_READ_DELAY_TICKS) {
            (void)IMU_ReadMagSample();
            g_mag_measure_pending = false;
            g_mag_wait_ticks = 0U;
        }
        return;
    }

    g_mag_tick_divider++;
    if (g_mag_tick_divider >= MAG_TRIGGER_PERIOD_TICKS) {
        g_mag_tick_divider = 0U;
        if (IMU_AuxWriteRegister(IST8310_REG_CTRL1, 0x01U)) {
            g_mag_measure_pending = true;
        } else {
            g_imu.mag_online = false;
        }
    }
}

static void IMU_UpdateAngles(void)
{
    float roll_acc;
    float pitch_acc;
    float roll_pred;
    float pitch_pred;
    float yaw_pred;

    g_accel_lpf[0] += IMU_ACCEL_LPF_ALPHA * (g_imu.accel_g[0] - g_accel_lpf[0]);
    g_accel_lpf[1] += IMU_ACCEL_LPF_ALPHA * (g_imu.accel_g[1] - g_accel_lpf[1]);
    g_accel_lpf[2] += IMU_ACCEL_LPF_ALPHA * (g_imu.accel_g[2] - g_accel_lpf[2]);

    roll_acc = atan2f(g_accel_lpf[1], g_accel_lpf[2]) * RAD_TO_DEG;
    pitch_acc = atan2f(-g_accel_lpf[0],
                       sqrtf((g_accel_lpf[1] * g_accel_lpf[1]) +
                             (g_accel_lpf[2] * g_accel_lpf[2]))) * RAD_TO_DEG;

    if (!g_angle_seeded) {
        g_imu.angle_deg[0] = roll_acc;
        g_imu.angle_deg[1] = pitch_acc;
        g_imu.angle_deg[2] = 0.0f;
        g_imu.heading_deg = 0.0f;
        g_angle_seeded = true;
        return;
    }

    roll_pred = g_imu.angle_deg[0] + (g_imu.gyro_dps[0] * IMU_SAMPLE_DT_SEC);
    pitch_pred = g_imu.angle_deg[1] + (g_imu.gyro_dps[1] * IMU_SAMPLE_DT_SEC);
    yaw_pred = g_imu.angle_deg[2] + (g_imu.gyro_dps[2] * g_yaw_scale * IMU_SAMPLE_DT_SEC);

    g_imu.angle_deg[0] = IMU_BlendAngle(roll_pred, roll_acc, IMU_RP_CORRECTION_GAIN);
    g_imu.angle_deg[1] = IMU_BlendAngle(pitch_pred, pitch_acc, IMU_RP_CORRECTION_GAIN);
    g_imu.angle_deg[2] = IMU_WrapAngle(yaw_pred);

    g_imu.heading_deg = g_imu.angle_deg[2];
}

static bool IMU_ReadAndUpdate(void)
{
    if (!IMU_ReadRawBurst(g_imu.accel_raw, g_imu.gyro_raw, &g_imu.temp_c)) {
        return false;
    }

    g_imu.accel_g[0] = (float)g_imu.accel_raw[0] / MPU_ACCEL_SENS_4G;
    g_imu.accel_g[1] = (float)g_imu.accel_raw[1] / MPU_ACCEL_SENS_4G;
    g_imu.accel_g[2] = (float)g_imu.accel_raw[2] / MPU_ACCEL_SENS_4G;

    g_imu.gyro_dps[0] = ((float)g_imu.gyro_raw[0] - g_gyro_bias[0]) / g_gyro_sens_lsb_per_dps;
    g_imu.gyro_dps[1] = ((float)g_imu.gyro_raw[1] - g_gyro_bias[1]) / g_gyro_sens_lsb_per_dps;
    g_imu.gyro_dps[2] = ((float)g_imu.gyro_raw[2] - g_gyro_bias[2]) / g_gyro_sens_lsb_per_dps;

    IMU_UpdateAngles();
    return true;
}

const IMU_Data_t *IMU_GetData(void)
{
    return &g_imu;
}

bool IMU_Init(void)
{
    uint8_t chip_id = 0;
    uint8_t gyro_config = 0;

    memset(&g_imu, 0, sizeof(g_imu));
    memset(g_gyro_bias, 0, sizeof(g_gyro_bias));
    memset(g_accel_lpf, 0, sizeof(g_accel_lpf));
    memset(g_mag_lpf, 0, sizeof(g_mag_lpf));
    g_gyro_sens_lsb_per_dps = 65.5f;
    g_yaw_scale = IMU_DEFAULT_YAW_SCALE;
    g_display_divider = 0;
    g_mag_tick_divider = 0U;
    g_mag_wait_ticks = 0U;
    g_angle_seeded = false;
    g_mag_measure_pending = false;
    g_mag_seeded = false;
    g_imu.mag_online = false;
    g_imu.mag_chip_id = 0U;

    HAL_Delay(50);
    IMU_SPI5_Init();
    IMU_CS_Release();
    HAL_Delay(10);

    if (!IMU_SPI_ReadRegisters(MPU_WHO_AM_I_REG, &chip_id, 1U)) {
        return false;
    }
    g_imu.chip_id = chip_id;
    g_imu.online = IMU_IsKnownChip(chip_id);
    if (!g_imu.online) {
        return false;
    }

    if (!IMU_SPI_WriteRegister(MPU_PWR_MGMT_1_REG, 0x80U)) {
        return false;
    }
    HAL_Delay(100);
    if (!IMU_SPI_WriteRegister(MPU_SIGNAL_PATH_RESET_REG, 0x07U)) {
        return false;
    }
    HAL_Delay(10);
    if (!IMU_SPI_WriteRegister(MPU_PWR_MGMT_1_REG, 0x01U)) {
        return false;
    }
    if (!IMU_SPI_WriteRegister(MPU_PWR_MGMT_2_REG, 0x00U)) {
        return false;
    }
    if (!IMU_SPI_WriteRegister(MPU_USER_CTRL_REG, 0x10U)) {
        return false;
    }
    if (!IMU_SPI_WriteRegister(MPU_SMPLRT_DIV_REG, 0x00U)) {
        return false;
    }
    if (!IMU_SPI_WriteRegister(MPU_CONFIG_REG, 0x03U)) {
        return false;
    }
    if (!IMU_SPI_WriteRegister(MPU_GYRO_CONFIG_REG, 0x08U)) {
        return false;
    }
    if (!IMU_SPI_ReadRegisters(MPU_GYRO_CONFIG_REG, &gyro_config, 1U)) {
        return false;
    }
    g_gyro_sens_lsb_per_dps = IMU_GetGyroSensitivityFromConfig(gyro_config);
    if (!IMU_SPI_WriteRegister(MPU_ACCEL_CONFIG_REG, 0x08U)) {
        return false;
    }
    if (!IMU_SPI_WriteRegister(MPU_ACCEL_CONFIG2_REG, 0x03U)) {
        return false;
    }
    if (!IMU_SPI_WriteRegister(MPU_INT_PIN_CFG_REG, 0x10U)) {
        return false;
    }
    if (!IMU_SPI_WriteRegister(MPU_INT_ENABLE_REG, 0x01U)) {
        return false;
    }

    if (!IMU_CalibrateGyro()) {
        g_imu.online = false;
        return false;
    }

    return IMU_ReadAndUpdate();
}

void IMU_OLED_ShowAngles(void)
{
    if (!g_imu.online) {
        OLED_ShowString(1, 1, "MPU OFF");
        OLED_ShowString(2, 1, "CHK SPI");
        OLED_ShowString(3, 1, "ID:");
        OLED_ShowHexNum(3, 4, g_imu.chip_id, 2);
        return;
    }

    OLED_ShowString(1, 1, "R:");
    OLED_ShowSignedNum(1, 3, (int32_t)g_imu.angle_deg[0], 3);
    OLED_ShowString(2, 1, "P:");
    OLED_ShowSignedNum(2, 3, (int32_t)g_imu.angle_deg[1], 3);
    OLED_ShowString(3, 1, "Y:");
    OLED_ShowSignedNum(3, 3, (int32_t)g_imu.angle_deg[2], 3);
    OLED_ShowString(4, 1, "T:");
    OLED_ShowSignedNum(4, 3, (int32_t)g_imu.temp_c, 2);
}

void IMU_TimerCallback(void)
{
    if (!g_imu.online) {
        g_display_divider++;
        if (g_display_divider >= IMU_DISPLAY_PERIOD_TICKS) 
        {
            g_display_divider = 0;
            // IMU_OLED_ShowAngles();
        }
        return;
    }

    if (!IMU_ReadAndUpdate()) 
    {
        g_imu.online = false;
        // IMU_OLED_ShowAngles();
        return;
    }

    g_display_divider++;
    if (g_display_divider >= IMU_DISPLAY_PERIOD_TICKS) 
    {
        g_display_divider = 0;
        // IMU_OLED_ShowAngles();
    }
}
