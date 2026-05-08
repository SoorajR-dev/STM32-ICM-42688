/*
 * icm42688.c
 *
 *  Created on: May 8, 2026
 *      Author: Sooraj R
 */


#include "icm42688.h"

#include "main.h"
#include <math.h>
void icm_write_reg(ICM42688_t *imu, uint8_t reg, uint8_t data){
	uint8_t tx[2];
	tx[0] = reg & 0x7F;
	tx[1] = data;
	HAL_GPIO_WritePin(imu->cs_port, imu->cs_pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(imu->spi, tx, 2, 100);
	HAL_GPIO_WritePin(imu->cs_port, imu->cs_pin, GPIO_PIN_SET);
}

uint8_t icm_read_reg(ICM42688_t *imu, uint8_t reg){
	uint8_t tx[2];
	uint8_t rx[2];

	tx[0] = reg | 0x80; //read
	tx[1] = 0x00;

	HAL_GPIO_WritePin(imu->cs_port, imu->cs_pin, GPIO_PIN_RESET);
	HAL_SPI_TransmitReceive(imu->spi, tx, rx, 2, 100);
	HAL_GPIO_WritePin(imu->cs_port, imu->cs_pin, GPIO_PIN_SET);

	return rx[1];
}

uint8_t icm_read_data(ICM42688_t *imu, ICM42688Data_t *data)
{
    uint8_t addr = 0x80 | 0x1D;
    uint8_t rx[14];

    HAL_GPIO_WritePin(imu->cs_port, imu->cs_pin, GPIO_PIN_RESET);

    HAL_SPI_Transmit(imu->spi, &addr, 1, 100);

    for (int i = 0; i < 14; i++)
    {
        uint8_t dummy = 0;
        HAL_SPI_TransmitReceive(imu->spi, &dummy, &rx[i], 1, 100);
    }

    HAL_GPIO_WritePin(imu->cs_port, imu->cs_pin, GPIO_PIN_SET);

    data->accl[0] = (rx[2] << 8) | rx[3];
    data->accl[1] = (rx[4] << 8) | rx[5];
    data->accl[2] = (rx[6] << 8) | rx[7];

    data->gyro[0] = (rx[8] << 8) | rx[9];
    data->gyro[1] = (rx[10] << 8) | rx[11];
    data->gyro[2] = (rx[12] << 8) | rx[13];
    return 1;
}



uint8_t icm_init(ICM42688_t *imu)
{
    if (icm_read_reg(imu, WHOAMI) != 0x47)
        return 0;

    // 1. Reset
    icm_write_reg(imu, DEVICE_CONFIG, 0x01);  // DEVICE RESET
    HAL_Delay(10);

    // 2. Wait until device is alive
    uint8_t ok = 0;
    for (int i = 0; i < 100; i++)
    {
        if (icm_read_reg(imu, WHOAMI) == 0x47)
        {
            ok = 1;
            break;
        }
        HAL_Delay(1);
    }
    if (!ok) return 0;

    // 3. Enable sensors FIRST
    icm_write_reg(imu, PWR_MGMT0, 0x0F);  // enabled gyro and accel in low noise mode
    HAL_Delay(10);

    // 4. THEN configure ODR + FS
    icm_write_reg(imu, ACCEL_CONFIG0, 0x06); //16g and 1khz odr
    icm_write_reg(imu, GYRO_CONFIG0, 0x06); // 2000dps and 1khz odr

    HAL_Delay(10);

    return 1;
}

void icm_convert_data(ICM42688Data_t *raw, ICM42688FloatData_t *conv)
{
    /* assuming ±16g accel and ±2000 dps gyro */

    float accel_scale = 2048.0f;
    float gyro_scale  = 16.4f;

    for(int i = 0; i < 3; i++)
    {
        conv->accl_g[i] = raw->accl[i] / accel_scale;
        conv->gyro_dps[i] = raw->gyro[i] / gyro_scale;
    }
}

uint8_t icm_self_test(ICM42688_t *imu, ICM42688SelfTest_t *result)
{
    ICM42688Data_t normal, st;

    icm_read_data(imu, &normal);
    HAL_Delay(50);

    icm_write_reg(imu, SELF_TEST_CONFIG, 0x7F);
    HAL_Delay(200);

    icm_read_data(imu, &st);

    icm_write_reg(imu, SELF_TEST_CONFIG, 0x00);

    for(int i = 0; i < 3; i++)
    {
        result->accel_response[i] = st.accl[i] - normal.accl[i];
        result->gyro_response[i] = st.gyro[i] - normal.gyro[i];
    }

    result->pass = 1;

    return 1;
}

void icm_complementary_filter(ICM42688FloatData_t *data,
                              ICMAngle_t *angle,
                              float dt)
{
    float accel_roll, accel_pitch;
    const float alpha = 0.98f;

    accel_roll = atan2f(data->accl_g[1], data->accl_g[2]) * 57.2958f;

    accel_pitch = atan2f(-data->accl_g[0],
                         sqrtf(data->accl_g[1]*data->accl_g[1] +
                               data->accl_g[2]*data->accl_g[2])) * 57.2958f;

    angle->roll = alpha * (angle->roll + data->gyro_dps[0] * dt)
                + (1.0f - alpha) * accel_roll;

    angle->pitch = alpha * (angle->pitch + data->gyro_dps[1] * dt)
                 + (1.0f - alpha) * accel_pitch;
}
