/*
 * icm42688.h
 *
 *  Created on: May 8, 2026
 *      Author: Sooraj R
 */



#include "main.h"


#ifndef ICM_42688_ICM42688_H_
#define ICM_42688_ICM42688_H_


#define WHOAMI 0x75
#define DEVICE_CONFIG 0x11
#define INT_CONFIG 0x14
#define PWR_MGMT0 0x4E

#define ACCEL_DATAX1 0x1F
#define GYRO_CONFIG0 0x4F
#define ACCEL_CONFIG0 0x50

#define DATA_START 0x1D

#define SELF_TEST_CONFIG 0x70

typedef struct{
	SPI_HandleTypeDef *spi;
	GPIO_TypeDef *cs_port;
	uint16_t cs_pin;
	GPIO_TypeDef *int_port;
	uint16_t int_pin;
}ICM42688_t;

typedef struct{
	int16_t accl[3];
	int16_t gyro[3];
}ICM42688Data_t;

typedef struct{
    float accl_g[3];
    float gyro_dps[3];
}ICM42688FloatData_t;
typedef struct{
    int16_t accel_response[3];
    int16_t gyro_response[3];
    uint8_t pass;
}ICM42688SelfTest_t;

typedef struct{
    float roll;
    float pitch;
}ICMAngle_t;

void icm_complementary_filter(ICM42688FloatData_t *data,
                              ICMAngle_t *angle,
                              float dt);
uint8_t icm_self_test(ICM42688_t *imu, ICM42688SelfTest_t *result);

void icm_write_reg(ICM42688_t *imu, uint8_t reg, uint8_t data);
uint8_t icm_read_reg(ICM42688_t *imu, uint8_t reg);
uint8_t icm_read_data(ICM42688_t *imu, ICM42688Data_t *data);
uint8_t icm_init(ICM42688_t *imu);
void icm_convert_data(ICM42688Data_t *raw, ICM42688FloatData_t *conv);


#endif /* ICM_42688_ICM42688_H_ */
