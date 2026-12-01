#include "qmc5883.h"
#include "semphr.h"
#include "debug.h"

/*
 * X: max positive decimal when pointing to North side
 * Y: max positive decimal when pointing to South side
 * Z: when flatting, it is always approximately 30 to 40
 */

#define MAG_I2C					hi2c2
#define QMC5883_I2C_TIMEOUT_MS	10

QMC5883_Handle_t qmc5883;

static SemaphoreHandle_t qmc5883DmaSem = NULL;

void QMC5883_DMA_Callback(I2C_HandleTypeDef *hi2c){
	if(qmc5883DmaSem == NULL) return;

	BaseType_t hpw = pdFALSE;
	xSemaphoreGiveFromISR(qmc5883DmaSem, &hpw);
	portYIELD_FROM_ISR(hpw);
}

static void QMC5883_ClearDMACompletion(void){
	while(xSemaphoreTake(qmc5883DmaSem, 0) == pdTRUE){}
}

static QMC5883_Status_t QMC5883_WaitDMA(HAL_StatusTypeDef started){
	if(started == HAL_OK &&
		xSemaphoreTake(qmc5883DmaSem, pdMS_TO_TICKS(QMC5883_I2C_TIMEOUT_MS)) == pdTRUE &&
		HAL_I2C_GetError(&MAG_I2C) == HAL_I2C_ERROR_NONE){
		return QMC5883_OK;
	}
	HAL_I2C_DeInit(&MAG_I2C);
	HAL_I2C_Init(&MAG_I2C);
	return QMC5883_ERROR;
}

static QMC5883_Status_t QMC5883_WriteReg(uint8_t reg, uint8_t val){
	QMC5883_ClearDMACompletion();
	return QMC5883_WaitDMA(HAL_I2C_Mem_Write_IT(&MAG_I2C, QMC5883_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
												&val, 1));
}

static QMC5883_Status_t QMC5883_ReadRegs(uint8_t reg, uint8_t *buf, uint16_t len){
	if(len == 1U){
		uint8_t two[2];
		if(QMC5883_ReadRegs(reg, two, 2) != QMC5883_OK) return QMC5883_ERROR;
		buf[0] = two[0];
		return QMC5883_OK;
	}
	QMC5883_ClearDMACompletion();
	return QMC5883_WaitDMA(HAL_I2C_Mem_Read_DMA(&MAG_I2C, QMC5883_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
												buf, len));
}

QMC5883_Status_t QMC5883_Init(void){
	if(qmc5883DmaSem == NULL) qmc5883DmaSem = xSemaphoreCreateBinary();
	if(qmc5883DmaSem == NULL) return QMC5883_ERROR;

	uint8_t chipId = 0;
	if(QMC5883_ReadRegs(QMC5883_REG_CHIP_ID, &chipId, 1) != QMC5883_OK) return QMC5883_ERROR;
	if(chipId != QMC5883_CHIP_ID_VALUE) return QMC5883_INVALID_CHIP;

	if(QMC5883_WriteReg(QMC5883_REG_CTRL2, QMC5883_CTRL2_SOFT_RST) != QMC5883_OK) return QMC5883_ERROR;
	vTaskDelay(pdMS_TO_TICKS(10));

	// Define the sign for X Y and Z axis
	if(QMC5883_WriteReg(QMC5883_REG_SIGN, 0x06) != QMC5883_OK) return QMC5883_ERROR;

	uint8_t ctrl2 = QMC5883_RNG_30G | QMC5883_SETRESET_ON;
	if(QMC5883_WriteReg(QMC5883_REG_CTRL2, ctrl2) != QMC5883_OK) return QMC5883_ERROR;

	uint8_t ctrl1 = QMC5883_OSR2_2 | QMC5883_OSR1_4 | QMC5883_ODR_100HZ | QMC5883_MODE_NORMAL;
	if(QMC5883_WriteReg(QMC5883_REG_CTRL1, ctrl1) != QMC5883_OK) return QMC5883_ERROR;

	qmc5883.calib.offset[0] = 0.0f;
	qmc5883.calib.offset[1] = 0.0f;
	qmc5883.calib.offset[2] = 0.0f;
	qmc5883.calib.calibrated = 0;

	return QMC5883_OK;
}

/* -v as int16: -(-32768) does not fit, it becomes 32767 */
static int16_t QMC5883_Neg16(int32_t v){
	v = -v;
	return (int16_t)(v > 32767 ? 32767 : v);
}

QMC5883_Status_t QMC5883_Read(void){
	uint8_t buf[6];
	if(QMC5883_ReadRegs(QMC5883_REG_DATA_X_LSB, buf, 6) != QMC5883_OK) return QMC5883_ERROR;

	/* chip axes (datasheet drawing, marking up): X to the pin-1 side, Y down the marking, Z out of the top */
	int32_t cx = (int16_t)((buf[1] << 8) | buf[0]);
	int32_t cy = (int16_t)((buf[3] << 8) | buf[2]);
	int32_t cz = (int16_t)((buf[5] << 8) | buf[4]);

	/* -> body axes FRD (x nose, y right, z down). Mounted marking up, chip X to the drone's left.
	 * On this drone the chip's Y and Z read reversed from the drawing (probably the 0x29 = 0x06
	 * sign setting), measured in flight: with z = -Z the dip read -52 deg (it must be positive in
	 * Vietnam), and with x = -Y the heading turned the opposite way to the gyro. So chip X = left,
	 * Y = nose, Z = down: x = +Y, y = -X, z = +Z. Flipping one axis alone, or swapping two alone,
	 * makes a mirror image: the heading then turns the wrong way.
	 * Raw, offsets and calibration are all in body axes from here on. */
	qmc5883.raw.x = (int16_t)cy;
	qmc5883.raw.y = QMC5883_Neg16(cx);
	qmc5883.raw.z = (int16_t)cz;

	qmc5883.field.x = ((float)qmc5883.raw.x - qmc5883.calib.offset[0]) / QMC5883_LSB_PER_GAUSS_30G;
	qmc5883.field.y = ((float)qmc5883.raw.y - qmc5883.calib.offset[1]) / QMC5883_LSB_PER_GAUSS_30G;
	qmc5883.field.z = ((float)qmc5883.raw.z - qmc5883.calib.offset[2]) / QMC5883_LSB_PER_GAUSS_30G;

	return QMC5883_OK;
}

void QMC5883_CalibReset(void){
	for(uint8_t k = 0; k < 3; k++){
		qmc5883.calib.minV[k]	= 1e6f;
		qmc5883.calib.maxV[k]	= -1e6f;
		qmc5883.calib.offset[k]	= 0.0f;
	}
	qmc5883.calib.calibrated = 0;
}

void QMC5883_CalibAccumulate(void){
	float s[3] = { (float)qmc5883.raw.x, (float)qmc5883.raw.y, (float)qmc5883.raw.z };
	for(uint8_t k = 0; k < 3; k++){
		if(s[k] < qmc5883.calib.minV[k]) qmc5883.calib.minV[k] = s[k];
		if(s[k] > qmc5883.calib.maxV[k]) qmc5883.calib.maxV[k] = s[k];
	}
}

QMC5883_Status_t QMC5883_CalibFinish(void){
	for(uint8_t k = 0; k < 3; k++){
		if((qmc5883.calib.maxV[k] - qmc5883.calib.minV[k]) < QMC5883_CALIB_MIN_SPAN){
			return QMC5883_ERROR;		/* not turned enough: offsets left untouched */
		}
	}
	for(uint8_t k = 0; k < 3; k++){
		qmc5883.calib.offset[k] = (qmc5883.calib.minV[k] + qmc5883.calib.maxV[k]) * 0.5f;
	}
	qmc5883.calib.calibrated = 1;
	return QMC5883_OK;
}

uint8_t QMC5883_DataReady(void){
	uint8_t status = 0;
	if(QMC5883_ReadRegs(QMC5883_REG_STATUS, &status, 1) != QMC5883_OK) return 0;
	return (status & QMC5883_STATUS_DRDY) ? 1 : 0;
}

void QMC5883_SetOffsets(float x, float y, float z){
	qmc5883.calib.offset[0]		= x;
	qmc5883.calib.offset[1]		= y;
	qmc5883.calib.offset[2]		= z;
	qmc5883.calib.calibrated	= 1;
}