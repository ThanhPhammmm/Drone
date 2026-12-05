#ifndef INC_ACTUATOR_ACTUATOR_H_
#define INC_ACTUATOR_ACTUATOR_H_

#include <stdint.h>

#define MOTOR_COUNT   4

typedef struct{
	uint8_t rollPitchSaturated;		/* 1: Roll/Pitch is scaled down because of motor output limit */
	uint8_t yawSaturated;			/* 1: Yaw is cut to leave Roll/Pitch their authority */
	uint8_t throttleSaturatedHigh;	/* 1: Throttle is over max (MOTOR_MAX) */
	uint8_t throttleSaturatedLow;	/* 1: Throttle is below min (MOTOR_IDLE) */
} MotorSaturation_t;

void MotorOutput_Init(void);
void MotorOutput_Update(float roll, float pitch, float yaw, float throttle, MotorSaturation_t *sat);
void MotorOutput_Stop(void);				/* all motors to 1000 µs now; safe in fault handlers */
uint32_t MotorOutput_UpdateAgeUs(void);		/* µs since MotorOutput_Update last ran */
void ESC_Calibrate(void);
void MotorOutput_GetPulsesUs(float us[MOTOR_COUNT]);

#endif /* INC_ACTUATOR_ACTUATOR_H_ */
