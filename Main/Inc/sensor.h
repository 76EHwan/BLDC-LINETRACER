#ifndef INC_SENSOR_H_
#define INC_SENSOR_H_

#include "main.h"
#include "adc.h"
#include "tim.h"
#include "arm_math.h"

#define NUM_SENSORS 18
#define LEFT_MARK_SENSOR_INDEX 16
#define RIGHT_MARK_SENSOR_INDEX 17

#define POS_WINDOW_HALF   	3
#define POS_WINDOW_SIZE     (POS_WINDOW_HALF * 2)

#define LINE_N_SENSORS      16
#define SCAN_GROUP_LEN 		10
#define SCAN_SLOT_MARK_L    8
#define SCAN_SLOT_MARK_R    9
#define SCAN_CYCLE_LEN      20
#define SCAN_CYCLE_LEN_HALF	(SCAN_CYCLE_LEN / 2)

#define CROSS_LOG_BUFFER_SIZE	8192
#define CROSS_LOG_MAX 			256

typedef enum {
	CROSS_NONE = 0,
	CROSS_LEFT,
	CROSS_RIGHT,
	CROSS_CROSS,
	CROSS_STOP,
} CrossEvent_t;

typedef struct {
	volatile uint8_t idx;
	uint16_t raw[NUM_SENSORS];
	uint16_t whitemax[NUM_SENSORS];
	uint16_t blackmax[NUM_SENSORS];
	uint16_t normalized_coef_bias[NUM_SENSORS];
	uint16_t normalized[NUM_SENSORS];
	float32_t target_pos;
	uint32_t state;
	uint16_t threshold;
	uint8_t line_lost_sum_min;

	uint8_t mark_left;
	uint8_t mark_right;

	// Spatio-temporal separable convolution: spatial [-1, 2, -1] x causal temporal [1, 2, 7] / 10.
	// conv[i]: low-lag temporally smoothed Laplacian of normalized[] (mark sensors 16/17 are outer neighbours of IR_0/IR_15).
	// conv_gain > 0: blended into peak metric and centroid weights, refreshed every full scan (idx == 0).
	// conv_gain = 0: legacy raw normalized[] weights only.
	int16_t conv[LINE_N_SENSORS];
	float32_t conv_gain;

	// 1 = 연속값(soft) 판정: 실시간 흰/검 기준에 대한 점등 비율로 교차로·마커·로스트 판정
	// 0 = 기존 방식: normalized > threshold 0/1로 같은 로직을 돌림 (실차 비교용)
	uint16_t soft_mode;
} SensorData_TypeDef;

typedef struct {
	uint8_t scan_group;
	uint8_t is_calibration;
	uint8_t is_lost_position;
	uint8_t is_position;
	uint8_t is_cross;
	volatile SensorData_TypeDef *data;
} Sensor_TypeDef;

typedef struct {
	CrossEvent_t type;
	float dist_from_prev_m;
	float yaw_angle;
} CrossMarkerLog_t;

extern volatile SensorData_TypeDef sensorData;
extern volatile Sensor_TypeDef IR_Sensor;
extern uint16_t adc3_buffer[1];
extern volatile uint32_t count_sensor_irq;
extern const float line_sensor_pos[LINE_N_SENSORS];

// sensor.c에서 관리되는 마커 기록용 로그 배열과 카운터
extern CrossMarkerLog_t g_cross_log[CROSS_LOG_MAX];
extern uint16_t g_cross_log_count;

extern uint16_t g_last_stop_state;
extern uint8_t g_last_stop_count;

extern volatile uint16_t buzzer_timer_count;
extern float_t g_buzzer_duration;

void Sensor_Start();
void Sensor_Stop();

void Sensor_Printf(uint8_t idx, volatile uint16_t *sensor_data);

float Sensor_Get_Position(void);
float Sensor_Get_Last_Position(void);
void Sensor_Reset_Position(void);

void Cross_Detect_Reset(void);
CrossEvent_t Cross_Detect_Update(void);
uint8_t Cross_Is_Reading(void);
void Cross_Log_Push(CrossEvent_t type);
void Sensor_Log_Virtual_Marker(CrossEvent_t type, float yaw_deg);

void Sensor_Calibration();
void Sensor_Raw_Printf();
void Sensor_Normalize_Printf();
void Sensor_State_Printf();
void Sensor_Soft_Printf(void);
void Sensor_Soft_Refresh(void);
void Sensor_Conv_Printf();
void Sensor_Position_Printf();
void Sensor_SysID_Log(void);

void TIM7_IRQ_Handler(void);
void ADC3_IRQ_Half_Handler(void);
void ADC3_IRQ_Cplt_Handler(void);

void  Sensor_Line_LUT_Init(void);
float Sensor_Line_Estimate_Pass1(void);
float Sensor_Line_Estimate_Pass2(void);

void IMU_Test(void);
void IMU_Calibrate_Menu(void);

#endif /* INC_SENSOR_H_ */
