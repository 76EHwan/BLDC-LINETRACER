/*
 * sd_ui.c
 *
 *  Created on: 2026. 7. 24.
 *      Author: kth59
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "button.h"
#include "SDcard.h"
#include "fatfs.h"

#include "drive.h"
#include "foc.h"
#include "sd_ui.h"
#include "sensor.h"
#include "user_init.h"
#include "lsm6ds.h"

// =========================================================
// [SD카드 저장 및 불러오기]
// =========================================================
// @formatter:off
static const SDCard_ConfigEntry sensor_calib_table[] = {
        { "whitemax_00",    (void*)&sensorData.whitemax[0],                 SDCFG_UINT16 },
        { "whitemax_01",    (void*)&sensorData.whitemax[1],                 SDCFG_UINT16 },
        { "whitemax_02",    (void*)&sensorData.whitemax[2],                 SDCFG_UINT16 },
        { "whitemax_03",    (void*)&sensorData.whitemax[3],                 SDCFG_UINT16 },
        { "whitemax_04",    (void*)&sensorData.whitemax[4],                 SDCFG_UINT16 },
        { "whitemax_05",    (void*)&sensorData.whitemax[5],                 SDCFG_UINT16 },
        { "whitemax_06",    (void*)&sensorData.whitemax[6],                 SDCFG_UINT16 },
        { "whitemax_07",    (void*)&sensorData.whitemax[7],                 SDCFG_UINT16 },
        { "whitemax_08",    (void*)&sensorData.whitemax[8],                 SDCFG_UINT16 },
        { "whitemax_09",    (void*)&sensorData.whitemax[9],                 SDCFG_UINT16 },
        { "whitemax_10",    (void*)&sensorData.whitemax[10],                SDCFG_UINT16 },
        { "whitemax_11",    (void*)&sensorData.whitemax[11],                SDCFG_UINT16 },
        { "whitemax_12",    (void*)&sensorData.whitemax[12],                SDCFG_UINT16 },
        { "whitemax_13",    (void*)&sensorData.whitemax[13],                SDCFG_UINT16 },
        { "whitemax_14",    (void*)&sensorData.whitemax[14],                SDCFG_UINT16 },
        { "whitemax_15",    (void*)&sensorData.whitemax[15],                SDCFG_UINT16 },
        { "whitemax_16",    (void*)&sensorData.whitemax[16],                SDCFG_UINT16 },
        { "whitemax_17",    (void*)&sensorData.whitemax[17],                SDCFG_UINT16 },
        { "blackmax_00",    (void*)&sensorData.blackmax[0],                 SDCFG_UINT16 },
        { "blackmax_01",    (void*)&sensorData.blackmax[1],                 SDCFG_UINT16 },
        { "blackmax_02",    (void*)&sensorData.blackmax[2],                 SDCFG_UINT16 },
        { "blackmax_03",    (void*)&sensorData.blackmax[3],                 SDCFG_UINT16 },
        { "blackmax_04",    (void*)&sensorData.blackmax[4],                 SDCFG_UINT16 },
        { "blackmax_05",    (void*)&sensorData.blackmax[5],                 SDCFG_UINT16 },
        { "blackmax_06",    (void*)&sensorData.blackmax[6],                 SDCFG_UINT16 },
        { "blackmax_07",    (void*)&sensorData.blackmax[7],                 SDCFG_UINT16 },
        { "blackmax_08",    (void*)&sensorData.blackmax[8],                 SDCFG_UINT16 },
        { "blackmax_09",    (void*)&sensorData.blackmax[9],                 SDCFG_UINT16 },
        { "blackmax_10",    (void*)&sensorData.blackmax[10],                SDCFG_UINT16 },
        { "blackmax_11",    (void*)&sensorData.blackmax[11],                SDCFG_UINT16 },
        { "blackmax_12",    (void*)&sensorData.blackmax[12],                SDCFG_UINT16 },
        { "blackmax_13",    (void*)&sensorData.blackmax[13],                SDCFG_UINT16 },
        { "blackmax_14",    (void*)&sensorData.blackmax[14],                SDCFG_UINT16 },
        { "blackmax_15",    (void*)&sensorData.blackmax[15],                SDCFG_UINT16 },
        { "blackmax_16",    (void*)&sensorData.blackmax[16],                SDCFG_UINT16 },
        { "blackmax_17",    (void*)&sensorData.blackmax[17],                SDCFG_UINT16 },
        { "coef_bias_00",   (void*)&sensorData.normalized_coef_bias[0],     SDCFG_UINT16 },
        { "coef_bias_01",   (void*)&sensorData.normalized_coef_bias[1],     SDCFG_UINT16 },
        { "coef_bias_02",   (void*)&sensorData.normalized_coef_bias[2],     SDCFG_UINT16 },
        { "coef_bias_03",   (void*)&sensorData.normalized_coef_bias[3],     SDCFG_UINT16 },
        { "coef_bias_04",   (void*)&sensorData.normalized_coef_bias[4],     SDCFG_UINT16 },
        { "coef_bias_05",   (void*)&sensorData.normalized_coef_bias[5],     SDCFG_UINT16 },
        { "coef_bias_06",   (void*)&sensorData.normalized_coef_bias[6],     SDCFG_UINT16 },
        { "coef_bias_07",   (void*)&sensorData.normalized_coef_bias[7],     SDCFG_UINT16 },
        { "coef_bias_08",   (void*)&sensorData.normalized_coef_bias[8],     SDCFG_UINT16 },
        { "coef_bias_09",   (void*)&sensorData.normalized_coef_bias[9],     SDCFG_UINT16 },
        { "coef_bias_10",   (void*)&sensorData.normalized_coef_bias[10],    SDCFG_UINT16 },
        { "coef_bias_11",   (void*)&sensorData.normalized_coef_bias[11],    SDCFG_UINT16 },
        { "coef_bias_12",   (void*)&sensorData.normalized_coef_bias[12],    SDCFG_UINT16 },
        { "coef_bias_13",   (void*)&sensorData.normalized_coef_bias[13],    SDCFG_UINT16 },
        { "coef_bias_14",   (void*)&sensorData.normalized_coef_bias[14],    SDCFG_UINT16 },
        { "coef_bias_15",   (void*)&sensorData.normalized_coef_bias[15],    SDCFG_UINT16 },
        { "coef_bias_16",   (void*)&sensorData.normalized_coef_bias[16],    SDCFG_UINT16 },
        { "coef_bias_17",   (void*)&sensorData.normalized_coef_bias[17],    SDCFG_UINT16 },
        { "soft_mode",      (void*)&sensorData.soft_mode,                   SDCFG_UINT16 },
};
// @formatter:on

#define SENSOR_CALIB_COUNT	(sizeof(sensor_calib_table) / sizeof(sensor_calib_table[0]))

FRESULT Sensor_Save_Calibration(void) {
	return SDCard_SaveConfig(CALIBRATION_PATH, sensor_calib_table,
	SENSOR_CALIB_COUNT);
}

FRESULT Sensor_Load_Calibration(void) {
	FRESULT res = SDCard_LoadConfig(CALIBRATION_PATH, sensor_calib_table,
	SENSOR_CALIB_COUNT);
	if (res == FR_OK)
		IR_Sensor.is_calibration = 1;
	return res;
}

// =========================================================
// FOC 파라미터 SD 카드 저장/로드
// =========================================================

#define FOC_PARAM_COUNT	(sizeof(foc_param_table) / sizeof(foc_param_table[0]))

// @formatter:off
static const SDCard_ConfigEntry foc_param_table[] = {
		{ "L_offset_a",		&foc_L.offset_a, 		SDCFG_FLOAT },
		{ "L_offset_c", 	&foc_L.offset_c, 		SDCFG_FLOAT },
		{ "L_theta_offset", &foc_L.theta_offset, 	SDCFG_FLOAT },
		{ "L_id_Kp", 		&foc_L.pid_id.Kp, 		SDCFG_FLOAT },
		{ "L_id_Ki", 		&foc_L.pid_id.Ki, 		SDCFG_FLOAT },
		{ "L_iq_Kp", 		&foc_L.pid_iq.Kp, 		SDCFG_FLOAT },
		{ "L_iq_Ki", 		&foc_L.pid_iq.Ki, 		SDCFG_FLOAT },
		{ "L_spd_Kp",		&foc_L.spd_Kp, 			SDCFG_FLOAT },
		{ "L_spd_Ki",		&foc_L.spd_Ki, 			SDCFG_FLOAT },
		{ "L_spd_Kd", 		&foc_L.spd_Kd, 			SDCFG_FLOAT },
		{ "L_iq_limit", 	&foc_L.iq_limit, 		SDCFG_FLOAT },
		{ "L_enc_dir", 		&foc_L.enc_dir, 		SDCFG_INT8 },

		{ "R_offset_a",		&foc_R.offset_a, 		SDCFG_FLOAT },
		{ "R_offset_c", 	&foc_R.offset_c, 		SDCFG_FLOAT },
		{ "R_theta_offset", &foc_R.theta_offset, 	SDCFG_FLOAT },
		{ "R_id_Kp", 		&foc_R.pid_id.Kp, 		SDCFG_FLOAT },
		{ "R_id_Ki", 		&foc_R.pid_id.Ki, 		SDCFG_FLOAT },
		{ "R_iq_Kp", 		&foc_R.pid_iq.Kp, 		SDCFG_FLOAT },
		{ "R_iq_Ki", 		&foc_R.pid_iq.Ki, 		SDCFG_FLOAT },
		{ "R_spd_Kp",		&foc_R.spd_Kp, 			SDCFG_FLOAT },
		{ "R_spd_Ki",		&foc_R.spd_Ki, 			SDCFG_FLOAT },
		{ "R_spd_Kd", 		&foc_R.spd_Kd, 			SDCFG_FLOAT },
		{ "R_iq_limit", 	&foc_R.iq_limit, 		SDCFG_FLOAT },
		{ "R_enc_dir", 		&foc_R.enc_dir, 		SDCFG_INT8 },
};

// @formatter:on

FRESULT Save_FOC_Parameters(void) {
	return SDCard_SaveConfig(FOC_PARAM_PATH, foc_param_table, FOC_PARAM_COUNT);
}

FRESULT Load_FOC_Parameters(void) {
	FRESULT res = SDCard_LoadConfig(FOC_PARAM_PATH, foc_param_table,
	FOC_PARAM_COUNT);
	if (res != FR_OK)
		return res;

	arm_pid_init_f32(&foc_L.pid_id, 1);
	arm_pid_init_f32(&foc_L.pid_iq, 1);
	arm_pid_init_f32(&foc_R.pid_id, 1);
	arm_pid_init_f32(&foc_R.pid_iq, 1);

	return FR_OK;
}

// ============================================================================
// SysID 대용량 CSV 고속 버퍼 쓰기 헬퍼 (2KB 청크 단위로 SDFile_NC에 기록)
// ============================================================================

static char s_sysid_io_buf[2048];
static UINT s_sysid_io_len = 0;

static FRESULT SD_SysID_Flush(void) {
	if (s_sysid_io_len == 0)
		return FR_OK;
	UINT bw = 0;
	FRESULT res = f_write(&SDFile_NC, s_sysid_io_buf, s_sysid_io_len, &bw);
	s_sysid_io_len = 0;
	if (res != FR_OK)
		return res;
	if (bw == 0)
		return FR_DISK_ERR;
	return FR_OK;
}

FRESULT SD_SysID_Open(const char *path) {
	s_sysid_io_len = 0;
	FRESULT res = SDCard_Mount();
	if (res != FR_OK)
		return res;

	SDCard_Mkdir(SYSID_DIR_PATH);
	SDCard_Mkdir(MAPLOG_DIR_PATH);
	SDCard_Mkdir("/Drive_Data");
	SDCard_Mkdir("/Sensor_Data");
	SDCard_Mkdir("/Foc_Data");

	res = f_open(&SDFile_NC, path, FA_CREATE_ALWAYS | FA_WRITE);
	if (res != FR_OK) {
		SDCard_Unmount();
	}
	return res;
}

FRESULT SD_SysID_WriteChunk(const char *data, UINT len) {
	if (len == 0)
		return FR_OK;
	if (s_sysid_io_len + len >= sizeof(s_sysid_io_buf)) {
		FRESULT res = SD_SysID_Flush();
		if (res != FR_OK)
			return res;
	}
	if (len >= sizeof(s_sysid_io_buf)) {
		UINT bw = 0;
		return f_write(&SDFile_NC, data, len, &bw);
	}
	memcpy(s_sysid_io_buf + s_sysid_io_len, data, len);
	s_sysid_io_len += len;
	return FR_OK;
}

FRESULT SD_SysID_Close(void) {
	FRESULT res1 = SD_SysID_Flush();
	FRESULT res2 = f_close(&SDFile_NC);
	SDCard_Unmount();
	return (res1 != FR_OK) ? res1 : res2;
}

// ============================================================================
// SD 카드에 마커 및 주행 설정 기록 저장 (세이브 슬롯 기능 적용)
// ============================================================================

uint8_t Select_Save_Slot(void) {
	static uint8_t slot = 1;
	UserInput_t btn = INPUT_CMD_NONE;
	LCD_Printf(0, 5, "Select Save Slot");
	LCD_Printf(0, 6, "[K Hold] to Save");

	while ((btn = Button_Get_Input()) != INPUT_CMD_K_HOLD) {
		if (slot > 10)
			slot = 1;
		if (slot < 1)
			slot = 10;
		LCD_Printf(0, 8, "Slot: %-2d", slot);
		switch (btn) {
		case INPUT_CMD_L_SINGLE:
		case INPUT_CMD_L_HOLD:
			if (slot > 1)
				slot--;
			else
				slot = 10;
			break;

		case INPUT_CMD_R_SINGLE:
		case INPUT_CMD_R_HOLD:
			if (slot < 10)
				slot++;
			else
				slot = 1;
			break;

		default:
			break;
		}
	}
	return slot++;
}

void Save_MarkerLog_To_SD(uint8_t slot_number) {
	static char log_buf[CROSS_LOG_BUFFER_SIZE];
	int len = 0;
	char filepath[64];

	if (slot_number < 1 || slot_number > 10) {
		slot_number = 1;
	}
	sprintf(filepath, "/Drive_Data/save_slot_%d.txt", slot_number);

	// 주행 파라미터 정보 기록
	// @formatter:off
	len += sprintf(log_buf + len, "base mps = %.2f\n", driveData.base_mps);
	len += sprintf(log_buf + len, "max mps = %.2f\n", driveData.max_mps);
	len += sprintf(log_buf + len, "accel = %.2f\n", driveData.accel);
	len += sprintf(log_buf + len, "decel = %.2f\n", driveData.decel);
	len += sprintf(log_buf + len, "steer kp = %.2f\n", driveData.steer_gain_p);
	len += sprintf(log_buf + len, "steer kd = %.2f\n", driveData.steer_gain_d);
	len += sprintf(log_buf + len, "pos atten gain = %.2f\n", driveData.pos_atten_gain);
	len += sprintf(log_buf + len, "yaw kp = %.3f\n", driveData.yaw_gain_p);
	len += sprintf(log_buf + len, "yaw ki = %.3f\n", driveData.yaw_gain_i);
	len += sprintf(log_buf + len, "target shift = %.2f\n", driveData.target_shift_val);
	len += sprintf(log_buf + len, "target curve gain = %.2f\n", driveData.target_curve_gain);
	len += sprintf(log_buf + len, "slalom ratio = %.2f\n", driveData.slalom_ratio);
	len += sprintf(log_buf + len, "brake margin = %.2f\n", driveData.brake_margin_m);
	len += sprintf(log_buf + len, "bulge lat acc = %.2f\n", driveData.bulge_lat_acc);
	len += sprintf(log_buf + len, "corner45 max mps = %.2f\n", driveData.corner45_max_mps);
	len += sprintf(log_buf + len, "omega add mps = %.2f\n", driveData.omega_add_mps);
	len += sprintf(log_buf + len, "wave add mps = %.2f\n", driveData.wave_add_mps);
	len += sprintf(log_buf + len, "4th in mm = %.1f\n", driveData.fourth_in_mm);
	len += sprintf(log_buf + len, "4th side mm = %.1f\n", driveData.fourth_side_mm);
	len += sprintf(log_buf + len, "4th lat acc gain = %.2f\n", driveData.fourth_alat_gain);
	len += sprintf(log_buf + len, "4th heading gain = %.2f\n", driveData.fourth_hgain);

	// 구분선 및 마커 헤더 기록
	len += sprintf(log_buf + len, "===================\n");
	len += sprintf(log_buf + len, "IDX\tTYPE\tDIST\n");
				// @formatter:on

	uint8_t count =
			(g_cross_log_count < CROSS_LOG_MAX) ?
					g_cross_log_count : CROSS_LOG_MAX;

	for (uint16_t i = 0; i < count; i++) {
		CrossEvent_t type = g_cross_log[i].type;
		float_t dist = g_cross_log[i].dist_from_prev_m;
		float_t yaw = g_cross_log[i].yaw_angle;
		const char *type_str = (type == CROSS_LEFT) ? "L" :
								(type == CROSS_RIGHT) ? "R" :
								(type == CROSS_CROSS) ? "C" : "U";

		len += sprintf(log_buf + len, "%d\t%s\t%.3f m\t%.1f deg\n", i, type_str,
				dist, yaw);

		if (len >= (int) sizeof(log_buf) - 64)
			break;
	}

	SDCard_Save(filepath, log_buf, len);
}

// ============================================================================
// 맵 로그 저장 (매 회차 종료 시 자동)
//   파일: /Map_Log/map_NNN_dK.csv  (NNN: /Map_Log/next.txt 의 일련번호, K: 회차)
//   '#' 줄은 주행 정보, 이후 열은 시뮬레이터 driveN_markers.csv 와 같은 형식:
//   idx,type,dist_from_prev_m,yaw_deg   (type: L / R / C / STOP)
//   PC 에서 `linesim maprec <파일>` 로 ZETIN 규칙 맵을 복원해 트랙 JSON 으로 저장한다.
// ============================================================================
static uint16_t s_maplog_next = 0;

static uint8_t MapLog_Number_Used(uint16_t n) {
	char path[40];
	FILINFO fi;
	for (uint8_t d = 1; d <= 6; d++) {
		snprintf(path, sizeof(path), MAPLOG_DIR_PATH "/map_%03u_d%u.csv", (unsigned) n, (unsigned) d);
		if (f_stat(path, &fi) == FR_OK)
			return 1;
	}
	return 0;
}

FRESULT Save_MapLog_To_SD(uint8_t drive_num, float lap_s, uint8_t line_lost, uint16_t *file_no) {
	char path[40];
	char line[160];
	int len;

	// 1) 일련번호 결정 (부팅 후 첫 저장 때 next.txt 에서 읽고, 이미 있는 번호는 건너뜀)
	FRESULT res = SDCard_Mount();
	if (res != FR_OK)
		return res;
	SDCard_Mkdir(MAPLOG_DIR_PATH);
	if (s_maplog_next == 0) {
		char nb[16];
		s_maplog_next = 1;
		if (SDCard_Read(MAPLOG_INDEX_PATH, nb, sizeof(nb)) == FR_OK) {
			long v = strtol(nb, NULL, 10);
			if (v >= 1 && v <= 999)
				s_maplog_next = (uint16_t) v;
		}
	}
	uint16_t n = s_maplog_next;
	for (uint16_t guard = 0; guard < 999; guard++) {
		if (!MapLog_Number_Used(n))
			break;
		n = (n >= 999) ? 1 : (uint16_t) (n + 1);
	}
	s_maplog_next = (n >= 999) ? 1 : (uint16_t) (n + 1);
	{
		char nb[16];
		snprintf(nb, sizeof(nb), "%u\n", (unsigned) s_maplog_next);
		SDCard_Write(MAPLOG_INDEX_PATH, nb);
	}
	SDCard_Unmount();
	if (file_no)
		*file_no = n;

	// 2) 기록 (SysID 청크 버퍼 사용: 마운트 / 폴더 생성 / 언마운트 포함)
	snprintf(path, sizeof(path), MAPLOG_DIR_PATH "/map_%03u_d%u.csv", (unsigned) n, (unsigned) drive_num);
	res = SD_SysID_Open(path);
	if (res != FR_OK)
		return res;

	const uint16_t count = (g_cross_log_count < CROSS_LOG_MAX) ? g_cross_log_count : CROSS_LOG_MAX;
	len = snprintf(line, sizeof(line),
			"# linesim_maplog=1\n# drive=%u\n# lap_s=%.3f\n# line_lost=%u\n# markers=%u\n",
			(unsigned) drive_num, lap_s, (unsigned) line_lost, (unsigned) count);
	SD_SysID_WriteChunk(line, (UINT) len);
	len = snprintf(line, sizeof(line),
			"# base_mps=%.2f\n# max_mps=%.2f\n# accel=%.2f\n# decel=%.2f\n# pit_in_m=%.3f\n",
			driveData.base_mps, driveData.max_mps, driveData.accel, driveData.decel,
			driveData.pit_in_distance_m);
	SD_SysID_WriteChunk(line, (UINT) len);
	len = snprintf(line, sizeof(line), "idx,type,dist_from_prev_m,yaw_deg\n");
	SD_SysID_WriteChunk(line, (UINT) len);

	for (uint16_t i = 0; i < count; i++) {
		const CrossEvent_t type = g_cross_log[i].type;
		const char *t_str = (type == CROSS_LEFT) ? "L" :
							(type == CROSS_RIGHT) ? "R" :
							(type == CROSS_CROSS) ? "C" :
							(type == CROSS_STOP) ? "STOP" : "U";
		len = snprintf(line, sizeof(line), "%u,%s,%.4f,%.2f\n", (unsigned) i, t_str,
				g_cross_log[i].dist_from_prev_m, g_cross_log[i].yaw_angle);
		res = SD_SysID_WriteChunk(line, (UINT) len);
		if (res != FR_OK)
			break;
	}
	FRESULT rc = SD_SysID_Close();
	return (res != FR_OK) ? res : rc;
}

// 주행 종료 화면용: 맵 로그를 저장하고 결과를 LCD 맨 아래 줄에 표시
void Drive_Save_MapLog_Show(uint8_t drive_num, float lap_s, uint8_t line_lost) {
	uint16_t no = 0;
	FRESULT r = Save_MapLog_To_SD(drive_num, lap_s, line_lost, &no);
	if (r == FR_OK)
		LCD_Printf(0, 11, "MapLog %03u_d%u OK", (unsigned) no, (unsigned) drive_num);
	else
		LCD_Printf(0, 11, "MapLog Err:%d", (int) r);
}
