/*
 * menu.c
 */
#include "main.h"

#include "button.h"
#include "SDcard.h"
#include "w25qxx.h"

#include "sd_ui.h"
#include "menu.h"
#include "user_init.h"
#include "bootloader.h"
#include "foc.h"
#include "sensor.h"
#include "motor.h"
#include "drive.h"

/* ===== Last-Used (STM32H743 internal flash, Bank2 last sector) ===== */
#define LU_FLASH_ADDR     0x081E0000UL          /* Bank2 / Sector7 start */
#define LU_FLASH_END      0x08200000UL          /* end of 2MB flash */
#define LU_FLASH_BANK     FLASH_BANK_2
#define LU_FLASH_SECTOR   FLASH_SECTOR_7
#define LU_SLOT_SIZE      32U                    /* one 256-bit flash word */
#define LU_SLOT_COUNT     ((LU_FLASH_END - LU_FLASH_ADDR) / LU_SLOT_SIZE)  /* 4096 */
#define LU_MAGIC          0xA5C35A3CUL

typedef enum {
	DATA_UINT8,
	DATA_UINT16,
	DATA_UINT32,
	DATA_INT8,
	DATA_INT16,
	DATA_INT32,
	DATA_FLOAT
} Data_TypeDef;

typedef struct {
	uint32_t magic;
	uint32_t func; /* callback 주소 */
	uint32_t reserved[6]; /* 32바이트 맞춤 */
} LU_Record_t;

//_Static_assert(sizeof(LU_Record_t) == LU_SLOT_SIZE, "record must be 32 bytes");

static void LastUsed_Execute(void);
static void LastUsed_Save(MenuContext_t *pCtx, uint8_t index);

// 하위 메뉴들을 배열에서 미리 참조할 수 있도록 전방 선언
extern MenuContext_t sensor_menu;
extern MenuContext_t motor_menu;
extern MenuContext_t drive_menu;
extern MenuContext_t speed_param_menu;
extern MenuContext_t steer_param_menu;

// =========================================================
// 1. 메뉴 아이템 배열 정의 (자동 개수 산정을 위해 먼저 정의)
// =========================================================
// @formatter:off
MenuItem_t main_menu_items[] = {
    { .name = "Sensor Menu", .pfnActionCallback = NULL,             .child_menu = &sensor_menu },
    { .name = "Motor Menu",  .pfnActionCallback = NULL,             .child_menu = &motor_menu },
    { .name = "Drive Menu",  .pfnActionCallback = NULL,             .child_menu = &drive_menu },
    { .name = "Boot Load",   .pfnActionCallback = Boot_Loading,     .child_menu = NULL },
    { .name = "Last Used",   .pfnActionCallback = LastUsed_Execute, .child_menu = NULL }
};

MenuItem_t sensor_menu_items[] = {
    { .name = "Calibration",  .pfnActionCallback = Sensor_Calibration },
    { .name = "Raw",          .pfnActionCallback = Sensor_Raw_Printf },
    { .name = "Normalized",   .pfnActionCallback = Sensor_Normalize_Printf },
    { .name = "State",        .pfnActionCallback = Sensor_State_Printf },
    { .name = "Convolution",  .pfnActionCallback = Sensor_Conv_Printf },
	{ .name = "Position",     .pfnActionCallback = Sensor_Position_Printf },
    { .name = "Update Thres", .pfnActionCallback = Update_Threshold },
    { .name = "Soft Mode",    .pfnActionCallback = Update_Soft_Mode },
    { .name = "Soft View",    .pfnActionCallback = Sensor_Soft_Printf },
    { .name = "IMU Test",     .pfnActionCallback = IMU_Test },
    { .name = "IMU Cali",     .pfnActionCallback = IMU_Calibrate_Menu },
    { .name = "SysID Log",    .pfnActionCallback = Sensor_SysID_Log }
};

MenuItem_t motor_menu_items[] = {
    { .name = "Driver Setup",	.pfnActionCallback = MTR_Read_Register 		},
    { .name = "Update Setup",	.pfnActionCallback = MTR_Update_Setup 		},
    { .name = "6-Step PWM",		.pfnActionCallback = MTR_Simple_Control 	},
    { .name = "Simple FOC",		.pfnActionCallback = MTR_Simple_FOC 		},
    { .name = "Tune Cur PI",	.pfnActionCallback = MTR_Current_Tune_Loop 	},
    { .name = "Encoder Test",	.pfnActionCallback = MTR_Encoder_Test 		},
    { .name = "Tune Spd PID",	.pfnActionCallback = MTR_Speed_FOC 			},
	{ .name = "Fan Test",		.pfnActionCallback = Fan_Test 				},
	{ .name = "Mag Enc Test",	.pfnActionCallback = Magnet_Encoder_Test	},
	{ .name = "Battery Volt",	.pfnActionCallback = Battery_Check_Safe		},
	{ .name = "Load From SD",	.pfnActionCallback = FOC_Menu_LoadFromSD	},
	{ .name = "Save To SD",		.pfnActionCallback = FOC_Menu_SaveToSD		},
	{ .name = "SysID Test",		.pfnActionCallback = MTR_SysID_Test			},
};

MenuItem_t drive_menu_items[] = {
    { .name = "1st Drive",    .pfnActionCallback = Drive_First 				},
    { .name = "2nd Drive",    .pfnActionCallback = Drive_Second 			},
    { .name = "3rd Drive",    .pfnActionCallback = Drive_Third				},
    { .name = "4th Drive",    .pfnActionCallback = Drive_Fourth				},
	{ .name = "AI Auto-Heal", .pfnActionCallback = Drive_AutoHeal_Menu		},
	{ .name = "Vibe Test",    .pfnActionCallback = Drive_Vibration_Test		},
	{ .name = "SysID Drive",  .pfnActionCallback = Drive_SysID_Test			},
    { .name = "Speed Param",  .pfnActionCallback = NULL, 				.child_menu = &speed_param_menu },
    { .name = "Steer Param",  .pfnActionCallback = NULL, 				.child_menu = &steer_param_menu },
};

MenuItem_t speed_param_items[] = {
	{ .name = "Base m/s", 		.pfnActionCallback = Update_Base_Mps			},
	{ .name = "Max m/s", 		.pfnActionCallback = Update_Max_Mps				},
	{ .name = "Base Accel", 	.pfnActionCallback = Update_Base_Accel			},
	{ .name = "Base Decel", 	.pfnActionCallback = Update_Base_Decel			},
	{ .name = "Ramp Jerk s", 	.pfnActionCallback = Update_Ramp_Jerk_S		},
	{ .name = "Ramp Settle ms", 	.pfnActionCallback = Update_Ramp_Settle_Ms		},
	{ .name = "4th In mm", 		.pfnActionCallback = Update_Fourth_In_Mm		},
	{ .name = "4th Side mm", 	.pfnActionCallback = Update_Fourth_Side_Mm		},
	{ .name = "4th LatAcc x", 	.pfnActionCallback = Update_Fourth_Alat_Gain	},
	{ .name = "4th Head x", 	.pfnActionCallback = Update_Fourth_Hgain		},
	{ .name = "Brake Margin", 	.pfnActionCallback = Update_Brake_Margin		},
	{ .name = "Pit In Dis M", 	.pfnActionCallback = Update_Pit_In_Distance_M	},
	{ .name = "Fan Enable", 	.pfnActionCallback = Update_Fan_Enable			},
};

MenuItem_t steer_param_items[] = {
	{ .name = "Steer KP", 		.pfnActionCallback = Update_Steer_KP			},
	{ .name = "Steer KD", 		.pfnActionCallback = Update_Steer_KD			},
	{ .name = "Yaw KP", 		.pfnActionCallback = Update_Yaw_KP				},
	{ .name = "Yaw KI", 		.pfnActionCallback = Update_Yaw_KI				},
	{ .name = "Pos Atten", 		.pfnActionCallback = Update_Position_Abs_Gain	},
};

// =========================================================
// 2. 메뉴 컨텍스트 정의 (MENU_ITEM_COUNT 매크로로 자동 산정)
// =========================================================
MenuContext_t main_menu = {
    .category_name = "Main Menu",
    .pMenuItems = main_menu_items,
    .item_count = MENU_ITEM_COUNT(main_menu_items),
    .parent_menu = NULL,  // 최상위 메뉴
    .cursor_index = 0
};

MenuContext_t sensor_menu = {
    .category_name = "Sensor Menu",
    .pMenuItems = sensor_menu_items,
    .item_count = MENU_ITEM_COUNT(sensor_menu_items),
    .parent_menu = &main_menu,
    .cursor_index = 0
};

MenuContext_t motor_menu = {
    .category_name = "Motor Menu",
    .pMenuItems = motor_menu_items,
    .item_count = MENU_ITEM_COUNT(motor_menu_items),
    .parent_menu = &main_menu,
    .cursor_index = 0
};

MenuContext_t drive_menu = {
    .category_name = "Drive Menu",
    .pMenuItems = drive_menu_items,
    .item_count = MENU_ITEM_COUNT(drive_menu_items),
    .parent_menu = &main_menu,
    .cursor_index = 0
};

MenuContext_t speed_param_menu = {
	.category_name = "Speed Param",
	.pMenuItems = speed_param_items,
	.item_count = MENU_ITEM_COUNT(speed_param_items),
	.parent_menu = &drive_menu,
	.cursor_index = 0
};

MenuContext_t steer_param_menu = {
	.category_name = "Steer Param",
	.pMenuItems = steer_param_items,
	.item_count = MENU_ITEM_COUNT(steer_param_items),
	.parent_menu = &drive_menu,
	.cursor_index = 0
};

MenuContext_t *current_menu = &main_menu;
// @formatter:on

// =========================================================
// 2-1. Last-Used 처리
// =========================================================
static MenuContext_t *const lu_all_menus[] = { &main_menu, &sensor_menu,
		&motor_menu, &drive_menu };

/* 섹터 전체를 훑어 가장 마지막 유효 기록을 반환 (append 특성상 = 최신) */
static const LU_Record_t* LastUsed_Latest(void) {
	const LU_Record_t *s = (const LU_Record_t*) LU_FLASH_ADDR;
	const LU_Record_t *latest = NULL;
	for (uint32_t i = 0; i < LU_SLOT_COUNT; i++) {
		if (s[i].magic == LU_MAGIC)
			latest = &s[i];
	}
	return latest;
}

/* 처음으로 지워진(0xFF) 칸의 주소. 없으면 0(가득 참) */
static uint32_t LastUsed_FreeAddr(void) {
	const LU_Record_t *s = (const LU_Record_t*) LU_FLASH_ADDR;
	for (uint32_t i = 0; i < LU_SLOT_COUNT; i++) {
		if (s[i].magic == 0xFFFFFFFFUL)
			return LU_FLASH_ADDR + i * LU_SLOT_SIZE;
	}
	return 0;
}

/* 저장된 func 주소가 현재 펌웨어의 실제 콜백인지 검증 겸 조회 */
static MenuItem_t* LastUsed_FindItem(uint32_t func) {
	for (uint32_t m = 0; m < MENU_ITEM_COUNT(lu_all_menus); m++) {
		MenuContext_t *mc = lu_all_menus[m];
		for (uint8_t i = 0; i < mc->item_count; i++) {
			void (*cb)(void) = mc->pMenuItems[i].pfnActionCallback;
			if (cb != NULL && cb != LastUsed_Execute && (uint32_t) cb == func)
				return &mc->pMenuItems[i];
		}
	}
	return NULL;
}

/* 메인 메뉴에서 Last Used 항목 자체를 찾는다 */
static MenuItem_t* LastUsed_Slot(void) {
	for (uint8_t i = 0; i < main_menu.item_count; i++) {
		if (main_menu.pMenuItems[i].pfnActionCallback == LastUsed_Execute)
			return &main_menu.pMenuItems[i];
	}
	return NULL;
}

/* Last Used 항목의 표시 이름을 최근 실행 함수 이름으로 교체.
 * item->name은 rodata 문자열 리터럴이라 포인터만 바꿔도 안전하다. */
static void LastUsed_RefreshLabel(void) {
	MenuItem_t *slot = LastUsed_Slot();
	if (slot == NULL)
		return;
	const LU_Record_t *rec = LastUsed_Latest();
	MenuItem_t *item = (rec != NULL) ? LastUsed_FindItem(rec->func) : NULL;
	slot->name = (item != NULL) ? item->name : "Last Used";
}

static void LastUsed_Save(MenuContext_t *pCtx, uint8_t index) {
	uint32_t func = (uint32_t) pCtx->pMenuItems[index].pfnActionCallback;
	const LU_Record_t *last = LastUsed_Latest();
	if (last != NULL && last->func == func)
		return; /* 직전과 동일하면 기록 안 함 */

	__attribute__((aligned(32)))                             LU_Record_t rec;
	rec.magic = LU_MAGIC;
	rec.func = func;
	for (int k = 0; k < 6; k++)
		rec.reserved[k] = 0xFFFFFFFFUL;

	uint32_t addr = LastUsed_FreeAddr();

	HAL_FLASH_Unlock();
	if (addr == 0) { /* 가득 차면 섹터 지우고 처음부터 */
		FLASH_EraseInitTypeDef er = { 0 };
		er.TypeErase = FLASH_TYPEERASE_SECTORS;
		er.Banks = LU_FLASH_BANK;
		er.Sector = LU_FLASH_SECTOR;
		er.NbSectors = 1;
		er.VoltageRange = FLASH_VOLTAGE_RANGE_3;
		uint32_t serr = 0;
		HAL_FLASHEx_Erase(&er, &serr);
		addr = LU_FLASH_ADDR;
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
		SCB_CleanInvalidateDCache_by_Addr((uint32_t*) LU_FLASH_ADDR,
				(int32_t) (LU_FLASH_END - LU_FLASH_ADDR));
#endif
	}
	HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, addr, (uint32_t) &rec);
	HAL_FLASH_Lock();

#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
	SCB_CleanInvalidateDCache_by_Addr((uint32_t*) addr, (int32_t) LU_SLOT_SIZE);
#endif

	LastUsed_RefreshLabel(); /* 방금 실행한 항목으로 메뉴 라벨 갱신 */
}

static void LastUsed_Execute(void) {
	const LU_Record_t *rec = LastUsed_Latest();
	MenuItem_t *item = (rec != NULL) ? LastUsed_FindItem(rec->func) : NULL;

	if (item == NULL) { /* 기록 없음 / 펌웨어 바뀜 → 무시 */
		LCD_Clear();
		LCD_Printf(0, 0, "%-16s", "No valid history");
		HAL_Delay(1000);
		LCD_Clear();
		return;
	}
	item->pfnActionCallback();
}

// =========================================================
// 3. UI 렌더링 및 입력 처리 함수
// =========================================================
static volatile uint8_t g_menu_needs_redraw = 1;

void Menu_RequestRedraw(void) {
	g_menu_needs_redraw = 1;
}
#define MENU_MAX_VISIBLE_LINES 12

__STATIC_INLINE void Show_Menu(MenuContext_t *pCtx) {
	LCD_Printf(0, 0, "%-16s", pCtx->category_name);
	LCD_Printf(0, 1, "----------------");

	uint8_t visible = pCtx->item_count - pCtx->top_index;
	if (visible > MENU_MAX_VISIBLE_LINES) {
		visible = MENU_MAX_VISIBLE_LINES;
	}

	for (uint8_t k = 0; k < visible; k++) {
		uint8_t i = pCtx->top_index + k;
		if (i == pCtx->cursor_index) {
			LCD_Set_Color(BLACK, WHITE);
		} else {
			LCD_Set_Color(WHITE, BLACK);
		}
		LCD_Printf(0, 2 + k, "%X. %-12s", i + 1, pCtx->pMenuItems[i].name);
	}
	LCD_Set_Color(WHITE, BLACK);
}

__STATIC_INLINE void Select_Menu(MenuContext_t *pCtx) {
	UserInput_t bt = Button_Get_Input();

	switch (bt) {
	case INPUT_CMD_D_SINGLE:
	case INPUT_CMD_D_HOLD:
		pCtx->cursor_index =
				(pCtx->cursor_index == (pCtx->item_count - 1)) ?
						0 : (pCtx->cursor_index + 1);
		if (pCtx->cursor_index == 0) {
			pCtx->top_index = 0;
		} else if (pCtx->cursor_index >= pCtx->top_index + MENU_MAX_VISIBLE_LINES) {
			pCtx->top_index = pCtx->cursor_index - MENU_MAX_VISIBLE_LINES + 1;
		}
		g_menu_needs_redraw = 1;
		break;

	case INPUT_CMD_U_SINGLE:
	case INPUT_CMD_U_HOLD:
		pCtx->cursor_index =
				(pCtx->cursor_index == 0) ?
						(pCtx->item_count - 1) : (pCtx->cursor_index - 1);
		if (pCtx->cursor_index == pCtx->item_count - 1) {
			pCtx->top_index = (pCtx->item_count > MENU_MAX_VISIBLE_LINES) ?
					(pCtx->item_count - MENU_MAX_VISIBLE_LINES) : 0;
		} else if (pCtx->cursor_index < pCtx->top_index) {
			pCtx->top_index = pCtx->cursor_index;
		}
		g_menu_needs_redraw = 1;
		break;

	case INPUT_CMD_L_SINGLE:
		// parent_menu가 등록되어 있다면 상위 메뉴로 이동
		if (pCtx->parent_menu != NULL) {
			current_menu = pCtx->parent_menu;
			current_menu->cursor_index = 0;
			current_menu->top_index = 0;
			LCD_Clear();
			g_menu_needs_redraw = 1;
		}
		break;

	case INPUT_CMD_R_SINGLE:
		Button_Wait_Release(&btn_r);
		LCD_Clear();

		uint8_t selected = pCtx->cursor_index;

		// 1. 하위 메뉴가 연결되어 있으면 메뉴 진입
		if (pCtx->pMenuItems[selected].child_menu != NULL) {
			current_menu = pCtx->pMenuItems[selected].child_menu;
			current_menu->cursor_index = 0;
			current_menu->top_index = 0;
			g_menu_needs_redraw = 1;
		}
		// 2. 실행할 함수가 연결되어 있으면 콜백 실행
		else if (pCtx->pMenuItems[selected].pfnActionCallback != NULL) {
			if (pCtx->pMenuItems[selected].pfnActionCallback
					!= LastUsed_Execute)
				LastUsed_Save(pCtx, selected); /* 실행 전에 기록 */
			pCtx->pMenuItems[selected].pfnActionCallback();
			LCD_Clear();
			g_menu_needs_redraw = 1;
		}
		break;

	default:
		break;
	}
}

__STATIC_INLINE void Update_Param_Intergal(Data_TypeDef param_Data_Typem,
		uint32_t *intergalData) {
	UserInput_t btn = INPUT_CMD_NONE;
	uint8_t dirty = 1;
	while ((btn = Button_Get_Input()) != INPUT_CMD_K_HOLD) {
		if (dirty) {
			if (param_Data_Typem == DATA_INT8) {
				LCD_Printf(0, 1, "int8");
				LCD_Printf(0, 2, "%-5d", (int8_t) *intergalData);
			} else if (param_Data_Typem == DATA_INT16) {
				LCD_Printf(0, 1, "int16");
				LCD_Printf(0, 2, "%-5d", (int16_t) *intergalData);
			} else if (param_Data_Typem == DATA_INT32) {
				LCD_Printf(0, 1, "int32");
				LCD_Printf(0, 2, "%-5d", (int32_t) *intergalData);
			} else if (param_Data_Typem == DATA_UINT8) {
				LCD_Printf(0, 1, "uint8");
				LCD_Printf(0, 2, "%-5d", (uint8_t) *intergalData);
			} else if (param_Data_Typem == DATA_UINT16) {
				LCD_Printf(0, 1, "uint16");
				LCD_Printf(0, 2, "%-5d", (uint16_t) *intergalData);
			} else {
				LCD_Printf(0, 1, "uint32");
				LCD_Printf(0, 2, "%-5d", *intergalData);
			}
			dirty = 0;
		}
		switch (btn) {
		case INPUT_CMD_L_SINGLE:
		case INPUT_CMD_L_HOLD:
			*intergalData -= 1;
			dirty = 1;
			break;
		case INPUT_CMD_L_DOUBLE:
			*intergalData -= 5;
			dirty = 1;
			break;
		case INPUT_CMD_R_SINGLE:
		case INPUT_CMD_R_HOLD:
			*intergalData += 1;
			dirty = 1;
			break;
		case INPUT_CMD_R_DOUBLE:
			*intergalData += 5;
			dirty = 1;
			break;

		default:
			break;
		}
		uint32_t t_start = HAL_GetTick();
		while ((HAL_GetTick() - t_start) < 10) {
			__WFI();
		}
	}
}

__STATIC_INLINE void Update_Param_Float(Data_TypeDef param_Data_Type,
		float_t *floatData) {
	UserInput_t btn = INPUT_CMD_NONE;
	uint8_t index = (floatData == &(driveData.yaw_gain_p) || floatData == &(driveData.yaw_gain_i)
			|| floatData == &(driveData.brake_margin_m)
			|| floatData == &(driveData.omega_add_mps) || floatData == &(driveData.wave_add_mps)
			|| (fabsf(*floatData) < 2.0f && fabsf(*floatData) > 1e-4f)) ? 2 : 0;
	uint8_t dirty = 1;

	while ((btn = Button_Get_Input()) != INPUT_CMD_K_HOLD) {
		float_t step = 1.f;
		for (uint8_t i = 0; i < index; i++) {
			step /= 10.f;
		}
		if (dirty) {
			LCD_Printf(0, 1, "float");
			LCD_Printf(0, 2, "step: %-7.6f", step);
			LCD_Printf(0, 3, "%-9.6f", *floatData);
			dirty = 0;
		}
		switch (btn) {
		case INPUT_CMD_L_SINGLE:
		case INPUT_CMD_L_HOLD:
			*floatData -= step;
			dirty = 1;
			break;
		case INPUT_CMD_L_DOUBLE:
			*floatData -= 5.f * step;
			dirty = 1;
			break;
		case INPUT_CMD_R_SINGLE:
		case INPUT_CMD_R_HOLD:
			*floatData += step;
			dirty = 1;
			break;
		case INPUT_CMD_R_DOUBLE:
			*floatData += 5.f * step;
			dirty = 1;
			break;
		case INPUT_CMD_U_SINGLE:
			if (index > 0) {
				index--;
				dirty = 1;
			}
			break;
		case INPUT_CMD_D_SINGLE:
			if (index < 6) {
				index++;
				dirty = 1;
			}
			break;
		default:
			break;
		}
		uint32_t t_start = HAL_GetTick();
		while ((HAL_GetTick() - t_start) < 10) {
			__WFI();
		}
	}
}

__STATIC_INLINE void Update_Param_Menu(Data_TypeDef param_Data_Type,
		uint32_t *intergalData, float_t *floatData, char *dataName) {
	LCD_Printf(0, 0, "%-16s", dataName);
	LCD_Printf(0, 6, "single LR: -1 +1");
	LCD_Printf(0, 7, "hold   LR: -1 +1");
	LCD_Printf(0, 8, "double LR: -5 +5");
	LCD_Printf(0, 9, "single UD: Scale");
	LCD_Printf(0, 10, "hold   K : Exit");
	switch (param_Data_Type) {
	case DATA_UINT8:
	case DATA_UINT16:
	case DATA_UINT32:
	case DATA_INT8:
	case DATA_INT16:
	case DATA_INT32:
		Update_Param_Intergal(param_Data_Type, intergalData);
		break;
	case DATA_FLOAT:
		Update_Param_Float(param_Data_Type, floatData);

	}
	LCD_Clear();
}

void Update_Threshold() {
	Update_Param_Menu(DATA_UINT16, (uint32_t*) &(IR_Sensor.data->threshold),
	NULL, "Threshold");
}

// 1 = 연속값 판정, 0 = 기존 threshold 판정 (SD 보정 파일에 함께 저장)
void Update_Soft_Mode() {
	Update_Param_Menu(DATA_UINT16, (uint32_t*) &(IR_Sensor.data->soft_mode), NULL, "Soft 1/Thr 0");
	if (IR_Sensor.data->soft_mode > 1)
		IR_Sensor.data->soft_mode = 1;
	Sensor_Save_Calibration();
}

void Update_Line_Lost_Sum_Min() {
	Update_Param_Menu(DATA_UINT8,
			(uint32_t*) &(IR_Sensor.data->line_lost_sum_min), NULL,
			"Lost Pos Min");
}

void Update_Base_Mps() {
	Update_Param_Menu(DATA_FLOAT, NULL, &(driveData.base_mps), "Base m/s");
}

void Update_Base_Accel() {
	Update_Param_Menu(DATA_FLOAT, NULL, &(driveData.accel), "Base Accel");
}

void Update_Base_Decel() {
	Update_Param_Menu(DATA_FLOAT, NULL, &(driveData.decel), "Base Decel");
}

void Update_Ramp_Jerk_S() {
	Update_Param_Menu(DATA_FLOAT, NULL, &(driveData.ramp_jerk_s), "Ramp Jerk s");
}

void Update_Ramp_Settle_Ms() {
	Update_Param_Menu(DATA_FLOAT, NULL, &(driveData.ramp_settle_ms), "Ramp Settle ms");
}

// 4차: 곡선 안쪽 횡오프셋 한계 [mm] (라인 센서 76 mm 밖은 블라인드, 시뮬 기본 80)
void Update_Fourth_In_Mm() {
	Update_Param_Menu(DATA_FLOAT, NULL, &(driveData.fourth_in_mm), "4th In mm");
}

// 4차: 곡선 바깥쪽·직선 횡오프셋 한계 [mm] (시뮬 기본 65)
void Update_Fourth_Side_Mm() {
	Update_Param_Menu(DATA_FLOAT, NULL, &(driveData.fourth_side_mm), "4th Side mm");
}

// 4차: 횡가속 한계 배율 (base_mps 로 R 0.25 곡선을 도는 횡가속 기준, 시뮬 기본 0.90)
void Update_Fourth_Alat_Gain() {
	Update_Param_Menu(DATA_FLOAT, NULL, &(driveData.fourth_alat_gain), "4th LatAcc x");
}

// 4차: IMU 방향 추종 이득 배율 (시뮬 기본 2.0)
void Update_Fourth_Hgain() {
	Update_Param_Menu(DATA_FLOAT, NULL, &(driveData.fourth_hgain), "4th Head x");
}

void Update_Max_Mps() {
	Update_Param_Menu(DATA_FLOAT, NULL, &(driveData.max_mps), "Max m/s");
}

void Update_Steer_KP() {
	Update_Param_Menu(DATA_FLOAT, NULL, &(driveData.steer_gain_p), "Steer KP");
}

void Update_Steer_KD() {
	Update_Param_Menu(DATA_FLOAT, NULL, &(driveData.steer_gain_d), "Steer KD");
}

void Update_Position_Abs_Gain() {
	Update_Param_Menu(DATA_FLOAT, NULL, &(driveData.pos_atten_gain),
			"Pos Atten");
}

void Update_Pit_In_Distance_M() {
	Update_Param_Menu(DATA_FLOAT, NULL, &(driveData.pit_in_distance_m),
			"Pit In Dis M");
}

void Update_Fan_Enable() {
	Update_Param_Menu(DATA_UINT8, (uint32_t*) &(driveData.fan_en), NULL,
			"Fan Enable");
}

void Update_Yaw_KP() {
	Update_Param_Menu(DATA_FLOAT, NULL, &(driveData.yaw_gain_p), "Yaw KP");
}

void Update_Yaw_KI() {
	Update_Param_Menu(DATA_FLOAT, NULL, &(driveData.yaw_gain_i), "Yaw KI");
}

void Update_Brake_Margin() {
	Update_Param_Menu(DATA_FLOAT, NULL, &(driveData.brake_margin_m), "Brake Margin");
}

void Menu_ProcessLoop() {
	static uint8_t lu_inited = 0;
	static MenuContext_t *last_rendered_menu = NULL;
	static uint8_t last_rendered_index = 0xFF;
	static uint8_t last_rendered_top = 0xFF;

	if (!lu_inited) { /* 부팅 후 flash 기록으로 라벨 1회 복원 */
		LastUsed_RefreshLabel();
		lu_inited = 1;
		g_menu_needs_redraw = 1;
	}

	Select_Menu(current_menu);

	// 메뉴 화면이나 커서/스크롤이 변경되었을 때만 LCD 재렌더링 (불필요한 무한 SPI/DMA 전송 차단)
	if (g_menu_needs_redraw || current_menu != last_rendered_menu
			|| current_menu->cursor_index != last_rendered_index
			|| current_menu->top_index != last_rendered_top) {
		Show_Menu(current_menu);
		last_rendered_menu = current_menu;
		last_rendered_index = current_menu->cursor_index;
		last_rendered_top = current_menu->top_index;
		g_menu_needs_redraw = 0;
	}

	current_menu->prev_index = current_menu->cursor_index;

	// 10ms 동안 인터럽트 대기 슬립(WFI)로 진입하여 CPU 코어 발열 급감
	uint32_t t_start = HAL_GetTick();
	while ((HAL_GetTick() - t_start) < 10) {
		__WFI();
	}
}

FRESULT FOC_Parameters_InitOrLoad(void) {
	if (!SDCard_FileExists(FOC_PARAM_PATH)) {
		return Save_FOC_Parameters();
	}
	return FR_OK;
}

void FOC_Menu_SaveToSD(void) {
	FRESULT res = Save_FOC_Parameters();
	LCD_Clear();
	LCD_Printf(0, 0, "Save FOC Param");
	LCD_Printf(0, 1, res == FR_OK ? "SUCCESS" : "FAIL: %d", res);
	HAL_Delay(1000);
	LCD_Clear();
}

void FOC_Menu_LoadFromSD(void) {
	FRESULT res = Load_FOC_Parameters();
	LCD_Clear();
	LCD_Printf(0, 0, "Load FOC Param");
	LCD_Printf(0, 1, res == FR_OK ? "SUCCESS" : "FAIL: %d", res);
	HAL_Delay(1000);
	LCD_Clear();
}
