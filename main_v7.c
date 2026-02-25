/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Medical Probe IMU v3.0 - Production Standalone + FSR Force
  ******************************************************************************
  *
  * MEDICAL PROBE IMU SYSTEM - PRODUCTION STANDALONE
  * ================================================
  *
  * Hardware: BHI360 Flyer 3.0 + STM32G491 + PCA9548A + Level Shifter
  * Cable: 1.5m between level shifter and BHI360
  *
  * FIRMWARE PERSISTENCE:
  *   - Checks if BHI360 firmware already loaded
  *   - Only uploads firmware if NOT already loaded
  *   - Firmware persists until BHI360 power cycle
  *   - Recovery attempts to preserve firmware (soft reset only)
  *   - Full re-upload only when absolutely necessary
  *
  * PRODUCTION FIXES (v2.0):
  *   - IWDG watchdog (~4s) for auto-recovery from hangs
  *   - PC10 GPIO starts HIGH (BHI360 not held in reset)
  *   - Data timeout detection (no data for 2s = recovery)
  *   - Watchdog feed during long operations (FW upload, CRC)
  *   - Tiered recovery: soft -> hard (avoids unnecessary FW re-upload)
  *
  * I2C SPEED STRATEGY:
  *   Phase 1 - INIT:      25 kHz  (firmware upload if needed)
  *   Phase 2 - NEGOTIATE:  Auto-test 100kHz -> 50kHz -> 25kHz -> 10kHz
  *   Phase 3 - STREAMING:  Highest stable speed found
  *   Runtime - FALLBACK:   Auto-downshift on repeated errors
  *
  * Output Format: <QUAT,w,x,y,z,ax,ay,az,gx,gy,gz>
  * Data Rate: 100 Hz (10ms interval)
  * Baud Rate: 115200
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>

#include "common.h"
#include "bosch_imu.h"
#include "bhy_port.h"
#include "bhy2_defs.h"

/* BHI360 firmware - defined in common.c via BHI360_fw.h include */
extern const unsigned char bhi360_firmware_image[];
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
//HAL_NVIC_SystemReset ();
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/*============================================================================
 *                      CONFIGURATION
 *============================================================================*/

#define DATA_RATE_MS            10      /* 100 Hz */
#define UART_BAUD_RATE          115200
#define UART_TX_TIMEOUT_MS      50

/*============================================================================
 *                      I2C SETTINGS
 *============================================================================*/

#define I2C_TIMEOUT_MS          500     /* Normal I2C operations */
#define I2C_FW_TIMEOUT_MS       3000    /* Firmware upload chunks */
#define I2C_MAX_RETRIES         5
#define I2C_RETRY_DELAY_MS      10

/* PCA9548A I2C Multiplexer */
#define PCA9548A_ADDRESS        (0x70 << 1)
#define PCA9548A_CHANNEL_BHI360 0

/* BHI360 I2C Address - auto-detected at startup */
#define BHI360_I2C_ADDR_LOW     (0x28 << 1)
#define BHI360_I2C_ADDR_HIGH    (0x29 << 1)

/* BHI360 Registers for firmware check */
/* BHY2_REG_BOOT_STATUS and BHY2_REG_CHIP_STATUS are defined in bhy2_defs.h (included via common.h).
 * Do NOT redefine here — the SDK value (0x25) is correct for boot status reads. */
#define BHY2_BOOT_STATUS_HOST_FW_LOADED  0x01

/*============================================================================
 *                      I2C SPEED PROFILES
 *============================================================================*/

typedef struct {
	uint32_t timing;
	uint8_t digital_filter;
	const char *name;
	uint16_t speed_khz;
} i2c_speed_profile_t;

#define I2C_NUM_PROFILES  4

static const i2c_speed_profile_t i2c_profiles[I2C_NUM_PROFILES] = {
	{ 0x30909DEC,  4, "100 kHz", 100 },
	{ 0x30C03FBF,  6,  "50 kHz",  50 },
	{ 0x30D03DBF, 12,  "25 kHz",  25 },
	{ 0xF0FFFFFF, 15,  "10 kHz",  10 },
};

#define I2C_PROFILE_100K    0
#define I2C_PROFILE_50K     1
#define I2C_PROFILE_25K     2
#define I2C_PROFILE_10K     3
#define I2C_PROFILE_INIT    I2C_PROFILE_25K

/*============================================================================
 *                      AUTO-FALLBACK SETTINGS
 *============================================================================*/

#define FALLBACK_ERROR_THRESHOLD    10
#define UPSHIFT_SUCCESS_THRESHOLD   5000
#define SPEED_CHANGE_COOLDOWN_MS    5000
#define SPEED_TEST_COUNT            20

/*============================================================================
 *                      FIRMWARE INTEGRITY CHECK
 *============================================================================*/
#define FW_EXPECTED_CRC         0x9822CB30
#define FW_EXPECTED_SIZE        148136

/*============================================================================
 *                      DATA TIMEOUT
 *============================================================================*/
/* If no valid sensor data for this long, trigger recovery
 * NOTE: Must be > IMU_WARMUP_IGNORE_MS (3000ms) — the warmup gate suppresses
 * all recovery checks for 3s after boot/recovery. If DATA_TIMEOUT_MS < 3000,
 * the timeout fires the instant warmup ends even on a healthy boot, triggering
 * a recovery → bosch_imu_setup() → watchdog starvation → reset loop. */
#define DATA_TIMEOUT_MS         5000


/* ============================================================
 *              FSR402 PRESSURE SENSOR CONFIG  (v3.0)
 *
 *  Hardware: 6x FSR402 in PARALLEL, 20kΩ pull-down to GND, PA0
 *  Measured voltage range:
 *    0.60 V  →  no touch  (6x FSR open, parallel ~90kΩ combined)
 *    2.80 V  →  full press (max 20 N output)
 *  ADC counts (12-bit, 3.3V ref):
 *    ~744   no touch
 *    ~3475  full press
 *
 *  Force mapping:
 *    Uses a power-law curve fitted to measured V→N data.
 *    v_norm = (v - V_TOUCH_LOW) / (V_TOUCH_HIGH - V_TOUCH_LOW)
 *    force  = FSR_MAX_NEWTON * pow(v_norm, FSR_CURVE_GAMMA)
 *    Gamma = 1.8 gives a slightly progressive curve matching
 *    FSR402 characteristic (fast rise at low force, slower at high).
 * ============================================================ */

#define FSR_VREF            3.3f
#define FSR_RFIXED          20000.0f    /* 20kΩ pull-down (6x FSR402 parallel) */
#define FSR_AVG_WIN         16          /* 16-sample rolling avg = 80 ms window */
#define FSR_SAMPLE_MS       5           /* ADC sample every 5 ms (200 Hz)       */
#define FSR_TX_MS           50          /* Transmit JSON every 50 ms (20 Hz)     */
#define FSR_QUAT_GUARD_MS   6           /* Skip FSR TX if QUAT sent within 6 ms (covers ~5.8ms actual TX time at 115200 baud) */

/* Voltage thresholds — tuned to measured 0.60 V–2.80 V range */
#define FSR_V_TOUCH_LOW     0.55f       /* Below this → no contact (returns 0 N) */
#define FSR_V_SATURATED     2.85f       /* Above this → clamped to max force      */
#define FSR_MAX_NEWTON      20.0f       /* Maximum output force in Newtons        */
#define FSR_CURVE_GAMMA     1.8f        /* Power-law exponent for V→N mapping     */

/* FSR state machine states */
typedef enum {
    FSR_STATE_IDLE        = 0,   /* No contact, voltage below touch threshold  */
    FSR_STATE_ACTIVE      = 1,   /* Contact detected, computing force           */
    FSR_STATE_SATURATED   = 2,   /* Voltage above saturation threshold          */
    FSR_STATE_CALIBRATING = 3,   /* Collecting zero-offset samples              */
    FSR_STATE_ERROR       = 4,   /* ADC conversion failed                       */
} FSR_State_t;

//============================================================================

/* Quaternion validation */
#define QUAT_MAG_MIN            0.98f
#define QUAT_MAG_MAX            1.02f

/* Fault recovery
 * FIX: QUAT_STUCK_LIMIT raised 20→500.  At ~100 Hz loop rate, 20 iterations
 *      is only 200 ms — the sensor needs a few seconds to produce first FIFO
 *      data after setup, so 20 triggered instant false recoveries every boot.
 * FIX: IMU_WARMUP_IGNORE_MS raised 500→3000 for the same reason. */
#define QUAT_EPSILON           0.00001f
#define QUAT_STUCK_LIMIT       500
#define IMU_RECOVERY_DELAY_MS  100
#define IMU_WARMUP_IGNORE_MS   3000
#define IMU_INIT_MAX_RETRIES    3

custom_printf_prt my_printf;

#define UNITY_DATA_FORMAT       1
#define CONVERT_TO_UNITY_COORDS 1

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* Fault detection
 * FIX: last_qw = 1.0f matches bosch_imu.c initial quat_w.
 *      last_qw = 0 caused a false delta on the first comparison → instant recovery. */
static float last_qw = 1.0f, last_qx = 0.0f, last_qy = 0.0f, last_qz = 0.0f;
static uint8_t quat_stuck_count = 0;
static uint32_t last_recovery_time = 0;
static uint8_t imu_recovering = 0;

/* ============================================================
 *              FSR402 STATE VARIABLES
 * ============================================================ */

static FSR_State_t fsr_state           = FSR_STATE_IDLE;
static float   fsr_last_good_force     = 0.0f;  /* last valid reading, used on ERROR */
static float   fsr_avg_buf[FSR_AVG_WIN] = {0};
static uint8_t fsr_avg_i                = 0;
static float   fsr_offset               = 0.0f;
static uint8_t fsr_calibrated           = 0;
static float   fsr_last_raw             = 0.0f;  /* last single sample (for JSON "raw" field) */
static uint32_t fsr_last_adc            = 0;     /* last raw ADC count (for diagnostic JSON "adc" field) */

/* UART RX command parsing */
static char    fsr_rxbuf[16] = {0};
static uint8_t fsr_rxi   = 0;
static volatile uint8_t fsr_calib_flag = 0;
static volatile uint8_t fsr_reset_flag = 0;

/* Timing */
static uint32_t fsr_last_sample_time = 0;
static uint32_t fsr_last_tx_time     = 0;

/* ============================================================
 *              BHI360 STATE VARIABLES
 * ============================================================ */

/* FIX: init to match bosch_imu.c quat_w=1.0/others=0.0 so first comparison

/* PCA9548A state tracking */
static uint8_t pca9548a_current_channel = 0xFF;
static uint8_t pca9548a_initialized = 0;

/* I2C error statistics */
static uint32_t i2c_retry_count = 0;
static uint32_t i2c_total_errors = 0;
static uint32_t i2c_bus_clear_count = 0;
static uint32_t recovery_count = 0;

/* I2C speed management */
static uint8_t current_speed_profile = I2C_PROFILE_INIT;
static uint8_t streaming_speed_profile = I2C_PROFILE_INIT;
static uint32_t consecutive_errors = 0;
static uint32_t consecutive_successes = 0;
static uint32_t last_speed_change_time = 0;
static uint32_t speed_downshift_count = 0;
static uint32_t speed_upshift_count = 0;

/* Firmware persistence tracking */
static uint8_t firmware_already_loaded = 0;
static uint32_t firmware_upload_count = 0;
static uint32_t firmware_skip_count = 0;

/* Data flow monitoring */
static uint32_t last_valid_data_time = 0;
uint8_t rx_byte;
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
IWDG_HandleTypeDef hiwdg;
TIM_HandleTypeDef htim7;
UART_HandleTypeDef huart2;
ADC_HandleTypeDef  hadc1;

/* USER CODE BEGIN PV */
volatile uint8_t imu_io_error = 0;
uint64_t TIM7_ITs = 0;
uint64_t last_result = 0;
uint32_t last_tx_time = 0;

uint32_t packet_count = 0;
uint32_t error_count = 0;

uint8_t sensor_reports = 0;

static uint16_t bhi360_i2c_address = BHI360_I2C_ADDR_LOW;

extern float quat_x, quat_y, quat_z, quat_w;
extern float acc_x, acc_y, acc_z;
extern float gyr_x, gyr_y, gyr_z;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C1_Init_WithProfile(uint8_t profile_idx);
static void MX_TIM7_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_IWDG_Init(void);
static void MX_ADC1_Init(void);

/* USER CODE BEGIN PFP */
int UART2_printf(const char *format, ...);
void SendIMUData(void);
uint8_t ValidateQuaternion(float w, float x, float y, float z);
static void BHI360_Recover(void);
static uint8_t Quaternion_Is_Stuck(void);

/* PCA9548A functions */
static HAL_StatusTypeDef PCA9548A_Init(void);
static HAL_StatusTypeDef PCA9548A_SelectChannel(uint8_t channel);
static HAL_StatusTypeDef PCA9548A_DisableAll(void);
static void PCA9548A_InvalidateCache(void);

/* I2C helpers */
static HAL_StatusTypeDef I2C_ReadWithRetry(uint16_t dev_addr, uint8_t reg_addr,
											uint8_t *data, uint16_t length);
static HAL_StatusTypeDef I2C_WriteWithRetry(uint16_t dev_addr, uint8_t reg_addr,
											 uint8_t *data, uint16_t length);
static void I2C_Bus_Clear(void);
static void I2C_ResetState(void);
static void I2C_ScanBus(void);

/* Speed management */
static void I2C_SwitchSpeed(uint8_t profile_idx);
static uint8_t I2C_NegotiateSpeed(void);
static void I2C_AutoFallback_Success(void);
static void I2C_AutoFallback_Error(void);

/* BHI360 functions */
static uint8_t I2C_DetectBHI360(void);
static uint8_t BHI360_CheckFirmwareLoaded(void);
static void BHI360_HardReset(void);

/* Firmware integrity */
static uint8_t FW_VerifyIntegrity(void);

/* FSR pressure sensor functions */
static float FSR_ReadRaw(void);
static void  FSR_PushSample(float val);
static float FSR_GetAverage(void);
static void  FSR_Calibrate(void);
static void  FSR_ParseCmd(const char *cmd);
static void  FSR_Update(void);


/* Watchdog feed - call during any operation that takes >1 second */
static inline void WDG_Feed(void) { HAL_IWDG_Refresh(&hiwdg); }

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/*============================================================================
 *                      FIRMWARE INTEGRITY CHECK
 *============================================================================*/

static uint32_t SW_CRC32(const uint8_t *data, uint32_t length)
{
	uint32_t crc = 0xFFFFFFFF;

	for (uint32_t i = 0; i < length; i++)
	{
		crc ^= data[i];
		for (int bit = 0; bit < 8; bit++)
		{
			if (crc & 1)
				crc = (crc >> 1) ^ 0xEDB88320;
			else
				crc >>= 1;
		}

		/* Feed watchdog every 32KB during CRC (~15ms total for 148KB) */
		if ((i & 0x7FFF) == 0)
			WDG_Feed();
	}

	return crc ^ 0xFFFFFFFF;
}

static uint8_t FW_VerifyIntegrity(void)
{
	my_printf("Checking firmware integrity...\r\n");

	if (bhi360_firmware_image[0] != 0x2B ||
		bhi360_firmware_image[1] != 0x66 ||
		bhi360_firmware_image[2] != 0x00 ||
		bhi360_firmware_image[3] != 0x00)
	{
		my_printf("  FAIL: Header mismatch\r\n");
		return 0;
	}

	uint32_t crc = SW_CRC32(bhi360_firmware_image, FW_EXPECTED_SIZE);

	my_printf("  CRC: 0x%08lX (expect 0x%08lX) ",
			  (unsigned long)crc, (unsigned long)FW_EXPECTED_CRC);

	if (crc != FW_EXPECTED_CRC)
	{
		my_printf("FAIL!\r\n");
		return 0;
	}

	my_printf("OK\r\n");
	return 1;
}

/*============================================================================
 *                      BHI360 FIRMWARE CHECK
 *============================================================================*/

static uint8_t BHI360_CheckFirmwareLoaded(void)
{
	uint8_t boot_status = 0;
	HAL_StatusTypeDef status;

	my_printf("Checking if firmware already loaded...\r\n");

	status = I2C_ReadWithRetry(bhi360_i2c_address,
							   BHY2_REG_BOOT_STATUS,
							   &boot_status,
							   1);

	if (status != HAL_OK)
	{
		my_printf("  Cannot read boot status (BHI360 may need reset)\r\n");
		return 0;
	}

	my_printf("  Boot status: 0x%02X\r\n", boot_status);

	if (boot_status & BHY2_BOOT_STATUS_HOST_FW_LOADED)
	{
		my_printf("  Firmware ALREADY LOADED - skipping upload!\r\n");
		firmware_already_loaded = 1;
		firmware_skip_count++;
		return 1;
	}

	my_printf("  Firmware NOT loaded - will upload\r\n");
	return 0;
}

static void BHI360_HardReset(void)
{
	my_printf("Hard reset BHI360...\r\n");
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_10, GPIO_PIN_RESET);
	HAL_Delay(100);
	WDG_Feed();
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_10, GPIO_PIN_SET);
	HAL_Delay(1000);
	WDG_Feed();
	my_printf("Hard reset complete\r\n");

	firmware_already_loaded = 0;
}

/*============================================================================
 *                      I2C SPEED MANAGEMENT
 *============================================================================*/

static void I2C_SwitchSpeed(uint8_t profile_idx)
{
	if (profile_idx >= I2C_NUM_PROFILES)
		profile_idx = I2C_PROFILE_10K;

	if (profile_idx == current_speed_profile)
		return;

	my_printf("I2C speed: %s -> %s\r\n",
			  i2c_profiles[current_speed_profile].name,
			  i2c_profiles[profile_idx].name);

	current_speed_profile = profile_idx;

	HAL_I2C_DeInit(&hi2c1);
	MX_I2C1_Init_WithProfile(profile_idx);

	PCA9548A_InvalidateCache();
	PCA9548A_SelectChannel(PCA9548A_CHANNEL_BHI360);

	consecutive_errors = 0;
	consecutive_successes = 0;
	last_speed_change_time = HAL_GetTick();
}

static uint8_t I2C_TestSpeed(uint8_t profile_idx)
{
	uint8_t success_count = 0;
	uint8_t dummy_data[2];
	HAL_StatusTypeDef status;

	uint8_t saved_profile = current_speed_profile;
	I2C_SwitchSpeed(profile_idx);

	HAL_Delay(10);

	for (int i = 0; i < SPEED_TEST_COUNT; i++)
	{
		WDG_Feed();

		I2C_ResetState();
		PCA9548A_InvalidateCache();

		if (PCA9548A_SelectChannel(PCA9548A_CHANNEL_BHI360) != HAL_OK)
		{
			continue;
		}

		status = HAL_I2C_Mem_Read(&hi2c1,
								   bhi360_i2c_address,
								   0x1C,
								   I2C_MEMADD_SIZE_8BIT,
								   dummy_data,
								   1,
								   I2C_TIMEOUT_MS);

		if (status == HAL_OK)
		{
			success_count++;
		}
		else
		{
			I2C_ResetState();
		}

		HAL_Delay(5);
	}

	my_printf("  %s: %d/%d OK\r\n",
			  i2c_profiles[profile_idx].name,
			  success_count, SPEED_TEST_COUNT);

	if (success_count < SPEED_TEST_COUNT)
	{
		I2C_SwitchSpeed(saved_profile);
	}

	return success_count;
}

static uint8_t I2C_NegotiateSpeed(void)
{
	my_printf("\r\n========================================\r\n");
	my_printf("  I2C Speed Negotiation\r\n");
	my_printf("========================================\r\n");

	for (uint8_t p = 0; p < I2C_NUM_PROFILES; p++)
	{
		uint8_t successes = I2C_TestSpeed(p);

		if (successes == SPEED_TEST_COUNT)
		{
			my_printf(">> Selected: %s (%d/%d passed)\r\n",
					  i2c_profiles[p].name,
					  successes, SPEED_TEST_COUNT);
			my_printf("========================================\r\n\r\n");

			streaming_speed_profile = p;
			I2C_SwitchSpeed(p);
			return p;
		}
	}

	my_printf(">> Fallback: 10 kHz (all speeds had errors)\r\n");
	my_printf("========================================\r\n\r\n");

	streaming_speed_profile = I2C_PROFILE_10K;
	I2C_SwitchSpeed(I2C_PROFILE_10K);
	return I2C_PROFILE_10K;
}

static void I2C_AutoFallback_Success(void)
{
	consecutive_errors = 0;
	consecutive_successes++;

	if (current_speed_profile > streaming_speed_profile &&
		consecutive_successes >= UPSHIFT_SUCCESS_THRESHOLD &&
		(HAL_GetTick() - last_speed_change_time) > SPEED_CHANGE_COOLDOWN_MS)
	{
		uint8_t target = current_speed_profile - 1;

		if (target < streaming_speed_profile)
			target = streaming_speed_profile;

		my_printf("[UPSHIFT] Attempting %s (stable for %lu cycles)\r\n",
				  i2c_profiles[target].name, consecutive_successes);

		I2C_SwitchSpeed(target);
		speed_upshift_count++;
	}
}

static void I2C_AutoFallback_Error(void)
{
	consecutive_successes = 0;
	consecutive_errors++;

	if (consecutive_errors >= FALLBACK_ERROR_THRESHOLD &&
		current_speed_profile < I2C_PROFILE_10K &&
		(HAL_GetTick() - last_speed_change_time) > SPEED_CHANGE_COOLDOWN_MS)
	{
		uint8_t target = current_speed_profile + 1;

		my_printf("[FALLBACK] %s -> %s (errors: %lu)\r\n",
				  i2c_profiles[current_speed_profile].name,
				  i2c_profiles[target].name,
				  consecutive_errors);

		I2C_SwitchSpeed(target);
		speed_downshift_count++;
	}
}

/*============================================================================
 *                      I2C STATE MANAGEMENT
 *============================================================================*/

static void I2C_ResetState(void)
{
	__HAL_I2C_CLEAR_FLAG(&hi2c1, I2C_FLAG_AF | I2C_FLAG_BERR |
								  I2C_FLAG_ARLO | I2C_FLAG_OVR);

	if (hi2c1.State != HAL_I2C_STATE_READY)
	{
		hi2c1.State = HAL_I2C_STATE_READY;
		hi2c1.Mode = HAL_I2C_MODE_NONE;
		__HAL_UNLOCK(&hi2c1);
	}
}

static void I2C_ScanBus(void)
{
	HAL_StatusTypeDef status;
	uint8_t found = 0;

	my_printf("I2C bus scan:\r\n");

	for (uint8_t addr = 0x08; addr < 0x78; addr++)
	{
		WDG_Feed();
		status = HAL_I2C_IsDeviceReady(&hi2c1, (addr << 1), 2, 100);
		if (status == HAL_OK)
		{
			my_printf("  Device found at 0x%02X", addr);
			if (addr == 0x70) my_printf(" (PCA9548A)");
			if (addr == 0x28 || addr == 0x29) my_printf(" (BHI360)");
			my_printf("\r\n");
			found++;
		}
		I2C_ResetState();
	}

	if (found == 0)
		my_printf("  No devices found!\r\n");
	else
		my_printf("  %d device(s) found\r\n", found);
}

/*============================================================================
 *                      BHI360 ADDRESS AUTO-DETECTION
 *============================================================================*/

static uint8_t I2C_DetectBHI360(void)
{
	HAL_StatusTypeDef status;

	I2C_ResetState();
	status = HAL_I2C_IsDeviceReady(&hi2c1, BHI360_I2C_ADDR_LOW, 2, 100);
	if (status == HAL_OK)
	{
		bhi360_i2c_address = BHI360_I2C_ADDR_LOW;
		my_printf("BHI360 detected at 0x28 (SDO=LOW)\r\n");
		return 1;
	}
	I2C_ResetState();

	status = HAL_I2C_IsDeviceReady(&hi2c1, BHI360_I2C_ADDR_HIGH, 2, 100);
	if (status == HAL_OK)
	{
		bhi360_i2c_address = BHI360_I2C_ADDR_HIGH;
		my_printf("BHI360 detected at 0x29 (SDO=HIGH)\r\n");
		return 1;
	}
	I2C_ResetState();

	my_printf("ERROR: BHI360 not found at 0x28 or 0x29!\r\n");
	return 0;
}

/*============================================================================
 *                      PCA9548A MULTIPLEXER FUNCTIONS
 *============================================================================*/

static void PCA9548A_InvalidateCache(void)
{
	pca9548a_current_channel = 0xFF;
}

static HAL_StatusTypeDef PCA9548A_Init(void)
{
	HAL_StatusTypeDef status;

	my_printf("Initializing PCA9548A multiplexer...\r\n");

	status = PCA9548A_DisableAll();
	if (status != HAL_OK)
	{
		my_printf("ERROR: PCA9548A not responding!\r\n");
		return status;
	}

	HAL_Delay(10);

	status = PCA9548A_SelectChannel(PCA9548A_CHANNEL_BHI360);
	if (status != HAL_OK)
	{
		my_printf("ERROR: Failed to select channel %d\r\n", PCA9548A_CHANNEL_BHI360);
		return status;
	}

	pca9548a_initialized = 1;
	my_printf("PCA9548A initialized, channel %d selected\r\n", PCA9548A_CHANNEL_BHI360);

	return HAL_OK;
}

static HAL_StatusTypeDef PCA9548A_SelectChannel(uint8_t channel)
{
	HAL_StatusTypeDef status;
	uint8_t control_byte;

	if (channel > 7)
		return HAL_ERROR;

	if (pca9548a_current_channel == channel)
		return HAL_OK;

	control_byte = (1 << channel);

	for (int retry = 0; retry < I2C_MAX_RETRIES; retry++)
	{
		I2C_ResetState();

		status = HAL_I2C_Master_Transmit(&hi2c1,
										  PCA9548A_ADDRESS,
										  &control_byte,
										  1,
										  I2C_TIMEOUT_MS);
		if (status == HAL_OK)
		{
			pca9548a_current_channel = channel;
			return HAL_OK;
		}

		i2c_retry_count++;
		I2C_ResetState();
		HAL_Delay(I2C_RETRY_DELAY_MS);
	}

	i2c_total_errors++;
	return status;
}

static HAL_StatusTypeDef PCA9548A_DisableAll(void)
{
	HAL_StatusTypeDef status;
	uint8_t control_byte = 0x00;

	for (int retry = 0; retry < I2C_MAX_RETRIES; retry++)
	{
		I2C_ResetState();

		status = HAL_I2C_Master_Transmit(&hi2c1,
										  PCA9548A_ADDRESS,
										  &control_byte,
										  1,
										  I2C_TIMEOUT_MS);
		if (status == HAL_OK)
		{
			pca9548a_current_channel = 0xFF;
			return HAL_OK;
		}

		HAL_Delay(I2C_RETRY_DELAY_MS);
	}

	return status;
}

/*============================================================================
 *                      I2C HELPER FUNCTIONS WITH RETRY
 *============================================================================*/

static HAL_StatusTypeDef I2C_ReadWithRetry(uint16_t dev_addr, uint8_t reg_addr,
											uint8_t *data, uint16_t length)
{
	HAL_StatusTypeDef status;

	for (int retry = 0; retry < I2C_MAX_RETRIES; retry++)
	{
		if (PCA9548A_SelectChannel(PCA9548A_CHANNEL_BHI360) != HAL_OK)
		{
			PCA9548A_InvalidateCache();
			I2C_ResetState();
			HAL_Delay(I2C_RETRY_DELAY_MS);
			continue;
		}

		status = HAL_I2C_Mem_Read(&hi2c1,
								   dev_addr,
								   reg_addr,
								   I2C_MEMADD_SIZE_8BIT,
								   data,
								   length,
								   I2C_TIMEOUT_MS);

		if (status == HAL_OK)
		{
			I2C_AutoFallback_Success();
			return HAL_OK;
		}

		i2c_retry_count++;
		I2C_ResetState();
		PCA9548A_InvalidateCache();
		HAL_Delay(I2C_RETRY_DELAY_MS);

		if (retry == I2C_MAX_RETRIES - 1)
		{
			I2C_Bus_Clear();
			HAL_Delay(100);
		}
	}

	i2c_total_errors++;
	I2C_AutoFallback_Error();
	return status;
}

static HAL_StatusTypeDef I2C_WriteWithRetry(uint16_t dev_addr, uint8_t reg_addr,
											 uint8_t *data, uint16_t length)
{
	HAL_StatusTypeDef status;

	uint32_t timeout = (length > 128) ? I2C_FW_TIMEOUT_MS : I2C_TIMEOUT_MS;
	uint32_t retry_delay = (length > 128) ? (I2C_RETRY_DELAY_MS * 2) : I2C_RETRY_DELAY_MS;

	for (int retry = 0; retry < I2C_MAX_RETRIES; retry++)
	{
		if (PCA9548A_SelectChannel(PCA9548A_CHANNEL_BHI360) != HAL_OK)
		{
			PCA9548A_InvalidateCache();
			I2C_ResetState();
			HAL_Delay(retry_delay);
			continue;
		}

		status = HAL_I2C_Mem_Write(&hi2c1,
									dev_addr,
									reg_addr,
									I2C_MEMADD_SIZE_8BIT,
									data,
									length,
									timeout);

		if (status == HAL_OK)
		{
			I2C_AutoFallback_Success();
			return HAL_OK;
		}

		i2c_retry_count++;
		I2C_ResetState();
		PCA9548A_InvalidateCache();
		HAL_Delay(retry_delay);

		if (retry == I2C_MAX_RETRIES - 1)
		{
			I2C_Bus_Clear();
			HAL_Delay(100);
		}
	}

	i2c_total_errors++;
	I2C_AutoFallback_Error();
	return status;
}

/* ============================================================
 *              FSR PRESSURE SENSOR FUNCTIONS
 * ============================================================ */

/**
 * @brief Single ADC read → voltage → resistance → force (Newtons).
 *
 * HARDWARE REQUIRED on PA0:
 *   3.3V ──[FSR402]── PA0 ──[4.7kΩ]── GND
 *
 * If the 4.7kΩ pull-down is missing, PA0 floats near VDD and always
 * reads 80N. Check hardware first if you see constant 80N output.
 *
 * Voltage thresholds:
 *   v < 0.10V  → no touch / open FSR
 *   v > 3.10V  → fully saturated (note: full press with 4.7kΩ gives ~3.26V)
 */
static float FSR_ReadRaw(void)
{
    /* ── ADC conversion ─────────────────────────────────────────────────── */
    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 10) != HAL_OK)
    {
        HAL_ADC_Stop(&hadc1);
        fsr_state = FSR_STATE_ERROR;
        return fsr_last_good_force;   /* return last known-good value on fault */
    }
    uint32_t raw = HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);

    /* Store raw ADC count for diagnostic JSON field */
    fsr_last_adc = raw;

    float v = ((float)raw * FSR_VREF) / 4095.0f;

    /* ── State machine ──────────────────────────────────────────────────── */

    /* IDLE: no contact — voltage below touch threshold (pull-down holds <0.55V) */
    if (v < FSR_V_TOUCH_LOW)
    {
        fsr_state = FSR_STATE_IDLE;
        fsr_last_good_force = 0.0f;
        return 0.0f;
    }

    /* SATURATED: above 2.85V — clamp to max force */
    if (v >= FSR_V_SATURATED)
    {
        fsr_state = FSR_STATE_SATURATED;
        fsr_last_good_force = FSR_MAX_NEWTON;
        return FSR_MAX_NEWTON;
    }

    /* ACTIVE: map voltage to force via power-law curve
     *
     *   v_norm ∈ [0.0, 1.0]  where 0.0 = FSR_V_TOUCH_LOW, 1.0 = FSR_V_SATURATED
     *   force  = FSR_MAX_NEWTON × v_norm ^ FSR_CURVE_GAMMA
     *
     *   Gamma = 1.8 matches the FSR402 progressive characteristic:
     *   the sensor is very sensitive at low force, less so at high force,
     *   so a gamma > 1 compresses the low end and spreads the high end.
     */
    fsr_state = FSR_STATE_ACTIVE;
    float v_norm = (v - FSR_V_TOUCH_LOW) / (FSR_V_SATURATED - FSR_V_TOUCH_LOW);
    if (v_norm < 0.0f) v_norm = 0.0f;
    if (v_norm > 1.0f) v_norm = 1.0f;
    float f = FSR_MAX_NEWTON * powf(v_norm, FSR_CURVE_GAMMA);
    if (f < 0.0f) f = 0.0f;
    if (f > FSR_MAX_NEWTON) f = FSR_MAX_NEWTON;
    fsr_last_good_force = f;
    return f;
}

/**
 * @brief Push one sample into the rolling average; also records the last raw value.
 */
static void FSR_PushSample(float val)
{
    fsr_last_raw           = val;   /* FIX: store so 'raw' JSON field needs no extra ADC read */
    fsr_avg_buf[fsr_avg_i] = val;
    fsr_avg_i = (fsr_avg_i + 1) % FSR_AVG_WIN;
}

/**
 * @brief Read the current rolling average without taking a new sample.
 */
static float FSR_GetAverage(void)
{
    float s = 0.0f;
    for (int i = 0; i < FSR_AVG_WIN; i++) s += fsr_avg_buf[i];
    return s / FSR_AVG_WIN;
}

/**
 * @brief Collect FSR_AVG_WIN samples and store mean as zero offset.
 */
static void FSR_Calibrate(void)
{
    char msg[80];
    snprintf(msg, sizeof(msg), "{\"fsr_status\":\"calibrating\"}\r\n");
    fsr_state = FSR_STATE_CALIBRATING;
    HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), UART_TX_TIMEOUT_MS);

    WDG_Feed();
    HAL_Delay(300);
    WDG_Feed();

    /* Clear averaging buffer */
    for (int i = 0; i < FSR_AVG_WIN; i++) fsr_avg_buf[i] = 0.0f;
    fsr_avg_i = 0;

    float sum = 0.0f;
    for (int i = 0; i < FSR_AVG_WIN; i++)
    {
        sum += FSR_ReadRaw();
        HAL_Delay(FSR_SAMPLE_MS);
        if ((i & 0x03) == 0) WDG_Feed();   /* feed every 4 samples (~20ms) */
    }

    fsr_offset     = sum / (float)FSR_AVG_WIN;
    fsr_calibrated = 1;
    fsr_state = FSR_STATE_IDLE;

    snprintf(msg, sizeof(msg),
             "{\"fsr_status\":\"calib_done\",\"offset\":%.3f}\r\n",
             fsr_offset);
    WDG_Feed();
    HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), UART_TX_TIMEOUT_MS);
}

/**
 * @brief Parse UART command for force sensor ("CALIB" or "RESET").
 */
static void FSR_ParseCmd(const char *cmd)
{
    if (strcmp(cmd, "CALIB") == 0) { fsr_calib_flag = 1; return; }
    if (strcmp(cmd, "RESET") == 0) { fsr_reset_flag = 1; return; }
}

/**
 * @brief Called every main loop iteration.
 *        Samples ADC at FSR_SAMPLE_MS, transmits JSON at FSR_TX_MS.
 *
 * FIX: The "raw" field in the JSON is now the most recent single-sample
 *      reading taken during the same TX window — no extra ADC call.
 */
static void FSR_Update(void)
{
    uint32_t now = HAL_GetTick();

    /* Handle pending calibration commands */
    if (fsr_calib_flag) { fsr_calib_flag = 0; FSR_Calibrate(); return; }

    if (fsr_reset_flag)
    {
        fsr_reset_flag = 0;
        fsr_offset     = 0.0f;
        fsr_calibrated = 0;
        for (int i = 0; i < FSR_AVG_WIN; i++) fsr_avg_buf[i] = 0.0f;
        fsr_avg_i = 0;
        const char *msg = "{\"fsr_status\":\"reset_done\"}\r\n";
        HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), UART_TX_TIMEOUT_MS);
        return;
    }

    /* Sample ADC at FSR_SAMPLE_MS rate — push into rolling average */
    if ((now - fsr_last_sample_time) >= FSR_SAMPLE_MS)
    {
        fsr_last_sample_time = now;
        FSR_PushSample(FSR_ReadRaw());
    }

    /* Transmit JSON at FSR_TX_MS rate
     *
     * FIX v4.0: UART COLLISION GUARD
     * --------------------------------
     * Guard: if a QUAT was sent within FSR_QUAT_GUARD_MS (6 ms), defer this
     * FSR TX and reset fsr_last_tx_time so the 50 ms window restarts cleanly.
     * Without the reset, the outer (now - fsr_last_tx_time >= 50ms) check would
     * keep passing every iteration and permanently spin on the guard — FSR TX
     * would never fire because there is always a QUAT within 10 ms at 100 Hz.
     *
     * Also check UART ready before transmitting — same pattern as SendIMUData().
     * Never transmit if UART is busy; skip this window rather than block. */
    if ((now - fsr_last_tx_time) >= FSR_TX_MS)
    {
        /* Skip if QUAT was transmitted too recently — defer to next window */
        if ((now - last_tx_time) < FSR_QUAT_GUARD_MS)
        {
            fsr_last_tx_time = now;   /* Reset window — retry in 50 ms, offset from QUAT */
            return;
        }

        /* Skip if UART still busy — never block, never partially transmit */
        if (huart2.gState != HAL_UART_STATE_READY)
        {
            fsr_last_tx_time = now;
            return;
        }

        fsr_last_tx_time = now;

        float filt = FSR_GetAverage();
        float cal = filt - fsr_offset;
        if (cal < 0.0f) cal = 0.0f;

        char msg[96];
        /* Include state code: 0=IDLE 1=ACTIVE 2=SATURATED 3=CALIBRATING 4=ERROR */
        snprintf(msg, sizeof(msg),
                 "{\"f\":%.2f,\"raw\":%.2f,\"cal\":%d,\"adc\":%lu,\"st\":%d}\r\n",
                 cal, fsr_last_raw, fsr_calibrated,
                 (unsigned long)fsr_last_adc, (int)fsr_state);

        WDG_Feed();
        HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), UART_TX_TIMEOUT_MS);
    }
}

/*============================================================================
 *                      QUATERNION FUNCTIONS
 *============================================================================*/

uint8_t ValidateQuaternion(float w, float x, float y, float z)
{
	if (w != w || x != x || y != y || z != z)
		return 0;

	float mag_sq = w * w + x * x + y * y + z * z;
	if (mag_sq < QUAT_MAG_MIN || mag_sq > QUAT_MAG_MAX)
		return 0;

	return 1;
}

void SendIMUData(void)
{
	uint32_t now = HAL_GetTick();

	if ((now - last_tx_time) < DATA_RATE_MS)
		return;

	if (!ValidateQuaternion(quat_w, quat_x, quat_y, quat_z))
	{
		error_count++;
		return;
	}

    /* Build packet with RAW sensor data
     *
     * Format: <QUAT,w,x,y,z,ax,ay,az,gx,gy,gz>
     *
     * Quaternion: 6 decimal places for sub-degree precision
     * Accelerometer: 4 decimal places (m/s²)
     * Gyroscope: 2 decimal places (deg/s) - critical for angle tracking
     */
    char buffer[128];
    int len = snprintf(buffer, sizeof(buffer),
                       "<QUAT,%.6f,%.6f,%.6f,%.6f,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f>\n",
                       quat_w, quat_x, quat_y, quat_z,
                       acc_x, acc_y, acc_z,
                       gyr_x, gyr_y, gyr_z);

	if (len < 0 || len >= (int)sizeof(buffer))
	{
		error_count++;
		return;
	}

	/* FIX v4.0: Check UART ready BEFORE transmitting — never allow a partial send.
	 *
	 * The previous 1ms timeout approach let HAL_UART_Transmit() start sending and
	 * then abort mid-packet when the timeout expired. This produced truncated frames
	 * like "<QUAT,0.749939,-0.35" with no closing ">", which the Unity character
	 * parser never resolves — inQuat stays true, next packet bytes are appended,
	 * buffer fills with garbage, orientation is never received.
	 *
	 * Correct approach: if UART is busy, skip the ENTIRE packet (invisible at 100 Hz).
	 * If UART is ready, transmit with full timeout — it will complete without blocking
	 * because the TX FIFO can accept the ~70 byte packet immediately. */
	if (huart2.gState != HAL_UART_STATE_READY)
	{
		last_tx_time = now;   /* rate-limit so we don't spin */
		error_count++;
		return;
	}

	HAL_StatusTypeDef status = HAL_UART_Transmit(&huart2,
												  (uint8_t *)buffer,
												  (uint16_t)len,
												  UART_TX_TIMEOUT_MS);  /* 50ms — UART confirmed ready, won't block */

	if (status == HAL_OK)
	{
		last_tx_time = now;
		packet_count++;
	}
	else
	{
		last_tx_time = now;
		error_count++;
	}
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  */
int main(void)
{
	HAL_Init();
	SystemClock_Config();

	MX_GPIO_Init();
	MX_I2C1_Init();
	MX_TIM7_Init();
	MX_USART2_UART_Init();
	 MX_ADC1_Init();
	/* ADC self-calibration (must run after init, before first read) */
	HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);

	/* USER CODE BEGIN 2 */
	 HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
	my_printf = UART2_printf;

	my_printf("\r\n");
	my_printf("========================================\r\n");
	my_printf("  UltraSimXR PROBE v4.0 - PRODUCTION\r\n");
	my_printf("  BHI360 IMU + 6x FSR402 PARALLEL (20kΩ, 0-20N)\r\n");
	my_printf("  STM32G491 + PCA9548A\r\n");
	my_printf("========================================\r\n");
	my_printf("Init Speed: %s\r\n", i2c_profiles[I2C_PROFILE_INIT].name);
	my_printf("IMU Rate:   %d Hz\r\n", 1000 / DATA_RATE_MS);
	my_printf("Force Rate: %d Hz\r\n", 1000 / FSR_TX_MS);
	my_printf("Force Avg:  %d samples\r\n", FSR_AVG_WIN);
	my_printf("Baud Rate:  %d\r\n", UART_BAUD_RATE);
	my_printf("FW Mode:    Persistent (upload once)\r\n");
	my_printf("Watchdog:   ~4s (IWDG)\r\n");
	my_printf("========================================\r\n\r\n");

	/*====================================================================
	 * FIRMWARE INTEGRITY CHECK (before watchdog - CRC takes ~15ms)
	 *====================================================================*/
	if (!FW_VerifyIntegrity())
	{
		my_printf("\r\n!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!\r\n");
		my_printf("  FIRMWARE CORRUPTED - RE-FLASH STM32\r\n");
		my_printf("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!\r\n\r\n");

		while (1)
		{
			HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
			HAL_Delay(150);
		}
	}

	HAL_TIM_Base_Start_IT(&htim7);

	/*====================================================================
	 * PHASE 1: INIT AT 25 kHz
	 * NOTE: Watchdog is NOT running yet - firmware upload takes 10-15s
	 *       and the Bosch upload_firmware() has no watchdog feed points.
	 *       Watchdog will be enabled AFTER firmware is loaded.
	 *====================================================================*/
	my_printf("[PHASE 1] Initialization at %s\r\n\r\n", i2c_profiles[I2C_PROFILE_INIT].name);

	I2C_Bus_Clear();
	HAL_Delay(100);

	I2C_ScanBus();
	my_printf("\r\n");

	if (PCA9548A_Init() != HAL_OK)
	{
		my_printf("FATAL: PCA9548A init failed!\r\n");
		while (1)
		{
			HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
			HAL_Delay(200);
		}
	}

	HAL_Delay(100);

	if (!I2C_DetectBHI360())
	{
		my_printf("FATAL: BHI360 not detected!\r\n");
		while (1)
		{
			HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
			HAL_Delay(100);
		}
	}

	/*====================================================================
	 * CHECK IF FIRMWARE ALREADY LOADED
	 *====================================================================*/
	uint8_t need_firmware_upload = !BHI360_CheckFirmwareLoaded();

	if (need_firmware_upload)
	{
		BHI360_HardReset();

		PCA9548A_InvalidateCache();
		PCA9548A_SelectChannel(PCA9548A_CHANNEL_BHI360);
		HAL_Delay(50);

		if (!I2C_DetectBHI360())
		{
			my_printf("FATAL: BHI360 lost after reset!\r\n");
			while (1)
			{
				HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
				HAL_Delay(100);
			}
		}

		I2C_Bus_Clear();
		HAL_Delay(100);
		PCA9548A_InvalidateCache();
		PCA9548A_SelectChannel(PCA9548A_CHANNEL_BHI360);
		HAL_Delay(50);

		my_printf("Uploading firmware at %s...\r\n", i2c_profiles[I2C_PROFILE_INIT].name);
		my_printf("NOTE: Upload takes ~10-15 seconds at 25 kHz...\r\n\r\n");

		bosch_imu_setup();
		firmware_upload_count++;
		firmware_already_loaded = 1;

		my_printf("\r\nFirmware upload complete\r\n");
	}
	else
	{
		my_printf("Configuring sensors (firmware already loaded)...\r\n");
		bosch_imu_setup();
	}

	HAL_Delay(500);

	/*====================================================================
	 * ENABLE WATCHDOG (~4 second timeout)
	 * Started AFTER firmware upload so the 10-15 second upload doesn't
	 * trigger a watchdog reset. From here on, the main loop feeds it.
	 *====================================================================*/
	MX_IWDG_Init();
	my_printf("Watchdog enabled\r\n\r\n");

	/*====================================================================
	 * PHASE 2: SPEED NEGOTIATION
	 *====================================================================*/
	my_printf("\r\n[PHASE 2] Speed negotiation\r\n");
	uint8_t best_profile = I2C_NegotiateSpeed();
	WDG_Feed();
	my_printf("Streaming will use: %s\r\n\r\n", i2c_profiles[best_profile].name);

	/*====================================================================
	 * PHASE 3: STREAMING
	 *====================================================================*/
	my_printf("[PHASE 3] Streaming at %s\r\n\r\n",
			  i2c_profiles[current_speed_profile].name);

	my_printf("<READY,PROBE,V4.0-PRODUCTION+FSR,DUALSPEED,%s,FW_UPLOADS:%lu,FW_SKIPS:%lu>\r\n",
			  i2c_profiles[current_speed_profile].name,
			  firmware_upload_count,
			  firmware_skip_count);
	my_printf("\r\nStreaming IMU + Force data...\r\n\r\n");

	last_tx_time = HAL_GetTick();
	last_valid_data_time = HAL_GetTick();
	last_recovery_time   = HAL_GetTick();  /* FIX: arm warmup window from first boot */
	fsr_last_sample_time  = HAL_GetTick();
	fsr_last_tx_time      = HAL_GetTick();
	uint32_t last_stats_time = HAL_GetTick();

	/* USER CODE END 2 */

	/* Infinite loop */
	while (1)
	{
		/* Feed watchdog every iteration - main loop runs at ~100Hz */
		WDG_Feed();

		/* Force sensor — always runs regardless of IMU state */
		FSR_Update();

		/* Read sensor data from BHI360 FIFO */
		bosch_imu_run();

		/* Track data flow */
		if (sensor_reports & 0x01)
		{
			last_valid_data_time = HAL_GetTick();
		}

		/* ---- Startup / post-recovery warmup gate ----------------------------
		 * FIX: This check was previously AFTER the stuck/io_error/data_timeout
		 * checks.  On every boot, quat starts at 1,0,0,0 and the FIFO is empty
		 * for the first ~200-500 ms.  With the old order, Quaternion_Is_Stuck()
		 * fired after just 20 iterations (≈200 ms tight loop) → BHI360_Recover()
		 * → bosch_imu_setup() → watchdog starved → reset → endless boot loop.
		 * Now warmup is the FIRST gate: no recovery checks run until the sensor
		 * has had 3 seconds to produce real FIFO data.
		 *
		 * FIX v4.0: WDG_Feed() is called at loop top, but continue skips the
		 * rest of the loop body. At tight loop speed (~100Hz), 4 seconds of
		 * watchdog timeout is safe. Extra feed here is belt-and-suspenders for
		 * any future bosch_imu_run() that might block briefly during warmup. */
		if ((HAL_GetTick() - last_recovery_time) < IMU_WARMUP_IGNORE_MS)
		{
			WDG_Feed();
			continue;
		}

		/* Frozen quaternion detection */
		if (!imu_recovering && Quaternion_Is_Stuck())
		{
			my_printf("Quaternion stuck, recovering...\r\n");
			imu_io_error = 0;
			BHI360_Recover();
			last_valid_data_time = HAL_GetTick();
			continue;
		}

		/* I2C error recovery */
		if (imu_io_error)
		{
			my_printf("I2C error at %s, recovering...\r\n",
					  i2c_profiles[current_speed_profile].name);
			imu_io_error = 0;
			BHI360_Recover();
			last_valid_data_time = HAL_GetTick();
			continue;
		}

		/* DATA TIMEOUT: No valid data for 2 seconds = something is wrong
		 * FIX: reset last_valid_data_time BEFORE BHI360_Recover() so the
		 * elapsed-time check can't immediately re-trigger inside Recover().   */
		if (!imu_recovering &&
			last_valid_data_time != 0 &&
			(HAL_GetTick() - last_valid_data_time) > DATA_TIMEOUT_MS)
		{
			my_printf("Data timeout (%lu ms), recovering...\r\n",
					  (unsigned long)DATA_TIMEOUT_MS);
			last_valid_data_time = HAL_GetTick();   /* FIX: reset BEFORE Recover */
			BHI360_Recover();
			last_valid_data_time = HAL_GetTick();
			continue;
		}

		/* Send data when quaternion is available */
		if (sensor_reports & 0x01)
		{
			SendIMUData();
			sensor_reports &= ~0x01;
		}

		/* Stats every 10 seconds */
		if ((HAL_GetTick() - last_stats_time) > 10000)
		{
			my_printf("[STATS] Speed:%s Pkts:%lu Err:%lu Retry:%lu Fail:%lu "
					  "BusClr:%lu Recover:%lu FwUp:%lu FwSkip:%lu Down:%lu Up:%lu\r\n",
					  i2c_profiles[current_speed_profile].name,
					  packet_count, error_count, i2c_retry_count,
					  i2c_total_errors, i2c_bus_clear_count,
					  recovery_count, firmware_upload_count, firmware_skip_count,
					  speed_downshift_count, speed_upshift_count);
			last_stats_time = HAL_GetTick();
		}
	}
}

/**
  * @brief System Clock Configuration
  */
void SystemClock_Config(void)
{
	RCC_OscInitTypeDef RCC_OscInitStruct = {0};
	RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

	HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

	RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
	RCC_OscInitStruct.HSIState = RCC_HSI_ON;
	RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
	RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
	RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
	RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
	RCC_OscInitStruct.PLL.PLLN = 20;
	RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
	RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
	RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
	if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
	{
		Error_Handler();
	}

	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
								| RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
	RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
	{
		Error_Handler();
	}
}

static void MX_I2C1_Init(void)
{
	MX_I2C1_Init_WithProfile(I2C_PROFILE_INIT);
}

static void MX_I2C1_Init_WithProfile(uint8_t profile_idx)
{
	if (profile_idx >= I2C_NUM_PROFILES)
		profile_idx = I2C_PROFILE_10K;

	hi2c1.Instance = I2C1;
	hi2c1.Init.Timing = i2c_profiles[profile_idx].timing;
	hi2c1.Init.OwnAddress1 = 0;
	hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
	hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
	hi2c1.Init.OwnAddress2 = 0;
	hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
	hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
	hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

	if (HAL_I2C_Init(&hi2c1) != HAL_OK)
	{
		Error_Handler();
	}

	if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
	{
		Error_Handler();
	}

	if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, i2c_profiles[profile_idx].digital_filter) != HAL_OK)
	{
		Error_Handler();
	}

	current_speed_profile = profile_idx;
}

/**
  * @brief  IWDG Initialization (~4 second timeout)
  * @note   LSI = ~32kHz, Prescaler = 256, Reload = 512
  *         Timeout = (256 * 512) / 32000 = 4.096 seconds
  */
static void MX_IWDG_Init(void)
{
	hiwdg.Instance = IWDG;
	hiwdg.Init.Prescaler = IWDG_PRESCALER_256;
	hiwdg.Init.Reload = 512;
	hiwdg.Init.Window = IWDG_WINDOW_DISABLE;

	if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
	{
		Error_Handler();
	}
}

static void MX_TIM7_Init(void)
{
	TIM_MasterConfigTypeDef sMasterConfig = {0};

	htim7.Instance = TIM7;
	htim7.Init.Prescaler = 160 - 1;
	htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim7.Init.Period = 65535;
	htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

	if (HAL_TIM_Base_Init(&htim7) != HAL_OK)
	{
		Error_Handler();
	}

	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;

	if (HAL_TIMEx_MasterConfigSynchronization(&htim7, &sMasterConfig) != HAL_OK)
	{
		Error_Handler();
	}
}

static void MX_USART2_UART_Init(void)
{
	huart2.Instance = USART2;
	huart2.Init.BaudRate = UART_BAUD_RATE;
	huart2.Init.WordLength = UART_WORDLENGTH_8B;
	huart2.Init.StopBits = UART_STOPBITS_1;
	huart2.Init.Parity = UART_PARITY_NONE;
	huart2.Init.Mode = UART_MODE_TX_RX;
	huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
	huart2.Init.OverSampling = UART_OVERSAMPLING_16;
	huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
	huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
	huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

	if (HAL_UART_Init(&huart2) != HAL_OK)
	{
		Error_Handler();
	}

	if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
	{
		Error_Handler();
	}

	if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
	{
		Error_Handler();
	}

	if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
	{
		Error_Handler();
	}
}

/**
  * @brief GPIO Initialization Function
  * @note  FIX: PC10 starts HIGH so BHI360 is NOT held in reset at boot.
  *        Old code had GPIO_PIN_RESET which held BHI360 in reset during
  *        entire init, causing firmware loss on every STM32 reset.
  */
static void MX_GPIO_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};

	__HAL_RCC_GPIOB_CLK_ENABLE();
	__HAL_RCC_GPIOC_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();

	/* FIX: PC10 HIGH = BHI360 NOT in reset (keeps FW in RAM alive) */
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_10, GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);

	GPIO_InitStruct.Pin = GPIO_PIN_12;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

	/* PC10 - BHI360 Reset (Output Open-Drain, starts HIGH) */
	GPIO_InitStruct.Pin = GPIO_PIN_10;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

	/* PA5 - LED */
	GPIO_InitStruct.Pin = GPIO_PIN_5;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

	/* PA0 - ADC1_IN1 for FSR402 force sensor
	 * MUST be ANALOG with no pull resistor — the external 20kΩ pull-down
	 * handles biasing. Without this, PA0 stays in digital input mode and
	 * the ADC peripheral cannot acquire the pin, giving garbage readings. */
	GPIO_InitStruct.Pin  = GPIO_PIN_0;
	GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

static void MX_ADC1_Init(void)
{
    ADC_ChannelConfTypeDef sConfig = {0};

    /* Enable ADC1 clock */
    __HAL_RCC_ADC12_CLK_ENABLE();

    hadc1.Instance                   = ADC1;
    hadc1.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1.Init.Resolution            = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    hadc1.Init.GainCompensation      = 0;
    hadc1.Init.ScanConvMode          = ADC_SCAN_DISABLE;
    hadc1.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
    hadc1.Init.LowPowerAutoWait      = DISABLE;
    hadc1.Init.ContinuousConvMode    = DISABLE;
    hadc1.Init.NbrOfConversion       = 1;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.DMAContinuousRequests = DISABLE;
    hadc1.Init.Overrun               = ADC_OVR_DATA_OVERWRITTEN;
    hadc1.Init.OversamplingMode      = DISABLE;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();

    /* Configure PA0 = ADC1_IN1 */
    sConfig.Channel      = ADC_CHANNEL_1;
    sConfig.Rank         = ADC_REGULAR_RANK_1;
    sConfig.SamplingTime = ADC_SAMPLETIME_92CYCLES_5;  /* Longer = more stable for resistive load */
    sConfig.SingleDiff   = ADC_SINGLE_ENDED;
    sConfig.OffsetNumber = ADC_OFFSET_NONE;
    sConfig.Offset       = 0;
    if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) Error_Handler();
}

/* USER CODE BEGIN 4 */
void Boot (void)
{
	HAL_NVIC_SystemReset ();
}


int8_t bhy2_i2c_read(uint8_t reg_addr, uint8_t *reg_data,
					 uint32_t length, void *intf_ptr)
{
	(void)intf_ptr;

	if (I2C_ReadWithRetry(bhi360_i2c_address,
						  reg_addr,
						  reg_data,
						  (uint16_t)length) == HAL_OK)
	{
		return BHY2_OK;
	}

	imu_io_error = 1;
	return BHY2_E_IO;
}

int8_t bhy2_i2c_write(uint8_t reg_addr, const uint8_t *reg_data,
					  uint32_t length, void *intf_ptr)
{
	(void)intf_ptr;

	if (I2C_WriteWithRetry(bhi360_i2c_address,
						   reg_addr,
						   (uint8_t *)reg_data,
						   (uint16_t)length) == HAL_OK)
	{
		return BHY2_OK;
	}

	imu_io_error = 1;
	return BHY2_E_IO;
}

/**
  * @brief  Delay callback for BHI360
  * @note   FIX: Feeds watchdog during long delays (FW upload uses many delays)
  */
void bhy2_delay_us(uint32_t us, void *private_data)
{
	(void)private_data;

	/* Feed watchdog for delays > 500ms */
	if (us > 500000)
	{
		uint32_t remaining = us;
		while (remaining > 500000)
		{
			micros_delay(500000);
			WDG_Feed();
			remaining -= 500000;
		}
		if (remaining > 0)
			micros_delay((uint64_t)remaining);
	}
	else
	{
		micros_delay((uint64_t)us);
	}
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Instance == TIM7)
	{
		TIM7_ITs++;
	}
}

__attribute__((optimize("O0")))
uint64_t micros(void)
{
	return (uint64_t)(__HAL_TIM_GET_COUNTER(&htim7) + 65536ULL * TIM7_ITs);
}

__attribute__((optimize("O0")))
void micros_delay(uint64_t delay)
{
	uint64_t timestamp = micros();
	while (micros() < timestamp + delay);
}

int UART2_printf(const char *format, ...)
{
	char buffer[256];
	va_list args;
	va_start(args, format);
	int len = vsnprintf(buffer, sizeof(buffer), format, args);
	va_end(args);

	if (len > 0 && len < (int)sizeof(buffer))
	{
		HAL_UART_Transmit(&huart2, (uint8_t *)buffer, (uint16_t)len, 100);
	}

	return len;
}

static void I2C_Bus_Clear(void)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};

	my_printf("Clearing I2C bus...\r\n");
	i2c_bus_clear_count++;

	HAL_I2C_DeInit(&hi2c1);

	GPIO_InitStruct.Pin = GPIO_PIN_8;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

	GPIO_InitStruct.Pin = GPIO_PIN_9;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_PULLUP;
	HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

	for (int i = 0; i < 16; i++)
	{
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
		HAL_Delay(1);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
		HAL_Delay(1);

		if (i >= 8 && HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_SET)
			break;
	}

	GPIO_InitStruct.Pin = GPIO_PIN_9;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
	HAL_Delay(1);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
	HAL_Delay(1);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
	HAL_Delay(1);

	MX_I2C1_Init_WithProfile(current_speed_profile);

	PCA9548A_InvalidateCache();
	PCA9548A_SelectChannel(PCA9548A_CHANNEL_BHI360);
}

/**
  * @brief  Recover BHI360 - tries soft recovery first, hard reset if needed
  */
static void BHI360_Recover(void)
{
	imu_recovering = 1;
	last_recovery_time = HAL_GetTick();
	recovery_count++;

	my_printf("BHI360 recovery #%lu started...\r\n", recovery_count);
	WDG_Feed();

	if (current_speed_profile != I2C_PROFILE_10K)
	{
		I2C_SwitchSpeed(I2C_PROFILE_10K);
	}

	I2C_Bus_Clear();
	HAL_Delay(100);
	WDG_Feed();

	/* Check if firmware still loaded */
	if (BHI360_CheckFirmwareLoaded())
	{
		my_printf("Firmware still loaded - soft recovery only\r\n");

		/* Re-select PCA9548A channel and allow bus to settle before calling
		 * bosch_imu_setup().  Without this, the first I2C transaction inside
		 * the Bosch SDK fails immediately, setting imu_io_error=1 and
		 * triggering another recovery → loop.                               */
		PCA9548A_InvalidateCache();
		HAL_Delay(50);
		WDG_Feed();
		PCA9548A_SelectChannel(PCA9548A_CHANNEL_BHI360);
		HAL_Delay(50);
		WDG_Feed();

		bosch_imu_setup();
		WDG_Feed();
	}
	else
	{
		my_printf("Firmware lost - need full re-upload\r\n");
		my_printf("Letting watchdog reset MCU for clean FW upload...\r\n");

		/* Hard reset BHI360 so it's ready for fresh upload after reboot */
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_10, GPIO_PIN_RESET);
		HAL_Delay(100);
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_10, GPIO_PIN_SET);

		/* Stop feeding watchdog - MCU will reset in ~4 seconds.
		 * On reboot, watchdog hasn't started yet, so the 10-15 second
		 * firmware upload completes without interruption. */
		while (1)
		{
			HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
			HAL_Delay(200);
			/* Intentionally NOT calling WDG_Feed() */
		}
	}

	if (streaming_speed_profile < I2C_PROFILE_10K)
	{
		HAL_Delay(200);
		my_printf("Restoring streaming speed to %s\r\n",
				  i2c_profiles[streaming_speed_profile].name);
		I2C_SwitchSpeed(streaming_speed_profile);
	}

	quat_stuck_count = 0;
	imu_recovering = 0;
	imu_io_error = 0;

	my_printf("BHI360 recovery complete at %s\r\n",
			  i2c_profiles[current_speed_profile].name);
	WDG_Feed();
}

static uint8_t Quaternion_Is_Stuck(void)
{
	if (fabsf(quat_w - last_qw) < QUAT_EPSILON &&
		fabsf(quat_x - last_qx) < QUAT_EPSILON &&
		fabsf(quat_y - last_qy) < QUAT_EPSILON &&
		fabsf(quat_z - last_qz) < QUAT_EPSILON)
	{
		quat_stuck_count++;
	}
	else
	{
		quat_stuck_count = 0;
		last_qw = quat_w;
		last_qx = quat_x;
		last_qy = quat_y;
		last_qz = quat_z;
	}

	return (quat_stuck_count > QUAT_STUCK_LIMIT);
}

/* USER CODE END 4 */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h)
{
    if (h->Instance == USART2)
    {
        if (rx_byte == '\n' || rx_byte == '\r')
        {
            fsr_rxbuf[fsr_rxi] = '\0';
            if (fsr_rxi > 0) FSR_ParseCmd(fsr_rxbuf);
            fsr_rxi = 0;
            memset(fsr_rxbuf, 0, sizeof(fsr_rxbuf));
        }
        else if (fsr_rxi < sizeof(fsr_rxbuf) - 1)
        {
            fsr_rxbuf[fsr_rxi++] = (char)rx_byte;
        }

        /* Re-arm interrupt */
        HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
    }
}

void Error_Handler(void)
{
	__disable_irq();
	while (1)
	{
	}
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
	(void)file;
	(void)line;
}
#endif
