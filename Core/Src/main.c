/* USER CODE BEGIN Header */

/**

  ******************************************************************************

  * @file           : main.c

  * @brief          : Main program body

  ******************************************************************************

  * @attention

  *

  * Copyright (c) 2026 STMicroelectronics.

  * All rights reserved.

  *

  * This software is licensed under terms that can be found in the LICENSE file

  * in the root directory of this software component.

  * If no LICENSE file comes with this software, it is provided AS-IS.

  *

  ******************************************************************************

  */

/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include <stdio.h>

#include <string.h>

#include <stdlib.h>

#include <math.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef struct {

    float Kp, Ki, Kd;

    float integral;

    float prev_measurement;   // buat derivative-on-measurement

    float out_min, out_max;

} PID_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* =========================================================

 * CONTROL SOURCE

 * ========================================================= */

#define CONTROL_SOURCE_LIVE      0U

#define CONTROL_SOURCE_ESP32     1U



/* =========================================================

 * USART6 ESP32 COMMUNICATION

 * ========================================================= */

#define UART_RX_BUFFER_SIZE      64U

/* Kalau tidak ada command >250 ms -> STOP */

#define UART_TIMEOUT_MS          250U



/* Safety sanity limit.

 * IK masih mempunyai MAX_WHEEL_RPM sendiri.

 */

#define UART_MAX_LINEAR_MPS      1.375f   // safety ceiling ~= 70% wheel linear speed

#define UART_MAX_ANGULAR_RADPS   4.073f   // safety ceiling ~= 70% pure rotation

/* =========================================================

 * JOYSTICK NEUTRAL / HARD STOP

 * =========================================================

 * Jika Vx, Vy dan Wz sudah sangat kecil, command dianggap

 * joystick netral dan motor dihentikan langsung.

 */

#define CMD_NEUTRAL_LINEAR_MPS      0.020f

#define CMD_NEUTRAL_ANGULAR_RADPS   0.050f

/* ================= PID MASING-MASING MOTOR ================= */

/* M1 = Front Left */

#define M1_PID_KP          2.476f

#define M1_PID_KI          2.293f

#define M1_PID_KD          0.044f

/* M2 = Front Right */

#define M2_PID_KP          2.612f

#define M2_PID_KI          2.309f

#define M2_PID_KD          0.032f

/* M3 = Rear Left */

#define M3_PID_KP          2.360f

#define M3_PID_KI          2.360f

#define M3_PID_KD          0.041f

/* M4 = Rear Right */

#define M4_PID_KP          2.360f

#define M4_PID_KI          2.196f

#define M4_PID_KD          0.041f

#define PID_DT            0.01f     // 10ms, HARUS sama dengan periode TIM5

#define PID_OUT_MIN       -700.0f

#define PID_OUT_MAX        700.0f

#define PID_DEADBAND_RPM   3.0f     // |error| di bawah ini dianggap 0 (anti dithering)

/* =========================================================

 * MECANUM INVERSE KINEMATICS CONFIGURATION

 * =========================================================

 *

 * Coordinate convention:

 *

 * +Vx    = maju

 * -Vx    = mundur

 *

 * +Vy    = strafe kiri

 * -Vy    = strafe kanan

 *

 * +omega = rotasi CCW / kiri

 * -omega = rotasi CW / kanan

 */

/* Diameter roda = 75 mm -> radius = 37.5 mm */

#define WHEEL_RADIUS_M          0.0375f

#define PI_F                    3.14159265358979323846f

/* Maksimum teoritis wheel RPM berdasarkan data motor + gearbox.

 * Digunakan untuk menjaga rasio empat roda jika hasil IK terlalu besar.

 */

#define MAX_WHEEL_RPM           350.0f   // safety ceiling 70% dari 500 RPM

/* ================= LOGICAL MOTOR DIRECTION =================

 *

 * Input SetMotorPWM() nantinya selalu LOGICAL:

 *

 * +PWM = robot maju

 * -PWM = robot mundur

 *

 * Hasil mapping fisik:

 * M1 maju menggunakan +PWM hardware

 * M2 maju menggunakan -PWM hardware

 * M3 maju menggunakan +PWM hardware

 * M4 maju menggunakan -PWM hardware

 */

#define MOTOR_DIR_M1       (+1)

#define MOTOR_DIR_M2       (-1)

#define MOTOR_DIR_M3       (+1)

#define MOTOR_DIR_M4       (-1)

/* =========================================================

 * LIVE EXPRESSION DRIVE MODE

 * =========================================================

 *

 * control_mode:

 *

 * 0 = Direct PWM

 * 1 = Direct Wheel RPM + PID

 * 2 = Mecanum Inverse Kinematics + PID

 */

#define DRIVE_PWM               0U

#define DRIVE_RPM_PID           1U

#define DRIVE_IK_PID            2U



/* =========================================================

 * MOTION COMMAND

 * ========================================================= */

#define MOTION_STOP                 0U

#define MOTION_FORWARD              1U

#define MOTION_BACKWARD             2U

#define MOTION_STRAFE_LEFT          3U

#define MOTION_STRAFE_RIGHT         4U

#define MOTION_DIAG_FRONT_LEFT      5U

#define MOTION_DIAG_FRONT_RIGHT     6U

#define MOTION_DIAG_BACK_LEFT       7U

#define MOTION_DIAG_BACK_RIGHT      8U

#define MOTION_ROTATE_CCW           9U

#define MOTION_ROTATE_CW           10U

#define MOTION_ROTATE_360_CCW       11U

#define MOTION_ROTATE_360_CW        12U



#define TWO_PI_F                    6.28318530718f

#define RAD_TO_DEG_F                57.2957795131f

#define DEG_TO_RAD_F                0.01745329252f

/* Bobot gyro pada complementary filter yaw (0..1).
 * 0.98 = gyro pegang gerakan cepat, encoder mengoreksi drift pelan-pelan.
 * Turunkan kalau heading masih melayang saat robot diam;
 * naikkan kalau roda mecanum sering slip saat berputar.
 */
#define YAW_FUSION_ALPHA            0.98f

/* Ubah ke -1.0f kalau sumbu Z IMU terpasang menghadap ke bawah, yaitu
 * kalau imu_gyro_z_dps berlawanan tanda dengan arah putar robot.
 * Cek dengan memutar robot CCW: wz_gyro_radps harus POSITIF.
 */
#define IMU_GYRO_Z_SIGN             1.0f

#define SQRT_HALF_F                 0.70710678118f

/* Toleransi stop 360° sekitar 3 derajat */

#define TURN_360_TOL_RAD            0.0523598776f


/* =========================================================
 * SPEED MODES 15/40/70% + RESPONSIVE SMOOTHING
 * =========================================================
 * ESP32 memilih Slow 15%, Medium 40%, Fast 70%.
 * STM32 menjadi safety ceiling pada 70%: PWM 700, wheel 350 RPM.
 */

#define PWM_LIMIT_70_PERCENT          700

#define CMD_RAMP_DT                   0.01f
#define CMD_LINEAR_ACCEL_MPS2         1.80f
#define CMD_LINEAR_DECEL_MPS2         2.40f
#define CMD_ANGULAR_ACCEL_RADPS2      5.00f
#define CMD_ANGULAR_DECEL_RADPS2      7.00f

/* Filter RPM encoder sebelum PID. 0<alpha<=1.
 * 0.45 = smoothing sedang: masih meredam noise tetapi lebih responsif.
 */
#define RPM_FILTER_ALPHA              0.45f

/* Batas perubahan output PID per 10 ms. */
#define PWM_SLEW_STEP                 35

#define ICM20948_ADDR1          (0x68 << 1)   // AD0 = GND (default kebanyakan modul)
#define ICM20948_ADDR2          (0x69 << 1)   // AD0 = VCC
#define ICM20948_WHO_AM_I_VAL   0xEA

#define ICM20948_REG_BANK_SEL   0x7F
#define ICM20948_WHO_AM_I       0x00   // Bank 0
#define ICM20948_PWR_MGMT_1     0x06   // Bank 0
#define ICM20948_ACCEL_XOUT_H   0x2D   // Bank 0
#define ICM20948_GYRO_XOUT_H    0x33   // Bank 0
#define ICM20948_GYRO_CONFIG_1  0x01   // Bank 2
#define ICM20948_ACCEL_CONFIG   0x14   // Bank 2

#define ICM20948_BANK0           0x00
#define ICM20948_BANK2           0x20

// Skala sesuai range yang di-set di ICM20948_Init():
#define ICM20948_ACCEL_SENS      16384.0f  // LSB per 1g  (+-2g)
#define ICM20948_GYRO_SENS       131.0f    // LSB per 1 deg/s  (+-250dps)

#define IMU_READ_INTERVAL_MS     20        // polling IMU tiap 20ms (50Hz)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* =========================================================

 * CONTROL SOURCE

 *

 * 0 = Live Expressions / motion_cmd sebelumnya

 * 1 = ESP32 + PS3

 * ========================================================= */

volatile uint8_t control_source =

    CONTROL_SOURCE_ESP32;



/* =========================================================

 * USART6 RECEIVE

 * ========================================================= */

uint8_t uart_rx_byte = 0;

char uart_rx_buffer[UART_RX_BUFFER_SIZE];

volatile uint16_t uart_rx_index = 0;

volatile uint8_t uart_line_ready = 0;



/* =========================================================

 * USART STATUS

 * ========================================================= */

volatile uint32_t uart_last_rx_ms = 0;

volatile uint32_t uart_age_ms = 0;

volatile uint32_t uart_valid_packets = 0;

volatile uint32_t uart_invalid_packets = 0;



/* Start dalam kondisi failsafe */

volatile uint8_t uart_failsafe_active = 1;

/* Emergency stop dari tombol Triangle PS3.
 * 1 = motor HARUS berhenti total, 0 = drive diizinkan.
 */
volatile uint8_t emergency_stop_active = 0U;
volatile uint32_t emergency_toggle_count = 0U;

// Encoder count per motor (volatile untuk Live Expressions)

volatile int32_t enc_M1 = 0;  // Front-Left (Type A)

volatile int32_t enc_M2 = 0;  // Front-Right (Type B)

volatile int32_t enc_M3 = 0;  // Rear-Left (Type B)

volatile int32_t enc_M4 = 0;  // Rear-Right (Type A)

// RPM per motor (updated di control loop)

volatile float rpm_M1 = 0.0f;

volatile float rpm_M2 = 0.0f;

volatile float rpm_M3 = 0.0f;

volatile float rpm_M4 = 0.0f;

// RPM calculation helpers

int32_t enc_M1_last = 0;

int32_t enc_M2_last = 0;

int32_t enc_M3_last = 0;

int32_t enc_M4_last = 0;

// Encoder specs

#define COUNTS_PER_WHEEL_REV 537.6f  // 7 PPR x 4 quad x 19.2 gear

volatile int16_t pwm_M1 = 0;

volatile int16_t pwm_M2 = 0;

volatile int16_t pwm_M3 = 0;

volatile int16_t pwm_M4 = 0;

// (opsional, boleh update komentar existing di atas pwm_M1..M4 jadi:)

// PWM per motor - EDIT LANGSUNG VIA LIVE EXPRESSIONS saat debugging

// (dipakai kalau control_mode = 0 / manual. Kalau control_mode = 1,

//  variabel ini JADI OUTPUT PID, jangan diedit manual)

/* =========================================================

 * CONTROL MODE

 * =========================================================

 *

 * 0 = Manual PWM

 *     edit pwm_M1..pwm_M4

 *

 * 1 = PID individual wheel

 *     edit setpoint_rpm_M1..M4

 *

 * 2 = Mecanum inverse kinematics + PID

 *     edit cmd_vx_mps, cmd_vy_mps, cmd_wz_radps

 */

volatile uint8_t control_mode = 0;

// Target RPM per motor - EDIT VIA LIVE EXPRESSIONS saat control_mode = 1

volatile float setpoint_rpm_M1 = 0.0f;

volatile float setpoint_rpm_M2 = 0.0f;

volatile float setpoint_rpm_M3 = 0.0f;

volatile float setpoint_rpm_M4 = 0.0f;

/* Instance PID menggunakan hasil tuning masing-masing motor */

PID_t pid_M1 = {

    M1_PID_KP, M1_PID_KI, M1_PID_KD,

    0.0f, 0.0f,

    PID_OUT_MIN, PID_OUT_MAX

};

PID_t pid_M2 = {

    M2_PID_KP, M2_PID_KI, M2_PID_KD,

    0.0f, 0.0f,

    PID_OUT_MIN, PID_OUT_MAX

};

PID_t pid_M3 = {

    M3_PID_KP, M3_PID_KI, M3_PID_KD,

    0.0f, 0.0f,

    PID_OUT_MIN, PID_OUT_MAX

};

PID_t pid_M4 = {

    M4_PID_KP, M4_PID_KI, M4_PID_KD,

    0.0f, 0.0f,

    PID_OUT_MIN, PID_OUT_MAX

};

/* =========================================================

 * ROBOT GEOMETRY

 * =========================================================

 *

 * WAJIB diisi berdasarkan pengukuran robot sebenarnya.

 *

 * robot_lx_m =

 * jarak dari pusat robot ke sumbu roda depan/belakang.

 *

 * robot_ly_m =

 * jarak dari pusat robot ke roda kiri/kanan.

 *

 * Contoh:

 *

 * jarak roda depan-ke-belakang = 0.40 m

 * maka lx = 0.20 m

 *

 * jarak roda kiri-ke-kanan = 0.36 m

 * maka ly = 0.18 m

 *

 * NILAI DI BAWAH INI SENGAJA 0 karena dimensi aktual

 * robot Anda belum diberikan.

 */

volatile float robot_lx_m = 0.1575f;   // WAJIB ISI

volatile float robot_ly_m = 0.18f;   // WAJIB ISI

/* =========================================================

 * CHASSIS VELOCITY COMMAND

 * =========================================================

 *

 * Untuk sekarang nilai diubah lewat Live Expressions.

 * Nanti nilai ini akan berasal dari ESP32 + PS3.

 */

volatile float cmd_vx_mps = 0.0f;       // + = maju, - = mundur

volatile float cmd_vy_mps = 0.0f;       // + = kiri, - = kanan

volatile float cmd_wz_radps = 0.0f;     // + = CCW, - = CW

/* Command setelah acceleration/deceleration limiter.
 * Variabel cmd_* tetap target dari ESP32.
 */
volatile float smooth_vx_mps = 0.0f;
volatile float smooth_vy_mps = 0.0f;
volatile float smooth_wz_radps = 0.0f;


/* =========================================================

 * LIVE EXPRESSION - MOTION TEST

 * =========================================================

 *

 * motion_cmd:

 *

 * 0  = STOP

 * 1  = Forward

 * 2  = Backward

 * 3  = Strafe Left

 * 4  = Strafe Right

 * 5  = Diagonal Front Left

 * 6  = Diagonal Front Right

 * 7  = Diagonal Back Left

 * 8  = Diagonal Back Right

 * 9  = Rotate CCW continuous

 * 10 = Rotate CW continuous

 * 11 = Rotate 360 CCW

 * 12 = Rotate 360 CW

 */

volatile uint8_t motion_cmd = MOTION_STOP;



/* =========================================================

 * TEST SPEED

 * ========================================================= */

/* Digunakan ketika:

 * control_mode = 0

 */

volatile int16_t test_pwm = 120;



/* Digunakan ketika:

 * control_mode = 1

 */

volatile float test_rpm = 100.0f;



/* Digunakan ketika:

 * control_mode = 2

 */

volatile float test_linear_mps = 0.30f;

volatile float test_angular_radps = 0.80f;



/* =========================================================

 * YAW ESTIMATION - FUSI GYRO + ENCODER

 *

 * wz_est_radps adalah hasil fusi yang dipakai untuk integrasi

 * heading. Sumbernya dipisah supaya keduanya bisa dibandingkan

 * langsung di Live Expressions saat menala YAW_FUSION_ALPHA.

 * ========================================================= */

volatile float wz_est_radps = 0.0f;

/* Sumber terpisah, untuk diagnosis. Saat robot berputar mantap,
 * wz_gyro_radps dan wz_wheel_radps harus berdekatan; selisih besar
 * berarti roda slip atau IMU_GYRO_Z_SIGN terbalik.
 */
volatile float wz_gyro_radps = 0.0f;
volatile float wz_wheel_radps = 0.0f;
volatile uint8_t yaw_using_gyro = 0;

volatile float yaw_est_rad = 0.0f;

volatile float yaw_est_deg = 0.0f;



/* Status putar 360 */

volatile uint8_t turn360_active = 0;

volatile float turn360_start_yaw_rad = 0.0f;

volatile float turn360_progress_deg = 0.0f;

char uart_buffer[128];

// ==== ICM-20948 IMU state ====

// =====================================================
// ICM-20948 IMU STATE
// =====================================================

uint8_t imu_i2c_addr = 0;
uint8_t imu_connected = 0;
volatile uint8_t imu_init_error = 0;


volatile uint8_t imu_whoami = 0;


// general read debug
volatile uint32_t imu_read_ok = 0;
volatile uint32_t imu_read_fail = 0;


// accel debug
volatile uint32_t imu_accel_ok = 0;
volatile uint32_t imu_accel_fail = 0;


// gyro debug
volatile uint32_t imu_gyro_ok = 0;
volatile uint32_t imu_gyro_fail = 0;


// HAL I2C error
volatile uint32_t imu_last_error = 0;


// raw gyro debug
volatile int16_t gyro_raw_x = 0;
volatile int16_t gyro_raw_y = 0;
volatile int16_t gyro_raw_z = 0;


// converted data

volatile float imu_accel_x_g = 0.0f;
volatile float imu_accel_y_g = 0.0f;
volatile float imu_accel_z_g = 0.0f;


volatile float imu_gyro_x_dps = 0.0f;
volatile float imu_gyro_y_dps = 0.0f;
volatile float imu_gyro_z_dps = 0.0f;


// Bias gyro (deg/s) hasil ICM20948_CalibrateGyro(), dikurangkan tiap pembacaan.
// Sensor MEMS punya offset non-nol saat diam; tanpa ini integrasi yaw melayang.
volatile float imu_gyro_x_bias = 0.0f;
volatile float imu_gyro_y_bias = 0.0f;
volatile float imu_gyro_z_bias = 0.0f;
volatile uint8_t imu_gyro_calibrated = 0;


// angle

volatile float imu_roll_deg = 0.0f;
volatile float imu_pitch_deg = 0.0f;


// scheduler

volatile uint32_t imu_last_read_tick = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

void UART_ProcessCommand(void);

void UART_UpdateFailsafe(void);

void PID_Reset(PID_t *pid);

void PID_ResetAll(void);

uint8_t Chassis_Command_IsNeutral(void);

void Robot_HardStop(void);


float RampTowards(float current, float target, float accel_rate, float decel_rate, float dt);
void Update_SmoothedCommand(void);
int16_t SlewPWM(int16_t current, int16_t target, int16_t step);

float ClampFloat(

    float value,

    float minimum,

    float maximum

);

void SetMotorPWM(uint8_t motor, int16_t pwm);

float PID_Compute(PID_t *pid, float setpoint, float measurement);

/* Convert chassis velocity Vx, Vy, Wz menjadi target RPM 4 roda */

void Mecanum_InverseKinematics(float vx, float vy, float wz);

void Motion_Command_Update(void);

void Motion_Stop(void);

void Motion_SetWheelPattern(

        float m1,

        float m2,

        float m3,

        float m4);

void Update_Yaw(void);

uint8_t ICM20948_Init(void);

uint8_t ICM20948_CheckWHOAMI(void);

void ICM20948_ReadAccelGyro(void);

uint8_t ICM20948_CalibrateGyro(uint16_t samples);

void ICM20948_Update(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM5_Init();
  MX_USART1_UART_Init();
  MX_USART6_UART_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */

  /* =========================================================

   * START USART6 RECEIVE

   *

   * Receive 1 byte menggunakan interrupt.

   * ========================================================= */

  HAL_UART_Receive_IT(

      &huart6,

      &uart_rx_byte,

      1

  );

  /* PS3 menggunakan IK + PID */

  control_source = CONTROL_SOURCE_ESP32;

  control_mode = DRIVE_IK_PID;

  // Start all PWM channels

  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);

  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);

  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);

  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);

  // Send startup message

  char *msg = "Motor Direction Test Ready\r\n";

  // Start TIM5 interrupt -> control loop 100Hz (10ms), buat hitung RPM

  HAL_TIM_Base_Start_IT(&htim5);

  // Motor mulai dari STOP. Ubah pwm_M1..pwm_M4 lewat Live Expressions

  // saat debugging untuk menggerakkan motor secara live.

  pwm_M1 = 0;

  pwm_M2 = 0;

  pwm_M3 = 0;

  pwm_M4 = 0;

  HAL_UART_Transmit(&huart6, (uint8_t*)msg, strlen(msg), 100);

  ICM20948_Init();

  HAL_Delay(100);

  ICM20948_CheckWHOAMI();

  HAL_Delay(50);

  ICM20948_CheckWHOAMI();

  // Robot HARUS diam selama ~1.4 detik berikutnya, kalau tidak bias-nya salah.
  ICM20948_CalibrateGyro(500);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)

  {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  ICM20948_Update();

	  /* =========================================================

	   * PROCESS UART

	   * ========================================================= */

	  UART_ProcessCommand();



	  /* =========================================================

	   * SOURCE = ESP32 + PS3

	   * ========================================================= */

	  if (control_source == CONTROL_SOURCE_ESP32)

	  {

	      /* PS3 selalu menggunakan Vx, Vy, Wz -> IK -> PID */

	      control_mode = DRIVE_IK_PID;

	      /* Cek komunikasi ESP32 */

	      UART_UpdateFailsafe();

	      /* Failsafe atau Emergency Triangle -> hard stop LANGSUNG. */

	      if ((uart_failsafe_active == 1U) ||
	          (emergency_stop_active == 1U))

	      {

	          Robot_HardStop();

	      }

	      else

	      {

	          /* Acceleration/deceleration limiter */

	          Update_SmoothedCommand();

	          /* Saat joystick netral, command turun bertahap ke nol.
	           * Setelah ramp selesai, reset PID dan motor.
	           */

	          if ((Chassis_Command_IsNeutral() == 1U) &&
	              (fabsf(smooth_vx_mps) < 0.003f) &&
	              (fabsf(smooth_vy_mps) < 0.003f) &&
	              (fabsf(smooth_wz_radps) < 0.010f))

	          {

	              Robot_HardStop();

	          }

	          else

	          {

	              Mecanum_InverseKinematics(

	                  smooth_vx_mps,

	                  smooth_vy_mps,

	                  smooth_wz_radps

	              );

	          }

	      }

	  }

	  /* =========================================================

	   * SOURCE = LIVE EXPRESSIONS

	   *

	   * Fitur sebelumnya tetap bisa digunakan.

	   * ========================================================= */

	  else

	  {

	      Motion_Command_Update();

	      /* Direct PWM */

	      if (control_mode == DRIVE_PWM)

	      {

	          SetMotorPWM(1, pwm_M1);

	          SetMotorPWM(2, pwm_M2);

	          SetMotorPWM(3, pwm_M3);

	          SetMotorPWM(4, pwm_M4);

	      }

	  }

	  HAL_Delay(10);

  }

  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
uint8_t ICM20948_CheckWHOAMI(void)
{
    uint8_t who = 0;

    uint8_t bank0 = ICM20948_BANK0;


    // pindah ke bank 0
    HAL_I2C_Mem_Write(
        &hi2c1,
        imu_i2c_addr,
        ICM20948_REG_BANK_SEL,
        I2C_MEMADD_SIZE_8BIT,
        &bank0,
        1,
        100
    );


    // baca WHO AM I
    if(HAL_I2C_Mem_Read(
        &hi2c1,
        imu_i2c_addr,
        ICM20948_WHO_AM_I,
        I2C_MEMADD_SIZE_8BIT,
        &who,
        1,
        100
    ) != HAL_OK)
    {
        imu_connected = 0;
        return 0;
    }


    imu_whoami = who;


    if(who == ICM20948_WHO_AM_I_VAL)
    {
        imu_connected = 1;
        return 1;
    }


    imu_connected = 0;

    return 0;
}

/* =========================================================

 * RESET SATU PID

 * ========================================================= */

void PID_Reset(PID_t *pid)

{

    pid->integral = 0.0f;

    pid->prev_measurement = 0.0f;

}

/* =========================================================

 * RESET SEMUA PID MOTOR

 * ========================================================= */

void PID_ResetAll(void)

{

    PID_Reset(&pid_M1);

    PID_Reset(&pid_M2);

    PID_Reset(&pid_M3);

    PID_Reset(&pid_M4);

}

/* =========================================================

 * DETEKSI CHASSIS COMMAND NETRAL

 * =========================================================

 * Return 1 jika joystick dianggap netral.

 */

uint8_t Chassis_Command_IsNeutral(void)

{

    if ((fabsf(cmd_vx_mps) <= CMD_NEUTRAL_LINEAR_MPS) &&

        (fabsf(cmd_vy_mps) <= CMD_NEUTRAL_LINEAR_MPS) &&

        (fabsf(cmd_wz_radps) <= CMD_NEUTRAL_ANGULAR_RADPS))

    {

        return 1U;

    }

    return 0U;

}

/* =========================================================

 * ROBOT HARD STOP

 * =========================================================

 * - chassis command = 0

 * - wheel setpoint = 0

 * - state PID di-reset

 * - PWM langsung = 0

 */

void Robot_HardStop(void)

{

    cmd_vx_mps = 0.0f;

    cmd_vy_mps = 0.0f;

    cmd_wz_radps = 0.0f;

    smooth_vx_mps = 0.0f;
    smooth_vy_mps = 0.0f;
    smooth_wz_radps = 0.0f;

    setpoint_rpm_M1 = 0.0f;

    setpoint_rpm_M2 = 0.0f;

    setpoint_rpm_M3 = 0.0f;

    setpoint_rpm_M4 = 0.0f;

    PID_ResetAll();

    pwm_M1 = 0;

    pwm_M2 = 0;

    pwm_M3 = 0;

    pwm_M4 = 0;

    SetMotorPWM(1, 0);

    SetMotorPWM(2, 0);

    SetMotorPWM(3, 0);

    SetMotorPWM(4, 0);

}

/* =========================================================
 * COMMAND RAMP / ACCELERATION LIMITER
 * ========================================================= */

float RampTowards(float current, float target, float accel_rate, float decel_rate, float dt)
{
    float delta = target - current;
    float rate;

    if (fabsf(target) > fabsf(current))
        rate = accel_rate;
    else
        rate = decel_rate;

    float max_step = rate * dt;

    if (delta > max_step)
        delta = max_step;
    else if (delta < -max_step)
        delta = -max_step;

    return current + delta;
}

void Update_SmoothedCommand(void)
{
    smooth_vx_mps = RampTowards(
        smooth_vx_mps,
        cmd_vx_mps,
        CMD_LINEAR_ACCEL_MPS2,
        CMD_LINEAR_DECEL_MPS2,
        CMD_RAMP_DT);

    smooth_vy_mps = RampTowards(
        smooth_vy_mps,
        cmd_vy_mps,
        CMD_LINEAR_ACCEL_MPS2,
        CMD_LINEAR_DECEL_MPS2,
        CMD_RAMP_DT);

    smooth_wz_radps = RampTowards(
        smooth_wz_radps,
        cmd_wz_radps,
        CMD_ANGULAR_ACCEL_RADPS2,
        CMD_ANGULAR_DECEL_RADPS2,
        CMD_RAMP_DT);
}

int16_t SlewPWM(int16_t current, int16_t target, int16_t step)
{
    int32_t delta = (int32_t)target - (int32_t)current;

    if (delta > step)
        delta = step;
    else if (delta < -step)
        delta = -step;

    return (int16_t)((int32_t)current + delta);
}

/* =========================================================

 * USART6 RX INTERRUPT

 *

 * ESP32 mengirim:

 *

 * VEL,Vx,Vy,Wz\n

 *

 * Callback hanya mengumpulkan karakter.

 * Parsing dilakukan di main loop supaya ISR tetap ringan.

 * ========================================================= */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)

{

    if (huart->Instance == USART6)

    {

        char c = (char)uart_rx_byte;



        /* Abaikan carriage return */

        if (c != '\r')

        {

            /* End of packet */

            if (c == '\n')

            {

                if ((uart_rx_index > 0) &&

                    (uart_line_ready == 0))

                {

                    uart_rx_buffer[uart_rx_index] = '\0';

                    uart_line_ready = 1;

                }

                uart_rx_index = 0;

            }

            else

            {

                /*

                 * Jangan menimpa packet yang belum diproses.

                 */

                if (uart_line_ready == 0)

                {

                    if (uart_rx_index <

                        (UART_RX_BUFFER_SIZE - 1))

                    {

                        uart_rx_buffer[uart_rx_index++] = c;

                    }

                    else

                    {

                        /* Buffer overflow -> reset packet */

                        uart_rx_index = 0;

                    }

                }

            }

        }



        /* Receive byte berikutnya */

        HAL_UART_Receive_IT(

            &huart6,

            &uart_rx_byte,

            1

        );

    }

}

float ClampFloat(

    float value,

    float minimum,

    float maximum)

{

    if (value > maximum)

        return maximum;

    if (value < minimum)

        return minimum;

    return value;

}

/* =========================================================

 * PROCESS UART COMMAND

 *

 * Expected:

 *

 * VEL,Vx,Vy,Wz

 *

 * Example:

 *

 * VEL,0.300,-0.100,0.500

 * ========================================================= */

void UART_ProcessCommand(void)

{

    char localBuffer[UART_RX_BUFFER_SIZE];

    /* Belum ada satu packet lengkap */

    if (uart_line_ready == 0)

    {

        return;

    }

    /* =====================================================

     * Copy packet dari buffer ISR

     * ===================================================== */

    __disable_irq();

    strncpy(

        localBuffer,

        uart_rx_buffer,

        UART_RX_BUFFER_SIZE

    );

    localBuffer[UART_RX_BUFFER_SIZE - 1] = '\0';

    uart_line_ready = 0;

    __enable_irq();

    /* =====================================================

     * EMERGENCY STOP PACKET
     *
     * ESP32 mengirim:
     *   ESTOP,1  -> emergency ON
     *   ESTOP,0  -> emergency RELEASE

     * ===================================================== */

    if (strncmp(localBuffer, "ESTOP,", 6) == 0)

    {

        char state = localBuffer[6];

        if (state == '1')

        {

            emergency_stop_active = 1U;
            emergency_toggle_count++;
            Robot_HardStop();

        }

        else if (state == '0')

        {

            emergency_stop_active = 0U;
            emergency_toggle_count++;
            /* Release dari keadaan nol supaya restart tidak menghentak. */
            Robot_HardStop();

        }

        else

        {

            uart_invalid_packets++;
            return;

        }

        uart_last_rx_ms = HAL_GetTick();
        uart_failsafe_active = 0U;
        uart_valid_packets++;
        return;

    }

    /* Paket gerak normal harus diawali VEL, */
    if (strncmp(localBuffer, "VEL,", 4) != 0)

    {

        uart_invalid_packets++;

        return;

    }

    char *ptr;

    char *endPtr;

    float vx;

    float vy;

    float wz;

    /* =====================================================

     * PARSE Vx

     * ===================================================== */

    ptr = &localBuffer[4];

    vx = strtof(ptr, &endPtr);

    if ((endPtr == ptr) ||

        (*endPtr != ','))

    {

        uart_invalid_packets++;

        return;

    }

    /* =====================================================

     * PARSE Vy

     * ===================================================== */

    ptr = endPtr + 1;

    vy = strtof(ptr, &endPtr);

    if ((endPtr == ptr) ||

        (*endPtr != ','))

    {

        uart_invalid_packets++;

        return;

    }

    /* =====================================================

     * PARSE Wz

     * ===================================================== */

    ptr = endPtr + 1;

    wz = strtof(ptr, &endPtr);

    if (endPtr == ptr)

    {

        uart_invalid_packets++;

        return;

    }



    /* =====================================================

     * SAFETY LIMIT

     * ===================================================== */

    vx = ClampFloat(

        vx,

        -UART_MAX_LINEAR_MPS,

        +UART_MAX_LINEAR_MPS

    );

    vy = ClampFloat(

        vy,

        -UART_MAX_LINEAR_MPS,

        +UART_MAX_LINEAR_MPS

    );

    wz = ClampFloat(

        wz,

        -UART_MAX_ANGULAR_RADPS,

        +UART_MAX_ANGULAR_RADPS

    );

    /* =====================================================

     * UPDATE CHASSIS COMMAND

     * ===================================================== */

    if (emergency_stop_active == 0U)
    {
        cmd_vx_mps = vx;
        cmd_vy_mps = vy;
        cmd_wz_radps = wz;
    }
    else
    {
        /* Abaikan semua command gerak selama emergency aktif. */
        cmd_vx_mps = 0.0f;
        cmd_vy_mps = 0.0f;
        cmd_wz_radps = 0.0f;
    }

    uart_last_rx_ms = HAL_GetTick();

    uart_failsafe_active = 0;

    uart_valid_packets++;

    /*

     * Paket ESP32 selalu menggunakan:

     *

     * Inverse Kinematics + PID

     */

    control_mode = DRIVE_IK_PID;

}

/* =========================================================

 * UART FAILSAFE

 *

 * Jika komunikasi ESP32 hilang > UART_TIMEOUT_MS:

 *

 * Vx = 0

 * Vy = 0

 * Wz = 0

 *

 * dan output motor dihentikan.

 * ========================================================= */

void UART_UpdateFailsafe(void)

{

    uint32_t now = HAL_GetTick();

    uart_age_ms =

        now - uart_last_rx_ms;



    if (uart_age_ms > UART_TIMEOUT_MS)

    {

        uart_failsafe_active = 1U;

    }

}

// Function untuk set PWM motor

/* =========================================================

 * MECANUM INVERSE KINEMATICS

 * =========================================================

 *

 * Input:

 * vx = linear velocity forward/backward [m/s]

 * vy = linear velocity left/right       [m/s]

 * wz = angular velocity                 [rad/s]

 *

 * Output:

 * setpoint_rpm_M1 = Front Left

 * setpoint_rpm_M2 = Front Right

 * setpoint_rpm_M3 = Rear Left

 * setpoint_rpm_M4 = Rear Right

 *

 * Logical wheel direction sudah dinormalisasi:

 * +RPM = roda bergerak maju

 * -RPM = roda bergerak mundur

 */

void Mecanum_InverseKinematics(float vx, float vy, float wz)

{

    /* L = jarak pusat robot terhadap wheel contact geometry */

    float L = robot_lx_m + robot_ly_m;

    /*

     * Jika ada command rotasi tetapi ukuran robot belum diisi,

     * jangan izinkan robot bergerak.

     *

     * Translasi murni Vx/Vy masih dapat dihitung tanpa L,

     * tetapi untuk keamanan kita validasi khusus omega.

     */

    if ((fabsf(wz) > 0.0001f) && (L <= 0.0001f))

    {

        setpoint_rpm_M1 = 0.0f;

        setpoint_rpm_M2 = 0.0f;

        setpoint_rpm_M3 = 0.0f;

        setpoint_rpm_M4 = 0.0f;

        return;

    }

    /* -----------------------------------------------------

     * Hitung kecepatan linear pada masing-masing roda [m/s]

     *

     * Wheel order:

     * M1 = Front Left

     * M2 = Front Right

     * M3 = Rear Left

     * M4 = Rear Right

     * ----------------------------------------------------- */

    float v_M1 = vx - vy - (L * wz);

    float v_M2 = vx + vy + (L * wz);

    float v_M3 = vx + vy - (L * wz);

    float v_M4 = vx - vy + (L * wz);

    /* -----------------------------------------------------

     * Convert:

     *

     * linear wheel velocity [m/s]

     *              ↓

     * wheel angular velocity

     *              ↓

     * wheel RPM

     *

     * RPM = V / (2*pi*r) * 60

     * ----------------------------------------------------- */

    const float mps_to_rpm =

        60.0f / (2.0f * PI_F * WHEEL_RADIUS_M);

    float rpm1 = v_M1 * mps_to_rpm;

    float rpm2 = v_M2 * mps_to_rpm;

    float rpm3 = v_M3 * mps_to_rpm;

    float rpm4 = v_M4 * mps_to_rpm;

    /* -----------------------------------------------------

     * Cari RPM terbesar absolut.

     *

     * Jika salah satu wheel > MAX_WHEEL_RPM,

     * semua wheel diskalakan dengan faktor yang sama.

     *

     * Ini PENTING agar arah gerakan mecanum tetap sama.

     * ----------------------------------------------------- */

    float max_rpm = fabsf(rpm1);

    if (fabsf(rpm2) > max_rpm) max_rpm = fabsf(rpm2);

    if (fabsf(rpm3) > max_rpm) max_rpm = fabsf(rpm3);

    if (fabsf(rpm4) > max_rpm) max_rpm = fabsf(rpm4);

    if (max_rpm > MAX_WHEEL_RPM)

    {

        float scale = MAX_WHEEL_RPM / max_rpm;

        rpm1 *= scale;

        rpm2 *= scale;

        rpm3 *= scale;

        rpm4 *= scale;

    }

    /* -----------------------------------------------------

     * Output IK -> target PID masing-masing motor

     * ----------------------------------------------------- */

    setpoint_rpm_M1 = rpm1;

    setpoint_rpm_M2 = rpm2;

    setpoint_rpm_M3 = rpm3;

    setpoint_rpm_M4 = rpm4;

}

/* =========================================================

 * STOP ALL MOTION

 * ========================================================= */

void Motion_Stop(void)

{

    /* Chassis command */

    cmd_vx_mps = 0.0f;

    cmd_vy_mps = 0.0f;

    cmd_wz_radps = 0.0f;

    /* PID setpoint */

    setpoint_rpm_M1 = 0.0f;

    setpoint_rpm_M2 = 0.0f;

    setpoint_rpm_M3 = 0.0f;

    setpoint_rpm_M4 = 0.0f;

    /* Direct PWM */

    pwm_M1 = 0;

    pwm_M2 = 0;

    pwm_M3 = 0;

    pwm_M4 = 0;

}

/* =========================================================

 * LOGICAL WHEEL PATTERN

 * =========================================================

 *

 * m1 = Front Left

 * m2 = Front Right

 * m3 = Rear Left

 * m4 = Rear Right

 *

 * value:

 * +1 = forward logical

 * -1 = backward logical

 *  0 = stop

 *

 * Logical direction sudah dinormalisasi sebelumnya.

 */

void Motion_SetWheelPattern(

        float m1,

        float m2,

        float m3,

        float m4)

{

    /* ================= DIRECT PWM ================= */

    if (control_mode == DRIVE_PWM)

    {

        pwm_M1 = (int16_t)(m1 * (float)test_pwm);

        pwm_M2 = (int16_t)(m2 * (float)test_pwm);

        pwm_M3 = (int16_t)(m3 * (float)test_pwm);

        pwm_M4 = (int16_t)(m4 * (float)test_pwm);

    }



    /* ================= RPM + PID ================= */

    else if (control_mode == DRIVE_RPM_PID)

    {

        setpoint_rpm_M1 = m1 * test_rpm;

        setpoint_rpm_M2 = m2 * test_rpm;

        setpoint_rpm_M3 = m3 * test_rpm;

        setpoint_rpm_M4 = m4 * test_rpm;

    }

}

/* =========================================================

 * ESTIMATE ROBOT YAW - FUSI GYRO + ENCODER

 * =========================================================

 *

 * CATATAN:

 *

 * Encoder memberi wz dari forward kinematics 4 roda. Nilainya

 * tidak melayang, tapi salah begitu roda mecanum slip.

 *

 * Gyro tidak peduli slip, tapi bias sisanya menumpuk saat

 * diintegrasikan. Complementary filter mengambil sisi baik

 * keduanya: gyro untuk gerakan cepat, encoder sebagai jangkar

 * jangka panjang.

 *

 * Rumus wz encoder:

 *

 * wz =

 * r / (4 * (lx + ly))

 *

 * x (-w1 + w2 - w3 + w4)

 *

 * w1..w4 dalam rad/s.

 */

void Update_Yaw(void)

{

    float L = robot_lx_m + robot_ly_m;

    /* Geometry belum diisi */

    if (L <= 0.0001f)

    {

        wz_wheel_radps = 0.0f;

        wz_gyro_radps = 0.0f;

        wz_est_radps = 0.0f;

        return;

    }

    /* RPM -> rad/s */

    float rpm_to_radps = TWO_PI_F / 60.0f;

    float w1 = rpm_M1 * rpm_to_radps;

    float w2 = rpm_M2 * rpm_to_radps;

    float w3 = rpm_M3 * rpm_to_radps;

    float w4 = rpm_M4 * rpm_to_radps;

    /* Forward kinematics - angular velocity robot */

    wz_wheel_radps =

        (WHEEL_RADIUS_M / (4.0f * L))

        *

        (-w1 + w2 - w3 + w4);

    /* Gyro hanya dipercaya kalau sensornya hidup DAN bias-nya sudah
     * dihitung. Tanpa dua-duanya, jatuh balik ke encoder murni --
     * perilaku lama -- daripada memasukkan offset mentah ke heading.
     */
    if (imu_connected && imu_gyro_calibrated)
    {
        wz_gyro_radps =
            IMU_GYRO_Z_SIGN * imu_gyro_z_dps * DEG_TO_RAD_F;

        wz_est_radps =
            YAW_FUSION_ALPHA * wz_gyro_radps +
            (1.0f - YAW_FUSION_ALPHA) * wz_wheel_radps;

        yaw_using_gyro = 1;
    }
    else
    {
        wz_gyro_radps = 0.0f;
        wz_est_radps  = wz_wheel_radps;
        yaw_using_gyro = 0;
    }

    /* Integrasi dengan control loop 10 ms */

    yaw_est_rad += wz_est_radps * PID_DT;

    yaw_est_deg = yaw_est_rad * RAD_TO_DEG_F;

}

/* =========================================================

 * LIVE EXPRESSION MOTION COMMAND

 * ========================================================= */

void Motion_Command_Update(void)

{

    static uint8_t last_motion_cmd = 255U;

    float diagonal_speed;

    /*

     * Deteksi ketika command baru diberikan.

     */

    if (motion_cmd != last_motion_cmd)

    {

        /* Apakah command baru adalah 360°? */

        if ((motion_cmd == MOTION_ROTATE_360_CCW) ||

            (motion_cmd == MOTION_ROTATE_360_CW))

        {

            turn360_start_yaw_rad = yaw_est_rad;

            turn360_progress_deg = 0.0f;

            turn360_active = 1U;

        }

        else

        {

            turn360_active = 0U;

            turn360_progress_deg = 0.0f;

        }

        last_motion_cmd = motion_cmd;

    }



    /* =====================================================

     * STOP

     * ===================================================== */

    if (motion_cmd == MOTION_STOP)

    {

        Motion_Stop();

        return;

    }



    /* =====================================================

     * DIRECT PWM / DIRECT RPM

     * ===================================================== */

    if ((control_mode == DRIVE_PWM) ||

        (control_mode == DRIVE_RPM_PID))

    {

        switch (motion_cmd)

        {

            /* MAJU */

            case MOTION_FORWARD:

                Motion_SetWheelPattern(

                        +1.0f,

                        +1.0f,

                        +1.0f,

                        +1.0f);

                break;



            /* MUNDUR */

            case MOTION_BACKWARD:

                Motion_SetWheelPattern(

                        -1.0f,

                        -1.0f,

                        -1.0f,

                        -1.0f);

                break;



            /* STRAFE KIRI */

            case MOTION_STRAFE_LEFT:

                Motion_SetWheelPattern(

                        -1.0f,

                        +1.0f,

                        +1.0f,

                        -1.0f);

                break;



            /* STRAFE KANAN */

            case MOTION_STRAFE_RIGHT:

                Motion_SetWheelPattern(

                        +1.0f,

                        -1.0f,

                        -1.0f,

                        +1.0f);

                break;



            /* DIAGONAL DEPAN KIRI

             *

             * M2 + M3 aktif

             */

            case MOTION_DIAG_FRONT_LEFT:

                Motion_SetWheelPattern(

                         0.0f,

                        +1.0f,

                        +1.0f,

                         0.0f);

                break;



            /* DIAGONAL DEPAN KANAN

             *

             * M1 + M4 aktif

             */

            case MOTION_DIAG_FRONT_RIGHT:

                Motion_SetWheelPattern(

                        +1.0f,

                         0.0f,

                         0.0f,

                        +1.0f);

                break;



            /* DIAGONAL BELAKANG KIRI */

            case MOTION_DIAG_BACK_LEFT:

                Motion_SetWheelPattern(

                        -1.0f,

                         0.0f,

                         0.0f,

                        -1.0f);

                break;



            /* DIAGONAL BELAKANG KANAN */

            case MOTION_DIAG_BACK_RIGHT:

                Motion_SetWheelPattern(

                         0.0f,

                        -1.0f,

                        -1.0f,

                         0.0f);

                break;



            /* ROTASI KIRI / CCW */

            case MOTION_ROTATE_CCW:

                Motion_SetWheelPattern(

                        -1.0f,

                        +1.0f,

                        -1.0f,

                        +1.0f);

                break;



            /* ROTASI KANAN / CW */

            case MOTION_ROTATE_CW:

                Motion_SetWheelPattern(

                        +1.0f,

                        -1.0f,

                        +1.0f,

                        -1.0f);

                break;



            /* 360° ditangani di bawah */

            case MOTION_ROTATE_360_CCW:

            case MOTION_ROTATE_360_CW:

                break;



            default:

                Motion_Stop();

                break;

        }

    }



    /* =====================================================

     * INVERSE KINEMATICS MODE

     * ===================================================== */

    else if (control_mode == DRIVE_IK_PID)

    {

        /*

         * Supaya total diagonal velocity tetap mendekati

         * test_linear_mps:

         *

         * Vx = V/sqrt(2)

         * Vy = V/sqrt(2)

         */

        diagonal_speed =

            test_linear_mps * SQRT_HALF_F;



        switch (motion_cmd)

        {

            /* MAJU */

            case MOTION_FORWARD:

                cmd_vx_mps = +test_linear_mps;

                cmd_vy_mps = 0.0f;

                cmd_wz_radps = 0.0f;

                break;



            /* MUNDUR */

            case MOTION_BACKWARD:

                cmd_vx_mps = -test_linear_mps;

                cmd_vy_mps = 0.0f;

                cmd_wz_radps = 0.0f;

                break;



            /* STRAFE KIRI */

            case MOTION_STRAFE_LEFT:

                cmd_vx_mps = 0.0f;

                cmd_vy_mps = +test_linear_mps;

                cmd_wz_radps = 0.0f;

                break;



            /* STRAFE KANAN */

            case MOTION_STRAFE_RIGHT:

                cmd_vx_mps = 0.0f;

                cmd_vy_mps = -test_linear_mps;

                cmd_wz_radps = 0.0f;

                break;



            /* DEPAN KIRI */

            case MOTION_DIAG_FRONT_LEFT:

                cmd_vx_mps = +diagonal_speed;

                cmd_vy_mps = +diagonal_speed;

                cmd_wz_radps = 0.0f;

                break;



            /* DEPAN KANAN */

            case MOTION_DIAG_FRONT_RIGHT:

                cmd_vx_mps = +diagonal_speed;

                cmd_vy_mps = -diagonal_speed;

                cmd_wz_radps = 0.0f;

                break;



            /* BELAKANG KIRI */

            case MOTION_DIAG_BACK_LEFT:

                cmd_vx_mps = -diagonal_speed;

                cmd_vy_mps = +diagonal_speed;

                cmd_wz_radps = 0.0f;

                break;



            /* BELAKANG KANAN */

            case MOTION_DIAG_BACK_RIGHT:

                cmd_vx_mps = -diagonal_speed;

                cmd_vy_mps = -diagonal_speed;

                cmd_wz_radps = 0.0f;

                break;



            /* ROTATE CCW */

            case MOTION_ROTATE_CCW:

                cmd_vx_mps = 0.0f;

                cmd_vy_mps = 0.0f;

                cmd_wz_radps =

                    +test_angular_radps;

                break;



            /* ROTATE CW */

            case MOTION_ROTATE_CW:

                cmd_vx_mps = 0.0f;

                cmd_vy_mps = 0.0f;

                cmd_wz_radps =

                    -test_angular_radps;

                break;



            case MOTION_ROTATE_360_CCW:

            case MOTION_ROTATE_360_CW:

                break;



            default:

                Motion_Stop();

                return;

        }



        /*

         * Convert Vx / Vy / Wz

         * menjadi RPM masing-masing wheel.

         */

        if ((motion_cmd != MOTION_ROTATE_360_CCW) &&

            (motion_cmd != MOTION_ROTATE_360_CW))

        {

            Mecanum_InverseKinematics(

                    cmd_vx_mps,

                    cmd_vy_mps,

                    cmd_wz_radps);

        }

    }



    /* =====================================================

     * AUTO ROTATE 360° CCW

     * ===================================================== */

    if ((motion_cmd == MOTION_ROTATE_360_CCW) &&

        (turn360_active == 1U))

    {

        float delta_yaw =

            yaw_est_rad - turn360_start_yaw_rad;

        turn360_progress_deg =

            fabsf(delta_yaw) * RAD_TO_DEG_F;



        /* Sudah hampir 360° */

        if (delta_yaw >=

            (TWO_PI_F - TURN_360_TOL_RAD))

        {

            Motion_Stop();

            turn360_active = 0U;

            motion_cmd = MOTION_STOP;

            last_motion_cmd = MOTION_STOP;

            return;

        }



        /* PWM */

        if (control_mode == DRIVE_PWM)

        {

            Motion_SetWheelPattern(

                    -1.0f,

                    +1.0f,

                    -1.0f,

                    +1.0f);

        }

        /* RPM PID */

        else if (control_mode == DRIVE_RPM_PID)

        {

            Motion_SetWheelPattern(

                    -1.0f,

                    +1.0f,

                    -1.0f,

                    +1.0f);

        }

        /* IK PID */

        else if (control_mode == DRIVE_IK_PID)

        {

            cmd_vx_mps = 0.0f;

            cmd_vy_mps = 0.0f;

            cmd_wz_radps =

                +test_angular_radps;

            Mecanum_InverseKinematics(

                    0.0f,

                    0.0f,

                    cmd_wz_radps);

        }

        return;

    }



    /* =====================================================

     * AUTO ROTATE 360° CW

     * ===================================================== */

    if ((motion_cmd == MOTION_ROTATE_360_CW) &&

        (turn360_active == 1U))

    {

        float delta_yaw =

            yaw_est_rad - turn360_start_yaw_rad;

        turn360_progress_deg =

            fabsf(delta_yaw) * RAD_TO_DEG_F;



        /* CW menghasilkan yaw negatif */

        if (delta_yaw <=

            -(TWO_PI_F - TURN_360_TOL_RAD))

        {

            Motion_Stop();

            turn360_active = 0U;

            motion_cmd = MOTION_STOP;

            last_motion_cmd = MOTION_STOP;

            return;

        }



        /* PWM */

        if (control_mode == DRIVE_PWM)

        {

            Motion_SetWheelPattern(

                    +1.0f,

                    -1.0f,

                    +1.0f,

                    -1.0f);

        }

        /* RPM PID */

        else if (control_mode == DRIVE_RPM_PID)

        {

            Motion_SetWheelPattern(

                    +1.0f,

                    -1.0f,

                    +1.0f,

                    -1.0f);

        }

        /* IK PID */

        else if (control_mode == DRIVE_IK_PID)

        {

            cmd_vx_mps = 0.0f;

            cmd_vy_mps = 0.0f;

            cmd_wz_radps =

                -test_angular_radps;

            Mecanum_InverseKinematics(

                    0.0f,

                    0.0f,

                    cmd_wz_radps);

        }

        return;

    }

}

void SetMotorPWM(uint8_t motor, int16_t pwm) {

    // motor: 1=M1, 2=M2, 3=M3, 4=M4

    // pwm: -700 to +700 safety ceiling (negative=reverse, positive=forward)

    TIM_HandleTypeDef *htim;

    uint32_t ch_rpwm, ch_lpwm;

    int8_t motor_dir = 1;

    // Determine timer and channels

    if (motor == 1) {

        htim = &htim2;

        ch_rpwm = TIM_CHANNEL_1;

        ch_lpwm = TIM_CHANNEL_2;

        motor_dir = MOTOR_DIR_M1;

    } else if (motor == 2) {

        htim = &htim2;

        ch_rpwm = TIM_CHANNEL_3;

        ch_lpwm = TIM_CHANNEL_4;

        motor_dir = MOTOR_DIR_M2;

    } else if (motor == 3) {

        htim = &htim3;

        ch_rpwm = TIM_CHANNEL_1;

        ch_lpwm = TIM_CHANNEL_2;

        motor_dir = MOTOR_DIR_M3;

    } else if (motor == 4) {

        htim = &htim3;

        ch_rpwm = TIM_CHANNEL_3;

        ch_lpwm = TIM_CHANNEL_4;

        motor_dir = MOTOR_DIR_M4;

    } else {

        return;

    }

    // Clamp PWM

    if (pwm > PWM_LIMIT_70_PERCENT) pwm = PWM_LIMIT_70_PERCENT;

    if (pwm < -PWM_LIMIT_70_PERCENT) pwm = -PWM_LIMIT_70_PERCENT;

    /* Logical direction -> physical BTS7960 direction */

    int16_t pwm_hw = pwm * motor_dir;

    /* Kirim arah hardware sebenarnya ke BTS7960 */

    if (pwm_hw >= 0)

    {

        __HAL_TIM_SET_COMPARE(htim, ch_rpwm, pwm_hw);

        __HAL_TIM_SET_COMPARE(htim, ch_lpwm, 0);

    }

    else

    {

        __HAL_TIM_SET_COMPARE(htim, ch_rpwm, 0);

        __HAL_TIM_SET_COMPARE(htim, ch_lpwm, -pwm_hw);

    }

}

// Dipanggil otomatis oleh HAL tiap TIM5 overflow (10ms sekali, 100Hz)

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)

{

    if (htim->Instance == TIM5)

    {

        // delta count sejak loop sebelumnya (10ms)

        int32_t d1 = enc_M1 - enc_M1_last;

        int32_t d2 = enc_M2 - enc_M2_last;

        int32_t d3 = enc_M3 - enc_M3_last;

        int32_t d4 = enc_M4 - enc_M4_last;

        enc_M1_last = enc_M1;

        enc_M2_last = enc_M2;

        enc_M3_last = enc_M3;

        enc_M4_last = enc_M4;

        // RPM wheel = (delta_count / counts_per_rev) * (60s / 0.01s)

        float rpm_M1_raw = ((float)d1 / COUNTS_PER_WHEEL_REV) * 6000.0f;
        float rpm_M2_raw = ((float)d2 / COUNTS_PER_WHEEL_REV) * 6000.0f;
        float rpm_M3_raw = ((float)d3 / COUNTS_PER_WHEEL_REV) * 6000.0f;
        float rpm_M4_raw = ((float)d4 / COUNTS_PER_WHEEL_REV) * 6000.0f;

        /* Low-pass RPM feedback sebelum PID */
        rpm_M1 += RPM_FILTER_ALPHA * (rpm_M1_raw - rpm_M1);
        rpm_M2 += RPM_FILTER_ALPHA * (rpm_M2_raw - rpm_M2);
        rpm_M3 += RPM_FILTER_ALPHA * (rpm_M3_raw - rpm_M3);
        rpm_M4 += RPM_FILTER_ALPHA * (rpm_M4_raw - rpm_M4);

        /* =====================================================

         * Estimate chassis angular velocity + yaw

         * dari encoder x4 empat roda

         * ===================================================== */

        Update_Yaw();

        /* =========================================================

         * COMMUNICATION FAILSAFE

         * ========================================================= */

        if ((control_source == CONTROL_SOURCE_ESP32) &&

            ((uart_failsafe_active == 1U) ||
             (emergency_stop_active == 1U)))

        {

            Robot_HardStop();

        }



        /* =========================================================

         * NORMAL PID CONTROL

         * ========================================================= */

        else if ((control_mode == DRIVE_RPM_PID) ||

                 (control_mode == DRIVE_IK_PID))

        {

            int16_t target_pwm_M1 = (int16_t)PID_Compute(
                &pid_M1,
                setpoint_rpm_M1,
                rpm_M1
            );

            int16_t target_pwm_M2 = (int16_t)PID_Compute(
                &pid_M2,
                setpoint_rpm_M2,
                rpm_M2
            );

            int16_t target_pwm_M3 = (int16_t)PID_Compute(
                &pid_M3,
                setpoint_rpm_M3,
                rpm_M3
            );

            int16_t target_pwm_M4 = (int16_t)PID_Compute(
                &pid_M4,
                setpoint_rpm_M4,
                rpm_M4
            );

            pwm_M1 = SlewPWM(pwm_M1, target_pwm_M1, PWM_SLEW_STEP);
            pwm_M2 = SlewPWM(pwm_M2, target_pwm_M2, PWM_SLEW_STEP);
            pwm_M3 = SlewPWM(pwm_M3, target_pwm_M3, PWM_SLEW_STEP);
            pwm_M4 = SlewPWM(pwm_M4, target_pwm_M4, PWM_SLEW_STEP);



            SetMotorPWM(1, pwm_M1);

            SetMotorPWM(2, pwm_M2);

            SetMotorPWM(3, pwm_M3);

            SetMotorPWM(4, pwm_M4);

        }

    }

}

// Hitung 1 langkah PID. Dipanggil per motor, tiap 10ms (PID_DT), dari

// HAL_TIM_PeriodElapsedCallback di atas.

// - setpoint    : target RPM

// - measurement : rpm_Mx hasil baca encoder saat ini

// - return      : nilai PWM (-700 s/d +700) yang harus di-apply ke motor

float PID_Compute(PID_t *pid, float setpoint, float measurement)

{

    /* Zero target = no motor command.

     * Hapus residual integral supaya motor tidak tetap bergerak

     * setelah joystick kembali netral.

     */

    if (fabsf(setpoint) < 0.01f)

    {

        pid->integral = 0.0f;

        pid->prev_measurement = measurement;

        return 0.0f;

    }

    float error = setpoint - measurement;

    // Deadband: error kecil dianggap 0 -> integral gak keisi terus & motor

    // gak "dithering" pas udah deket setpoint

    if (fabsf(error) < PID_DEADBAND_RPM)

    {

        error = 0.0f;

    }

    // Proportional

    float p_term = pid->Kp * error;

    // Integral (dihitung dulu di variabel sementara, buat anti-windup di bawah)

    float integral_temp = pid->integral + (pid->Ki * error * PID_DT);

    // Derivative-ON-MEASUREMENT (bukan on error) -> menghindari "derivative kick"

    // (lonjakan output) saat setpoint_rpm_Mx diubah tiba-tiba dari Live Expressions

    float derivative = -pid->Kd * (measurement - pid->prev_measurement) / PID_DT;

    float output = p_term + integral_temp + derivative;

    // Anti-windup: clamp output ke batas PWM, dan integral CUMA disimpan

    // kalau output belum saturasi (kalau udah mentok, integral dibekukan)

    if (output > pid->out_max)

    {

        output = pid->out_max;

    }

    else if (output < pid->out_min)

    {

        output = pid->out_min;

    }

    else

    {

        pid->integral = integral_temp;

    }

    pid->prev_measurement = measurement;

    return output;

}

static uint8_t ICM20948_SelectBank(uint8_t bank)
{
    uint8_t val = bank;
    return (HAL_I2C_Mem_Write(&hi2c1, imu_i2c_addr, ICM20948_REG_BANK_SEL,
              I2C_MEMADD_SIZE_8BIT, &val, 1, 100) == HAL_OK) ? 1 : 0;
}

static uint8_t ICM20948_WriteByte(uint8_t bank, uint8_t reg, uint8_t data)
{
    if (!ICM20948_SelectBank(bank)) return 0;
    return (HAL_I2C_Mem_Write(&hi2c1, imu_i2c_addr, reg,
              I2C_MEMADD_SIZE_8BIT, &data, 1, 100) == HAL_OK) ? 1 : 0;
}

static uint8_t ICM20948_ReadByte(uint8_t bank, uint8_t reg, uint8_t *data)
{
    if (!ICM20948_SelectBank(bank)) return 0;
    return (HAL_I2C_Mem_Read(&hi2c1, imu_i2c_addr, reg,
              I2C_MEMADD_SIZE_8BIT, data, 1, 100) == HAL_OK) ? 1 : 0;
}

// Init IMU: cari address (0x68 lalu 0x69), reset, wake up, cek WHO_AM_I,
// set range accel +-2g & gyro +-250dps (FS_SEL=00, DLPF aktif)
uint8_t ICM20948_Init(void)
{
    uint8_t data;
    uint8_t who = 0;

    imu_connected = 0;
    imu_init_error = 0;

    /* Auto detect I2C address */
    imu_i2c_addr = ICM20948_ADDR1;

    if (HAL_I2C_IsDeviceReady(&hi2c1, imu_i2c_addr, 3, 100) != HAL_OK)
    {
        imu_i2c_addr = ICM20948_ADDR2;

        if (HAL_I2C_IsDeviceReady(&hi2c1, imu_i2c_addr, 3, 100) != HAL_OK)
        {
            imu_init_error = 1;
            return 0;
        }
    }

    /* Select bank 0 */
    if (!ICM20948_SelectBank(ICM20948_BANK0))
    {
        imu_init_error = 2;
        return 0;
    }

    /* Device reset */
    data = 0x80;
    if (HAL_I2C_Mem_Write(&hi2c1, imu_i2c_addr,
            ICM20948_PWR_MGMT_1,
            I2C_MEMADD_SIZE_8BIT,
            &data, 1, 100) != HAL_OK)
    {
        imu_init_error = 3;
        return 0;
    }

    HAL_Delay(100);

    /* Wake up + auto clock */
    data = 0x01;
    if (HAL_I2C_Mem_Write(&hi2c1, imu_i2c_addr,
            ICM20948_PWR_MGMT_1,
            I2C_MEMADD_SIZE_8BIT,
            &data, 1, 100) != HAL_OK)
    {
        imu_init_error = 4;
        return 0;
    }

    HAL_Delay(20);

    /* Verify WHO_AM_I */
    if (!ICM20948_ReadByte(ICM20948_BANK0, ICM20948_WHO_AM_I, &who))
    {
        imu_init_error = 5;
        return 0;
    }

    imu_whoami = who;

    if (who != ICM20948_WHO_AM_I_VAL)
    {
        imu_init_error = 6;
        return 0;
    }

    /* Bank 2 configuration */
    if (!ICM20948_WriteByte(ICM20948_BANK2,
            ICM20948_GYRO_CONFIG_1,
            0x09))
    {
        imu_init_error = 7;
        return 0;
    }

    if (!ICM20948_WriteByte(ICM20948_BANK2,
            ICM20948_ACCEL_CONFIG,
            0x09))
    {
        imu_init_error = 8;
        return 0;
    }

    /* Return to bank 0 */
    if (!ICM20948_SelectBank(ICM20948_BANK0))
    {
        imu_init_error = 9;
        return 0;
    }

    imu_connected = 1;
    return 1;


    /*
     * BANK 0
     */

    data = ICM20948_BANK0;

    HAL_I2C_Mem_Write(
        &hi2c1,
        imu_i2c_addr,
        ICM20948_REG_BANK_SEL,
        I2C_MEMADD_SIZE_8BIT,
        &data,
        1,
        100
    );



    /*
     * WAKE UP SENSOR
     */

    data = 0x01;

    HAL_I2C_Mem_Write(
        &hi2c1,
        imu_i2c_addr,
        ICM20948_PWR_MGMT_1,
        I2C_MEMADD_SIZE_8BIT,
        &data,
        1,
        100
    );


    HAL_Delay(100);



    /*
     * BANK 2
     */

    data = ICM20948_BANK2;

    HAL_I2C_Mem_Write(
        &hi2c1,
        imu_i2c_addr,
        ICM20948_REG_BANK_SEL,
        I2C_MEMADD_SIZE_8BIT,
        &data,
        1,
        100
    );



    /*
     * GYRO ±500 DPS
     */

    data = 0x09;


    HAL_I2C_Mem_Write(
        &hi2c1,
        imu_i2c_addr,
        ICM20948_GYRO_CONFIG_1,
        I2C_MEMADD_SIZE_8BIT,
        &data,
        1,
        100
    );



    /*
     * ACCEL ±4G
     */

    data = 0x09;


    HAL_I2C_Mem_Write(
        &hi2c1,
        imu_i2c_addr,
        ICM20948_ACCEL_CONFIG,
        I2C_MEMADD_SIZE_8BIT,
        &data,
        1,
        100
    );



    /*
     * RETURN BANK 0
     */

    data = ICM20948_BANK0;


    HAL_I2C_Mem_Write(
        &hi2c1,
        imu_i2c_addr,
        ICM20948_REG_BANK_SEL,
        I2C_MEMADD_SIZE_8BIT,
        &data,
        1,
        100
    );


    return 1;

}

// Baca 6 byte accel + 6 byte gyro, konversi ke satuan g dan deg/s,
// lalu hitung roll & pitch dari vektor gravitasi.
void ICM20948_ReadAccelGyro(void)
{
    uint8_t buf[6];

    int16_t raw;


    if(!imu_connected)
    {
        imu_read_fail++;
        imu_last_error = 0xFFFF;
        return;
    }


    imu_read_ok++;



    /*
     * =========================
     * ACCELEROMETER
     * =========================
     */

    if(HAL_I2C_Mem_Read(
            &hi2c1,
            imu_i2c_addr,
            ICM20948_ACCEL_XOUT_H,
            I2C_MEMADD_SIZE_8BIT,
            buf,
            6,
            100) == HAL_OK)
    {

        imu_accel_ok++;


        raw = (int16_t)((buf[0]<<8) | buf[1]);
        imu_accel_x_g = (float)raw / ICM20948_ACCEL_SENS;


        raw = (int16_t)((buf[2]<<8) | buf[3]);
        imu_accel_y_g = (float)raw / ICM20948_ACCEL_SENS;


        raw = (int16_t)((buf[4]<<8) | buf[5]);
        imu_accel_z_g = (float)raw / ICM20948_ACCEL_SENS;

    }
    else
    {
        imu_accel_fail++;
        imu_last_error = HAL_I2C_GetError(&hi2c1);
    }




    /*
     * =========================
     * GYROSCOPE
     * =========================
     */

    if(HAL_I2C_Mem_Read(
            &hi2c1,
            imu_i2c_addr,
            ICM20948_GYRO_XOUT_H,
            I2C_MEMADD_SIZE_8BIT,
            buf,
            6,
            100) == HAL_OK)
    {

        imu_gyro_ok++;


        gyro_raw_x =
            (int16_t)((buf[0]<<8)|buf[1]);

        gyro_raw_y =
            (int16_t)((buf[2]<<8)|buf[3]);

        gyro_raw_z =
            (int16_t)((buf[4]<<8)|buf[5]);



        imu_gyro_x_dps =
            (float)gyro_raw_x / ICM20948_GYRO_SENS - imu_gyro_x_bias;


        imu_gyro_y_dps =
            (float)gyro_raw_y / ICM20948_GYRO_SENS - imu_gyro_y_bias;


        imu_gyro_z_dps =
            (float)gyro_raw_z / ICM20948_GYRO_SENS - imu_gyro_z_bias;

    }
    else
    {
        imu_gyro_fail++;
        imu_last_error = HAL_I2C_GetError(&hi2c1);
    }




    /*
     * ACCEL ANGLE
     */

    imu_roll_deg =
        atan2f(
            imu_accel_y_g,
            imu_accel_z_g
        ) * 57.2958f;



    imu_pitch_deg =
        atan2f(
            -imu_accel_x_g,
            sqrtf(
                imu_accel_y_g * imu_accel_y_g +
                imu_accel_z_g * imu_accel_z_g
            )
        ) * 57.2958f;

}

// Dipanggil tiap loop dari main() - membatasi pembacaan IMU sendiri
// jadi tiap 20ms (gak perlu baca tiap 10ms loop, IMU gak secepat itu perlu)
// Rata-ratakan pembacaan gyro saat robot DIAM untuk mendapat offset nol.
// Panggil sekali saat boot, setelah ICM20948_Init() berhasil.
// Naikkan `samples` kalau bias hasilnya masih goyang antar power-cycle.
uint8_t ICM20948_CalibrateGyro(uint16_t samples)
{
    int32_t sum_x = 0, sum_y = 0, sum_z = 0;
    uint16_t ok = 0;
    uint8_t buf[6];

    imu_gyro_calibrated = 0;
    imu_gyro_x_bias = 0.0f;
    imu_gyro_y_bias = 0.0f;
    imu_gyro_z_bias = 0.0f;

    if (!imu_connected || samples == 0) return 0;

    for (uint16_t i = 0; i < samples; i++)
    {
        if (HAL_I2C_Mem_Read(&hi2c1, imu_i2c_addr, ICM20948_GYRO_XOUT_H,
                I2C_MEMADD_SIZE_8BIT, buf, 6, 100) == HAL_OK)
        {
            sum_x += (int16_t)((buf[0]<<8)|buf[1]);
            sum_y += (int16_t)((buf[2]<<8)|buf[3]);
            sum_z += (int16_t)((buf[4]<<8)|buf[5]);
            ok++;
        }
        HAL_Delay(2);
    }

    // Bias dari sampel yang terlalu sedikit lebih berbahaya daripada tanpa bias.
    if (ok < samples / 2) return 0;

    imu_gyro_x_bias = ((float)sum_x / (float)ok) / ICM20948_GYRO_SENS;
    imu_gyro_y_bias = ((float)sum_y / (float)ok) / ICM20948_GYRO_SENS;
    imu_gyro_z_bias = ((float)sum_z / (float)ok) / ICM20948_GYRO_SENS;

    imu_gyro_calibrated = 1;
    return 1;
}

void ICM20948_Update(void)
{
    uint32_t now = HAL_GetTick();
    if ((now - imu_last_read_tick) >= IMU_READ_INTERVAL_MS)
    {
        imu_last_read_tick = now;
        ICM20948_ReadAccelGyro();
    }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */

  /* User can add his own implementation to report the HAL error return state */

  __disable_irq();

  while (1)

  {

  }

  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */

  /* User can add his own implementation to report the file name and line number,

     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */

  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
