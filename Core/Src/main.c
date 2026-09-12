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
#define MOTION_BACKWARD              2U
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

/* =========================================================
 * SERVO DS3235 35KG -- PA8 (TIM1_CH1)
 * =========================================================
 *
 * Timer TIM1 di-set 1MHz tick (prescaler 83 @ 84MHz), ARR 19999 ->
 * periode 20ms (50Hz), CCR1 langsung dalam satuan mikrodetik (1
 * tick = 1us). Standar sinyal servo hobi.
 *
 * NILAI PULSA MIN/MAX INI ASUMSI UMUM (500-2500us, dipakai banyak
 * servo digital modern termasuk kebanyakan DS3235) -- WAJIB
 * dicocokkan ke datasheet DS3235 Anda yang sebenarnya sebelum
 * dipercaya penuh. Kalau servo terasa "mentok"/berbunyi kasar di
 * salah satu ujung rentang sudut, itu tanda nilai ini perlu
 * disempitkan.
 */
#define SERVO_PULSE_MIN_US       500U    // sudut SERVO_ANGLE_MIN_DEG
#define SERVO_PULSE_MAX_US       2500U   // sudut SERVO_ANGLE_MAX_DEG

#define SERVO_ANGLE_MIN_DEG      0.0f
#define SERVO_ANGLE_MAX_DEG      180.0f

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

// Skala sesuai range yang di-set di ICM20948_Init(): accel +-4g, gyro +-500dps
#define ICM20948_ACCEL_SENS      8192.0f   // LSB per 1g
#define ICM20948_GYRO_SENS       65.5f     // LSB per 1 deg/s

#define IMU_READ_INTERVAL_MS     20        // polling IMU tiap 20ms (50Hz)

/* Timeout HAL_I2C_Mem_Read untuk ICM20948_ReadAccelGyro() SAJA (dipanggil
 * tiap iterasi main loop). Dulu 100ms per panggilan x 2 (accel+gyro) bisa
 * menahan main loop sampai 200ms sebelum sempat memanggil
 * UART_UpdateFailsafe(), sehingga bisa melebihi UART_TIMEOUT_MS (250ms).
 * 15ms x 2 = worst case 30ms, jauh lebih aman terhadap budget failsafe. */
#define IMU_I2C_READ_TIMEOUT_MS   15U

/* =========================================================
 * FIELD-ORIENTED CONTROL (translasi joystick kiri mengikuti
 * heading dunia/field, bukan heading robot)
 * ========================================================= */

/* IMU_YAW_SIGN dulu #define di sini -- sekarang jadi variabel
 * `imu_yaw_sign` (lihat bagian USER CODE BEGIN PV) supaya bisa
 * diubah langsung lewat Live Expressions saat kalibrasi (macro
 * #define tidak bisa dibaca/diubah lewat Live Expressions sama
 * sekali -- itu digantikan jadi teks oleh compiler sebelum
 * binary jadi, tidak pernah ada sebagai simbol di memori). */

/* Berapa kali BERTURUT-TURUT baca gyro gagal sebelum IMU dianggap
 * disconnected -> field-oriented turun otomatis ke robot-centric.
 * 10 x ~20ms polling interval = sekitar 200ms downtime sebelum
 * declared unhealthy. Jangan set terlalu kecil (1-2), nanti sekali
 * glitch I2C langsung jatuh ke robot-centric padahal cuma noise.
 *
 * DINAIKKAN dari 5 ke 10 setelah EMI shielding terpasang.
 * Alasannya: sebelum shielding, kegagalan I2C-nya masif/terus-menerus
 * -- menaikkan threshold saat itu berarti memaksa sistem memakai data
 * gyro yang genuinely rusak dalam jumlah besar (justru berbahaya untuk
 * field-oriented yang bergantung penuh ke heading akurat). Setelah
 * shielding, sisa kegagalan sifatnya sporadis/terisolasi -- threshold
 * yang lebih longgar jadi masuk akal supaya beberapa glitch tunggal
 * tidak langsung memicu disconnect + reconnect + reset state.
 *
 * TRADE-OFF: deteksi disconnect molor dari ~100ms ke ~200ms. Kalau IMU
 * memang benar-benar bermasalah (bukan cuma glitch), selama ~200ms itu
 * robot masih memakai heading terakhir yang mungkin sudah basi untuk
 * field-oriented, sedikit lebih lambat jatuh ke fallback robot-centric.
 * Kalau ternyata sisa flapping masih mengganggu, JANGAN naikkan lagi
 * tanpa alasan kuat -- akar masalahnya EMI (sudah terbukti lewat tes
 * shielding), dan menaikkan threshold terus-menerus cuma menyamarkan
 * gejalanya sambil menurunkan kualitas data yang dipercaya sistem. */
#define IMU_FAIL_THRESHOLD          10U

/* Interval antar percobaan reconnect saat IMU disconnected.
 * Jangan terlalu sering -- ICM20948_Init() blocking (reset delay dsb),
 * dan dipanggil dari main loop setelah UART failsafe check supaya
 * tidak menunda deteksi failsafe. */
#define IMU_RECONNECT_INTERVAL_MS   2000U

/* =========================================================
 * KALMAN FILTER -- FUSI KECEPATAN ROTASI (gyro + roda)
 * =========================================================
 *
 * Yang difusi adalah KECEPATAN rotasi (wz, rad/s), BUKAN sudut
 * yang sudah terintegrasi -- gyro dan estimasi dari roda dua-duanya
 * cuma pengukur kecepatan sesaat, bukan referensi sudut absolut
 * (beda dengan kompas/magnetometer). Fusi di level kecepatan lalu
 * diintegrasikan SEKALI ke robot_yaw_rad, bukan fusi dua sudut yang
 * masing-masing sudah drift sendiri-sendiri.
 *
 * SEMUA NILAI DI BAWAH INI BELUM DITUNING -- titik awal yang masuk
 * akal berdasarkan karakteristik sensor MEMS pada umumnya, sama
 * seperti gain PID/P-controller lain di file ini. Wajib diuji di
 * robot nyata: kalau heading terasa "lag" (telat merespons rotasi
 * cepat), turunkan IMU_KF_PROCESS_NOISE_Q. Kalau terasa "kasar"/
 * noisy, naikkan IMU_KF_GYRO_MEAS_NOISE_R dan/atau
 * IMU_KF_WHEEL_MEAS_NOISE_R.
 */

/* Q: seberapa besar kecepatan rotasi SEBENARNYA diasumsikan bisa
 * berubah antar siklus 10ms (rad/s)^2 per siklus. Terlalu kecil ->
 * filter lambat merespons rotasi cepat/tiba-tiba. Terlalu besar ->
 * filter jadi terlalu percaya sensor terbaru (kehilangan manfaat
 * fusi). CMD_ANGULAR_DECEL_RADPS2 (7.0 rad/s^2) x PID_DT (0.01s)
 * ~= 0.07 rad/s adalah batas atas perubahan wajar per siklus --
 * nilai Q di bawah ini jauh lebih kecil dari itu secara sengaja
 * (filter tetap smoothing, bukan sekadar meniru sinyal mentah). */
#define IMU_KF_PROCESS_NOISE_Q         0.0005f

/* R_gyro: variance noise pengukuran instan gyro (rad/s)^2.
 * Gyro MEMS umumnya cukup presisi untuk kecepatan SESAAT (masalah
 * utamanya bias/drift jangka panjang, sudah ditangani terpisah lewat
 * imu_gyro_z_bias_dps) -- nilai R di sini kecil, gyro cukup dipercaya
 * per-sampel. Setara std-dev ~0.5 deg/s. */
#define IMU_KF_GYRO_MEAS_NOISE_R       0.0000761f

/* R_wheel: variance noise estimasi kecepatan rotasi dari roda
 * (rad/s)^2. Lebih besar dari R_gyro secara sengaja -- estimasi dari
 * roda rentan slip, kuantisasi encoder, dan ketidakpastian geometri
 * (robot_lx_m/robot_ly_m), jadi kurang dipercaya per-sampel
 * dibanding gyro. Setara std-dev ~3 deg/s. */
#define IMU_KF_WHEEL_MEAS_NOISE_R      0.00274f

/* =========================================================
 * HEADING-LOCK -- koreksi drift heading saat operator TIDAK
 * sedang aktif memutar (cmd_wz netral)
 * =========================================================
 *
 * Terinspirasi arsitektur cascaded control PX4 (position/attitude
 * loop cuma aktif saat channel itu "null"/tidak diperintah aktif) --
 * di robot ini disederhanakan jadi satu loop P untuk heading saja.
 *
 * SEMUA NILAI DI BAWAH BELUM DITUNING -- titik awal yang masuk akal,
 * sama seperti gain lain di file ini. Wajib diuji di robot nyata.
 */

/* Toleransi (deadband): selisih heading di bawah ini dianggap noise,
 * TIDAK dikoreksi -- supaya tidak "gemetar" mengejar-ngejar noise
 * sensor. Analog dengan PID_DEADBAND_RPM di kontrol roda. */
#define HEADING_LOCK_DEADBAND_RAD       0.0175f   // ~1 derajat

/* Gain P: selisih heading (rad) dikali ini jadi koreksi wz (rad/s). */
#define HEADING_LOCK_KP                 1.0f      // (1/s)

/* Batas maksimum besar koreksi -- supaya efeknya SELALU halus, tidak
 * pernah jadi sentakan besar mendadak walau kebetulan errornya besar
 * (misal abis reconnect IMU). Setengah dari CMD_NEUTRAL_ANGULAR_RADPS
 * secara sengaja -- koreksi drift semestinya jauh lebih halus
 * daripada gerakan rotasi yang benar-benar diminta operator. */
#define HEADING_LOCK_MAX_CORRECTION_RADPS   0.025f

/* =========================================================
 * STATION-KEEPING / RETURN-TO-HOME
 * ========================================================= */

/* Radius toleransi posisi & heading dianggap "sudah sampai".
 * Longgarkan kalau odometry drift-nya lebih besar dari ini di
 * robot nyata (misalnya jadi oscillate terus tidak pernah settle). */
#define HOME_POS_TOLERANCE_M         0.05f   // 5 cm
#define HOME_YAW_TOLERANCE_RAD       0.05f   // ~3 derajat

/* Gain P-controller. BELUM DITUNING -- titik awal yang masuk akal
 * saja. Terlalu besar -> oscillate/overshoot saat mendekati home.
 * Terlalu kecil -> lambat sekali / tidak pernah masuk toleransi.
 * error (m atau rad) dikali gain ini jadi command (m/s atau rad/s),
 * lalu tetap di-clamp ke UART_MAX_LINEAR_MPS/UART_MAX_ANGULAR_RADPS. */
#define HOME_POS_KP                  0.6f    // (1/s)
#define HOME_YAW_KP                  1.5f    // (1/s)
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

/* =========================================================
 * KALIBRASI SKALA RPM PER MOTOR -- EDIT LANGSUNG VIA LIVE EXPRESSIONS
 * =========================================================
 *
 * COUNTS_PER_WHEEL_REV di atas itu SATU angka global, dipakai sama
 * untuk keempat roda -- padahal M1/M4 itu Tipe A dan M2/M3 Tipe B
 * (gearbox/motor beda batch, lihat mapping_motor.xlsx). Kalau rasio
 * gear sebenarnya sedikit beda antar tipe, PID mengejar RPM yang
 * TERUKUR benar, tapi kecepatan LINEAR sungguhan di lantai tetap
 * beda -- robot pikir semua roda sama cepat, padahal tidak. Ini
 * konsisten dengan drift ringan saat maju (4 tipe campur, efeknya
 * rata-rata) tapi jadi PARAH saat strafe (M1&M4 vs M2&M3 -- persis
 * mengelompok per tipe, bedanya jadi maksimal terlihat).
 *
 * rpm_scale_Mx mengalikan RPM MENTAH (sebelum filter/PID) tiap motor
 * -- default 1.0 (tidak ada koreksi). Naikkan sedikit (misal 1.02)
 * kalau motor itu SEBENARNYA berputar lebih cepat dari yang terukur
 * (PID akan menahannya lebih lambat supaya "kelihatan" sesuai
 * setpoint yang sama dengan roda lain). Turunkan sedikit (misal
 * 0.98) untuk efek sebaliknya.
 *
 * CARA KALIBRASI EMPIRIS (tanpa alat ukur eksternal): perintah
 * strafe kiri, amati arah drift secara visual. Kalau melenceng ke
 * SATU arah tertentu, itu menunjukkan salah satu tipe (A atau B)
 * secara EFEKTIF lebih cepat dari yang lain -- naikkan rpm_scale
 * utuk pasangan tipe yang terlihat "kalah" (lebih lambat), ATAU
 * turunkan pasangan yang "menang" (lebih cepat), sedikit demi
 * sedikit (misal step 0.01-0.02), ulangi tes strafe tiap perubahan,
 * sampai drift-nya minimal.
 * ========================================================= */
volatile float rpm_scale_M1 = 1.0f;   // Tipe A (Front Left)
volatile float rpm_scale_M2 = 1.0f;   // Tipe B (Front Right)
volatile float rpm_scale_M3 = 1.0f;   // Tipe B (Rear Left)
volatile float rpm_scale_M4 = 1.0f;   // Tipe A (Rear Right)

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
 * FIELD-ORIENTED HEADING STATE
 * =========================================================
 *
 * robot_yaw_rad: heading robot terintegrasi dari gyro Z (rad),
 * dipakai untuk memutar balik (vx,vy) field-frame dari joystick
 * kiri menjadi (vx,vy) body-frame sebelum masuk ke
 * Mecanum_InverseKinematics(). +CCW mengikuti konvensi +omega.
 *
 * SUMBER KEBENARAN status IMU tetap `imu_connected` (dideklarasikan
 * di bawah, dekat variabel IMU lain) -- dipakai baik oleh
 * ICM20948_ReadAccelGyro()/Update() maupun main loop untuk memutuskan
 * field-oriented aktif atau fallback ke robot-centric.
 */
volatile float robot_yaw_rad = 0.0f;

/* Polaritas gyro Z terhadap konvensi +omega = CCW yang dipakai kode
 * ini. BISA DIUBAH LANGSUNG LEWAT LIVE EXPRESSIONS saat robot masih
 * menyala -- tidak perlu edit kode/compile/flash ulang untuk coba
 * tanda + atau -.
 *
 * CARA KALIBRASI: putar robot 90 derajat berlawanan arah jarum jam
 * (CCW, dilihat dari atas) dengan tangan, amati robot_yaw_rad di
 * Live Expressions. Harus naik menuju ~+1.57 (pi/2). Kalau malah
 * turun ke ~-1.57, ubah nilai ini ke -1.0 langsung di Live
 * Expressions, ulangi test putar 90 derajat itu untuk konfirmasi
 * arahnya sudah benar. */
volatile float imu_yaw_sign = 1.0f;

/* Bias/offset gyro Z (deg/s), hasil kalibrasi diam di ICM20948_Init().
 * WAJIB dikurangi dari imu_gyro_z_dps sebelum diintegrasikan ke
 * robot_yaw_rad -- tanpa ini, robot_yaw_rad melenceng dari 0 walau
 * robot diam total (semua gyro MEMS punya zero-rate offset), dan
 * field-oriented jadi salah arah bahkan untuk command "maju" polos
 * setelah beberapa saat. */
volatile float imu_gyro_z_bias_dps = 0.0f;

/* =========================================================
 * KALMAN FILTER STATE -- fusi kecepatan rotasi gyro + roda
 * =========================================================
 *
 * imu_kf_wz_rad_s: estimasi TERBAIK kecepatan rotasi robot saat ini
 * (rad/s), hasil fusi gyro + roda. Ini yang diintegrasikan ke
 * robot_yaw_rad tiap 10ms di HAL_TIM_PeriodElapsedCallback -- BUKAN
 * gyro mentah lagi.
 *
 * imu_kf_variance: seberapa yakin filter terhadap imu_kf_wz_rad_s
 * saat ini (rad/s)^2. Bertambah tiap 10ms (process noise Q, filter
 * makin tidak yakin seiring waktu tanpa koreksi baru), berkurang
 * tiap kali ada koreksi baru dari gyro ATAU roda (measurement
 * update). Nilai awal besar (belum ada info sama sekali saat boot).
 *
 * PENTING: robot_yaw_rad sekarang TETAP ter-update dari estimasi
 * roda walau imu_connected==0 (gyro tidak berkontribusi koreksi
 * selama itu, tapi roda tetap mengoreksi tiap 10ms) -- degradasi
 * lebih halus dibanding sebelumnya (dulu integrasi berhenti total
 * saat gyro disconnect).
 *
 * DUA JALUR HEADING TERPISAH, DENGAN ALASAN:
 *
 * - robot_yaw_rad (fusi Kalman) dipakai untuk ODOMETRY & RETURN-TO-HOME
 *   (Chassis_IsDisplacedFromHome, Homing_ComputeCommand, akumulasi
 *   posisi di ISR). Di sini kontinuitas selama disconnect singkat itu
 *   berharga, dan pemakaiannya tidak terjadi SAAT robot sedang aktif
 *   dikendarai kombinasi translasi+rotasi (continuous re-home jalan
 *   selama joystick aktif, homing_active cuma nyala saat idle).
 *
 * - imu_gyro_only_yaw_rad (gyro MURNI, TANPA fusi roda) dipakai
 *   KHUSUS untuk transform field-oriented (Chassis_FieldToBody di
 *   main loop). Ini ditemukan perlu setelah field-oriented jadi tidak
 *   akurat pas kombinasi translasi+rotasi begitu Kalman filter
 *   ditambahkan -- estimasi roda (wz_est_radps) matematis memang
 *   membatalkan komponen translasi, TAPI itu cuma valid kalau roda
 *   tidak slip, dan slip jauh lebih mungkin terjadi saat kombinasi
 *   gerak dibanding rotasi murni. Mencemari heading yang dipakai
 *   utuk KEPUTUSAN KEMUDI real-time dengan data roda yang rawan slip
 *   itu berisiko, jadi untuk kebutuhan spesifik ini gyro murni
 *   (seperti sebelum Kalman filter ada) yang dipakai. */
volatile float imu_kf_wz_rad_s = 0.0f;
volatile float imu_kf_variance = 1.0f;

/* Heading gyro MURNI (rad), tanpa kontribusi estimasi roda sama
 * sekali -- lihat penjelasan di atas kenapa ini perlu terpisah dari
 * robot_yaw_rad. Diintegrasikan langsung di ICM20948_ReadAccelGyro()
 * pakai dt aktual (imu_yaw_last_tick), persis seperti robot_yaw_rad
 * sebelum Kalman filter ditambahkan. */
volatile float imu_gyro_only_yaw_rad = 0.0f;

/* dt integrasi imu_gyro_only_yaw_rad, dihitung dari tick AKTUAL
 * antar pembacaan gyro yang sukses (bukan asumsi tetap 20ms), supaya
 * jitter polling loop tidak menumpuk jadi error heading. 0 = belum
 * ada sampel sebelumnya. */
volatile uint32_t imu_yaw_last_tick = 0;

/* =========================================================
 * HEADING-LOCK STATE
 * =========================================================
 *
 * heading_lock_enabled: saklar SOFTWARE, bisa diubah langsung lewat
 * Live Expressions saat robot menyala (persis seperti imu_yaw_sign)
 * -- 0 = mati total (perilaku sama seperti sebelum fitur ini ada),
 * 1 = aktif.
 *
 * heading_lock_target_rad: heading target yang coba dipertahankan.
 * TERUS mengikuti imu_gyro_only_yaw_rad selama robot masih benar-benar
 * berputar (baik karena diperintah operator MAUPUN sisa momentum saat
 * deselerasi) -- baru "dibekukan" (berhenti di-update) setelah
 * smooth_wz_radps benar-benar ~0. Lihat logic-nya di main loop. */
volatile uint8_t heading_lock_enabled = 1U;
volatile float heading_lock_target_rad = 0.0f;

/* Gagal baca gyro BERTURUT-TURUT (reset tiap kali sukses).
 * Dipakai untuk health-downgrade imu_connected -> 0, lihat
 * IMU_FAIL_THRESHOLD. */
volatile uint32_t imu_consec_fail = 0;

/* Kapan terakhir kali main loop mencoba reconnect IMU
 * (ICM20948_Init() ulang) saat imu_connected == 0. */
volatile uint32_t imu_last_reconnect_attempt_ms = 0;

/* Berapa kali reconnect sukses sejak boot -- buat debug/Live Expressions. */
volatile uint32_t imu_reconnect_count = 0;

/* =========================================================
 * ODOMETRY & RETURN-TO-HOME STATE
 * =========================================================
 *
 * robot_x_m/robot_y_m: posisi robot hasil dead-reckoning
 * (field-frame), diakumulasi tiap 10ms di HAL_TIM_PeriodElapsedCallback
 * dari RPM roda terukur + robot_yaw_rad. Akurasinya terbatas (slip
 * roda + drift gyro menumpuk seiring waktu/jarak) -- JANGAN dipakai
 * untuk navigasi presisi, hanya cukup untuk "kira-kira balik ke
 * area yang sama".
 *
 * home_x_m/home_y_m/home_yaw_rad: target posisi+heading untuk
 * return-to-home. Default (0,0,0) = posisi boot (karena
 * robot_x_m/y_m/robot_yaw_rad juga mulai dari 0 saat boot).
 * Bisa ditimpa manual lewat command "SETHOME".
 */
volatile float robot_x_m = 0.0f;
volatile float robot_y_m = 0.0f;

volatile float home_x_m = 0.0f;
volatile float home_y_m = 0.0f;
volatile float home_yaw_rad = 0.0f;

/* 1 = robot sedang autonomous menuju home (lihat Homing_ComputeCommand()).
 * Diaktifkan HANYA lewat command "HOME,1" dari ESP32, dan otomatis
 * batal kalau: sudah sampai, IMU disconnect, ESTOP, atau joystick
 * disentuh (non-neutral) -- lihat komentar di masing-masing tempat. */
volatile uint8_t homing_active = 0U;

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
 * SERVO DS3235 -- EDIT LANGSUNG VIA LIVE EXPRESSIONS
 * =========================================================
 * Ubah nilainya (0-180) saat robot menyala untuk uji posisi/putaran
 * servo secara langsung, tanpa perlu compile ulang. Diterapkan ke
 * PWM tiap siklus main loop lewat Servo_SetAngle().
 */
volatile float servo_angle_deg = 90.0f;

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
 * ENCODER BASED YAW ESTIMATION
 *
 * Digunakan terutama untuk test rotate 360°.
 * Belum menggantikan IMU.
 * ========================================================= */
volatile float wz_est_radps = 0.0f;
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

/* Breakdown per jenis error HAL I2C (dari bitmask HAL_I2C_GetError()),
 * supaya kelihatan di Live Expressions tanpa perlu decode bitmask manual.
 * BERR (bus error) & TIMEOUT paling khas untuk gangguan elektrik/noise
 * (EMI dari motor, dsb). AF (acknowledge failure) lebih mengarah ke
 * sensor tidak merespons address-nya. ARLO (arbitration lost) khusus
 * multi-master, seharusnya tidak pernah muncul di setup single-master
 * ini -- kalau muncul, itu petunjuk lain lagi. */
volatile uint32_t imu_error_berr_count = 0;
volatile uint32_t imu_error_arlo_count = 0;
volatile uint32_t imu_error_af_count = 0;
volatile uint32_t imu_error_timeout_count = 0;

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

/* Baca HAL_I2C_GetError() dan pecah jadi counter per jenis error
 * (imu_error_berr_count dkk) -- dipanggil tiap kali baca accel/gyro
 * gagal, untuk diagnosa jenis kegagalan I2C tanpa decode bitmask manual. */
void IMU_TallyI2CError(void);

void SetMotorPWM(uint8_t motor, int16_t pwm);

/* Set posisi servo DS3235 (PA8/TIM1_CH1) dalam derajat (0-180,
 * di-clamp otomatis). Dipanggil tiap siklus main loop pakai
 * servo_angle_deg -- ubah variabel itu lewat Live Expressions untuk
 * uji posisi/putaran servo langsung, tanpa compile ulang. */
void Servo_SetAngle(float angle_deg);
float PID_Compute(PID_t *pid, float setpoint, float measurement);

/* Convert chassis velocity Vx, Vy, Wz menjadi target RPM 4 roda */
void Mecanum_InverseKinematics(float vx, float vy, float wz);

/* Rotasi vektor translasi field-frame (dunia) -> body-frame (robot)
 * memakai heading robot_yaw_rad. yaw_rad = 0 -> identity, artinya
 * body-frame == field-frame (dipakai sebagai fallback robot-centric
 * saat IMU tidak tersedia). */
void Chassis_FieldToBody(
        float vx_field,
        float vy_field,
        float yaw_rad,
        float *vx_body,
        float *vy_body);

/* Hitung cmd_vx_mps/cmd_vy_mps/cmd_wz_radps otonom menuju
 * (home_x_m, home_y_m, home_yaw_rad). Dipanggil dari main loop
 * selama homing_active==1, SETELAH failsafe/emergency check.
 * Bisa membatalkan homing_active sendiri (IMU hilang / sudah
 * sampai) -- lihat definisi fungsi untuk detail. */
void Homing_ComputeCommand(void);

/* Normalisasi sudut (rad) ke rentang [-pi, pi]. */
float Chassis_NormalizeAngle(float angle_rad);

/* 1 = posisi/heading robot sekarang di luar toleransi
 * HOME_POS_TOLERANCE_M/HOME_YAW_TOLERANCE_RAD terhadap
 * (home_x_m, home_y_m, home_yaw_rad). Dipakai main loop untuk
 * auto-trigger homing_active saat robot idle tapi ternyata
 * bergeser dari posisi terakhir yang sah. */
uint8_t Chassis_IsDisplacedFromHome(void);

void Motion_Command_Update(void);
void Motion_Stop(void);
void Motion_SetWheelPattern(
        float m1,
        float m2,
        float m3,
        float m4);

void Update_Yaw_From_Wheels(void);

/* Bus recovery manual untuk peripheral I2C1 STM32 -- BUKAN untuk masalah
 * di sisi sensor, tapi untuk kondisi "stuck BUSY" di peripheral I2C
 * STM32F4 itu sendiri (errata yang cukup dikenal), yang tidak bisa
 * dibebaskan sekadar dengan mengulang panggilan HAL_I2C_*. Dipanggil
 * sebelum tiap percobaan reconnect IMU, sebagai pencegahan, bukan cuma
 * saat sudah pasti macet (murah: ~20-25ms, dan reconnect sendiri cuma
 * dicoba tiap 2 detik). */
void I2C1_BusRecover(void);

uint8_t ICM20948_Init(void);
uint8_t ICM20948_CheckWHOAMI(void);
void ICM20948_ReadAccelGyro(void);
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
  MX_TIM1_Init();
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

  /* Servo DS3235 (PA8/TIM1_CH1) -- mulai di posisi tengah
   * (servo_angle_deg default 90 derajat, lihat deklarasinya). */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  Servo_SetAngle(servo_angle_deg);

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
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

	  /* =========================================================
	   * PROCESS UART (safety-critical: harus jalan duluan,
	   * sebelum operasi I2C IMU yang bisa blocking)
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
	          /* =====================================================
	           * STATION-KEEPING STATE MACHINE (otomatis, tanpa HOME,1)
	           *
	           * 3 kondisi saling eksklusif setiap siklus:
	           *
	           * [1] homing_active==1 -> lagi jalan otonom ke home,
	           *    Homing_ComputeCommand() menulis cmd_vx/vy/wz.
	           *
	           * [2] Joystick AKTIF (cmd non-netral) -> operator sedang
	           *    kendalikan robot. home_x/y/yaw TERUS mengikuti posisi
	           *    sekarang, supaya begitu stick dilepas, posisi itulah
	           *    yang jadi referensi baru -- bukan titik lama yang
	           *    bisa memicu auto-correct palsu melawan operasi normal.
	           *
	           * [3] Joystick netral DAN robot benar-benar berhenti fisik
	           *    (smooth_vx/vy/wz ~0, BUKAN sekadar cmd netral -- kalau
	           *    dicek pas masih coasting akibat ramp deceleration,
	           *    coasting itu sendiri bisa salah kedeteksi sebagai
	           *    "digeser") -> baru sah dievaluasi: kalau posisi/heading
	           *    di luar toleransi HOME_POS_TOLERANCE_M/HOME_YAW_TOLERANCE_RAD,
	           *    berarti ada yang menggerakkan robot ini SELAIN kendali
	           *    motor normal (didorong tangan, ditabrak, dsb) -> mulai
	           *    homing OTOMATIS, tidak perlu command apapun dari ESP32.
	           * ===================================================== */

	          if (homing_active == 1U)
	          {
	              Homing_ComputeCommand();
	          }
	          else if (Chassis_Command_IsNeutral() == 0U)
	          {
	              home_x_m = robot_x_m;
	              home_y_m = robot_y_m;
	              home_yaw_rad = robot_yaw_rad;
	          }
	          else if ((fabsf(smooth_vx_mps) < 0.003f) &&
	                   (fabsf(smooth_vy_mps) < 0.003f) &&
	                   (fabsf(smooth_wz_radps) < 0.010f))
	          {
	              if ((imu_connected == 1U) &&
	                  (Chassis_IsDisplacedFromHome() == 1U))
	              {
	                  homing_active = 1U;
	                  Homing_ComputeCommand();
	              }
	              else
	              {
	                  Robot_HardStop();
	              }
	          }
	          /* else: stick sudah netral tapi masih coasting -- belum
	           * dievaluasi digeser atau tidak, biarkan ramp di bawah
	           * lanjut turun ke nol seperti biasa. */

	          /* Acceleration/deceleration limiter */
	          Update_SmoothedCommand();

	          /* =====================================================
	           * HEADING-LOCK -- TRACKING TARGET
	           *
	           * Jalan SETIAP siklus, tidak peduli cabang mana yang aktif
	           * di bawah -- supaya target selalu konsisten dengan kondisi
	           * rotasi terkini.
	           *
	           * Selama robot masih benar-benar berputar (cmd_wz_radps
	           * non-netral ATAU smooth_wz_radps belum ~0 -- yang kedua
	           * ini penting supaya tidak "berkelahi" melawan sisa
	           * deselerasi sesaat setelah stick kanan dilepas), target
	           * TERUS mengikuti heading sekarang -- belum dibekukan.
	           * Begitu benar-benar berhenti berputar, berhenti di-update,
	           * otomatis "terkunci" di situ.
	           * ===================================================== */
	          {
	              uint8_t still_rotating =
	                  (fabsf(cmd_wz_radps) > CMD_NEUTRAL_ANGULAR_RADPS) ||
	                  (fabsf(smooth_wz_radps) > 0.010f);

	              if ((imu_connected == 1U) && (still_rotating == 1U))
	              {
	                  heading_lock_target_rad = imu_gyro_only_yaw_rad;
	              }
	          }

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
	              /* =====================================================
	               * FIELD-ORIENTED TRANSLATION
	               *
	               * smooth_vx_mps/smooth_vy_mps adalah target FIELD-FRAME
	               * (arah yang dimaksud operator lewat joystick kiri,
	               * independen dari kemana robot sedang menghadap).
	               * Diputar ke body-frame di sini, tiap siklus 10ms,
	               * pakai heading terbaru -- supaya saat wz (joystick
	               * kanan) diputar bersamaan, arah translasi tetap
	               * konsisten terhadap dunia, bukan ikut berputar
	               * mengikuti hidung robot.
	               *
	               * PAKAI imu_gyro_only_yaw_rad (gyro MURNI), BUKAN
	               * robot_yaw_rad (hasil fusi Kalman dengan roda) --
	               * estimasi roda rawan slip khususnya saat kombinasi
	               * translasi+rotasi (persis skenario field-oriented
	               * ini), dan mencemari heading yang dipakai untuk
	               * keputusan kemudi real-time itu berisiko. robot_yaw_rad
	               * (fusi) tetap dipakai di tempat lain (odometry,
	               * return-to-home) yang justru diuntungkan oleh
	               * kontinuitasnya saat IMU sempat disconnect.
	               *
	               * imu_connected == 0 -> yaw dipaksa 0 (identity),
	               * otomatis turun ke robot-centric (body == field)
	               * tanpa cabang kode terpisah.
	               * ===================================================== */

	              float yaw_for_transform =
	                  (imu_connected == 1U) ? imu_gyro_only_yaw_rad : 0.0f;

	              float body_vx_mps;
	              float body_vy_mps;

	              Chassis_FieldToBody(
	                  smooth_vx_mps,
	                  smooth_vy_mps,
	                  yaw_for_transform,
	                  &body_vx_mps,
	                  &body_vy_mps);

	              /* =====================================================
	               * HEADING-LOCK -- PENERAPAN KOREKSI
	               *
	               * Cuma aktif kalau: saklar ON, TIDAK sedang homing
	               * (Homing_ComputeCommand() sudah punya kontrol heading
	               * sendiri menuju home_yaw_rad -- dua P-controller
	               * menuju target berbeda akan saling berebut), dan IMU
	               * connected (butuh heading yang bisa dipercaya).
	               *
	               * wz_for_ik = smooth_wz_radps + koreksi kecil (dengan
	               * deadband & clamp) -- operator TETAP bisa override
	               * kapan saja cukup dengan menyentuh stick kanan (itu
	               * langsung membuat still_rotating=1 di atas, target
	               * ikut update lagi, error otomatis ~0).
	               * ===================================================== */

	              float wz_for_ik = smooth_wz_radps;

	              if ((heading_lock_enabled == 1U) &&
	                  (homing_active == 0U) &&
	                  (imu_connected == 1U))
	              {
	                  float heading_error = Chassis_NormalizeAngle(
	                      heading_lock_target_rad - imu_gyro_only_yaw_rad);

	                  if (fabsf(heading_error) > HEADING_LOCK_DEADBAND_RAD)
	                  {
	                      float correction = ClampFloat(
	                          heading_error * HEADING_LOCK_KP,
	                          -HEADING_LOCK_MAX_CORRECTION_RADPS,
	                          +HEADING_LOCK_MAX_CORRECTION_RADPS);

	                      wz_for_ik += correction;
	                  }
	              }

	              Mecanum_InverseKinematics(
	                  body_vx_mps,
	                  body_vy_mps,
	                  wz_for_ik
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

	  /* =========================================================
	   * SERVO DS3235 -- terapkan servo_angle_deg tiap siklus.
	   *
	   * Independen dari control_source (jalan baik di mode ESP32
	   * maupun Live Expressions) -- ubah servo_angle_deg lewat Live
	   * Expressions kapan saja untuk uji posisi/putaran servo, tanpa
	   * perlu compile ulang. Murah (satu register write), aman
	   * dipanggil tiap 10ms.
	   * ========================================================= */

	  Servo_SetAngle(servo_angle_deg);

	  /* =========================================================
	   * IMU UPDATE — sengaja diletakkan PALING TERAKHIR.
	   *
	   * Ini operasi I2C blocking (timeout beberapa ms per baca).
	   * Kalau diletakkan sebelum UART_ProcessCommand/UpdateFailsafe,
	   * satu kali IMU macet bisa menunda deteksi failsafe komunikasi
	   * ESP32 melebihi UART_TIMEOUT_MS. Lihat juga penurunan HAL
	   * I2C timeout di ICM20948_ReadAccelGyro() untuk membatasi
	   * worst-case blocking-nya.
	   * ========================================================= */

	  ICM20948_Update();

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

    /* Semua jalur hard-stop (failsafe UART, emergency, idle-neutral,
     * IMU hilang, sudah sampai home) HARUS membatalkan autonomous
     * homing juga -- kalau tidak, begitu failsafe/emergency selesai,
     * robot akan diam-diam lanjut jalan sendiri ke home tanpa command
     * HOME,1 baru dari operator. Satu titik sentral di sini supaya
     * tidak ada jalur hard-stop yang lupa membatalkannya. */
    homing_active = 0U;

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

/* Decode bitmask HAL_I2C_GetError() jadi counter per jenis error --
 * lihat komentar di deklarasi imu_error_*_count untuk arti tiap jenis. */
void IMU_TallyI2CError(void)
{
    uint32_t err = HAL_I2C_GetError(&hi2c1);

    if ((err & HAL_I2C_ERROR_BERR) != 0U)    { imu_error_berr_count++; }
    if ((err & HAL_I2C_ERROR_ARLO) != 0U)    { imu_error_arlo_count++; }
    if ((err & HAL_I2C_ERROR_AF) != 0U)      { imu_error_af_count++; }
    if ((err & HAL_I2C_ERROR_TIMEOUT) != 0U) { imu_error_timeout_count++; }

    imu_last_error = err;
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
     * EMERGENCY STOP PACKET (BERDIRI SENDIRI)
     *
     * ESP32/tool lain bisa mengirim:
     *   ESTOP,1  -> emergency ON
     *   ESTOP,0  -> emergency RELEASE
     *
     * CATATAN: sekarang ESP32 rutin (50Hz) menyematkan status
     * emergency ke field ke-5 paket VEL, bukan lagi lewat paket
     * "ESTOP," terpisah -- lihat komentar di parser VEL untuk
     * alasannya (race condition UART + Robot_HardStop() berulang
     * kalau tidak ada deteksi transisi). Command "ESTOP," ini tetap
     * dipertahankan untuk pemakaian SESEKALI (tool debug terpisah),
     * dengan deteksi transisi yang sama -- aman dikirim berulang
     * kalau suatu saat dipakai lagi secara rutin.
     * ===================================================== */
    if (strncmp(localBuffer, "ESTOP,", 6) == 0)
    {
        char state = localBuffer[6];
        uint8_t new_estop_state;

        if (state == '1')
        {
            new_estop_state = 1U;
        }
        else if (state == '0')
        {
            new_estop_state = 0U;
        }
        else
        {
            uart_invalid_packets++;
            return;
        }

        if (new_estop_state != emergency_stop_active)
        {
            emergency_stop_active = new_estop_state;
            emergency_toggle_count++;
            Robot_HardStop();
        }
        /* new_estop_state == emergency_stop_active -> penegasan
         * ulang status yang sama, tidak perlu HardStop lagi. */

        uart_last_rx_ms = HAL_GetTick();
        uart_failsafe_active = 0U;
        uart_valid_packets++;
        return;
    }

    /* =====================================================
     * YAWZERO PACKET
     *
     * ESP32 mengirim:
     *   YAWZERO\n
     *
     * Operator re-zero heading secara manual -- "arah hadap
     * robot SEKARANG" dijadikan referensi maju (field north)
     * untuk field-oriented control. Tidak menyentuh cmd_vx/vy/wz
     * atau emergency_stop_active, murni reset referensi heading.
     *
     * Reset DUA-DUANYA (robot_yaw_rad hasil fusi & imu_gyro_only_yaw_rad
     * gyro murni) supaya tetap konsisten satu sama lain -- kalau cuma
     * satu yang direset, dua variabel itu bisa langsung berbeda jauh
     * sejak saat ini, membingungkan perbandingan/debug ke depannya. */
    if (strncmp(localBuffer, "YAWZERO", 7) == 0)
    {
        robot_yaw_rad = 0.0f;
        imu_gyro_only_yaw_rad = 0.0f;

        uart_last_rx_ms = HAL_GetTick();
        uart_failsafe_active = 0U;
        uart_valid_packets++;
        return;
    }

    /* =====================================================
     * HOME PACKET -- mulai/batalkan return-to-home
     *
     * ESP32 mengirim:
     *   HOME,1  -> mulai autonomous return-to-home
     *   HOME,0  -> batalkan, kembali ke kendali manual
     *
     * HOME,1 DITOLAK (diabaikan) kalau IMU tidak connect --
     * tanpa heading yang valid, "home" tidak bisa diandalkan.
     * Robot tetap di kendali manual seperti biasa; paket tetap
     * dihitung valid (bukan uart_invalid_packets) karena
     * formatnya benar, cuma prasyaratnya belum terpenuhi.
     * ===================================================== */
    if (strncmp(localBuffer, "HOME,", 5) == 0)
    {
        char state = localBuffer[5];

        if (state == '1')
        {
            if ((imu_connected == 1U) &&
                (emergency_stop_active == 0U))
            {
                homing_active = 1U;
            }
        }
        else if (state == '0')
        {
            /* Robot_HardStop() sudah membatalkan homing_active,
             * ini eksplisit menghentikan gerak autonomous SEKARANG
             * juga (bukan menunggu siklus berikutnya). */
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

    /* =====================================================
     * SETHOME PACKET -- timpa home dengan posisi+heading sekarang
     *
     * ESP32 mengirim:
     *   SETHOME\n
     * ===================================================== */
    if (strncmp(localBuffer, "SETHOME", 7) == 0)
    {
        home_x_m = robot_x_m;
        home_y_m = robot_y_m;
        home_yaw_rad = robot_yaw_rad;

        uart_last_rx_ms = HAL_GetTick();
        uart_failsafe_active = 0U;
        uart_valid_packets++;
        return;
    }

    /* =====================================================
     * SERVO PACKET -- set posisi servo DS3235 (BERDIRI SENDIRI)
     *
     * ESP32/tool lain bisa mengirim:
     *   SERVO,<sudut>\n
     *
     * Contoh:
     *   SERVO,135.0
     *
     * Sudut di-clamp otomatis ke [SERVO_ANGLE_MIN_DEG,
     * SERVO_ANGLE_MAX_DEG] oleh Servo_SetAngle() yang sudah dipanggil
     * tiap siklus main loop -- di sini cukup timpa servo_angle_deg,
     * tidak perlu clamp dobel.
     *
     * PERINGATAN: JANGAN kirim paket ini SERING (misal tiap siklus
     * 50Hz) BERBARENGAN dengan paket VEL yang juga sering -- ISR UART
     * (HAL_UART_RxCpltCallback) cuma punya satu buffer/satu baris
     * siap-diproses; dua paket terpisah yang tiba berdekatan bisa
     * saling menimpa/hilang kalau main loop belum sempat memproses
     * yang pertama (pernah kejadian nyata: servo jadi delay beberapa
     * detik). Untuk update RUTIN yang sering (seperti kontrol R2/L2
     * dari joystick), tumpangkan ke field ke-4 paket VEL
     * (VEL,vx,vy,wz,servo_angle) seperti yang dipakai ESP32 sekarang
     * -- command SERVO,berdiri sendiri ini cukup untuk pemakaian
     * SESEKALI (misal dari tool debug terpisah).
     * ===================================================== */
    if (strncmp(localBuffer, "SERVO,", 6) == 0)
    {
        char *servo_ptr = &localBuffer[6];
        char *servo_endPtr;
        float parsed_angle = strtof(servo_ptr, &servo_endPtr);

        if (servo_endPtr == servo_ptr)
        {
            uart_invalid_packets++;
            return;
        }

        servo_angle_deg = parsed_angle;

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
     * PARSE SUDUT SERVO (OPSIONAL, field ke-4)
     *
     * Format lengkap sekarang: VEL,vx,vy,wz,servo_angle
     *
     * SENGAJA OPSIONAL -- kalau tidak ada field ke-4 (misal dari
     * tool/firmware ESP32 lama yang cuma kirim 3 field), paket VEL
     * tetap valid, servo_angle_deg cukup dibiarkan apa adanya (tidak
     * diubah). Digabung ke paket VEL yang sama (bukan paket
     * "SERVO," terpisah) supaya tidak ada race condition di UART --
     * ISR cuma punya satu buffer/satu baris siap-diproses, dua paket
     * terpisah yang dikirim berdekatan bisa saling menimpa/hilang
     * kalau main loop belum sempat memproses yang pertama.
     * ===================================================== */
    if (*endPtr == ',')
    {
        ptr = endPtr + 1;
        float parsed_servo_angle = strtof(ptr, &endPtr);

        if (endPtr != ptr)
        {
            servo_angle_deg = parsed_servo_angle;
        }
        /* endPtr==ptr (field ke-4 ada koma tapi tidak valid) -> paket
         * VEL-nya sendiri tetap dianggap valid, cuma servo_angle_deg
         * tidak diperbarui kali ini -- tidak perlu invalid_packets++,
         * itu cuma untuk kegagalan parse vx/vy/wz yang wajib ada. */

        /* =================================================
         * PARSE STATUS EMERGENCY (OPSIONAL, field ke-5)
         *
         * Format lengkap sekarang: VEL,vx,vy,wz,servo_angle,estop
         *
         * Digabung ke paket VEL yang sama supaya bisa dikirim ULANG
         * tiap siklus (50Hz) tanpa race condition UART -- alasan
         * yang SAMA dengan field servo di atas.
         *
         * PENTING: Robot_HardStop() HANYA dipanggil kalau statusnya
         * benar-benar BERUBAH (transisi 0->1 atau 1->0), bukan tiap
         * kali paket diterima. Dulu (waktu masih paket "ESTOP,"
         * terpisah yang cuma dikirim sekali) memanggil HardStop()
         * tiap paket itu aman. Begitu status ini ikut dikirim ulang
         * terus-menerus tiap siklus (supaya OFF sama robust-nya
         * dengan ON terhadap paket hilang), memanggil HardStop()
         * tanpa deteksi transisi akan memaksa motor ke nol 50x/detik
         * SETIAP siklus normal (estop=0 terus-menerus) -- persis bug
         * yang bikin robot tidak bisa jalan sama sekali sampai
         * ditemukan. Deteksi transisi ini yang membuatnya aman
         * dikirim berulang. */
        if (*endPtr == ',')
        {
            ptr = endPtr + 1;
            float parsed_estop = strtof(ptr, &endPtr);

            if (endPtr != ptr)
            {
                uint8_t new_estop_state =
                    (parsed_estop >= 0.5f) ? 1U : 0U;

                if (new_estop_state != emergency_stop_active)
                {
                    emergency_stop_active = new_estop_state;
                    emergency_toggle_count++;
                    Robot_HardStop();
                }
                /* new_estop_state == emergency_stop_active -> paket
                 * ini cuma menegaskan ulang status yang sama, TIDAK
                 * perlu HardStop lagi. */
            }
        }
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
     * OPERATOR OVERRIDE SAAT HOMING AKTIF
     *
     * Kalau joystick disentuh (non-neutral) selagi homing_active==1,
     * batalkan homing SEKARANG -- lapisan kedua selain ESTOP supaya
     * operator selalu bisa ambil alih kendali kapan saja tanpa harus
     * kirim HOME,0 dulu. Command joystick di bawah langsung dipakai
     * di siklus yang sama (tidak menunggu).
     *
     * Dicek terhadap ambang neutral yang SAMA dengan
     * Chassis_Command_IsNeutral(), supaya paket keepalive netral
     * (VEL,0,0,0 berkala dari ESP32 untuk menjaga failsafe) TIDAK
     * ikut membatalkan homing.
     * ===================================================== */
    if (homing_active == 1U)
    {
        uint8_t joystick_is_neutral =
            (fabsf(vx) <= CMD_NEUTRAL_LINEAR_MPS) &&
            (fabsf(vy) <= CMD_NEUTRAL_LINEAR_MPS) &&
            (fabsf(wz) <= CMD_NEUTRAL_ANGULAR_RADPS);

        if (joystick_is_neutral == 0U)
        {
            homing_active = 0U;
        }
    }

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
/* =========================================================
 * FIELD-FRAME -> BODY-FRAME ROTATION
 * =========================================================
 *
 * Rotasi standar 2D dengan konvensi +yaw = CCW (sama dengan
 * +omega = CCW di kode ini):
 *
 * vx_body =  vx_field*cos(yaw) + vy_field*sin(yaw)
 * vy_body = -vx_field*sin(yaw) + vy_field*cos(yaw)
 *
 * yaw_rad = 0 -> vx_body=vx_field, vy_body=vy_field (identity,
 * dipakai sebagai fallback robot-centric saat IMU tidak valid).
 *
 * wz (rotasi) TIDAK melalui fungsi ini -- rotasi selalu langsung
 * dari joystick kanan, independen dari heading.
 */
void Chassis_FieldToBody(
        float vx_field,
        float vy_field,
        float yaw_rad,
        float *vx_body,
        float *vy_body)
{
    float c = cosf(yaw_rad);
    float s = sinf(yaw_rad);

    *vx_body = (vx_field * c) + (vy_field * s);
    *vy_body = (-vx_field * s) + (vy_field * c);
}

/* =========================================================
 * RETURN-TO-HOME P-CONTROLLER
 * =========================================================
 *
 * Dipanggil dari main loop setiap siklus selama homing_active==1,
 * SETELAH failsafe/emergency check (jadi hard-stop tetap didahulukan
 * -- fungsi ini tidak pernah "menang" melawan failsafe/ESTOP).
 *
 * Menulis cmd_vx_mps/cmd_vy_mps/cmd_wz_radps (field-frame) --
 * lewat pipeline yang SAMA dengan command joystick biasa (ramp,
 * field->body transform, IK, PID). Tidak ada jalur kontrol
 * terpisah yang perlu dipercaya sendiri.
 *
 * CATATAN: dengan HOME_POS_KP/HOME_POS_TOLERANCE_M/HOME_YAW_KP/
 * HOME_YAW_TOLERANCE_RAD default di atas, command yang dihasilkan
 * turun di bawah ambang neutral (CMD_NEUTRAL_LINEAR_MPS/RADPS) HANYA
 * setelah sudah dalam toleransi arrival -- jadi arrival check di
 * bawah ini yang biasanya menutup homing duluan, bukan neutral-idle
 * check generik di main loop. Kalau gain diubah, urutan ini bisa
 * berubah; tidak berbahaya (dua-duanya berujung Robot_HardStop()),
 * cuma titik berhenti robot jadi sedikit berbeda.
 * ========================================================= */
void Homing_ComputeCommand(void)
{
    /* Tanpa heading yang valid, X/Y & arah "home" tidak bisa
     * diandalkan -- batalkan, jangan coba jalan buta. */
    if (imu_connected == 0U)
    {
        Robot_HardStop();
        return;
    }

    float error_x = home_x_m - robot_x_m;
    float error_y = home_y_m - robot_y_m;
    float distance = sqrtf((error_x * error_x) + (error_y * error_y));

    float error_yaw = Chassis_NormalizeAngle(home_yaw_rad - robot_yaw_rad);

    if ((distance <= HOME_POS_TOLERANCE_M) &&
        (fabsf(error_yaw) <= HOME_YAW_TOLERANCE_RAD))
    {
        /* Sudah sampai -> selesai, Robot_HardStop() otomatis
         * membatalkan homing_active juga (lihat definisinya). */
        Robot_HardStop();
        return;
    }

    cmd_vx_mps = ClampFloat(
        error_x * HOME_POS_KP,
        -UART_MAX_LINEAR_MPS,
        +UART_MAX_LINEAR_MPS);

    cmd_vy_mps = ClampFloat(
        error_y * HOME_POS_KP,
        -UART_MAX_LINEAR_MPS,
        +UART_MAX_LINEAR_MPS);

    cmd_wz_radps = ClampFloat(
        error_yaw * HOME_YAW_KP,
        -UART_MAX_ANGULAR_RADPS,
        +UART_MAX_ANGULAR_RADPS);
}

/* Normalisasi sudut ke [-pi, pi] -- dipakai supaya robot selalu
 * putar lewat jalur terpendek, bukan muter jauh-jauh ke arah salah. */
float Chassis_NormalizeAngle(float angle_rad)
{
    float a = angle_rad;

    while (a > PI_F)  { a -= TWO_PI_F; }
    while (a < -PI_F) { a += TWO_PI_F; }

    return a;
}

/* =========================================================
 * DETEKSI "DIGESER DARI HOME"
 * =========================================================
 *
 * Dipakai main loop untuk auto-trigger homing_active TANPA perlu
 * command HOME,1 -- hanya dipanggil saat robot benar-benar idle
 * (bukan sedang aktif dikendalikan joystick), jadi hasil "true"
 * di sini murni berarti "ada sesuatu SELAIN kendali motor normal
 * yang menggerakkan robot ini" (didorong tangan, ditabrak, dst).
 *
 * Threshold SAMA dengan HOME_POS_TOLERANCE_M/HOME_YAW_TOLERANCE_RAD
 * yang dipakai Homing_ComputeCommand() untuk "sudah sampai" --
 * sengaja disamakan supaya tidak ada zona mati/gap antara
 * "dianggap sudah di rumah" dan "dianggap sudah bergeser".
 * ========================================================= */
uint8_t Chassis_IsDisplacedFromHome(void)
{
    float error_x = home_x_m - robot_x_m;
    float error_y = home_y_m - robot_y_m;
    float distance = sqrtf((error_x * error_x) + (error_y * error_y));

    float error_yaw = Chassis_NormalizeAngle(home_yaw_rad - robot_yaw_rad);

    if ((distance > HOME_POS_TOLERANCE_M) ||
        (fabsf(error_yaw) > HOME_YAW_TOLERANCE_RAD))
    {
        return 1U;
    }

    return 0U;
}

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
 * ESTIMATE ROBOT YAW FROM 4 WHEEL RPM
 * =========================================================
 *
 * CATATAN:
 *
 * Ini encoder-based heading estimation.
 *
 * Karena roda mecanum dapat slip, nilai ini cocok untuk
 * testing tetapi bukan pengganti IMU untuk heading presisi.
 *
 * Rumus:
 *
 * wz =
 * r / (4 * (lx + ly))
 *
 * x (-w1 + w2 - w3 + w4)
 *
 * w1..w4 dalam rad/s.
 */
void Update_Yaw_From_Wheels(void)
{
    float L = robot_lx_m + robot_ly_m;

    /* Geometry belum diisi */
    if (L <= 0.0001f)
    {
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
    wz_est_radps =
        (WHEEL_RADIUS_M / (4.0f * L))
        *
        (-w1 + w2 - w3 + w4);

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

/* =========================================================
 * SERVO DS3235 -- PA8 (TIM1_CH1)
 * =========================================================
 *
 * angle_deg di-clamp ke [SERVO_ANGLE_MIN_DEG, SERVO_ANGLE_MAX_DEG],
 * dipetakan linear ke lebar pulsa [SERVO_PULSE_MIN_US,
 * SERVO_PULSE_MAX_US], lalu ditulis ke CCR1 TIM1 (satuan mikrodetik,
 * karena timer sudah di-set tick 1MHz/1us lewat prescaler 83).
 * ========================================================= */
void Servo_SetAngle(float angle_deg)
{
    float angle_clamped = ClampFloat(
        angle_deg,
        SERVO_ANGLE_MIN_DEG,
        SERVO_ANGLE_MAX_DEG);

    float angle_fraction =
        (angle_clamped - SERVO_ANGLE_MIN_DEG) /
        (SERVO_ANGLE_MAX_DEG - SERVO_ANGLE_MIN_DEG);

    uint16_t pulse_us = (uint16_t)(
        (float)SERVO_PULSE_MIN_US +
        (angle_fraction *
         (float)(SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US)));

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pulse_us);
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
        // Dikalikan rpm_scale_Mx untuk koreksi kalibrasi per motor
        // (lihat komentar di deklarasi rpm_scale_M1..M4).
        float rpm_M1_raw = ((float)d1 / COUNTS_PER_WHEEL_REV) * 6000.0f * rpm_scale_M1;
        float rpm_M2_raw = ((float)d2 / COUNTS_PER_WHEEL_REV) * 6000.0f * rpm_scale_M2;
        float rpm_M3_raw = ((float)d3 / COUNTS_PER_WHEEL_REV) * 6000.0f * rpm_scale_M3;
        float rpm_M4_raw = ((float)d4 / COUNTS_PER_WHEEL_REV) * 6000.0f * rpm_scale_M4;

        /* Low-pass RPM feedback sebelum PID */
        rpm_M1 += RPM_FILTER_ALPHA * (rpm_M1_raw - rpm_M1);
        rpm_M2 += RPM_FILTER_ALPHA * (rpm_M2_raw - rpm_M2);
        rpm_M3 += RPM_FILTER_ALPHA * (rpm_M3_raw - rpm_M3);
        rpm_M4 += RPM_FILTER_ALPHA * (rpm_M4_raw - rpm_M4);

        /* =====================================================
         * Estimate chassis angular velocity + yaw
         * dari encoder x4 empat roda
         * ===================================================== */
        Update_Yaw_From_Wheels();

        /* =========================================================
         * KALMAN PREDICT + UPDATE (roda) + INTEGRASI -- tiap 10ms
         * =========================================================
         *
         * Predict: imu_kf_variance selalu bertambah tiap siklus
         * (process noise Q) -- filter "kurang yakin" seiring waktu
         * tanpa koreksi baru, wajar untuk model random-walk kecepatan
         * rotasi.
         *
         * Update (roda): SELALU tersedia tiap 10ms (beda dengan gyro
         * yang async ~20ms lewat I2C) -- robot_yaw_rad karena itu
         * tetap ter-update walau gyro sedang disconnect, cuma dengan
         * sumber roda saja (lihat komentar di deklarasi
         * imu_kf_wz_rad_s untuk detail degradasinya).
         *
         * Integrasi: pakai imu_kf_wz_rad_s (hasil fusi terkini) x
         * PID_DT (10ms tetap, presisi dari hardware timer) -- bukan
         * lagi dt_s dari HAL_GetTick() seperti versi sebelum Kalman.
         *
         * Digerbang L>0.0001 sama seperti Update_Yaw_From_Wheels()
         * sendiri -- kalau geometri robot belum diisi, wz_est_radps
         * default 0, dan tanpa guard ini Kalman update akan menarik
         * imu_kf_wz_rad_s ke 0 terus-menerus secara salah (geometri
         * kosong bukan berarti robot benar-benar diam).
         * ========================================================= */
        {
            float L_kf = robot_lx_m + robot_ly_m;

            if (L_kf > 0.0001f)
            {
                imu_kf_variance += IMU_KF_PROCESS_NOISE_Q;

                float kf_gain_wheel =
                    imu_kf_variance /
                    (imu_kf_variance + IMU_KF_WHEEL_MEAS_NOISE_R);

                imu_kf_wz_rad_s +=
                    kf_gain_wheel * (wz_est_radps - imu_kf_wz_rad_s);

                imu_kf_variance *= (1.0f - kf_gain_wheel);

                robot_yaw_rad += imu_kf_wz_rad_s * PID_DT;

                /* Jaga robot_yaw_rad tetap dalam rentang wajar supaya
                 * presisi float tidak menurun setelah robot berputar
                 * ratusan/ribuan kali dalam sesi yang sangat panjang.
                 * cosf/sinf periodik, jadi wrap ini tidak mengubah
                 * hasil Chassis_FieldToBody(). */
                robot_yaw_rad = fmodf(robot_yaw_rad, TWO_PI_F);
            }
        }

        /* =========================================================
         * ODOMETRY -- dead-reckoning posisi X,Y (field-frame)
         *
         * Forward kinematics = kebalikan dari Mecanum_InverseKinematics().
         * Dipakai RPM TERUKUR (bukan setpoint) supaya odometry
         * merefleksikan gerak sebenarnya, bukan cuma apa yang diminta.
         *
         * HANYA dipakai untuk return-to-home (lihat Homing_ComputeCommand()
         * dan HOME_POS_TOLERANCE_M) -- akurasinya terbatas, slip roda &
         * drift gyro menumpuk. Jangan dipakai untuk navigasi presisi.
         * ========================================================= */
        {
            float L_odom = robot_lx_m + robot_ly_m;

            if (L_odom > 0.0001f)
            {
                const float rpm_to_mps =
                    (TWO_PI_F * WHEEL_RADIUS_M) / 60.0f;

                float v1 = rpm_M1 * rpm_to_mps;
                float v2 = rpm_M2 * rpm_to_mps;
                float v3 = rpm_M3 * rpm_to_mps;
                float v4 = rpm_M4 * rpm_to_mps;

                /* Forward kinematics (kebalikan IK) -> body-frame */
                float body_vx_meas = (v1 + v2 + v3 + v4) / 4.0f;
                float body_vy_meas = (-v1 + v2 + v3 - v4) / 4.0f;

                /* =====================================================
                 * PERBAIKAN: JANGAN paksa yaw=0 saat imu_connected==0.
                 *
                 * Dulu di sini yaw dipaksa 0 kalau disconnect, meniru
                 * fallback robot-centric yang dipakai untuk MENERJEMAHKAN
                 * command joystick baru (itu keputusan keselamatan yang
                 * masuk akal -- "kalau tidak bisa percaya heading, jangan
                 * coba pakai field-oriented untuk gerakan yang BARU
                 * diperintahkan").
                 *
                 * TAPI odometry ini beda konteks -- ini bukan menentukan
                 * gerakan baru, ini cuma mencatat pasif "gerakan yang
                 * SUDAH terjadi". robot_yaw_rad (yang sekarang TIDAK
                 * direset saat disconnect, cuma berhenti di-update)
                 * adalah tebakan terbaik yang tersedia soal heading
                 * sebenarnya -- jauh lebih akurat daripada asumsi 0.
                 *
                 * Ini relevan khusus untuk jendela singkat pas
                 * Robot_HardStop() baru saja memerintahkan PWM=0 tapi
                 * roda masih ada sisa putaran (inersia) sebelum
                 * benar-benar diam -- rpm_Mx terukur masih sedikit
                 * nonzero sesaat, dan sisa gerakan itu sekarang dicatat
                 * ke arah field yang benar (pakai heading terakhir),
                 * bukan salah arah karena dipaksa heading=0. */
                float yaw_for_odom = robot_yaw_rad;

                float c = cosf(yaw_for_odom);
                float s = sinf(yaw_for_odom);

                /* Body -> field (kebalikan Chassis_FieldToBody) */
                float field_vx = (body_vx_meas * c) - (body_vy_meas * s);
                float field_vy = (body_vx_meas * s) + (body_vy_meas * c);

                robot_x_m += field_vx * PID_DT;
                robot_y_m += field_vy * PID_DT;
            }
        }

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

/* =========================================================
 * I2C1 BUS RECOVERY (STM32 peripheral, bukan sensor)
 * =========================================================
 *
 * Peripheral I2C klasik STM32F4 bisa "macet" (BUSY flag nyangkut)
 * setelah satu kali error/timeout di tengah transaksi -- HAL_I2C_DeInit()
 * + HAL_I2C_Init() ulang TIDAK selalu cukup membebaskannya (errata yang
 * cukup dikenal). Solusinya: lepas kendali AF dari pin, toggle SCL
 * manual sampai 9x supaya slave manapun yang menahan SDA melepaskannya,
 * bangkitkan kondisi STOP manual, baru inisialisasi ulang peripheral.
 *
 * Dipanggil dari ICM20948_Update() SEBELUM tiap percobaan reconnect --
 * sebagai pencegahan (murah, ~20-25ms), bukan menunggu bukti pasti
 * peripheral macet (yang sulit dideteksi dari level HAL biasa).
 *
 * CATATAN: pin di-hardcode ke PB6 (SCL) / PB7 (SDA) sesuai I2C1 di
 * project ini. Kalau nanti pin I2C1 dipindah di CubeMX, sesuaikan juga
 * di sini.
 * ========================================================= */
void I2C1_BusRecover(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    uint8_t i;

    /* Lepas kendali AF dari peripheral supaya pin bisa dipakai sebagai
     * GPIO biasa untuk toggle manual. */
    HAL_I2C_DeInit(&hi2c1);

    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;  /* SCL, SDA */
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* Lepas SDA (biarkan pull-up menariknya HIGH), lalu toggle SCL
     * sampai 9x -- cukup untuk memaksa slave manapun yang sedang
     * menahan SDA LOW di tengah transaksi byte untuk menyelesaikan
     * dan melepaskannya. Berhenti lebih awal begitu SDA sudah HIGH. */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);

    for (i = 0U; i < 9U; i++)
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        HAL_Delay(1);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        HAL_Delay(1);

        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_SET)
        {
            break;
        }
    }

    /* Bangkitkan kondisi STOP manual: SDA LOW->HIGH selagi SCL HIGH. */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
    HAL_Delay(1);

    /* =========================================================
     * INISIALISASI ULANG I2C1 -- LANGSUNG, BUKAN LEWAT MX_I2C1_Init()
     *
     * MX_I2C1_Init() versi generated CubeMX (di i2c.c) memanggil
     * Error_Handler() kalau HAL_I2C_Init() gagal:
     *
     *   if (HAL_I2C_Init(&hi2c1) != HAL_OK) { Error_Handler(); }
     *
     * dan Error_Handler() di project ini = __disable_irq(); while(1){} --
     * MEMBEKUKAN SELURUH MCU SELAMANYA (UART, PID, motor, ESTOP, semuanya
     * ikut mati, tidak ada jalan pulih selain cabut-colok power).
     *
     * Fungsi ini dipanggil dari dalam LOOP RETRY reconnect (tiap 2 detik
     * selama IMU disconnected) -- kalau bus masih dalam kondisi buruk
     * saat percobaan ini, HAL_I2C_Init() gagal itu WAJAR dan HARUS
     * ditangani dengan lembut (coba lagi 2 detik berikutnya), BUKAN
     * membekukan seluruh robot. Makanya di sini kita duplikasi parameter
     * init yang sama seperti i2c.c, lalu cek HAL_I2C_Init() sendiri --
     * gagal ya sudah, imu_connected tetap 0, coba lagi nanti.
     *
     * PENTING -- SINKRONISASI MANUAL: kalau Anda ubah setting I2C1
     * (Clock Speed, Duty Cycle, dst) di CubeMX lalu Generate Code lagi,
     * i2c.c akan berubah tapi blok ini TIDAK ikut ter-update otomatis
     * (ini di luar area yang di-generate ulang CubeMX). Samakan manual
     * kalau itu terjadi -- per project ini saat ini: ClockSpeed=100000
     * (Standard Mode 100kHz -- FYI project Anda TERNYATA sudah di
     * 100kHz, bukan 400kHz seperti yang saya kira sebelumnya dari
     * baca .ioc saja, jadi saran saya coba turunkan ke 100kHz itu
     * sebenarnya sudah otomatis terpenuhi).
     * ========================================================= */
    hi2c1.Instance = I2C1;
    hi2c1.Init.ClockSpeed = 100000;
    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
    {
        /* Gagal re-init peripheral I2C1 itu sendiri (BUKAN gagal
         * ketemu sensor -- itu urusan ICM20948_Init() setelah ini).
         * imu_init_error=99 dipakai sebagai kode khusus penanda ini,
         * beda dari imu_init_error 1-9 yang berasal dari dalam
         * ICM20948_Init(). imu_connected TETAP 0 (memang sudah 0
         * karena kita di cabang disconnected) -- ICM20948_Update()
         * akan coba lagi IMU_RECONNECT_INTERVAL_MS berikutnya. */
        imu_init_error = 99U;
    }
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
// set range accel +-4g & gyro +-500dps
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

    /* Bank 2 configuration
     *
     * PERBAIKAN: register value 0x09 = DLPFCFG=001, FS_SEL=00, FCHOICE=1.
     * FS_SEL=00 artinya chip di-set ke rentang TERKECIL (gyro ±250dps,
     * accel ±2g) -- BUKAN ±500dps/±4g seperti asumsi ICM20948_GYRO_SENS
     * dan ICM20948_ACCEL_SENS di bawah. Itu menyebabkan semua pembacaan
     * gyro & accel terbaca 2x lebih besar dari nilai sebenarnya.
     *
     * 0x0B = DLPFCFG=001 (sama), FS_SEL=01, FCHOICE=1
     *      -> gyro ±500dps (sensitivitas 65.5 LSB/dps, cocok dengan
     *         ICM20948_GYRO_SENS)
     *      -> accel ±4g (sensitivitas 8192 LSB/g, cocok dengan
     *         ICM20948_ACCEL_SENS)
     *
     * WAJIB verifikasi ulang di hardware (putar 90° fisik, bandingkan
     * imu_gyro_z_dps terintegrasi) sebelum dipercaya penuh.
     */
    if (!ICM20948_WriteByte(ICM20948_BANK2,
            ICM20948_GYRO_CONFIG_1,
            0x0B))
    {
        imu_init_error = 7;
        return 0;
    }

    if (!ICM20948_WriteByte(ICM20948_BANK2,
            ICM20948_ACCEL_CONFIG,
            0x0B))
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

    /* =========================================================
     * KALIBRASI BIAS GYRO Z (zero-rate offset)
     *
     * Semua gyro MEMS punya bias walau diam sempurna (bukan 0
     * persis). Tanpa dikurangi, bias ini terintegrasi terus-menerus
     * ke robot_yaw_rad walau robot tidak berputar sama sekali --
     * field-oriented jadi salah arah lama-lama, bahkan untuk
     * command "maju" polos (bukan cuma saat kombinasi rotasi).
     *
     * PENTING: fungsi ini dipanggil baik saat boot MAUPUN saat
     * reconnect otomatis -- dan reconnect bisa terjadi KAPAN SAJA,
     * termasuk di tengah robot sedang dikendarai aktif pakai stik
     * (sudah terbukti dari kasus sebelumnya: imu_connected bisa
     * bolak-balik pas motor jalan). Kalau kalibrasi dipaksa jalan
     * selagi robot benar-benar berputar/bergerak, yang tersampel
     * BUKAN bias, tapi kecepatan rotasi sungguhan -- dan itu akan
     * disimpan seolah-olah bias, mencemari robot_yaw_rad untuk
     * sisa sesi koneksi itu.
     *
     * Makanya kalibrasi HANYA dijalankan kalau robot benar-benar
     * diam (kriteria sama dengan "berhenti fisik" yang dipakai di
     * tempat lain: command netral DAN smooth_vx/vy/wz sudah ~0,
     * bukan sekadar stick baru dilepas). Kalau tidak diam, LEWATI
     * kalibrasi dan pertahankan imu_gyro_z_bias_dps yang lama --
     * nilai lama (walau makin basi) jauh lebih aman daripada nilai
     * baru yang tercemar data gerak sungguhan.
     * ========================================================= */
    {
        uint8_t robot_is_stationary =
            (Chassis_Command_IsNeutral() == 1U) &&
            (fabsf(smooth_vx_mps) < 0.003f) &&
            (fabsf(smooth_vy_mps) < 0.003f) &&
            (fabsf(smooth_wz_radps) < 0.010f);

        if (robot_is_stationary == 1U)
        {
            const uint8_t GYRO_BIAS_SAMPLES = 30U;
            float sum_dps = 0.0f;
            uint8_t got = 0U;
            uint8_t i;

            for (i = 0U; i < GYRO_BIAS_SAMPLES; i++)
            {
                uint8_t buf[6];

                if (HAL_I2C_Mem_Read(
                        &hi2c1,
                        imu_i2c_addr,
                        ICM20948_GYRO_XOUT_H,
                        I2C_MEMADD_SIZE_8BIT,
                        buf,
                        6,
                        IMU_I2C_READ_TIMEOUT_MS) == HAL_OK)
                {
                    int16_t raw_z = (int16_t)((buf[4] << 8) | buf[5]);
                    sum_dps += (float)raw_z / ICM20948_GYRO_SENS;
                    got++;
                }

                HAL_Delay(10);
            }

            if (got > 0U)
            {
                imu_gyro_z_bias_dps = sum_dps / (float)got;
            }
            /* got==0 -> semua sampel gagal (bus masih belum sehat) --
             * pertahankan bias lama juga di sini, sama seperti kasus
             * "robot tidak diam": nilai lama lebih aman daripada 0.0f
             * paksa, yang bisa lebih buruk kalau bias sebenarnya besar. */
        }
        /* else: robot sedang bergerak -- lewati kalibrasi, pertahankan
         * imu_gyro_z_bias_dps yang ada (dari boot atau reconnect
         * sebelumnya yang berhasil kalibrasi saat diam). */
    }

    imu_connected = 1;
    return 1;
}

// Baca 6 byte accel + 6 byte gyro, konversi ke satuan g dan deg/s,
// lalu hitung roll & pitch dari vektor gravitasi.
void ICM20948_ReadAccelGyro(void)
{
    /* =========================================================
     * SATU TRANSAKSI I2C GABUNGAN (accel + gyro), BUKAN DUA TERPISAH
     *
     * ACCEL_XOUT_H (0x2D) dan GYRO_XOUT_H (0x33) TERNYATA bersebelahan
     * langsung di peta register ICM-20948 -- 12 byte berurutan tanpa
     * celah (6 accel + 6 gyro). Jadi keduanya dibaca sekaligus dalam
     * SATU HAL_I2C_Mem_Read, bukan dua panggilan terpisah seperti
     * sebelumnya.
     *
     * Alasannya: tiap transaksi I2C punya overhead START/alamat/RESTART
     * yang justru paling rentan kena gangguan timing (noise, EMI) --
     * bukan cuma proses transfer datanya. Dua transaksi = dua kali
     * jendela kerentanan itu per siklus baca. Satu transaksi = separuh
     * dari itu, tanpa trade-off apapun (data yang didapat identik).
     *
     * Konsekuensi desain: accel dan gyro sekarang sukses/gagal SEBAGAI
     * SATU KESATUAN (dulu independen -- accel bisa gagal sementara
     * gyro sukses, atau sebaliknya). Ini wajar mengingat keduanya kini
     * memang satu transaksi fisik yang sama.
     * ========================================================= */

    uint8_t buf[12];
    int16_t raw;

    if(!imu_connected)
    {
        imu_read_fail++;
        imu_last_error = 0xFFFF;
        return;
    }

    if (HAL_I2C_Mem_Read(
            &hi2c1,
            imu_i2c_addr,
            ICM20948_ACCEL_XOUT_H,
            I2C_MEMADD_SIZE_8BIT,
            buf,
            12,
            IMU_I2C_READ_TIMEOUT_MS) == HAL_OK)
    {
        /*
         * =========================
         * ACCELEROMETER (buf[0..5])
         * =========================
         */

        imu_accel_ok++;

        raw = (int16_t)((buf[0]<<8) | buf[1]);
        imu_accel_x_g = (float)raw / ICM20948_ACCEL_SENS;

        raw = (int16_t)((buf[2]<<8) | buf[3]);
        imu_accel_y_g = (float)raw / ICM20948_ACCEL_SENS;

        raw = (int16_t)((buf[4]<<8) | buf[5]);
        imu_accel_z_g = (float)raw / ICM20948_ACCEL_SENS;

        /*
         * =========================
         * GYROSCOPE (buf[6..11])
         * =========================
         */

        imu_gyro_ok++;

        gyro_raw_x =
            (int16_t)((buf[6]<<8)|buf[7]);

        gyro_raw_y =
            (int16_t)((buf[8]<<8)|buf[9]);

        gyro_raw_z =
            (int16_t)((buf[10]<<8)|buf[11]);

        imu_gyro_x_dps =
            (float)gyro_raw_x / ICM20948_GYRO_SENS;

        imu_gyro_y_dps =
            (float)gyro_raw_y / ICM20948_GYRO_SENS;

        imu_gyro_z_dps =
            (float)gyro_raw_z / ICM20948_GYRO_SENS;

        imu_read_ok++;

        /* Baca sukses -> IMU sehat, reset penghitung gagal
         * beruntun (lihat IMU_FAIL_THRESHOLD). */
        imu_consec_fail = 0;

        /* imu_gyro_z_dps dibiarkan RAW (tidak dikurangi bias) untuk
         * keperluan debug/Live Expressions -- koreksi bias HANYA
         * diterapkan di titik-titik pemakaian di bawah (Kalman update
         * & integrasi gyro-murni), sama-sama pakai nilai terkoreksi
         * ini supaya konsisten. */
        float gyro_z_dps_corrected =
            imu_gyro_z_dps - imu_gyro_z_bias_dps;

        float gyro_z_radps =
            gyro_z_dps_corrected * (PI_F / 180.0f) * imu_yaw_sign;

        /* =====================================================
         * KALMAN UPDATE -- koreksi robot_yaw_rad (fusi, untuk
         * odometry/return-to-home) pakai pengukuran gyro
         *
         * Cuma mengoreksi imu_kf_wz_rad_s. TIDAK mengintegrasikan ke
         * robot_yaw_rad di sini -- itu terjadi di
         * HAL_TIM_PeriodElapsedCallback tiap 10ms, memakai
         * imu_kf_wz_rad_s hasil fusi ini.
         * ===================================================== */
        {
            /* Kalman gain: seberapa besar pengukuran gyro ini
             * "menarik" estimasi menuju nilainya, relatif terhadap
             * seberapa yakin filter terhadap estimasi saat ini
             * (imu_kf_variance) vs seberapa berisik gyro
             * (IMU_KF_GYRO_MEAS_NOISE_R). */
            float kf_gain =
                imu_kf_variance /
                (imu_kf_variance + IMU_KF_GYRO_MEAS_NOISE_R);

            imu_kf_wz_rad_s +=
                kf_gain * (gyro_z_radps - imu_kf_wz_rad_s);

            imu_kf_variance *= (1.0f - kf_gain);
        }

        /* =====================================================
         * INTEGRASI GYRO MURNI -- imu_gyro_only_yaw_rad (untuk
         * field-oriented, lihat penjelasan di deklarasi variabel)
         *
         * TIDAK melalui Kalman/roda sama sekali -- integrasi
         * langsung dari gyro pakai dt aktual, persis seperti
         * robot_yaw_rad sebelum Kalman filter ditambahkan.
         * ===================================================== */
        {
            uint32_t yaw_now_tick = HAL_GetTick();

            if (imu_yaw_last_tick != 0U)
            {
                float dt_s =
                    (float)(yaw_now_tick - imu_yaw_last_tick) / 1000.0f;

                /* Guard: dt yang tidak wajar (misal baru reconnect,
                 * atau sempat macet lama) tidak diintegrasikan supaya
                 * tidak jadi lonjakan heading yang salah. */
                if ((dt_s > 0.0f) && (dt_s < 0.5f))
                {
                    imu_gyro_only_yaw_rad += gyro_z_radps * dt_s;

                    /* Jaga tetap dalam rentang wajar, sama alasannya
                     * dengan wrap robot_yaw_rad di ISR TIM5. */
                    imu_gyro_only_yaw_rad =
                        fmodf(imu_gyro_only_yaw_rad, TWO_PI_F);
                }
            }

            imu_yaw_last_tick = yaw_now_tick;
        }
    }
    else
    {
        /* Satu transaksi gagal -> accel & gyro dua-duanya dianggap
         * gagal (memang satu pembacaan fisik yang sama sekarang). */
        imu_accel_fail++;
        imu_gyro_fail++;
        IMU_TallyI2CError();

        /* =====================================================
         * HEALTH DOWNGRADE
         *
         * Gagal beruntun >= IMU_FAIL_THRESHOLD -> imu_connected
         * diturunkan ke 0. Ini SATU-SATUNYA tempat imu_connected
         * di-clear saat runtime (selain kegagalan awal di Init()).
         * Efeknya otomatis: main loop pakai yaw_for_transform=0
         * (robot-centric), dan ICM20948_Update() mulai mencoba
         * reconnect berkala. Setelah imu_connected==0, fungsi ini
         * tidak dipanggil lagi sampai reconnect sukses (lihat guard
         * imu_connected di awal fungsi & logic di ICM20948_Update()).
         * ===================================================== */

        imu_consec_fail++;

        if (imu_consec_fail >= IMU_FAIL_THRESHOLD)
        {
            imu_connected = 0;
        }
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
//
// Kalau imu_connected == 0 (disconnect awal ATAU health-downgrade dari
// ICM20948_ReadAccelGyro()), fungsi ini beralih ke mode reconnect:
// coba ICM20948_Init() ulang tiap IMU_RECONNECT_INTERVAL_MS. Dipanggil
// dari akhir main loop (setelah UART_ProcessCommand/UpdateFailsafe),
// jadi walau ICM20948_Init() blocking, itu tidak menunda deteksi
// failsafe komunikasi ESP32 pada siklus yang sama.
void ICM20948_Update(void)
{
    uint32_t now = HAL_GetTick();

    if (imu_connected == 1U)
    {
        if ((now - imu_last_read_tick) >= IMU_READ_INTERVAL_MS)
        {
            imu_last_read_tick = now;
            ICM20948_ReadAccelGyro();
        }
        return;
    }

    /* =========================================================
     * IMU DISCONNECTED -> COBA RECONNECT BERKALA
     *
     * Selama di sini, field-oriented otomatis fallback ke
     * robot-centric (main loop pakai yaw_for_transform=0 karena
     * imu_connected==0) -- tidak perlu flag terpisah.
     * ========================================================= */

    if ((now - imu_last_reconnect_attempt_ms) >= IMU_RECONNECT_INTERVAL_MS)
    {
        imu_last_reconnect_attempt_ms = now;

        /* Bebaskan dulu peripheral I2C1 STM32 andai dia yang macet
         * (bukan cuma sensor yang tidak merespons) -- lihat komentar
         * di definisi fungsi ini. */
        I2C1_BusRecover();

        if (ICM20948_Init())
        {
            /* =====================================================
             * PERTAHANKAN robot_x_m/y_m/yaw & home_x_m/y_m/yaw --
             * JANGAN RESET (keputusan sadar per diskusi dengan user)
             *
             * Sebelumnya semua state ini di-reset ke 0 tiap reconnect,
             * supaya frame koordinat tidak pernah tercampur antar
             * "generasi" heading yang berbeda (lihat histori bug yang
             * diperbaiki: robot diam saja padahal jelas bergeser,
             * karena posisi yang tercampur kebetulan dekat home).
             *
             * TAPI itu ongkosnya besar dalam praktik: reconnect yang
             * sering (masalah I2C/EMI yang belum teratasi) membuat
             * return-to-home nyaris tidak pernah sempat selesai --
             * setiap kali disconnect sebentar lalu reconnect, tujuan
             * lama "terlupakan" dan robot berhenti di posisi baru.
             *
             * KEPUTUSAN BARU: pertahankan nilai lama. Asumsinya: jendela
             * disconnect biasanya singkat (deteksi ~100ms + reconnect
             * attempt tiap IMU_RECONNECT_INTERVAL_MS), jadi robot
             * kemungkinan besar TIDAK banyak bergerak/berputar selama
             * jendela itu -- melanjutkan dari nilai lama adalah tebakan
             * yang jauh lebih berguna daripada mulai dari nol tiap kali.
             *
             * TRADE-OFF yang disadari: kalau kebetulan robot memang
             * signifikan bergeser/berputar JUSTRU selama jendela
             * disconnect itu (jarang, tapi mungkin), posisi/heading yang
             * dilanjutkan akan sedikit salah tanpa sistem sadar -- beda
             * dengan versi reset-ke-0 yang tidak pernah berasumsi apa-apa
             * soal itu. CATATAN (update setelah Kalman filter fusi
             * gyro+roda ditambahkan): robot_yaw_rad sekarang TIDAK
             * benar-benar "beku" selama disconnect seperti dulu --
             * imu_kf_wz_rad_s tetap dikoreksi oleh estimasi roda tiap
             * 10ms walau gyro tidak berkontribusi, jadi trade-off di
             * atas kini lebih ringan dari yang tertulis: ada estimasi
             * "terbaik yang tersedia" yang terus jalan, bukan cuma
             * nilai statis yang dipertahankan apa adanya. */

            imu_consec_fail = 0U;
            imu_reconnect_count++;
        }
        /* Gagal -> imu_connected tetap 0, coba lagi
         * IMU_RECONNECT_INTERVAL_MS berikutnya. imu_init_error
         * (di-set di dalam ICM20948_Init()) bisa dicek lewat Live
         * Expressions untuk tahu di step mana initnya gagal. */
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
