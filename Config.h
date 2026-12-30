#pragma once

#include <Arduino.h>
#include <SimpleFOC.h>
#include <SPI.h>
#include <Preferences.h>
#include <WiFi.h>

// ============================================================
// 功能开关
// ============================================================

// 是否打开蓝牙
#define ENABLE_BLE                 1
#define INIT_DIAGNOSTIC_ONLY       0   // Normal control with current-sense protection

// 1 = 启用 nFAULT / VON 故障检测与保护
// 0 = 关闭故障检测，程序忽略故障并持续运行
// Keep the stock wrist profile until a real active-low interlock pin is specified.
#ifndef UPPER4_ENABLE_PIN
#define UPPER4_ENABLE_PIN (-1)
#endif
#define ENABLE_FAULT_CHECK (UPPER4_ENABLE_PIN >= 0)

// 是否打开WIFI/模式选择
#ifndef WIFI_MODE
#define WIFI_MODE                  3
#endif
#define WIFI_MODE_OFF              0   // WIFI关闭
#define WIFI_MODE_ROUTER           1   // ESP32与上位机在同一路由器
#define WIFI_MODE_PHONE            2   // ESP32连接上位机热点
#define UPPER_WIFI_AP               3   // 上位机连接ESP32热点

// 回传是否加上时间戳
#define IF_TIMESTAMP               1

// // 0 = 上电后保持 SLEEP，需要 WAKE 指令才允许运动
// // 1 = 上电后自动 WAKE
#define AUTO_WAKE_ON_BOOT (UPPER4_ENABLE_PIN < 0)

// ============================================================
// 电机参数和控制限制
// ============================================================

// 电机极对数
#define MOTOR_A_POLE_PAIRS         11
#define MOTOR_B_POLE_PAIRS         7

// 
#define POWER_SUPPLY_VOLTAGE       12.0f      // 实际母线供电
#define FOC_VOLTAGE_LIMIT_DEFAULT  12.0f      // 初始 VF
#define FOC_VOLTAGE_LIMIT_MAX      15.0f      // VF 参数允许设置的上限，不代表实际供电
#define PWM_FREQUENCY              25000

// 3510 motor parameters used by SimpleFOC current and motion control (axis A)
#define MOTOR_A_PHASE_RESISTANCE   8.80f      // Ohm
#define MOTOR_A_KV_RATING          45.0f      // rpm/V
#define MOTOR_A_LQ                 0.00395f   // H
#define MOTOR_A_LD                 0.00395f   // H
#define MOTOR_A_ALIGN_VOLTAGE      3.00f      // V, reduced for replacement motor; validate alignment current

// 2804 motor parameters used by SimpleFOC current and motion control (axis B)
#define MOTOR_B_PHASE_RESISTANCE   2.55f      // Ohm, phase resistance (line-to-line is about 5.1 Ohm)
#define MOTOR_B_KV_RATING          220.0f     // rpm/V
#define MOTOR_B_LQ                 0.00086f   // H
#define MOTOR_B_LD                 0.00086f   // H


#define FOC_CURRENT_LIMIT_DEFAULT  0.50f      // 初始 IF
#define FOC_CURRENT_LIMIT_MAX      1.00f      // A, maximum value accepted by IF command

// INA240A2 inline phase-current sensing: 20 mOhm shunt, gain 50 V/V.
#define CURRENT_SHUNT_RESISTANCE   0.020f
#define CURRENT_SENSE_GAIN         50.0f
#define CURRENT_LPF_TF             0.002f

// Default motion-loop PID values: {P, I, D}.
// Values saved in NVS take precedence over these defaults at startup.
static constexpr float A_VELOCITY_PID_DEFAULT[3] = {0.10f, 0.20f, 0.0f};
static constexpr float B_VELOCITY_PID_DEFAULT[3] = {0.10f, 0.20f, 0.0f};

static constexpr float A_POSITION_PID_DEFAULT[3] = {16.0f, 0.0f, 0.0f};
static constexpr float B_POSITION_PID_DEFAULT[3] = {30.0f, 4.0f, 2.0f};

static constexpr float A_CURRENT_PID_DEFAULT[3] = {3.0f, 300.0f, 0.0f};
static constexpr float B_CURRENT_PID_DEFAULT[3] = {3.0f, 300.0f, 0.0f};

// 速度限制，单位 rad/s
#define A_MAX_VEL                  6.28f
#define B_MAX_VEL                  6.28f

// 位置软限位，单位 rad，相对于零位
// Continuous bounds from current Upper2.0; verify on this mechanism.
// MIT wire position remains +/-12.5 rad for compatibility with DM_CAN.py.
#define A_MIN_POS                  -7.2f
#define A_MAX_POS                   7.2f
#define B_MIN_POS                  (-INFINITY)
#define B_MAX_POS                  INFINITY

// 母线电压保护阈值
#define VON_MIN                    8.0f
#define VON_MAX                    15.0f

// ADC 换算参数
#define ADC_REF_VOLTAGE            3.3f
#define ADC_MAX_VALUE              4095.0f
#define VON_R_HIGH                 56000.0f
#define VON_R_LOW                  10000.0f
#define VON_SCALE                  ((VON_R_HIGH + VON_R_LOW) / VON_R_LOW)

// ============================================================
// 自动广播时间设置，单位：ms
// ============================================================

#define DOT_TIME_MS                1000UL
#define RUN_TIME_MS                10000UL
#define STAT_TIME_MS               60000UL

// ============================================================
// BLE 参数，OTA 已删除，只保留普通控制通道
// ============================================================

#define DEVICE_NAME                "Upper3.0-FOC"
#define SERVICE_UUID               "19161916-1916-1916-1916-aabbccdd0000"
#define RX_CHAR_UUID               "19161916-1916-1916-1916-aabbccdd0001"
#define TX_CHAR_UUID               "19161916-1916-1916-1916-aabbccdd0002"

#if ENABLE_BLE
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#endif

// ============================================================
// WiFi 参数
// ============================================================

// Optional local credentials. AP mode generates a fresh key at boot.
#if WIFI_MODE == WIFI_MODE_ROUTER || WIFI_MODE == WIFI_MODE_PHONE
#if __has_include("WiFiLocal.h")
#include "WiFiLocal.h"
#else
#error "Copy WiFiLocal.h.example to WiFiLocal.h and configure the selected network"
#endif
#endif

#define WIFI_AP_SSID               "Upper3.0-FOC"
// Default AP key is generated per boot, printed on local USB only.

#define WIFI_TCP_PORT              5090

// ============================================================
// MT6701 SSI / SPI 管脚
// ============================================================

#define PIN_SPI_SCK                4
#define PIN_SPI_MOSI               5
#define PIN_SPI_MISO               6

#define PIN_ENC_A_CS               17
#define PIN_ENC_B_CS               38

// ============================================================
// MS8313 管脚
// ============================================================

// A 轴
#define PIN_A_U                    9
#define PIN_A_V                    10
#define PIN_A_W                    11
#define PIN_A_SLEEP                41
#define PIN_A_FAULT                42

// B 轴
#define PIN_B_U                    12
#define PIN_B_V                    13
#define PIN_B_W                    14
#define PIN_B_SLEEP                39
#define PIN_B_FAULT                40


// 母线电压采样
#define PIN_VON_ADC                18

// INA240A2 phase-current outputs (two shunts per axis)
#define PIN_A_CURRENT_U            1
#define PIN_A_CURRENT_V            2
#define PIN_B_CURRENT_U            7
#define PIN_B_CURRENT_V            8

// Status LEDs, active HIGH
#define PIN_LED1                   21
#define PIN_LED2                   47
#define LED1_TOGGLE_INTERVAL_MS    500UL
#define LED2_HOLD_TIME_MS          50UL

// ============================================================
// 运行模式定义
// ============================================================

#define AXIS_MODE_VELOCITY         0
#define AXIS_MODE_POSITION         1
#define AXIS_MODE_TORQUE           2   // FOC current torque mode: target is q-axis current Iq (A)

// Upper3.0 SIT1051, classic CAN (ESP32-S3 TWAI).
#define PIN_CAN_TX 15
#define PIN_CAN_RX 16

#ifndef ENABLE_CAN
#define ENABLE_CAN 1
#endif
#ifndef CAN_BITRATE
#define CAN_BITRATE 1000000
#endif
// Project-local IDs, not Damiao motor IDs or decimal device name 5090.
#define CAN_COMMAND_ID 0x590
#define CAN_REPLY_ID 0x591
#define CAN_FRAGMENT_TIMEOUT_MS 100UL
#define CAN_TX_TIMEOUT_MS 500UL
#define COMMAND_MAX_LENGTH 192
static_assert(CAN_COMMAND_ID <= 0x7FF && CAN_REPLY_ID <= 0x7FF &&
              CAN_COMMAND_ID != CAN_REPLY_ID, "CAN IDs must be distinct standard IDs");

// Follow Joint1-3: control 01/02/03, feedback 11/12/13 (hex).
#define CAN_A_CONTROL_ID 0x04
#define CAN_B_CONTROL_ID 0x05
#define CAN_A_FEEDBACK_ID 0x14
#define CAN_B_FEEDBACK_ID 0x15
#define AXIS_MODE_MIT 3
// Nominal N.m per q-axis ampere, estimate only: calibrate with measured torque.
#define MOTOR_A_TORQUE_CONSTANT (9.549296586f / MOTOR_A_KV_RATING)
#define MOTOR_B_TORQUE_CONSTANT (9.549296586f / MOTOR_B_KV_RATING)
static_assert(CAN_A_CONTROL_ID != CAN_B_CONTROL_ID && CAN_A_FEEDBACK_ID != CAN_B_FEEDBACK_ID,
              "MIT CAN IDs must be distinct");
