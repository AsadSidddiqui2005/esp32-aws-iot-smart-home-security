#pragma once
// =====================================================================
//  config.h  —  Hardware wiring + calibration constants (Milestone 4)
//  Edit THIS file to match your board. Keep secrets in secrets.h.
// =====================================================================

#define FIRMWARE_VERSION "m4-1.3"

// ---------------- Pins (unchanged from Milestone 3) ------------------
#define DHTPIN        14      // D14 (left side)
#define DHTTYPE       DHT22
#define PIR_PIN       33
#define MQ2_PIN       34      // ADC1
#define FLAME_PIN     39      // ADC1, labelled SN (VN) on the board
#define MQ6_PIN       32      // ADC1, D32 (left side)
#define SDA_PIN       25
#define SCL_PIN       26
#define MPU6050_ADDR  0x68

// ---------------- MQTT --------------------------------------------------
#define AWS_IOT_PUBLISH_TOPIC "esp32/pub"
#define MQTT_BUFFER_SIZE      1024          // payload is ~480-530 bytes now

// ---------------- Timing ------------------------------------------------
#define DEFAULT_PUBLISH_INTERVAL_MS 5000UL  // change at runtime: "rate <ms>"
#define MIN_PUBLISH_INTERVAL_MS     2000UL  // DHT22 cannot sample faster than 0.5 Hz
#define MAX_PUBLISH_INTERVAL_MS     60000UL
#define RECONNECT_INTERVAL_MS       5000UL

// ---------------- ADC ---------------------------------------------------
// analogReadMilliVolts() uses the ESP32 eFuse ADC calibration, so readings
// are already corrected for the ADC's non-linearity. Each value is the mean
// of ADC_SAMPLES conversions to reduce noise.
#define ADC_SAMPLES 32

// Resistor divider between the module AO pin and the ESP32 pin:
//   ratio = V_at_ESP32_pin / V_at_module_AO = R_bottom / (R_top + R_bottom)
//   Our board: AO -> 10k -> pin, 22k pin -> GND  ->  22 / 32 = 0.6875
//   (5 V at the module becomes 3.44 V at the pin; readable up to ~4.5 V)
//   Check: flame pin read 2.05 V with no flame -> 2.98 V at AO (below 5 V, OK).
//   A ratio of 0.3125 would give 6.6 V at AO, which is impossible.
// THIS MATTERS for ppm accuracy — re-check if you change any resistor.
#define MQ2_DIVIDER_RATIO   0.6875f
#define MQ6_DIVIDER_RATIO   0.6875f
#define FLAME_DIVIDER_RATIO 0.6875f
#define PIN_MAX_VOLTS       3.10f   // ESP32 ADC limit (11 dB); above this the pin is saturated

// ---------------- MQ gas sensors (Rs/R0 method) -------------------------
#define MQ_VC_VOLTS     5.0f   // supply voltage of the MQ modules
// Load resistor on the module (SMD marking: 102 = 1k, 472 = 4.7k, 103 = 10k).
// Only affects the absolute Rs value; Rs/R0 (and therefore ppm) cancels it.
#define MQ2_RL_KOHM     1.0f
#define MQ6_RL_KOHM     1.0f

// Rs/R0 in clean air, read from the datasheet sensitivity curves.
#define MQ2_CLEAN_AIR_RATIO 9.83f
#define MQ6_CLEAN_AIR_RATIO 10.0f

// Power-law fit of datasheet curves:  ppm = A * (Rs/R0)^B
#define MQ2_LPG_A    574.25f
#define MQ2_LPG_B    -2.222f
#define MQ2_SMOKE_A  3616.1f
#define MQ2_SMOKE_B  -2.675f
#define MQ6_LPG_A    1009.2f    // Rs/R0 = 1 at 1000 ppm LPG
#define MQ6_LPG_B    -2.35f
#define PPM_MAX      10000.0f   // upper limit of the datasheet curves

// Heater warm-up after power-on. Readings are flagged "warmup":1 until done.
#define MQ_WARMUP_S  180UL

// ---------------- Flame sensor ------------------------------------------
// Most IR flame modules pull AO DOWN when they see a flame (active-low).
// Check yours: bring a lighter close — if flame_v drops, keep 1; if it
// rises, set 0.
#define FLAME_ACTIVE_LOW     1
#define FLAME_SUPPLY_VOLTS   5.0f   // module supply (full-scale for active-high); 5 V since it has a divider

// ---------------- MPU6050 ----------------------------------------------
#define ACCEL_LSB_PER_G   16384.0f  // +/-2 g
#define GYRO_LSB_PER_DPS  131.0f    // +/-250 deg/s
#define IMU_CAL_SAMPLES   200
#define IMU_FLAT_TOL_G    0.15f     // accel offsets only learned if board is flat

// ---------------- Calibration window ------------------------------------
#define GAS_CAL_SAMPLES     60      // x 100 ms = 6 s in clean air
#define MQ6_CAL_SAMPLES     100     // x 100 ms = 10 s (command: cal6)
