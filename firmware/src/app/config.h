/**
 * @file config.h
 * @brief Eyeliner firmware: build options, task layout and tuning constants.
 *
 * Build-time switches (set with -D in platformio.ini, [env:eyeliner]):
 *   DISPLAY_SERIAL  print telemetry over USB serial
 *   MOTORS          actually drive the ESCs (otherwise the control loop runs dry)
 *   ESP_NOW         bring up the ESP-NOW link on the comms core
 *
 * Core layout (ESP32-S3 has cores 0 and 1), one FreeRTOS task per line:
 *   core 1  control   heading estimate + motor control, timer paced (highest)
 *           receiver  CRSF readout from UART1 at RX_TASK_PERIOD_MS
 *           sensors   IMU reads + LED frames (they share SCL) at SENSOR_TASK_PERIOD_MS
 *   core 0  comms     power, ESC telemetry UARTs, statistics, DISPLAY_SERIAL
 *           telem     ESP-NOW telemetry frames (and the WiFi driver, whose own
 *                     task also runs on core 0)
 *           rssi      RSSI beacon heading estimator (1-2 ms bursts, lowest)
 * Arduino's own loopTask also lives on core 1; main.cpp deletes it after setup.
 */
#pragma once

#include <stdint.h>

/* ---------------------------------------------------------------------------
 * Tasks
 * ------------------------------------------------------------------------- */
#define CONTROL_TASK_CORE 1
#define CONTROL_TASK_PRIORITY 10
#define CONTROL_TASK_STACK 8192

// Control loop rate: a hardware timer on core 1 wakes the control task, so
// this is not tied to the 1 kHz FreeRTOS tick. Each loop sends one DShot frame
// per ESC, so this is also the DShot frame rate; AM32 is known good at 8 kHz
// (Betaflight's maximum), higher is untested on the ESC. Heading resolution
// per loop at 2000 rpm: 12 deg at 1 kHz, 1.5 deg at 8 kHz, 0.75 deg at 16 kHz.
// Measured 2026-11-13 ([env:bench], bare XIAO, RMT output on open pins):
//   IDF driver send (MOTOR_DSHOT_DIRECT 0): body ~51 us, of which the two
//     AlfredoDShot::send() calls are ~40 us (~20 us CPU each in rmt_transmit)
//     and the heading + melty maths ~12 us; ceiling ~16 kHz.
//   Direct send (MOTOR_DSHOT_DIRECT 1, default): ~6 us per ESC, body ~25 us
//     (~32 us with the bench profiling on); ceiling ~24 kHz timer-paced,
//     ~28 kHz spin-paced, both with profiling overhead included.
// ESP-NOW on core 0 adds ~30 us to the per-second max and nothing to the
// average. Above the ceiling late ticks appear; the loop no longer hangs the
// board (setup() ordering fix in main.cpp). The ESC side is untested above
// 8 kHz.
#ifndef CONTROL_LOOP_HZ
#define CONTROL_LOOP_HZ 8000
#endif

// Loop pacing. 0 = a GPTimer alarm ISR notifies the control task each period
// (the task sleeps in between, ~10 us ISR + context switch per cycle).
// 1 = the control task never sleeps and busy-waits on esp_timer_get_time()
// for the next period: no wake-up latency, but core 1 is fully occupied
// (nothing else runs there; the Arduino loop task is already deleted).
#ifndef CONTROL_LOOP_SPIN
#define CONTROL_LOOP_SPIN 0
#endif

// BENCH_SIM (bench env only): the control loop ignores the receiver and IMUs
// and feeds itself a synthetic spinning robot (BENCH_RATE_DPS) with the right
// stick sweeping round, so every code path of the melty logic runs without
// hardware attached.
#ifndef BENCH_RATE_DPS
#define BENCH_RATE_DPS 12000.0f // 2000 rpm
#endif

#define COMMS_TASK_CORE 0
#define COMMS_TASK_PRIORITY 5
#define COMMS_TASK_STACK 8192

// Core 1 beside the control task (both below its priority, so the control
// loop preempts them; a frame of LED clocks or an I2C read just pauses)
#define RX_TASK_PRIORITY 8       // CRSF readout
#define RX_TASK_STACK 6144
#define RX_TASK_PERIOD_MS 1
#define SENSOR_TASK_PRIORITY 7   // IMU reads + LED frames: one task, they share SCL
#define SENSOR_TASK_STACK 6144
#define SENSOR_TASK_PERIOD_MS 1
// Core 0 beside the comms task
#define TELEM_TASK_PRIORITY 6    // ESP-NOW telemetry frames
#define TELEM_TASK_STACK 4096
#define RSSI_TASK_PRIORITY 4     // RSSI heading estimator: its 1-2 ms bursts stall nothing else
#define RSSI_TASK_STACK 4096

/* ---------------------------------------------------------------------------
 * Receiver (CRSF / ELRS on UART1, pins from board_pins.h)
 * ------------------------------------------------------------------------- */
#define RX_UART_NUM 1
#define RX_BAUD 420000

// Failsafe: no channel frames for this long -> sticks revert to defaults and
// the control loop streams stop frames. Same 2 s as the old receiver code.
#ifndef RX_TIMEOUT_US
#define RX_TIMEOUT_US 2000000UL
#endif

// Stick -> [-1, 1]: (us - 1500) * 0.002, clamped. Same as the old remapInputs().
#define RX_CENTER_US 1500
#define RX_SCALE_PER_US 0.002f

// How often the DISPLAY_SERIAL receiver line is printed
#define RX_TELEM_PERIOD_MS 100

/* ---------------------------------------------------------------------------
 * Receiver channel map (see include/main.h and the transmitter setup)
 *   CH1 right stick x (2000 = full right)   CH5 SE
 *   CH2 right stick y (2000 = full up)      CH6 SA, clock mode
 *   CH3 left stick y  (2000 = full up)      CH7 SB, 3 position
 *   CH4 left stick x  (2000 = full right)   CH8 SC, 3 position
 *                                           CH9 SD, single      CH10 S1, 2 position
 * ------------------------------------------------------------------------- */
#define RX_CH_RIGHT_X 1
#define RX_CH_RIGHT_Y 2
#define RX_CH_LEFT_Y 3
#define RX_CH_LEFT_X 4
#define RX_CH_SE 5
#define RX_CH_SA 6
#define RX_CH_SB 7
#define RX_CH_SC 8
#define RX_CH_SD 9
#define RX_CH_S1 10

/* ---------------------------------------------------------------------------
 * IMUs: two LSM6DSV320X on I2C (pins/addresses from board_pins.h), read by the
 * comms task on core 0 and published for the control core.
 * ------------------------------------------------------------------------- */
// How often both IMUs are read (both in one go). Same 20 ms as the old
// UPDATE_INTERVAL_MICROS in the heading code.
#ifndef IMU_READ_INTERVAL_MS
#define IMU_READ_INTERVAL_MS 20
#endif

// LSM6DSV320X supports fast mode plus; 1 MHz is proven on this board
#ifndef IMU_I2C_FREQ_HZ
#define IMU_I2C_FREQ_HZ 1000000
#endif

// Sensor output rates. They only need to beat the read interval; higher ODR
// means a fresher sample at each read at the cost of more noise bandwidth.
#ifndef IMU_XL_ODR
#define IMU_XL_ODR LSM6DSV320X_ODR_AT_480Hz
#endif
#ifndef IMU_GY_ODR
#define IMU_GY_ODR LSM6DSV320X_ODR_AT_480Hz
#endif
#ifndef IMU_HG_ODR
#define IMU_HG_ODR LSM6DSV320X_HG_XL_ODR_AT_480Hz
#endif

// How often the DISPLAY_SERIAL IMU lines are printed
#define IMU_TELEM_PERIOD_MS 200

/* ---------------------------------------------------------------------------
 * Heading estimate (control task, core 1). Port of LSM6DSV320XTR_Heading.ino.
 *
 * Spin rate from centripetal acceleration on one radial axis of one IMU:
 *   rate [deg/s] = K * sqrt(|a|)        a in m/s^2
 * where K = (180/pi) * sqrt(1000 / r_mm) for an IMU r_mm from the spin axis
 * (r = 50 mm -> K = 256). K is set live by S1 (CH10): full down = HEADING_K_MIN,
 * full up = HEADING_K_MAX, linear in between. Heading integrates rate at the
 * control loop rate. The 320 g high-g channel saturates at ~2400 rpm at 50 mm.
 * ------------------------------------------------------------------------- */
#ifndef HEADING_IMU_INDEX
#define HEADING_IMU_INDEX 0 // 0 = 0x6A (U4), 1 = 0x6B (U3); falls back to the other one if this IMU is absent
#endif
#ifndef HEADING_AXIS
#define HEADING_AXIS 1 // 0 = X, 1 = Y: the radial axis (Z is up)
#endif
#ifndef HEADING_USE_HIGH_G
#define HEADING_USE_HIGH_G 1 // 1 = 320 g channel (needed above ~540 rpm), 0 = 16 g
#endif
#ifndef HEADING_K_MIN
#define HEADING_K_MIN 1020.0f
#endif
#ifndef HEADING_K_MAX
#define HEADING_K_MAX 1120.0f
#endif
#ifndef HEADING_ACCEL_DEAD_ZONE
#define HEADING_ACCEL_DEAD_ZONE 2.0f // m/s^2 below this counts as not spinning (~12 deg of tilt on the radial axis; was 4.0)
#endif
// Low-pass on the radial acceleration, applied once per new IMU sample (every
// IMU_READ_INTERVAL_MS). Time constant ~ IMU_READ_INTERVAL_MS / ratio:
// 0.05 -> ~400 ms, 0.2 -> ~100 ms, 1.0 -> no filtering.
#ifndef HEADING_LOW_PASS_RATIO
#define HEADING_LOW_PASS_RATIO 0.075f
#endif

// How often the DISPLAY_SERIAL heading line is printed (by the comms core)
#define HEADING_TELEM_PERIOD_MS 100

/* ---------------------------------------------------------------------------
 * Motor control (control task, core 1). Port of Motor_Control.ino: stopLogic.
 *
 * stopLogic reads three registers the control loop fills in each cycle:
 *   spinup       left stick x, [-1, 1]      (signed spin throttle)
 *   headingCos   heading . right stick dir  ([-1, 1], 0 when stick centred)
 *   translation  |right stick| from centre  ([0, 1])
 * and streams one DShot frame per ESC per call. Frames go out only with MOTORS
 * defined; the maths runs either way so telemetry shows what would be sent.
 * ------------------------------------------------------------------------- */
// Motor direction for a positive (forward) throttle, per motor: +1 or -1.
// Set empirically; everything below is computed before these are applied.
#ifndef MOTOR_1_DIRECTION
#define MOTOR_1_DIRECTION 1 // ESC on PIN_DSHOT_1
#endif
#ifndef MOTOR_2_DIRECTION
#define MOTOR_2_DIRECTION 1 // ESC on PIN_DSHOT_2
#endif

// Drive mode from the 3-position switch SB (CH7):
//   position 1 (low)  melty: motors opposite, +spinup / -spinup, stop logic on
//   position 2 (mid)  tank:  right stick y drives, x turns
//   position 3 (high) melty flipped: position 1 with both motors negated
#ifndef MOTOR_MODE_CHANNEL
#define MOTOR_MODE_CHANNEL RX_CH_SB
#endif
#ifndef MOTOR_MODE_LOW_US
#define MOTOR_MODE_LOW_US 1250 // below: position 1
#endif
#ifndef MOTOR_MODE_HIGH_US
#define MOTOR_MODE_HIGH_US 1750 // above: position 3, else position 2
#endif
#ifndef MOTOR_MODE_POS1
#define MOTOR_MODE_POS1 MOTOR_MODE_MELTY
#endif
#ifndef MOTOR_MODE_POS2
#define MOTOR_MODE_POS2 MOTOR_MODE_TANK
#endif
#ifndef MOTOR_MODE_POS3
#define MOTOR_MODE_POS3 MOTOR_MODE_MELTY_FLIPPED
#endif

// Melty spin throttle input: the throttle-style left stick y (rests at ~990
// us). Below MOTOR_SPINUP_MIN_US is the dead zone (spinup = 0, zero frames, so
// the ESCs can arm); [MIN_US, MAX_US] maps linearly to [0, 1] from the threshold.
#ifndef MOTOR_SPINUP_CHANNEL
#define MOTOR_SPINUP_CHANNEL RX_CH_LEFT_Y
#endif
#ifndef MOTOR_SPINUP_MIN_US
#define MOTOR_SPINUP_MIN_US 1100
#endif
#ifndef MOTOR_SPINUP_MAX_US
#define MOTOR_SPINUP_MAX_US 2000
#endif

// Tank mode (right stick). Each axis is 0 within 1500 +- TANK_DEAD_ZONE_US and
// scales linearly from 0 at the dead zone edge to 1 at full stick; then
//   left  = DRIVE * y + TURN * x,  right = DRIVE * y - TURN * x
// clamped to [-1, 1] and multiplied by TANK_MAX_THROTTLE. Negative gains
// reverse that axis. Motor 1 is the left motor, motor 2 the right.
#ifndef TANK_DEAD_ZONE_US
#define TANK_DEAD_ZONE_US 50
#endif
#ifndef TANK_MAX_THROTTLE
#define TANK_MAX_THROTTLE 0.30f // full stick in tank mode (also under MOTOR_MAX_THROTTLE)
#endif
#ifndef TANK_GAIN_DRIVE
#define TANK_GAIN_DRIVE 1.0f
#endif
#ifndef TANK_GAIN_TURN
#define TANK_GAIN_TURN 0.5f
#endif

// Kill switch: SC (CH8) above this pulse width stops both motors (stop frames)
// and puts the LEDs in failsafe colour. Set above 2100 to disable.
#ifndef MOTOR_KILL_CHANNEL
#define MOTOR_KILL_CHANNEL RX_CH_SC
#endif
#ifndef MOTOR_KILL_US
#define MOTOR_KILL_US 1800
#endif

// Translation algorithm, see motor.h:
//   0 = original stopLogic from original_code/Motor_Control.ino (default):
//       dip one motor / raise the other by D * spinup while |heading . stick|
//       is above MOTOR_HEADING_THRESHOLD, no throttle reversal
//   1 = pulse logic from the Beyblade Melty Brain Kit translate()
#ifndef MOTOR_STOP_LOGIC
#define MOTOR_STOP_LOGIC 0
#endif

// Translation demand D from the right stick. |stick| is capped at 1 first, so
// a corner is no stronger than an edge (one axis full, the other centred =
// full demand). Below MOTOR_TRANSLATION_DEAD_ZONE on |stick| D is 0; from
// there it rises linearly to 1 at the edge, then is squared if
// MOTOR_TRANSLATION_SQUARED (the old code's "not square rooted!" D).
#ifndef MOTOR_TRANSLATION_DEAD_ZONE
#define MOTOR_TRANSLATION_DEAD_ZONE 0.1f // on |stick|, [0, 1)
#endif
#ifndef MOTOR_TRANSLATION_SQUARED
#define MOTOR_TRANSLATION_SQUARED 1 // 1 = D = ramp^2 (old code), 0 = linear (kit)
#endif
#ifndef MOTOR_SPINUP_DEAD_ZONE
#define MOTOR_SPINUP_DEAD_ZONE 0.05f // no modulation while |spinup| is below this (old code: 0.1)
#endif

// Pulse logic (MOTOR_STOP_LOGIC 1). Two pulses per revolution, each lasting
// MOTOR_PULSE_FRACTION of the rotation (kit: percentdecel = 25 -> 90 deg each),
// centred on the stick direction and 180 deg from it. In a pulse the slowing
// motor ramps linearly in D from the spin throttle to DECEL_TARGET and the
// other to ACCEL_TARGET (kit: 0 and full throttle, so at D = 1 the pair is
// 0 / 1.0 whatever the spin throttle). Both targets are signed like a forward
// spin; a reversed spin mirrors them.
#ifndef MOTOR_PULSE_FRACTION
#define MOTOR_PULSE_FRACTION 0.25f // of one rotation per pulse, (0, 0.5]
#endif
#ifndef MOTOR_PULSE_DECEL_TARGET
#define MOTOR_PULSE_DECEL_TARGET 0.0f // slowing motor at D = 1 (kit: 0 = stop)
#endif
#ifndef MOTOR_PULSE_ACCEL_TARGET
#define MOTOR_PULSE_ACCEL_TARGET 1.0f // speeding motor at D = 1 (kit: 1000 = full)
#endif

// Original logic (MOTOR_STOP_LOGIC 0) only. Inside the arc:
//   dipping motor = spinup * (1 - D * AGGRESSION), other = spinup * (1 + D * AGGRESSION)
// with REVERSE_THROTTLE 0, so the dip never crosses zero and the rise is
// capped by MOTOR_MAX_THROTTLE. REVERSE_THROTTLE 1 is the old sketch's
// default: amplitude (|spinup| + 1) * AGGRESSION, so the dip can reverse.
#ifndef MOTOR_HEADING_THRESHOLD
#define MOTOR_HEADING_THRESHOLD 0.96f // |cos| above this (+-16 deg): stick direction is aligned with heading (old main sketch: 0.96)
#endif
#ifndef MOTOR_AGGRESSION
#define MOTOR_AGGRESSION 0.75f // 0..1, how hard dips/rises push towards the limits
#endif
#ifndef MOTOR_REVERSE_THROTTLE
#define MOTOR_REVERSE_THROTTLE 0 // 1 = braking side may reverse, 0 = only dips
#endif

#ifndef MOTOR_MAX_THROTTLE
#define MOTOR_MAX_THROTTLE 0.30f // hard clamp on |throttle| per motor in every mode; 1.0 for driving
#endif

// Without MOTORS (bench, no ESCs) each frame is replaced by this many
// microseconds of busy wait so the control loop timing still includes the
// send. The real AlfredoDShot::send() returns before the frame is on the wire
// but costs ~20 us of CPU per ESC in the IDF RMT driver (measured 2026-11-13
// on unconnected pins), longer than the DShot1200 frame itself (16 bits x
// 0.83 us = 13.3 us; DShot600 27 us; DShot300 53 us). 0 = no delay.
#ifndef MOTOR_SIM_SEND_US
#define MOTOR_SIM_SEND_US 20
#endif

// DShot: AM32 in 3D mode (48..1047 reverse, 1049..2047 forward, 0 stop).
// No pull-ups on the signal lines, so no bidirectional eRPM. AM32 locks the
// frame rate at detection: changing MOTOR_DSHOT_RATE needs an ESC power cycle.
#ifndef MOTOR_DSHOT_RATE
#define MOTOR_DSHOT_RATE DSHOT1200 // DSHOT300, DSHOT600 or DSHOT1200 (all verified against AM32)
#endif
#ifndef MOTOR_DSHOT_BIDIR
#define MOTOR_DSHOT_BIDIR 0
#endif
// 1 = after begin(), AlfredoDShot::enableDirectSend(): frames are written
// straight into the RMT channel memory and started with one register write
// (~1 us) instead of rmt_transmit() (~20 us of CPU each, measured 2026-11-13).
// Falls back to the driver if the channel cannot be identified. Needs
// MOTOR_DSHOT_BIDIR 0. 0 = always use the driver.
#ifndef MOTOR_DSHOT_DIRECT
#define MOTOR_DSHOT_DIRECT 1
#endif
#ifndef MOTOR_POLES
#define MOTOR_POLES 14
#endif

// How often the DISPLAY_SERIAL motor line is printed (by the comms core)
#define MOTOR_TELEM_PERIOD_MS 100

/* ---------------------------------------------------------------------------
 * ESC serial telemetry (comms task, core 0): AM32 KISS packets on the two
 * ESC_Telem lines, unsolicited every 30 ms when the ESC's periodic telemetry
 * setting is on. Receive-only UARTs; the receiver owns UART RX_UART_NUM.
 * ------------------------------------------------------------------------- */
#ifndef ESC_TELEM_ENABLE
#define ESC_TELEM_ENABLE 1
#endif
#ifndef ESC_TELEM_MASK
#define ESC_TELEM_MASK 3 // bit 0 = ESC1 line, bit 1 = ESC2 line
#endif
#ifndef ESC_TELEM_BAUD
#define ESC_TELEM_BAUD 115200
#endif
#ifndef ESC_TELEM_1_UART
#define ESC_TELEM_1_UART 2 // ESC1 on PIN_ESC_TELEM_1 (GPIO44)
#endif
#ifndef ESC_TELEM_2_UART
#define ESC_TELEM_2_UART 0 // ESC2 on PIN_ESC_TELEM_2 (GPIO9); explicit RX pin, TX unused
#endif
#ifndef ESC_TELEM_GAP_US
#define ESC_TELEM_GAP_US 300 // byte gap that starts a new packet (bytes are 87 us apart)
#endif
#ifndef ESC_TELEM_STALE_MS
#define ESC_TELEM_STALE_MS 200 // no packet for this long -> valid = false
#endif
#define ESC_TELEM_PERIOD_MS 250 // DISPLAY_SERIAL [esc] line period

/* ---------------------------------------------------------------------------
 * LED strip (SK9822 on Conn_LEDs1), comms task on core 0.
 * DATA = GPIO40; CLK = the I2C SCL line through the 74AHCT2G125, enabled by
 * PCA9570 P0 = LOW. A frame is sent only when the pattern changes (or every
 * LED_REFRESH_MS as a keepalive), since each one costs ~0.5 ms of bus time.
 *
 * Three patterns, each colour a macro (R, G, B; LED_OFF turns one off):
 *   1. melty / drift (SB low or high): LED_COLOR_ARC while the heading is inside
 *      LED_ARC_CENTER_DEG +- LED_ARC_HALF_WIDTH_DEG, off elsewhere
 *   2. tank (SB middle):               LED_COLOR_TANK, constant
 *   3. failsafe / init:                LED_COLOR_FAILSAFE, constant, whenever the
 *      motors are being killed (no receiver signal, kill switch) or not armed yet
 * ------------------------------------------------------------------------- */
#define LED_OFF 0, 0, 0
#define LED_WHITE 255, 255, 255
#define LED_RED 255, 0, 0
#define LED_GREEN 0, 255, 0
#define LED_BLUE 0, 0, 255

#ifndef LED_COUNT
#define LED_COUNT 5 // LEDs on the strip (over-counting is harmless)
#endif
#ifndef LED_BRIGHTNESS
#define LED_BRIGHTNESS 8 // SK9822 global brightness, 0..31
#endif
#ifndef LED_HALF_PERIOD_US
#define LED_HALF_PERIOD_US 1 // bit-bang half clock period
#endif
#ifndef LED_REFRESH_MS
#define LED_REFRESH_MS 250 // keepalive resend of an unchanged pattern
#endif
#ifndef LED_ARC_CENTER_DEG
#define LED_ARC_CENTER_DEG 315.0f // "forward" heading, from the old indicateHeading (125..145)
#endif
#ifndef LED_ARC_HALF_WIDTH_DEG
#define LED_ARC_HALF_WIDTH_DEG 10.0f
#endif
#ifndef LED_COLOR_ARC
#define LED_COLOR_ARC LED_WHITE
#endif
#ifndef LED_COLOR_TANK
#define LED_COLOR_TANK LED_BLUE
#endif
#ifndef LED_COLOR_FAILSAFE
#define LED_COLOR_FAILSAFE LED_RED
#endif

// PCA9570 outputs other than the LED gate, written once at LED init:
#ifndef PCA9570_IR_ON
#define PCA9570_IR_ON 0 // P3 -> Q1 -> IR1 emitter (power-on default is ON)
#endif
#ifndef PCA9570_TEMP_MUX_CH
#define PCA9570_TEMP_MUX_CH TEMP_MUX_CH_REF
#endif

/* ---------------------------------------------------------------------------
 * Battery / chip monitoring (comms task, core 0)
 * Vbat_Sense is VCC_HV through a 20k/2k divider on GPIO5 (ADC1, so it works
 * with WiFi on). The chip temperature is the ESP32-S3's internal sensor.
 * No current-sense hardware exists for 3V3 or 5V on the XIAO or the board.
 * ------------------------------------------------------------------------- */
#ifndef VBAT_INTERVAL_MS
#define VBAT_INTERVAL_MS 10 // Vbat_Sense ADC read + divider maths every N ms (feeds the fast telemetry group)
#endif
#ifndef CHIP_TEMP_INTERVAL_MS
#define CHIP_TEMP_INTERVAL_MS 1000 // ESP32-S3 die temperature read every N ms
#endif
#ifndef VBAT_RATIO
#define VBAT_RATIO VBAT_DIVIDER_RATIO // 11.0 from board_pins.h
#endif

/* ---------------------------------------------------------------------------
 * RSSI heading reference (comms core estimator, control core correction).
 * The dongle broadcasts a beacon (espnow_dongle_beacon env, ~3 kHz, 24M PHY);
 * the robot interpolates each frame's RSSI onto a 100 us grid and, every
 * RSSI_HEADING_INTERVAL_MS, autocorrelates over lags around the accelerometer
 * period to find the true period and the phase at which the RSSI peaks.
 * While SE is held (RSSI_HEADING_SWITCH_*) the control core pulls the
 * integrated heading toward that reference by RSSI_HEADING_GAIN of the error
 * per estimate. See rssi_heading.h.
 * ------------------------------------------------------------------------- */
#ifndef RSSI_HEADING_ENABLE
#define RSSI_HEADING_ENABLE 1 // 0 compiles the module out of the loop
#endif
#ifndef RSSI_HEADING_CHANNEL
#define RSSI_HEADING_CHANNEL RX_CH_SD // SD toggle: on = RSSI correction enabled
#endif
#ifndef RSSI_HEADING_SWITCH_US
#define RSSI_HEADING_SWITCH_US 1500 // SD pulse width threshold for "on" (2-position switch: ~1000 / ~2000 us)
#endif
#ifndef RSSI_HEADING_SWITCH_ABOVE
#define RSSI_HEADING_SWITCH_ABOVE 1 // 1 = on when above the threshold, 0 = on when below (check the rh_sw_us telemetry field)
#endif
#ifndef RSSI_HEADING_INTERVAL_MS
#define RSSI_HEADING_INTERVAL_MS 100 // estimate (and correction) period
#endif
#ifndef RSSI_HEADING_ESTIMATE_ALWAYS
#define RSSI_HEADING_ESTIMATE_ALWAYS 0 // 0 = grid + estimator run only while SD is on (no core 0 time otherwise); 1 = bench: whenever beacon + spinning
#endif
#ifndef RSSI_HEADING_GAIN
#define RSSI_HEADING_GAIN 1.0f // fraction of the heading error applied per estimate (1 = snap to the RSSI reference)
#endif
#ifndef RSSI_HEADING_PHASE_OFFSET_DEG
#define RSSI_HEADING_PHASE_OFFSET_DEG 0.0f // heading (deg) at the moment the RSSI peaks: calibrate against the LED arc
#endif
#ifndef RSSI_HEADING_SPAN
#define RSSI_HEADING_SPAN 0.4f // lag search = IMU period * (1 +- SPAN); 0.5 would reach the half-period harmonic
#endif
#ifndef RSSI_HEADING_LAGS
#define RSSI_HEADING_LAGS 80 // coarse lags across the span (then a fine search), bounds the compute time
#endif
#ifndef RSSI_HEADING_MIN_LAG
#define RSSI_HEADING_MIN_LAG 40 // samples of GRID_US: 4 ms = 15 000 rpm (sim: locks to 12 000 rpm with a 3 kHz beacon)
#endif
#ifndef RSSI_HEADING_MAX_LAG
#define RSSI_HEADING_MAX_LAG 2000 // 200 ms = 300 rpm
#endif
#ifndef RSSI_HEADING_MIN_QUALITY
#define RSSI_HEADING_MIN_QUALITY 0.2f // 1 - minErr/meanErr; beacon noise alone stays below 0.17 (sim)
#endif
#ifndef RSSI_HEADING_IQ_PERIODS
#define RSSI_HEADING_IQ_PERIODS 4 // periods of RSSI used for the phase fit
#endif
#ifndef RSSI_HEADING_MIN_RATE_DPS
#define RSSI_HEADING_MIN_RATE_DPS 3000.0f // no estimates below this spin rate (500 rpm)
#endif
#ifndef RSSI_HEADING_GRID_US
#define RSSI_HEADING_GRID_US 100
#endif
#ifndef RSSI_HEADING_RING
#define RSSI_HEADING_RING 6000 // 600 ms of grid samples
#endif
#ifndef RSSI_HEADING_BEACON_GAP_MS
#define RSSI_HEADING_BEACON_GAP_MS 250 // a longer gap restarts the grid, currently trying out some higher values since it stalls the rest of the control loop
#endif

/* ---------------------------------------------------------------------------
 * ESP-NOW telemetry (comms task, core 0; only built with ESP_NOW defined).
 * Broadcast, two packed little-endian frame types, see telemetry.h:
 *   group 1 "fast": heading, stop-logic registers, motor outputs, link stats,
 *                   both IMUs, battery voltage, both ESCs' telemetry
 *                                                   every ESPNOW_FAST_INTERVAL_MS
 *   group 2 "slow": battery (V + raw mV), chip temperature, loop and bus statistics
 *                                                   every ESPNOW_SLOW_INTERVAL_MS
 * ------------------------------------------------------------------------- */
#ifndef ESPNOW_WIFI_CHANNEL
#define ESPNOW_WIFI_CHANNEL 6 // same as the old ESP_Now.ino
#endif
#ifndef ESPNOW_FAST_INTERVAL_MS
#define ESPNOW_FAST_INTERVAL_MS 10 // group 1, 100 Hz
#endif
#ifndef ESPNOW_SLOW_INTERVAL_MS
#define ESPNOW_SLOW_INTERVAL_MS 1000 // group 2, 1 Hz
#endif
// Telemetry on/off from the transmitter: SA (CH6) above TELEM_ENABLE_US sends,
// below stops the frames and the WiFi driver (the radio warms the module by
// ~10 C). Set TELEM_ENABLE_US to 0 to always send, or above 2100 to never send.
#ifndef TELEM_ENABLE_CHANNEL
#define TELEM_ENABLE_CHANNEL RX_CH_SA
#endif
#ifndef TELEM_ENABLE_US
#define TELEM_ENABLE_US 1500
#endif
#ifndef ESPNOW_TX_POWER
#define ESPNOW_TX_POWER WIFI_POWER_19_5dBm // wifi_power_t (max); no ELRS LQ impact seen on the bench
#endif
