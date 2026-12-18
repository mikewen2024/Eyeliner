/**
 * @file motor.h
 * @brief Melty translation logic + DShot output for the two ESCs.
 *
 * Control-core only (core 1). The control loop writes the three input
 * registers with motorSetInputs(), then calls motorStopLogic() once per cycle;
 * on failsafe it calls motorKill() instead. Both send one frame per ESC, which
 * AM32 needs continuously. The comms core reads motorGet() for telemetry.
 *
 * Two translation algorithms, selected by MOTOR_STOP_LOGIC in config.h:
 *   0 (default) original stopLogic from Motor_Control.ino: a symmetric
 *     +-D*spinup dip/rise inside |heading . stick| > MOTOR_HEADING_THRESHOLD,
 *     no throttle reversal unless MOTOR_REVERSE_THROTTLE.
 *   1 pulse logic from the Beyblade Melty Brain Kit translate():
 *     twice per revolution, for MOTOR_PULSE_FRACTION of the rotation each, one
 *     motor ramps from the spin throttle towards MOTOR_PULSE_DECEL_TARGET and
 *     the other towards MOTOR_PULSE_ACCEL_TARGET, both linearly in the
 *     translation demand D. The first pulse is centred where the heading
 *     points along the right stick (motor 1 slows, motor 2 speeds up), the
 *     second 180 deg later with the roles swapped.
 *
 * ESC pins: PIN_DSHOT_1 / PIN_DSHOT_2 from board_pins.h.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

enum MotorMode : uint8_t {
  MOTOR_MODE_MELTY = 0,         // +spinup / -spinup with translation modulation
  MOTOR_MODE_TANK,              // right stick y drive, x turn
  MOTOR_MODE_MELTY_FLIPPED,     // melty with both motors negated (and the heading sign)
};

struct MotorInputs {
  MotorMode mode;
  float spinup;         // melty: [0, 1] (signed allowed)
  float headingRelDeg;  // melty: heading minus right-stick direction, [0, 360)
  float translation;    // melty: [0, 1]
  float tankX;          // tank: [-1, 1] after dead zone
  float tankY;          // tank: [-1, 1] after dead zone
};

struct MotorOutputs {
  MotorInputs in;      // registers used for this result
  float    D;          // translation demand after dead zone (squared or not per config)
  float    M;          // +1: pulse with motor 1 slowing, -1: motor 2 slowing, 0: outside a pulse
  float    modulation; // motor 1 throttle minus the spin throttle (before direction/sign), [-1, 1]
  float    throttle[2];// per motor, [-MOTOR_MAX_THROTTLE, +MOTOR_MAX_THROTTLE], sign as sent
  uint16_t dshot[2];   // frame value sent (0 = stop)
  bool     armed[2];   // AM32 arming window passed (MOTORS only)
  int8_t   rmtChannel[2]; // RMT TX channel used by the direct send path, -1 = IDF driver (MOTORS only)
  bool     killed;     // last frame came from motorKill()
  uint32_t frames;     // frames sent per ESC
};

// Starts DShot on both ESC pins (only with MOTORS). Returns false if an RMT
// channel could not be allocated.
bool motorInit();

// Spin stick pulse width -> spinup: 0 below MOTOR_SPINUP_MIN_US, then linear
// from 0 at MIN_US to 1 at MAX_US.
float motorSpinupFromUs(int us);

// Tank stick axis pulse width -> [-1, 1]: 0 within 1500 +- TANK_DEAD_ZONE_US,
// linear from the dead zone edge to full stick.
float motorTankAxisFromUs(int us);

// SB pulse width -> drive mode (thresholds MOTOR_MODE_LOW_US / HIGH_US).
MotorMode motorModeFromUs(int us);

// +1 for melty, -1 for melty flipped (heading integrates with this sign).
int motorSpinSign(MotorMode mode);

// Write the registers. Call all that apply, then motorStopLogic().
// headingRelDeg: heading minus stick direction in degrees, [0, 360) (as from
// headingRelativeDeg(); values up to one turn outside are wrapped);
// translation: |right stick| in [0, 1].
void motorSetMode(MotorMode mode);
void motorSetInputs(float spinup, float headingRelDeg, float translation);
void motorSetTankInputs(float x, float y);

// Compute both throttles from the registers (per mode) and send one frame per ESC.
void motorStopLogic();

// Zero throttle to both ESCs, one frame per call.
void motorKill();

// Thread-safe copy for the other core.
MotorOutputs motorGet();

// cos of the heading-relative angle (the old headingCos register), for
// telemetry; 0 when the stick is centred. Computed off the control core.
float motorHeadingCos(const MotorInputs &in);

#ifdef BENCH_SIM
// Bench profiling: accumulated time inside the per-ESC send since the last reset.
void motorBenchSendStats(uint32_t &sumUs, uint32_t &maxUs, uint32_t &n, bool reset);
#endif
