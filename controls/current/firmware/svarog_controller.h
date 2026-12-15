// svarog_controller.h  --  attitude controller, one axis. v3, 5 Dec 2026.
// Gains from svarog_tune3.py (Bayesian optimisation over 16 randomised cubes, checked by a
// 2,000-cube Monte Carlo), using the Structures V5.1 numbers confirmed with Bruce:
//   M 0.794 kg (cube + stand), pivot to CoM L 152.8 mm, I 0.0206 kg m^2 about the pivot,
//   wheel 5.0e-5 kg m^2, GM2804: Kv 168 rpm/V, 9 ohm, 3S bus.
// Call step() every control period (5 ms at 200 Hz).
//   theta, theta_dot : tilt and tilt rate from the IMU module, rad and rad/s, 0 = upright
//   wheel_speed      : rotor speed from the encoder, rad/s (SimpleFOC motor.shaft_velocity)
// Returns the current command in A for SimpleFOC (motor.move(i) in current mode,
// or motor.move(i * r_phase) in voltage mode).
#pragma once
#include <math.h>

struct SvarogPid {
  float kp = 4.00f;        // N m / rad      (must exceed M g L = 1.19)
  float kd = 0.864f;       // N m s / rad
  float kw = 3.2e-4f;      // N m s / rad    wheel-speed feedback, keeps the wheel from running away
  float kb = 6.8e-5f;      // rad / rad      balance-point loop: leans the setpoint until the wheel stops ramping
  float ki = 0.0f;         // not needed once kb is on

  // motor: GM2804 on SimpleFOCMini
  float kt      = 0.0568f; // N m / A = 60 / (2 pi Kv); replace with measured stall torque / stall current
  float r_phase = 9.0f;    // ohm
  float tau_lim = 0.070f;  // N m, stall torque at 11.1 V
  float i_max   = 1.5f;    // A, must equal motor.current_limit
  float sign    = 1.0f;    // flip to -1 if the rig runs away on first power-up

  float integ = 0.0f;
  float bal   = 0.0f;      // learned balance point, rad

  float step(float theta, float theta_dot, float wheel_speed, float dt) {
    bal -= kb * wheel_speed * dt;
    float e = theta - bal;
    float tau = kp * e + kd * theta_dot + kw * wheel_speed + ki * integ;
    bool sat = fabsf(tau) > tau_lim;
    if (sat) tau = copysignf(tau_lim, tau);
    float i = tau / kt;
    if (fabsf(i) > i_max) { i = copysignf(i_max, i); sat = true; }
    if (!sat) integ += e * dt;          // anti-windup: hold the integral while clamped
    return sign * i;
  }

  void reset() { integ = 0.0f; bal = 0.0f; }
};
