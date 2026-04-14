#include "speed.h"
#include <Arduino.h>
#include <stdint.h>

// ---------------- Speed Control Globals ---------------- //

float Kp = 0.001;         // proportional gain (tune this!)
int maxPWM = 100;       // PWM limit
int minPWM = 50;        // keep motors from stalling

// ---------------- Update motor speeds ---------------- //
void balanceMotors(unsigned int rpm1, unsigned int rpm2, int basePWM, int pwmA, int pwmB) {
  int error = rpm1 - rpm2;   // +ve means motorA is faster

  pwmA = basePWM - (int)(Kp * error);
  pwmB = basePWM + (int)(Kp * error);

  // clamp PWM values
  pwmA = constrain(pwmA, minPWM, maxPWM);
  pwmB = constrain(pwmB, minPWM, maxPWM);
}