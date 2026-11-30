/*
 * BLDC Hub Motor - Closed-Loop Speed Control using PID
 * ----------------------------------------------------
 * Single-wheel speed control for a BLDC hub motor driven by a
 * PWM + direction + brake motor driver, with speed feedback from
 * the motor's hall sensors (read as a quadrature encoder).
 *
 * Serial output (115200 baud, CSV):  time_ms, setpoint_mps, actual_mps, pid_output
 * Open the Serial Plotter to watch the response live, or log the
 * Serial Monitor output to a .csv file to plot it later.
 *
 * Library: PID by Brett Beauregard (PID_v1) - install from the Arduino Library Manager.
 * Author : Ashwin Anil (github.com/AshwinAnil0086)
 */

#include <PID_v1.h>

// ------------------------- Robot / wheel parameters -------------------------
#define LOOPTIME 50                         // Control loop period in ms (20 Hz)

const float wheel_diameter      = 0.3302;   // m
const int   ticks_per_revolution = 60;      // Encoder ticks per wheel revolution

const float wheel_circumference = PI * wheel_diameter;
const float dist_per_tick       = wheel_circumference / ticks_per_revolution;   // m per tick
const float ticks_per_meter     = 1.0 / dist_per_tick;
// Number of ticks counted in one LOOPTIME when the wheel moves at 1 m/s.
// Dividing the measured ticks per loop by this gives the speed in m/s.
const float ticks_per_loop_at_1mps = ticks_per_meter * (LOOPTIME / 1000.0);

// ------------------------------ Pin definitions -----------------------------
const int left_brk    = 10;    // Brake      (HIGH = brake applied)
const int left_dir    = 6;     // Direction
const int left_pwm    = 29;    // Speed PWM
const int left_hall_a = 1;     // Hall / encoder channel A (interrupt pin)
const int left_hall_b = 2;     // Hall / encoder channel B (interrupt pin)

// ------------------------------- Encoder state ------------------------------
volatile long encoder0Pos = 0;
long encoder0Prev = 0;

// ------------------------------- Speed state --------------------------------
double speed_act_left = 0;     // Raw measured speed, m/s
float  v1Filt = 0;             // Filtered speed, m/s
float  v1Prev = 0;

// First-order low-pass filter on the measured speed.
// Note: these coefficients give a pole at 0.854. At a 50 ms loop this is a
// time constant of ~0.32 s (cutoff ~0.5 Hz) - i.e. heavy smoothing.
// The raw speed is coarse (1 tick per loop ~= 0.35 m/s), so smoothing is needed;
// reduce the filter if you want a faster (but noisier) response.
const float FILT_A = 0.854;
const float FILT_B = 0.0728;

// ---------------------------------- PID -------------------------------------
double left_kp = 0.5, left_ki = 0.7, left_kd = 0.0001;   // Tune for your motor / load

double left_input = 0, left_output = 0, left_setpoint = 0;
PID leftPID(&left_input, &left_output, &left_setpoint, left_kp, left_ki, left_kd, DIRECT);

// ------------------------------ PWM mapping ---------------------------------
const int   max_pwm = 255;             // 8-bit PWM (analogWrite)
const int   min_pwm = 0;
const float left_max_speed_mps = 7.0;  // Speed that corresponds to full PWM

// ------------------------------ Test profile --------------------------------
// When enabled, the setpoint follows a step sequence so the response can be
// recorded and plotted. Set to false to drive the setpoint from your own code.
const bool ENABLE_STEP_TEST = true;

unsigned long currentMillis;
unsigned long prevMillis;
unsigned long testStartMillis;

// ---------------------------------------------------------------------------
double stepTestSetpoint(unsigned long t_ms) {
  float t = t_ms / 1000.0;
  if      (t < 3)  return 0.0;
  else if (t < 10) return 1.0;    // Step up
  else if (t < 17) return 2.0;    // Step up again
  else if (t < 24) return 0.0;    // Stop
  else if (t < 31) return -1.0;   // Reverse
  else             return 0.0;
}

void setup() {
  Serial.begin(115200);

  pinMode(left_brk, OUTPUT);
  pinMode(left_dir, OUTPUT);
  pinMode(left_pwm, OUTPUT);
  pinMode(left_hall_a, INPUT);
  pinMode(left_hall_b, INPUT);

  leftPID.SetMode(AUTOMATIC);
  leftPID.SetSampleTime(LOOPTIME);
  leftPID.SetOutputLimits(-5, 5);         // PID output is a speed command in m/s

  attachInterrupt(digitalPinToInterrupt(left_hall_a), doEncoderA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(left_hall_b), doEncoderB, CHANGE);

  // Start with the brake applied and zero PWM
  digitalWrite(left_brk, HIGH);
  analogWrite(left_pwm, 0);

  delay(2000);

  Serial.println("time_ms,setpoint_mps,actual_mps,pid_output");
  prevMillis = millis();
  testStartMillis = prevMillis;
}

void loop() {
  currentMillis = millis();
  if (currentMillis - prevMillis < LOOPTIME) return;
  prevMillis = currentMillis;

  // 1. Setpoint
  if (ENABLE_STEP_TEST) {
    left_setpoint = stepTestSetpoint(currentMillis - testStartMillis);
  }

  // 2. Measure speed from encoder ticks counted since the last loop
  noInterrupts();
  long pos = encoder0Pos;
  interrupts();
  long ticks = pos - encoder0Prev;
  encoder0Prev = pos;

  speed_act_left = ticks / ticks_per_loop_at_1mps;

  // 3. Low-pass filter
  v1Filt = FILT_A * v1Filt + FILT_B * speed_act_left + FILT_B * v1Prev;
  v1Prev = speed_act_left;

  // 4. PID
  left_input = v1Filt;
  leftPID.Compute();

  // Deadband: when the target is ~zero and the wheel is ~stopped, brake instead of jittering
  if (fabs(left_setpoint) < 0.05 && fabs(left_setpoint - left_input) < 0.02) {
    left_output = 0;
  }

  drive_motors(left_output);

  // 5. Log (CSV)
  Serial.print(currentMillis - testStartMillis);
  Serial.print(',');
  Serial.print(left_setpoint, 2);
  Serial.print(',');
  Serial.print(v1Filt, 2);
  Serial.print(',');
  Serial.println(left_output, 2);
}

// Convert the PID speed command (m/s) into brake / direction / PWM signals
void drive_motors(double left_vel) {
  if (left_vel == 0) {
    digitalWrite(left_brk, HIGH);           // Apply brake
    analogWrite(left_pwm, 0);
    return;
  }

  int left_pwm_value = (int)((fabs(left_vel) / left_max_speed_mps) * max_pwm);
  left_pwm_value = constrain(left_pwm_value, min_pwm, max_pwm);

  digitalWrite(left_dir, left_vel > 0 ? LOW : HIGH);
  digitalWrite(left_brk, LOW);              // Release brake
  analogWrite(left_pwm, left_pwm_value);
}

// --------------------------- Encoder interrupts -----------------------------
void doEncoderA() {
  if (digitalRead(left_hall_a) == HIGH) {            // Rising edge on A
    encoder0Pos += (digitalRead(left_hall_b) == LOW) ? 1 : -1;
  } else {                                           // Falling edge on A
    encoder0Pos += (digitalRead(left_hall_b) == HIGH) ? 1 : -1;
  }
}

void doEncoderB() {
  if (digitalRead(left_hall_b) == HIGH) {            // Rising edge on B
    encoder0Pos += (digitalRead(left_hall_a) == HIGH) ? 1 : -1;
  } else {                                           // Falling edge on B
    encoder0Pos += (digitalRead(left_hall_a) == LOW) ? 1 : -1;
  }
}
