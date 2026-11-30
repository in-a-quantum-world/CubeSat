// Preliminary test: spin a GM2804 gimbal motor with the B-G431B-ESC1 board.
// Open-loop velocity control: no encoder needed, so this only checks
// board + wiring + motor. Speed is set over the USB serial port (115200 baud).
//
// Serial commands (type then Enter):
//   T<rad/s>   target speed, e.g. T10 or T-10 (negative = reverse), T0 = stop
//   L<volts>   voltage limit, e.g. L2   (higher = more torque and more heat)
//   T          with no number prints the current value
#include <Arduino.h>
#include <SimpleFOC.h>

// GM2804: 7 pole pairs (14 magnets), about 5.6 ohm phase resistance
BLDCMotor motor = BLDCMotor(7);
BLDCDriver6PWM driver = BLDCDriver6PWM(A_PHASE_UH, A_PHASE_UL,
                                       A_PHASE_VH, A_PHASE_VL,
                                       A_PHASE_WH, A_PHASE_WL);
Commander command = Commander(Serial);

// Set once the first command arrives, which stops the "connected" heartbeat.
bool got_command = false;
unsigned long last_heartbeat = 0;

void onTarget(char* cmd) { got_command = true; command.scalar(&motor.target, cmd); }
void onLimit(char* cmd)  { got_command = true; command.scalar(&motor.voltage_limit, cmd); }

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("Serial connected (B-G431B-ESC1, 115200 baud)");
  SimpleFOCDebug::enable(&Serial);

  driver.voltage_power_supply = 12;   // set to your actual supply voltage
  driver.voltage_limit = 6;
  if (!driver.init()) {
    Serial.println("Driver init failed");
    while (1) {}
  }
  motor.linkDriver(&driver);

  // Keep it gentle: 2 V across ~5.6 ohm is about 0.35 A, cool enough to run for minutes.
  motor.voltage_limit = 2;
  motor.controller = MotionControlType::velocity_openloop;
  motor.init();

  motor.target = 0;  // start stopped; send T10 to spin
  command.add('T', onTarget, "target velocity rad/s");
  command.add('L', onLimit, "voltage limit V");

  Serial.println("Ready. Send T10 to spin, T0 to stop, L<volts> to change voltage.");
}

void loop() {
  motor.move();
  command.run();

  // The startup messages are gone if the monitor was opened late, so repeat a
  // short "connected" line every 2 s until the first command is received.
  if (!got_command && millis() - last_heartbeat > 2000) {
    last_heartbeat = millis();
    Serial.println("Serial connected - send T10 to spin");
  }
}
