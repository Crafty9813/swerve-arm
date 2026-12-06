#define ENA 5
#define IN1 8
#define IN2 9

#define ENB 6
#define IN3 10
#define IN4 11

#define ENCODER_A 2
#define ENCODER_B 3
#define ENCODER2_A 18
#define ENCODER2_B 19

volatile long encoderCountPitch = 0;
volatile long encoderCountYaw = 0;

const float PULSES_PER_REV = 1176.0;

const float PITCH_GEAR_RATIO = 1.5; // Swerve module drive ratio
const float YAW_TO_PITCH_RATIO = 1.0; // To cancel out pitch movement when yaw

float pitchStartAngle = 0.0;
float yawStartAngle = 0.0;

// PI controller for now
float Kp_pitch = 5.0;
float Ki_pitch = 0.0;

float Kp_yaw = 10.0;
float Ki_yaw = 0.0;

float integralPitch = 0;
float integralYaw = 0;

float lastYawAngle = 0.0;

// Timing
const unsigned long controlInterval = 10;
unsigned long lastTime = 0;

void setup() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENA, OUTPUT);

  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(ENCODER_A, INPUT);
  pinMode(ENCODER_B, INPUT);
  pinMode(ENCODER2_A, INPUT);
  pinMode(ENCODER2_B, INPUT);

  attachInterrupt(digitalPinToInterrupt(ENCODER_A), updateEncoderPitch, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER2_A), updateEncoderYaw, CHANGE);

  Serial.begin(9600);
}

void loop() {
  readSerialTargets();

  unsigned long now = millis();
  if (now - lastTime < controlInterval) return;
  lastTime = now;

  noInterrupts();
  long countPitch = encoderCountPitch;
  long countYaw = encoderCountYaw;
  interrupts();

  float anglePitch = (countPitch / PULSES_PER_REV) * 360.0 / PITCH_GEAR_RATIO;
  float angleYaw = (countYaw / PULSES_PER_REV) * 360.0;

  // Compute yaw compensation
  float deltaYaw = angleYaw - lastYawAngle;

  if (deltaYaw > 180) deltaYaw -= 360;
  if (deltaYaw < -180) deltaYaw += 360;

  pitchStartAngle -= deltaYaw * YAW_TO_PITCH_RATIO;

  lastYawAngle = angleYaw;

  runPitchPI(anglePitch, pitchStartAngle);
  runYawPI(angleYaw, yawStartAngle);

}

void runPitchPI(float angle, float target) {
  float error = target - angle;
  if (abs(error) < 1.0) {
    integralPitch = 0;
    moveMotorPitch(0);
    return;
  }

  integralPitch += error * (controlInterval / 1000.0);
  integralPitch = constrain(integralPitch, -50, 50);

  float output = Kp_pitch * error + Ki_pitch * integralPitch;
  output = constrain(output, -255, 255);

  moveMotorPitch(output);
}

void runYawPI(float angle, float target) {
  float error = target - angle;
  if (abs(error) < 1.0) {
    integralYaw = 0;
    moveMotorYaw(0);
    return;
  }

  integralYaw += error * (controlInterval / 1000.0);
  integralYaw = constrain(integralYaw, -50, 50);

  float output = Kp_yaw * error + Ki_yaw * integralYaw;
  output = constrain(output, -255, 255);

  moveMotorYaw(output);
}

void moveMotorPitch(float speed) {
  int pwm = abs(speed);

  if (pwm < 5) {
    analogWrite(ENA, 0);
    return;
  }

  digitalWrite(IN1, speed > 0);
  digitalWrite(IN2, speed < 0);
  analogWrite(ENA, constrain(pwm, 0, 255));
}

void moveMotorYaw(float speed) {
  int pwm = abs(speed);

  if (pwm < 5) {
    analogWrite(ENB, 0);
    return;
  }

  digitalWrite(IN3, speed > 0);
  digitalWrite(IN4, speed < 0);
  analogWrite(ENB, constrain(pwm, 0, 255));
}

// Encoders
void updateEncoderPitch() {
  if (digitalRead(ENCODER_A) == digitalRead(ENCODER_B))
    encoderCountPitch++;
  else
    encoderCountPitch--;
}

void updateEncoderYaw() {
  if (digitalRead(ENCODER2_A) == digitalRead(ENCODER2_B))
    encoderCountYaw++;
  else
    encoderCountYaw--;
}

void readSerialTargets() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();

    int commaIndex = line.indexOf(',');

    if (commaIndex > 0) {
      String pitchTarget = line.substring(0, commaIndex);
      String yawTarget = line.substring(commaIndex + 1);

      pitchStartAngle = pitchTarget.toFloat() * PITCH_GEAR_RATIO;
      yawStartAngle = yawTarget.toFloat();

      // Capture reference positions
      noInterrupts();
      float currentYaw = (encoderCountYaw / PULSES_PER_REV) * 360.0;
      interrupts();

      lastYawAngle = currentYaw;

      Serial.println("Targets updated");
    }
  }
}
