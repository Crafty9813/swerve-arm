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

volatile long encoderCount = 0;
volatile long encoderCount2 = 0;

const float PULSES_PER_REV = 1176.0;

float targetAngle = 90.0;
float targetAngle2 = 180.0;

float Kp = 15.0;
float Ki = 3.0;

float Kp2 = 40.0;
float Ki2 = 3.0;

// PID state
float integral1 = 0;
float integral2 = 0;

// Compensation
float holdAngle1 = 0.0;
float steerStartAngle = 0.0;
bool motor2Enabled = false;

const float STEER_TO_DRIVE_RATIO = 1.0; // change if gear ratio isn't 1:1

const unsigned long controlInterval = 10;
unsigned long lastTime = 0;

// FSM
enum SystemState {
  STATE_PITCH1,
  STATE_INIT_YAW,
  STATE_YAW,
  STATE_PITCH2,
  STATE_PITCH3,
  STATE_YAW2,
  STATE_DONE
};

SystemState currentState = STATE_PITCH1;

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

  attachInterrupt(digitalPinToInterrupt(ENCODER_A), updateEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER2_A), updateEncoder2, CHANGE);

  Serial.begin(9600);
}

void loop() {

  unsigned long now = millis();
  if (now - lastTime < controlInterval) return;
  lastTime = now;

  float angle1 = (encoderCount / PULSES_PER_REV) * 360.0;
  float angle2 = (encoderCount2 / PULSES_PER_REV) * 360.0;

  float dynamicTarget1 = targetAngle;

  switch (currentState) {
    case STATE_PITCH1:
      runPID1(angle1, targetAngle);

      if (abs(targetAngle - angle1) < 1.0) {
        integral1 = 0;
        currentState = STATE_INIT_YAW;
      }
      break;

    case STATE_INIT_YAW:
      holdAngle1 = angle1;
      steerStartAngle = angle2;

      integral1 = 0;
      integral2 = 0;

      currentState = STATE_YAW;
      break;

    case STATE_YAW: {
      float deltaSteer = angle2, steerStartAngle;
      float dynamicTarget1 = holdAngle1 + (deltaSteer * STEER_TO_DRIVE_RATIO);

      runPID1(angle1, dynamicTarget1);
      runPID2(angle2, targetAngle2);

      if (abs(targetAngle2 - angle2) < 1.0) {
        integral1 = 0;
        integral2 = 0;
        currentState = STATE_PITCH2;
      }
      break;
    }

    case STATE_PITCH2:
      runPID1(angle1, 10.0);

      if (abs(10.0 - angle1) < 1.0) {
        integral1 = 0;
        currentState = STATE_PITCH3;
      }
      break;

    case STATE_PITCH3:
      runPID1(angle1, 90.0);

      if (abs(90.0 - angle1) < 1.0) {
        integral1 = 0;
        currentState = STATE_YAW2;
      }
      break;

    case STATE_YAW2:
      runPID2(angle2, 0.0);

      if (abs(0.0 - angle2) < 1.0) {
        integral2 = 0;
        moveMotor1(0);
        moveMotor2(0);
        currentState = STATE_DONE;
      }
      break;

    case STATE_DONE:
      moveMotor1(0);
      moveMotor2(0);
      break;
  }
}

// motor1 PID (dynamic target)
void runPID1(float angle, float target) {
  float error = target - angle;

  integral1 += error * (controlInterval / 1000.0);
  integral1 = constrain(integral1, -50, 50);

  float output = Kp * error + Ki * integral1;
  output = constrain(output, -255, 255);

  moveMotor1(output);
}

void runPID2(float angle, float target) {
  float error = target - angle;

  integral2 += error * (controlInterval / 1000.0);
  integral2 = constrain(integral2, -50, 50);

  float output = Kp2 * error + Ki2 * integral2;
  output = constrain(output, -255, 255);

  moveMotor2(output);
}

void moveMotor1(float speed) {
  int pwm = abs(speed);

  if (pwm < 5) {
    analogWrite(ENA, 0);
    return;
  }

  digitalWrite(IN1, speed > 0);
  digitalWrite(IN2, speed < 0);
  analogWrite(ENA, constrain(pwm, 0, 255));
}

void moveMotor2(float speed) {
  int pwm = abs(speed);

  if (pwm < 5) {
    analogWrite(ENB, 0);
    return;
  }

  digitalWrite(IN3, speed > 0);
  digitalWrite(IN4, speed < 0);
  analogWrite(ENB, constrain(pwm, 0, 255));
}

void updateEncoder() {
  if (digitalRead(ENCODER_A) == digitalRead(ENCODER_B))
    encoderCount++;
  else
    encoderCount--;
}

void updateEncoder2() {
  if (digitalRead(ENCODER2_A) == digitalRead(ENCODER2_B))
    encoderCount2++;
  else
    encoderCount2--;
}
