/*
  Two TT encoder motors + L298N, Arduino Uno.

  Serial protocol at 115200 baud:
    P <target_count_1> <target_count_2>\n
    S\n
  Feedback at 20 Hz:
    F,<position1>,<position2>,<velocity1_counts_s>,<velocity2_counts_s>\n

  Encoder assumption: 576 quadrature counts per OUTPUT-shaft revolution.
  Verify this experimentally before relying on absolute position values.

  Pins:
    Motor 1: ENA D9, IN1 D8, IN2 D7, encoder A D2, B D4
    Motor 2: ENB D10, IN3 D12, IN4 D13, encoder A D3, B D5

  Set the count limits below to match the real mechanical range.
  These are secondary software stops, not a replacement for limit switches.
*/

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

const uint8_t PWM1 = 9, IN1A = 8, IN1B = 7;
const uint8_t PWM2 = 10, IN2A = 12, IN2B = 13;
const uint8_t ENC1_A = 2, ENC1_B = 4;
const uint8_t ENC2_A = 3, ENC2_B = 5;

const long MIN_COUNT_1 = -144;  // -90 degrees if 576 counts/rev
const long MAX_COUNT_1 =  144;  // +90 degrees
const long MIN_COUNT_2 = -144;
const long MAX_COUNT_2 =  144;

const int MAX_PWM = 180;
const int MIN_PWM = 35;
const float KP1 = 0.50f, KD1 = 0.02f;
const float KP2 = 0.50f, KD2 = 0.02f;
const long POSITION_TOLERANCE = 3;

volatile long encoder1 = 0;
volatile long encoder2 = 0;
volatile uint8_t previousAB = 0;

const int8_t QUAD_TABLE[16] = {
  0, -1,  1,  0,
  1,  0,  0, -1,
 -1,  0,  0,  1,
  0,  1, -1,  0
};

long target1 = 0, target2 = 0;
bool commandActive = false;
unsigned long lastCommandMs = 0;
unsigned long lastControlUs = 0;
unsigned long lastFeedbackMs = 0;
long previousPosition1 = 0, previousPosition2 = 0;
float velocity1 = 0.0f, velocity2 = 0.0f;

char inputLine[64];
uint8_t inputIndex = 0;

void encoderISR() {
  const uint8_t pins = PIND;
  const uint8_t currentAB =
    (((pins >> 2) & 0x01) << 0) |  // D2 = encoder 1 A
    (((pins >> 4) & 0x01) << 1) |  // D4 = encoder 1 B
    (((pins >> 3) & 0x01) << 2) |  // D3 = encoder 2 A
    (((pins >> 5) & 0x01) << 3);   // D5 = encoder 2 B

  // Decode the two encoders independently from their A/B state pairs.
  const uint8_t old1 = previousAB & 0x03;
  const uint8_t new1 = currentAB & 0x03;
  const uint8_t old2 = (previousAB >> 2) & 0x03;
  const uint8_t new2 = (currentAB >> 2) & 0x03;

  encoder1 += QUAD_TABLE[(old1 << 2) | new1];
  encoder2 += QUAD_TABLE[(old2 << 2) | new2];
  previousAB = currentAB;
}

void setMotor(uint8_t pwmPin, uint8_t inA, uint8_t inB, int command) {
  command = constrain(command, -MAX_PWM, MAX_PWM);
  if (command > 0) {
    digitalWrite(inA, HIGH);
    digitalWrite(inB, LOW);
    analogWrite(pwmPin, command);
  } else if (command < 0) {
    digitalWrite(inA, LOW);
    digitalWrite(inB, HIGH);
    analogWrite(pwmPin, -command);
  } else {
    analogWrite(pwmPin, 0);
    digitalWrite(inA, LOW);
    digitalWrite(inB, LOW);
  }
}

int positionController(long target, long position, float velocity, float kp, float kd) {
  const long error = target - position;
  if (labs(error) <= POSITION_TOLERANCE) {
    return 0;
  }

  float output = kp * (float)error - kd * velocity;
  int pwm = (int)constrain(output, (float)-MAX_PWM, (float)MAX_PWM);

  if (pwm > 0 && pwm < MIN_PWM) pwm = MIN_PWM;
  if (pwm < 0 && pwm > -MIN_PWM) pwm = -MIN_PWM;
  return pwm;
}

void stopAtCurrentPosition() {
  noInterrupts();
  target1 = encoder1;
  target2 = encoder2;
  interrupts();
  setMotor(PWM1, IN1A, IN1B, 0);
  setMotor(PWM2, IN2A, IN2B, 0);
  commandActive = false;
}

void processCommand(char *line) {
  if (line[0] == 'S') {
    stopAtCurrentPosition();
    return;
  }

  long requested1, requested2;
  if (sscanf(line, "P %ld %ld", &requested1, &requested2) == 2) {
    target1 = constrain(requested1, MIN_COUNT_1, MAX_COUNT_1);
    target2 = constrain(requested2, MIN_COUNT_2, MAX_COUNT_2);
    commandActive = true;
    lastCommandMs = millis();
  }
}

void readSerialCommands() {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\n') {
      inputLine[inputIndex] = '\0';
      processCommand(inputLine);
      inputIndex = 0;
    } else if (c != '\r') {
      if (inputIndex < sizeof(inputLine) - 1) {
        inputLine[inputIndex++] = c;
      } else {
        inputIndex = 0;  // discard malformed overlong command
      }
    }
  }
}

void setup() {
  pinMode(PWM1, OUTPUT); pinMode(IN1A, OUTPUT); pinMode(IN1B, OUTPUT);
  pinMode(PWM2, OUTPUT); pinMode(IN2A, OUTPUT); pinMode(IN2B, OUTPUT);
  pinMode(ENC1_A, INPUT_PULLUP); pinMode(ENC1_B, INPUT_PULLUP);
  pinMode(ENC2_A, INPUT_PULLUP); pinMode(ENC2_B, INPUT_PULLUP);

  setMotor(PWM1, IN1A, IN1B, 0);
  setMotor(PWM2, IN2A, IN2B, 0);

  Serial.begin(115200);

  noInterrupts();
  const uint8_t pins = PIND;
  previousAB =
    (((pins >> 2) & 0x01) << 0) |
    (((pins >> 4) & 0x01) << 1) |
    (((pins >> 3) & 0x01) << 2) |
    (((pins >> 5) & 0x01) << 3);
  PCICR |= (1 << PCIE2);  // enable pin-change interrupts for PORTD
  PCMSK2 |= (1 << PCINT18) | (1 << PCINT20) |
            (1 << PCINT19) | (1 << PCINT21);  // D2,D4,D3,D5
  interrupts();

  lastCommandMs = millis();
  lastControlUs = micros();
}

ISR(PCINT2_vect) {
  encoderISR();
}

void loop() {
  readSerialCommands();

  const unsigned long nowMs = millis();
  if (commandActive && (nowMs - lastCommandMs > 500)) {
    stopAtCurrentPosition();
  }

  const unsigned long nowUs = micros();
  if (nowUs - lastControlUs >= 10000) {  // 100 Hz
    const float dt = (nowUs - lastControlUs) / 1000000.0f;
    lastControlUs = nowUs;

    long p1, p2, t1, t2;
    noInterrupts();
    p1 = encoder1; p2 = encoder2;
    t1 = target1; t2 = target2;
    interrupts();

    velocity1 = (p1 - previousPosition1) / dt;
    velocity2 = (p2 - previousPosition2) / dt;
    previousPosition1 = p1;
    previousPosition2 = p2;

    if (commandActive) {
      // Clamp targets and prevent continued drive farther into a hard software boundary.
      t1 = constrain(t1, MIN_COUNT_1, MAX_COUNT_1);
      t2 = constrain(t2, MIN_COUNT_2, MAX_COUNT_2);

      int u1 = positionController(t1, p1, velocity1, KP1, KD1);
      int u2 = positionController(t2, p2, velocity2, KP2, KD2);

      if ((p1 <= MIN_COUNT_1 && u1 < 0) || (p1 >= MAX_COUNT_1 && u1 > 0)) u1 = 0;
      if ((p2 <= MIN_COUNT_2 && u2 < 0) || (p2 >= MAX_COUNT_2 && u2 > 0)) u2 = 0;

      setMotor(PWM1, IN1A, IN1B, u1);
      setMotor(PWM2, IN2A, IN2B, u2);
    } else {
      setMotor(PWM1, IN1A, IN1B, 0);
      setMotor(PWM2, IN2A, IN2B, 0);
    }
  }

  if (nowMs - lastFeedbackMs >= 50) {  // 20 Hz
    lastFeedbackMs = nowMs;
    long p1, p2;
    noInterrupts();
    p1 = encoder1; p2 = encoder2;
    interrupts();

    Serial.print("F,");
    Serial.print(p1); Serial.print(",");
    Serial.print(p2); Serial.print(",");
    Serial.print(velocity1, 3); Serial.print(",");
    Serial.println(velocity2, 3);
  }
}
