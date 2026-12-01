/*
  Two TT encoder motors + DRV8833 dual H-bridge, Arduino Nano (ATmega328P).

  Serial protocol at 115200 baud:
    P <target_count_1> <target_count_2>\n
    S\n
  Feedback at 20 Hz:
    F,<position1>,<position2>,<velocity1_counts_s>,<velocity2_counts_s>\n

  Encoder assumption: 576 quadrature counts per OUTPUT-shaft revolution.
  Verify this experimentally before relying on absolute position values.

  Arduino Nano pin assignment:
    Motor 1 / DRV8833 channel A:
      AIN1 D9 (PWM), AIN2 D8
      Encoder A D2, Encoder B D4
    Motor 2 / DRV8833 channel B:
      BIN1 D10 (PWM), BIN2 D12
      Encoder A D3, Encoder B D5
    DRV8833 nSLEEP D7

  DRV8833 wiring:
    AOUT1/AOUT2 -> motor 1 terminals
    BOUT1/BOUT2 -> motor 2 terminals
    VM -> external motor supply (within the driver's specified range)
    GND -> motor-supply ground AND Arduino GND
    nSLEEP -> Nano D7
    AIN1/AIN2/BIN1/BIN2 -> pins listed above

  The two input pins for each bridge are driven as sign + PWM. At zero command,
  both inputs are low (coast). The driver is held asleep until a position
  command arrives and is put back to sleep on stop/watchdog timeout.

  Set the count limits below to match the real mechanical range.
*/

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

// DRV8833 logic inputs. D9 and D10 support PWM on a classic Nano.
const uint8_t AIN1 = 9;
const uint8_t AIN2 = 8;
const uint8_t BIN1 = 10;
const uint8_t BIN2 = 12;
const uint8_t NSLEEP = 7;

// Encoder pins: all are on PORTD and support pin-change interrupts on Nano.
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
bool driverAwake = false;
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

  const uint8_t old1 = previousAB & 0x03;
  const uint8_t new1 = currentAB & 0x03;
  const uint8_t old2 = (previousAB >> 2) & 0x03;
  const uint8_t new2 = (currentAB >> 2) & 0x03;

  encoder1 += QUAD_TABLE[(old1 << 2) | new1];
  encoder2 += QUAD_TABLE[(old2 << 2) | new2];
  previousAB = currentAB;
}

// DRV8833: PWM one input and hold the opposite input low to set direction.
// Both inputs low coasts the motor; no L298N enable/direction pins are used.
void setMotor(uint8_t input1, uint8_t input2, int command) {
  command = constrain(command, -MAX_PWM, MAX_PWM);
  if (command > 0) {
    digitalWrite(input2, LOW);
    analogWrite(input1, command);
  } else if (command < 0) {
    digitalWrite(input1, LOW);
    analogWrite(input2, -command);
  } else {
    analogWrite(input1, 0);
    analogWrite(input2, 0);
    digitalWrite(input1, LOW);
    digitalWrite(input2, LOW);
  }
}

void wakeDriver() {
  if (!driverAwake) {
    digitalWrite(NSLEEP, HIGH);
    delay(2);  // DRV8833 wake-up time is up to approximately 1 ms.
    driverAwake = true;
  }
}

void sleepDriver() {
  setMotor(AIN1, AIN2, 0);
  setMotor(BIN1, BIN2, 0);
  digitalWrite(NSLEEP, LOW);
  driverAwake = false;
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
  commandActive = false;
  sleepDriver();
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
    wakeDriver();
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
        inputIndex = 0;
      }
    }
  }
}

void setup() {
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(NSLEEP, OUTPUT);

  pinMode(ENC1_A, INPUT_PULLUP);
  pinMode(ENC1_B, INPUT_PULLUP);
  pinMode(ENC2_A, INPUT_PULLUP);
  pinMode(ENC2_B, INPUT_PULLUP);

  // Keep the H-bridges disabled during boot and serial initialization.
  digitalWrite(NSLEEP, LOW);
  driverAwake = false;
  setMotor(AIN1, AIN2, 0);
  setMotor(BIN1, BIN2, 0);

  Serial.begin(115200);

  noInterrupts();
  const uint8_t pins = PIND;
  previousAB =
    (((pins >> 2) & 0x01) << 0) |
    (((pins >> 4) & 0x01) << 1) |
    (((pins >> 3) & 0x01) << 2) |
    (((pins >> 5) & 0x01) << 3);
  PCICR |= (1 << PCIE2);
  PCMSK2 |= (1 << PCINT18) | (1 << PCINT20) |
            (1 << PCINT19) | (1 << PCINT21);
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

    if (commandActive && driverAwake) {
      t1 = constrain(t1, MIN_COUNT_1, MAX_COUNT_1);
      t2 = constrain(t2, MIN_COUNT_2, MAX_COUNT_2);

      int u1 = positionController(t1, p1, velocity1, KP1, KD1);
      int u2 = positionController(t2, p2, velocity2, KP2, KD2);

      if ((p1 <= MIN_COUNT_1 && u1 < 0) || (p1 >= MAX_COUNT_1 && u1 > 0)) u1 = 0;
      if ((p2 <= MIN_COUNT_2 && u2 < 0) || (p2 >= MAX_COUNT_2 && u2 > 0)) u2 = 0;

      setMotor(AIN1, AIN2, u1);
      setMotor(BIN1, BIN2, u2);
    } else {
      setMotor(AIN1, AIN2, 0);
      setMotor(BIN1, BIN2, 0);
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
