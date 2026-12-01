#include <Arduino.h>
#include <math.h>
#include <stdlib.h>

// ================= PINS =================

const uint8_t AIN1 = 9;
const uint8_t AIN2 = 8;

const uint8_t BIN1 = 10;
const uint8_t BIN2 = 12;

const uint8_t ENC1_A = 2;
const uint8_t ENC1_B = 4;

const uint8_t ENC2_A = 3;
const uint8_t ENC2_B = 5;

// ================= LIMITS =================

const long MIN_COUNT_1 = -144;
const long MAX_COUNT_1 =  144;

const long MIN_COUNT_2 = -144;
const long MAX_COUNT_2 =  144;

// ================= CONTROL =================

const int MAX_PWM = 180;
const int MIN_PWM = 35;

const float KP1 = 0.50f;
const float KD1 = 0.02f;

const float KP2 = 0.50f;
const float KD2 = 0.02f;

const long POSITION_TOLERANCE = 3;

// ================ WALKING =================

const float WALK_FREQ = 0.20f;

const float HIP_AMP   = 70.0f;
const float KNEE_AMP  = 100.0f;
const float KNEE_BIAS = 10.0f;

// ================= ENCODERS =================

volatile long encoder1 = 0;
volatile long encoder2 = 0;

volatile uint8_t previousAB = 0;

const int8_t QUAD_TABLE[16] =
{
   0,-1, 1, 0,
   1, 0, 0,-1,
  -1, 0, 0, 1,
   0, 1,-1, 0
};

// ================= STATE =================

bool walkMode = false;
bool commandActive = false;

long target1 = 0;
long target2 = 0;

float velocity1 = 0;
float velocity2 = 0;

long previousPosition1 = 0;
long previousPosition2 = 0;

unsigned long walkStartMs = 0;
unsigned long lastControlUs = 0;
unsigned long lastFeedbackMs = 0;

// ================= SERIAL =================

char inputLine[64];
uint8_t inputIndex = 0;

// ==========================================

void encoderISR()
{
  uint8_t pins = PIND;

  uint8_t currentAB =
      (((pins >> 2) & 1) << 0) |
      (((pins >> 4) & 1) << 1) |
      (((pins >> 3) & 1) << 2) |
      (((pins >> 5) & 1) << 3);

  uint8_t old1 = previousAB & 0x03;
  uint8_t new1 = currentAB & 0x03;

  uint8_t old2 = (previousAB >> 2) & 0x03;
  uint8_t new2 = (currentAB >> 2) & 0x03;

  encoder1 += QUAD_TABLE[(old1 << 2) | new1];
  encoder2 += QUAD_TABLE[(old2 << 2) | new2];

  previousAB = currentAB;
}

// ==========================================

void setMotor(uint8_t in1, uint8_t in2, int pwm)
{
  pwm = constrain(pwm, -MAX_PWM, MAX_PWM);

  if (pwm > 0)
  {
    digitalWrite(in2, LOW);
    analogWrite(in1, pwm);
  }
  else if (pwm < 0)
  {
    digitalWrite(in1, LOW);
    analogWrite(in2, -pwm);
  }
  else
  {
    analogWrite(in1, 0);
    analogWrite(in2, 0);

    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }
}

// ==========================================

int positionController(
  long target,
  long position,
  float velocity,
  float kp,
  float kd)
{
  long error = target - position;

  if (labs(error) <= POSITION_TOLERANCE)
    return 0;

  float output =
      kp * error
      - kd * velocity;

  int pwm =
      constrain((int)output,
                -MAX_PWM,
                 MAX_PWM);

  if (pwm > 0 && pwm < MIN_PWM)
    pwm = MIN_PWM;

  if (pwm < 0 && pwm > -MIN_PWM)
    pwm = -MIN_PWM;

  return pwm;
}

// ==========================================

void stopSystem()
{
  walkMode = false;
  commandActive = false;

  setMotor(AIN1, AIN2, 0);
  setMotor(BIN1, BIN2, 0);

  Serial.println("STOPPED");
}

// ==========================================

void processCommand(char *line)
{
  if (line[0] == 'W' || line[0] == 'w')
  {
    walkMode = true;
    commandActive = true;

    walkStartMs = millis();

    Serial.println("WALKING");
    return;
  }

  if (line[0] == 'S' || line[0] == 's')
  {
    stopSystem();
    return;
  }

  long p1;
  long p2;

  if (sscanf(line, "P %ld %ld", &p1, &p2) == 2)
  {
    walkMode = false;
    commandActive = true;

    target1 = constrain(
      p1,
      MIN_COUNT_1,
      MAX_COUNT_1);

    target2 = constrain(
      p2,
      MIN_COUNT_2,
      MAX_COUNT_2);

    Serial.println("POSITION COMMAND");
  }
}

// ==========================================

void readSerialCommands()
{
  while (Serial.available())
  {
    char c = Serial.read();

    if (c == '\n')
    {
      inputLine[inputIndex] = '\0';

      processCommand(inputLine);

      inputIndex = 0;
    }
    else if (c != '\r')
    {
      if (inputIndex < sizeof(inputLine) - 1)
      {
        inputLine[inputIndex++] = c;
      }
    }
  }
}

// ==========================================

ISR(PCINT2_vect)
{
  encoderISR();
}

// ==========================================

void setup()
{
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  pinMode(ENC1_A, INPUT_PULLUP);
  pinMode(ENC1_B, INPUT_PULLUP);

  pinMode(ENC2_A, INPUT_PULLUP);
  pinMode(ENC2_B, INPUT_PULLUP);

  Serial.begin(115200);

  uint8_t pins = PIND;

  previousAB =
      (((pins >> 2) & 1) << 0) |
      (((pins >> 4) & 1) << 1) |
      (((pins >> 3) & 1) << 2) |
      (((pins >> 5) & 1) << 3);

  PCICR |= (1 << PCIE2);

  PCMSK2 |=
      (1 << PCINT18) |
      (1 << PCINT19) |
      (1 << PCINT20) |
      (1 << PCINT21);

  lastControlUs = micros();

  Serial.println("READY");
  Serial.println("W = walk");
  Serial.println("S = stop");
  Serial.println("P pos1 pos2");
}

// ==========================================

void loop()
{
  readSerialCommands();

  if (walkMode)
  {
    float t =
      (millis() - walkStartMs) / 1000.0f;

    float phase =
      2.0f * PI * WALK_FREQ * t;

    target1 =
      (long)(HIP_AMP * sin(phase));

    float knee =
      KNEE_BIAS +
      KNEE_AMP *
      max(0.0f, sin(phase));

    target2 = (long)knee;
  }

  unsigned long nowUs = micros();

  if (nowUs - lastControlUs >= 10000)
  {
    float dt =
      (nowUs - lastControlUs) / 1000000.0f;

    lastControlUs = nowUs;

    long p1;
    long p2;

    noInterrupts();
    p1 = encoder1;
    p2 = encoder2;
    interrupts();

    velocity1 =
      (p1 - previousPosition1) / dt;

    velocity2 =
      (p2 - previousPosition2) / dt;

    previousPosition1 = p1;
    previousPosition2 = p2;

    if (commandActive)
    {
      int u1 =
        positionController(
          target1,
          p1,
          velocity1,
          KP1,
          KD1);

      int u2 =
        positionController(
          target2,
          p2,
          velocity2,
          KP2,
          KD2);

      setMotor(AIN1, AIN2, u1);
      setMotor(BIN1, BIN2, u2);
    }
  }

  unsigned long nowMs = millis();

  if (nowMs - lastFeedbackMs >= 50)
  {
    lastFeedbackMs = nowMs;

    Serial.print("F,");
    Serial.print(encoder1);
    Serial.print(",");
    Serial.print(encoder2);
    Serial.print(",");
    Serial.print(velocity1);
    Serial.print(",");
    Serial.println(velocity2);
  }
}
