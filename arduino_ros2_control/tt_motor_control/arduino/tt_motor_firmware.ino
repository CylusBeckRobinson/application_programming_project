/*
  Two TT encoder motors + DRV8833, Arduino Nano.

  Serial protocol at 115200 baud:
    P <target_count_1> <target_count_2>\n
    S\n
  Feedback at 20 Hz:
    F,<position1>,<position2>,<velocity1_counts_s>,<velocity2_counts_s>\n

  Encoder assumption: 576 quadrature counts per OUTPUT-shaft revolution.
  Verify this experimentally before relying on absolute position values.

  Pins:
    Motor 1: AIN1 D9, AIN2 D10, encoder A D2, B D4
    Motor 2: AIN1 D11, AIN2 D12, encoder A D3, B D7

  Set the count limits below to match the real mechanical range.
  These are secondary software stops, not a replacement for limit switches.
*/

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

const uint8_t SLEEP_PIN = 8;

// Motor 1
const uint8_t AIN1 = 9;
const uint8_t AIN2 = 10;

// Motor 2
const uint8_t BIN1 = 5;
const uint8_t BIN2 = 6;

// Encoders
const uint8_t ENC1_A = 2;
const uint8_t ENC1_B = 4;
const uint8_t ENC2_A = 3;
const uint8_t ENC2_B = 7;

const long MIN_COUNT_1 = -144;
const long MAX_COUNT_1 =  144;
const long MIN_COUNT_2 = -144;
const long MAX_COUNT_2 =  144;

const int MAX_PWM = 180;
const int MIN_PWM = 35;

const float KP1 = 0.50f;
const float KD1 = 0.02f;

const float KP2 = 0.50f;
const float KD2 = 0.02f;

const long POSITION_TOLERANCE = 3;

volatile long encoder1 = 0;
volatile long encoder2 = 0;

long target1 = 0;
long target2 = 0;

bool commandActive = false;

unsigned long lastCommandMs = 0;
unsigned long lastControlUs = 0;
unsigned long lastFeedbackMs = 0;

long previousPosition1 = 0;
long previousPosition2 = 0;

float velocity1 = 0.0f;
float velocity2 = 0.0f;

char inputLine[64];
uint8_t inputIndex = 0;

void encoder1ISR()
{
    if (digitalRead(ENC1_B))
        encoder1++;
    else
        encoder1--;
}

void encoder2ISR()
{
    if (digitalRead(ENC2_B))
        encoder2++;
    else
        encoder2--;
}

void setMotorDRV8833(
    uint8_t in1,
    uint8_t in2,
    int command)
{
    command = constrain(command, -MAX_PWM, MAX_PWM);

    if (command > 0)
    {
        analogWrite(in1, command);
        analogWrite(in2, 0);
    }
    else if (command < 0)
    {
        analogWrite(in1, 0);
        analogWrite(in2, -command);
    }
    else
    {
        analogWrite(in1, 0);
        analogWrite(in2, 0);
    }
}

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

    float output = kp * error - kd * velocity;

    int pwm =
        (int)constrain(output,
                       (float)-MAX_PWM,
                       (float) MAX_PWM);

    if (pwm > 0 && pwm < MIN_PWM)
        pwm = MIN_PWM;

    if (pwm < 0 && pwm > -MIN_PWM)
        pwm = -MIN_PWM;

    return pwm;
}

void stopAtCurrentPosition()
{
    noInterrupts();

    target1 = encoder1;
    target2 = encoder2;

    interrupts();

    setMotorDRV8833(AIN1, AIN2, 0);
    setMotorDRV8833(BIN1, BIN2, 0);

    commandActive = false;
}

void processCommand(char* line)
{
    if (line[0] == 'S')
    {
        stopAtCurrentPosition();
        return;
    }

    long requested1;
    long requested2;

    if (sscanf(line, "P %ld %ld",
               &requested1,
               &requested2) == 2)
    {
        target1 =
            constrain(requested1,
                      MIN_COUNT_1,
                      MAX_COUNT_1);

        target2 =
            constrain(requested2,
                      MIN_COUNT_2,
                      MAX_COUNT_2);

        commandActive = true;
        lastCommandMs = millis();
    }
}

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
                inputLine[inputIndex++] = c;
            else
                inputIndex = 0;
        }
    }
}

void setup()
{
    Serial.begin(115200);

    pinMode(SLEEP_PIN, OUTPUT);
    digitalWrite(SLEEP_PIN, HIGH);

    pinMode(AIN1, OUTPUT);
    pinMode(AIN2, OUTPUT);

    pinMode(BIN1, OUTPUT);
    pinMode(BIN2, OUTPUT);

    pinMode(ENC1_A, INPUT_PULLUP);
    pinMode(ENC1_B, INPUT_PULLUP);

    pinMode(ENC2_A, INPUT_PULLUP);
    pinMode(ENC2_B, INPUT_PULLUP);

    attachInterrupt(
        digitalPinToInterrupt(ENC1_A),
        encoder1ISR,
        RISING);

    attachInterrupt(
        digitalPinToInterrupt(ENC2_A),
        encoder2ISR,
        RISING);

    lastCommandMs = millis();
    lastControlUs = micros();
}

void loop()
{
    readSerialCommands();

    unsigned long nowMs = millis();

    if (commandActive &&
        (nowMs - lastCommandMs > 500))
    {
        stopAtCurrentPosition();
    }

    unsigned long nowUs = micros();

    if (nowUs - lastControlUs >= 10000)
    {
        float dt =
            (nowUs - lastControlUs) /
            1000000.0f;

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

            setMotorDRV8833(
                AIN1,
                AIN2,
                u1);

            setMotorDRV8833(
                BIN1,
                BIN2,
                u2);
        }
        else
        {
            setMotorDRV8833(
                AIN1,
                AIN2,
                0);

            setMotorDRV8833(
                BIN1,
                BIN2,
                0);
        }
    }

    if (nowMs - lastFeedbackMs >= 50)
    {
        lastFeedbackMs = nowMs;

        long p1;
        long p2;

        noInterrupts();
        p1 = encoder1;
        p2 = encoder2;
        interrupts();

        Serial.print("F,");
        Serial.print(p1);
        Serial.print(",");
        Serial.print(p2);
        Serial.print(",");
        Serial.print(velocity1, 3);
        Serial.print(",");
        Serial.println(velocity2, 3);
    }
}
