/*
  Inverted pendulum - Lab 7 PID - Group 02; נעם גיתית, נעם בן עמי, עדי אביב, שחר אלמוזלינוס
  Board: Arduino Uno. Library: Encoder by Paul Stoffregen.
  Wiring: ENA=9, IN1=10, IN2=11, encoder A=2, B=3 (use signal labels, not wire colors).
  Keep the kit's original power supply and USB connected during tests.
  Secure the kit to the table before enabling the motor.

  Serial Monitor: 115200 baud, New Line.
  Commands while stopped: p 30, i 5, d 0.2, a 3, z, g.
  s = stop; v = show settings.
  z sets the current position to zero. Hold the rod vertically upward.
  g starts a 10-second experiment. Gains are retained between runs.
  Reset restores the defaults and defines the current position as zero.

  Positive output increases the measured angle, as verified on this kit.
  Angle conversion uses 440 counts/revolution from the course slides.
  Kp: PWM/degree; Ki: PWM/(degree*second); Kd: PWM*second/degree.
  This version adds parameter input to the experimentally tested controller.
  Motor PWM is limited to +/-100. Stop threshold is +/-60 degrees.
*/

#include <Arduino.h>
#include <Encoder.h>
#include <ctype.h>
#include <math.h>
#include <stdlib.h>

const byte ENCODER_A = 2;
const byte ENCODER_B = 3;
const byte MOTOR_ENABLE = 9;
const byte MOTOR_CW = 10;
const byte MOTOR_CCW = 11;

const int MAX_PWM = 100;
const float COUNTS_PER_REVOLUTION = 440.0;
const float STOP_ANGLE_DEG = 60.0;
const float FILTER_TIME_SECONDS = 0.03;
const unsigned long TEST_DURATION_MS = 10000;
const unsigned long CONTROL_INTERVAL_MS = 5;
const unsigned long PRINT_INTERVAL_MS = 20;

Encoder myEnc(ENCODER_B, ENCODER_A);

float Kp = 30.0;
float Ki = 5.0;
float Kd = 0.2;
float targetAngle = 3.0;
float integralTerm = 0.0;
float previousAngle = 0.0;
float filteredVelocity = 0.0;

bool running = false;
unsigned long startTime = 0;
unsigned long lastControlTime = 0;
unsigned long lastPrintTime = 0;

char inputLine[32];
byte inputLength = 0;
bool inputOverflow = false;

float readAngle() {
  return myEnc.read() * 360.0 / COUNTS_PER_REVOLUTION;
}

void setMotor(int command) {
  command = constrain(command, -MAX_PWM, MAX_PWM);
  digitalWrite(MOTOR_CW, command < 0 ? HIGH : LOW);
  digitalWrite(MOTOR_CCW, command > 0 ? HIGH : LOW);
  analogWrite(MOTOR_ENABLE, abs(command));
}

void stopMotor() {
  setMotor(0);
  running = false;
  integralTerm = 0.0;
  filteredVelocity = 0.0;
}

void printSettings() {
  Serial.print(F("# Kp="));
  Serial.print(Kp, 3);
  Serial.print(F(" Ki="));
  Serial.print(Ki, 3);
  Serial.print(F(" Kd="));
  Serial.print(Kd, 3);
  Serial.print(F(" target_deg="));
  Serial.println(targetAngle, 3);
}

void printSample(unsigned long elapsed, float angle) {
  Serial.print(elapsed);
  Serial.print(',');
  Serial.print(angle, 3);
  Serial.print(',');
  Serial.println(targetAngle, 3);
}

void startExperiment() {
  float angle = readAngle();
  if (abs(angle) >= STOP_ANGLE_DEG) {
    Serial.println(F("ERROR: angle outside test range. Reposition the rod."));
    return;
  }

  integralTerm = 0.0;
  filteredVelocity = 0.0;
  previousAngle = angle;
  printSettings();
  Serial.println(F("time_ms,angle_deg,target_deg"));
  printSample(0, angle);

  startTime = millis();
  lastControlTime = startTime;
  lastPrintTime = startTime;
  running = true;
}

void processCommand(char *line) {
  while (isspace((unsigned char)*line)) {
    line++;
  }
  if (*line == '\0') {
    return;
  }

  char command = *line++;
  while (isspace((unsigned char)*line)) {
    line++;
  }

  bool parameterCommand = command == 'p' || command == 'i' ||
                          command == 'd' || command == 'a';

  if (!parameterCommand) {
    if (*line != '\0') {
      Serial.println(F("ERROR: use one command per line."));
      return;
    }
    if (command == 's') {
      if (running) {
        printSample(millis() - startTime, readAngle());
      }
      stopMotor();
      Serial.println(F("# Stopped by user"));
    } else if (command == 'v') {
      printSettings();
    } else if (running) {
      Serial.println(F("ERROR: stop before changing settings or zero."));
    } else if (command == 'g') {
      startExperiment();
    } else if (command == 'z') {
      myEnc.write(0);
      Serial.println(F("# Zero set. Motor is stopped."));
    } else {
      Serial.println(F("ERROR: commands are p, i, d, a, z, g, s, v."));
    }
    return;
  }

  if (running) {
    Serial.println(F("ERROR: stop before changing parameters."));
    return;
  }

  char *end;
  float value = strtod(line, &end);
  if (end == line || !isfinite(value)) {
    Serial.println(F("ERROR: enter a finite number."));
    return;
  }
  while (isspace((unsigned char)*end)) {
    end++;
  }
  if (*end != '\0') {
    Serial.println(F("ERROR: invalid number."));
    return;
  }

  if (command == 'a') {
    if (value < -15.0 || value > 15.0) {
      Serial.println(F("ERROR: target must be between -15 and 15 degrees."));
      return;
    }
    targetAngle = value;
  } else {
    // Bounds keep numerical calculations within a practical finite range.
    if (value < 0.0 || value > 1000.0) {
      Serial.println(F("ERROR: gains must be between 0 and 1000."));
      return;
    }
    if (command == 'p') Kp = value;
    if (command == 'i') Ki = value;
    if (command == 'd') Kd = value;
  }
  printSettings();
}

void readCommands() {
  // Bound work per pass so serial traffic does not monopolize the loop.
  for (byte processed = 0; processed < sizeof(inputLine) &&
       Serial.available() > 0; processed++) {
    char character = Serial.read();
    if (character == '\r' || character == '\n') {
      if (inputOverflow) {
        Serial.println(F("ERROR: command too long."));
      } else if (inputLength > 0) {
        inputLine[inputLength] = '\0';
        processCommand(inputLine);
      }
      inputLength = 0;
      inputOverflow = false;
    } else if (!inputOverflow) {
      if (inputLength < sizeof(inputLine) - 1) {
        inputLine[inputLength++] = character;
      } else {
        inputOverflow = true;
      }
    }
  }
}

void setup() {
  digitalWrite(MOTOR_ENABLE, LOW);
  digitalWrite(MOTOR_CW, LOW);
  digitalWrite(MOTOR_CCW, LOW);
  pinMode(MOTOR_ENABLE, OUTPUT);
  pinMode(MOTOR_CW, OUTPUT);
  pinMode(MOTOR_CCW, OUTPUT);
  stopMotor();

  Serial.begin(115200);
  myEnc.write(0);
  Serial.println(F("# Commands: p 30, i 5, d 0.2, a 3, z, g, s, v"));
  Serial.println(F("# Gains: 0..1000. Target: -15..15 deg. Run: 10 s."));
  Serial.println(F("# Use New Line. Zero with the rod vertically upward."));
  printSettings();
}

void loop() {
  if (running) {
    unsigned long now = millis();
    float angle = readAngle();

    if (now - startTime >= TEST_DURATION_MS ||
        abs(angle) >= STOP_ANGLE_DEG) {
      printSample(now - startTime, angle);
      stopMotor();
      Serial.println(F("# Stopped: time or angle limit"));
    } else {
      if (now - lastControlTime >= CONTROL_INTERVAL_MS) {
        float dt = (now - lastControlTime) / 1000.0;
        lastControlTime = now;

        float error = targetAngle - angle;
        float proportionalTerm = Kp * error;
        float velocity = (angle - previousAngle) / dt;
        previousAngle = angle;

        float alpha = dt / (FILTER_TIME_SECONDS + dt);
        filteredVelocity += alpha * (velocity - filteredVelocity);
        float derivativeTerm = -Kd * filteredVelocity;

        float candidateIntegral = constrain(
          integralTerm + Ki * error * dt,
          -float(MAX_PWM), float(MAX_PWM)
        );
        float candidateOutput = proportionalTerm +
                                candidateIntegral + derivativeTerm;

        bool withinLimits = candidateOutput >= -MAX_PWM &&
                            candidateOutput <= MAX_PWM;
        bool reducingSaturation =
          (candidateOutput > MAX_PWM && error < 0) ||
          (candidateOutput < -MAX_PWM && error > 0);

        if (withinLimits || reducingSaturation) {
          integralTerm = candidateIntegral;
        }

        float output = constrain(
          proportionalTerm + integralTerm + derivativeTerm,
          -float(MAX_PWM), float(MAX_PWM)
        );
        setMotor(int(output));
      }

      if (now - lastPrintTime >= PRINT_INTERVAL_MS) {
        lastPrintTime = now;
        printSample(now - startTime, angle);
      }
    }
  }

  readCommands();
}
