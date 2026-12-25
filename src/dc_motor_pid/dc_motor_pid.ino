/*
 * DC Motor Speed Control (Open-loop / P / PI / PID)
 * Board: Arduino Uno | Driver: L298N | Motor: JGB37-520 with encoder
 *
 * Team project (8 members). Repository maintained by Nada Nael Elsayed Elsetiha.
 */

#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// ---------- Pins ----------
const uint8_t PIN_ENCODER_A = 2;
const uint8_t PIN_ENCODER_B = 3;   // wired, not used for speed measurement
const uint8_t PIN_BTN_P     = 6;
const uint8_t PIN_BTN_PI    = 5;
const uint8_t PIN_BTN_PID   = 4;
const uint8_t PIN_LED_RED    = 12;
const uint8_t PIN_LED_GREEN  = 8;
const uint8_t PIN_LED_YELLOW = 7;
const uint8_t PIN_ENA = 11;
const uint8_t PIN_IN1 = 10;
const uint8_t PIN_IN2 = 9;
const uint8_t PIN_POT = A0;

// ---------- Configuration ----------
const float PPR     = 616.0;   // encoder pulses per output-shaft revolution
const float MAX_RPM = 140.0;

const float KP = 1.5;
const float KI = 2.0;
const float KD = 0.05;

const float PWM_MAX        = 255.0;
const float INTEGRAL_LIMIT = PWM_MAX / KI;   // anti-windup

const unsigned long SAMPLE_MS      = 100;
const unsigned long LCD_REFRESH_MS = 1000;
const unsigned long DEBOUNCE_MS    = 50;

// ---------- Types ----------
enum Mode { OPEN_LOOP, P_MODE, PI_MODE, PID_MODE };

struct Button {
  uint8_t pin;
  Mode mode;
  int lastReading;
  int stableState;
  unsigned long lastChange;
};

// ---------- State ----------
LiquidCrystal_I2C lcd(0x27, 16, 2);

Button buttons[] = {
  { PIN_BTN_P,   P_MODE,   HIGH, HIGH, 0 },
  { PIN_BTN_PI,  PI_MODE,  HIGH, HIGH, 0 },
  { PIN_BTN_PID, PID_MODE, HIGH, HIGH, 0 }
};

volatile long encoderCount = 0;

Mode currentMode = OPEN_LOOP;
float targetRPM     = 0;
float actualRPM     = 0;
float integral      = 0;
float previousError = 0;

unsigned long previousSample = 0;
unsigned long previousLCD    = 0;

// ---------- Encoder ----------
void countEncoder() {
  encoderCount++;
}

float readSpeedRPM(float dt) {
  noInterrupts();
  long pulses = encoderCount;
  encoderCount = 0;
  interrupts();

  return (pulses * 60.0) / (PPR * dt);
}

// ---------- Indicators ----------
const char* modeName() {
  switch (currentMode) {
    case P_MODE:   return "P";
    case PI_MODE:  return "PI";
    case PID_MODE: return "PID";
    default:       return "OPEN";
  }
}

// Open = green, P = red, PI = yellow, PID = all three
void updateLEDs() {
  bool pid = (currentMode == PID_MODE);
  digitalWrite(PIN_LED_GREEN,  pid || currentMode == OPEN_LOOP);
  digitalWrite(PIN_LED_RED,    pid || currentMode == P_MODE);
  digitalWrite(PIN_LED_YELLOW, pid || currentMode == PI_MODE);
}

void updateLCD() {
  char line1[17];
  char line2[17];

  snprintf(line1, sizeof(line1), "%-4s Target:%3d", modeName(), (int)targetRPM);
  snprintf(line2, sizeof(line2), "Actual:%3d RPM  ", (int)actualRPM);

  lcd.setCursor(0, 0);
  lcd.print(line1);
  lcd.print(" ");
  lcd.setCursor(0, 1);
  lcd.print(line2);
}

// ---------- Mode selection ----------
// Pressing the active mode's button returns to open loop.
void changeMode(Mode newMode) {
  currentMode = (currentMode == newMode) ? OPEN_LOOP : newMode;

  integral = 0;
  previousError = targetRPM - actualRPM;

  updateLEDs();
  updateLCD();
}

void checkButtons() {
  for (Button &button : buttons) {
    int reading = digitalRead(button.pin);

    if (reading != button.lastReading) {
      button.lastChange = millis();
    }

    if (millis() - button.lastChange >= DEBOUNCE_MS && reading != button.stableState) {
      button.stableState = reading;
      if (reading == LOW) {
        changeMode(button.mode);
      }
    }

    button.lastReading = reading;
  }
}

// ---------- Control ----------
float computeOutput(int potValue, float error, float dt) {
  if (currentMode == OPEN_LOOP) {
    integral = 0;
    return map(potValue, 0, 1023, 0, 255);
  }

  if (currentMode == P_MODE) {
    return KP * error;
  }

  integral = constrain(integral + error * dt, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
  float output = KP * error + KI * integral;

  if (currentMode == PID_MODE) {
    output += KD * (error - previousError) / dt;
  }

  return output;
}

// ---------- Arduino ----------
void setup() {
  Serial.begin(115200);

  pinMode(PIN_ENCODER_A, INPUT_PULLUP);
  pinMode(PIN_ENCODER_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENCODER_A), countEncoder, RISING);

  for (Button &button : buttons) {
    pinMode(button.pin, INPUT_PULLUP);
  }

  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_YELLOW, OUTPUT);

  pinMode(PIN_ENA, OUTPUT);
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_POT, INPUT);

  digitalWrite(PIN_IN1, HIGH);   // fixed direction
  digitalWrite(PIN_IN2, LOW);
  analogWrite(PIN_ENA, 0);

  Wire.begin();
  lcd.init();
  lcd.backlight();
  lcd.clear();

  updateLEDs();
  updateLCD();

  previousSample = millis();
}

void loop() {
  checkButtons();

  unsigned long now = millis();
  int potValue = analogRead(PIN_POT);
  targetRPM = (potValue / 1023.0) * MAX_RPM;

  if (now - previousSample >= SAMPLE_MS) {
    float dt = (now - previousSample) / 1000.0;
    previousSample = now;

    actualRPM = readSpeedRPM(dt);
    float error = targetRPM - actualRPM;
    float output = computeOutput(potValue, error, dt);

    if (targetRPM < 1.0) {       // stop the motor at zero reference
      output = 0;
      integral = 0;
    }

    int pwm = (int)constrain(output, 0.0, PWM_MAX);
    analogWrite(PIN_ENA, pwm);
    previousError = error;

    // Serial Plotter
    Serial.print("Target_RPM:");
    Serial.print(targetRPM);
    Serial.print("\tActual_RPM:");
    Serial.print(actualRPM);
    Serial.print("\tPWM:");
    Serial.println(pwm);
  }

  if (now - previousLCD >= LCD_REFRESH_MS) {
    previousLCD = now;
    updateLCD();
  }
}
