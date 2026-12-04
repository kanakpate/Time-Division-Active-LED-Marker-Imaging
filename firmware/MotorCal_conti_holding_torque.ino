/*
 * ESP32 two-motor, three-LED controller for camera feedback.
 *
 * Marker LEDs:
 *   A = wrist marker
 *   B = elbow marker
 *   C = fixed base / shoulder-pivot marker
 *
 * IMPORTANT: GPIO35 is INPUT ONLY on standard ESP32 DevKit/WROOM boards.
 * Do NOT connect the third LED to GPIO35. This sketch uses GPIO25.
 *
 * Serial commands
 *   A / B / C / 0      select one marker LED / all LEDs off
 *   PFA40,120          120-ms forward pulse for motor A, 40% command
 *   PRA40,120          120-ms reverse pulse for motor A, 40% command
 *   FA40 / RB55        continuous manual motion; S stops
 *   HRA70              timed continuous holding torque, Motor A reverse, 70%; S stops
 *   S                  immediate motor stop
 *   Z                  ACS712 zero-current calibration (replaces old C command)
 *   I                  one current read
 *
 * H commands provide a short, deliberately limited continuous holding-torque test.
 * Every H command automatically stops after HOLD_MAX_MS or immediately on S.
 */

#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <EEPROM.h>

// ---------- Motor pins ----------
#define ENA 13
#define IN1 12
#define IN2 14
#define ENB 19
#define IN3 4
#define IN4 5

// ---------- LED marker pins ----------
#define LED_WRIST_PIN 32  // serial command A
#define LED_ELBOW_PIN 33  // serial command B
#define LED_BASE_PIN 25   // serial command C; GPIO35 cannot be used as output

// ---------- PWM ----------
#define PWM_FREQ 5000
#define PWM_RESOLUTION 10
#define MAX_DUTY 1023
#define MIN_DUTY 600         // tune only after safe unloaded tests
#define HOLD_MAX_MS 15000UL  // hardware safety timeout for continuous holding torque

// ---------- ACS712 / ADS1115 ----------
#define ADS1115_ADDRESS 0x48
#define ADC_CHANNEL 0
#define SENSITIVITY 0.066f
#define ADS_GAIN GAIN_TWOTHIRDS
#define ADS_LSB_VOLTS 0.0001875f
#define EEPROM_SIZE 64
#define CAL_VALUE_ADDR 0
#define CAL_FLAG_ADDR 10
#define CAL_FLAG_VALUE 12345

Adafruit_ADS1115 ads;
bool adsPresent = false;
float zeroRef = 0.0f;
bool holdingActive = false;
unsigned long holdingStartMs = 0;

void setMotor(char motor, bool forward, int speedPercent);
void stopMotor(char motor);
void stopBothMotors();
void setLed(char which);
void pulseMotor(char direction, char motor, int speed, unsigned long durationMs);
void startHoldingTorque(char direction, char motor, int speed);
void calibrateZero();
void readAndPrintCurrent();
void printHelp();

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);

  pinMode(LED_ELBOW_PIN, OUTPUT);
  pinMode(LED_WRIST_PIN, OUTPUT);
  pinMode(LED_BASE_PIN, OUTPUT);
  setLed('0');

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);
  ledcAttach(ENA, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(ENB, PWM_FREQ, PWM_RESOLUTION);
  stopBothMotors();

  EEPROM.begin(EEPROM_SIZE);
  Wire.begin();
  adsPresent = ads.begin(ADS1115_ADDRESS);
  if (adsPresent) {
    ads.setGain(ADS_GAIN);
    ads.setDataRate(RATE_ADS1115_128SPS);
    int flag = 0;
    EEPROM.get(CAL_FLAG_ADDR, flag);
    if (flag == CAL_FLAG_VALUE) {
      EEPROM.get(CAL_VALUE_ADDR, zeroRef);
      Serial.printf("Current zero reference loaded: %.6f V\n", zeroRef);
    } else {
      Serial.println("No ACS712 zero calibration. Use Z with no motor current.");
    }
  } else {
    Serial.println("WARNING: ADS1115 not found; current measurement disabled.");
  }

  Serial.println("READY: 3-LED base/elbow/wrist pulse controller");
  printHelp();
}

void loop() {
  if (holdingActive && (millis() - holdingStartMs >= HOLD_MAX_MS)) {
    stopBothMotors();
    holdingActive = false;
    Serial.println("HOLD_TIMEOUT_STOPPED");
  }
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (!cmd.length()) return;
  cmd.toUpperCase();

  // Marker LED selection: A=wrist, B=elbow, C=base, 0=all off.
  if (cmd == "A" || cmd == "B" || cmd == "C" || cmd == "0") {
    setLed(cmd.charAt(0));
    return;
  }

  if (cmd == "S") {
    stopBothMotors();
    holdingActive = false;
    Serial.println("STOPPED");
    return;
  }

  // Current commands: Z replaces old C because C now selects base LED.
  if (cmd == "Z") {
    if (adsPresent) calibrateZero();
    else Serial.println("ADS1115 missing");
    return;
  }
  if (cmd == "I") {
    if (adsPresent) readAndPrintCurrent();
    else Serial.println("ADS1115 missing");
    return;
  }

  // Limited continuous holding torque: H<direction><motor><speed>
  // Example: HRA70 keeps Motor A reverse at 70% for at most HOLD_MAX_MS.
  if (cmd.charAt(0) == 'H' && cmd.length() >= 4) {
    char direction = cmd.charAt(1);
    char motor = cmd.charAt(2);
    int speed = cmd.substring(3).toInt();
    if ((direction == 'F' || direction == 'R') && (motor == 'A' || motor == 'B') && speed >= 1 && speed <= 100) {
      startHoldingTorque(direction, motor, speed);
    } else {
      Serial.println("ERR hold command. Use HRA70 or HFB60.");
    }
    return;
  }

  // Timed pulse: P<direction><motor><speed>,<milliseconds>
  // Examples: PRA40,120   PFB45,80
  if (cmd.charAt(0) == 'P' && cmd.length() >= 6) {
    char direction = cmd.charAt(1);
    char motor = cmd.charAt(2);
    int comma = cmd.indexOf(',');
    if ((direction == 'F' || direction == 'R') && (motor == 'A' || motor == 'B') && comma > 3) {
      int speed = cmd.substring(3, comma).toInt();
      unsigned long durationMs = (unsigned long)cmd.substring(comma + 1).toInt();
      if (speed >= 1 && speed <= 100 && durationMs >= 10 && durationMs <= 2000) {
        pulseMotor(direction, motor, speed, durationMs);
      } else {
        Serial.println("ERR pulse range: speed 1..100, duration 10..2000 ms.");
      }
    } else {
      Serial.println("ERR pulse format. Use PRA40,120.");
    }
    return;
  }

  // Continuous manual motor control: FA40, RA40, FB40, RB40.
  if ((cmd.charAt(0) == 'F' || cmd.charAt(0) == 'R') && cmd.length() >= 3) {
    char direction = cmd.charAt(0);
    char motor = cmd.charAt(1);
    int speed = cmd.substring(2).toInt();
    if ((motor == 'A' || motor == 'B') && speed >= 0 && speed <= 100) {
      setMotor(motor, direction == 'F', speed);
      Serial.printf("CONTINUOUS %c%c %d%%\n", direction, motor, speed);
    } else {
      Serial.println("ERR continuous command. Use FA40 or RB55.");
    }
    return;
  }

  if (cmd == "?") {
    printHelp();
    return;
  }

  Serial.print("ERR unknown command: ");
  Serial.println(cmd);
}

void setLed(char which) {
  digitalWrite(LED_WRIST_PIN, which == 'A' ? HIGH : LOW);
  digitalWrite(LED_ELBOW_PIN, which == 'B' ? HIGH : LOW);
  digitalWrite(LED_BASE_PIN, which == 'C' ? HIGH : LOW);
  Serial.printf("LED %c\n", which);
}

void setMotor(char motor, bool forward, int speedPercent) {
  speedPercent = constrain(speedPercent, 0, 100);
  int duty = 0;
  if (speedPercent > 0) {
    duty = map(speedPercent, 1, 100, MIN_DUTY, MAX_DUTY);
    duty = constrain(duty, MIN_DUTY, MAX_DUTY);
  }

  if (motor == 'A') {
    if (duty == 0) {
      ledcWrite(ENA, 0);
      digitalWrite(IN1, LOW);
      digitalWrite(IN2, LOW);
    } else {
      digitalWrite(IN1, forward ? HIGH : LOW);
      digitalWrite(IN2, forward ? LOW : HIGH);
      ledcWrite(ENA, duty);
    }
  } else if (motor == 'B') {
    if (duty == 0) {
      ledcWrite(ENB, 0);
      digitalWrite(IN3, LOW);
      digitalWrite(IN4, LOW);
    } else {
      digitalWrite(IN3, forward ? HIGH : LOW);
      digitalWrite(IN4, forward ? LOW : HIGH);
      ledcWrite(ENB, duty);
    }
  }
}

void stopMotor(char motor) {
  setMotor(motor, true, 0);
}
void stopBothMotors() {
  stopMotor('A');
  stopMotor('B');
}

void startHoldingTorque(char direction, char motor, int speed) {
  stopBothMotors();
  setMotor(motor, direction == 'F', speed);
  holdingActive = true;
  holdingStartMs = millis();
  Serial.printf("HOLD_ACTIVE %c%c %d%% max=%lu ms\n", direction, motor, speed, HOLD_MAX_MS);
}

void pulseMotor(char direction, char motor, int speed, unsigned long durationMs) {
  setMotor(motor, direction == 'F', speed);
  delay(durationMs);
  stopMotor(motor);
  Serial.printf("PULSE_DONE %c%c %d%% %lu ms\n", direction, motor, speed, durationMs);
}

void calibrateZero() {
  Serial.println("CURRENT_ZERO: ensure no current flows; starting in 3 s.");
  delay(3000);
  long sum = 0;
  for (int i = 0; i < 500; ++i) {
    sum += ads.readADC_SingleEnded(ADC_CHANNEL);
    delay(2);
  }
  float avgAdc = sum / 500.0f;
  zeroRef = avgAdc * ADS_LSB_VOLTS;
  EEPROM.put(CAL_VALUE_ADDR, zeroRef);
  EEPROM.put(CAL_FLAG_ADDR, CAL_FLAG_VALUE);
  EEPROM.commit();
  Serial.printf("CURRENT_ZERO_DONE %.6f V\n", zeroRef);
}

void readAndPrintCurrent() {
  long sum = 0;
  for (int i = 0; i < 100; ++i) {
    sum += ads.readADC_SingleEnded(ADC_CHANNEL);
    delay(1);
  }
  float avgAdc = sum / 100.0f;
  float voltage = avgAdc * ADS_LSB_VOLTS;
  float current = (voltage - zeroRef) / SENSITIVITY;
  Serial.printf("CURRENT adc=%.1f V=%.4f A=%.3f\n", avgAdc, voltage, current);
}

void printHelp() {
  Serial.println("Commands:");
  Serial.println("  A / B / C / 0      wrist LED / elbow LED / base LED / all off");
  Serial.println("  PRA40,120          reverse pulse Motor A, 40%, 120 ms; stops automatically");
  Serial.println("  PFB40,120          forward pulse Motor B, 40%, 120 ms; stops automatically");
  Serial.println("  FA40 / RB55        manual continuous motion; stop with S");
  Serial.println("  HRA70 / HFB60      holding torque (15 s safety timeout); stop with S");
  Serial.println("  S                  stop both motors immediately");
  Serial.println("  Z / I              ACS712 zero calibration / read current once");
}
