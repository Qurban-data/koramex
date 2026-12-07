/*
 * ------------------------------------------------------------
 *  KORAMEX - Smart Parking System               firmware v1.0
 * ------------------------------------------------------------
 *  Board    : Arduino Uno R3 (ATmega328P @ 16 MHz)
 *  Sensors  : HC-SR04 (entry gate), 6x IR (bays P1-P6), 1x IR (exit)
 *  Actuator : SG90 servo (barrier arm, 0 = closed, 90 = open)
 *  Display  : 16x2 LCD with PCF8574 I2C backpack (address 0x27)
 *  LEDs     : one pin per bay -> HIGH = green (free), LOW = red
 *             green: pin -> 220R -> LED -> GND
 *             red  : 5V  -> 220R -> LED -> pin
 *
 *  Library  : "LiquidCrystal I2C" by Frank de Brabander
 *             (Arduino IDE -> Tools -> Manage Libraries)
 * ------------------------------------------------------------
 */

#include <Wire.h>
#include <Servo.h>
#include <LiquidCrystal_I2C.h>

// ---------- Pin map -----------------------------------------
const uint8_t PIN_TRIG    = 2;
const uint8_t PIN_ECHO    = 3;
const uint8_t PIN_SERVO   = 9;
const uint8_t PIN_IR_EXIT = A3;

const uint8_t BAY_COUNT = 6;
const uint8_t PIN_IR_BAY[BAY_COUNT]  = { 4, 5, 6, 7, 8, 10 };
const uint8_t PIN_LED_BAY[BAY_COUNT] = { 11, 12, 13, A0, A1, A2 };

// ---------- Tuning ------------------------------------------
const uint8_t  DETECT_CM        = 15;     // car is at the gate below this
const uint8_t  RELEASE_CM       = 25;     // hysteresis: car has moved on
const uint8_t  SERVO_CLOSED     = 0;
const uint8_t  SERVO_OPEN       = 90;
const uint16_t GATE_HOLD_MS     = 4000;   // barrier stays open this long
const uint16_t PING_PERIOD_MS   = 60;     // HC-SR04 minimum cycle time
const uint16_t SCAN_PERIOD_MS   = 10;     // IR scan period
const uint8_t  DEBOUNCE_TICKS   = 5;      // 5 x 10 ms = 50 ms stable
const uint32_t ENTRY_TIMEOUT_MS = 60000;  // drop a reservation after 60 s

LiquidCrystal_I2C lcd(0x27, 16, 2);
Servo barrier;

bool     bayOccupied[BAY_COUNT];
uint8_t  bayDebounce[BAY_COUNT];
uint8_t  occupiedCount   = 0;
uint8_t  pendingEntries  = 0;   // cars past the gate that have not parked yet
uint32_t pendingSince    = 0;

bool     gateOpen        = false;
bool     carAtGate       = false;
bool     fullLogged      = false;
bool     exitBeamBlocked = false;
uint32_t gateOpenedAt    = 0;
uint32_t lastPing        = 0;
uint32_t lastScan        = 0;

// ------------------------------------------------------------
uint8_t freeSpots() {
  int16_t f = (int16_t)BAY_COUNT - occupiedCount - pendingEntries;
  return f > 0 ? (uint8_t)f : 0;
}

void logTag(const __FlashStringHelper *tag) {
  Serial.print('[');
  Serial.print(tag);
  Serial.print(F("] "));
}

void logFree() {
  Serial.print(F(" | Free: "));
  Serial.print(freeSpots());
  Serial.print('/');
  Serial.println(BAY_COUNT);
}

int readDistanceCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long echoUs = pulseIn(PIN_ECHO, HIGH, 25000UL); // ~4 m max
  if (echoUs == 0) return -1;                              // no echo
  return (int)(echoUs / 58UL);
}

void setBayLed(uint8_t i) {
  digitalWrite(PIN_LED_BAY[i], bayOccupied[i] ? LOW : HIGH);
}

void updateLcd() {
  lcd.setCursor(0, 0);
  lcd.print(F("Bos yerler: "));
  lcd.print(freeSpots());
  lcd.print('/');
  lcd.print(BAY_COUNT);
  lcd.print(' ');

  lcd.setCursor(0, 1);
  if (gateOpen) {
    lcd.print(F("Bariyer: ACIQ   "));
  } else if (freeSpots() == 0) {
    lcd.print(F("    DOLUDUR!    "));
  } else {
    lcd.print(F("Bariyer: BAGLI  "));
  }
}

// ---------- Barrier -----------------------------------------
void openGate(int dist) {
  barrier.write(SERVO_OPEN);
  gateOpen     = true;
  gateOpenedAt = millis();
  pendingEntries++;
  pendingSince = gateOpenedAt;

  logTag(F("ENTRY_SENSOR"));
  Serial.print(F("Dist: "));
  Serial.print(dist);
  Serial.print(F("cm -> Servo: 90 deg OPEN"));
  logFree();
  updateLcd();
}

void closeGate() {
  barrier.write(SERVO_CLOSED);
  gateOpen = false;
  logTag(F("GATE"));
  Serial.print(F("Servo: 0 deg CLOSED"));
  logFree();
  updateLcd();
}

void handleEntry(uint32_t now) {
  if (now - lastPing < PING_PERIOD_MS) return;
  lastPing = now;

  int  dist = readDistanceCm();
  bool near = (dist > 0 && dist < DETECT_CM);
  bool gone = (dist < 0 || dist > RELEASE_CM);

  if (gateOpen) {
    if (near) gateOpenedAt = now;          // car still under the arm
    if (gone) carAtGate = false;
    if (now - gateOpenedAt >= GATE_HOLD_MS) closeGate();
    return;
  }

  if (near) {
    if (!carAtGate) {                      // new car arrived
      carAtGate  = true;
      fullLogged = false;
    }
    if (freeSpots() > 0) {
      openGate(dist);
    } else if (!fullLogged) {              // lot is full: keep arm down
      fullLogged = true;
      logTag(F("ENTRY_SENSOR"));
      Serial.print(F("Dist: "));
      Serial.print(dist);
      Serial.print(F("cm -> FULL | Servo: 0 deg LOCKED"));
      logFree();
      updateLcd();
    }
  } else if (gone) {
    carAtGate = false;
  }
}

// ---------- Bay sensors -------------------------------------
void scanBays() {
  for (uint8_t i = 0; i < BAY_COUNT; i++) {
    bool raw = (digitalRead(PIN_IR_BAY[i]) == LOW);  // LOW = car present
    if (raw == bayOccupied[i]) {
      bayDebounce[i] = 0;
      continue;
    }
    if (++bayDebounce[i] < DEBOUNCE_TICKS) continue;

    bayDebounce[i] = 0;
    bayOccupied[i] = raw;
    if (raw) {
      occupiedCount++;
      if (pendingEntries > 0) pendingEntries--;      // reserved car parked
    } else if (occupiedCount > 0) {
      occupiedCount--;
    }
    setBayLed(i);

    Serial.print(F("[IR_P"));
    Serial.print(i + 1);
    Serial.print(F("] "));
    Serial.print(raw ? F("LOW -> OCCUPIED | LED: RED")
                     : F("HIGH -> FREE | LED: GREEN"));
    logFree();
    updateLcd();
  }
}

void handleExit() {
  bool blocked = (digitalRead(PIN_IR_EXIT) == LOW);
  if (blocked && !exitBeamBlocked) {
    logTag(F("EXIT_SENSOR"));
    Serial.print(F("Beam interrupted -> vehicle left the lot"));
    logFree();
  }
  exitBeamBlocked = blocked;
}

void checkReservation(uint32_t now) {
  if (pendingEntries > 0 && now - pendingSince > ENTRY_TIMEOUT_MS) {
    pendingEntries = 0;
    logTag(F("CTRL"));
    Serial.print(F("Entry reservation timed out"));
    logFree();
    updateLcd();
  }
}

// ------------------------------------------------------------
void setup() {
  Serial.begin(9600);

  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_IR_EXIT, INPUT);
  for (uint8_t i = 0; i < BAY_COUNT; i++) {
    pinMode(PIN_IR_BAY[i], INPUT);
    pinMode(PIN_LED_BAY[i], OUTPUT);
  }

  barrier.attach(PIN_SERVO);
  barrier.write(SERVO_CLOSED);

  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print(F("KORAMEX    v1.0 "));
  lcd.setCursor(0, 1);
  lcd.print(F("Smart Parking   "));
  delay(1500);

  for (uint8_t i = 0; i < BAY_COUNT; i++) {          // initial bay state
    bayOccupied[i] = (digitalRead(PIN_IR_BAY[i]) == LOW);
    bayDebounce[i] = 0;
    if (bayOccupied[i]) occupiedCount++;
    setBayLed(i);
  }

  lcd.clear();
  updateLcd();

  logTag(F("SYSTEM"));
  Serial.print(F("Boot OK. Bays: "));
  Serial.print(BAY_COUNT);
  logFree();
}

void loop() {
  uint32_t now = millis();

  if (now - lastScan >= SCAN_PERIOD_MS) {
    lastScan = now;
    scanBays();
    handleExit();
  }
  handleEntry(now);
  checkReservation(now);
}
