/*
 * ============================================================================
 *  Smart Ballot Station - hardware component test and calibration
 *  Run this before ballot_station_hw to check every part on its own and to
 *  measure the values in its "Calibration" block.
 * ============================================================================
 *  Open the Serial Monitor at 9600 baud with line ending "Newline".
 *
 *  At start-up: the LCD shows text, the green and red LEDs blink, the gate
 *  opens and closes once, and the empty scale is tared.
 *
 *  Then:
 *    - Every remote key prints its protocol and command. Copy the command of
 *      0..9, OK and the left arrow into DIGIT_KEYS, KEY_OK, KEY_BACK.
 *    - Every half second one line shows: weight in grams, raw HX711 value,
 *      box sensor level (AO 0..1023 now, its peak = highest AO since the last
 *      line, and DO 0/1) and the button state. A ballot falling through the
 *      beam is too fast for a twice-a-second reading, but it shows in peak.
 *
 *  Serial commands:
 *    t        tare (scale must be empty)
 *    <grams>  e.g. 100 - a known weight of 100 g is on the scale now; prints
 *             the calibration factor to copy into HX711_CALIBRATION
 *    o / c    open / close the gate (check direction and SERVO_MOVE_MS)
 *    s<ms>    set the gate's turn time for o, c and m, e.g. s500. Try values until
 *             the open rod hangs straight down, then copy it into SERVO_MOVE_MS
 *    m        light test for one lighting condition (report table 4): beam clear
 *             with the gate closed, the gate opens (readings while it turns),
 *             beam clear with the gate open, 20 s for dropping 5 slips, then the
 *             gate closes. Prints one RESULT line.
 *
 *  Pins and servo settings are the same as in ballot_station_hw.
 *  LDR module: connect AO to A2; DO to D3 (only for this test, to see both).
 * ============================================================================
 */

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Servo.h>
#include <IRremote.hpp>
#include <HX711.h>

// ===== Pins (same as ballot_station_hw) =====
#define BUTTON_PIN     2
#define LDR_DO_PIN     3   // test only: module DO
#define IR_PIN         4
#define GREEN_LED_PIN  7
#define RED_LED_PIN    8
#define SERVO_PIN      9
#define HX711_DT_PIN   A0
#define HX711_SCK_PIN  A1
#define BOX_LDR_PIN    A2

// ===== Servo settings (copy any change into ballot_station_hw) =====
#define SERVO_CONTINUOUS    true
#define SERVO_STOP          90
#define SERVO_SPEED_OPEN    60
#define SERVO_SPEED_CLOSE   120
#define SERVO_MOVE_MS       600
#define SERVO_CLOSED_ANGLE  0
#define SERVO_OPEN_ANGLE    90

#define PRINT_PERIOD_MS     500
#define BEAM_BLOCKED_LEVEL  570   // same threshold as in ballot_station_hw
#define BUMP_ABOVE_OPEN     15    // the light test also lists every bump this far above the open-gate level

unsigned long servoMoveMs = SERVO_MOVE_MS;   // gate turn time, can be changed with the s command
int ldrPeak = 0;   // highest AO since the last line (on the kit module darker = higher)

LiquidCrystal_I2C lcd(0x27, 16, 2);
Servo gateServo;
HX711 scale;

float calibration = 420.0;          // raw units per gram, replaced by calibration
bool scaleFound = false;
unsigned long lastPrint = 0;

// ============================================================================
//  setup: show, blink and move every output once, then tare the scale
// ============================================================================
void setup() {
  Serial.begin(9600);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(LDR_DO_PIN, INPUT);
  pinMode(GREEN_LED_PIN, OUTPUT);
  pinMode(RED_LED_PIN, OUTPUT);
  pinMode(BOX_LDR_PIN, INPUT);

  Serial.println(F("=== Component test ==="));

  lcd.init();
  lcd.backlight();
  lcd.print(F("Component test"));
  Serial.println(F("LCD: you should see 'Component test' (blank = check address 0x27/0x3F)"));

  Serial.println(F("LEDs: green, then red"));
  digitalWrite(GREEN_LED_PIN, HIGH);
  delay(500);
  digitalWrite(GREEN_LED_PIN, LOW);
  digitalWrite(RED_LED_PIN, HIGH);
  delay(500);
  digitalWrite(RED_LED_PIN, LOW);

  gateServo.attach(SERVO_PIN);
  gateServo.write(SERVO_CONTINUOUS ? SERVO_STOP : SERVO_CLOSED_ANGLE);
  Serial.println(F("Gate: open, then close"));
  moveGate(true);
  delay(1000);
  moveGate(false);

  IrReceiver.begin(IR_PIN);

  scale.begin(HX711_DT_PIN, HX711_SCK_PIN);
  scaleFound = scale.wait_ready_timeout(1000);
  if (scaleFound) {
    scale.set_scale(calibration);
    scale.tare();
    Serial.println(F("HX711 found, empty scale tared"));
  } else {
    Serial.println(F("HX711 NOT found - check DT=A0, SCK=A1, VCC, GND"));
  }

  Serial.println(F("Commands: t = tare, <grams> = calibrate with known weight, o/c = gate"));
}

// ============================================================================
//  loop: print remote keys, run serial commands, print sensor values
// ============================================================================
void loop() {
  if (IrReceiver.decode()) {
    IrReceiver.printIRResultShort(&Serial);   // protocol, address, command
    Serial.print(F("  -> command = 0x"));
    Serial.println(IrReceiver.decodedIRData.command, HEX);
    IrReceiver.resume();
  }

  handleSerialCommand();

  int ao = analogRead(BOX_LDR_PIN);   // read the beam on every pass, so a falling ballot is not missed
  if (ao > ldrPeak) ldrPeak = ao;

  if (millis() - lastPrint >= PRINT_PERIOD_MS) {
    lastPrint = millis();
    printSensors();
  }
}

// Prints one line with all input values and shows the weight on the LCD
void printSensors() {
  float grams = 0;
  long raw = 0;
  if (scaleFound && scale.is_ready()) {
    raw = scale.read();
    grams = (raw - scale.get_offset()) / scale.get_scale();
  }
  Serial.print(F("weight="));
  Serial.print(grams, 1);
  Serial.print(F(" g  raw="));
  Serial.print(raw);
  Serial.print(F("  LDR AO="));
  Serial.print(analogRead(BOX_LDR_PIN));
  Serial.print(F(" peak="));
  Serial.print(ldrPeak);
  ldrPeak = 0;                         // start a new half second
  Serial.print(F(" DO="));
  Serial.print(digitalRead(LDR_DO_PIN));
  Serial.print(F("  button="));
  Serial.println(digitalRead(BUTTON_PIN) == LOW ? F("pressed") : F("up"));

  lcd.setCursor(0, 1);
  lcd.print(F("W: "));
  lcd.print(grams, 1);
  lcd.print(F(" g        "));
}

// Reads one line from the Serial Monitor and runs it
void handleSerialCommand() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  if (line == "t") {
    scale.tare();
    Serial.println(F("Tared: the scale now reads 0 g"));
  } else if (line == "o") {
    moveGate(true);
    Serial.println(F("Gate opened"));
  } else if (line == "c") {
    moveGate(false);
    Serial.println(F("Gate closed"));
  } else if (line == "m") {
    runLightTest();
  } else if (line.startsWith("s")) {
    servoMoveMs = line.substring(1).toInt();
    Serial.print(F("Gate turn time = "));
    Serial.print(servoMoveMs);
    Serial.println(F(" ms (when it looks right, copy it into SERVO_MOVE_MS in both programs)"));
  } else {
    float knownGrams = line.toFloat();
    if (knownGrams <= 0) {
      Serial.println(F("Unknown command"));
      return;
    }
    double units = scale.get_value(20);      // average of 20 readings, without the tare
    calibration = units / knownGrams;
    scale.set_scale(calibration);
    Serial.print(F("Calibration factor = "));
    Serial.print(calibration, 1);
    Serial.println(F("  -> copy into HX711_CALIBRATION"));
  }
}

// Lowest and highest beam reading during the next ms milliseconds
void measureBeam(unsigned long ms, int &lowest, int &highest) {
  lowest = 1023;
  highest = 0;
  unsigned long start = millis();
  while (millis() - start < ms) {
    int ao = analogRead(BOX_LDR_PIN);
    if (ao < lowest) lowest = ao;
    if (ao > highest) highest = ao;
  }
}

// Guided test of the beam in one lighting condition (report table 4).
// The gate opens so the slips can go in, and the readings it causes are measured too.
void runLightTest() {
  int closedLow, closedHigh, moveLow, moveHigh, settleLow, settleHigh, openLow, openHigh;
  Serial.println(F("LIGHT TEST 1/3: gate closed, beam clear (5 s)"));
  measureBeam(5000, closedLow, closedHigh);

  Serial.println(F("LIGHT TEST 2/3: the gate opens, then beam clear with the gate open (6 s)"));
  gateServo.write(SERVO_CONTINUOUS ? SERVO_SPEED_OPEN : SERVO_OPEN_ANGLE);
  measureBeam(servoMoveMs, moveLow, moveHigh);         // while the servo turns
  if (SERVO_CONTINUOUS) gateServo.write(SERVO_STOP);
  measureBeam(500, settleLow, settleHigh);             // the half second the main program ignores
  if (settleLow < moveLow) moveLow = settleLow;
  if (settleHigh > moveHigh) moveHigh = settleHigh;
  measureBeam(5000, openLow, openHigh);

  Serial.println(F("LIGHT TEST 3/3: drop 5 slips through the slot, one at a time, along the whole slot (20 s)"));
  // Every bump above the open-gate level is listed, also the ones too weak for the
  // threshold, so the threshold can be calibrated from the slips that were missed.
  int bumpLevel = openHigh + BUMP_ABOVE_OPEN;
  int rearmLevel = openHigh + BUMP_ABOVE_OPEN / 2;
  int bumps = 0;
  int detected = 0;
  int peak = 0;
  int lowestPeak = 1023;
  bool inBump = false;
  String peaks = "";
  unsigned long start = millis();
  while (millis() - start < 20000) {
    int ao = analogRead(BOX_LDR_PIN);
    if (!inBump && ao > bumpLevel) {                  // the beam is dimming: something is passing
      inBump = true;
      peak = ao;
    } else if (inBump) {
      if (ao > peak) peak = ao;
      if (ao < rearmLevel) {                          // clear again: close this bump
        inBump = false;
        bumps++;
        if (peak > BEAM_BLOCKED_LEVEL) {
          detected++;
          if (peak < lowestPeak) lowestPeak = peak;
        }
        peaks += String(peak) + " ";
      }
    }
  }
  if (inBump) {
    bumps++;
    if (peak > BEAM_BLOCKED_LEVEL) detected++;
    peaks += String(peak) + " (still blocked) ";
  }
  moveGate(false);
  Serial.println(F("Gate closed"));

  Serial.print(F("RESULT clear closed "));
  Serial.print(closedLow); Serial.print(F("-")); Serial.print(closedHigh);
  Serial.print(F(" | clear open "));
  Serial.print(openLow);   Serial.print(F("-")); Serial.print(openHigh);
  Serial.print(F(" | while opening "));
  Serial.print(moveLow);   Serial.print(F("-")); Serial.print(moveHigh);
  Serial.print(F(" | gap (weakest slip - open) "));
  Serial.print(detected > 0 ? lowestPeak - openHigh : 0);
  Serial.print(F(" | bumps "));
  Serial.print(bumps);
  Serial.print(F(" | detected above "));
  Serial.print(BEAM_BLOCKED_LEVEL);
  Serial.print(F(": "));
  Serial.print(detected);
  Serial.print(F(" | all bump peaks "));
  Serial.println(peaks);
}

// Opens or closes the gate (the test may block with delay)
void moveGate(bool open) {
  if (!SERVO_CONTINUOUS) {
    gateServo.write(open ? SERVO_OPEN_ANGLE : SERVO_CLOSED_ANGLE);
    return;
  }
  gateServo.write(open ? SERVO_SPEED_OPEN : SERVO_SPEED_CLOSE);
  delay(servoMoveMs);
  gateServo.write(SERVO_STOP);
}
