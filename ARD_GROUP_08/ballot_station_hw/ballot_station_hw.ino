/*
 * ============================================================================
 *  Smart Ballot Station (prototype) - HARDWARE version
 *  Exercise A: Arduino, sensors and actuators
 *  Automation and Integrated Systems, BGU, fall 2026-27
 * ============================================================================
 *  Control task (same states and logic as the Tinkercad version):
 *    1. A committee member types the voter's 4-digit ID on the IR remote and
 *       presses OK.
 *       The station checks that the ID is assigned here and has not voted yet.
 *    2. The voter places the envelope on the scale (load cell + HX711). Only a
 *       weight that matches a single ballot opens the slot gate (servo).
 *    3. The envelope falls into the box and cuts a light beam (LED -> LDR
 *       module) -> the vote is recorded, the gate closes after 2 seconds, and
 *       the station returns by itself to the idle screen for the next voter.
 *    4. Exceptions that need a person (already voted, invalid ballot, timeout)
 *       wait for the secretary's reset button.
 *
 *  Differences from the Tinkercad version:
 *    - Load cell + HX711 instead of the potentiometer (scale tared at power-up)
 *    - Kit LDR module (LM393) in the box instead of a bare LDR
 *    - Kit remote key codes, and all IR protocols are decoded
 *    - Support for the kit's continuous-rotation ("360") servo
 *
 *  Libraries (Arduino IDE -> Library Manager):
 *    "IRremote" (Armin Joachimsmeyer, 4.x), "LiquidCrystal I2C" (Frank de
 *    Brabander), "HX711 Arduino Library" (Bogdan Necula). Servo is built in.
 *
 *  Pins:
 *    D2      secretary button (INPUT_PULLUP: pressed = LOW)
 *    D4      IR receiver output
 *    D7, D8  green LED, red LED (through 220 ohm)
 *    D9      servo signal (ballot slot gate)
 *    A0, A1  HX711 DT, HX711 SCK
 *    A2      LDR module AO (or DO, see BEAM_USE_DIGITAL)
 *    A4, A5  LCD SDA, SCL (I2C, PCF8574 backpack at address 0x27)
 *    The beam LED facing the LDR module is wired to 5V through 220 ohm.
 *
 *  Before the first run, measure the values in the "Calibration" block with
 *  the hw_component_test sketch.
 * ============================================================================
 */

// ===== Libraries =====
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Servo.h>
#include <IRremote.hpp>
#include <HX711.h>

// ===== Pins =====
#define BUTTON_PIN     2
#define IR_PIN         4
#define GREEN_LED_PIN  7
#define RED_LED_PIN    8
#define SERVO_PIN      9
#define HX711_DT_PIN   A0
#define HX711_SCK_PIN  A1
#define BOX_LDR_PIN    A2

// ===== Calibration: measure on the real hardware with hw_component_test =====
#define HX711_CALIBRATION   420.0   // raw HX711 units per gram (printed by the test sketch)
#define BALLOT_MIN_GRAMS    4.0     // single-ballot range: weigh real envelopes
#define BALLOT_MAX_GRAMS    8.0
#define BEAM_USE_DIGITAL    false   // false: module AO -> A2 (analog), true: module DO -> A2
#define BEAM_DARK_IS_HIGH   true    // on the kit module darker = higher AO reading / DO HIGH
#define BEAM_BLOCKED_LEVEL  615     // analog only: a reading past this = beam cut. Measured 19.11 in the box,
                                    // 4 lighting conditions: clear with the gate open 569-584, detected
                                    // falling slips peak 652-760. 615 sits about 30 above the open level.
#define BEAM_SETTLE_MS      500     // the beam is ignored this long after the gate stops: the servo's
                                    // current dims the beam LEDs (readings jumped to 633-699 meanwhile)
#define SERVO_CONTINUOUS    true    // the kit servo ("360") turns continuously
#define SERVO_STOP          90      // continuous servo: value that stops it
#define SERVO_SPEED_OPEN    60      // continuous servo: direction and speed to open
#define SERVO_SPEED_CLOSE   120     // continuous servo: direction and speed to close
#define SERVO_MOVE_MS       600     // continuous servo: run time for a quarter turn
#define SERVO_CLOSED_ANGLE  0       // positional (180 degree) servo angles
#define SERVO_OPEN_ANGLE    90

// ===== Test only: keep false in the submitted code =====
#define SCALE_BYPASS        false   // true: run without the scale, every envelope counts as a valid
                                    // single ballot (the middle of the range), to test the rest

// ===== Settings =====
#define ID_DIGITS               4
#define ID_ENTRY_TIMEOUT_MS     30000  // time allowed for typing the ID
#define ENVELOPE_TIMEOUT_MS     30000  // time allowed for placing / inserting the envelope
#define CLOSE_DELAY_MS          2000   // gate stays open 2 s after the envelope is in
#define MESSAGE_TIME_MS         3000   // "Thank you" / "Not assigned" stay 3 s, then idle
#define EMPTY_SCALE_GRAMS       1.0    // below this the scale is considered empty
#define STABLE_TOLERANCE_GRAMS  1.0    // weight must stay within this band...
#define STABLE_TIME_MS          1000   // ...for this long before it is evaluated
#define WEIGHT_SMOOTHING        0.3    // low-pass filter: share of each new reading
#define DEBOUNCE_MS             50

// ===== IR remote keys (IRremote "command" values) =====
// Codes of the kit's 17-key NEC remote (digits, *, #, four arrows, OK),
// read from this remote with hw_component_test on 18.11.2026.
#define NO_KEY    -1
#define KEY_OK    0x1C   // OK key: confirm the ID
#define KEY_BACK  0x08   // left arrow key: delete the last digit
const int DIGIT_KEYS[10] = {0x19, 0x45, 0x46, 0x47, 0x44, 0x40, 0x43, 0x07, 0x15, 0x09};  // keys 0..9

// ===== Voter list of this station =====
const int ASSIGNED_VOTERS[] = {1234, 2345, 3456};
const int NUM_VOTERS = sizeof(ASSIGNED_VOTERS) / sizeof(ASSIGNED_VOTERS[0]);
bool hasVoted[NUM_VOTERS] = {false};

// ===== System states =====
enum State {
  IDLE,            // welcome screen, waiting for the first ID digit
  ENTER_ID,        // voter types the ID on the remote
  NOT_ASSIGNED,    // ID is not on this station's list (likely a typo) -> idle after 3 s
  ALREADY_VOTED,   // ID already voted (possible double vote) -> secretary
  WAIT_ENVELOPE,   // voter approved, waiting for the envelope on the scale
  INVALID_BALLOT,  // envelope weight is not a single ballot -> secretary
  SLOT_OPEN,       // valid ballot, gate open, waiting for the envelope to enter the box
  CLOSING,         // envelope is in, gate closes after CLOSE_DELAY_MS
  THANK_YOU,       // vote recorded                         -> idle after 3 s
  TIMEOUT          // envelope not placed / inserted in time -> secretary
};

// ===== Global variables =====
LiquidCrystal_I2C lcd(0x27, 16, 2);   // address 0x27, 16 columns, 2 rows
Servo gateServo;
HX711 scale;

State state = IDLE;
unsigned long stateStartTime = 0;     // millis() when the current state began

char idDigits[ID_DIGITS + 1] = "";    // digits typed so far
int enteredDigits = 0;
int currentVoter = -1;                // index in ASSIGNED_VOTERS of the approved voter

int validVotes = 0;
int invalidVotes = 0;

float smoothedWeight = 0;             // filtered scale reading in grams
float candidateWeight = 0;            // weight stability check
unsigned long candidateSince = 0;

bool beamWasBlocked = false;          // box sensor: only a clear -> blocked change counts

bool gateIsOpen = false;              // gate position (continuous servo: where it is heading)
bool gateMoving = false;              // continuous servo: currently turning
unsigned long gateMoveStart = 0;
unsigned long gateMoveTime = 0;       // how long the current move lasts

int lastButtonReading = HIGH;         // button debounce
int buttonState = HIGH;
unsigned long lastButtonChange = 0;

// ============================================================================
//  setup: configure pins and devices, tare the scale, show the idle screen
// ============================================================================
void setup() {
  Serial.begin(9600);

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(GREEN_LED_PIN, OUTPUT);
  pinMode(RED_LED_PIN, OUTPUT);
  pinMode(BOX_LDR_PIN, INPUT);

  lcd.init();
  lcd.backlight();
  showMessage("Starting...", "Keep scale empty");

  gateServo.attach(SERVO_PIN);
  gateServo.write(SERVO_CONTINUOUS ? SERVO_STOP : SERVO_CLOSED_ANGLE);  // gate starts closed
  IrReceiver.begin(IR_PIN);

  Serial.println(F("=== Smart Ballot Station (hardware) ==="));
  scale.begin(HX711_DT_PIN, HX711_SCK_PIN);
  if (scale.wait_ready_timeout(1000)) {
    scale.set_scale(HX711_CALIBRATION);
    scale.tare();                      // the empty scale becomes 0 g
    Serial.println(F("Scale tared"));
  } else {
    Serial.println(F("HX711 not found - check DT/SCK/VCC/GND"));
  }

  Serial.print(F("Assigned voters: "));
  for (int i = 0; i < NUM_VOTERS; i++) {
    Serial.print(ASSIGNED_VOTERS[i]);
    Serial.print(i < NUM_VOTERS - 1 ? F(", ") : F("\n"));
  }
  if (SCALE_BYPASS) Serial.println(F("TEST MODE: scale bypassed, every envelope counts as valid"));
  Serial.print(F("Valid single ballot: "));
  Serial.print(BALLOT_MIN_GRAMS, 1);
  Serial.print(F(" - "));
  Serial.print(BALLOT_MAX_GRAMS, 1);
  Serial.println(F(" g"));

  state = IDLE;
  stateStartTime = millis();
  applyStateOutputs();
  printTimestamp();
  Serial.println(F("State: IDLE"));
}

// ============================================================================
//  loop: read the inputs that matter in every state, then run the current state
// ============================================================================
void loop() {
  updateGate();                           // stops a continuous servo at the end of a move
  int key = readRemoteKey();              // read always, so old key presses never pile up
  bool resetPressed = secretaryButtonPressed();

  if (resetPressed && state != IDLE) {
    printTimestamp();
    Serial.println(F("Secretary pressed RESET"));
    changeState(IDLE);
    return;
  }

  if (key != NO_KEY && state != IDLE && state != ENTER_ID) {
    printTimestamp();
    Serial.println(F("Remote key ignored in this state"));
  }

  switch (state) {
    case IDLE:           handleIdle(key);       break;
    case ENTER_ID:       handleEnterId(key);    break;
    case WAIT_ENVELOPE:  handleWaitEnvelope();  break;
    case SLOT_OPEN:      handleSlotOpen();      break;
    case CLOSING:        handleClosing();       break;
    case NOT_ASSIGNED:
    case THANK_YOU:      handleAutoReturn();    break;
    default:
      // ALREADY_VOTED, INVALID_BALLOT, TIMEOUT: wait for the secretary's button
      break;
  }
}

// ============================================================================
//  State handlers
// ============================================================================

// IDLE: the first digit typed on the remote starts the ID entry
void handleIdle(int key) {
  if (keyToDigit(key) < 0) return;   // only a digit key starts a new voter
  changeState(ENTER_ID);
  handleEnterId(key);                // the same key is the first digit of the ID
}

// ENTER_ID: collect digits from the remote, check the voter on OK
void handleEnterId(int key) {
  if (millis() - stateStartTime > ID_ENTRY_TIMEOUT_MS) {
    printTimestamp();
    Serial.println(F("No ID confirmed within 30 s - back to idle"));
    changeState(IDLE);
    return;
  }
  if (key == NO_KEY) return;

  int digit = keyToDigit(key);
  if (digit >= 0) {
    if (enteredDigits < ID_DIGITS) {
      idDigits[enteredDigits] = '0' + digit;
      enteredDigits++;
      idDigits[enteredDigits] = '\0';
      showIdEntry("");
      printTimestamp();
      Serial.print(F("ID digits: "));
      Serial.println(idDigits);
    }
  } else if (key == KEY_BACK) {
    if (enteredDigits > 0) {
      enteredDigits--;
      idDigits[enteredDigits] = '\0';
      showIdEntry("");
      printTimestamp();
      Serial.print(F("Digit deleted, ID digits: "));
      Serial.println(idDigits);
    }
  } else if (key == KEY_OK) {
    if (enteredDigits < ID_DIGITS) {
      showIdEntry(" need 4");
      printTimestamp();
      Serial.println(F("OK pressed before 4 digits were typed"));
    } else {
      checkVoter(atoi(idDigits));
    }
  } else {
    printTimestamp();
    Serial.print(F("Unknown remote key, command=0x"));
    Serial.println(key, HEX);
  }
}

// WAIT_ENVELOPE: wait for a stable weight on the scale, then judge it
void handleWaitEnvelope() {
  if (millis() - stateStartTime > ENVELOPE_TIMEOUT_MS) {
    printTimestamp();
    Serial.println(F("No envelope placed within 30 s"));
    changeState(TIMEOUT);
    return;
  }

  float weight = readWeightGrams();
  if (weight > EMPTY_SCALE_GRAMS && isWeightStable(weight)) {
    printTimestamp();
    Serial.print(F("Envelope weight: "));
    Serial.print(weight, 1);
    Serial.print(F(" g -> "));

    if (weight >= BALLOT_MIN_GRAMS && weight <= BALLOT_MAX_GRAMS) {
      Serial.println(F("valid single ballot"));
      changeState(SLOT_OPEN);
    } else {
      Serial.println(weight < BALLOT_MIN_GRAMS ? F("too light (empty envelope?)")
                                               : F("too heavy (more than one ballot?)"));
      hasVoted[currentVoter] = true;   // the voter used the vote; it counts as invalid
      invalidVotes++;
      printTotals();
      changeState(INVALID_BALLOT);
    }
  }
}

// SLOT_OPEN: wait for the envelope to cut the light beam inside the box
void handleSlotOpen() {
  if (millis() - stateStartTime > ENVELOPE_TIMEOUT_MS) {
    printTimestamp();
    Serial.println(F("Envelope did not enter the box within 30 s - vote NOT recorded"));
    changeState(TIMEOUT);
    return;
  }

  bool blocked = isBeamBlocked();
  if (millis() - stateStartTime < SERVO_MOVE_MS + BEAM_SETTLE_MS) {   // the gate is opening or has just stopped:
    beamWasBlocked = blocked;         // its motor dims the beam LEDs, so the beam is watched only after that
    return;
  }
  if (blocked && !beamWasBlocked) {   // light -> dark: an envelope is falling in
    hasVoted[currentVoter] = true;
    validVotes++;
    printTimestamp();
    Serial.print(F("Envelope cut the beam in the box - vote recorded for ID "));
    Serial.println(ASSIGNED_VOTERS[currentVoter]);
    printTotals();
    changeState(CLOSING);
    return;
  }
  beamWasBlocked = blocked;
}

// CLOSING: keep the gate open CLOSE_DELAY_MS, then close it
void handleClosing() {
  if (millis() - stateStartTime >= CLOSE_DELAY_MS) {
    changeState(THANK_YOU);
  }
}

// THANK_YOU, NOT_ASSIGNED: show the message for MESSAGE_TIME_MS, then back to idle
void handleAutoReturn() {
  if (millis() - stateStartTime >= MESSAGE_TIME_MS) {
    changeState(IDLE);
  }
}

// ============================================================================
//  State changes and outputs
// ============================================================================

// Moves to a new state, prints the transition and sets the outputs of that state
// (int parameter, as in the Tinkercad version, so both versions stay identical)
void changeState(int newState) {
  printTimestamp();
  Serial.print(F("State: "));
  Serial.print(stateName(state));
  Serial.print(F(" -> "));
  Serial.println(stateName(newState));

  state = (State)newState;
  stateStartTime = millis();
  applyStateOutputs();
}

// Sets LCD, LEDs and gate for the current state (one place for all outputs)
void applyStateOutputs() {
  switch (state) {
    case IDLE:
      enteredDigits = 0;
      idDigits[0] = '\0';
      currentVoter = -1;
      setOutputs(false, false, false);
      showMessage("Welcome to the", "polling station");
      break;
    case ENTER_ID:
      setOutputs(false, false, false);
      showIdEntry("");
      break;
    case NOT_ASSIGNED:
      setOutputs(false, true, false);
      showMessage("Not assigned to", "this station");
      break;
    case ALREADY_VOTED:
      setOutputs(false, true, false);
      showMessage("Already voted", "Access denied");
      break;
    case WAIT_ENVELOPE:
      candidateWeight = readWeightGrams();   // restart the stability check
      candidateSince = millis();
      setOutputs(false, false, false);
      showMessage("You may vote", "Place envelope");
      break;
    case INVALID_BALLOT:
      setOutputs(false, true, false);
      showMessage("Invalid ballot", "Call secretary");
      break;
    case SLOT_OPEN:
      beamWasBlocked = isBeamBlocked();
      printTimestamp();
      Serial.print(F("Box sensor level: "));
      Serial.print(beamLevel());
      Serial.println(beamWasBlocked ? F(" - WARNING: beam already blocked, check the box sensor")
                                    : F(" (beam clear)"));
      setOutputs(true, false, true);
      showMessage("Valid ballot", "Please insert");
      break;
    case CLOSING:
      setOutputs(true, false, true);
      showMessage("Envelope in box", "Vote recorded");
      break;
    case THANK_YOU:
      setOutputs(false, false, false);
      showMessage("Thank you", "for voting!");
      break;
    case TIMEOUT:
      setOutputs(false, true, false);
      showMessage("Timeout", "Call secretary");
      break;
  }
}

// Sets both LEDs and the gate
void setOutputs(bool greenOn, bool redOn, bool gateOpen) {
  digitalWrite(GREEN_LED_PIN, greenOn ? HIGH : LOW);
  digitalWrite(RED_LED_PIN, redOn ? HIGH : LOW);
  setGate(gateOpen);
}

// Opens or closes the gate.
// Positional servo: go to the angle. Continuous servo: turn for SERVO_MOVE_MS
// (updateGate stops it); a move interrupted halfway is reversed for the same time.
void setGate(bool open) {
  if (!SERVO_CONTINUOUS) {
    gateServo.write(open ? SERVO_OPEN_ANGLE : SERVO_CLOSED_ANGLE);
    gateIsOpen = open;
    return;
  }
  if (open == gateIsOpen) return;     // already there or already heading there

  unsigned long runTime = SERVO_MOVE_MS;
  if (gateMoving) runTime = millis() - gateMoveStart;   // undo only the part already turned

  gateServo.write(open ? SERVO_SPEED_OPEN : SERVO_SPEED_CLOSE);
  gateIsOpen = open;
  gateMoving = true;
  gateMoveStart = millis();
  gateMoveTime = runTime;
}

// Continuous servo: stops the turn when its time is up (called every loop)
void updateGate() {
  if (gateMoving && millis() - gateMoveStart >= gateMoveTime) {
    gateServo.write(SERVO_STOP);
    gateMoving = false;
  }
}

// Checks the typed ID against the voter list and moves to the matching state
void checkVoter(int id) {
  int index = findVoter(id);
  printTimestamp();
  Serial.print(F("ID "));
  Serial.print(id);

  if (index < 0) {
    Serial.println(F(" is not assigned to this station"));
    changeState(NOT_ASSIGNED);
  } else if (hasVoted[index]) {
    Serial.println(F(" has already voted"));
    changeState(ALREADY_VOTED);
  } else {
    Serial.println(F(" approved"));
    currentVoter = index;
    changeState(WAIT_ENVELOPE);
  }
}

// Returns the index of the ID in ASSIGNED_VOTERS, or -1 if it is not there
int findVoter(int id) {
  for (int i = 0; i < NUM_VOTERS; i++) {
    if (ASSIGNED_VOTERS[i] == id) return i;
  }
  return -1;
}

// ============================================================================
//  Inputs
// ============================================================================

// Envelope weight in grams. The HX711 gives a new reading about 10 times a
// second; each new reading is blended into the previous value (low-pass filter)
// so that noise does not trip the stability check.
float readWeightGrams() {
  if (SCALE_BYPASS) return (BALLOT_MIN_GRAMS + BALLOT_MAX_GRAMS) / 2;   // test only, see SCALE_BYPASS
  if (scale.is_ready()) {
    float reading = scale.get_units(1);
    smoothedWeight = WEIGHT_SMOOTHING * reading + (1 - WEIGHT_SMOOTHING) * smoothedWeight;
  }
  return smoothedWeight;
}

// True once the weight has stayed within STABLE_TOLERANCE_GRAMS for STABLE_TIME_MS
bool isWeightStable(float weight) {
  if (fabs(weight - candidateWeight) > STABLE_TOLERANCE_GRAMS) {
    candidateWeight = weight;
    candidateSince = millis();
    return false;
  }
  return millis() - candidateSince >= STABLE_TIME_MS;
}

// Raw box sensor value: 0..1023 from AO, or 0/1 from DO
int beamLevel() {
  if (BEAM_USE_DIGITAL) return digitalRead(BOX_LDR_PIN);
  return analogRead(BOX_LDR_PIN);
}

// True while something blocks the light between the beam LED and the LDR module
bool isBeamBlocked() {
  bool highReading;
  if (BEAM_USE_DIGITAL) {
    highReading = (beamLevel() == HIGH);
  } else {
    highReading = (beamLevel() > BEAM_BLOCKED_LEVEL);
  }
  return BEAM_DARK_IS_HIGH ? highReading : !highReading;
}

// Returns the command of a newly pressed remote key, or NO_KEY
int readRemoteKey() {
  if (!IrReceiver.decode()) return NO_KEY;

  int command = IrReceiver.decodedIRData.command;
  bool isRepeat = IrReceiver.decodedIRData.flags & IRDATA_FLAGS_IS_REPEAT;
  IrReceiver.resume();

  if (isRepeat) return NO_KEY;   // holding a key sends repeats; count it once
  return command;
}

// Converts a remote key to a digit 0..9, or -1 if it is not a digit key
int keyToDigit(int key) {
  for (int digit = 0; digit < 10; digit++) {
    if (DIGIT_KEYS[digit] == key) return digit;
  }
  return -1;
}

// True once per press of the secretary button (debounced, falling edge)
bool secretaryButtonPressed() {
  int reading = digitalRead(BUTTON_PIN);
  if (reading != lastButtonReading) {
    lastButtonChange = millis();
    lastButtonReading = reading;
  }
  if (millis() - lastButtonChange > DEBOUNCE_MS && reading != buttonState) {
    buttonState = reading;
    if (buttonState == LOW) return true;
  }
  return false;
}

// ============================================================================
//  Display and printing helpers
// ============================================================================

// Writes two lines (up to 16 characters each) on the LCD
void showMessage(const char* line1, const char* line2) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(line1);
  lcd.setCursor(0, 1);
  lcd.print(line2);
}

// Shows the ID typed so far, e.g. "ID: 12__", plus an optional note
void showIdEntry(const char* note) {
  char line[17];
  strcpy(line, "ID: ");
  for (int i = 0; i < ID_DIGITS; i++) {
    line[4 + i] = (i < enteredDigits) ? idDigits[i] : '_';
  }
  line[4 + ID_DIGITS] = '\0';
  strncat(line, note, sizeof(line) - strlen(line) - 1);
  showMessage("Enter your ID:", line);
}

// Prints the time since start, e.g. "[12.3s] "
void printTimestamp() {
  Serial.print(F("["));
  Serial.print(millis() / 1000.0, 1);
  Serial.print(F("s] "));
}

// Prints the vote counters
void printTotals() {
  int voted = 0;
  for (int i = 0; i < NUM_VOTERS; i++) {
    if (hasVoted[i]) voted++;
  }
  printTimestamp();
  Serial.print(F("Totals: valid="));
  Serial.print(validVotes);
  Serial.print(F(", invalid="));
  Serial.print(invalidVotes);
  Serial.print(F(", voters done "));
  Serial.print(voted);
  Serial.print(F("/"));
  Serial.println(NUM_VOTERS);
}

// Name of a state for the Serial Monitor
const __FlashStringHelper* stateName(int s) {
  switch (s) {
    case IDLE:           return F("IDLE");
    case ENTER_ID:       return F("ENTER_ID");
    case NOT_ASSIGNED:   return F("NOT_ASSIGNED");
    case ALREADY_VOTED:  return F("ALREADY_VOTED");
    case WAIT_ENVELOPE:  return F("WAIT_ENVELOPE");
    case INVALID_BALLOT: return F("INVALID_BALLOT");
    case SLOT_OPEN:      return F("SLOT_OPEN");
    case CLOSING:        return F("CLOSING");
    case THANK_YOU:      return F("THANK_YOU");
    case TIMEOUT:        return F("TIMEOUT");
  }
  return F("?");
}
