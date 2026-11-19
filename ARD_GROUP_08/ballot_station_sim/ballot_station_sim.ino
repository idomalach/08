/*
 * ============================================================================
 *  Smart Ballot Station (prototype) - Tinkercad simulation version
 *  Exercise A: Arduino, sensors and actuators
 *  Automation and Integrated Systems, BGU, fall 2026-27
 * ============================================================================
 *  Control task:
 *    1. The voter types a 4-digit ID on the IR remote and presses OK.
 *       The station checks that the ID is assigned here and has not voted yet.
 *    2. The voter places the envelope on the scale. Only a weight that matches
 *       a single ballot opens the slot gate (servo).
 *    3. The envelope falls into the box and cuts a light beam (LED -> LDR) ->
 *       the vote is recorded, the gate closes after 2 seconds, and the station
 *       returns by itself to the idle screen for the next voter.
 *    4. Exceptions that need a person (already voted, invalid ballot, timeout)
 *       wait for the secretary's reset button.
 *
 *  Simulation substitute: Tinkercad has no load cell, so a potentiometer on A0
 *  stands in for the load cell + HX711.
 *
 *  Pins:
 *    D2      secretary button (INPUT_PULLUP: pressed = LOW)
 *    D4      IR receiver output
 *    D7, D8  green LED, red LED
 *    D9      servo signal (ballot slot gate)
 *    A0      potentiometer = envelope weight
 *    A2      LDR inside the box (voltage divider with 10k to GND)
 *    A4, A5  LCD SDA, SCL (I2C, PCF8574 backpack at address 0x27)
 *    The beam LED facing the LDR is wired to 5V through a resistor (always on).
 * ============================================================================
 */

// ===== Libraries =====
// LCD: I2C backpack PCF8574 at address 0x27, the same type as the kit LCD.
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Servo.h>
// Decode only the NEC protocol that the remote uses. Without this the IR library
// adds every protocol, and Tinkercad rejects the program as too big
// (its message for that is "invalid header file").
#define DECODE_NEC
#include <IRremote.h>

// ===== Pins =====
#define BUTTON_PIN     2
#define IR_PIN         4
#define GREEN_LED_PIN  7
#define RED_LED_PIN    8
#define SERVO_PIN      9
#define WEIGHT_PIN     A0
#define BOX_LDR_PIN    A2

// ===== Settings =====
#define ID_DIGITS               4
#define ID_ENTRY_TIMEOUT_MS     30000  // time allowed for typing the ID
#define ENVELOPE_TIMEOUT_MS     30000  // time allowed for placing / inserting the envelope
#define CLOSE_DELAY_MS          2000   // gate stays open 2 s after the envelope is in
#define MESSAGE_TIME_MS         3000   // "Thank you" / "Not assigned" stay 3 s, then idle
#define SCALE_MAX_GRAMS         20.0   // potentiometer fully turned = 20 g
#define EMPTY_SCALE_GRAMS       1.0    // below this the scale is considered empty
#define BALLOT_MIN_GRAMS        4.0    // single-ballot range (to be calibrated on the real scale)
#define BALLOT_MAX_GRAMS        8.0
#define STABLE_TOLERANCE_GRAMS  0.5    // weight must stay within this band...
#define STABLE_TIME_MS          1000   // ...for this long before it is evaluated
#define BEAM_BLOCKED_LEVEL      300    // LDR reading below this = beam cut by an envelope (calibrate)
#define SERVO_CLOSED_ANGLE      0
#define SERVO_OPEN_ANGLE        90
#define DEBOUNCE_MS             50

// ===== IR remote keys (Tinkercad remote, IRremote "command" values) =====
#define NO_KEY    -1
#define KEY_OK     5   // play/pause key: confirm the ID
#define KEY_BACK   4   // |<< key: delete the last digit
const int DIGIT_KEYS[10] = {12, 16, 17, 18, 20, 21, 22, 24, 25, 26};  // keys 0..9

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

State state = IDLE;
unsigned long stateStartTime = 0;     // millis() when the current state began

char idDigits[ID_DIGITS + 1] = "";    // digits typed so far
int enteredDigits = 0;
int currentVoter = -1;                // index in ASSIGNED_VOTERS of the approved voter

int validVotes = 0;
int invalidVotes = 0;

float candidateWeight = 0;            // weight stability check
unsigned long candidateSince = 0;

bool beamWasBlocked = false;          // box sensor: only a clear -> blocked change counts

int lastButtonReading = HIGH;         // button debounce
int buttonState = HIGH;
unsigned long lastButtonChange = 0;

// ============================================================================
//  setup: configure pins and devices, show the idle screen
// ============================================================================
void setup() {
  Serial.begin(9600);

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(GREEN_LED_PIN, OUTPUT);
  pinMode(RED_LED_PIN, OUTPUT);
  pinMode(WEIGHT_PIN, INPUT);
  pinMode(BOX_LDR_PIN, INPUT);

  gateServo.attach(SERVO_PIN);
  IrReceiver.begin(IR_PIN);
  lcd.init();
  lcd.backlight();

  Serial.println(F("=== Smart Ballot Station (simulation) ==="));
  Serial.print(F("Assigned voters: "));
  for (int i = 0; i < NUM_VOTERS; i++) {
    Serial.print(ASSIGNED_VOTERS[i]);
    Serial.print(i < NUM_VOTERS - 1 ? F(", ") : F("\n"));
  }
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
    Serial.print(F("Unknown remote key, command="));
    Serial.println(key);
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
// (the parameter is int and not State: Tinkercad declares all functions above
//  the enum, so a State parameter would not compile there)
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

// Sets LCD, LEDs and servo for the current state (one place for all outputs)
void applyStateOutputs() {
  switch (state) {
    case IDLE:
      enteredDigits = 0;
      idDigits[0] = '\0';
      currentVoter = -1;
      setOutputs(false, false, SERVO_CLOSED_ANGLE);
      showMessage("Welcome to the", "polling station");
      break;
    case ENTER_ID:
      setOutputs(false, false, SERVO_CLOSED_ANGLE);
      showIdEntry("");
      break;
    case NOT_ASSIGNED:
      setOutputs(false, true, SERVO_CLOSED_ANGLE);
      showMessage("Not assigned to", "this station");
      break;
    case ALREADY_VOTED:
      setOutputs(false, true, SERVO_CLOSED_ANGLE);
      showMessage("Already voted", "Access denied");
      break;
    case WAIT_ENVELOPE:
      candidateWeight = readWeightGrams();   // restart the stability check
      candidateSince = millis();
      setOutputs(false, false, SERVO_CLOSED_ANGLE);
      showMessage("You may vote", "Place envelope");
      break;
    case INVALID_BALLOT:
      setOutputs(false, true, SERVO_CLOSED_ANGLE);
      showMessage("Invalid ballot", "Call secretary");
      break;
    case SLOT_OPEN:
      beamWasBlocked = isBeamBlocked();
      printTimestamp();
      Serial.print(F("Box sensor light level: "));
      Serial.print(analogRead(BOX_LDR_PIN));
      Serial.println(beamWasBlocked ? F(" - WARNING: beam already blocked, check the box sensor")
                                    : F(" (beam clear)"));
      setOutputs(true, false, SERVO_OPEN_ANGLE);
      showMessage("Valid ballot", "Please insert");
      break;
    case CLOSING:
      setOutputs(true, false, SERVO_OPEN_ANGLE);
      showMessage("Envelope in box", "Vote recorded");
      break;
    case THANK_YOU:
      setOutputs(false, false, SERVO_CLOSED_ANGLE);
      showMessage("Thank you", "for voting!");
      break;
    case TIMEOUT:
      setOutputs(false, true, SERVO_CLOSED_ANGLE);
      showMessage("Timeout", "Call secretary");
      break;
  }
}

// Sets both LEDs and the gate angle
void setOutputs(bool greenOn, bool redOn, int gateAngle) {
  digitalWrite(GREEN_LED_PIN, greenOn ? HIGH : LOW);
  digitalWrite(RED_LED_PIN, redOn ? HIGH : LOW);
  gateServo.write(gateAngle);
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

// Envelope weight in grams. Simulation: potentiometer 0..1023 -> 0..SCALE_MAX_GRAMS
float readWeightGrams() {
  return analogRead(WEIGHT_PIN) * SCALE_MAX_GRAMS / 1023.0;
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

// True while something blocks the light between the beam LED and the LDR
bool isBeamBlocked() {
  return analogRead(BOX_LDR_PIN) < BEAM_BLOCKED_LEVEL;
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

// Name of a state for the Serial Monitor (int parameter for the same Tinkercad reason)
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
