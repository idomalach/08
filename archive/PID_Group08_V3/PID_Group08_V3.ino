/*
 * Inverted Pendulum PID Control - Group 8 (Lab 12)
 * Automation and Integrated Systems 364-1-3321, BGU
 *
 * Serial Monitor: 115200 baud, line ending "Newline".
 * Commands (case-insensitive):
 *   ZERO              - pendulum upright, reset encoder to 0
 *   ANGLE             - print current angle
 *   Kp,Ki,Kd,target   - set gains and target angle (-15..15 deg)
 *   START / STOP      - start / stop closed-loop control
 *   LIMIT n           - PWM limit for control (40..200), default 80
 *   TIME s            - run length in seconds (1..20), default 10
 *   PWM n             - open-loop motor test at PWM n (-200..200) for 0.5 s,
 *                       prints start and end angle (dead-zone measurement)
 *
 * Output during a run: one header line starting with '#',
 * then CSV: time_ms,target_deg,angle_deg,error,power_percent,pwm
 */

// ==============================
// Libraries
// ==============================

#include <Encoder.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

// ==============================
// Hardware definitions
// ==============================

#define ENCODER_A 2
#define ENCODER_B 3

#define MOTOR_CW 10
#define MOTOR_CCW 11
#define enA 9

Encoder myEnc(ENCODER_B, ENCODER_A);

const float COUNTS_PER_REV = 440.0;

// Verify on the kit before the first powered run (see operator instructions):
// with a small Kp the motor must push the pendulum BACK toward the target.
// If it pushes away, change to -1.
const int MOTOR_SIGN = 1;

// ==============================
// Safety limits and run settings
// ==============================

const float MAX_ANGLE = 50.0;         // safety cutoff [deg]
const float MAX_START_ANGLE = 45.0;   // allowed initial deviation [deg]
const int   PWM_LIMIT_MIN = 40;
const int   PWM_LIMIT_MAX = 200;      // hard cap for LIMIT and PWM commands

// Default 80 as in V2: the L293D driver is rated 0.6 A continuous per
// channel and the motor is specified at about 1 A. Raise with LIMIT n
// only after confirming the driver type and checking driver temperature.
int   pwm_limit = 80;                               // changed by LIMIT n
float power_limit = pwm_limit * 100.0 / 255.0;      // same limit in percent

unsigned long max_run_ms = 10000;                   // changed by TIME s

const unsigned long PWM_TEST_MS = 500;              // open-loop test length

// ==============================
// PID parameters and state
// ==============================

float Kp = 0.0;
float Ki = 0.0;
float Kd = 0.0;

float target_angle = 0.0;
float angle_deg = 0.0;

float error = 0.0;
float previous_error = 0.0;
float integral = 0.0;
float derivative = 0.0;

// Derivative low-pass filter: 1 = no filtering, smaller = smoother.
// Needed because one encoder count (0.818 deg) every 10 ms
// would otherwise look like a jump of 81.8 deg/s.
const float D_ALPHA = 0.2;

float control_output = 0.0;

int actual_pwm = 0;
int motor_direction = 0;

// ==============================
// Timing and modes
// ==============================

const unsigned long SAMPLE_MS = 10;
const unsigned long PRINT_MS = 20;

unsigned long previous_time = 0;
unsigned long previous_print = 0;
unsigned long start_time = 0;

bool system_active = false;
bool encoder_zeroed = false;

bool pwm_test_active = false;
unsigned long pwm_test_start = 0;
float pwm_test_start_angle = 0.0;
int pwm_test_value = 0;

char input_buffer[80];
byte input_index = 0;
bool input_overflow = false;

// ==============================
// Function prototypes
// ==============================

float tick_to_deg(long tick);
float read_angle();
void forward();
void reverse();
void stop_motor();
void apply_pwm(int signed_pwm);
void set_motor(float power_percent);
float calculate_PID(float dt);
void stop_control();
void start_control();
void start_pwm_test(int value);
void update_pwm_test();
void set_pwm_limit(int value);
void print_run_header();
void print_csv_line(unsigned long now);
void process_command(char* command);
bool parse_parameters(char* command);
void get_user_input();

// ==============================
// Setup
// ==============================

// Runs once at power-up: motor pins, motor off, serial port, command list.
void setup() {

    Serial.begin(115200);

    pinMode(enA, OUTPUT);
    pinMode(MOTOR_CW, OUTPUT);
    pinMode(MOTOR_CCW, OUTPUT);

    stop_motor();

    Serial.println("Inverted Pendulum PID - Group 8");
    Serial.println("Position pendulum upright");
    Serial.println("Commands:");
    Serial.println("ZERO - Reset encoder");
    Serial.println("ANGLE - Read current angle");
    Serial.println("Kp,Ki,Kd,target - Set parameters");
    Serial.println("START - Activate control");
    Serial.println("STOP - Stop motor");
    Serial.println("LIMIT n - PWM limit (40-200)");
    Serial.println("TIME s - Run length in seconds (1-20)");
    Serial.println("PWM n - Open-loop motor test (-200..200)");
}

// ==============================
// Main loop
// ==============================

// Reads user commands every pass. While a run is active, every SAMPLE_MS:
// reads the angle, checks safety limits, computes PID, drives the motor
// and prints a CSV line every PRINT_MS. No delay() is used.
void loop() {

    get_user_input();

    if (pwm_test_active) {
        update_pwm_test();
        return;
    }

    if (!system_active) {
        return;
    }

    unsigned long now = millis();

    if (now - start_time >= max_run_ms) {
        stop_control();
        Serial.println("TRIAL COMPLETED");
        return;
    }

    if (now - previous_time >= SAMPLE_MS) {

        float dt = (now - previous_time) / 1000.0;
        previous_time = now;

        angle_deg = read_angle();

        // Safety cutoff: angle out of range or control loop stalled
        if (fabs(angle_deg) > MAX_ANGLE || dt > 0.1) {
            stop_control();
            Serial.println("SAFETY STOP");
            return;
        }

        control_output = calculate_PID(dt);

        if (!isfinite(control_output)) {
            stop_control();
            Serial.println("ERROR: Invalid control output");
            return;
        }

        set_motor(control_output);

        if (now - previous_print >= PRINT_MS) {
            previous_print = now;
            print_csv_line(now);
        }
    }
}

// ==============================
// Encoder functions
// ==============================

// Converts encoder counts to degrees (440 counts = 360 deg).
float tick_to_deg(long tick) {
    return tick * 360.0 / COUNTS_PER_REV;
}

// Returns the pendulum angle in degrees relative to the ZERO position.
float read_angle() {
    return tick_to_deg(myEnc.read());
}

// ==============================
// Motor functions
// ==============================

// Sets the H-bridge direction pins for positive rotation.
void forward() {
    digitalWrite(MOTOR_CW, HIGH);
    digitalWrite(MOTOR_CCW, LOW);
}

// Sets the H-bridge direction pins for negative rotation.
void reverse() {
    digitalWrite(MOTOR_CW, LOW);
    digitalWrite(MOTOR_CCW, HIGH);
}

// Turns the motor off and clears the stored direction and PWM.
void stop_motor() {
    analogWrite(enA, 0);
    digitalWrite(MOTOR_CW, LOW);
    digitalWrite(MOTOR_CCW, LOW);

    actual_pwm = 0;
    motor_direction = 0;
}

// Drives the motor with a signed PWM value (sign = direction).
// PWM is set to 0 before a direction change to protect the driver.
void apply_pwm(int signed_pwm) {

    int pwm = abs(signed_pwm);

    if (pwm == 0) {
        stop_motor();
        return;
    }

    int new_direction = signed_pwm > 0 ? 1 : -1;

    if (new_direction != motor_direction) {
        analogWrite(enA, 0);
        if (new_direction > 0) {
            forward();
        } else {
            reverse();
        }
        motor_direction = new_direction;
    }

    analogWrite(enA, pwm);
    actual_pwm = signed_pwm;
}

// Converts the controller command [%] to a limited, signed PWM value.
void set_motor(float power_percent) {

    if (!isfinite(power_percent)) {
        stop_motor();
        return;
    }

    power_percent = constrain(power_percent, -power_limit, power_limit);

    // Percentage to PWM - Lab 7
    float output = MOTOR_SIGN * power_percent * 255.0 / 100.0;
    output = constrain(output, -pwm_limit, pwm_limit);

    apply_pwm((int)output);   // truncation toward zero, as in V2
}

// ==============================
// PID calculation
// ==============================

// Computes the PID command [%] from the angle error.
// Derivative is low-pass filtered; integral uses conditional
// integration (anti-windup) so it does not grow while saturated.
float calculate_PID(float dt) {

    error = target_angle - angle_deg;

    float P = Kp * error;

    float raw_derivative = (error - previous_error) / dt;
    derivative = D_ALPHA * raw_derivative + (1.0 - D_ALPHA) * derivative;
    float D = Kd * derivative;

    float new_integral = integral + error * dt;
    float candidate_output = P + Ki * new_integral + D;

    // Anti-windup
    if (Ki == 0) {
        integral = 0;
    } else if (
        fabs(candidate_output) <= power_limit ||
        (candidate_output > power_limit && error < 0) ||
        (candidate_output < -power_limit && error > 0)
    ) {
        integral = new_integral;
    }

    float I = Ki * integral;

    control_output = constrain(P + I + D, -power_limit, power_limit);

    previous_error = error;

    return control_output;
}

// ==============================
// Run control
// ==============================

// Stops the closed-loop run and any motor test, and clears PID memory.
void stop_control() {

    system_active = false;
    pwm_test_active = false;

    stop_motor();

    integral = 0;
    derivative = 0;
    control_output = 0;
}

// Starts a closed-loop run after checking ZERO and the initial angle.
void start_control() {

    if (!encoder_zeroed) {
        Serial.println("ERROR: ZERO encoder first");
        return;
    }

    angle_deg = read_angle();

    if (fabs(angle_deg) > MAX_START_ANGLE) {
        Serial.println("ERROR: Initial angle exceeds 45 degrees");
        return;
    }

    integral = 0;
    derivative = 0;
    previous_error = target_angle - angle_deg;

    start_time = millis();
    previous_time = start_time;
    previous_print = start_time;

    print_run_header();

    system_active = true;
}

// Starts an open-loop motor test at a fixed PWM for PWM_TEST_MS.
// Used to find the smallest PWM that moves the pendulum (dead zone).
void start_pwm_test(int value) {

    if (system_active) {
        Serial.println("ERROR: STOP the run first");
        return;
    }

    if (abs(value) > PWM_LIMIT_MAX) {
        Serial.println("ERROR: PWM test must be -200 to 200");
        return;
    }

    pwm_test_value = value;
    pwm_test_start_angle = read_angle();
    pwm_test_start = millis();
    pwm_test_active = true;

    apply_pwm(MOTOR_SIGN * value);
}

// Ends the motor test after PWM_TEST_MS (or on the safety angle)
// and prints how far the pendulum moved.
void update_pwm_test() {

    float angle = read_angle();

    if (fabs(angle) > MAX_ANGLE) {
        stop_control();
        Serial.println("SAFETY STOP");
        return;
    }

    if (millis() - pwm_test_start < PWM_TEST_MS) {
        return;
    }

    stop_control();

    Serial.print("PWM test ");
    Serial.print(pwm_test_value);
    Serial.print(": start ");
    Serial.print(pwm_test_start_angle, 3);
    Serial.print(" deg, end ");
    Serial.print(angle, 3);
    Serial.print(" deg, moved ");
    Serial.println(angle - pwm_test_start_angle, 3);
}

// Sets the PWM limit used by the controller and its value in percent.
void set_pwm_limit(int value) {
    pwm_limit = value;
    power_limit = pwm_limit * 100.0 / 255.0;
}

// ==============================
// Serial output
// ==============================

// Prints the run settings (for the report) and the CSV column names.
void print_run_header() {

    Serial.print("# Kp=");
    Serial.print(Kp, 4);
    Serial.print(" Ki=");
    Serial.print(Ki, 4);
    Serial.print(" Kd=");
    Serial.print(Kd, 4);
    Serial.print(" target=");
    Serial.print(target_angle, 3);
    Serial.print(" start_angle=");
    Serial.print(angle_deg, 3);
    Serial.print(" pwm_limit=");
    Serial.print(pwm_limit);
    Serial.print(" run_s=");
    Serial.println(max_run_ms / 1000);

    Serial.println("time_ms,target_deg,angle_deg,error,power_percent,pwm");
}

// Prints one CSV line: time since start, target, angle, error,
// controller command [%] and the signed PWM actually sent.
void print_csv_line(unsigned long now) {

    Serial.print(now - start_time);
    Serial.print(",");
    Serial.print(target_angle, 3);
    Serial.print(",");
    Serial.print(angle_deg, 3);
    Serial.print(",");
    Serial.print(error, 3);
    Serial.print(",");
    Serial.print(control_output, 3);
    Serial.print(",");
    Serial.println(actual_pwm);
}

// ==============================
// User interface
// ==============================

// Handles one complete input line. Commands are case-insensitive;
// any other line is parsed as Kp,Ki,Kd,target.
void process_command(char* command) {

    for (char* p = command; *p; p++) {
        *p = toupper(*p);
    }

    if (strcmp(command, "STOP") == 0) {
        stop_control();
        Serial.println("SYSTEM STOPPED");
        return;
    }

    if (strcmp(command, "ZERO") == 0) {
        stop_control();
        myEnc.write(0);              // pendulum must be upright
        angle_deg = 0;
        encoder_zeroed = true;
        Serial.println("ENCODER ZEROED");
        return;
    }

    if (strcmp(command, "ANGLE") == 0) {
        Serial.print("Angle: ");
        Serial.println(read_angle(), 3);
        return;
    }

    if (strcmp(command, "START") == 0) {
        if (system_active || pwm_test_active) {
            return;
        }
        if (Kp == 0 && Ki == 0 && Kd == 0) {
            Serial.println("ERROR: Set PID parameters first");
            return;
        }
        start_control();
        return;
    }

    if (strncmp(command, "LIMIT ", 6) == 0) {
        int value = atoi(command + 6);
        if (value < PWM_LIMIT_MIN || value > PWM_LIMIT_MAX) {
            Serial.println("ERROR: LIMIT must be 40 to 200");
            return;
        }
        stop_control();
        set_pwm_limit(value);
        Serial.print("PWM LIMIT = ");
        Serial.println(pwm_limit);
        return;
    }

    if (strncmp(command, "TIME ", 5) == 0) {
        int value = atoi(command + 5);
        if (value < 1 || value > 20) {
            Serial.println("ERROR: TIME must be 1 to 20 seconds");
            return;
        }
        stop_control();
        max_run_ms = (unsigned long)value * 1000UL;
        Serial.print("RUN TIME = ");
        Serial.print(value);
        Serial.println(" s");
        return;
    }

    if (strncmp(command, "PWM ", 4) == 0) {
        start_pwm_test(atoi(command + 4));
        return;
    }

    // Expected format: Kp,Ki,Kd,target
    stop_control();

    if (!parse_parameters(command)) {
        return;
    }

    Serial.println("PARAMETERS UPDATED");
    Serial.print("Kp = ");
    Serial.println(Kp, 4);
    Serial.print("Ki = ");
    Serial.println(Ki, 4);
    Serial.print("Kd = ");
    Serial.println(Kd, 4);
    Serial.print("Target = ");
    Serial.println(target_angle, 3);
    Serial.println("Enter START to activate");
}

// Parses "Kp,Ki,Kd,target". Updates the parameters only if all four
// values are valid numbers, gains are non-negative and the target
// is within -15..15 deg. Returns true on success.
bool parse_parameters(char* command) {

    float values[4];
    char* token = strtok(command, ",");

    for (int i = 0; i < 4; i++) {

        if (token == NULL) {
            Serial.println("ERROR: Enter Kp,Ki,Kd,target");
            return false;
        }

        char* endptr;
        values[i] = strtod(token, &endptr);

        if (endptr == token || *endptr != '\0' || !isfinite(values[i])) {
            Serial.println("ERROR: Invalid number");
            return false;
        }

        token = strtok(NULL, ",");
    }

    if (token != NULL) {
        Serial.println("ERROR: Too many values");
        return false;
    }

    if (values[0] < 0 || values[1] < 0 || values[2] < 0) {
        Serial.println("ERROR: Gains must be non-negative");
        return false;
    }

    if (fabs(values[3]) > 15.0) {
        Serial.println("ERROR: Target must be -15 to 15 degrees");
        return false;
    }

    Kp = values[0];
    Ki = values[1];
    Kd = values[2];
    target_angle = values[3];

    return true;
}

// Collects serial characters without blocking and passes each
// complete line (ending in '\n') to process_command().
void get_user_input() {

    while (Serial.available() > 0) {

        char ch = Serial.read();

        if (ch == '\n') {

            if (!input_overflow) {
                input_buffer[input_index] = '\0';
                if (input_index > 0) {
                    process_command(input_buffer);
                }
            }

            input_index = 0;
            input_overflow = false;

        } else if (ch != '\r' && !input_overflow) {

            if (input_index < sizeof(input_buffer) - 1) {
                input_buffer[input_index++] = ch;
            } else {
                stop_control();
                input_index = 0;
                input_overflow = true;
                Serial.println("ERROR: Input too long");
            }
        }
    }
}
