
#include <Encoder.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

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
const int MOTOR_SIGN = 1;

// Safety limits
const float MAX_ANGLE = 50.0;
const int PWM_LIMIT = 80;
const float POWER_LIMIT = PWM_LIMIT * 100.0 / 255.0;

const unsigned long MAX_RUN_MS = 5000;

// ==============================
// PID parameters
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

float control_output = 0.0;

int actual_pwm = 0;
int motor_direction = 0;

// ==============================
// Timing
// ==============================

const unsigned long SAMPLE_MS = 10;
const unsigned long PRINT_MS = 20;

unsigned long previous_time = 0;
unsigned long previous_print = 0;
unsigned long start_time = 0;

bool system_active = false;
bool encoder_zeroed = false;

char input_buffer[80];
byte input_index = 0;
bool input_overflow = false;

// ==============================
// Encoder functions
// ==============================
// Encoder counts to degrees.
float tick_to_deg(long tick) {
    return tick * 360.0 / COUNTS_PER_REV;
}
// Current angle in degrees, from ZERO.
float read_angle() {
    return tick_to_deg(myEnc.read());
}

// ==============================
// Motor functions
// ==============================
// Direction: clockwise.
void forward() {
    digitalWrite(MOTOR_CW, HIGH);
    digitalWrite(MOTOR_CCW, LOW);
}
// Direction: counter-clockwise.
void reverse() {
    digitalWrite(MOTOR_CW, LOW);
    digitalWrite(MOTOR_CCW, HIGH);
}
// Motor off, state reset.
void stop_motor() {
    analogWrite(enA, 0);
    digitalWrite(MOTOR_CW, LOW);
    digitalWrite(MOTOR_CCW, LOW);

    actual_pwm = 0;
    motor_direction = 0;
}
// Command in % to a limited PWM and a direction.
void set_motor(float power_percent) {

    if (!isfinite(power_percent)) {
        stop_motor();
        return;
    }

    power_percent = constrain(
        power_percent,
        -POWER_LIMIT,
        POWER_LIMIT
    );

    // Percentage to PWM - Lab 7
    float output =
        MOTOR_SIGN * power_percent * 255.0 / 100.0;

    output = constrain(
        output, -PWM_LIMIT, PWM_LIMIT
    );

    int pwm = (int)fabs(output);

    if (pwm == 0) {
        stop_motor();
        return;
    }

    int new_direction = output > 0 ? 1 : -1;

    // Disable PWM only when changing direction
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

    actual_pwm = new_direction * pwm;
}

// ==============================
// PID calculation
// ==============================
// PID command [%] from the error, with anti-windup.
float calculate_PID(float dt) {

    error = target_angle - angle_deg;

    float P = Kp * error;

    derivative =
        (error - previous_error) / dt;

    float D = Kd * derivative;

    float new_integral =
        integral + error * dt;

    float candidate_output =
        P + Ki * new_integral + D;

    // Anti-windup
    if (Ki == 0) {

        integral = 0;

    } else if (
        fabs(candidate_output) <= POWER_LIMIT ||
        (candidate_output > POWER_LIMIT && error < 0) ||
        (candidate_output < -POWER_LIMIT && error > 0)
    ) {

        integral = new_integral;
    }

    float I = Ki * integral;

    control_output = P + I + D;

    control_output = constrain(
        control_output,
        -POWER_LIMIT,
        POWER_LIMIT
    );

    previous_error = error;

    return control_output;
}

// ==============================
// Stop control
// ==============================
// Ends a run: motor off.
void stop_control() {

    system_active = false;

    stop_motor();

    integral = 0;
    derivative = 0;
    control_output = 0;
}

// ==============================
// Start control
// ==============================
// Checks ZERO and the start angle, then starts a run.
void start_control() {

    if (!encoder_zeroed) {
        Serial.println("ERROR: ZERO encoder first");
        return;
    }

    angle_deg = read_angle();

    if (fabs(angle_deg) > 45.0) {
        Serial.println("ERROR: Initial angle exceeds 45 degrees");
        return;
    }

    integral = 0;
    derivative = 0;

    previous_error = target_angle - angle_deg;

    start_time = millis();

    previous_time = start_time;
    previous_print = start_time;

    Serial.println(
        "time_ms,target_deg,angle_deg,error,power_percent,pwm"
    );

    system_active = true;
}

// ==============================
// User interface
// ==============================
// Handles one line: a command or new gains.
void process_command(char* command) {

    if (strcmp(command, "STOP") == 0) {

        stop_control();

        Serial.println("SYSTEM STOPPED");

        return;
    }

    if (strcmp(command, "ZERO") == 0) {

        stop_control();

        // Pendulum must be upright
        myEnc.write(0);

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

        if (system_active) {
            return;
        }

        if (Kp == 0 && Ki == 0 && Kd == 0) {

            Serial.println(
                "ERROR: Set PID parameters first"
            );

            return;
        }

        start_control();

        return;
    }

    // Expected format: Kp,Ki,Kd,target

    stop_control();

    float values[4];

    char* token = strtok(command, ",");

    for (int i = 0; i < 4; i++) {

        if (token == NULL) {

            Serial.println(
                "ERROR: Enter Kp,Ki,Kd,target"
            );

            return;
        }

        char* endptr;

        values[i] = strtod(token, &endptr);

        if (
            endptr == token ||
            *endptr != '\0' ||
            !isfinite(values[i])
        ) {

            Serial.println("ERROR: Invalid number");

            return;
        }

        token = strtok(NULL, ",");
    }

    if (token != NULL) {

        Serial.println("ERROR: Too many values");

        return;
    }

    if (
        values[0] < 0 ||
        values[1] < 0 ||
        values[2] < 0
    ) {

        Serial.println(
            "ERROR: Gains must be non-negative"
        );

        return;
    }

    if (fabs(values[3]) > 15.0) {

        Serial.println(
            "ERROR: Target must be -15 to 15 degrees"
        );

        return;
    }

    Kp = values[0];
    Ki = values[1];
    Kd = values[2];

    target_angle = values[3];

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
// Collects serial characters into full lines.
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

// ==============================
// Setup
// ==============================
// Runs once: serial, motor pins, command list.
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
}

// ==============================
// Main loop
// ==============================
// Reads commands. During a run: sample, control, drive.
void loop() {

    get_user_input();

    if (!system_active) {
        return;
    }

    unsigned long now = millis();

    if (now - start_time >= MAX_RUN_MS) {

        stop_control();

        Serial.println("TRIAL COMPLETED");

        return;
    }

    if (now - previous_time >= SAMPLE_MS) {

        float dt =
            (now - previous_time) / 1000.0;

        previous_time = now;

        angle_deg = read_angle();

        // Safety cutoff
        if (
            fabs(angle_deg) > MAX_ANGLE ||
            dt > 0.1
        ) {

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

        // CSV output
        if (now - previous_print >= PRINT_MS) {

            previous_print = now;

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
    }
}
