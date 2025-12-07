#include <Arduino.h>

// ================= HARDWARE SETTINGS (MACROS) =================

// --- Encoder Pins ---
#define ENC_PIN_LEFT_1 (17)
#define ENC_PIN_LEFT_2 (18)
#define ENC_PIN_RIGHT_1 (8)
#define ENC_PIN_RIGHT_2 (9)

// --- L298N Motor Driver Pins ---
// Left Motor
#define MOTOR_L_ENA (4)
#define MOTOR_L_IN1 (5)
#define MOTOR_L_IN2 (6)

// Right Motor
#define MOTOR_R_ENB (7)
#define MOTOR_R_IN3 (15)
#define MOTOR_R_IN4 (16)

// --- Physical Constants ---
#define WHEEL_DIAMETER (6.5) // CM
#define PI_VAL (3.14159)

// --- Settings ---
#define FREQ (30000)
#define RESOLUTION (8)

// ================= GLOBAL VARIABLES =================

// --- State Machine States ---
enum RobotState
{
    IDLE,
    MOVING,
    TURNING
};

RobotState currentState = IDLE;

// --- Motion Tracking Variables ---
long targetTicks = 0;      // How many ticks we want to move
long motionStartLeft = 0;  // Encoder value when move started
long motionStartRight = 0; // Encoder value when move started
int moveDir = 1;           // 1 for Fwd/Right, -1 for Bwd/Left

// --- Encoder Variables ---
volatile long encoderLeftTicks = 0;
volatile long encoderRightTicks = 0;
unsigned long lastTelemetryTime = 0;

// --- Physical Calculations ---
volatile float TRACK_WIDTH = 19.0;
volatile float ENC_SLOTS = 440.0;
volatile int BASE_SPEED = 180;

// Calculated Constants
volatile float TICKS_PER_CM = (ENC_SLOTS / (WHEEL_DIAMETER * PI_VAL));
volatile float TICKS_PER_DEGREE = ((TRACK_WIDTH * PI_VAL) / 360.0) * TICKS_PER_CM;

// ================= FUNCTION DECLARATIONS =================
void processCommand(char cmd, float val);
void startMove(float cm, int dir);
void startTurn(float deg, int dir);
void updateMotion(); // NEW: Handles motion logic every loop
void stopMotors();
void setMotorSpeeds(int l, int r);
void sendMessage(String msg);
void sendTelemetry();

// ================= INTERRUPTS SERVICE ROUTINES =================
void IRAM_ATTR leftISR()
{
    if (digitalRead(ENC_PIN_LEFT_1) == digitalRead(ENC_PIN_LEFT_2))
    {
        encoderLeftTicks++;
    }
    else
    {
        encoderLeftTicks--;
    }
}

void IRAM_ATTR rightISR()
{
    if (digitalRead(ENC_PIN_RIGHT_1) == digitalRead(ENC_PIN_RIGHT_2))
    {
        encoderRightTicks--;
    }
    else
    {
        encoderRightTicks++;
    }
}

// ================= MAIN SETUP =================
void setup()
{
    Serial.begin(115200);
    delay(1000);
    Serial.println("--- ESP32-S3 Non-Blocking Robot ---");

    // 1. Hardware Pin Setup
    pinMode(ENC_PIN_LEFT_1, INPUT_PULLUP);
    pinMode(ENC_PIN_LEFT_2, INPUT_PULLUP);
    pinMode(ENC_PIN_RIGHT_1, INPUT_PULLUP);
    pinMode(ENC_PIN_RIGHT_2, INPUT_PULLUP);

    pinMode(MOTOR_L_IN1, OUTPUT);
    pinMode(MOTOR_L_IN2, OUTPUT);
    pinMode(MOTOR_R_IN3, OUTPUT);
    pinMode(MOTOR_R_IN4, OUTPUT);

    // 2. PWM Setup
    ledcAttach(MOTOR_L_ENA, FREQ, RESOLUTION);
    ledcAttach(MOTOR_R_ENB, FREQ, RESOLUTION);

    // 3. Enable Interrupts
    attachInterrupt(digitalPinToInterrupt(ENC_PIN_LEFT_1), leftISR, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC_PIN_RIGHT_1), rightISR, RISING);
}

// ================= MAIN LOOP =================
void loop()
{
    // 1. Check for incoming commands
    if (Serial.available() > 0)
    {
        String rxValue = Serial.readStringUntil('\n');
        rxValue.trim();

        if (rxValue.length() > 0)
        {
            char cmd = rxValue.charAt(0);
            cmd = toupper(cmd);
            float val = 0.0;
            if (rxValue.length() > 1)
            {
                val = rxValue.substring(1).toFloat();
            }
            processCommand(cmd, val);
        }
    }

    // 2. Handle Motion Logic (Non-Blocking)
    updateMotion();

    // 3. Send Telemetry to ROS
    sendTelemetry();

    delay(1);}

// ================= NON-BLOCKING MOTION LOGIC =================
void updateMotion()
{
    // If we are IDLE, do nothing
    if (currentState == IDLE)
        return;

    // Calculate distance traveled since the command started
    long currentLeftDiff = abs(encoderLeftTicks - motionStartLeft);
    long currentRightDiff = abs(encoderRightTicks - motionStartRight);
    long currentDist = (currentLeftDiff + currentRightDiff) / 2;

    // Check if we reached target
    if (currentDist >= targetTicks)
    {
        stopMotors();
        currentState = IDLE;
        sendMessage("Target Reached");
        return;
    }

    // --- DRIVE LOGIC ---
    if (currentState == MOVING)
    {
        // Simple Straight Line PID
        long error = currentLeftDiff - currentRightDiff;
        float kp = 5.0;
        int correction = error * kp;

        setMotorSpeeds(BASE_SPEED, BASE_SPEED + correction);
    }
    else if (currentState == TURNING)
    {
        // Turning logic (usually no PID needed for simple turns, or different PID)
        setMotorSpeeds(BASE_SPEED, BASE_SPEED);
    }
}

// ================= COMMAND PROCESSOR =================
void processCommand(char cmd, float val)
{
    switch (cmd)
    {
    case 'F': // Forward
        startMove(val, 1);
        break;

    case 'B': // Backward
        startMove(val, -1);
        break;

    case 'R': // Turn Right
        startTurn(val, 1);
        break;

    case 'L': // Turn Left
        startTurn(val, -1);
        break;

    case 'S': // Stop
        stopMotors();
        break;
    }
}

// ================= HELPER FUNCTIONS =================

void startMove(float cm, int dir)
{
    // 1. Set global target vars
    targetTicks = cm * TICKS_PER_CM;
    moveDir = dir;

    // 2. Capture "Start" ticks immediately
    motionStartLeft = encoderLeftTicks;
    motionStartRight = encoderRightTicks;

    // 3. Set Motor Hardware Direction
    if (dir == 1)
    {
        digitalWrite(MOTOR_L_IN1, HIGH);
        digitalWrite(MOTOR_L_IN2, LOW);
        digitalWrite(MOTOR_R_IN3, HIGH);
        digitalWrite(MOTOR_R_IN4, LOW);
    }
    else
    {
        digitalWrite(MOTOR_L_IN1, LOW);
        digitalWrite(MOTOR_L_IN2, HIGH);
        digitalWrite(MOTOR_R_IN3, LOW);
        digitalWrite(MOTOR_R_IN4, HIGH);
    }

    // 4. Update State
    currentState = MOVING;
    sendMessage("CMD: Move " + String(cm) + "cm");
}

void startTurn(float deg, int dir)
{
    // 1. Set global target vars
    targetTicks = deg * TICKS_PER_DEGREE;
    moveDir = dir;

    // 2. Capture "Start" ticks immediately
    motionStartLeft = encoderLeftTicks;
    motionStartRight = encoderRightTicks;

    // 3. Set Motor Hardware Direction
    if (dir == 1)
    { // Right
        digitalWrite(MOTOR_L_IN1, HIGH);
        digitalWrite(MOTOR_L_IN2, LOW);
        digitalWrite(MOTOR_R_IN3, LOW);
        digitalWrite(MOTOR_R_IN4, HIGH);
    }
    else
    { // Left
        digitalWrite(MOTOR_L_IN1, LOW);
        digitalWrite(MOTOR_L_IN2, HIGH);
        digitalWrite(MOTOR_R_IN3, HIGH);
        digitalWrite(MOTOR_R_IN4, LOW);
    }

    // 4. Update State
    currentState = TURNING;
    sendMessage("CMD: Turn " + String(deg) + "deg");
}

void setMotorSpeeds(int l, int r)
{
    l = constrain(l, 0, 255);
    r = constrain(r, 0, 255);
    ledcWrite(MOTOR_L_ENA, l);
    ledcWrite(MOTOR_R_ENB, r);
}

void stopMotors()
{
    currentState = IDLE;
    digitalWrite(MOTOR_L_IN1, LOW);
    digitalWrite(MOTOR_L_IN2, LOW);
    digitalWrite(MOTOR_R_IN3, LOW);
    digitalWrite(MOTOR_R_IN4, LOW);
    ledcWrite(MOTOR_L_ENA, 0);
    ledcWrite(MOTOR_R_ENB, 0);
}

void sendTelemetry()
{
    if (millis() - lastTelemetryTime > 50)
    {
        Serial.print("e,");
        Serial.print(encoderLeftTicks);
        Serial.print(",");
        Serial.println(encoderRightTicks);
        lastTelemetryTime = millis();
    }
}

void sendMessage(String msg)
{
    Serial.println(msg);
}