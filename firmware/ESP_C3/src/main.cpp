#include <Arduino.h>
#include <Wire.h>
#include <esp_system.h>
#include "soc/rtc_cntl_reg.h"
#include "soc/soc.h"

// ============================================================
// RASBOT ESP32-C3 FIRMWARE v2.0
// Hardened: 100kHz I2C + timeout + recovery, non-blocking UART,
// PWM slew-rate limiting, battery multisampling, 800ms motor
// safety watchdog, reset-reason diagnostics, remote BOOT.
// ============================================================

#define FW_VERSION "2.0.0"

// ============================================================
// MOTOR DRIVER PINS (TB6612FNG-compatible)
// ============================================================
#define PWMA 5
#define AN2  6
#define AN1  7

#define STBY 8

#define BIN2 10
#define PWMB 1
#define BIN1 0

// ============================================================
// BATTERY ADC
// ============================================================
#define BATTERY_PIN 2

// Two-point measured calibration points
const float CAL_VOLTAGE_1 = 11.70f;
const int   CAL_RAW_1     = 3869;

const float CAL_VOLTAGE_2 = 12.53f;
const int   CAL_RAW_2     = 3992;

// ============================================================
// MPU6050 (I2C)
// ============================================================
#define MPU6050_ADDR 0x68
#define SDA_PIN 3
#define SCL_PIN 4

// Lower clock (100 kHz) + timeout significantly improves EMI immunity
static const uint32_t I2C_CLOCK_HZ = 100000;
static const uint16_t I2C_TIMEOUT_MS = 20;

// ============================================================
// RASPBERRY PI UART
// ============================================================
#define PI_UART_RX 20
#define PI_UART_TX 21

HardwareSerial PiSerial(0);

// ============================================================
// REMOTE BOOT
// ============================================================
#define BOOT_PIN 9

// ============================================================
// SAFETY & CONTROL TUNING
// ============================================================
static const uint32_t MOTOR_WATCHDOG_MS = 800;   // Auto-stop if no motor cmd arrives
static const uint32_t RAMP_INTERVAL_MS  = 20;    // Slew limiter tick
static const int      DEFAULT_SLEW_STEP = 20;    // Max delta PWM per 20ms (~255ms full ramp)
static const uint32_t IMU_INTERVAL_MS   = 25;    // 40 Hz internal IMU refresh
static const uint32_t BAT_INTERVAL_MS   = 250;   // 4 Hz filtered battery read
static const uint32_t TEL_INTERVAL_MS   = 500;   // 2 Hz periodic TEL frame

// ============================================================
// GLOBAL SENSOR & DIAGNOSTIC STATE
// ============================================================
float accX = 0.0f, accY = 0.0f, accZ = 0.0f;
float gyroX = 0.0f, gyroY = 0.0f, gyroZ = 0.0f;
float temperatureC = 0.0f;

float batteryVoltage = 0.0f;
float batteryFiltered = 0.0f;
int   batteryRaw = 0;
bool  batteryInitialized = false;

bool     mpuReady = false;
uint8_t  mpuConsecErrors = 0;
uint32_t i2cErrorTotal = 0;
uint32_t i2cRecoveries = 0;
int      resetReason = 0;

// ============================================================
// MOTOR STATE (target vs ramped current)
// ============================================================
int      targetLeftPWM  = 0;
int      targetRightPWM = 0;
int      motorLeftSpeed = 0;
int      motorRightSpeed = 0;
int      slewStep = DEFAULT_SLEW_STEP;
int      maxSafePWM = 220; // Adjustable via LIMIT <pwm> (up to 255)
uint32_t lastMotorCmdMs = 0;
bool     motorsCommanded = false;

// ============================================================
// NON-BLOCKING UART LINE BUFFER
// ============================================================
static char   cmdBuf[96];
static size_t cmdLen = 0;

// ============================================================
// TIMERS
// ============================================================
uint32_t lastTelemetry = 0;
uint32_t lastIMU = 0;
uint32_t lastBattery = 0;
uint32_t lastRamp = 0;

// ============================================================
// I2C HELPERS & BUS RECOVERY
// ============================================================
bool mpuWrite(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(reg);
    Wire.write(value);
    return (Wire.endTransmission(true) == 0);
}

bool mpuRead(uint8_t reg, uint8_t *data, uint8_t length)
{
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0)
    {
        return false;
    }

    uint8_t received = Wire.requestFrom((uint8_t)MPU6050_ADDR, length, (uint8_t)true);
    if (received != length)
    {
        while (Wire.available()) Wire.read();
        return false;
    }

    for (uint8_t i = 0; i < length; i++)
    {
        data[i] = Wire.read();
    }
    return true;
}

void i2cStart()
{
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(I2C_CLOCK_HZ);
    Wire.setTimeOut(I2C_TIMEOUT_MS);
}

bool initMPU6050()
{
    uint8_t who = 0;
    if (!mpuRead(0x75, &who, 1) || (who != 0x68 && who != 0x70 && who != 0x72))
    {
        mpuReady = false;
        return false;
    }

    bool ok = true;
    ok &= mpuWrite(0x6B, 0x00); // Wake MPU6050
    delay(25);
    ok &= mpuWrite(0x1C, 0x00); // Accelerometer ±2g
    ok &= mpuWrite(0x1B, 0x00); // Gyroscope ±250 deg/s
    ok &= mpuWrite(0x1A, 0x04); // DLPF ~21 Hz (better vibration/EMI rejection)
    mpuReady = ok;
    if (ok)
    {
        mpuConsecErrors = 0;
    }
    return ok;
}

void i2cBusRecover()
{
    i2cRecoveries++;
    Wire.end();

    pinMode(SDA_PIN, INPUT_PULLUP);
    pinMode(SCL_PIN, OUTPUT);
    digitalWrite(SCL_PIN, HIGH);
    delayMicroseconds(10);

    // Clock out stuck slave up to 9 pulses
    for (int i = 0; i < 9; i++)
    {
        if (digitalRead(SDA_PIN) == HIGH)
        {
            break;
        }
        digitalWrite(SCL_PIN, LOW);
        delayMicroseconds(10);
        digitalWrite(SCL_PIN, HIGH);
        delayMicroseconds(10);
    }

    // Generate STOP condition
    pinMode(SDA_PIN, OUTPUT);
    digitalWrite(SDA_PIN, LOW);
    delayMicroseconds(10);
    digitalWrite(SCL_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(SDA_PIN, HIGH);
    delayMicroseconds(10);

    i2cStart();
    initMPU6050();
}

bool readMPU6050()
{
    uint8_t data[14];
    if (!mpuRead(0x3B, data, 14))
    {
        i2cErrorTotal++;
        if (mpuConsecErrors < 255)
        {
            mpuConsecErrors++;
        }
        if (mpuConsecErrors >= 5)
        {
            mpuConsecErrors = 0;
            i2cBusRecover();
        }
        return false;
    }

    mpuConsecErrors = 0;
    mpuReady = true;

    int16_t rawAccX = ((int16_t)data[0] << 8) | data[1];
    int16_t rawAccY = ((int16_t)data[2] << 8) | data[3];
    int16_t rawAccZ = ((int16_t)data[4] << 8) | data[5];
    int16_t rawTemp = ((int16_t)data[6] << 8) | data[7];
    int16_t rawGyroX = ((int16_t)data[8] << 8) | data[9];
    int16_t rawGyroY = ((int16_t)data[10] << 8) | data[11];
    int16_t rawGyroZ = ((int16_t)data[12] << 8) | data[13];

    accX = rawAccX / 16384.0f;
    accY = rawAccY / 16384.0f;
    accZ = rawAccZ / 16384.0f;

    gyroX = rawGyroX / 131.0f;
    gyroY = rawGyroY / 131.0f;
    gyroZ = rawGyroZ / 131.0f;

    temperatureC = (rawTemp / 340.0f) + 36.53f;
    return true;
}

// ============================================================
// BATTERY READ (8-sample average + EMA smoothing)
// ============================================================
void readBattery()
{
    uint32_t sum = 0;
    for (int i = 0; i < 8; i++)
    {
        sum += (uint32_t)analogRead(BATTERY_PIN);
    }
    batteryRaw = (int)(sum / 8);

    float v = CAL_VOLTAGE_1 +
              ((float)(batteryRaw - CAL_RAW_1) *
              (CAL_VOLTAGE_2 - CAL_VOLTAGE_1) /
              (float)(CAL_RAW_2 - CAL_RAW_1));

    if (!batteryInitialized)
    {
        batteryFiltered = v;
        batteryInitialized = true;
    }
    else
    {
        batteryFiltered = 0.7f * batteryFiltered + 0.3f * v;
    }
    batteryVoltage = batteryFiltered;
}

// ============================================================
// LOW-LEVEL MOTOR OUTPUT
// ============================================================
void applyMotorA(int speed)
{
    speed = constrain(speed, -maxSafePWM, maxSafePWM);
    if (speed > 0)
    {
        digitalWrite(AN1, HIGH);
        digitalWrite(AN2, LOW);
        analogWrite(PWMA, speed);
    }
    else if (speed < 0)
    {
        digitalWrite(AN1, LOW);
        digitalWrite(AN2, HIGH);
        analogWrite(PWMA, -speed);
    }
    else
    {
        digitalWrite(AN1, LOW);
        digitalWrite(AN2, LOW);
        analogWrite(PWMA, 0);
    }
    motorLeftSpeed = speed;
}

void applyMotorB(int speed)
{
    speed = constrain(speed, -maxSafePWM, maxSafePWM);
    if (speed > 0)
    {
        digitalWrite(BIN1, HIGH);
        digitalWrite(BIN2, LOW);
        analogWrite(PWMB, speed);
    }
    else if (speed < 0)
    {
        digitalWrite(BIN1, LOW);
        digitalWrite(BIN2, HIGH);
        analogWrite(PWMB, -speed);
    }
    else
    {
        digitalWrite(BIN1, LOW);
        digitalWrite(BIN2, LOW);
        analogWrite(PWMB, 0);
    }
    motorRightSpeed = speed;
}

// Immediate stop (bypasses slew limiter for E-stop / watchdog)
void stopMotorsImmediate()
{
    targetLeftPWM = 0;
    targetRightPWM = 0;
    motorsCommanded = false;
    applyMotorA(0);
    applyMotorB(0);
}

void setMotorTargets(int left, int right)
{
    targetLeftPWM = constrain(left, -maxSafePWM, maxSafePWM);
    targetRightPWM = constrain(right, -maxSafePWM, maxSafePWM);
    lastMotorCmdMs = millis();
    motorsCommanded = (targetLeftPWM != 0 || targetRightPWM != 0);
}

int slewToward(int current, int target, int maxStep)
{
    if (maxStep <= 0) return target;
    int diff = target - current;
    if (diff > maxStep) return current + maxStep;
    if (diff < -maxStep) return current - maxStep;
    return target;
}

void updateMotorRamp()
{
    // If target is zero and reversing, cut directly to zero cleanly
    int nextL = (targetLeftPWM == 0) ? 0 : slewToward(motorLeftSpeed, targetLeftPWM, slewStep);
    int nextR = (targetRightPWM == 0) ? 0 : slewToward(motorRightSpeed, targetRightPWM, slewStep);

    if (nextL != motorLeftSpeed) applyMotorA(nextL);
    if (nextR != motorRightSpeed) applyMotorB(nextR);
}

// ============================================================
// TELEMETRY / STATUS
// ============================================================
void sendStatus()
{
    PiSerial.print("STATUS,BAT=");
    PiSerial.print(batteryVoltage, 2);
    PiSerial.print(",RAW=");
    PiSerial.print(batteryRaw);
    PiSerial.print(",AX=");
    PiSerial.print(accX, 2);
    PiSerial.print(",AY=");
    PiSerial.print(accY, 2);
    PiSerial.print(",AZ=");
    PiSerial.print(accZ, 2);
    PiSerial.print(",GX=");
    PiSerial.print(gyroX, 2);
    PiSerial.print(",GY=");
    PiSerial.print(gyroY, 2);
    PiSerial.print(",GZ=");
    PiSerial.print(gyroZ, 2);
    PiSerial.print(",TEMP=");
    PiSerial.print(temperatureC, 2);
    PiSerial.print(",ML=");
    PiSerial.print(motorLeftSpeed);
    PiSerial.print(",MR=");
    PiSerial.print(motorRightSpeed);
    PiSerial.print(",I2CE=");
    PiSerial.print(i2cErrorTotal);
    PiSerial.print(",I2CR=");
    PiSerial.print(i2cRecoveries);
    PiSerial.print(",RST=");
    PiSerial.print(resetReason);
    PiSerial.print(",BOOT=");
    PiSerial.println(digitalRead(BOOT_PIN));
}

void sendIMU()
{
    PiSerial.print("IMU,AX=");
    PiSerial.print(accX, 3);
    PiSerial.print(",AY=");
    PiSerial.print(accY, 3);
    PiSerial.print(",AZ=");
    PiSerial.print(accZ, 3);
    PiSerial.print(",GX=");
    PiSerial.print(gyroX, 3);
    PiSerial.print(",GY=");
    PiSerial.print(gyroY, 3);
    PiSerial.print(",GZ=");
    PiSerial.print(gyroZ, 3);
    PiSerial.print(",TEMP=");
    PiSerial.println(temperatureC, 2);
}

// ============================================================
// COMMAND PARSER (zero-blocking)
// ============================================================
void processCommand(const char *rawCmd)
{
    // Skip leading spaces
    while (*rawCmd == ' ' || *rawCmd == '\t') rawCmd++;
    if (*rawCmd == '\0') return;

    if (strcmp(rawCmd, "PING") == 0)
    {
        PiSerial.println("PONG");
    }
    else if (strcmp(rawCmd, "INFO") == 0)
    {
        PiSerial.print("INFO,FW=");
        PiSerial.print(FW_VERSION);
        PiSerial.print(",UP=");
        PiSerial.print(millis() / 1000UL);
        PiSerial.print(",RST=");
        PiSerial.print(resetReason);
        PiSerial.print(",I2C=");
        PiSerial.print(I2C_CLOCK_HZ);
        PiSerial.print(",I2CE=");
        PiSerial.print(i2cErrorTotal);
        PiSerial.print(",I2CR=");
        PiSerial.print(i2cRecoveries);
        PiSerial.print(",MPU=");
        PiSerial.print(mpuReady ? 1 : 0);
        PiSerial.print(",MAXPWM=");
        PiSerial.print(maxSafePWM);
        PiSerial.print(",SLEW=");
        PiSerial.print(slewStep);
        PiSerial.print(",WDT=");
        PiSerial.println(MOTOR_WATCHDOG_MS);
    }
    else if (strcmp(rawCmd, "STATUS") == 0)
    {
        sendStatus();
    }
    else if (strcmp(rawCmd, "IMU") == 0)
    {
        // Serve latest cached IMU (updated at 40 Hz) to avoid I2C contention
        sendIMU();
    }
    else if (strcmp(rawCmd, "BATTERY") == 0)
    {
        readBattery();
        PiSerial.print("BATTERY,RAW=");
        PiSerial.print(batteryRaw);
        PiSerial.print(",V=");
        PiSerial.println(batteryVoltage, 2);
    }
    else if (strcmp(rawCmd, "STOP") == 0)
    {
        stopMotorsImmediate();
        PiSerial.println("MOTORS_STOPPED");
    }
    else if (strncmp(rawCmd, "FWD ", 4) == 0)
    {
        int speed = constrain(atoi(rawCmd + 4), 0, maxSafePWM);
        setMotorTargets(speed, speed);
        PiSerial.print("FWD=");
        PiSerial.println(speed);
    }
    else if (strncmp(rawCmd, "BACK ", 5) == 0)
    {
        int speed = constrain(atoi(rawCmd + 5), 0, maxSafePWM);
        setMotorTargets(-speed, -speed);
        PiSerial.print("BACK=");
        PiSerial.println(speed);
    }
    else if (strncmp(rawCmd, "LEFT ", 5) == 0)
    {
        int speed = constrain(atoi(rawCmd + 5), 0, maxSafePWM);
        setMotorTargets(-speed, speed);
        PiSerial.print("LEFT=");
        PiSerial.println(speed);
    }
    else if (strncmp(rawCmd, "RIGHT ", 6) == 0)
    {
        int speed = constrain(atoi(rawCmd + 6), 0, maxSafePWM);
        setMotorTargets(speed, -speed);
        PiSerial.print("RIGHT=");
        PiSerial.println(speed);
    }
    else if (strncmp(rawCmd, "SPEED ", 6) == 0)
    {
        int left = 0, right = 0;
        if (sscanf(rawCmd + 6, "%d %d", &left, &right) == 2)
        {
            left = constrain(left, -maxSafePWM, maxSafePWM);
            right = constrain(right, -maxSafePWM, maxSafePWM);
            setMotorTargets(left, right);
            PiSerial.print("SPEED,");
            PiSerial.print(left);
            PiSerial.print(",");
            PiSerial.println(right);
        }
        else
        {
            PiSerial.println("ERROR,SPEED_FORMAT");
        }
    }
    else if (strncmp(rawCmd, "LIMIT ", 6) == 0)
    {
        int lim = constrain(atoi(rawCmd + 6), 50, 255);
        maxSafePWM = lim;
        PiSerial.print("LIMIT=");
        PiSerial.println(maxSafePWM);
    }
    else if (strncmp(rawCmd, "SLEW ", 5) == 0)
    {
        int st = constrain(atoi(rawCmd + 5), 1, 255);
        slewStep = st;
        PiSerial.print("SLEW=");
        PiSerial.println(slewStep);
    }
    else if (strcmp(rawCmd, "BOOT") == 0)
    {
        stopMotorsImmediate();
        PiSerial.println("BOOT_READY");
        Serial.println("Waiting for GPIO9 LOW...");

        uint32_t startTime = millis();
        while (millis() - startTime < 5000)
        {
            if (digitalRead(BOOT_PIN) == LOW)
            {
                PiSerial.println("BOOTING");
                delay(100);
                PiSerial.flush();
                // ESP32-C3 RTC_SW_SYS_RST does NOT re-latch GPIO9; force download boot
                // so remote flashing from Raspberry Pi works even without EN/RST wired.
                REG_WRITE(RTC_CNTL_OPTION1_REG, RTC_CNTL_FORCE_DOWNLOAD_BOOT);
                esp_restart();
            }
            delay(10);
        }
        PiSerial.println("BOOT_TIMEOUT");
    }
    else
    {
        PiSerial.print("ERROR,UNKNOWN_COMMAND=");
        PiSerial.println(rawCmd);
    }
}

void pollPiSerial()
{
    while (PiSerial.available() > 0)
    {
        int c = PiSerial.read();
        if (c == '\r') continue;
        if (c == '\n')
        {
            cmdBuf[cmdLen] = '\0';
            if (cmdLen > 0)
            {
                processCommand(cmdBuf);
            }
            cmdLen = 0;
        }
        else if (c >= 0x20 && c <= 0x7E)
        {
            if (cmdLen < sizeof(cmdBuf) - 1)
            {
                cmdBuf[cmdLen++] = (char)c;
            }
            else
            {
                // Overflow guard: drop corrupted line cleanly
                cmdLen = 0;
            }
        }
        // Non-printable EMI glitch bytes are silently discarded
    }
}

// ============================================================
// SETUP
// ============================================================
void setup()
{
    resetReason = (int)esp_reset_reason();

    Serial.begin(115200);
    delay(200);

    // Motor pins safe immediately on boot
    pinMode(PWMA, OUTPUT);
    pinMode(AN1, OUTPUT);
    pinMode(AN2, OUTPUT);
    pinMode(STBY, OUTPUT);
    pinMode(PWMB, OUTPUT);
    pinMode(BIN1, OUTPUT);
    pinMode(BIN2, OUTPUT);

    stopMotorsImmediate();
    digitalWrite(STBY, HIGH);

    // Remote boot strap pin (read-only)
    pinMode(BOOT_PIN, INPUT_PULLUP);

    // Battery ADC
    analogReadResolution(12);
    analogSetPinAttenuation(BATTERY_PIN, ADC_11db);

    // Hardened I2C + MPU6050
    i2cStart();
    initMPU6050();

    // Pi UART
    PiSerial.begin(115200, SERIAL_8N1, PI_UART_RX, PI_UART_TX);

    // Initial reads
    readMPU6050();
    readBattery();

    uint32_t now = millis();
    lastTelemetry = now;
    lastIMU = now;
    lastBattery = now;
    lastRamp = now;
    lastMotorCmdMs = now;

    PiSerial.println();
    PiSerial.println("================================");
    PiSerial.println("RASBOT ESP32-C3 v2.0 ONLINE");
    PiSerial.println("================================");
    PiSerial.print("RST=");
    PiSerial.println(resetReason);
    PiSerial.print("MPU6050=");
    PiSerial.println(mpuReady ? "READY" : "RETRY");
    PiSerial.println("BATTERY=READY");
    PiSerial.println("MOTORS=READY");
    PiSerial.println("READY");

    Serial.println("RasBot ESP32-C3 v2.0 ONLINE");
}

// ============================================================
// LOOP
// ============================================================
void loop()
{
    uint32_t now = millis();

    // 1. Non-blocking UART command processing
    pollPiSerial();

    // 2. Motor safety watchdog (auto-stop if Pi stalls/disconnects)
    if (motorsCommanded && (now - lastMotorCmdMs >= MOTOR_WATCHDOG_MS))
    {
        stopMotorsImmediate();
        PiSerial.println("WATCHDOG_STOP");
    }

    // 3. Smooth PWM slew-rate limiter (cuts inrush spikes & rail sag)
    if (now - lastRamp >= RAMP_INTERVAL_MS)
    {
        lastRamp = now;
        updateMotorRamp();
    }

    // 4. Internal MPU6050 refresh at 40 Hz (100 kHz I2C w/ timeout & recovery)
    if (now - lastIMU >= IMU_INTERVAL_MS)
    {
        lastIMU = now;
        readMPU6050();
    }

    // 5. Multisampled + filtered battery reading
    if (now - lastBattery >= BAT_INTERVAL_MS)
    {
        lastBattery = now;
        readBattery();
    }

    // 6. Periodic telemetry every 500 ms
    if (now - lastTelemetry >= TEL_INTERVAL_MS)
    {
        lastTelemetry = now;
        PiSerial.print("TEL,BAT=");
        PiSerial.print(batteryVoltage, 2);
        PiSerial.print(",AX=");
        PiSerial.print(accX, 2);
        PiSerial.print(",AY=");
        PiSerial.print(accY, 2);
        PiSerial.print(",AZ=");
        PiSerial.print(accZ, 2);
        PiSerial.print(",GX=");
        PiSerial.print(gyroX, 2);
        PiSerial.print(",GY=");
        PiSerial.print(gyroY, 2);
        PiSerial.print(",GZ=");
        PiSerial.print(gyroZ, 2);
        PiSerial.print(",TEMP=");
        PiSerial.println(temperatureC, 1);
    }
}
