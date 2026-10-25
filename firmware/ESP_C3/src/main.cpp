#include <Arduino.h>
#include <Wire.h>

// ============================================================
// RASBOT ESP32-C3
// Motors + MPU6050 + Battery + Raspberry Pi UART
// ============================================================


// ============================================================
// MOTOR DRIVER PINS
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

// Current measured calibration points
const float CAL_VOLTAGE_1 = 11.70;
const int   CAL_RAW_1     = 3869;

const float CAL_VOLTAGE_2 = 12.53;
const int   CAL_RAW_2     = 3992;


// ============================================================
// MPU6050
// ============================================================

#define MPU6050_ADDR 0x68

#define SDA_PIN 3
#define SCL_PIN 4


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
// GLOBAL SENSOR VALUES
// ============================================================

float accX = 0;
float accY = 0;
float accZ = 0;

float gyroX = 0;
float gyroY = 0;
float gyroZ = 0;

float temperatureC = 0;

float batteryVoltage = 0;

int batteryRaw = 0;


// ============================================================
// MOTOR SPEED
// ============================================================

int motorLeftSpeed = 0;
int motorRightSpeed = 0;


// ============================================================
// TIMERS
// ============================================================

unsigned long lastTelemetry = 0;
unsigned long lastIMU = 0;
unsigned long lastBattery = 0;


// ============================================================
// MPU6050 WRITE
// ============================================================

void mpuWrite(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(reg);
    Wire.write(value);
    Wire.endTransmission();
}


// ============================================================
// MPU6050 READ
// ============================================================

bool mpuRead(uint8_t reg, uint8_t *data, uint8_t length)
{
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(reg);

    if (Wire.endTransmission(false) != 0)
    {
        return false;
    }

    uint8_t received =
        Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)length);

    if (received != length)
    {
        return false;
    }

    for (uint8_t i = 0; i < length; i++)
    {
        data[i] = Wire.read();
    }

    return true;
}


// ============================================================
// INITIALIZE MPU6050
// ============================================================

bool initMPU6050()
{
    // Wake MPU6050
    mpuWrite(0x6B, 0x00);

    delay(100);

    // Accelerometer ±2g
    mpuWrite(0x1C, 0x00);

    // Gyroscope ±250 deg/s
    mpuWrite(0x1B, 0x00);

    // Digital low-pass filter
    mpuWrite(0x1A, 0x03);

    return true;
}


// ============================================================
// READ MPU6050
// ============================================================

bool readMPU6050()
{
    uint8_t data[14];

    if (!mpuRead(0x3B, data, 14))
    {
        return false;
    }

    int16_t rawAccX =
        ((int16_t)data[0] << 8) | data[1];

    int16_t rawAccY =
        ((int16_t)data[2] << 8) | data[3];

    int16_t rawAccZ =
        ((int16_t)data[4] << 8) | data[5];

    int16_t rawTemp =
        ((int16_t)data[6] << 8) | data[7];

    int16_t rawGyroX =
        ((int16_t)data[8] << 8) | data[9];

    int16_t rawGyroY =
        ((int16_t)data[10] << 8) | data[11];

    int16_t rawGyroZ =
        ((int16_t)data[12] << 8) | data[13];


    // ±2g
    accX = rawAccX / 16384.0;
    accY = rawAccY / 16384.0;
    accZ = rawAccZ / 16384.0;


    // ±250 deg/s
    gyroX = rawGyroX / 131.0;
    gyroY = rawGyroY / 131.0;
    gyroZ = rawGyroZ / 131.0;


    // Temperature
    temperatureC =
        (rawTemp / 340.0) + 36.53;


    return true;
}


// ============================================================
// BATTERY READ
// ============================================================

void readBattery()
{
    batteryRaw = analogRead(BATTERY_PIN);

    // Two-point calibration
    batteryVoltage =
        CAL_VOLTAGE_1 +
        ((float)(batteryRaw - CAL_RAW_1) *
        (CAL_VOLTAGE_2 - CAL_VOLTAGE_1) /
        (CAL_RAW_2 - CAL_RAW_1));
}


// ============================================================
// MOTOR A
// ============================================================

void motorA(int speed)
{
    speed = constrain(speed, -255, 255);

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


// ============================================================
// MOTOR B
// ============================================================

void motorB(int speed)
{
    speed = constrain(speed, -255, 255);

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


// ============================================================
// STOP MOTORS
// ============================================================

void stopMotors()
{
    motorA(0);
    motorB(0);
}


// ============================================================
// MOVEMENT
// ============================================================

void moveForward(int speed)
{
    motorA(speed);
    motorB(speed);
}


void moveBackward(int speed)
{
    motorA(-speed);
    motorB(-speed);
}


void turnLeft(int speed)
{
    motorA(-speed);
    motorB(speed);
}


void turnRight(int speed)
{
    motorA(speed);
    motorB(-speed);
}


// ============================================================
// SEND STATUS
// ============================================================

void sendStatus()
{
    PiSerial.println(
        "STATUS,"
        "BAT=" + String(batteryVoltage, 2) +
        ",RAW=" + String(batteryRaw) +
        ","
        "AX=" + String(accX, 2) +
        ",AY=" + String(accY, 2) +
        ",AZ=" + String(accZ, 2) +
        ","
        "GX=" + String(gyroX, 2) +
        ",GY=" + String(gyroY, 2) +
        ",GZ=" + String(gyroZ, 2) +
        ","
        "TEMP=" + String(temperatureC, 2) +
        ","
        "ML=" + String(motorLeftSpeed) +
        ",MR=" + String(motorRightSpeed) +
        ","
        "BOOT=" + String(digitalRead(BOOT_PIN))
    );
}


// ============================================================
// PROCESS PI COMMAND
// ============================================================

void processCommand(String command)
{
    command.trim();

    if (command.length() == 0)
    {
        return;
    }


    // --------------------------------------------------------
    // PING
    // --------------------------------------------------------

    if (command == "PING")
    {
        PiSerial.println("PONG");
    }


    // --------------------------------------------------------
    // STATUS
    // --------------------------------------------------------

    else if (command == "STATUS")
    {
        sendStatus();
    }


    // --------------------------------------------------------
    // IMU
    // --------------------------------------------------------

    else if (command == "IMU")
    {
        readMPU6050();

        PiSerial.print("IMU,");
        PiSerial.print("AX=");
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


    // --------------------------------------------------------
    // BATTERY
    // --------------------------------------------------------

    else if (command == "BATTERY")
    {
        readBattery();

        PiSerial.print("BATTERY,RAW=");
        PiSerial.print(batteryRaw);

        PiSerial.print(",V=");
        PiSerial.println(batteryVoltage, 2);
    }


    // --------------------------------------------------------
    // MOTOR STOP
    // --------------------------------------------------------

    else if (command == "STOP")
    {
        stopMotors();

        PiSerial.println("MOTORS_STOPPED");
    }


    // --------------------------------------------------------
    // FORWARD
    // Example: FWD 150
    // --------------------------------------------------------

    else if (command.startsWith("FWD "))
    {
        int speed = command.substring(4).toInt();

        speed = constrain(speed, 0, 255);

        moveForward(speed);

        PiSerial.print("FWD=");
        PiSerial.println(speed);
    }


    // --------------------------------------------------------
    // BACKWARD
    // --------------------------------------------------------

    else if (command.startsWith("BACK "))
    {
        int speed = command.substring(5).toInt();

        speed = constrain(speed, 0, 255);

        moveBackward(speed);

        PiSerial.print("BACK=");
        PiSerial.println(speed);
    }


    // --------------------------------------------------------
    // LEFT
    // --------------------------------------------------------

    else if (command.startsWith("LEFT "))
    {
        int speed = command.substring(5).toInt();

        speed = constrain(speed, 0, 255);

        turnLeft(speed);

        PiSerial.print("LEFT=");
        PiSerial.println(speed);
    }


    // --------------------------------------------------------
    // RIGHT
    // --------------------------------------------------------

    else if (command.startsWith("RIGHT "))
    {
        int speed = command.substring(6).toInt();

        speed = constrain(speed, 0, 255);

        turnRight(speed);

        PiSerial.print("RIGHT=");
        PiSerial.println(speed);
    }


    // --------------------------------------------------------
    // SPEED
    // Example:
    // SPEED 120 130
    // --------------------------------------------------------

    else if (command.startsWith("SPEED "))
    {
        String values = command.substring(6);

        int separator = values.indexOf(' ');

        if (separator > 0)
        {
            int left =
                values.substring(0, separator).toInt();

            int right =
                values.substring(separator + 1).toInt();

            motorA(left);
            motorB(right);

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


    // --------------------------------------------------------
    // REMOTE BOOT
    //
    // Pi sends:
    // BOOT
    //
    // Then Pi pulls GPIO9 LOW.
    //
    // ESP waits for GPIO9 LOW and restarts.
    // ESP32 ROM bootloader then starts.
    // --------------------------------------------------------

    else if (command == "BOOT")
    {
        stopMotors();

        PiSerial.println("BOOT_READY");

        Serial.println("Waiting for GPIO9 LOW...");

        unsigned long startTime = millis();

        while (millis() - startTime < 5000)
        {
            if (digitalRead(BOOT_PIN) == LOW)
            {
                PiSerial.println("BOOTING");

                delay(100);

                ESP.restart();
            }

            delay(10);
        }

        PiSerial.println("BOOT_TIMEOUT");
    }


    // --------------------------------------------------------
    // UNKNOWN COMMAND
    // --------------------------------------------------------

    else
    {
        PiSerial.print("ERROR,UNKNOWN_COMMAND=");
        PiSerial.println(command);
    }
}


// ============================================================
// SETUP
// ============================================================

void setup()
{
    // --------------------------------------------------------
    // USB SERIAL
    // --------------------------------------------------------

    Serial.begin(115200);

    delay(1000);


    // --------------------------------------------------------
    // MOTOR PINS
    // --------------------------------------------------------

    pinMode(PWMA, OUTPUT);
    pinMode(AN1, OUTPUT);
    pinMode(AN2, OUTPUT);

    pinMode(STBY, OUTPUT);

    pinMode(PWMB, OUTPUT);
    pinMode(BIN1, OUTPUT);
    pinMode(BIN2, OUTPUT);


    // Enable motor driver
    digitalWrite(STBY, HIGH);

    stopMotors();


    // --------------------------------------------------------
    // BOOT PIN
    // --------------------------------------------------------

    // GPIO9 is externally controlled by Raspberry Pi.
    // ESP32 only reads it.

    pinMode(BOOT_PIN, INPUT_PULLUP);


    // --------------------------------------------------------
    // I2C
    // --------------------------------------------------------

    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(400000);


    // --------------------------------------------------------
    // MPU6050
    // --------------------------------------------------------

    initMPU6050();


    // --------------------------------------------------------
    // BATTERY ADC
    // --------------------------------------------------------

    analogReadResolution(12);

    analogSetPinAttenuation(
        BATTERY_PIN,
        ADC_11db
    );


    // --------------------------------------------------------
    // PI UART
    // --------------------------------------------------------

    PiSerial.begin(
        115200,
        SERIAL_8N1,
        PI_UART_RX,
        PI_UART_TX
    );


    // --------------------------------------------------------
    // INITIAL SENSOR READ
    // --------------------------------------------------------

    readMPU6050();
    readBattery();


    // --------------------------------------------------------
    // STARTUP MESSAGE
    // --------------------------------------------------------

    PiSerial.println();
    PiSerial.println("================================");
    PiSerial.println("RASBOT ESP32-C3 ONLINE");
    PiSerial.println("================================");

    PiSerial.println("UART=115200");
    PiSerial.println("RX=GPIO20");
    PiSerial.println("TX=GPIO21");
    PiSerial.println("BOOT=GPIO9");

    PiSerial.println("MPU6050=READY");
    PiSerial.println("BATTERY=READY");
    PiSerial.println("MOTORS=READY");

    PiSerial.println("READY");


    Serial.println("RasBot ESP32-C3 ONLINE");
}


// ============================================================
// LOOP
// ============================================================

void loop()
{
    // --------------------------------------------------------
    // RECEIVE COMMANDS FROM PI
    // --------------------------------------------------------

    if (PiSerial.available())
    {
        String command =
            PiSerial.readStringUntil('\n');

        processCommand(command);
    }


    // --------------------------------------------------------
    // UPDATE IMU
    // --------------------------------------------------------

    if (millis() - lastIMU >= 50)
    {
        lastIMU = millis();

        readMPU6050();
    }


    // --------------------------------------------------------
    // UPDATE BATTERY
    // --------------------------------------------------------

    if (millis() - lastBattery >= 500)
    {
        lastBattery = millis();

        readBattery();
    }


    // --------------------------------------------------------
    // TELEMETRY
    // Every 500 ms
    // --------------------------------------------------------

    if (millis() - lastTelemetry >= 500)
    {
        lastTelemetry = millis();

        PiSerial.print("TEL,");

        PiSerial.print("BAT=");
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