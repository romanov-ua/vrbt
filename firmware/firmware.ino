#include <ESP8266WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include "ICM45686.h"
#include <math.h>

constexpr const char* WIFI_SSID     = "-";
constexpr const char* WIFI_PASSWORD = "-";
constexpr const char* SERVER_IP     = "192.168.3.25";
constexpr uint16_t    SERVER_PORT   = 6969;
constexpr uint8_t     TRACKER_ID    = 5;

constexpr int   I2C_SDA = 4;
constexpr int   I2C_SCL = 5;
constexpr int   IMU_ADDR = 1;
constexpr int   ACCEL_RANGE_G = 16;
constexpr int   GYRO_RANGE_DPS = 2000;
constexpr int   IMU_RATE_HZ = 200;
constexpr float ACCEL_LSB = 32768.0f / ACCEL_RANGE_G;
constexpr float GYRO_LSB  = 32768.0f / GYRO_RANGE_DPS;

constexpr float MAHONY_KP = 2.0f;
constexpr float MAHONY_KI = 0.005f;

class MahonyFilter {
public:
    float qw = 1.0f, qx = 0.0f, qy = 0.0f, qz = 0.0f;

    void update(float gx, float gy, float gz,
                float ax, float ay, float az,
                float dt) {

        float aNorm = sqrtf(ax*ax + ay*ay + az*az);
        if (aNorm > 0.001f) {
            ax /= aNorm; ay /= aNorm; az /= aNorm;

            float vx = 2.0f * (qx*qz - qw*qy);
            float vy = 2.0f * (qw*qx + qy*qz);
            float vz = qw*qw - qx*qx - qy*qy + qz*qz;

            float ex = ay*vz - az*vy;
            float ey = az*vx - ax*vz;
            float ez = ax*vy - ay*vx;

            if (MAHONY_KI > 0.0f) {
                ibx_ += MAHONY_KI * ex * dt;
                iby_ += MAHONY_KI * ey * dt;
                ibz_ += MAHONY_KI * ez * dt;
                gx += ibx_;
                gy += iby_;
                gz += ibz_;
            }

            gx += MAHONY_KP * ex;
            gy += MAHONY_KP * ey;
            gz += MAHONY_KP * ez;
        }

        gx *= 0.5f * dt; gy *= 0.5f * dt; gz *= 0.5f * dt;
        float qa = qw, qb = qx, qc = qy;
        qw += -qb*gx - qc*gy - qz*gz;
        qx +=  qa*gx + qc*gz - qz*gy;
        qy +=  qa*gy - qb*gz + qz*gx;
        qz +=  qa*gz + qb*gy - qc*gx;

        float n = sqrtf(qw*qw + qx*qx + qy*qy + qz*qz);
        if (n > 0.001f) {
            qw /= n; qx /= n; qy /= n; qz /= n;
        }
    }

    void reset() {
        qw = 1.0f; qx = qy = qz = 0.0f;
        ibx_ = iby_ = ibz_ = 0.0f;
    }

private:
    float ibx_ = 0.0f, iby_ = 0.0f, ibz_ = 0.0f;
};

class LedBlinker {
public:
    void begin() {
        pinMode(LED_BUILTIN, OUTPUT);
        digitalWrite(LED_BUILTIN, HIGH);
    }

    void tick() {
        uint32_t now = millis();
        if (!on_ && (now - last_) >= INTERVAL_MS) {
            digitalWrite(LED_BUILTIN, LOW);
            on_   = true;
            last_ = now;
        } else if (on_ && (now - last_) >= DURATION_MS) {
            digitalWrite(LED_BUILTIN, HIGH);
            on_ = false;
        }
    }

private:
    static constexpr uint32_t INTERVAL_MS = 5000;
    static constexpr uint32_t DURATION_MS = 80;
    bool      on_   = false;
    uint32_t  last_ = 0;
};

class Imu {
public:
    bool begin() {
        Wire.begin(I2C_SDA, I2C_SCL);
        Wire.setClock(400000);

        if (sensor_.begin() != 0) {
            Serial.println("[IMU] init failed");
            return false;
        }
        sensor_.startAccel(IMU_RATE_HZ, ACCEL_RANGE_G);
        sensor_.startGyro(IMU_RATE_HZ, GYRO_RANGE_DPS);
        delay(100);
        return true;
    }

    bool read(float& gx, float& gy, float& gz,
              float& ax, float& ay, float& az) {
        inv_imu_sensor_data_t d;
        if (sensor_.getDataFromRegisters(d) != 0) return false;

        ax = d.accel_data[0] / ACCEL_LSB;
        ay = d.accel_data[1] / ACCEL_LSB;
        az = d.accel_data[2] / ACCEL_LSB;

        constexpr float DEG2RAD = M_PI / 180.0f;
        gx = (d.gyro_data[0] / GYRO_LSB - bias_x_) * DEG2RAD;
        gy = (d.gyro_data[1] / GYRO_LSB - bias_y_) * DEG2RAD;
        gz = (d.gyro_data[2] / GYRO_LSB - bias_z_) * DEG2RAD;
        return true;
    }

    void calibrateGyro(uint16_t samples = 500) {
        Serial.println("[IMU] gyro calibration: keep still 5s...");
        float sx = 0, sy = 0, sz = 0;
        uint16_t got = 0;
        inv_imu_sensor_data_t d;
        for (uint16_t i = 0; i < samples; ++i) {
            if (sensor_.getDataFromRegisters(d) == 0) {
                sx += d.gyro_data[0] / GYRO_LSB;
                sy += d.gyro_data[1] / GYRO_LSB;
                sz += d.gyro_data[2] / GYRO_LSB;
                got++;
            }
            delay(10);
        }
        if (got > 0) {
            bias_x_ = sx / got;
            bias_y_ = sy / got;
            bias_z_ = sz / got;
        }
        Serial.printf("[IMU] gyro bias: %.3f %.3f %.3f dps\n",
                      bias_x_, bias_y_, bias_z_);
    }

private:
    ICM456xx sensor_{Wire, IMU_ADDR};
    float    bias_x_ = 0, bias_y_ = 0, bias_z_ = 0;
};

class UdpSender {
public:
    void begin() {
        udp_.begin(0);
    }

    void sendRotation(float qw, float qx, float qy, float qz) {

        uint8_t pkt[21];
        pkt[0] = 0x56;
        pkt[1] = TRACKER_ID;
        pkt[2] = 0x01;
        pkt[3] = 0;
        memcpy(pkt + 4,  &qw, 4);
        memcpy(pkt + 8,  &qx, 4);
        memcpy(pkt + 12, &qy, 4);
        memcpy(pkt + 16, &qz, 4);

        udp_.beginPacket(SERVER_IP, SERVER_PORT);
        udp_.write(pkt, sizeof(pkt));
        udp_.endPacket();
    }

private:
    WiFiUDP udp_;
};

Imu          imu;
MahonyFilter filter;
UdpSender    udpSender;
LedBlinker   led;

uint32_t lastImuMicros  = 0;
uint32_t lastSendMicros = 0;
constexpr uint32_t SEND_INTERVAL_US = 1000000UL / 100;

void connectWifi() {
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    Serial.printf("[WiFi] connecting to %s", WIFI_SSID);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED) {
        delay(250);
        Serial.print(".");
        led.tick();
        if (millis() - t0 > 30000) {
            Serial.println("\n[WiFi] timeout, restarting...");
            ESP.restart();
        }
    }
    Serial.printf("\n[WiFi] connected, IP=%s -> server=%s:%u\n",
                  WiFi.localIP().toString().c_str(),
                  SERVER_IP, SERVER_PORT);
}

void setup() {
    Serial.begin(115200);
    delay(100);
    Serial.printf("\n\n=== VRBT Tracker v2  ID=%u ===\n", TRACKER_ID);

    led.begin();

    if (!imu.begin()) {
        Serial.println("[FATAL] IMU init failed");
        while (true) { led.tick(); delay(100); }
    }
    imu.calibrateGyro();

    connectWifi();
    udpSender.begin();

    lastImuMicros = micros();
    Serial.println("[OK] running");
}

void loop() {
    led.tick();

    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("[WiFi] lost, reconnecting...");
        WiFi.reconnect();
        delay(500);
        return;
    }

    uint32_t now = micros();
    float dt = (now - lastImuMicros) * 1e-6f;
    lastImuMicros = now;
    if (dt <= 0 || dt > 0.5f) dt = 1.0f / IMU_RATE_HZ;

    float gx, gy, gz, ax, ay, az;
    if (imu.read(gx, gy, gz, ax, ay, az)) {
        filter.update(gx, gy, gz, ax, ay, az, dt);
    }

    if (now - lastSendMicros >= SEND_INTERVAL_US) {
        lastSendMicros = now;
        udpSender.sendRotation(filter.qw, filter.qx, filter.qy, filter.qz);
    }

    static uint32_t lastDbg = 0;
    if (millis() - lastDbg > 1000) {
        lastDbg = millis();
        Serial.printf("Q: %+.3f %+.3f %+.3f %+.3f\n",
                      filter.qw, filter.qx, filter.qy, filter.qz);
    }
}
