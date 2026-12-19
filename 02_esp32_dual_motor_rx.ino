#include <SPI.h>
#include <LoRa.h>

/*
 * ESP32 + SX1278 LoRa Receiver with Dual H-Bridge Motor Control & Failsafe
 * ------------------------------------------------------------------------
 * Requires: sandeepmistry/LoRa library
 *
 * Compatible with dual DC motor drivers (e.g., DRV8833 / TB6612FNG):
 *   Motor A (Drive):    IN1 -> GPIO 25, IN2 -> GPIO 27
 *   Motor B (Steering): IN3 -> GPIO 32, IN4 -> GPIO 33
 *
 * Safety:
 *   - Validates packet magic header and CRC-16 before actuating motors
 *   - Watchdog timeout stops both motors if signal is lost for > 500 ms
 */

const int PIN_LORA_SS   = 5;
const int PIN_LORA_RST  = 14;
const int PIN_LORA_DIO0 = 26;

const int PIN_M1_A = 25;
const int PIN_M1_B = 27;
const int PIN_M2_A = 32;
const int PIN_M2_B = 33;

const long LORA_FREQ_HZ = 433E6;
const unsigned long FAILSAFE_TIMEOUT_MS = 500;

typedef struct __attribute__((packed)) {
    uint16_t magic;
    uint16_t seq;
    int16_t  throttle;
    int16_t  steering;
    uint16_t crc16;
} ControlPacket;

unsigned long lastValidPacketMs = 0;
bool failsafeActive = true;

uint16_t computeCrc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 1) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
        }
    }
    return crc;
}

void driveMotor(int pinA, int pinB, int16_t cmd) {
    int pwm = constrain(map(abs(cmd), 0, 1000, 0, 255), 0, 255);
    if (cmd > 0) {
        analogWrite(pinA, pwm);
        analogWrite(pinB, 0);
    } else if (cmd < 0) {
        analogWrite(pinA, 0);
        analogWrite(pinB, pwm);
    } else {
        analogWrite(pinA, 0);
        analogWrite(pinB, 0);
    }
}

void stopAllMotors() {
    driveMotor(PIN_M1_A, PIN_M1_B, 0);
    driveMotor(PIN_M2_A, PIN_M2_B, 0);
}

void setup() {
    Serial.begin(115200);
    pinMode(PIN_M1_A, OUTPUT);
    pinMode(PIN_M1_B, OUTPUT);
    pinMode(PIN_M2_A, OUTPUT);
    pinMode(PIN_M2_B, OUTPUT);
    stopAllMotors();

    LoRa.setPins(PIN_LORA_SS, PIN_LORA_RST, PIN_LORA_DIO0);
    if (!LoRa.begin(LORA_FREQ_HZ)) {
        Serial.println("LoRa init failed.");
        while (true) {
            delay(1000);
        }
    }

    LoRa.setSpreadingFactor(7);
    LoRa.setSignalBandwidth(125E3);
    LoRa.setCodingRate4(5);
    Serial.println("LoRa RX motor node ready.");
}

void loop() {
    int packetSize = LoRa.parsePacket();
    if (packetSize == (int)sizeof(ControlPacket)) {
        ControlPacket pkt;
        uint8_t *raw = (uint8_t *)&pkt;
        for (int i = 0; i < packetSize; i++) {
            raw[i] = LoRa.read();
        }

        uint16_t calcCrc = computeCrc16(raw, sizeof(pkt) - sizeof(pkt.crc16));
        if (pkt.magic == 0xA55A && pkt.crc16 == calcCrc) {
            lastValidPacketMs = millis();
            failsafeActive = false;
            driveMotor(PIN_M1_A, PIN_M1_B, pkt.throttle);
            driveMotor(PIN_M2_A, PIN_M2_B, pkt.steering);
        }
    }

    if (!failsafeActive && (millis() - lastValidPacketMs > FAILSAFE_TIMEOUT_MS)) {
        failsafeActive = true;
        stopAllMotors();
        Serial.println("Failsafe triggered: link lost, motors stopped.");
    }
}
