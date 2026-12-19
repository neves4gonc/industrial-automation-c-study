#include <SPI.h>
#include <LoRa.h>

/*
 * ESP32 + SX1278 LoRa Control & Telemetry Transmitter
 * ---------------------------------------------------
 * Requires: sandeepmistry/LoRa library
 *
 * Typical ESP32 VSPI -> SX1278 wiring:
 *   SCK  -> GPIO 18
 *   MISO -> GPIO 19
 *   MOSI -> GPIO 23
 *   NSS  -> GPIO 5
 *   RST  -> GPIO 14
 *   DIO0 -> GPIO 26
 *
 * Reads two analog inputs (throttle & steering joysticks) and sends a
 * compact binary packet protected by a CRC-16 checksum at 20 Hz.
 */

const int PIN_LORA_SS   = 5;
const int PIN_LORA_RST  = 14;
const int PIN_LORA_DIO0 = 26;

const int PIN_ADC_THROTTLE = 34;
const int PIN_ADC_STEERING = 35;

const long LORA_FREQ_HZ = 433E6; /* Use 433E6 for SX1278 (verify local regulations) */
const unsigned long TX_INTERVAL_MS = 50;

typedef struct __attribute__((packed)) {
    uint16_t magic;      /* 0xA55A frame identifier */
    uint16_t seq;        /* Rolling sequence counter */
    int16_t  throttle;   /* -1000 to +1000 */
    int16_t  steering;   /* -1000 to +1000 */
    uint16_t crc16;      /* CRC over preceding bytes */
} ControlPacket;

uint16_t seqCounter = 0;
unsigned long lastTxMs = 0;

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

int16_t readCenteredAxis(int pin) {
    int raw = analogRead(pin); /* 0..4095 on ESP32 */
    int16_t mapped = map(raw, 0, 4095, -1000, 1000);
    if (abs(mapped) < 40) {
        return 0; /* Deadzone */
    }
    return mapped;
}

void setup() {
    Serial.begin(115200);
    LoRa.setPins(PIN_LORA_SS, PIN_LORA_RST, PIN_LORA_DIO0);

    if (!LoRa.begin(LORA_FREQ_HZ)) {
        Serial.println("LoRa init failed. Check wiring.");
        while (true) {
            delay(1000);
        }
    }

    LoRa.setSpreadingFactor(7);
    LoRa.setSignalBandwidth(125E3);
    LoRa.setCodingRate4(5);
    Serial.println("LoRa TX node ready.");
}

void loop() {
    unsigned long now = millis();
    if (now - lastTxMs < TX_INTERVAL_MS) {
        return;
    }
    lastTxMs = now;

    ControlPacket pkt;
    pkt.magic = 0xA55A;
    pkt.seq = seqCounter++;
    pkt.throttle = readCenteredAxis(PIN_ADC_THROTTLE);
    pkt.steering = readCenteredAxis(PIN_ADC_STEERING);
    pkt.crc16 = computeCrc16((const uint8_t *)&pkt, sizeof(pkt) - sizeof(pkt.crc16));

    LoRa.beginPacket();
    LoRa.write((const uint8_t *)&pkt, sizeof(pkt));
    LoRa.endPacket(true); /* Async send */
}
