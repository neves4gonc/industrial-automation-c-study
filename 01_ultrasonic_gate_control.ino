#include <Servo.h>

/*
 * Arduino Uno - Automated Ultrasonic Barrier Gate
 * -----------------------------------------------
 * Hardware:
 *   - HC-SR04 Ultrasonic Sensor (TRIG -> D9, ECHO -> D10)
 *   - Micro Servo Motor (Signal -> D6)
 *   - Status LEDs (Green -> D4, Red -> D5)
 *
 * Features:
 *   - Non-blocking millis() state machine
 *   - 5-sample median filter to reject noisy echo readings
 *   - Hold-open timeout before closing the gate
 */

const uint8_t PIN_TRIG = 9;
const uint8_t PIN_ECHO = 10;
const uint8_t PIN_SERVO = 6;
const uint8_t PIN_LED_OPEN = 4;
const uint8_t PIN_LED_CLOSED = 5;

const float OPEN_THRESHOLD_CM = 20.0f;
const unsigned long SAMPLE_INTERVAL_MS = 120;
const unsigned long HOLD_OPEN_MS = 3000;

const int ANGLE_CLOSED = 0;
const int ANGLE_OPEN = 90;

enum GateState {
    GATE_CLOSED,
    GATE_OPEN
};

Servo gateServo;
GateState state = GATE_CLOSED;
unsigned long lastSampleMs = 0;
unsigned long lastTriggerMs = 0;

float measureDistanceCm() {
    digitalWrite(PIN_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_TRIG, LOW);

    unsigned long duration = pulseIn(PIN_ECHO, HIGH, 30000UL);
    if (duration == 0) {
        return 999.0f; /* No echo / out of range */
    }
    return (duration * 0.0343f) / 2.0f;
}

float filteredDistanceCm() {
    float buf[5];
    for (int i = 0; i < 5; i++) {
        buf[i] = measureDistanceCm();
        delay(5);
    }

    /* Insertion sort for median */
    for (int i = 1; i < 5; i++) {
        float key = buf[i];
        int j = i - 1;
        while (j >= 0 && buf[j] > key) {
            buf[j + 1] = buf[j];
            j--;
        }
        buf[j + 1] = key;
    }
    return buf[2];
}

void setGateOpen(bool open) {
    gateServo.write(open ? ANGLE_OPEN : ANGLE_CLOSED);
    digitalWrite(PIN_LED_OPEN, open ? HIGH : LOW);
    digitalWrite(PIN_LED_CLOSED, open ? LOW : HIGH);
}

void setup() {
    Serial.begin(115200);
    pinMode(PIN_TRIG, OUTPUT);
    pinMode(PIN_ECHO, INPUT);
    pinMode(PIN_LED_OPEN, OUTPUT);
    pinMode(PIN_LED_CLOSED, OUTPUT);

    gateServo.attach(PIN_SERVO);
    setGateOpen(false);
    Serial.println("Gate controller ready.");
}

void loop() {
    unsigned long now = millis();
    if (now - lastSampleMs < SAMPLE_INTERVAL_MS) {
        return;
    }
    lastSampleMs = now;

    float dist = filteredDistanceCm();
    bool objectDetected = (dist <= OPEN_THRESHOLD_CM);

    switch (state) {
        case GATE_CLOSED:
            if (objectDetected) {
                state = GATE_OPEN;
                lastTriggerMs = now;
                setGateOpen(true);
                Serial.print("Object at ");
                Serial.print(dist, 1);
                Serial.println(" cm -> GATE OPEN");
            }
            break;

        case GATE_OPEN:
            if (objectDetected) {
                lastTriggerMs = now; /* Keep resetting timer while blocked */
            } else if (now - lastTriggerMs >= HOLD_OPEN_MS) {
                state = GATE_CLOSED;
                setGateOpen(false);
                Serial.println("Timeout elapsed -> GATE CLOSED");
            }
            break;
    }
}
