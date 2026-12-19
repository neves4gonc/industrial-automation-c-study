/*
 * Arduino Uno + A4988 Stepper Position Indexer
 * --------------------------------------------
 * Hardware:
 *   - A4988 STEP -> D3, DIR -> D2, ENABLE -> D4 (active LOW)
 *   - Home limit switch -> D7 (INPUT_PULLUP, active LOW)
 *
 * Serial Commands (115200 baud, newline terminated):
 *   HOME          -> Moves until limit switch triggers and zeros position
 *   POS <steps>   -> Moves to target step position (e.g., POS 800)
 *   STOP          -> Disables driver output immediately
 */

const uint8_t PIN_DIR = 2;
const uint8_t PIN_STEP = 3;
const uint8_t PIN_ENABLE = 4;
const uint8_t PIN_HOME_SW = 7;

const unsigned long MIN_PULSE_US = 650;
const unsigned long MAX_PULSE_US = 1800;

long currentPosition = 0;

void pulseStep(unsigned long delayUs) {
    digitalWrite(PIN_STEP, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_STEP, LOW);
    delayMicroseconds(delayUs);
}

void homeAxis() {
    Serial.println("Homing...");
    digitalWrite(PIN_ENABLE, LOW);
    digitalWrite(PIN_DIR, LOW);

    while (digitalRead(PIN_HOME_SW) == HIGH) {
        pulseStep(1400);
    }

    currentPosition = 0;
    Serial.println("Homed. Position = 0");
}

void moveToPosition(long target) {
    long delta = target - currentPosition;
    if (delta == 0) {
        Serial.println("Already at target.");
        return;
    }

    bool forward = (delta > 0);
    long totalSteps = labs(delta);
    long rampSteps = min(totalSteps / 4, 200L);

    digitalWrite(PIN_ENABLE, LOW);
    digitalWrite(PIN_DIR, forward ? HIGH : LOW);

    for (long i = 0; i < totalSteps; i++) {
        unsigned long delayUs = MIN_PULSE_US;
        if (rampSteps > 0) {
            if (i < rampSteps) {
                delayUs = map(i, 0, rampSteps, MAX_PULSE_US, MIN_PULSE_US);
            } else if (i > totalSteps - rampSteps) {
                delayUs = map(totalSteps - i, 0, rampSteps, MAX_PULSE_US, MIN_PULSE_US);
            }
        }
        pulseStep(delayUs);
    }

    currentPosition = target;
    Serial.print("Reached position: ");
    Serial.println(currentPosition);
}

void setup() {
    Serial.begin(115200);
    pinMode(PIN_DIR, OUTPUT);
    pinMode(PIN_STEP, OUTPUT);
    pinMode(PIN_ENABLE, OUTPUT);
    pinMode(PIN_HOME_SW, INPUT_PULLUP);

    digitalWrite(PIN_ENABLE, LOW);
    Serial.println("Indexer ready. Commands: HOME | POS <steps> | STOP");
}

void loop() {
    if (!Serial.available()) {
        return;
    }

    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toUpperCase();

    if (cmd == "HOME") {
        homeAxis();
    } else if (cmd.startsWith("POS ")) {
        long target = cmd.substring(4).toInt();
        moveToPosition(target);
    } else if (cmd == "STOP") {
        digitalWrite(PIN_ENABLE, HIGH);
        Serial.println("Driver disabled (STOP).");
    } else if (cmd.length() > 0) {
        Serial.println("Unknown command.");
    }
}
