#include <stdio.h>
#include <stdint.h>
#include <stddef.h>

/*
 * Modbus RTU CRC-16 Calculator & Fixed-Size Ring Buffer Logger
 * ------------------------------------------------------------
 * Common building blocks in industrial telemetry and fieldbus diagnostics.
 */

#define BUFFER_CAP 8

typedef struct {
    float values[BUFFER_CAP];
    size_t head;
    size_t count;
} RingBuffer;

static uint16_t modbus_crc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i];
        for (int bit = 0; bit < 8; bit++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

static void rb_push(RingBuffer *rb, float sample) {
    rb->values[rb->head] = sample;
    rb->head = (rb->head + 1) % BUFFER_CAP;
    if (rb->count < BUFFER_CAP) {
        rb->count++;
    }
}

static void rb_stats(const RingBuffer *rb, float *min_out, float *max_out, float *avg_out) {
    if (rb->count == 0) {
        *min_out = *max_out = *avg_out = 0.0f;
        return;
    }

    float min_v = rb->values[0];
    float max_v = rb->values[0];
    float sum = 0.0f;

    for (size_t i = 0; i < rb->count; i++) {
        float v = rb->values[i];
        if (v < min_v) min_v = v;
        if (v > max_v) max_v = v;
        sum += v;
    }

    *min_out = min_v;
    *max_out = max_v;
    *avg_out = sum / (float)rb->count;
}

int main(void) {
    /* Example Modbus RTU Read Holding Registers frame (Slave 1, Func 0x03, Reg 0x0000, Qty 2) */
    uint8_t frame[] = { 0x01, 0x03, 0x00, 0x00, 0x00, 0x02 };
    uint16_t crc = modbus_crc16(frame, sizeof(frame));
    printf("Modbus frame CRC-16: 0x%04X (Lo: 0x%02X, Hi: 0x%02X)\n",
           crc, (uint8_t)(crc & 0xFF), (uint8_t)((crc >> 8) & 0xFF));

    RingBuffer temp_log = { .head = 0, .count = 0 };
    float samples[] = { 24.1f, 24.4f, 24.9f, 25.3f, 26.0f, 25.8f, 26.5f, 27.1f, 26.9f, 27.4f };

    for (size_t i = 0; i < sizeof(samples) / sizeof(samples[0]); i++) {
        rb_push(&temp_log, samples[i]);
    }

    float min_v, max_v, avg_v;
    rb_stats(&temp_log, &min_v, &max_v, &avg_v);
    printf("Ring buffer (%zu samples) -> min: %.2f C | max: %.2f C | avg: %.2f C\n",
           temp_log.count, min_v, max_v, avg_v);

    return 0;
}
