#include <stdio.h>
#include <stdbool.h>

/*
 * Finite State Machine (FSM) for an Industrial Conveyor Cell
 * ----------------------------------------------------------
 * States:
 *   IDLE           - Waiting for start command
 *   RUNNING        - Moving parts along the belt
 *   BATCH_COMPLETE - Target count reached, awaiting reset
 *   FAULT_ESTOP    - Emergency stop active
 *   FAULT_JAM      - Sensor blocked too long (jam condition)
 */

typedef enum {
    STATE_IDLE = 0,
    STATE_RUNNING,
    STATE_BATCH_COMPLETE,
    STATE_FAULT_ESTOP,
    STATE_FAULT_JAM
} ConveyorState;

typedef struct {
    bool start_btn;
    bool reset_btn;
    bool e_stop_active;
    bool part_sensor_high;
} CellInputs;

typedef struct {
    ConveyorState state;
    int part_count;
    int target_batch;
    int sensor_high_ticks;
    int jam_threshold_ticks;
    bool prev_sensor_high;
    bool motor_on;
    bool alarm_lamp;
} ConveyorCell;

static const char *state_name(ConveyorState s) {
    switch (s) {
        case STATE_IDLE:           return "IDLE";
        case STATE_RUNNING:        return "RUNNING";
        case STATE_BATCH_COMPLETE: return "BATCH_COMPLETE";
        case STATE_FAULT_ESTOP:    return "FAULT_ESTOP";
        case STATE_FAULT_JAM:      return "FAULT_JAM";
        default:                   return "UNKNOWN";
    }
}

static void cell_step(ConveyorCell *cell, CellInputs in) {
    /* Highest priority: Emergency Stop */
    if (in.e_stop_active) {
        cell->state = STATE_FAULT_ESTOP;
        cell->motor_on = false;
        cell->alarm_lamp = true;
        cell->prev_sensor_high = in.part_sensor_high;
        return;
    }

    bool rising_edge = in.part_sensor_high && !cell->prev_sensor_high;

    switch (cell->state) {
        case STATE_IDLE:
            cell->motor_on = false;
            cell->alarm_lamp = false;
            if (in.start_btn) {
                cell->state = STATE_RUNNING;
            }
            break;

        case STATE_RUNNING:
            cell->motor_on = true;
            cell->alarm_lamp = false;

            if (rising_edge) {
                cell->part_count++;
            }

            if (in.part_sensor_high) {
                cell->sensor_high_ticks++;
                if (cell->sensor_high_ticks >= cell->jam_threshold_ticks) {
                    cell->state = STATE_FAULT_JAM;
                    cell->motor_on = false;
                    cell->alarm_lamp = true;
                    break;
                }
            } else {
                cell->sensor_high_ticks = 0;
            }

            if (cell->part_count >= cell->target_batch) {
                cell->state = STATE_BATCH_COMPLETE;
                cell->motor_on = false;
            }
            break;

        case STATE_BATCH_COMPLETE:
            cell->motor_on = false;
            cell->alarm_lamp = false;
            if (in.reset_btn) {
                cell->part_count = 0;
                cell->sensor_high_ticks = 0;
                cell->state = STATE_IDLE;
            }
            break;

        case STATE_FAULT_ESTOP:
        case STATE_FAULT_JAM:
            cell->motor_on = false;
            cell->alarm_lamp = true;
            if (in.reset_btn && !in.part_sensor_high) {
                cell->sensor_high_ticks = 0;
                cell->state = STATE_IDLE;
            }
            break;
    }

    cell->prev_sensor_high = in.part_sensor_high;
}

int main(void) {
    ConveyorCell cell = {
        .state = STATE_IDLE,
        .part_count = 0,
        .target_batch = 3,
        .sensor_high_ticks = 0,
        .jam_threshold_ticks = 3,
        .prev_sensor_high = false,
        .motor_on = false,
        .alarm_lamp = false
    };

    /* Scripted scenario of PLC scan cycles */
    CellInputs scenario[] = {
        { false, false, false, false }, /* IDLE */
        { true,  false, false, false }, /* Start pressed -> RUNNING */
        { false, false, false, true  }, /* Part 1 arrives */
        { false, false, false, false }, /* Part 1 clears */
        { false, false, false, true  }, /* Part 2 arrives */
        { false, false, false, true  }, /* Part 2 stuck (tick 2) */
        { false, false, false, true  }, /* Part 2 stuck (tick 3) -> FAULT_JAM */
        { false, true,  false, false }, /* Jam cleared + reset -> IDLE */
        { true,  false, false, false }, /* Restart -> RUNNING */
        { false, false, false, true  }, /* Part 3 arrives -> BATCH_COMPLETE */
        { false, true,  false, false }  /* Reset for next batch -> IDLE */
    };

    int n = (int)(sizeof(scenario) / sizeof(scenario[0]));
    for (int i = 0; i < n; i++) {
        cell_step(&cell, scenario[i]);
        printf("Tick %2d | State: %-14s | Count: %d/%d | Motor: %-3s | Alarm: %-3s\n",
               i,
               state_name(cell.state),
               cell.part_count,
               cell.target_batch,
               cell.motor_on ? "ON" : "OFF",
               cell.alarm_lamp ? "ON" : "OFF");
    }

    return 0;
}
