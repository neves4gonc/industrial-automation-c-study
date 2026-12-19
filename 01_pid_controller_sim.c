#include <stdio.h>

/*
 * Discrete PID Controller Simulation (Industrial Temperature Loop)
 * -----------------------------------------------------------------
 * Demonstrates:
 *   - Proportional, Integral, and Derivative terms with fixed dt
 *   - Output clamping (0% to 100% heater duty cycle)
 *   - Conditional integration (anti-windup)
 *   - First-order thermal plant model
 */

typedef struct {
    double kp;
    double ki;
    double kd;
    double integral;
    double prev_error;
    double out_min;
    double out_max;
} PIDController;

static void pid_init(PIDController *pid, double kp, double ki, double kd, double out_min, double out_max) {
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral = 0.0;
    pid->prev_error = 0.0;
    pid->out_min = out_min;
    pid->out_max = out_max;
}

static double pid_compute(PIDController *pid, double setpoint, double measured, double dt) {
    double error = setpoint - measured;
    double derivative = (error - pid->prev_error) / dt;

    double candidate_integral = pid->integral + error * dt;
    double output = (pid->kp * error) + (pid->ki * candidate_integral) + (pid->kd * derivative);

    /* Output clamping with simple anti-windup */
    if (output > pid->out_max) {
        output = pid->out_max;
    } else if (output < pid->out_min) {
        output = pid->out_min;
    } else {
        pid->integral = candidate_integral;
    }

    pid->prev_error = error;
    return output;
}

int main(void) {
    PIDController heater_pid;
    pid_init(&heater_pid, 2.8, 0.35, 0.9, 0.0, 100.0);

    const double dt = 0.5;          /* 500 ms sample period */
    const double ambient_c = 22.0;  /* Ambient room temperature */
    const double setpoint_c = 75.0; /* Target oven temperature */
    double temp_c = ambient_c;

    printf("time_s,setpoint_c,temp_c,output_pct\n");

    for (int step = 0; step <= 60; step++) {
        double t = step * dt;
        double duty_pct = pid_compute(&heater_pid, setpoint_c, temp_c, dt);

        printf("%.1f,%.2f,%.2f,%.2f\n", t, setpoint_c, temp_c, duty_pct);

        /* First-order thermal model: heating power minus cooling loss */
        double heating = 0.14 * duty_pct;
        double cooling = 0.06 * (temp_c - ambient_c);
        temp_c += (heating - cooling) * dt;
    }

    return 0;
}
