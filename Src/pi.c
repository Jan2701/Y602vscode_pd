#include "pi.h"

// Ogólna postać 2P2Z:
// u[k] = b0e[k] + b1e[k−1] + b2e[k−2] + a1u[k−1] + a2u[k−2]
// Porównując z PI:
// u[k] = (Kp+KiTs)e[k] − Kpe[k−1] + u[k−1]u[k]
// otrzymujemy następujące współczynniki:
// b0 = Kp + KiTs
// b1 = −Kp 
// b2 = 0
// a1 = 1 
// a2 = 0  

void PI_Init(PI_t *pi)
{
    pi->integral = 0.0f;
    pi->meas_filt = 0.0f;
    pi->filt_init = 0;
}

float PI_Update(PI_t *pi, float setpoint, float measurement)
{
    // --- filtracja pomiaru: y[k] = y[k-1] + alpha * (x[k] - y[k-1]) ---
    if (!pi->filt_init) {
        pi->meas_filt = measurement;   // start bez skoku
        pi->filt_init = 1;
    } else {
        pi->meas_filt += pi->alpha * (measurement - pi->meas_filt);
    }

    float error = setpoint - pi->meas_filt;

    // człon proporcjonalny
    float p = pi->Kp * error;

    // kandydat na nową całkę
    float integral_new = pi->integral + pi->Ki * error * pi->Ts;

    float u = p + integral_new;

    // saturacja + anti-windup (warunkowe całkowanie)
    if (u > pi->out_max) 
    {
        u = pi->out_max;
        if (error < 0) pi->integral = integral_new;
    } else if (u < pi->out_min) 
    {
        u = pi->out_min;
        if (error > 0) pi->integral = integral_new;
    } else 
    {
        pi->integral = integral_new;
    }

    return u;
}

float Filter(float alpha, float meas_filt, float measurement)
{
     meas_filt += alpha * (measurement - meas_filt);
     return meas_filt;
}

void P2Z2_Init(P2Z2_Controller *c)
{   
    c->e1 = 0.0f;
    c->e2 = 0.0f;

    c->u1 = 0.0f;
    c->u2 = 0.0f;
}

float P2Z2_Run(P2Z2_Controller *c, float error)
{
    float u;

    u =
        c->b0 * error +
        c->b1 * c->e1 +
        c->b2 * c->e2
        +
        c->a1 * c->u1
        +
        c->a2 * c->u2;

    if (u > c->u_max)
        u = c->u_max;

    if (u < c->u_min)
        u = c->u_min;

    c->e2 = c->e1;
    c->e1 = error;

    c->u2 = c->u1;
    c->u1 = u;

    return u;
}