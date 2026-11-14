#ifndef __PI_H
#define __PI_H

#include <stdint.h>
typedef struct {
    float Kp, Ki;
    float Ts;          // okres próbkowania [s]
    float integral;    // stan całki
    float out_min;     // ograniczenie wyjścia
    float out_max;

    // filtr pomiaru
    float alpha;       // współczynnik filtru 0..1 (1 = brak filtracji)
    float meas_filt;   // stan filtru
    uint8_t filt_init; // flaga inicjalizacji
} PI_t;

// Wyliczenie alpha z częstotliwości odcięcia fc [Hz]
static inline float PI_CalcAlpha(float fc, float Ts)
{
    float rc = 1.0f / (2.0f * 3.14159265f * fc);
    return Ts / (Ts + rc);
}

typedef struct
{
    float b0;
    float b1;
    float b2;

    float a1;
    float a2;

    float e1;
    float e2;

    float u1;
    float u2;

    float u_min;
    float u_max;

} P2Z2_Controller;

#ifdef __cplusplus
extern "C" {
#endif

void PI_Init(PI_t *pi);
float PI_Update(PI_t *pi, float setpoint, float measurement);
float Filter(float alpha, float meas_filt, float measurement);
void P2Z2_Init(P2Z2_Controller *c);
float P2Z2_Run(P2Z2_Controller *c, float error);

#ifdef __cplusplus
}
#endif


#endif /* __PI_H */