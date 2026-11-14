/* Kompletna, spójna implementacja TS0 Fuzzy-PI (e, I) → Δu dla STM32.

Założenia:

wejścia: e, I=∫e dt
wyjście fuzzy: Δu
integrator wyjścia:
C
duty += gain * delta_u;
anti-windup typu conditional integration
filtracja błędu
brak alokacji dynamicznej
tylko float */

#ifndef FUZZY_TS0_H
#define FUZZY_TS0_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float duty;

    float e_prev;
    float e_filt;

    float gain;

    float e_scale;
    float de_scale;

    float alpha;

    float duty_min;
    float duty_max;

} TS0_Controller_t;

void TS0_Init(TS0_Controller_t *ctrl);
float TS0_Update(TS0_Controller_t *ctrl, float vref, float vout);
void TS0_Reset(TS0_Controller_t *ctrl, float initial_duty);

#endif

#ifdef __cplusplus
}
#endif
