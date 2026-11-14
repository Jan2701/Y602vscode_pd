#include "fuzzy_ts0.h"

#define NB 0
#define NS 1
#define ZE 2
#define PS 3
#define PB 4

static inline float clampf(float x,
                           float min,
                           float max)
{
    if(x < min) return min;
    if(x > max) return max;
    return x;
}

static void fuzzify(float x,
                    float mu[5])
{
    x = clampf(x, -1.0f, 1.0f);

    for(int i = 0; i < 5; i++)
    {
        mu[i] = 0.0f;
    }

    if(x <= -0.5f)
    {
        mu[NB] = (-x - 0.5f) / 0.5f;
        mu[NS] = 1.0f - mu[NB];
    }
    else if(x <= 0.0f)
    {
        mu[NS] = (-x) / 0.5f;
        mu[ZE] = 1.0f - mu[NS];
    }
    else if(x <= 0.5f)
    {
        mu[ZE] = (0.5f - x) / 0.5f;
        mu[PS] = 1.0f - mu[ZE];
    }
    else
    {
        mu[PS] = (1.0f - x) / 0.5f;
        mu[PB] = 1.0f - mu[PS];
    }

    for(int i = 0; i < 5; i++)
    {
        mu[i] = clampf(mu[i], 0.0f, 1.0f);
    }
}

/*
e dodatnie -> zwiększ duty
e ujemne -> zmniejsz duty
de dodatnie -> błąd rośnie -> reaguj mocniej
de ujemne -> zbliżasz się do celu -> reaguj słabiej
*/
static const float rules[5][5] =
{
    /* de: NB    NS    ZE    PS    PB */
    /* e: NB */
    { -1.0f, -1.0f, -1.0f, -0.5f,  0.0f },
    /* e: NS */
    { -1.0f, -1.0f, -0.5f,  0.0f, 0.5f },
    /* e: ZE */
    { -0.5f, -0.2f,  0.0f, 0.2f,  0.5f },
    /* e: PS */
    { -0.5f, 0.0f,  0.5f, 0.5f, 1.0f },
    /* e: PB */
    { 0.0f,  0.5f, 1.0f, 1.0f, 1.0f },
};

static float fuzzy_ts0(float e, float de)
{
    float mu_e[5];
    float mu_de[5];

    fuzzify(e, mu_e);
    fuzzify(de, mu_de);

    float sum_w  = 0.0f;
    float sum_wc = 0.0f;

    for(int ie = 0; ie < 5; ie++)
    {
        for(int id = 0; id < 5; id++)
        {
            float w;
            w = mu_e[ie] * mu_de[id];
            sum_w  += w;
            sum_wc += w * rules[ie][id];
        }
    }

    if(sum_w < 1e-6f)
    {
        return 0.0f;
    }

    return sum_wc / sum_w;
}

void TS0_Init(
        TS0_Controller_t *ctrl)
{
    ctrl->duty = 0.5f;

    ctrl->e_prev = 0.0f;
    ctrl->e_filt = 0.0f;

    ctrl->gain = 220.0f;

    ctrl->e_scale  = 1.0f / 1000.0f;
    ctrl->de_scale = 1.0f / 1000.0f;

    ctrl->alpha = 0.5f;

    ctrl->duty_min = 0.0f;
    ctrl->duty_max = 8500.0;
}

void TS0_Reset(TS0_Controller_t *ctrl, float initial_duty)
{
    ctrl->duty = initial_duty;
    ctrl->e_prev = 0.0f;
    ctrl->e_filt = 0.0f;
}

float TS0_Update(
        TS0_Controller_t *ctrl,
        float vref,
        float vout)
{
    float e = vref - vout;
    ctrl->e_filt += ctrl->alpha * (e - ctrl->e_filt);
    float de = ctrl->e_filt - ctrl->e_prev;
    ctrl->e_prev = ctrl->e_filt;

    float e_norm = clampf(ctrl->e_filt * ctrl->e_scale, -1.0f, 1.0f);
    float de_norm = clampf(de * ctrl->de_scale, -1.0f, 1.0f);

    float delta_u = fuzzy_ts0( e_norm, de_norm);
    delta_u = delta_u + e_norm ; // dodanie proporcjonalnej części do sterowania

    ctrl->duty += ctrl->gain * delta_u;
    ctrl->duty = clampf(ctrl->duty, ctrl->duty_min, ctrl->duty_max);

    return ctrl->duty;
}
