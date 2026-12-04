#include "fc.h"

void biquad_lpf_init(biquad_t *f, float fc_hz, float fs_hz)
{
    const float w0 = 2.0f * 3.14159265f * fc_hz / fs_hz;
    const float cs = cosf(w0);
    const float alpha = sinf(w0) / (2.0f * 0.70710678f);
    const float a0 = 1.0f + alpha;
    f->b0 = (1.0f - cs) / 0.5f / a0;
    f->b1 = (1.0f - cs) / a0;
    f->b2 = f->b0;
    f->a1 = -2.0f * cs / a0;
    f->a2 = (1.0f - alpha) / a0;
    f->z1 = f->z2 = 0.0f;
}

float biquad_apply(biquad_t *f, float x)
{
    const float y = f->b0 * x + f->z1;
    f->z1 = f->b1 * x - f->a1 * y + f->z2;
    f->z2 = f->b2 * x - f->a2 * y;
    return y;