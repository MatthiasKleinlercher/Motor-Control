/*
 * Scopecapture.cpp
 *
 *  Created on: 15.04.2026
 *      Author: Matthias
 */

#include "Scopecapture.h"
#include <string.h>
#include <math.h>

#define SCOPE_MAX_SAMPLES   (1024U)
#define SCOPE_SAMPLE_RATE_HZ (25000.0f)
#define SCOPE_MIN_FREQ_HZ   (30.0f)
#define SCOPE_MAX_FREQ_HZ   (100.0f)

/* ===== Exported ELF-visible arrays ===== */
volatile float ScopeVa[SCOPE_MAX_SAMPLES];
volatile float ScopeVb[SCOPE_MAX_SAMPLES];
volatile float ScopeVc[SCOPE_MAX_SAMPLES];
volatile float ScopeIa[SCOPE_MAX_SAMPLES];
volatile float ScopeIb[SCOPE_MAX_SAMPLES];
volatile float ScopeIc[SCOPE_MAX_SAMPLES];

volatile uint32_t ScopeReady = 0U;
volatile uint32_t ScopeSequence = 0U;
volatile uint32_t ScopeSampleCount = 0U;
volatile uint32_t ScopeTargetSamples = 250U;
volatile float ScopeFreqHz = 100.0f;

/* ===== Internal staging buffers ===== */
static float s_va_stage[SCOPE_MAX_SAMPLES];
static float s_vb_stage[SCOPE_MAX_SAMPLES];
static float s_vc_stage[SCOPE_MAX_SAMPLES];
static float s_ia_stage[SCOPE_MAX_SAMPLES];
static float s_ib_stage[SCOPE_MAX_SAMPLES];
static float s_ic_stage[SCOPE_MAX_SAMPLES];

static uint32_t s_write_index = 0U;
static uint32_t s_frame_pending = 0U;
static uint32_t s_pending_count = 0U;

static uint32_t ScopeCapture_ClampTargetSamples(float freq_hz)
{
    if (freq_hz < SCOPE_MIN_FREQ_HZ)
    {
        freq_hz = SCOPE_MIN_FREQ_HZ;
    }
    else if (freq_hz > SCOPE_MAX_FREQ_HZ)
    {
        freq_hz = SCOPE_MAX_FREQ_HZ;
    }

    float samples_f = SCOPE_SAMPLE_RATE_HZ / freq_hz;
    uint32_t samples = (uint32_t)(samples_f + 0.5f);

    if (samples < 16U)
    {
        samples = 16U;
    }
    else if (samples > SCOPE_MAX_SAMPLES)
    {
        samples = SCOPE_MAX_SAMPLES;
    }

    return samples;
}

void ScopeCapture_Init(void)
{
    uint32_t i;

    for (i = 0U; i < SCOPE_MAX_SAMPLES; i++)
    {
        ScopeVa[i] = 0.0f;
        ScopeVb[i] = 0.0f;
        ScopeVc[i] = 0.0f;
        ScopeIa[i] = 0.0f;
        ScopeIb[i] = 0.0f;
        ScopeIc[i] = 0.0f;

        s_va_stage[i] = 0.0f;
        s_vb_stage[i] = 0.0f;
        s_vc_stage[i] = 0.0f;
        s_ia_stage[i] = 0.0f;
        s_ib_stage[i] = 0.0f;
        s_ic_stage[i] = 0.0f;
    }

    ScopeReady = 0U;
    ScopeSequence = 0U;
    ScopeSampleCount = 0U;
    ScopeFreqHz = 100.0f;
    ScopeTargetSamples = ScopeCapture_ClampTargetSamples(ScopeFreqHz);

    s_write_index = 0U;
    s_frame_pending = 0U;
    s_pending_count = 0U;
}

void ScopeCapture_SetFrequencyHz(float freq_hz)
{
    if (freq_hz < SCOPE_MIN_FREQ_HZ)
    {
        freq_hz = SCOPE_MIN_FREQ_HZ;
    }
    else if (freq_hz > SCOPE_MAX_FREQ_HZ)
    {
        freq_hz = SCOPE_MAX_FREQ_HZ;
    }

    ScopeFreqHz = freq_hz;
    ScopeTargetSamples = ScopeCapture_ClampTargetSamples(freq_hz);
}

void ScopeCapture_PushSample(float va, float vb, float vc,
                             float ia, float ib, float ic)
{
    uint32_t target_samples = ScopeTargetSamples;

    /* Wenn ein fertiger Frame noch nicht publiziert wurde,
       keine neuen Samples in denselben Staging-Frame schreiben */
    if (s_frame_pending != 0U)
    {
        return;
    }

    if (s_write_index < target_samples)
    {
        s_va_stage[s_write_index] = va;
        s_vb_stage[s_write_index] = vb;
        s_vc_stage[s_write_index] = vc;
        s_ia_stage[s_write_index] = ia;
        s_ib_stage[s_write_index] = ib;
        s_ic_stage[s_write_index] = ic;
        s_write_index++;
    }

    if (s_write_index >= target_samples)
    {
        s_pending_count = target_samples;
        s_frame_pending = 1U;
        s_write_index = 0U;
    }
}

void ScopeCapture_Task(void)
{
    uint32_t i;
    uint32_t count;

    if (s_frame_pending == 0U)
    {
        return;
    }

    count = s_pending_count;
    if (count > SCOPE_MAX_SAMPLES)
    {
        count = SCOPE_MAX_SAMPLES;
    }

    for (i = 0U; i < count; i++)
    {
        ScopeVa[i] = s_va_stage[i];
        ScopeVb[i] = s_vb_stage[i];
        ScopeVc[i] = s_vc_stage[i];
        ScopeIa[i] = s_ia_stage[i];
        ScopeIb[i] = s_ib_stage[i];
        ScopeIc[i] = s_ic_stage[i];
    }

    ScopeSampleCount = count;
    ScopeSequence++;
    ScopeReady = 1U;

    s_frame_pending = 0U;
}