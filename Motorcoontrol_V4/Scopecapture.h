#ifndef SCOPE_CAPTURE_H
#define SCOPE_CAPTURE_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SCOPE_MAX_SAMPLES   (1024U)
#define SCOPE_SAMPLE_RATE_HZ (25000.0f)
#define SCOPE_MIN_FREQ_HZ   (30.0f)
#define SCOPE_MAX_FREQ_HZ   (100.0f)

/* ===== Exported symbols for ELF / C# ===== */
extern volatile float ScopeVa[SCOPE_MAX_SAMPLES];
extern volatile float ScopeVb[SCOPE_MAX_SAMPLES];
extern volatile float ScopeVc[SCOPE_MAX_SAMPLES];
extern volatile float ScopeIa[SCOPE_MAX_SAMPLES];
extern volatile float ScopeIb[SCOPE_MAX_SAMPLES];
extern volatile float ScopeIc[SCOPE_MAX_SAMPLES];

extern volatile uint32_t ScopeReady;
extern volatile uint32_t ScopeSequence;
extern volatile uint32_t ScopeSampleCount;
extern volatile uint32_t ScopeTargetSamples;
extern volatile float ScopeFreqHz;

/* ===== API ===== */
void ScopeCapture_Init(void);
void ScopeCapture_SetFrequencyHz(float freq_hz);
void ScopeCapture_PushSample(float va, float vb, float vc,
                             float ia, float ib, float ic);
void ScopeCapture_Task(void);

#ifdef __cplusplus
}
#endif

#endif
