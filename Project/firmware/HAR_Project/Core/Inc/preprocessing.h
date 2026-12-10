#ifndef PREPROCESSING_H
#define PREPROCESSING_H

#include "har_config.h"
#include <stdint.h>

void PP_PushSample(const float s[RAW_CHANNELS]);
void PP_Reset(void);
uint32_t PP_GetWindowId(void);
uint8_t PP_GetWindowFeatures(float out[FEATURE_LEN]);

#endif

