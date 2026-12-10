#include "preprocessing.h"
#include "math.h"
#include "float.h"
#include "string.h"

typedef float sample_t[RAW_CHANNELS];
typedef struct{
	float mean, std, min, max, range, rms, mcr;
}window_feature_t;
static sample_t imu_buf[IMU_BUF_LEN],
								*wr_ptr = imu_buf;

#define BUF_END (&imu_buf[IMU_BUF_LEN])

static uint32_t total_samples	= 0U,
								since_last_window = 0U;
static uint8_t window_ready = 0;
static uint32_t window_id = 0;
static float mag[FEAT_CHANNELS][DATA_WINDOW];


void PP_PushSample(const float s[RAW_CHANNELS]){
	memcpy(*wr_ptr, s, sizeof(sample_t));
	wr_ptr++;
	if(wr_ptr == BUF_END) wr_ptr = imu_buf;
	
	if(total_samples < UINT32_MAX) total_samples++; 
	since_last_window++;
	
	if((total_samples >= DATA_WINDOW) && (since_last_window >= WINDOW_HOP)){
		since_last_window = 0;
		window_ready = 1;
	}
}

void PP_Reset(void){
	wr_ptr = imu_buf;
	memset(imu_buf, 0, sizeof(imu_buf));
	total_samples = 0;
	since_last_window = 0;
	window_ready = 0;
	window_id = 0;
}

uint32_t PP_GetWindowId(void){
	return window_id;
}

static void compute_magnitude(void){
	sample_t *p;
	
	if((uint32_t)(wr_ptr - imu_buf) >= DATA_WINDOW) p = wr_ptr - DATA_WINDOW;
	else p = wr_ptr + (IMU_BUF_LEN - DATA_WINDOW);
	
	for(uint32_t n = 0; n < DATA_WINDOW; n++){
		const float *s = *p;
		for(uint32_t ch = 0; ch < FEAT_CHANNELS; ch++){
			float sum_sq = 0.0f;
			for(uint32_t axis = 0; axis < AXES_PER_SENSOR; axis++){
				const float v = s[ch * AXES_PER_SENSOR + axis];
				sum_sq += v * v;
			}
			mag[ch][n] = sqrtf(sum_sq);
		}
		p++;
		if(p == BUF_END) p = imu_buf;
	}
}

static void compute_features(const float *x, window_feature_t *wf){
	// ----- welford ------
	// delta = x - mean
	// mean_new = mean + (delta / n)
	// M2 = M2 + delta * (x - mean_new)
	// variance = M2 / (n - 1)
	// std = sqrt(variance)
	
	float m2 = 0.0f, sum_sq = 0.0f, var;
	uint32_t crossing = 0;
	uint8_t above, prev_above;
	wf->mean = 0.0f;
	wf->min = FLT_MAX;
	wf->max = -FLT_MAX;
	
	for(uint32_t n = 0; n < DATA_WINDOW; n++){
		float delta = x[n] - wf->mean;
		wf->mean += delta / (float)(n + 1U);
		m2			 += delta * (x[n] - wf->mean);
		if(x[n] < wf->min) wf->min = x[n];
		if(x[n] > wf->max) wf->max = x[n];
		sum_sq += x[n] * x[n];
	}
	var = m2 / (float)(DATA_WINDOW - 1U);
	if(var < 0.0f) var = 0.0f;
	
	wf->std = sqrtf(var);
	wf->range = wf->max - wf->min;
	wf->rms = sqrtf(sum_sq / (float)DATA_WINDOW);
	
	prev_above = (x[0] >= wf->mean) ? 1U : 0U;
	
	for(uint32_t n = 1; n < DATA_WINDOW; n++){
		above = (x[n] >= wf->mean) ? 1U : 0U;
		if(above != prev_above) crossing++;
		prev_above = above;
	}
	wf->mcr = (float)crossing / (float)(DATA_WINDOW - 1U);
}

/*
	index = channel * 7 + feature
	[amag_mean, amag_std, amag_min, amag_max, amag_range, amag_rms, amag_mcr,
	 gmag_mean, gmag_std, gmag_min, gmag_max, gmag_range, gmag_rms, gmag_mcr]
*/
uint8_t PP_GetWindowFeatures(float out[FEATURE_LEN]){
	if(!window_ready) return 0;
	window_ready = 0;
	window_id++;
	
	compute_magnitude();
	
	for(uint32_t ch = 0; ch < FEAT_CHANNELS; ch++){
		window_feature_t wf;
		compute_features(mag[ch], &wf);
		
		const float *const fields[FEATURES_PER_CH] = {&wf.mean, &wf.std, &wf.min, &wf.max, &wf.range, &wf.rms, &wf.mcr};
		float *o = &out[ch * FEATURES_PER_CH];
			
		for(uint32_t k = 0; k < FEATURES_PER_CH; k++) o[k] = *fields[k];
	}
	return 1;
}
