#ifndef HAR_CONFIG_H
#define HAR_CONFIG_H

//#define DEBUG_PRINT_RAW
#define MAKE_DATASET

#define IMU_SAMPLE_RATE_HZ	50U

#define AXES_PER_SENSOR 		3U
#define FEAT_CHANNELS				2U
#define FEATURES_PER_CH			7U
#define FEATURE_LEN					(FEAT_CHANNELS * FEATURES_PER_CH)
#define RAW_CHANNELS				6U
#define DATA_WINDOW					100U
#define WINDOW_HOP					50U

#define IMU_BUF_LEN 				256U

#if IMU_BUF_LEN < (DATA_WINDOW + WINDOW_HOP)
	#error "IMU_BUF_LEN too small"
#endif

#if (FEAT_CHANNELS * AXES_PER_SENSOR) != RAW_CHANNELS
	#error "each feature channel must be the magnitude of one 3-axis sensor"
#endif
#endif

