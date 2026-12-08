// camera settings, kept here so we can retune them without hunting through imageCapture.c

#ifndef __camConfig_header
#define __camConfig_header

// 2 is auto exposure that cannot slow the frame rate, 1 is the old fixed setup
#define CAM_EXPOSURE_MODE  2
#define CAM_LOCK_EXPOSURE  (CAM_EXPOSURE_MODE == 1)
#define CAM_LOCK_WB_FOCUS  0     // white balance and focus stay automatic

#define CAM_WB_TEMP_K      5500
#define CAM_EXPOSURE_TIME  333   // longest exposure that still gives 30 fps
#define CAM_BRIGHTNESS     64
#define CAM_FOCUS_POS      10

// calibration averages a small patch and skips washed out, pale and dark pixels
#define CAL_SAMPLE_RADIUS  5
#define CAL_CLIP_THRESH    250
#define CAL_MIN_SAT        0.25
#define CAL_MIN_VAL        0.20
#define CAL_MIN_PIXELS     30

#endif
