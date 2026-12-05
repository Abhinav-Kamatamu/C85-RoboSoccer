#ifndef __camConfig_header
#define __camConfig_header

// Camera tunables. We're keeping threm here instead of imageCapture.c so
// that we can easily fine and retune them whenever we want
//
// Camera auto-white-balance/auto-exposure/continuous-autofocus are all on
// by default on most UVC webcams, and all three continuously re-interpret
// the scene, meaning that the hue a pixel reports can drift between
// whenever we run colour calibration ('c') and whenever we're actually
// playing, or even mid-match as the scene's content/brightness changes.
// initCam() locks all three to the fixed values below right after opening
// the camera.
//
// These indicate which camera controls are locked to fixed values at startup. Anything not
// locked is left in the AUTO state the colour calibration (colours.dat) was
// made in. Examples include auto white balance, continuous autofocus, Aperture Priority
// auto exposure.
//
// CAM_LOCK_EXPOSURE 1: manual exposure of CAM_EXPOSURE_TIME. Auto exposure
// slowly drifts between ~15 ms and ~60 ms as the scene brightness changes,
// and since frame rate = min(30, 1000/exposure_ms), the logged fps slid
// between 30 and 17  because of this. A fixed exposure <= 30 ms
// maintains 30 fps and also reduces motion blur.
//
// CAM_LOCK_WB_FOCUS 1: also lock white balance (CAM_WB_TEMP_K) and focus
// (CAM_FOCUS_POS). This is off by default, because the focus value we currently
// have is an unverified placeholder and auto WB already matches the existing calibration.
// 2026-12-04: CAM_EXPOSURE_MODE 2 (default) = the sequence the user does by hand in the v4l GUI: manual, then APERTURE PRIORITY (auto exposure), with
// "exposure auto priority" OFF so the camera may not lengthen the exposure and drop below 30 fps, and brightness back at the driver default. The fixed
// 33 ms exposure + brightness 64 below was tuned on a dim evening and is always far too bright in a lit lab. CAM_EXPOSURE_MODE 1 = that old fixed-manual setup.
// Runtime override without rebuilding: ROBOSOCCER_CAM_EXPOSURE=auto|auto_lock|manual (camera.conf: exposure_mode). (Colour calibration must be done in the same mode you play in.)
#define CAM_EXPOSURE_MODE  2
#define CAM_LOCK_EXPOSURE  (CAM_EXPOSURE_MODE == 1)
#define CAM_LOCK_WB_FOCUS  0

// TODO: MEASURE IN LAB
#define CAM_WB_TEMP_K      5500  // V4L2_CID_WHITE_BALANCE_TEMPERATURE, Kelvin, range ~2800-6500
// Re-measured 2026-12-03 on the actual game-day camera (/dev/video4, not
// the old HP Webcam HD 3310 the original 150 was bench-measured on - that
// number was for a different camera and doesn't transfer). frame rate =
// min(30, 1000/exposure_ms), i.e. raw_units <= 333 (33.3us units -> 30.03fps)
// is the hard ceiling for holding 30fps - WE NEED 30 !!!! 333 is that
// ceiling, set deliberately at the max instead of some smaller "looked
// fine at the time" value, so we have the most brightness headroom this
// constraint allows if game day turns out dimmer than tonight's test.
// CAM_BRIGHTNESS (a separate post-sensor gain control, V4L2_CID_BRIGHTNESS)
// is maxed alongside it - unlike exposure, it costs zero frame rate, so
// there's no tradeoff reason to leave it below max.
#define CAM_EXPOSURE_TIME  333   // V4L2_CID_EXPOSURE_ABSOLUTE, 100us units (range 5-10000)
#define CAM_BRIGHTNESS     64    // V4L2_CID_BRIGHTNESS, driver-specific range (this cam: -64..64)
#define CAM_FOCUS_POS      10    // V4L2_CID_FOCUS_ABSOLUTE, driver-specific units. HAS NOT BEEN VERIFIED

// Colour calibration ('c') used to sample the exact single pixel under the
// crosshair, meaning that one noisy/compressed/slightly-off pixel is all it
// takes for the whole reference colour for that object to be
// off for as long as that callibration is active. Averaging a small patch around the
// crosshair instead helps to reduce the noise. Radius 2 = 5x5 = 25 pixels averaged.
#define CAL_SAMPLE_RADIUS  5      // 11x11 patch (2026-12-04; was 5x5). Objects are >= 40 px across, so this stays inside them

// Pixels at/above this on any channel are treated as clipped/saturated
// (a highlight, for example, the ball's top bright spot) and excluded
// from the calibration average instead of dragging it toward white.
#define CAL_CLIP_THRESH    250       // 8-bit pixels: was 2500, which could never trigger
#define CAL_MIN_SAT        0.25      // pixels paler than this have a noisy hue: not used for the sample
#define CAL_MIN_VAL        0.20      // pixels darker than this likewise
#define CAL_MIN_PIXELS     30        // fewer usable pixels than this: reject the sample and ask again

#endif