/************************************************************************************
 CSC C85 - UTSC RoboSoccer image processing core

 Implementation of the image processing functionality for robo-soccer.
 This code initializes the web-cam, obtains a rectified playfield from
 the corners specified by the user, detects the bots and ball, and
 processes the user's keyboard input as well as the OpenGL display.

 You *DO NOT* have to look at the code here.

 However, you do want to read imageCapture.h to see what data is stored
 in the blob data structure. You will need to access it (at the very least
 you may want to use the direction vector stored in the bot's and opponent's
 blobs).

 * DO NOT SPEND TIME ON THIS CODE UNTIL YOU HAVE A MOSTLY WORKING
   AI CORE that at the very least can drive the bot toward the ball
   to kick it.

 For the curious - You can learn the following from studying code in this
  file:
 
  - Setting up, initializing, and using a webcam to get video frames
    (courtesy of the folks who created uvccapture)
  - Computing a mapping from points on a plane (the field of play) to
    points on a different plane (the image of the rectified field).
  - Processing an image frame to detect coloured blobs
  - Estimating basic blob properties
  - Updating an OpenGL interactive display

 Image processing code - F. Estrada, Summer 2013
 Updated - F. Estrada, Oct. 2025. - somehow my summer update got lost :(

 Code for initializing the camera and grabbing a frame adapted                    
                    from luvcview and uvccapture.                                
                    luvcview and uvccapture by Laurent Pinchart & Michel Xhaard  
		    This code is distributed under GPL V2.0. Therefore:
                                                                                  
 As per the GLP V2.0 license terms. This code is hereby distributed freely. You   
  are free to modify and redistribute this code under the provisions of the      
  GPL V2 or newer. A copy of the license should be included with this code,      
  but should this not be the case, please consult                                 
  http://www.gnu.org/licenses/gpl-2.0.html                                       
************************************************************************************/

#include "imageCapture.h"
#include "svdDynamic.h"
#include "../roboAI.h"
#include "../logic/drive.h" // drive_raw_turn/drive_raw_stop - see their own comment
#include <time.h>
#include <string.h>
#include <math.h>
#include <sys/stat.h>
#include <sys/types.h>
#include "camConfig.h"
#include "calstats.h"
extern void drive_get_bt_stats(unsigned *calls, unsigned *overwritten, double *avg_ms, double *max_ms);
#ifdef _OPENMP
#include <omp.h>
  #define OPENMP_THREADS omp_get_max_threads()
#else
  #define OPENMP_THREADS   1
#endif

//#define __DEBUG
#define MIN_BLOB_SIZE 500         // Minimum blob size allowed by blobDetect2()

// ** DO NOT MODIFY THESE GLOBAL VARIABLE DEFINITIONS **
// OpenGL data
GLuint texture;			  // GL texture identifier 
int windowID;               	  // Glut window ID (for display)
int Win[2];                 	  // window (x,y) size
int sx,sy;		          // Image size - set by the webcam init function
char line[1024];
int heightAdj=1;                  // Perspective adjustment, toggle on'off with '1' in the U.I.

// Sideways half of the perspective (parallax) correction. The jersey is above the floor, so the camera sees it pushed AWAY from the point on the floor under the camera; the offset
// calibration ('z','x','x') measures that push only vertically, as a straight line in y: adj(py) = kappa*(c_y - py). The push is radial, so the same kappa also pulls the jersey toward
// c_x sideways: px_true = px + kappa*(c_x - px). c_x is taken as the middle of the rectified image (an error of 100 px in c_x costs ~0.5 cm, kappa is only 0.03-0.05). 2026-12-05;
// env ROBOSOCCER_PARALLAX_X=0 switches it off. Implausible kappa (bad calibration) = no sideways correction.
static double parallax_x_adjust(double kappa, double px)
{
 static int on=-1; if (on<0) { const char *e=getenv("ROBOSOCCER_PARALLAX_X"); on=!(e&&e[0]=='0'); }
 if (!on||!(kappa>0.005&&kappa<0.15)) return 0.0;
 return kappa*((sx/2.0)-px);
}

// Webcam image data and processed image components
struct vdIn *webcam;			      // The input video device
struct image *proc_im;			      // Image structure for processing
unsigned char bigIm[1024*1024*3];	  // Big texture to hold our image for OpenGL
unsigned char *fieldIm; 	          // Unwarped field 
unsigned char *bgIm;		          // Background image
unsigned char *frame_buffer=NULL;     // Frame Buffer - camera frames are stored here

// Global image processing parameters
int gotbg=0;				          // Background acquired flag
int gotCol=0;                         // Colour calibration acquired flag
int toggleProc;				          // Toggles processing on/off
double Mcorners[4][2];			      // Manually specified corners for the field
double Mhues[4];                      // Reference hue value for agent id
double Mrgb[4][3];                    // Corresponding reference RGB values
double mcx,mcy;				          // Crosshair x and y
int cornerIdx;				          // Index for manual corner selection
int colourIdx;                        // Index for blob colour calibration
double bgThresh=700;			      // Background subtract threshold (2026-12-05: was 2500; carpet noise after the shadow normalisation is dd 99.9% = 100-260, max 500, while a pale ball (S 0.31) only reaches dd ~1000, so 2500 erased it)
double colThresh=.5;			      // Saturation threshold
double colAngThresh=.975;		      // Colour angle threshold


// Which colour-calibration file to load/save ('g'/'c'). Lets us keep
// several named calibrations (colours_labroom.dat, colours_home.dat, ...)
// for different lighting instead of recalibrating every session. Pass
// the filename as roboSoccer's optional 5th argument; defaults to
// colours.dat if not given.
char coloursFile[256]="colours.dat";
static double cal_sat[4], cal_satlo[4], cal_sd[4];
static double colClassDelta[3]={0,0,0};   // per-object extra saturation requirement above colThresh (vivid jerseys keep a high bar, the paler ball a low one); 2026-12-04   // per-colour stats from the last calibration (diagnostics + automatic thresholds)
static void save_colours(void)
{
 // colours.dat layout (unchanged since the starter): 4 hues, 4x3 RGB, bgThresh, colAngThresh, colThresh; then (2026-12-04) a version marker (2.0 = hue convention fixed, 3.0 = also followed by 3 per-colour saturation deltas)
 FILE *f=fopen(coloursFile,"w");
 if (!f) return;
 double marker=3.0;
 fwrite(&Mhues[0],4*sizeof(double),1,f);
 fwrite(&Mrgb[0][0],4*3*sizeof(double),1,f);
 fwrite(&bgThresh,sizeof(double),1,f);
 fwrite(&colAngThresh,sizeof(double),1,f);
 fwrite(&colThresh,sizeof(double),1,f);
 fwrite(&marker,sizeof(double),1,f);
 fwrite(&colClassDelta[0],3*sizeof(double),1,f);
 fclose(f);
}
struct blob *blobs=NULL;		      // Blob list for the current frame * DO NOT USE THIS LIST *
double *H = NULL;			          // Homography matrix for field rectification
double *Hinv = NULL;                  // Inverse Homography matrix
int frameNo=0;				          // Frame id
time_t time1,time2;		    	      // timing variables
int printFPS=0;				          // Flag that controls FPS printout

// Robot-control data
struct RoboAI skynet;			                // Bot's AI structure
int DIR_L=0, DIR_R=0, DIR_FWD=0, DIR_BACK=0;	// Toggle flags for manual robot motion
int doAI=0;				                        // Toggle switch for AI processing
int AIMode = 0;				                    // AI mode, as per command line
int botCol = 0;				                    // Own bot's colour as per command line
double adj_Y[2][2];			                    // Y coordinate adjustment for robot position
double ref_Y[2];                                // Y reference coorditanes from ball for perspective adjustment
int got_Y=0;				                    // Got Y adjustment
// ** END OF GLOBAL DATA DECLARATIONS ** //

// ---- logItems-driven periodic snapshots (not part of the starter code) ----
// bit0 = reserved, does nothing. positions_<col>_<mode>.log (world.log) is
// NOT gated by this bitmask at all - it logs unconditionally, every frame,
// including the self-ID phase before any mode is picked (see roboAI.c and
// logic/perception.c's WORLD_LOG_FRAME/ENABLE_FRAME_LOG). Lost logs on a
// real run were the cause of a very bad night; this is deliberately NOT
// something a CLI arg can accidentally disable again.
// bit1 = annotated/processed frames - the same red/blue/ball/bbox overlay
// shown live in the display window during a run, periodically saved to
// disk. Implemented alongside LOGITEMS_CAMERA below (previously a no-op -
// fixed because world.log alone doesn't show whether detection/tracking
// actually looked right, only where the AI believed things were; a wrong
// colour threshold or a missed blob is visible in this image and invisible
// in the position log).
// bit2 = raw camera frames, periodically, for later opponent-dimension
// scouting from the footage (position logs only have blob centroids, not
// what the opponent actually looks like).
#define LOGITEMS_WORLD     0x1  // unused - kept so old invocations with this bit set still work
#define LOGITEMS_ANNOTATED 0x2
#define LOGITEMS_CAMERA    0x4
// One snapshot every this many seconds, not every frame. Back to 1s: now
// that this saves the camera's own real (small) JPEG bytes instead of an
// uncompressed PPM, storage isn't the constraint it was - 1s gives enough
// samples to trace the opponent's movement by eye, not just its size.
#define CAMERA_SNAPSHOT_PERIOD_S 1.0
static int g_log_items = 0;
static char g_log_dir[256] = "";

// ---- calibration crosshair speed-up (not part of the starter code) ----
// Tab, held, makes WASD corner-calibration jumps CALIB_TAB_STEP px
// instead of 1 (plain) or 5 (Shift) - calibrating all 4 corners inside a
// demo's 2-minute setup window needs bigger jumps than Shift alone.
// GLUT's normal keyboard callback has no concept of "held" for a key
// that isn't Shift/Ctrl/Alt, so this is tracked explicitly via
// glutKeyboardUpFunc (kbUpHandler), not glutGetModifiers().
#define CALIB_TAB_STEP 25
static int g_tab_held = 0;
void kbUpHandler(unsigned char key, int x, int y) {
    (void)x; (void)y;
    if (key == '\t') g_tab_held = 0;
}

// Minimal recursive mkdir -- creates each path segment that doesn't
// already exist. EEXIST on a segment that's already there is fine.
static void mkdir_p(const char *path) {
    char tmp[256];
    strncpy(tmp, path, sizeof(tmp) - 1);
    tmp[sizeof(tmp) - 1] = 0;
    for (char *p = tmp + 1; *p; p++) {
        if (*p == '/') {
            *p = 0;
            mkdir(tmp, 0755);
            *p = '/';
        }
    }
    mkdir(tmp, 0755);
}

// This run's .local/logs/<timestamp> directory - set unconditionally in
// imageCaptureStartup(), before any frame is processed. Used by
// logic/perception.c so world.log lands next to this run's camera frames
// instead of in the process's working directory.
const char *log_dir_get(void) {
    return g_log_dir;
}

/*********************************************************************
Image processing setup and frame processing loop
**********************************************************************/
int imageCaptureStartup(char *devName, int rx, int ry, int own_col, int AI_mode, const char *coloursCalFile, int logItems)
{
 ///////////////////////////////////////////////////////////////////////////////////
 //
 // This is the entry point for the image processing code. It is called by
 // roboSoccer.c
 //
 // Input args:
 //	- devName: Linux device name for the webcam, usually /dev/video0, or /dev/video1
 //	- rx, ry: Requested image resolution, typically 720, 1280
 //	- own_col: Color of the bot controlled by this program (passed on from command line)
 //	- AI_mode: Penalties, Follow the Ball, or Robo-Soccer (passed on from command line)
 //	- coloursCalFile: NULL for colours.dat, or a specific calibration file to use instead
 // - logItems: 0 if you don't want any logging. last bit set if you want .log file, 2nd last
 //             bit set if you want to record frames from the display that shows during the game
 //             (red, blue, ball, bounding box), third last bit set if you want to record frames
 //             from the actual camera. All files stored in
 //             .local/logs/<timestamp>/{world.log, processed/<timestamp>.jpg camera/<timestamp>.jpg }
 //             TODO: Make this NOT REDUCE 30fps and (hopefully) not use gigabytes of storage!
 //
 // This function performs the following tasks:
 //  - Initializes the webcam and opens the video input device
 //  - Sets up and opens an OpenGL window for image display
 //  - Initializes the AI data structure
 //  - Calls the image processing main loop
 //  
 // Returns:
 //     - Hopefully it doesn't! (glutMainLoop() exits without returning here)
 //	    - But, -1 if there is a problem initializing the video capture device
 //	      or setting up OpenGL
 //
 ///////////////////////////////////////////////////////////////////////////////////
 toggleProc=0;
 g_log_items = logItems;
 // One timestamped run directory per process, always created (not just
 // when LOGITEMS_CAMERA is set) - world.log lives here too now, so every
 // run's logging ends up under .local/logs/<timestamp>/ instead of
 // scattering positions_<col>_<mode>_<timestamp>.log files into the
 // source directory.
 {
     time_t t = time(NULL);
     struct tm tm_now;
     localtime_r(&t, &tm_now);
     char stamp[64];
     strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &tm_now);
     snprintf(g_log_dir, sizeof(g_log_dir), ".local/logs/%s", stamp);
     mkdir_p(g_log_dir);
 }
 if (g_log_items & LOGITEMS_CAMERA) {
     char camera_dir[300];
     snprintf(camera_dir, sizeof(camera_dir), "%s/camera", g_log_dir);
     mkdir_p(camera_dir);
     fprintf(stderr, "[imageCapture] saving a camera snapshot every %.0fs to %s/\n",
             CAMERA_SNAPSHOT_PERIOD_S, camera_dir);
 }
 if (g_log_items & LOGITEMS_ANNOTATED) {
     char processed_dir[300];
     snprintf(processed_dir, sizeof(processed_dir), "%s/processed", g_log_dir);
     mkdir_p(processed_dir);
     fprintf(stderr, "[imageCapture] saving a processed/annotated snapshot every %.0fs to %s/\n",
             CAMERA_SNAPSHOT_PERIOD_S, processed_dir);
 }
 AIMode=AI_mode;
 botCol=own_col;
 if (coloursCalFile!=NULL && coloursCalFile[0]!=0)
 {
  strncpy(coloursFile,coloursCalFile,sizeof(coloursFile)-1);
  coloursFile[sizeof(coloursFile)-1]=0;
 }
 fprintf(stderr,"Using colour calibration file: %s\n",coloursFile);

 fprintf(stderr,"Camera initialization!\n");
 // Initialize the webcam
 webcam=initCam(devName,rx,ry);
// webcam=initCam(devName,640,480);
 if (webcam==NULL)
 {
  fprintf(stderr,"Unable to initialize webcam!\n");
  return -1;
 }
 sx=webcam->width;
 sy=webcam->height;
 fprintf(stderr,"Camera initialized! grabbing frames at %d x %d\n",sx,sy);
 
 // Done, set up OpenGL and call particle filter loop
 fprintf(stderr,"Entering main loop...\n");
 Win[0]=800;
 Win[1]=800;

 // Get initial time for FPS
 time(&time1);
 
 // Initialize the AI data structure with the requested mode
 setupAI(AIMode,botCol, &skynet);
 // DIAGNOSTIC ONLY - swaps in the automated turn-calibration sweep
 // instead of the real AI modes. See roboAI.c's AI_calib_turn_sweep()
 // for the full explanation. Still needs 't' pressed once to set
 // doAI=1 (same as normal operation) before it actually starts running.
 if (getenv("ROBOSOCCER_CALIB_TURN") && getenv("ROBOSOCCER_CALIB_TURN")[0] == '1') {
     skynet.runAI = AI_calib_turn_sweep;
     fprintf(stderr, "[CALIB] turn-calibration sweep active - press 't' to start.\n");
 }
 adj_Y[0][0]=-1e6;          
 adj_Y[0][1]=-1e6;
 adj_Y[1][0]=-1e6;
 adj_Y[1][1]=-1e6;
 ref_Y[0]=-1e6;
 ref_Y[1]=-1e6;
 
 // Allocate memory for the frame buffer
 fprintf(stderr,"Buffer allocation for images\n");
 frame_buffer = (unsigned char *)calloc (webcam->height*webcam->width * 3, sizeof(unsigned char));
 fieldIm = (unsigned char *)calloc (webcam->height*webcam->width * 3, sizeof(unsigned char));
 bgIm = (unsigned char *)calloc (webcam->height*webcam->width * 3, sizeof(unsigned char));
 if (!frame_buffer||!fieldIm||!bgIm)
 {
  fprintf(stderr,"imageCaptureStartup(): Can not allocate memory for image buffers.\n");
  return 0;
 }
 
 initGlut(version);
 glutMainLoop();

 return 0;
}

// per-stage timing for the 'f' readout (printed with the frame budget)
enum StagesEnum {
  ST_BGSUB,
  ST_UNWARP,
  ST_BLOBS,
  ST_AI,
  ST_RENDER,
  ST_DISPLAY,
  ST_N // Number of states as last element in the enum
};

// Global time accumulator per stage
static double g_stage_ms[ST_N];
// Global debug variable, count for number of blobs
static int g_dbg_nblobs = 0;
// Global store of start time of a stage
static double g_stage_t0;

double stage_now_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1e3 + t.tv_nsec / 1e6;
}

#define STAGE_BEGIN() (g_stage_t0 = stage_now_ms())
#define STAGE_END(k) (g_stage_ms[k] += stage_now_ms() - g_stage_t0)

void FrameGrabLoop(void)
{
 ///////////////////////////////////////////////////////////////////
 //
 // This is the frame processing loop. It is called once per OpenGL
 // frame update, and does all the heavy lifting:
 //
 // - Obtains a video frame from the web cam
 // - Allows the user to capture calibration data: Corners of the
 //     playfield, bot height calibration, thresholds and colour values.
 // - Processes the video frame to extract the play field and 
 //   any blobs therein (see blobDetect2()).
 // - Calls the main AI processing function to allow your bot to
 //   plan and execute its actions based on the video data.
 // - Refreshes the video display - what gets displayed depends
 //   on whether the game is on, or whether the image processing
 //   setup is being carried out.
 //
 ////////////////////////////////////////////////////////////////////
  // OpenGL variables. Do not remove
  static int frame=0;
  char line[1024];
  int ox,oy,i,j;
  double *tmpH;
  unsigned char *big;
  unsigned char *tmp;
  struct displayList *dp;
  struct image *t1, *t2, *t3;
  struct image *labIm, *blobIm;
  static int nblobs=0;
  double *U, *s, *V, *rv1;
  FILE *f;
  double R,G,B,Hu,Sa,Va;

  /***************************************************
   Grab the current frame from the webcam
  ***************************************************/
  big=&bigIm[0];
  getFrame(webcam,sx,sy);
  ox=420;
  oy=1;

  // Periodic raw-camera snapshot (LOGITEMS_CAMERA). Tracks an explicit
  // next-snapshot time instead of a frame-count modulo, same reason as
  // the sim_visual_demo.c debug-print fix earlier this project: a frame
  // count only lines up with wall-clock seconds if the frame rate is
  // exactly what you assumed.
  if (g_log_items & LOGITEMS_CAMERA) {
      static double next_snap_s = 0;
      double now_s = stage_now_ms() / 1000.0;
      if (now_s >= next_snap_s) {
          next_snap_s = now_s + CAMERA_SNAPSHOT_PERIOD_S;
          char fname[320];
          // The camera already delivers real JPEG frames when negotiated
          // as MJPEG (webcam->tmpbuffer holds that frame's compressed
          // bytes, copied in by uvcGrab() right before it calls
          // jpeg_decode() - this codebase's own decoder, not libjpeg).
          // Save those directly instead of re-encoding - a real .jpg as
          // expected, and far smaller than re-compressing the decoded frame.
          if (webcam->formatIn == V4L2_PIX_FMT_MJPEG && webcam->tmpbuffer && webcam->buf.bytesused > 0) {
              snprintf(fname, sizeof(fname), "%s/camera/%ld.jpg", g_log_dir, (long)time(NULL));
              FILE *jf = fopen(fname, "wb");
              if (jf) {
                  fwrite(webcam->tmpbuffer, webcam->buf.bytesused, 1, jf);
                  fclose(jf);
              }
          } else {
              // YUYV (or anything else): no compressed bytes exist to save
              // directly. Used to fall back to an uncompressed PPM here
              // (20-50x the size for no visual benefit at snapshot
              // resolution) - now encodes the decoded frame to JPEG with
              // libjpeg instead, since this codebase's own decoder has no
              // encode side. 85 is a plenty-good snapshot quality; these
              // are for eyeballing positions/opponent shape, not archival.
              struct image *snap = imageFromBuffer(frame_buffer, sx, sy, 3);
              if (snap) {
                  snprintf(fname, sizeof(fname), "%s/camera/%ld.jpg", g_log_dir, (long)time(NULL));
                  writeJPEG(fname, snap, 85);
                  deleteImage(snap);
              }
          }
      }
  }

  if (toggleProc==4)        // Colour calibration step
  {
   toggleProc=1;
   // Average a small patch around the crosshair instead of just believing a
   // singular pixel.
   // Clipped pixels (any channel saturated near 255) are skipped entirely
   // rather than averaged in. A highlight has legitimately ZERO useful
   // colour information left in it. Averaging clipped pixels together with
   // good ones would drag the result toward white. A bigger sample
   // window wouldn't fix that either. We must discard of these failures
   // 2026-12-04 (rewritten): sample a bigger patch (CAL_SAMPLE_RADIUS), keep only usable pixels (not clipped to white, not too dark, not too pale: their hue is noise),
   // take the CIRCULAR mean hue and its spread, and REPORT whether this object can ever pass the saturation / angle thresholds. The old code averaged RGB over 5x5
   // pixels, never excluded highlights (CAL_CLIP_THRESH was 2500 on 8-bit pixels) and accepted a colour that could not possibly be detected without saying so.
   CalStats cs;
   int is_bg = (colourIdx == 3);   // 4th sample = the background (a veto hue): grey/pale on purpose, so no saturation filter
   int nu = cal_patch_stats(frame_buffer, sx, sy, (int)mcx, (int)mcy, CAL_SAMPLE_RADIUS, CAL_CLIP_THRESH, is_bg ? 0.0 : CAL_MIN_SAT, is_bg ? 0.05 : CAL_MIN_VAL, &cs);
   if (nu < CAL_MIN_PIXELS)
   {
    // Don't commit anything for this attempt: colourIdx does NOT advance, the same slot is still waiting.
    fprintf(stderr,"[calibration] colour #%d: only %d of %d pixels around the crosshair are usable (not clipped/too dark/too pale). "
                    "Put the crosshair on the most saturated, evenly lit part of the object (not a shiny highlight, not an edge) and press space again.\n", colourIdx+1, nu, cs.n_total);
   }
   else
   {
    Hu=cs.hue;
    Mhues[colourIdx]=Hu;
    cal_sat[colourIdx]=cs.sat; cal_satlo[colourIdx]=cs.sat_lo; cal_sd[colourIdx]=cs.hue_sd;

    // Obtain reference RGB value, a pure colour with the given HUE, S=1, V=1;
    hsv2rgb(Hu,1.0,1.0,&R,&G,&B);     // Disable to keep original RGB
    Mrgb[colourIdx][0]=R;
    Mrgb[colourIdx][1]=G;
    Mrgb[colourIdx][2]=B;

    colourIdx++;
    fprintf(stderr,"[calibration] colour #%d at (%.0f,%.0f): hue %.0f deg (spread +-%.1f deg), saturation %.2f (weakest good pixels %.2f), brightness %.2f, %d of %d pixels used\n",
            colourIdx, mcx, mcy, Hu*180.0/M_PI, cs.hue_sd*180.0/M_PI, cs.sat, cs.sat_lo, cs.val, cs.n_used, cs.n_total);
    if (!is_bg && cs.sat_lo < colThresh)
      fprintf(stderr,"[calibration]   note: the weakest good pixels (S=%.2f) are below the current saturation threshold %.2f; it will be lowered automatically when you finish.\n", cs.sat_lo, colThresh);
    if (colourIdx==4)
    {
      // Thresholds from what was actually sampled instead of the fixed defaults: saturation threshold = 60% of the weakest object's weakest good pixels,
      // hue tolerance = widest object's spread (3 sd + 4 deg), both clamped. ('[' ']' '{' '}' still adjust them by hand afterwards.)
      double slo = 1.0, wide = 1.0; int k;
      for (k=0;k<3;k++) { if (cal_satlo[k]<slo) slo=cal_satlo[k]; double cc=cal_angle_cos(cal_sd[k]); if (cc<wide) wide=cc; }
      double cls[3]; double lowest=1.0;
      for (k=0;k<3;k++) { cls[k]=0.6*cal_satlo[k]; if (cls[k]<0.15) cls[k]=0.15; if (cls[k]>0.6) cls[k]=0.6; if (cls[k]<lowest) lowest=cls[k]; }
      colThresh=lowest; colAngThresh=wide; (void)slo;
      for (k=0;k<3;k++) colClassDelta[k]=cls[k]-lowest;
      fprintf(stderr,"[calibration] thresholds set from the samples: saturation floor %.2f (per colour: blue bot %.2f, red bot %.2f, ball %.2f), colour angle tolerance %.1f deg (cos %.3f)\n", colThresh, cls[0], cls[1], cls[2], acos(colAngThresh)*180.0/M_PI, colAngThresh);
      for (k=0;k<3;k++) { double sep=1e9; int m; for (m=0;m<3;m++) if (m!=k) { double d=fabs(atan2(sin(Mhues[k]-Mhues[m]),cos(Mhues[k]-Mhues[m])))*180.0/M_PI; if (d<sep) sep=d; }
        if (sep < 2.0*acos(colAngThresh)*180.0/M_PI) fprintf(stderr,"[calibration]   WARNING: colour #%d is only %.0f deg in hue from another object colour (tolerance +-%.0f deg): they can be confused.\n", k+1, sep, acos(colAngThresh)*180.0/M_PI); }
      save_colours();
      fprintf(stderr,"Saved colour calibration data.\n");
      toggleProc=0;	// Done!
      gotCol=1;
    }
   }
  }
  
  /////////////////////////////////////////////////////////////////////////
  // What happens in this loop depends on a global variable that changes in
  // response to user keyboard commands. The variable 'toggleproc' has the
  // following values:
  // - 0 : Normal frame processing loop - Used during the game to get
  //                                      and update blob data.
  // - 1 : Used for colour calibration ('c' on the GUI)
  // - 2 : Used for corner capture ('m' on the GUI)
  /////////////////////////////////////////////////////////////////////////
  if (toggleProc==2||toggleProc==1)				
  {
    // Display crosshairs for corner capture or for colour calibration
    drawCross_buf(mcx,mcy,0,255,64,15,frame_buffer);
    drawCross_buf(mcx-1,mcy,0,255,64,15,frame_buffer);
    drawCross_buf(mcx+1,mcy,0,255,64,15,frame_buffer);
    drawCross_buf(mcx,mcy+1,0,255,64,15,frame_buffer);
    drawCross_buf(mcx,mcy+1,0,255,64,15,frame_buffer);
  }
  else
  {
   // toggleProc is zero - check if we should compute H and background image
   if (cornerIdx==4&&H==NULL)
   {
    // We have 4 corners but have not yet obtained the H matrix. Compute H and
    // obtain the background image. Cache the background along with the H
    // matrix for future use.
    fprintf(stderr,"Computing homography and acquiring background image\n");
    H=getH();
    
    // Compute Hinv
    U=NULL;
    s=NULL;
    V=NULL;
    rv1=NULL;
    Hinv=(double *)calloc(9,sizeof(double));
    SVD(H,3,3,&U,&s,&V,&rv1);
    InvertMatrix(U,s,V,3,Hinv);
    free(U);
    free(s);
    free(V);

#ifdef __DEBUG    
    fprintf(stderr,"Homography Matrix:\n");
    fprintf(stderr,"%lf   %lf   %lf\n",*(H),*(H+1),*(H+2));
    fprintf(stderr,"%lf   %lf   %lf\n",*(H+3),*(H+4),*(H+5));
    fprintf(stderr,"%lf   %lf   %lf\n",*(H+6),*(H+7),*(H+8));
    fprintf(stderr,"_______________________________________\n");
    fprintf(stderr,"Inverse Homography Matrix:\n");
    fprintf(stderr,"%lf   %lf   %lf\n",*(Hinv),*(Hinv+1),*(Hinv+2));
    fprintf(stderr,"%lf   %lf   %lf\n",*(Hinv+3),*(Hinv+4),*(Hinv+5));
    fprintf(stderr,"%lf   %lf   %lf\n",*(Hinv+6),*(Hinv+7),*(Hinv+8));
    fprintf(stderr,"_______________________________________\n");    
#endif
    
    // Get background image - Here we are using image data structures that store pixel data as dloating point
    // values - it's necessary overhead because we are computing an average over frames, can't be done in
    // unsigned char. 
    t2=newImage(sx,sy,3);
    for (i=0;i<25;i++)
    {
     getFrame(webcam,sx,sy);
     t1=imageFromBuffer(frame_buffer,sx,sy,3);
     pointwise_add(t2,t1);
     deleteImage(t1);
    }
    image_scale(t2,1.0/25.0);

    for (int jj=0;jj<t2->sy;jj++)
     for (int ii=0;ii<t2->sx;ii++)
     {
      *(bgIm+((ii+(jj*t2->sx))*t2->nlayers)+0)=(unsigned char)((*(t2->layers[0]+(ii+(jj*t2->sx)))));
      *(bgIm+((ii+(jj*t2->sx))*t2->nlayers)+1)=(unsigned char)((*(t2->layers[1]+(ii+(jj*t2->sx)))));
      *(bgIm+((ii+(jj*t2->sx))*t2->nlayers)+2)=(unsigned char)((*(t2->layers[2]+(ii+(jj*t2->sx)))));
     }

    deleteImage(t2);
    gotbg=1;
    time(&time1);
    frameNo=0;

    // Cache calibration data - Homography + background image
    f=fopen("Homography.dat","w");
    fwrite(H,9*sizeof(double),1,f);
    fwrite(Hinv,9*sizeof(double),1,f);
    fwrite(bgIm,sx*sy*3*sizeof(unsigned char),1,f);
    fclose(f);
        
    // Debug data - dump the background image to PPM:
#ifdef __DEBUG
    t2=imageFromBuffer(bgIm,sx,sy,3);
    writePPM("Background.ppm",t2);
    deleteImage(t2);
#endif
   }
  }

  ////////////////////////////////////////////////////////////////////
  // If we have a homography, detect blobs and call the AI routine
  ////////////////////////////////////////////////////////////////////
  labIm=blobIm=NULL;
  if (H!=NULL) 
  {
   ///////////////////////////////////////////////////////////////////
   //
   // If we have the H matrix, we must do the following:
   // - Rectify the playfield into a rectangle
   // - Perform background subtraction
   // - Detect colour blobs
   // - Call the AI main function to do its work
   // - Display the blobs along with information passed back from
   //   the AI processing code.
   //////////////////////////////////////////////////////////////////
#ifdef __DEBUG
    t3=imageFromBuffer(frame_buffer,sx,sy,3);
    writePPM("BeforeBGSubtract3.ppm",t3);
    deleteImage(t3);
#endif      

    STAGE_BEGIN();
    bgSubtract3();
    STAGE_END(ST_BGSUB);
    
// HERE: We may want to do a bit of filtering and denoising - 

#ifdef __DEBUG
    t3=imageFromBuffer(frame_buffer,sx,sy,3);
    writePPM("AfterBGSubtract3.ppm",t3);
    deleteImage(t3);
#endif      
    
   STAGE_BEGIN();
   fieldUnwarp2();
   STAGE_END(ST_UNWARP);

#ifdef __DEBUG
   t2=imageFromBuffer(fieldIm,sx,sy,3);
   writePPM("FieldIm.ppm",t2);
   deleteImage(t2);
#endif   
      
/////////////////////////////////////
// TESTING - load a fixed ppm image (we created from the debug code above) so we can see what the blobDetect function is doing   
//   t2=readPPM("FieldIm_test.ppm");
//   tmp=bufferFromIm(t2);
//   memcpy(fieldIm,tmp,sx*sy*3*sizeof(unsigned char));
//   free(tmp);
//   deleteImage(t2);
/////////  END TESTING CODE  ////////

   STAGE_BEGIN();
   labIm=blobDetect2(&blobs,&nblobs);
   STAGE_END(ST_BLOBS);
//   labIm=NULL;            // To test without blob detection
//   blobs=NULL;
      
   // At this point we have a bunch of blobs which should have fairly uniform hue, connected, and not background.
   // What happens next depends on the status of the doAI variable - initially set to zero. If it's still zero,
   // nothing more happens, blobs are rendered 'as is', and we move on to the next frame.
   // doAI=1 means we're using the AI's main processing loop - which will identify and track blobs (setting their
   //  id values so the rendering code knows what to do with them) and carry out whatever actions the soccer
   //  code determines are needed.
   // doAI=2 is the loop used for bot-height calibration, it still calls the function that identifies blobs, so
   //  the blob ids are also set.   
   if (blobs)
   {
    STAGE_BEGIN();
    if (doAI==1) skynet.runAI(&skynet,blobs,NULL);
    else if (doAI==2) skynet.calibrate(&skynet,blobs);
    STAGE_END(ST_AI);
    STAGE_BEGIN();
    blobIm=renderBlobs(labIm,blobs);
    // Render anything in the display list
    dp=skynet.DPhead;
    while (dp)
    {
      if (dp->type==0)
      {
        drawBox(dp->x1-2,dp->y1-2,dp->x1+2,dp->y1+2,dp->R,dp->G,dp->B,blobIm);
        drawBox(dp->x1-1,dp->y1-1,dp->x1+1,dp->y1+1,dp->R,dp->G,dp->B,blobIm);
        drawBox(dp->x1-0,dp->y1-0,dp->x1+0,dp->y1+0,dp->R,dp->G,dp->B,blobIm);
      }
      else
      {
        drawLine(dp->x1,dp->y1,dp->x2-dp->x1,dp->y2-dp->y1,1,dp->R,dp->G,dp->B,blobIm);
      }
      dp=dp->next;
    }
    STAGE_END(ST_RENDER);
   }
   deleteImage(labIm);
  }
  g_dbg_nblobs = nblobs;
  STAGE_BEGIN();
  
  ////////////////////////////////////////////////////////////////////
  // Render whatever we are going to display onto the texture image
  // buffer used by OpenGL
  //////////////////////////////////////////////////////////////////// 
  if (H==NULL||toggleProc>0||gotCol==0)
  {
   // We don't have corners, or colour reference values for blobs, display input image.
   double ii,jj,dx,dy;
   dx=(double)sx/1024.0;
   dy=(double)sy/768.0;
#pragma omp parallel for schedule(dynamic,16) private(ii,jj,i,j)
   for (j=0;j<768;j++)
    for (i=0;i<1024;i++)
    {
     ii=i*dx;
     jj=j*dy;
     *(big+((i+((j+128)*1024))*3)+0)=*(frame_buffer+(((int)ii+(((int)jj)*sx))*3)+0);
     *(big+((i+((j+128)*1024))*3)+1)=*(frame_buffer+(((int)ii+(((int)jj)*sx))*3)+1);
     *(big+((i+((j+128)*1024))*3)+2)=*(frame_buffer+(((int)ii+(((int)jj)*sx))*3)+2);
    }
  }
  else if (blobIm==NULL)
  {
   // We have calibration from H but no blob image (possible if no
   // agents are on the field at the moment or the image processing
   // thresholds are improperly set.
   // Copy the rectified, background subtracted field image for display
   double ii,jj,dx,dy;
   dx=(double)sx/1024.0;
   dy=(double)sy/768.0;
#pragma omp parallel for schedule(dynamic,16) private(ii,jj,i,j)
    for (j=0;j<768;j++)
     for (i=0;i<1024;i++)
     {
      ii=i*dx;
      jj=j*dy;
      *(big+(((i)+((j+128)*1024))*3)+0)=*(fieldIm+(((int)ii+(((int)jj)*sx))*3)+0);
      *(big+(((i)+((j+128)*1024))*3)+1)=*(fieldIm+(((int)ii+(((int)jj)*sx))*3)+1);
      *(big+(((i)+((j+128)*1024))*3)+2)=*(fieldIm+(((int)ii+(((int)jj)*sx))*3)+2);
     }
  }
  else
  {
   // We have the H matrix and also detected blobs. Display the blob image
   double ii,jj,dx,dy;
   dx=(double)sx/1024.0;
   dy=(double)sy/768.0;
#pragma omp parallel for schedule(dynamic,16) private(ii,jj,i,j)
    for (j=0;j<768;j++)
     for (i=0;i<1024;i++)
     {
      ii=i*dx;
      jj=j*dy;
      *(big+(((i)+((j+128)*1024))*3)+0)=(unsigned char)((*(blobIm->layers[0]+(int)ii+((int)jj*blobIm->sx))));
      *(big+(((i)+((j+128)*1024))*3)+1)=(unsigned char)((*(blobIm->layers[1]+(int)ii+((int)jj*blobIm->sx))));
      *(big+(((i)+((j+128)*1024))*3)+2)=(unsigned char)((*(blobIm->layers[2]+(int)ii+((int)jj*blobIm->sx))));
     }
    // Periodic processed/annotated snapshot (LOGITEMS_ANNOTATED) - this is
    // blobIm AFTER the display-list boxes/lines above were drawn onto it,
    // i.e. exactly what the live display window shows (red/blue/ball
    // blobs + bounding boxes), not just the raw camera feed. Same
    // time-gating pattern as the LOGITEMS_CAMERA snapshot above.
    if (g_log_items & LOGITEMS_ANNOTATED) {
        static double next_proc_snap_s = 0;
        double now_s = stage_now_ms() / 1000.0;
        if (now_s >= next_proc_snap_s) {
            next_proc_snap_s = now_s + CAMERA_SNAPSHOT_PERIOD_S;
            char fname[320];
            snprintf(fname, sizeof(fname), "%s/processed/%ld.jpg", g_log_dir, (long)time(NULL));
            writeJPEG(fname, blobIm, 85);
        }
    }
    deleteImage(blobIm);
  }

  ///////////////////////////////////////////////////////////////////////////
  // Have OpenGL display our image for this frame
  ///////////////////////////////////////////////////////////////////////////
  // Clear the screen and depth buffers
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
  glMatrixMode(GL_MODELVIEW);
  glLoadIdentity();
  glEnable(GL_TEXTURE_2D);
  glDisable(GL_LIGHTING);

  if (frame==0)
  {
   glGenTextures( 1, &texture);
   glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
   glBindTexture( GL_TEXTURE_2D, texture);
   glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
   glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
   glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
   glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
   glTexEnvf( GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_DECAL);
   glTexImage2D (GL_TEXTURE_2D, 0, GL_RGB, 1024, 1024, 0, GL_RGB, GL_UNSIGNED_BYTE, big);
  }
  else
  {
   glBindTexture(GL_TEXTURE_2D, texture);
   glTexSubImage2D(GL_TEXTURE_2D,0,0,0,1024,1024,GL_RGB,GL_UNSIGNED_BYTE,big);
  }
  // Draw box bounding the viewing area
  glBegin (GL_QUADS);
  glTexCoord2f (0.0, 0.0);
  glVertex3f (0.0, 60.0, 0.0);
  glTexCoord2f (1.0, 0.0);
  glVertex3f (800.0, 60.0, 0.0);
  glTexCoord2f (1.0, 1.0);
  glVertex3f (800.0, 740.0, 0.0);
  glTexCoord2f (0.0, 1.0);
  glVertex3f (0.0, 740.0, 0.0);
  glEnd ();

  // Make sure all OpenGL commands are executed
  glFlush();
  // Swap buffers to enable smooth animation
  glutSwapBuffers();

  STAGE_END(ST_DISPLAY);
  // Clean Up - Do all the image processing, AI, and planning before this code
  frame++;

  // Tell glut window to update ls itself
  glutSetWindow(windowID);
  glutPostRedisplay();
}

/////////////////////////////////////////////////////////////////////////////////////
// Field processing functions:
//   - Field un-warping
//   - Homography computation
//   - Background subtraction
/////////////////////////////////////////////////////////////////////////////////////
void fieldUnwarp2()
{
 ////////////////////////////////////////////////////////////////////////////
 //
 // Same as fieldUnwarp() but loops over the input image, not the target.
 // This should allow us to capture any blob pixels that should map to the
 // image after correcting for height displacement.
 //
 // It requires the homography matrix H 
 //
 // Direct mapping - may leave some pixel holes here and there...
 ////////////////////////////////////////////////////////////////////////////
 int i,j,id;
 double px,py,pw;
 double dx,dy;
 double vx,vy,mx,my;
 unsigned char *fi;
 double r1,g1,b1,r2,g2,b2,r3,g3,b3,r4,g4,b4;
 double R,G,B,Hu,S,V,dmax,dmin,pink,adj;
 double dp0,dp1,dp2,dp3;
 double mx0,mx1,mx2,mx3,my0,my1,my2,my3;
 int huIdx;
 int chubby=1;      // Fill in center pixel +/- chubby pixels on either side, above, and below.
 
 if (Hinv==NULL) {fprintf(stderr,"fieldUnwarp2(): No homography matix data - something is wrong!\n"); return;}

 fi=fieldIm;
 memset(fi,0,sx*sy*3*sizeof(unsigned char));           // Needed here as we may not update most pixels!

 mx0=cos(Mhues[0]);                               // Reference colour directions, compute once only
 my0=sin(Mhues[0]);
 mx1=cos(Mhues[1]);
 my1=sin(Mhues[1]);
 mx2=cos(Mhues[2]);
 my2=sin(Mhues[2]);
 mx3=cos(Mhues[3]);
 my3=sin(Mhues[3]);
  
#pragma omp parallel for schedule(dynamic,32) private(i,j,px,py,pw,dx,dy,R,G,B,r1,g1,b1,r2,g2,b2,r3,g3,b3,r4,g4,b4)
 for (j=0;j<sy;j++)
  for (i=0;i<sx;i++)
  {
   R=(double)*(frame_buffer+((i+(j*sx))*3)+0);
   G=(double)*(frame_buffer+((i+(j*sx))*3)+1);
   B=(double)*(frame_buffer+((i+(j*sx))*3)+2);
   
   if (R+G+B>0)             // Only process pixels left on by bgsubtract3() - saves time!
   {       
    huIdx=-1;
    rgb2hsv(R/255.0,G/255.0,B/255.0,&Hu,&S,&V);
    vx=cos(Hu);
    vy=sin(Hu);     
    
    // Sanity checking - see if rgb2hsv is doing the right thing colour mapping.
 //   hsv2rgb(Hu,1.0,1.0,&R,&G,&B);
    
    // Greedily map this pixel to one of the reference hues, if it's close enough
    dp0=(mx0*vx)+(my0*vy);
    dp1=(mx1*vx)+(my1*vy);
    dp2=(mx2*vx)+(my2*vy);
    dp3=(mx3*vx)+(my3*vy);

    huIdx=-1;
    if (dp0>colAngThresh)
     if (dp0>dp1&&dp0>dp2&&dp0>dp3) huIdx=0;
    if (dp1>colAngThresh)
     if (dp1>dp0&&dp1>dp2&&dp1>dp3) huIdx=1;
    if (dp2>colAngThresh)
     if (dp2>dp0&&dp2>dp1&&dp2>dp3) huIdx=2;

    if (huIdx>=0 && huIdx<3 && S < colThresh + colClassDelta[huIdx]) huIdx=-1;   // per-colour saturation bar (the ball is paler than the jerseys)
    // Jerseys are bright (real ones read V 0.62-0.76); the dark blue-ish parts of our own robot (wheels, brick, cables) read V 0.22-0.26 and showed up as blue speckle around the red plate.
    // Such pixels are not jersey pixels. (The blob-level brightness gate already kept them from being tracked; this removes them from the image too.) env ROBOSOCCER_JERSEY_MIN_V overrides 0.35.
    { static double jmin=-1; if (jmin<0) { const char *e=getenv("ROBOSOCCER_JERSEY_MIN_V"); jmin=e?atof(e):0.35; } if ((huIdx==0||huIdx==1) && V<jmin) huIdx=-1; }

    // NOTE: This ignores any pixels that are not close to the reference hues - colAngThresh is the key
    //   control for this. Expect holes in the mapped image! blobDetect will have to clean that up.
          
    if (huIdx>=0)   // Convert only pixels whose hue matches a reference hue
    {
     // Re-map colour to pure colour based on reference hue
     R=Mrgb[huIdx][0];
     G=Mrgb[huIdx][1];
     B=Mrgb[huIdx][2];
                
     // Obtain coordinates for this pixel in the unwarped image
     px=((*(Hinv+0))*i) + ((*(Hinv+1))*j) + (*(Hinv+2));
     py=((*(Hinv+3))*i) + ((*(Hinv+4))*j) + (*(Hinv+5));
     pw=((*(Hinv+6))*i) + ((*(Hinv+7))*j) + (*(Hinv+8));
     px=px/pw;
     py=py/pw;
     dx=px-(int)px;
     dy=py-(int)py;
     adj=0; double adjx=0;
   
     // If calibration data exists for bot height, use it to adjust y location for the transformed pixel coordinate
     if (ref_Y[1]>-1e5&&got_Y==3&&gotCol==1&&heightAdj==1)
     {
      // This here is the tricky bit - if we have all the calibration data (bot height), this function will re-map the pixels
      // on the robot uniforms adjusted for robot height. To do this it uses the reference hues provided by the user, and
      // based on the matched hue it uses the corresponding bot's height adjustment data. This leaves the ball alone.
      // The adjustment is toggle-able via the U.I. use the '1' key to toggle this adjustment on/off

      // Old adjustment using middle and bottom of field   
/*
      if (huIdx==0)
      {
       dmax=(sy/2)-adj_Y[0][0];
       dmin=sy-adj_Y[1][0];
       pink=(dmax-dmin)/(sy/2);
       adj=dmin+((sy-py)*pink);
      }
      else if (huIdx==1)
      {
       dmax=(sy/2)-adj_Y[0][1];
       dmin=sy-adj_Y[1][1];
       pink=(dmax-dmin)/(sy/2);
       adj=dmin+((sy-py)*pink);
      }      
*/
      // Adjustment based on alignment with the ball - first sample is close to the top of the field, second sample is at the bottom,
      // bots should be fully within the field!
      // The offsets are stored by ROLE (slot 0 = our own bot, slot 1 = the opponent: see the capture code, which sorts the blobs by idtype 1 / 2), but the pixels are classified by
      // COLOUR (huIdx 0 = blue, 1 = red). The old code used slot = huIdx, which is only right when our bot is blue; with the red jersey (colour argument 1) the red pixels got the OPPONENT's
      // offsets and the blue ones ours, so the correction did the wrong thing. 2026-12-05.
      if (huIdx==0||huIdx==1)
      {
       int slot=(huIdx==botCol)?0:1;
       dmax=ref_Y[0]-adj_Y[0][slot];
       dmin=ref_Y[1]-adj_Y[1][slot];
       pink=(dmax-dmin)/(ref_Y[1]-ref_Y[0]);
       adj=dmin+((ref_Y[1]-py)*pink);
       adjx=parallax_x_adjust(pink,px);
      }
         
    } // End if (fabs...
     
     py=py+adj;
     px=px+adjx;
     if (px>sx-1) px=sx-1;
     if (px<0) px=0;
     if (py>sy-1) py=sy-1;
     if (py<0) py=0;
     
     // Fill in a fat pixel - to account for forward mapping gaps as well as noise in hue quantization
     // NOTE: This is likely a race condition with #pragma omp enabled. The order in which some pixels
     // are overwritten with a RGB value will depend on thread scheduling. This is also likely not
     // relevant... so let it be. 
     for (int py_i=((int)py)-chubby; py_i<=((int)py)+chubby; py_i++)
      for (int px_i=((int)px)-chubby; px_i<=((int)px)+chubby; px_i++)
       if (px_i>0&&px_i<sx&&py_i>0&&py_i<sy)
       {
        *(fi+((px_i+(py_i*sx))*3)+0)=(unsigned char)R;
        *(fi+((px_i+(py_i*sx))*3)+1)=(unsigned char)G;
        *(fi+((px_i+(py_i*sx))*3)+2)=(unsigned char)B;  
       }
        
    }       // End if (huIdx>=0)    
   }    // End if (R+G+B>0)
  }

}

double *getH(void)
{
 //////////////////////////////////////////////////////////////////////
 //
 // This function estimates the homography matrix H from the 4 corner
 // coordinates input by the user. These 4 corners are made to 
 // correspond to the 4 corners of the displayed rectangular image.
 //
 //////////////////////////////////////////////////////////////////////
 double cD[4],tcorners[4][2];
 double corners2[4][2];
 double A[8][9],B[8][8],b[8],Binv[8][8];
 double *U,*s,*V,*rv1;
 double *H;
 int i,j;

 corners2[0][0]=1.0;
 corners2[0][1]=1.0;
 corners2[1][0]=sx-1;
 corners2[1][1]=1.0;
 corners2[2][0]=sx-1;
 corners2[2][1]=sy-1;
 corners2[3][0]=1.0;
 corners2[3][1]=sy-1;
 
 for (i=0;i<4;i++)
 {
  A[(2*i)+0][0]=0;
  A[(2*i)+0][1]=0;
  A[(2*i)+0][2]=0;
  A[(2*i)+0][3]=-corners2[i][0];
  A[(2*i)+0][4]=-corners2[i][1];
  A[(2*i)+0][5]=-1;
  A[(2*i)+0][6]=corners2[i][0]*Mcorners[i][1];
  A[(2*i)+0][7]=corners2[i][1]*Mcorners[i][1];
  A[(2*i)+0][8]=Mcorners[i][1];
  A[(2*i)+1][0]=corners2[i][0];
  A[(2*i)+1][1]=corners2[i][1];
  A[(2*i)+1][2]=1;
  A[(2*i)+1][3]=0;
  A[(2*i)+1][4]=0;
  A[(2*i)+1][5]=0;
  A[(2*i)+1][6]=-corners2[i][0]*Mcorners[i][0];
  A[(2*i)+1][7]=-corners2[i][1]*Mcorners[i][0];
  A[(2*i)+1][8]=-Mcorners[i][0];
 }

 // Allocate memory for the homography!
 H=(double *)calloc(9,sizeof(double));	// H should be the last row of U

 U=NULL;
 s=NULL;
 V=NULL;
 rv1=NULL;

 SVD(&A[0][0],8,9,&U,&s,&V,&rv1);
 // A note on sizes: A is 8x9, SVD should return U is 8x8, S is 8x9 
 // (or in this case a vector with 9 values), and V is 9x9. However,
 // Tom's code returns an 8x8 U, and a 9x8 V! missing last column

 // Now, because V is not all there, we have to solve for the eigenvector in V
 // that lies along the null-space of A. It has to be orthogonal to the 8
 // eigenvectors we just got in V. It also has 9 entries but fortunately we
 // can fix the last one to 1. That leaves an 8x8 non-homogeneous system we
 // can solve directly for.

 for (i=0;i<8;i++)
  for (j=0; j<8; j++)
   B[i][j]=(*(V+i+(j*8)));
 for (j=0; j<8; j++)
  b[j]=(-(*(V+j+64)));

 free(U);
 free(s);
 free(V);

 // Compute B^-1
 U=NULL;
 s=NULL;
 V=NULL;
 rv1=NULL;
 SVD(&B[0][0],8,8,&U,&s,&V,&rv1);
 InvertMatrix(U,s,V,8,&Binv[0][0]);
 free(U);
 free(s);
 free(V);

 // Finally, compute the eigenvector's first 8 entries
 for (i=0;i<8;i++)
 {
  *(H+i)=0;
  for (j=0; j<8;j++) (*(H+i))+=Binv[i][j]*b[j];
 }
 *(H+8)=1.0;
 
 fprintf(stderr,"Homography martrix:\n");
 fprintf(stderr,"hh=[%f %f %f\n",*(H),*(H+1),*(H+2));
 fprintf(stderr,"%f %f %f\n",*(H+3),*(H+4),*(H+5));
 fprintf(stderr,"%f %f %f\n];\n",*(H+6),*(H+7),*(H+8));
 
 for (i=0;i<4;i++)
 {
  memset(&cD[0],0,4*sizeof(double));
  cD[0]=((*(H+0))*corners2[i][0])+((*(H+1))*corners2[i][1])+((*(H+2)));
  cD[1]=((*(H+3))*corners2[i][0])+((*(H+4))*corners2[i][1])+((*(H+5)));
  cD[2]=((*(H+6))*corners2[i][0])+((*(H+7))*corners2[i][1])+((*(H+8)));
  fprintf(stderr,"Converts (%f,%f) to (%f,%f)\n",corners2[i][0],corners2[i][1],\
          cD[0]/cD[2],cD[1]/cD[2]);
 }
 return(H);
}

void bgSubtract3()
{
 ///////////////////////////////////////////////////////////////////////////////
 //
 // This function performs background subtraction. This changes the contents of
 //  the frame buffer!
 //
 // Pixels that are zeroed out include:
 //   - Any whose difference w.r.t. background is less than the specified bgThress (which is
 //     user controlled through the GUI)
 //   - Any whose saturation value is less than a the specified threshold (colThresh, also
 //     controlled via the GUI)
 //
 ///////////////////////////////////////////////////////////////////////////////

 int j,i;
 double r,g,b,R,G,B,dd;
 double Hu,S,V;
 double scl;
 char line[1024];
 FILE *f;
  
 if (!gotbg) return;
#pragma omp parallel for schedule(dynamic,32) private(i,j,r,g,b,R,G,B,dd,scl,Hu,S,V)
 for (j=0;j<sy; j++)
  for (i=0; i<sx; i++)
  {   
   r=(double)*(frame_buffer+((i+(j*sx))*3)+0);
   g=(double)*(frame_buffer+((i+(j*sx))*3)+1);
   b=(double)*(frame_buffer+((i+(j*sx))*3)+2);

   R=(double)bgIm[((i+(j*sx))*3)+0];
   G=(double)bgIm[((i+(j*sx))*3)+1];
   B=(double)bgIm[((i+(j*sx))*3)+2];
   
   // HSV conversion
   if (r>g&&r>b) V=r; else if (g>b) V=g; else V=b;
   if (V==0) S=0; else if (r<g&&r<b) S=(V-r)/V; else if (g<b) S=(V-g)/V; else S=(V-b)/V;
      
   // Attempt to adjust for shadows by computing a uniform brightness adjustment factor
   // shadows are free, said David
   scl=G/g;
//   if (scl<1) scl=1;
   r*=scl;
   g*=scl;
   b*=scl;
   
   // Compute magnitude of difference w.r.t. background image
   dd=(r-R)*(r-R);
   dd+=(g-G)*(g-G);
   dd+=(b-B)*(b-B);

   // Zero out background pixels and pixels that are not saturated (everything except uniforms/ball)
   if (dd<bgThresh||S<colThresh)
   {
    *(frame_buffer+((i+(j*sx))*3)+0)=0;
    *(frame_buffer+((i+(j*sx))*3)+1)=0;
    *(frame_buffer+((i+(j*sx))*3)+2)=0;
   }
  }
  
}

///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Blob detection and rendering
//
///////////////////////////////////////////////////////////////////////////////////////////////////
void releaseBlobs(struct blob *blobList)
{
 // Deletes a linked list of blobs
 struct blob *p,*q;
 p=blobList;
 while(p)
 {
  q=p->next;
  free(p);
  p=q;
 }
}

struct image *blobDetect2(struct blob **blob_list, int *nblobs)
{
 /////////////////////////////////////////////////////////////////////////////////////////////////
 //
 // This function does blob detection on the rectified field image (after background subtraction)
 // and generates:
 // - A label image, with a unique label for pixels in each blob (sx * sy * 1 layer)
 // - A list of blob data structures with suitably estimated values (though note that some of
 //   the blob data values are filled-in by the AI code later on)
 // - The number of blobs found
 // 
 // NOTE 1: This function will ignore tiny blobs
 // NOTE 2: The list of blobs is created from scratch for each frame - blobs are not persistent, nor 
 //                  will they be at the same list position each frame.
 /////////////////////////////////////////////////////////////////////////////////////////////////
 int *pixStack;
 int i,j,x,y;
 int mix,miy,mx,my;
 int lab;
 double R,G,B;
 double Hu,S,V,C;
 double Hx,Hy;
 double tH,tS,tV,tC;
 double tHx,tHy;
 double Hacc,Sacc,Vacc;
 double Ra,Ga,Ba;
 double xc,yc, oy1, oy2;
 int pixcnt;
 int *stack;
 int stackPtr;
 struct image *labIm, *tmpIm, *tmpIm2, *huIm, *huIm2;
 struct blob *bl;
 unsigned char *upFld;
 double cov[2][2],T,D,L1,L2;
 double refH[4];
 char line[1024];
 struct kernel *kern;
 double hx0,hx1,hx2,hx3,hy0,hy1,hy2,hy3;
 double dp0,dp1,dp2,dp3;
 int chubby=0;
 int huIdx;
 
 // Get reference vectors for calibrated hue values
 hx0=cos(Mhues[0]);
 hy0=sin(Mhues[0]);
 hx1=cos(Mhues[1]);
 hy1=sin(Mhues[1]);
 hx2=cos(Mhues[2]);
 hy2=sin(Mhues[2]);
 hx3=cos(Mhues[3]);
 hy3=sin(Mhues[3]);

 kern=GaussKernel(1.5);       // Mind the sigma here - 2 seemed to be too much!
 
 // Clear any previous list of blobs, initialize pixel stack
 if (*(blob_list)!=NULL)
 {
  releaseBlobs(*(blob_list));
  *(blob_list)=NULL;
 }
 pixStack=(int *)calloc(sx*sy*2,sizeof(int));
 if (pixStack==NULL) 
 {
     fprintf(stderr,"blobDetect2(): Out of Memory!\n");
 }

 // Assumed: Pixels in the input fieldIm that have non-zero RGB values are foreground
 labIm=newImage(sx,sy,1);				       // 1-layer labels image
 tmpIm=imageFromBuffer(fieldIm,sx,sy,3);
#ifdef __DEBUG
 writePPM("tmpIm.ppm",tmpIm);
#endif 

 // Filter background subtracted, saturation thresholded map to make smoother blobs
 tmpIm2=convolve_x(tmpIm,kern);
 deleteImage(tmpIm);
 tmpIm=convolve_y(tmpIm2,kern);
 deleteImage(tmpIm2);

 // **DEBUG** Update fieldIm so we can see what this thing is doing.
// upFld=bufferFromIm(tmpIm);
// for (i=0; i<sx*sy; i++)
//  *(fieldIm+i)=*(upFld+i);
// free(upFld);

 stack=&pixStack[0];
 lab=1;		

 // NOTE ****  The pixel colour/HSV accumulators may be unnecessary - we can replace them with the reference hue
 //            from calibration, S=1, V=1, and the corresponding RGB values -> perfect blob display regardless of
 //            field illumination/camera settings!
  
 // Visit each pixel and try to grow a blob from it if it has a non-zero value - this uses simple floodfill
 for (j=0;j<sy;j++)
  for (i=0;i<sx;i++)
  {
   R=*(tmpIm->layers[0]+i+(j*sx));
   G=*(tmpIm->layers[1]+i+(j*sx));
   B=*(tmpIm->layers[2]+i+(j*sx));
   Hacc=0;
   Sacc=0;
   Vacc=0;
      
   if (R+G+B>0)     // Found unlabeled pixel - possible concern is the pixel is at a region edge, hue may not be stable.
   {                // a better approach would do a bit of hill-climbing to get to a stable hue with high saturation.
    // Obtainn HSV components and color vector
    rgb2hsv(R/255.0,G/255.0,B/255.0,&Hu,&S,&V);
    Hx=cos(Hu);
    Hy=sin(Hu);
    dp0=(Hx*hx0)+(Hy*hy0);
    dp1=(Hx*hx1)+(Hy*hy1);
    dp2=(Hx*hx2)+(Hy*hy2);
    dp3=(Hx*hx3)+(Hy*hy3);

    // Ignore any pixels that are not close enough to a reference hue, and whose similarity to the reference hue is not greater than similarity w.r.t. background hue
    // threshold is high because fieldUnwarp remaps pixels to reference hues - the hue should be in fact identical...
    if ((dp0>.99&&dp0>dp3)||\
        (dp1>.99&&dp1>dp3)||\
        (dp2>.99&&dp2>dp3))
    {    
     stackPtr=1;
     *(stack+(2*stackPtr))=i;
     *(stack+(2*stackPtr)+1)=j;
     *(tmpIm->layers[0]+i+(j*sx)) = -(*(tmpIm->layers[0]+i+(j*sx)));
     *(tmpIm->layers[1]+i+(j*sx)) = -(*(tmpIm->layers[1]+i+(j*sx)));
     *(tmpIm->layers[2]+i+(j*sx)) = -(*(tmpIm->layers[2]+i+(j*sx)));
     Ra=0;
     Ga=0;
     Ba=0;
     xc=0;
     yc=0;
     mix=10000;
     miy=10000;
     mx=-10000;
     my=-10000;
     pixcnt=0;
     while (stackPtr>0)
     {
      if (stackPtr>=sx*sy) {fprintf(stderr,"blobDetect2(): **** Busted the stack! label image is NOT valid ****\n"); return labIm;};
      x=*(stack+(2*stackPtr));
      y=*(stack+(2*stackPtr)+1);
      stackPtr--;
      *(labIm->layers[0]+x+(y*labIm->sx))=lab;
      R=-(*(tmpIm->layers[0]+x+(y*tmpIm->sx)));
      G=-(*(tmpIm->layers[1]+x+(y*tmpIm->sx)));
      B=-(*(tmpIm->layers[2]+x+(y*tmpIm->sx)));
      Ra+=R;
      Ga+=G;
      Ba+=B;
      xc+=x;
      yc+=y;
      rgb2hsv(R/255.0,G/255.0,B/255.0,&Hu,&S,&V);
      Hacc+=Hu;
      Sacc+=S;
      Vacc+=V;
      pixcnt++;
      *(tmpIm->layers[0]+x+(y*sx)) = 0;
      *(tmpIm->layers[1]+x+(y*sx)) = 0;
      *(tmpIm->layers[2]+x+(y*sx)) = 0;
      if (mix>x) mix=x;
      if (miy>y) miy=y;
      if (mx<x) mx=x;
      if (my<y) my=y;

      // Check neighbours
      if (y>0)
      {
       R=*(tmpIm->layers[0]+x+((y-1)*sx));
       G=*(tmpIm->layers[1]+x+((y-1)*sx));
       B=*(tmpIm->layers[2]+x+((y-1)*sx));
       if (R+G+B>0)
       {
        rgb2hsv(R/255.0,G/255.0,B/255.0,&tH,&tS,&tV);
        tHx=cos(tH);
        tHy=sin(tH);
        if (((tHx*Hx)+(tHy*Hy))>colAngThresh)
        {
         stackPtr++;
         *(stack+(2*stackPtr))=x;
         *(stack+(2*stackPtr)+1)=y-1;
         *(tmpIm->layers[0]+x+((y-1)*sx)) *= -1.0;
         *(tmpIm->layers[1]+x+((y-1)*sx)) *= -1.0;
         *(tmpIm->layers[2]+x+((y-1)*sx)) *= -1.0;
        }
       }
      }
      if (x<sx-1)
      {
       R=*(tmpIm->layers[0]+x+1+(y*sx));
       G=*(tmpIm->layers[1]+x+1+(y*sx));
       B=*(tmpIm->layers[2]+x+1+(y*sx));
       if (R+G+B>0)
       {
        rgb2hsv(R/255.0,G/255.0,B/255.0,&tH,&tS,&tV);
        tHx=cos(tH);
        tHy=sin(tH);
        if (((tHx*Hx)+(tHy*Hy))>colAngThresh)
        {
         stackPtr++;
         *(stack+(2*stackPtr))=x+1;
         *(stack+(2*stackPtr)+1)=y;
         *(tmpIm->layers[0]+x+1+(y*sx)) *= -1.0;
         *(tmpIm->layers[1]+x+1+(y*sx)) *= -1.0;
         *(tmpIm->layers[2]+x+1+(y*sx)) *= -1.0;
        }
       }
      }
      if (y<sy-1)
      {
       R=*(tmpIm->layers[0]+x+((y+1)*sx));
       G=*(tmpIm->layers[1]+x+((y+1)*sx));
       B=*(tmpIm->layers[2]+x+((y+1)*sx));
       if (R+G+B>0)
       {
        rgb2hsv(R/255.0,G/255.0,B/255.0,&tH,&tS,&tV);
        tHx=cos(tH);
        tHy=sin(tH);
        if (((tHx*Hx)+(tHy*Hy))>colAngThresh)
        {
         stackPtr++;
         *(stack+(2*stackPtr))=x;
         *(stack+(2*stackPtr)+1)=y+1;
         *(tmpIm->layers[0]+x+((y+1)*sx)) *= -1.0;
         *(tmpIm->layers[1]+x+((y+1)*sx)) *= -1.0;
         *(tmpIm->layers[2]+x+((y+1)*sx)) *= -1.0;
        }
       }
      }
      if (x>0)
      {
       R=*(tmpIm->layers[0]+x-1+(y*sx));
       G=*(tmpIm->layers[1]+x-1+(y*sx));
       B=*(tmpIm->layers[2]+x-1+(y*sx));
       if (R+G+B>0)
       {
        rgb2hsv(R/255.0,G/255.0,B/255.0,&tH,&tS,&tV);
        tHx=cos(tH);
        tHy=sin(tH);
        if (((tHx*Hx)+(tHy*Hy))>colAngThresh)
        {
         stackPtr++;
         *(stack+(2*stackPtr))=x-1;
         *(stack+(2*stackPtr)+1)=y;
         *(tmpIm->layers[0]+x-1+(y*sx)) *= -1.0;
         *(tmpIm->layers[1]+x-1+(y*sx)) *= -1.0;
         *(tmpIm->layers[2]+x-1+(y*sx)) *= -1.0;
        }
       }
      }
      // Added support for diagonal neighbours. Without these, a single-pixel diagonal gap 
      // splits what is physically one blob into two separate labels, since 4-way
      // connectivity never passes through a diagonal gap. This **could** protect us if
      // we're at a weird angle and the jersey almost splits into two but hangs by a thread.
      if (x>0&&y>0) {
        R=*(tmpIm->layers[0]+x-1+((y-1)*sx));
        G=*(tmpIm->layers[1]+x-1+((y-1)*sx));
        B=*(tmpIm->layers[2]+x-1+((y-1)*sx));
        if (R+G+B>0) {
          rgb2hsv(R/255.0,G/255.0,B/255.0,&tH,&tS,&tV);
          tHx=cos(tH);
          tHy=sin(tH);
          if (((tHx*Hx)+(tHy*Hy))>colAngThresh) {
            stackPtr++;
            *(stack+(2*stackPtr))=x-1;
            *(stack+(2*stackPtr)+1)=y-1;
            *(tmpIm->layers[0]+x-1+((y-1)*sx)) *= -1.0;
            *(tmpIm->layers[1]+x-1+((y-1)*sx)) *= -1.0;
            *(tmpIm->layers[2]+x-1+((y-1)*sx)) *= -1.0;
          }
        }
      }
      if (x<sx-1&&y>0) {
       R=*(tmpIm->layers[0]+x+1+((y-1)*sx));
       G=*(tmpIm->layers[1]+x+1+((y-1)*sx));
       B=*(tmpIm->layers[2]+x+1+((y-1)*sx));
       if (R+G+B>0) {
        rgb2hsv(R/255.0,G/255.0,B/255.0,&tH,&tS,&tV);
        tHx=cos(tH);
        tHy=sin(tH);
        if (((tHx*Hx)+(tHy*Hy))>colAngThresh) {
         stackPtr++;
         *(stack+(2*stackPtr))=x+1;
         *(stack+(2*stackPtr)+1)=y-1;
         *(tmpIm->layers[0]+x+1+((y-1)*sx)) *= -1.0;
         *(tmpIm->layers[1]+x+1+((y-1)*sx)) *= -1.0;
         *(tmpIm->layers[2]+x+1+((y-1)*sx)) *= -1.0;
        }
       }
      }
      if (x>0&&y<sy-1) {
       R=*(tmpIm->layers[0]+x-1+((y+1)*sx));
       G=*(tmpIm->layers[1]+x-1+((y+1)*sx));
       B=*(tmpIm->layers[2]+x-1+((y+1)*sx));
       if (R+G+B>0) {
        rgb2hsv(R/255.0,G/255.0,B/255.0,&tH,&tS,&tV);
        tHx=cos(tH);
        tHy=sin(tH);
        if (((tHx*Hx)+(tHy*Hy))>colAngThresh) {
         stackPtr++;
         *(stack+(2*stackPtr))=x-1;
         *(stack+(2*stackPtr)+1)=y+1;
         *(tmpIm->layers[0]+x-1+((y+1)*sx)) *= -1.0;
         *(tmpIm->layers[1]+x-1+((y+1)*sx)) *= -1.0;
         *(tmpIm->layers[2]+x-1+((y+1)*sx)) *= -1.0;
        }
       }
      }
      if (x<sx-1&&y<sy-1) {
       R=*(tmpIm->layers[0]+x+1+((y+1)*sx));
       G=*(tmpIm->layers[1]+x+1+((y+1)*sx));
       B=*(tmpIm->layers[2]+x+1+((y+1)*sx));
       if (R+G+B>0) {
        rgb2hsv(R/255.0,G/255.0,B/255.0,&tH,&tS,&tV);
        tHx=cos(tH);
        tHy=sin(tH);
        if (((tHx*Hx)+(tHy*Hy))>colAngThresh) {
         stackPtr++;
         *(stack+(2*stackPtr))=x+1;
         *(stack+(2*stackPtr)+1)=y+1;
         *(tmpIm->layers[0]+x+1+((y+1)*sx)) *= -1.0;
         *(tmpIm->layers[1]+x+1+((y+1)*sx)) *= -1.0;
         *(tmpIm->layers[2]+x+1+((y+1)*sx)) *= -1.0;
        }
       }
      }
     }	// End while

     if (pixcnt>MIN_BLOB_SIZE)
     {
      // If the size of the blob is greater than a small threshold, inset it in the
      // blob list and fill-out the blob data structure.
      Ra/=pixcnt;            // Average RGB values
      Ga/=pixcnt;
      Ba/=pixcnt;
      xc/=pixcnt;            // Centroid of the blob
      yc/=pixcnt;
      Hacc/=pixcnt;          // Average HSV values
      Sacc/=pixcnt;
      Vacc/=pixcnt;
      bl=(struct blob *)calloc(1,sizeof(struct blob));
      bl->label=lab;         // Label for this blob (a unique int ID, not related to color)
      bl->vx=0;              // Velocity and motion vectors *THESE ARE UPDATED BY THE AI*
      bl->vy=0;
      bl->mx=0;
      bl->my=0;
      bl->cx=xc;             // Blob center location
      bl->cy=yc;
      bl->size=pixcnt;       // Size in pixels
      bl->x1=mix;            // Bounding box (top-left -> bottom-right)
      bl->y1=miy;
      bl->x2=mx;
      bl->y2=my;
      bl->R=Ra;              // Blob RGB color
      bl->G=Ga;
      bl->B=Ba;
      bl->H=Hacc;            // Blob HSV color
      bl->S=Sacc;
      bl->V=Vacc;
      bl->next=NULL;
      bl->idtype=0;          // Set by the AI to indicate if this blob is an agent, and which agent it is
      // Insert into linked list of detected blobs.
      if (*(blob_list)==NULL) *(blob_list)=bl;
      else {bl->next=(*(blob_list))->next; (*(blob_list))->next=bl;}     
     }
     lab++;
    
    }    // End if (((Hx...
   }    // End if (R+G+B>0)
  }   // End for i

 deleteImage(tmpIm);

 // Count number of blobs found
 bl=*blob_list;
 *(nblobs)=0;
 while (bl!=NULL)
 {
  *nblobs=(*nblobs) + 1;  
  bl=bl->next;
 }
 
 // Compute blob direction for each blob
 bl=*blob_list;
 while (bl!=NULL)
 {
  memset(&cov[0][0],0,4*sizeof(double));
  for (j=bl->y1;j<=bl->y2;j++)
   for (i=bl->x1;i<=bl->x2;i++)
    if (*(labIm->layers[0]+i+(j*labIm->sx))==bl->label)
    {
     xc=i-bl->cx;
     yc=j-bl->cy;
     cov[0][0]+=(xc*xc);
     cov[1][1]+=(yc*yc);
     cov[0][1]+=(yc*xc);
     cov[1][0]+=(xc*yc);
    }
  cov[0][0]/=bl->size;
  cov[0][1]/=bl->size;
  cov[1][0]/=bl->size;
  cov[1][1]/=bl->size;
  T=cov[0][0]+cov[1][1];
  D=(cov[0][0]*cov[1][1])-(cov[1][0]*cov[0][1]);
  L1=(.5*T)+sqrt(((T*T)/4)-D);
  L2=(.5*T)-sqrt(((T*T)/4)-D);
  if (fabs(L1)>fabs(L2))
  {
   bl->dx=L1-cov[1][1];
   bl->dy=cov[1][0];
  }
  else
  {
   bl->dx=L2-cov[1][1];
   bl->dy=cov[1][0];
  } 
  T=sqrt((bl->dx*bl->dx)+(bl->dy*bl->dy));
  bl->dx/=T;
  bl->dy/=T;

  // Finally, if we have offset correction data, store it in the blob
  if (got_Y==3&&adj_Y[0][0]>-1e5)
   memcpy(&bl->adj_Y[0][0],&adj_Y[0][0],4*sizeof(double));
  else
   memset(&bl->adj_Y[0][0],0,4*sizeof(double));

  bl=bl->next;
 }
 
 deleteKernel(kern);
 free(pixStack);
 
#ifdef __DEBUG
 unsigned char *tmpCol=(unsigned char *)calloc(lab*3,sizeof(unsigned char));
 unsigned char *tmpPic=(unsigned char *)calloc(sx*sy*3,sizeof(unsigned char));
 int ll;
 for (int ii=0; ii<lab; ii++)
 {
     *(tmpCol+(3*ii)+0)=(unsigned char)(254.0*drand48());
     *(tmpCol+(3*ii)+1)=(unsigned char)(254.0*drand48());
     *(tmpCol+(3*ii)+2)=(unsigned char)(254.0*drand48());
 }
 for (int jj=0; jj<labIm->sy; jj++)
     for (int ii=0; ii<labIm->sx; ii++)
     {
        ll=*(labIm->layers[0]+ii+(jj*labIm->sx));
        if (ll>0)
        {
            *(tmpPic+((ii+(jj*sx))*3)+0)=*(tmpCol+(3*ll)+0);
            *(tmpPic+((ii+(jj*sx))*3)+1)=*(tmpCol+(3*ll)+1);
            *(tmpPic+((ii+(jj*sx))*3)+2)=*(tmpCol+(3*ll)+2);            
        }
     }
 tmpIm2=imageFromBuffer(tmpPic,sx,sy,3);
 writePPM("Labels.ppm",tmpIm2);
 deleteImage(tmpIm2);
 free(tmpPic);
 free(tmpCol);
#endif 
 
 return(labIm);
} 

struct image *renderBlobs(struct image *labels, struct blob *list)
{
 //////////////////////////////////////////////////////////////////////////////////////////////
 //
 // This function renders an image with the blobs and geometric information provided by the
 // AI code (provided the AI is toggled-on and has estimated the corresponding values for
 // the blobs).
 //
 // - It renders each blob as a uniform-colored region
 // - It draws bounding boxes
 // - It draws crosshairs at the centers of blobs (or perspective-corrected crosshairs
 //   indicating the estimated location of the bots)
 // - It draws heading and orientation vectors
 //
 // NOTE: This function is also in charge of updating the calibration data for perspective
 //       projection error correction while the user is calibrating for Y offset error.
 //////////////////////////////////////////////////////////////////////////////////////////////

 int i,j;
 struct blob *p, *q;
 struct image *blobIm;
 double cR,cG,cB;
 double *labRGB;
 int maxLab,lab;
 FILE *f;

 if (list==NULL) return(NULL);

 // Find maximum label for this round
 maxLab=-1;
 p=list;
 while (p!=NULL) {if (p->label>maxLab) maxLab=p->label; p=p->next;}

 labRGB=(double *)calloc(3*(maxLab+1),sizeof(double));
 if (labRGB==NULL) return(NULL);
 p=list;
 while (p!=NULL)
 {
  if (*(labRGB+((p->label)*3)+0)==0)
  {
   *(labRGB+((p->label)*3)+0)=p->R;
   *(labRGB+((p->label)*3)+1)=p->G;
   *(labRGB+((p->label)*3)+2)=p->B;
  }
  p=p->next;
 }

 blobIm=imageFromBuffer(fieldIm,sx,sy,3);
 
#ifdef __DEBUG
 writePPM("BlobIm_start.ppm",blobIm);
#endif
 
 // Uniform coloured blobs - colour is average colour of the corresponding region in the image  
#pragma omp parallel for schedule(dynamic,32) private(i,j)
 for (j=0;j<sy;j++)
  for (i=0;i<sx;i++)
  {
   if (*(labels->layers[0]+i+(j*labels->sx))!=0)
   {
    lab=*(labels->layers[0]+i+(j*labels->sx));
    *(blobIm->layers[0]+i+(j*blobIm->sx))=*(labRGB+(3*lab)+0);
    *(blobIm->layers[1]+i+(j*blobIm->sx))=*(labRGB+(3*lab)+1);
    *(blobIm->layers[2]+i+(j*blobIm->sx))=*(labRGB+(3*lab)+2);
   }
  }

#ifdef __DEBUG
 writePPM("BlobIm_blobs.ppm",blobIm);
#endif
    
 // Draw bounding boxes & cross-hairs 
 p=list;
 while (p!=NULL)
 {
  if (p->idtype>0)
  {
   if (p->idtype==3)		// This blob is the ball
   {
    cR=255.0;
    cG=255.0;
    cB=32.0;
    drawLine(p->cx-1,p->cy,p->mx,p->my,55,cR,cG,cB,blobIm);
    drawLine(p->cx,p->cy-1,p->mx,p->my,55,cR,cG,cB,blobIm);
    drawLine(p->cx+1,p->cy,p->mx,p->my,55,cR,cG,cB,blobIm);
    drawLine(p->cx,p->cy+1,p->mx,p->my,55,cR,cG,cB,blobIm);
    drawLine(p->cx,p->cy,p->mx,p->my,55,cR,cG,cB,blobIm);
    cR=255;
    cG=255;
    cB=0;
    if (got_Y==1&&ref_Y[0]<-1e5)        // Catch all reference values ar top
    {
     ref_Y[0]=p->cy;
     q=list;
     while (q!=NULL)
     {
      if (q->idtype==1)
       if (adj_Y[0][0]<-1e5)
        adj_Y[0][0]=q->cy;
      if (q->idtype==2)
       if (adj_Y[0][1]<-1e5)
        adj_Y[0][1]=q->cy;
      q=q->next;
     }
     if (adj_Y[0][1]<-1e-5) adj_Y[0][1]=adj_Y[0][0];
    }
    if (got_Y==2&&ref_Y[1]<-1e5)        // Catch all reference values at bottom
    {
     ref_Y[1]=p->cy;
     q=list;
     while (q!=NULL)
     {
      if (q->idtype==1)
       if (adj_Y[1][0]<-1e5)
        adj_Y[1][0]=q->cy;
      if (q->idtype==2)
       if (adj_Y[1][1]<-1e5)
        adj_Y[1][1]=q->cy;
      q=q->next;
     }
     if (adj_Y[1][1]<-1e-5) adj_Y[1][1]=adj_Y[1][0];
    }
   }
   else if (p->idtype==1)	// This blob is our own bot
   {
    cR=255.0;
    cG=255.0;
    cB=32.0;
    drawLine(p->cx-1,p->cy,p->mx,p->my,55,cR,cG,cB,blobIm);
    drawLine(p->cx,p->cy-1,p->mx,p->my,55,cR,cG,cB,blobIm);
    drawLine(p->cx+1,p->cy,p->mx,p->my,55,cR,cG,cB,blobIm);
    drawLine(p->cx,p->cy+1,p->mx,p->my,55,cR,cG,cB,blobIm);
    drawLine(p->cx,p->cy,p->mx,p->my,55,cR,cG,cB,blobIm);
    cR=32;
    cG=255;                     // Green box around our bot
    cB=32;
   }
   else if (p->idtype==2)	// This blob is the opponent
   {
    cR=255.0;
    cG=255.0;
    cB=255.0;
    drawLine(p->cx-1,p->cy,p->mx,p->my,55,cR,cG,cB,blobIm);
    drawLine(p->cx,p->cy-1,p->mx,p->my,55,cR,cG,cB,blobIm);
    drawLine(p->cx+1,p->cy,p->mx,p->my,55,cR,cG,cB,blobIm);
    drawLine(p->cx,p->cy+1,p->mx,p->my,55,cR,cG,cB,blobIm);
    drawLine(p->cx,p->cy,p->mx,p->my,55,cR,cG,cB,blobIm);
    cR=255;
    cG=32;                      // Purple box around opponent
    cB=255;
   }
   drawBox(p->x1-1,p->y1,p->x2-1,p->y2,cR,cG,cB,blobIm);
   drawBox(p->x1+1,p->y1,p->x2+1,p->y2,cR,cG,cB,blobIm);
   drawBox(p->x1,p->y1-1,p->x2,p->y2-1,cR,cG,cB,blobIm);
   drawBox(p->x1,p->y1+1,p->x2,p->y2+1,cR,cG,cB,blobIm);
   drawBox(p->x1,p->y1,p->x2,p->y2,cR,cG,cB,blobIm);

   drawCross(p->cx-1,p->cy,64,64,64,15,blobIm);
   drawCross(p->cx+1,p->cy,64,64,64,15,blobIm);
   drawCross(p->cx,p->cy-1,128,128,128,15,blobIm);
   drawCross(p->cx,p->cy+1,128,128,128,15,blobIm);
   drawCross(p->cx,p->cy,255,255,255,15,blobIm);

   drawLine(p->cx-1,p->cy,p->dx,p->dy,55,255,255,255,blobIm);
   drawLine(p->cx,p->cy-1,p->dx,p->dy,55,255,255,255,blobIm);
   drawLine(p->cx+1,p->cy,p->dx,p->dy,55,255,255,255,blobIm);
   drawLine(p->cx,p->cy+1,p->dx,p->dy,55,255,255,255,blobIm);
   drawLine(p->cx,p->cy,p->dx,p->dy,55,255,255,255,blobIm);
  }
  p=p->next;
 }

#ifdef __DEBUG
 writePPM("BlobIm_graphics.ppm",blobIm);
#endif
  
 if (got_Y==2&&ref_Y[1]>-1e5&&ref_Y[0]>-1e5&&adj_Y[0][0]>-1e5&&adj_Y[0][1]>-1e5&&adj_Y[1][0]>-1e5&&adj_Y[1][1]>-1e5)
 {
  fprintf(stderr,"Saving offsets for perspective correction.\n");
  fprintf(stderr,"Adjustment amounts for bot 1\n");
  fprintf(stderr,"At upper-field (h=%f), bot is at %f, adjustment=%f\n",ref_Y[0],adj_Y[0][0],ref_Y[0]-adj_Y[0][0]);
  fprintf(stderr,"At lower-field (h=%f), bot is at %f, adjustment=%f\n",ref_Y[1],adj_Y[1][0],ref_Y[1]-adj_Y[1][0]);
  fprintf(stderr,"Adjustment amounts for bot 2\n");
  fprintf(stderr,"At upper-field (h=%f), bot is at %f, adjustment=%f\n",ref_Y[0],adj_Y[0][1],ref_Y[0]-adj_Y[0][1]);
  fprintf(stderr,"At lower-field (h=%f), bot is at %f, adjustment=%f\n",ref_Y[1],adj_Y[1][1],ref_Y[1]-adj_Y[1][1]);
  f=fopen("offsets.dat","w");
  fwrite(&adj_Y[0][0],4*sizeof(double),1,f);
  fwrite(&ref_Y[0],2*sizeof(double),1,f);
  fclose(f);
  got_Y=3;				// Complete! we have offset calibration data
  doAI=0;				// End calibration loop
 }
 else if (got_Y==2&&ref_Y[1]>-1e5)
 {
  fprintf(stderr,"Something is amiss - should have captured calibration data for the bots, but some values are missing.\n");
  fprintf(stderr,"Please try the calibration process again\n");
  got_Y=0;
  ref_Y[0]=-1e6;
  ref_Y[1]=-1e6;
  adj_Y[0][0]=-1e6;
  adj_Y[0][1]=-1e6;
  adj_Y[1][0]=-1e6;
  adj_Y[1][1]=-1e6;
  doAI=0;
 }

 free(labRGB);
 return(blobIm);
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////
//
// A few miscellaneous drawing functions to overlay stuff onto images
// We can draw: lines, boxes, and crosses onto images stored in an image data structure
//              crosses onto an image stored as a framebuffer
////////////////////////////////////////////////////////////////////////////////////////////////////////////
void drawLine(int x1, int y1, double vx, double vy, double scale, double R, double G, double B, struct image *dst)
{
 int i,j;
 double len;
 double l;

 len=sqrt((vx*vx)+(vy*vy));
 vx=vx/len;
 vy=vy/len;

 for (l=0;l<=len*scale;l++)
 {
  i=(int)(x1+(l*vx));
  j=(int)(y1+(l*vy));
  if (i>=0&&i<dst->sx&&j>=0&&j<dst->sy)
  {
   *(dst->layers[0]+i+(j*dst->sx))=R;
   *(dst->layers[1]+i+(j*dst->sx))=G;
   *(dst->layers[2]+i+(j*dst->sx))=B;
  }
 }

}
 
void drawBox(int x1, int y1, int x2, int y2, double R, double G, double B, struct image *dst)
{
 int i,j;

 for (i=x1;i<=x2;i++)
 {
  if (i>=0&&i<dst->sx)
  {
   if (y1>=0&&y1<dst->sy)
   {
    *(dst->layers[0]+i+(y1*dst->sx))=R;
    *(dst->layers[1]+i+(y1*dst->sx))=G;
    *(dst->layers[2]+i+(y1*dst->sx))=B;
   }
   if (y2>=0&&y2<dst->sy)
   {
    *(dst->layers[0]+i+(y2*dst->sx))=R;
    *(dst->layers[1]+i+(y2*dst->sx))=G;
    *(dst->layers[2]+i+(y2*dst->sx))=B;
   }
  } 
 }
 for (j=y1;j<=y2;j++)
 {
  if (j>=0&&j<dst->sy)
  {
   if (x1>=0&&x1<dst->sx)
   {
    *(dst->layers[0]+x1+(j*dst->sx))=R;
    *(dst->layers[1]+x1+(j*dst->sx))=G;
    *(dst->layers[2]+x1+(j*dst->sx))=B;
   }
   if (x2>=0&&x2<dst->sx)
   {
    *(dst->layers[0]+x2+(j*dst->sx))=R;
    *(dst->layers[1]+x2+(j*dst->sx))=G;
    *(dst->layers[2]+x2+(j*dst->sx))=B;
   }
  }
 }

}

void drawCross(int mcx, int mcy, double R, double G, double B, int len, struct image *dst)
{
 int i,j;

 for (j=-len; j<len; j++)
  if (mcy+j>=0&&mcy+j<dst->sy&&j!=0) 
  {
   *(dst->layers[0]+mcx+((mcy+j)*dst->sx))=R;
   *(dst->layers[1]+mcx+((mcy+j)*dst->sx))=G;
   *(dst->layers[2]+mcx+((mcy+j)*dst->sx))=B;
  }
 for (i=-len; i<len; i++)
  if (mcx+i>=0&&mcx+i<dst->sx&&i!=0)
  {
   *(dst->layers[0]+mcx+i+(mcy*dst->sx))=R;
   *(dst->layers[1]+mcx+i+(mcy*dst->sx))=G;
   *(dst->layers[2]+mcx+i+(mcy*dst->sx))=B;
  }
}

void drawCross_buf(int mcx, int mcy, double R, double G, double B, int len, unsigned char *dst)
{
 int i,j;

 for (j=-len; j<len; j++)
  if (mcy+j>=0&&mcy+j<sy&&j!=0) 
  {
   *(dst+((mcx+((mcy+j)*sx))*3)+0)=R;
   *(dst+((mcx+((mcy+j)*sx))*3)+1)=G;
   *(dst+((mcx+((mcy+j)*sx))*3)+2)=B;
  }
 for (i=-len; i<len; i++)
  if (mcx+i>=0&&mcx+i<sx&&i!=0)
  {
   *(dst+((mcx+i+(mcy*sx))*3)+0)=R;
   *(dst+((mcx+i+(mcy*sx))*3)+1)=G;
   *(dst+((mcx+i+(mcy*sx))*3)+2)=B;
  }
}


/*********************************************************************
End of frame processing functions
**********************************************************************/

/*********************************************************************
 OpenGL display setup.
*********************************************************************/
void kbHandler(unsigned char key, int x, int y); // defined below; see its own comment
void autoAiTimerFn(int value); // defined after kbHandler; see initGlut's ROBOSOCCER_AUTO_AI comment
void autoAiTimerFn2(int value); // second step of the same replay, see autoAiTimerFn
void autoTurnTestFn(int value); // ROBOSOCCER_AUTO_TURN_TEST, see its own comment
// Initialize glut and create a window with the specified caption
void initGlut(char* winName)
{
 //////////////////////////////////////////////////////////////////////
 //
 // This function sets up the OpenGL display window, and informs GLUT
 // of the names of the callbacks to be used to refresh the display
 // for each frame, to handle window changes, and to handle keyboard
 // input.
 //
 //////////////////////////////////////////////////////////////////////

 // Set video mode: double-buffered, color, depth-buffered
 glutInitDisplayMode (GLUT_DOUBLE | GLUT_RGB | GLUT_DEPTH);
 fprintf(stderr,"GLUT_DISPLAY_MODE_POSSIBLE=%d (0 means the requested display mode, double-buffered/RGB/depth, isn't available on this display, which would explain a window that never appears)\n",glutGet(GLUT_DISPLAY_MODE_POSSIBLE));

 // Create window
 glutInitWindowPosition (0, 0);
 glutInitWindowSize(Win[0],Win[1]);
 windowID = glutCreateWindow(winName);
 fprintf(stderr,"glutCreateWindow() returned windowID=%d (0 or negative means it failed)\n",windowID);

 // Setup callback functions to handle window-related events.
 // In particular, OpenGL has to be informed of which functions
 // to call when the image needs to be refreshed, and when the
 // image window is being resized.
 glutReshapeFunc(WindowReshape);   // Call WindowReshape whenever window resized
 glutDisplayFunc(FrameGrabLoop);   // Main display function is also the main loop
 glutKeyboardFunc(kbHandler);
 glutKeyboardUpFunc(kbUpHandler);

 // Added 2026-12-01: there's no way to send real keyboard events into this
 // GLUT window from a non-interactive script (xdotool isn't available,
 // no sudo to install it) - needed for scripted/automated hardware
 // testing (send a known command, read world.log back) without a human
 // pressing 'g' then 't' every single run. ROBOSOCCER_AUTO_AI=1 replays
 // those exact two keypresses, through the SAME kbHandler() every real
 // keypress goes through - not a reimplementation, so it can't drift from
 // what 'g'/'t' actually do. Off by default; a human at the keyboard is
 // unaffected either way.
 if (getenv("ROBOSOCCER_AUTO_AI") && getenv("ROBOSOCCER_AUTO_AI")[0] == '1') {
     glutTimerFunc(1500, autoAiTimerFn, 0);
 }
 // One-off diagnostic (2026-12-01, chasing the commanded-vs-actual-
 // rotation-direction question): replays 'j' (manual-override raw turn,
 // BT_turn(LEFT_MOTOR,50,RIGHT_MOTOR,-50) - see kbHandler) after AI-on,
 // so world.log records real self.heading over a KNOWN, fixed raw
 // command with zero AI/ball-chasing logic involved, then 'j' again
 // (toggle off) 2.5s later. Independent of ROBOSOCCER_AUTO_AI/ball
 // presence - still needs doAI=1 for world_log_frame to fire at all,
 // so still waits on the 'g'+'t' replay above.
 if (getenv("ROBOSOCCER_AUTO_TURN_TEST") && getenv("ROBOSOCCER_AUTO_TURN_TEST")[0] == '1') {
     glutTimerFunc(2500, autoTurnTestFn, 0);
 }
}

void kbHandler(unsigned char key, int x, int y)
{ 
 /////////////////////////////////////////////////////////////////
 //
 // This is the GLUT keyboard handler. It is a callback triggered by
 // keyboard input while the OpenGL windows is in-focus. The
 // function then performs the function required for each 
 // of the valid keyboard commands.
 //
 /////////////////////////////////////////////////////////////////
 FILE *f;
 struct displayList *q;
 double R,G,B,Hu,S,V,mx;
 int mod;
 
 mod=0;
 
 // Exit!
 if (key=='q')
 {
  // Was a direct BT_all_stop() call from this (GLUT/main) thread - same
  // concurrency bug as the i/j/k/l/o keys below (and now roboAI.c's
  // id_bot()): races the dedicated BT thread and can hang instead of
  // exiting cleanly, which is a particularly bad failure mode for the
  // quit key specifically. Needs the _sync variant, not plain
  // drive_raw_stop() - exit(0) a few lines down would otherwise tear
  // down bt_thread_fn before it necessarily got to send a fire-and-
  // forget command, silently leaving the motors running on quit (see
  // drive_raw_stop_sync()'s own comment in drive.c).
  drive_raw_stop_sync(0);
  releaseBlobs(blobs);
  deleteImage(proc_im);
  glDeleteTextures(1,&texture);
  closeCam(webcam);
  while (skynet.DPhead!=NULL)
  {
    q=skynet.DPhead->next;
    free(skynet.DPhead);
    skynet.DPhead=q;
  }
  free(fieldIm);
  free(bgIm);
  free(frame_buffer);
  free(H);
  free(Hinv);
  exit(0);
 }

 // Toggle AI processing on/off
 // pausing also stops the motors: without that the last command kept running
 if (key=='t') {if (doAI==1) {doAI=0; drive_raw_stop(1);} else if (doAI==0) doAI=1;}		// Ignores doAI=2 (calibration)
 if (key=='r') {setupAI(AIMode,botCol,&skynet); doAI=0;}		// Resets the state of the AI (may need full reset)

 // Controls for recording the corners of the playing field
 if (key=='z')
 {
  // Start/stop calibration loop. User will have to place robot at center, press 'x'
  // then place robot at bottom and press 'x' again.
  fprintf(stderr,"Offset calibration started\n");
  got_Y=0;
  ref_Y[0]=-1e6;
  ref_Y[1]=-1e6;
  adj_Y[0][0]=-1e6;
  adj_Y[0][1]=-1e6;
  adj_Y[1][0]=-1e6;
  adj_Y[1][1]=-1e6;
  if (doAI==0) doAI=2; else if (doAI==2) doAI=0;
 }
 if (key=='x')
 {
  // Record Y offsets first at center then at bottom of the field
  // adj_Y[0][0] and adj_Y[1][0] will contain Y offsets for blue bot
  // adj_Y[0][1] and adj_Y[1][1] will contain Y offsets for red bot
  if (got_Y==0) {got_Y=1; fprintf(stderr,"Capturing Y offset at upper field\n");}
  else if (got_Y==1) {got_Y=2; fprintf(stderr,"Capturing Y offset at lower field\n");}
 }
 if (key=='c')
 {
  // Capture colour blob values - this sets the colour of blobs as currently visible to make
  // blob detection and tracking easier - it also caches the current thresholds for image
  // blob detection, so they don't have to be set each time
  Mhues[0]=-1;
  Mhues[1]=-1;
  Mhues[2]=-1;
  Mhues[3]=-1;
  memset(&Mrgb[0][0],4*3*sizeof(double),0);
  gotCol=0;
  colourIdx=0;
  toggleProc=1;		// Indicates manual color capture
  mcx=340;
  mcy=340;
  fprintf(stderr,"Starting colour selection - please place the crosshair on the blue bot, then the red bot, then the ball, then the *background*, and press space for each.\n");
 }
 if (key=='g')		// Load and use all calibration data
 {
  // Load cached H matrix and background image
  f=fopen("Homography.dat","r");
  if (f!=NULL)
  {
   if (H!=NULL) free(H);
   H=(double *)calloc(9,sizeof(double));
   Hinv=(double *)calloc(9,sizeof(double));
   fread(H,9*sizeof(double),1,f);
   fread(Hinv,9*sizeof(double),1,f);
   fread(bgIm,sx*sy*3*sizeof(unsigned char),1,f);
   fclose(f);
   gotbg=1;
   cornerIdx=4;
   fprintf(stderr,"Successfully read background and H matrix from file\n");
  }
  else
   fprintf(stderr,"No Homography calibration data. Please capture corners and background image (use 'm')\n");
  
  // Read offset calibration from file
  f=fopen("offsets.dat","r");
  if (f!=NULL)
  {
   fread(&adj_Y[0][0],4*sizeof(double),1,f);
   fread(&ref_Y[0],2*sizeof(double),1,f);
   fclose(f);
   fprintf(stderr,"Read offset data from file\n");
   fprintf(stderr,"Adjustment amounts for bot 1\n");
   fprintf(stderr,"At upper-field (h=%f), bot is at %f, adjustment=%f\n",ref_Y[0],adj_Y[0][0],ref_Y[0] -adj_Y[0][0]);
   fprintf(stderr,"At lower-field (h=%f), bot is at %f, adjustment=%f\n",ref_Y[1],adj_Y[1][0],ref_Y[1]-adj_Y[1][0]);
   fprintf(stderr,"Adjustment amounts for bot 2\n");
   fprintf(stderr,"At upper-field (h=%f), bot is at %f, adjustment=%f\n",ref_Y[0],adj_Y[0][1],ref_Y[0]-adj_Y[0][1]);
   fprintf(stderr,"At lower-field (h=%f), bot is at %f, adjustment=%f\n",ref_Y[1],adj_Y[1][1],ref_Y[1]-adj_Y[1][1]);
   got_Y=3;
   if (doAI==2) doAI=0;
  }
  else fprintf(stderr,"No offset calibration data, please capture robot height offsets (use 'z')\n");
  
  f=fopen(coloursFile,"r");
  if (f!=NULL)
  {
    fread(&Mhues[0],4*sizeof(double),1,f);
    fread(&Mrgb[0][0],4*3*sizeof(double),1,f);
    fread(&bgThresh,sizeof(double),1,f);
    if (bgThresh>700.0) { fprintf(stderr,"[calibration] %s has a background-subtract threshold of %.0f; using 700 instead (a pale ball only differs from the background by ~1000 after the brightness normalisation, 2500 erased it)\n",coloursFile,bgThresh); bgThresh=700.0; }
    fread(&colAngThresh,sizeof(double),1,f);
    fread(&colThresh,sizeof(double),1,f);
    { double marker=0; colClassDelta[0]=colClassDelta[1]=colClassDelta[2]=0;
      if (fread(&marker,sizeof(double),1,f)!=1 || (marker!=2.0 && marker!=3.0))
        fprintf(stderr,"\n*** WARNING: %s was made BEFORE the hue-conversion fix (2026-12-04): hues between 300 and 360 deg were mirrored, so these reference hues can be off. "
                        "Press 'c' and recalibrate (the new calibration also sets the thresholds for you). ***\n\n", coloursFile);
      else if (marker==3.0 && fread(&colClassDelta[0],3*sizeof(double),1,f)!=1) colClassDelta[0]=colClassDelta[1]=colClassDelta[2]=0; }
    fclose(f);
    gotCol=1;
    fprintf(stderr,"Read colour calibration data from file\n");
    fprintf(stderr,"Reference colour 0: %f, %f, %f, Hue=%f\n",Mrgb[0][0],Mrgb[0][1],Mrgb[0][2],Mhues[0]);
    fprintf(stderr,"Reference colour 1: %f, %f, %f, Hue=%f\n",Mrgb[1][0],Mrgb[1][1],Mrgb[1][2],Mhues[1]);
    fprintf(stderr,"Reference colour 2: %f, %f, %f, Hue=%f\n",Mrgb[2][0],Mrgb[2][1],Mrgb[2][2],Mhues[2]);
    fprintf(stderr,"Reference colour 3: %f, %f, %f, Hue=%f\n",Mrgb[3][0],Mrgb[3][1],Mrgb[3][2],Mhues[3]);
  }

  else fprintf(stderr,"No colour calibration data, please capture colour values (use 'c')\n");     
 }
 if (key=='m')		// Manually select corners
 {
  if (H!=NULL) 
  {
   free(H);
   H=NULL; 
   free(Hinv); 
   Hinv=NULL;
  }
  memset(&Mcorners[0][0],0,8*sizeof(double));
  cornerIdx=0;
  toggleProc=2;		// Indicates manual corner detection active  
  mcx=340;
  mcy=340;
  fprintf(stderr,"Starting corner selection - please place the crosshair at corners top-left, top-right, bottom-right, and bottom-left, and press space for each.\n");
 }
 // Tab (held, tracked via kbUpHandler since GLUT doesn't report it as a
 // modifier the way Shift is) takes priority over Shift for an even
 // bigger step - calibrating all 4 corners in 2 minutes needs bigger
 // jumps than Shift's 5px alone.
 if (key=='d'&&toggleProc>0) { int st=g_tab_held?CALIB_TAB_STEP:1; if (mcx<sx-st-1) mcx+=st; }
 if (key=='a'&&toggleProc>0) { int st=g_tab_held?CALIB_TAB_STEP:1; if (mcx>st) mcx-=st; }
 if (key=='w'&&toggleProc>0) { int st=g_tab_held?CALIB_TAB_STEP:1; if (mcy>st) mcy-=st; }
 if (key=='s'&&toggleProc>0) { int st=g_tab_held?CALIB_TAB_STEP:1; if (mcy<sy-st-1) mcy+=st; }
 if (key=='D'&&toggleProc>0) { int st=g_tab_held?CALIB_TAB_STEP:5; if (mcx<sx-st-1) mcx+=st; }
 if (key=='A'&&toggleProc>0) { int st=g_tab_held?CALIB_TAB_STEP:5; if (mcx>st) mcx-=st; }
 if (key=='W'&&toggleProc>0) { int st=g_tab_held?CALIB_TAB_STEP:5; if (mcy>st) mcy-=st; }
 if (key=='S'&&toggleProc>0) { int st=g_tab_held?CALIB_TAB_STEP:5; if (mcy<sy-st-1) mcy+=st; }
 if (key=='\t') g_tab_held=1;
 if (key==' '&&toggleProc==2) 
 {
  fprintf(stderr,"Recorded corner %d at %f,%f\n",cornerIdx,mcx,mcy);
  Mcorners[cornerIdx][0]=mcx;
  Mcorners[cornerIdx][1]=mcy;
  cornerIdx++;
  if (cornerIdx==4) toggleProc=0;	// Done!
 }
 if (key==' '&&toggleProc==1) 
  toggleProc=4;  // Only thing to do here is signal frameGrabLoop() the need to capture a colour

 // Image processing controls
 if (key=='<') {bgThresh-=50;fprintf(stderr,"BG subtract threshold now at %f\n",bgThresh);mod=1;}
 if (key=='>') {bgThresh+=50;fprintf(stderr,"BG subtract threshold now at %f\n",bgThresh);mod=1;}
 if (key=='{'&&colAngThresh>.5) {colAngThresh-=.01;fprintf(stderr,"Colour Angle Threshold now at %f\n",colAngThresh);mod=1;}
 if (key=='}'&&colAngThresh<.99) {colAngThresh+=.01;fprintf(stderr,"Colour Angle Threshold now at %f\n",colAngThresh);mod=1;}
 if (key=='['&&colThresh>=0.05) {colThresh-=.05;fprintf(stderr,"Saturation threshold now at %f\n",colThresh);mod=1;}
 if (key==']'&&colThresh<=0.95) {colThresh+=.05;fprintf(stderr,"Saturation threshold now at %f\n",colThresh);mod=1;}
 
 if (mod==1)
 {
  // Cache updated thresholds
  save_colours();
  fprintf(stderr,"Updated colour calibration data.\n");
 }

 
 if (key=='f') {if (printFPS==0) printFPS=1; else printFPS=0;}

 // Robot robot manual override
 // BT_drive()/BT_turn() calls here used to go straight to the BT socket
 // from this (the main/GLUT) thread - found 2026-12-01 to race bt_thread_fn
 // (logic/drive.c) exactly like the gyro and top-motor bugs earlier that
 // same day, freezing the whole program (world.log just stops mid-frame)
 // whenever one of these fired while doAI's own drive_set() calls were
 // also in flight. Routed through drive_raw_turn()/drive_raw_stop()
 // instead - same single serialized BT thread as everything else.
 if (key=='i') {if (DIR_FWD==0) {DIR_FWD=1; DIR_L=0; DIR_R=0; DIR_BACK=0; drive_raw_turn(75,75);} else {DIR_FWD=0; drive_raw_stop(0);}}
 if (key=='j') {if (DIR_L==0) {DIR_L=1; DIR_R=0; DIR_FWD=0; DIR_BACK=0; drive_raw_turn(50,-50);} else {DIR_L=0; drive_raw_stop(0);}}
 if (key=='l') {if (DIR_R==0) {DIR_R=1; DIR_L=0; DIR_FWD=0; DIR_BACK=0; drive_raw_turn(-50,50);} else {DIR_R=0; drive_raw_stop(0);}}
 if (key=='k') {if (DIR_BACK==0) {DIR_BACK=1; DIR_L=0; DIR_R=0; DIR_FWD=0; drive_raw_turn(-75,-75);} else {DIR_BACK=0; drive_raw_stop(0);}}
 if (key=='o') {drive_raw_stop(0);doAI=0;}	// <-- Important!

 if (key=='1') {if (heightAdj==0) heightAdj=1; else heightAdj=0;}

}

// See initGlut's ROBOSOCCER_AUTO_AI comment. Replays 'g' (load homography/
// offsets/colours from disk) then 't' (toggle AI on) through the real
// kbHandler, one GLUT timer tick apart so 'g''s file reads complete first.
void autoAiTimerFn(int value) {
    (void)value;
    fprintf(stderr, "[ROBOSOCCER_AUTO_AI] replaying 'g' (load calibration)\n");
    kbHandler('g', 0, 0);
    glutTimerFunc(300, autoAiTimerFn2, 0);
}
void autoAiTimerFn2(int value) {
    (void)value;
    fprintf(stderr, "[ROBOSOCCER_AUTO_AI] replaying 't' (AI on)\n");
    kbHandler('t', 0, 0);
}

void autoTurnTestFn2(int value) {
    (void)value;
    fprintf(stderr, "[ROBOSOCCER_AUTO_TURN_TEST] replaying 'j' again (stop)\n");
    kbHandler('j', 0, 0);
}
void autoTurnTestFn(int value) {
    (void)value;
    fprintf(stderr, "[ROBOSOCCER_AUTO_TURN_TEST] replaying 'j' (raw manual turn: "
                     "BT_turn(LEFT=+50, RIGHT=-50))\n");
    kbHandler('j', 0, 0);
    glutTimerFunc(2500, autoTurnTestFn2, 0);
}

void WindowReshape(int w, int h)
{
 ///////////////////////////////////////////////////////////////////////
 //
 // This function handles changes in the geometry of the OpenGL window
 // and ensures OpenGL renders to the correct window dimensions
 //
 ///////////////////////////////////////////////////////////////////////
 glMatrixMode(GL_PROJECTION);
 glLoadIdentity();			// Initialize with identity matrix
 gluOrtho2D(0, 800, 800, 0);
 glViewport(0,0,w,h);
 Win[0] = w;
 Win[1] = h;
}
/*********************************************************************
End of OpenGL display setup
*********************************************************************/

/*********************************************************************
Camera initialization, frame grab, and frame conversion. 
*********************************************************************/
void yuyv_to_rgb (struct vdIn *vd, int sx, int sy)
{
  ///////////////////////////////////////////////////////////////////
  // The camera's video frame comes in a format called yuyv, this
  // means that 2 pixel RGB values are encoded as 4 bytes, two 
  // luminance samples (the two y's), and two colour samples (u and v).
  // To use the frame, we have to convert each set of 4 yuyv samples
  // into two RGB triplets. 
  //
  // The input is a video frame data structure, and the size of the
  // image (sx,sy).
  //
  // Returns a pointer to the newly allocated RGB image buffer, if
  // something goes wrong it returns NULL.
  //
  // Derived from compress_yuyv_to_jpeg() in uvccapture.c
  ///////////////////////////////////////////////////////////////////
  unsigned char *yuyv;
  int ii;
  unsigned char *ptr;

#pragma omp parallel for schedule(dynamic,32) private(ii,ptr,yuyv)
  for (ii=0;ii<vd->height;ii++)
  {
   int x;
   ptr=frame_buffer+((ii*vd->width)*3);
   yuyv=vd->framebuffer+((ii*vd->width)*2);
   for (x = 0; x < vd->width; x+=2) 
   {
    int r, g, b;
    int y, u, v;
    y = yuyv[0] << 8;
    u = yuyv[1] - 128;
    v = yuyv[3] - 128;

    r = (y + (359 * v)) >> 8;
    g = (y - (88 * u) - (183 * v)) >> 8;
    b = (y + (454 * u)) >> 8;

    *(ptr++) = (r > 255) ? 255 : ((r < 0) ? 0 : r);
    *(ptr++) = (g > 255) ? 255 : ((g < 0) ? 0 : g);
    *(ptr++) = (b > 255) ? 255 : ((b < 0) ? 0 : b);

    y = yuyv[2] << 8;
    r = (y + (359 * v)) >> 8;
    g = (y - (88 * u) - (183 * v)) >> 8;
    b = (y + (454 * u)) >> 8;

    *(ptr++) = (r > 255) ? 255 : ((r < 0) ? 0 : r);
    *(ptr++) = (g > 255) ? 255 : ((g < 0) ? 0 : g);
    *(ptr++) = (b > 255) ? 255 : ((b < 0) ? 0 : b);
    yuyv += 4;
   }   // End for x  
  }  
}

// ---- camera settings: built-in defaults (camConfig.h) overridden by a plain text file --------------------------------------------------------------
// File: $ROBOSOCCER_CAM_CONF, else ./camera.conf (the folder roboSoccer is run from). One "key = value" per line, '#' starts a comment, value "default" resets that
// control to the driver default. Unknown keys are reported, never fatal. See the shipped camera.conf for the list. Env ROBOSOCCER_CAM_EXPOSURE=auto|manual still
// overrides exposure_mode (quick A/B without editing the file).
typedef struct { const char *name; int cid; } CamCtl;
static const CamCtl cam_ctls[] = {
    {"brightness", V4L2_CID_BRIGHTNESS}, {"contrast", V4L2_CID_CONTRAST}, {"saturation", V4L2_CID_SATURATION}, {"hue", V4L2_CID_HUE},
    {"gain", V4L2_CID_GAIN}, {"sharpness", V4L2_CID_SHARPNESS}, {"gamma", V4L2_CID_GAMMA}, {"backlight_compensation", V4L2_CID_BACKLIGHT_COMPENSATION},
    {"power_line_frequency", V4L2_CID_POWER_LINE_FREQUENCY},   // 0 off, 1 = 50 Hz, 2 = 60 Hz (lab lights flicker at twice the mains frequency)
};
static void cam_set(struct vdIn *v, const char *name, int cid, const char *val) {
    int rc;
    if (strcmp(val, "default") == 0) rc = v4l2ResetControl(v, cid); else rc = v4l2SetControl(v, cid, atoi(val));
    fprintf(stderr, "[camera]   %-24s = %-8s %s\n", name, val, rc < 0 ? "(NOT applied: control missing or rejected)" : "");
}
// Software auto exposure (2026-12-04). The camera's own auto exposure starts from whatever exposure it had last (so it "starts bright"), its readback is not trustworthy,
// and it keeps reacting later. Instead: manual exposure, grab real frames, measure the luma of the picture, adjust the exposure until the mean luma hits the target
// without clipping, then leave it LOCKED. The stream starts on the first grab, so this also makes the camera start streaming.
// target = wanted mean luma 0..255 (115 is a mid-grey exposure); exposure is in 100 us units, capped at 333 (the longest that keeps 30 fps).
static int cam_soft_ae(struct vdIn *v, double target) {
    double e = 80;                                                      // start dark and climb: a too-bright start is the failure we are avoiding
    double mean = 0, clip = 0, p99 = 0; int settled = 0;
    fprintf(stderr, "[camera] searching exposure for mean luma %.0f (about 2 s) ...\n", target);
    for (int it = 0; it < 16; it++) {
        v4l2SetControl(v, V4L2_CID_EXPOSURE_ABSOLUTE, (int)e);
        for (int k = 0; k < 5; k++) if (uvcGrab(v) < 0) { fprintf(stderr, "[camera] frame grab failed during the exposure search\n"); return -1; }   // the new exposure takes ~3 frames to show
        if (!v->framebuffer || v->width < 16 || v->height < 16) return -1;
        long hist[256] = {0}, n = 0;
        for (int y = v->height / 10; y < v->height - v->height / 10; y += 3)
            for (int x = v->width / 10; x < v->width - v->width / 10; x += 3) { hist[v->framebuffer[((long)y * v->width + x) * 2]]++; n++; }
        double sum = 0; for (int i = 0; i < 256; i++) sum += (double)i * hist[i];
        mean = sum / n; long acc = 0; p99 = 255; for (int i = 0; i < 256; i++) { acc += hist[i]; if (acc >= 0.99 * n) { p99 = i; break; } }
        clip = 0; for (int i = 250; i < 256; i++) clip += hist[i]; clip /= n;
        double factor = target / (mean > 4 ? mean : 4);
        if (clip > 0.02 && factor > 0.85) factor = 0.85;               // do not let bright patches blow out just to reach the mean
        if (fabs(mean - target) < 6 && clip < 0.02) { settled = 1; break; }
        factor = pow(factor, 0.8); if (factor > 2.0) factor = 2.0; if (factor < 0.5) factor = 0.5;
        double ne = e * factor; if (ne < 5) ne = 5; if (ne > 333) ne = 333;
        if ((int)ne == (int)e) { settled = 1; break; }                   // pinned at a limit or as close as the steps allow
        e = ne;
    }
    fprintf(stderr, "[camera] exposure LOCKED at %d x 100us = %.1f ms (mean luma %.0f, 99th percentile %.0f, clipped %.1f %%)%s\n", (int)e, e / 10.0, mean, p99, 100 * clip,
            settled ? "" : "  [did not fully converge: judge the picture, or set exposure_mode = manual]");
    if ((int)e >= 333 && mean < target - 15) fprintf(stderr, "[camera] note: at the 33 ms limit and still dark - add light, or accept a darker picture (a longer exposure would drop below 30 fps)\n");
    return 0;
}

static void camera_apply_settings(struct vdIn *v) {
    char exposure_mode[16]; snprintf(exposure_mode, sizeof exposure_mode, "%s", CAM_EXPOSURE_MODE == 1 ? "manual" : "auto_lock");
    char exposure_time[16]; snprintf(exposure_time, sizeof exposure_time, "%d", CAM_EXPOSURE_TIME);
    char exposure_priority[16] = "0"; char exposure_target[16] = "115";
    char wb[16], wb_temp[16]; snprintf(wb, sizeof wb, "%s", CAM_LOCK_WB_FOCUS ? "manual" : "auto"); snprintf(wb_temp, sizeof wb_temp, "%d", CAM_WB_TEMP_K);
    char focus[16], focus_pos[16]; snprintf(focus, sizeof focus, "%s", CAM_LOCK_WB_FOCUS ? "manual" : "auto"); snprintf(focus_pos, sizeof focus_pos, "%d", CAM_FOCUS_POS);
    struct { char val[24]; int set; } generic[sizeof cam_ctls / sizeof *cam_ctls]; memset(generic, 0, sizeof generic);
    if (CAM_EXPOSURE_MODE == 1) { snprintf(generic[0].val, sizeof generic[0].val, "%d", CAM_BRIGHTNESS); generic[0].set = 1; }   // old fixed-manual setup also maxed brightness
    else { strcpy(generic[0].val, "default"); generic[0].set = 1; }                                                            // controls persist between runs: start from the driver default
    const char *path = getenv("ROBOSOCCER_CAM_CONF"); if (!path || !path[0]) path = "camera.conf";
    FILE *f = fopen(path, "r");
    if (!f) fprintf(stderr, "[camera] no %s: using built-in defaults\n", path);
    else {
        fprintf(stderr, "[camera] reading %s\n", path);
        char line[256];
        while (fgets(line, sizeof line, f)) {
            char *h = strchr(line, '#'); if (h) *h = 0;
            char *eq = strchr(line, '='); if (!eq) continue;
            *eq = 0; char *k = line, *val = eq + 1;
            while (*k == ' ' || *k == '\t') k++;
            char *e = k + strlen(k); while (e > k && (e[-1] == ' ' || e[-1] == '\t')) *--e = 0;
            while (*val == ' ' || *val == '\t') val++;
            e = val + strlen(val); while (e > val && (e[-1] == ' ' || e[-1] == '\t' || e[-1] == '\n' || e[-1] == '\r')) *--e = 0;
            if (!*k || !*val) continue;
            #define STR_KEY(K, DST) if (strcmp(k, K) == 0) { snprintf(DST, sizeof DST, "%s", val); continue; }
            STR_KEY("exposure_mode", exposure_mode) STR_KEY("exposure_time", exposure_time) STR_KEY("exposure_priority", exposure_priority) STR_KEY("exposure_target", exposure_target)
            STR_KEY("white_balance", wb) STR_KEY("white_balance_temp", wb_temp) STR_KEY("focus", focus) STR_KEY("focus_pos", focus_pos)
            #undef STR_KEY
            int found = 0;
            for (unsigned j = 0; j < sizeof cam_ctls / sizeof *cam_ctls; j++) if (strcmp(k, cam_ctls[j].name) == 0) { snprintf(generic[j].val, sizeof generic[j].val, "%s", val); generic[j].set = 1; found = 1; }
            if (!found) fprintf(stderr, "[camera] unknown key '%s' ignored\n", k);
        }
        fclose(f);
    }
    const char *em = getenv("ROBOSOCCER_CAM_EXPOSURE");
    if (em && (strcmp(em, "manual") == 0 || strcmp(em, "auto") == 0 || strcmp(em, "auto_lock") == 0)) snprintf(exposure_mode, sizeof exposure_mode, "%s", em);
    fprintf(stderr, "[camera] applying:\n");
    if (strcmp(exposure_mode, "manual") == 0) {
        v4l2SetControl(v, V4L2_CID_EXPOSURE_AUTO, 1);
        cam_set(v, "exposure_mode", V4L2_CID_EXPOSURE_AUTO, "1");
        cam_set(v, "exposure_time(x100us)", V4L2_CID_EXPOSURE_ABSOLUTE, exposure_time);
    } else if (strcmp(exposure_mode, "auto_lock") == 0) {
        // software auto exposure: manual mode here, the exposure itself is searched at the END of this function (after brightness/WB are applied) by measuring real frames
        v4l2SetControl(v, V4L2_CID_EXPOSURE_AUTO, 1);
        cam_set(v, "exposure_mode(manual, searched below)", V4L2_CID_EXPOSURE_AUTO, "1");
    } else {
        // the order the v4l GUI needed: manual first, then aperture priority (auto exposure)
        v4l2SetControl(v, V4L2_CID_EXPOSURE_AUTO, 1);
        cam_set(v, "exposure_mode(aperture)", V4L2_CID_EXPOSURE_AUTO, "3");
        cam_set(v, "exposure_priority", V4L2_CID_EXPOSURE_AUTO_PRIORITY, exposure_priority);   // 0 = exposure may not lengthen and slow the frame rate (keeps 30 fps)
    }
    for (unsigned j = 0; j < sizeof cam_ctls / sizeof *cam_ctls; j++) if (generic[j].set) cam_set(v, cam_ctls[j].name, cam_ctls[j].cid, generic[j].val);
    if (strcmp(wb, "manual") == 0) { cam_set(v, "white_balance_auto", V4L2_CID_AUTO_WHITE_BALANCE, "0"); cam_set(v, "white_balance_temp", V4L2_CID_WHITE_BALANCE_TEMPERATURE, wb_temp); }
    else cam_set(v, "white_balance_auto", V4L2_CID_AUTO_WHITE_BALANCE, "1");
    if (strcmp(focus, "manual") == 0) { cam_set(v, "focus_auto", V4L2_CID_FOCUS_AUTO, "0"); cam_set(v, "focus_pos", V4L2_CID_FOCUS_ABSOLUTE, focus_pos); }
    else cam_set(v, "focus_auto", V4L2_CID_FOCUS_AUTO, "1");
    if (strcmp(exposure_mode, "auto_lock") == 0) cam_soft_ae(v, atof(exposure_target));
}

struct vdIn *initCam(const char *videodevice, int width, int height)
{
 /* 
    Camera initialization - sets up the camera communication, image
    format, fps, and other camera parmeters. Derived from uvccapture.c
 */
	int status;
	unsigned char *p = NULL;
	int hwaccel = 1;
	const char *mode = NULL;
	int format = V4L2_PIX_FMT_MJPEG; // Was V4L2_PIX_FMT_YUYV
	if (getenv("ROBOSOCCER_FORCE_YUYV")!=NULL) // Here just in case, but we're not going back
    format = V4L2_PIX_FMT_YUYV;
  int i;					
	int grabmethod = 1;
	int fps = 30;
	unsigned char frmrate = 0;
  char avifilename[1024]="video.avi";
	int queryformats = 0;
	int querycontrols = 0;
	int readconfigfile = 0;
	char *separateur;
	char *sizestring = NULL;
	char *fpsstring  = NULL;
	int enableRawStreamCapture = 0;
	int enableRawFrameCapture = 0;
	struct vdIn *videoIn;
	FILE *file;

	printf("%s\n\n",version);

	videoIn = (struct vdIn *) calloc(1, sizeof(struct vdIn));

	if (init_videoIn
			(videoIn, (char *) videodevice, width, height, fps, format,
			 grabmethod, &avifilename[0]) < 0)
		return(NULL);

	// We lock auto-white-balance/auto-exposure/continuous-autofocus to fixed
	// values. Not every camera supports every one of these controls.
  // v4l2SetControl already no-ops safely when a control doesn't exist,
  // so either way, it's safe to call
	camera_apply_settings(videoIn);   // camera.conf (+ built-in defaults from camConfig.h)

	return(videoIn);		// Successfully opened a video device
}

#define TS_MS(a, b) (((b).tv_sec - (a).tv_sec) * 1000.0 + ((b).tv_nsec - (a).tv_nsec) / 1e6)
#define FPS_WINDOW 30

void getFrame(struct vdIn *videoIn, int sx, int sy)
{
 /*
   Grab a single frame from the camera into the frame_buffer (global pointer). Derived from uvccapture.c
 */
    double dtime;

	// Detailed timing breakdown for the 'f' FPS readout. We print time blocked waiting for the
	// camera (uvcGrab), time converting YUYV->RGB, and "everything else" =
	// time since the previous getFrame() returned (blob detection, AI,
	// drawing, logging, GL). If "wait" is prominent, the camera is the bottleneck
	// (exposure / auto-exposure); if "other" is prominent, our processing is.
	extern double g_dbg_dqbuf_ms, g_dbg_decode_ms, g_dbg_kernel_dt_ms;
	extern unsigned g_dbg_seq_gap_total;
	static struct timespec t_prev_end = {0, 0};
	struct timespec t0, t1_, t2_;
	clock_gettime(CLOCK_MONOTONIC, &t0);

	// Grab a frame from the video device
	if (uvcGrab(videoIn) < 0) {
		fprintf(stderr,"getFrame(): There was an error grabbing the frame from the webcam.\n");
		return;
	}
	clock_gettime(CLOCK_MONOTONIC, &t1_);
  yuyv_to_rgb(videoIn, sx, sy); 
  videoIn->getPict = 0;
	clock_gettime(CLOCK_MONOTONIC, &t2_);

  static double sum_wait = 0, sum_conv = 0, sum_other = 0, sum_dq = 0, sum_dec = 0, sum_kdt = 0;
  static int n_t = 0;
  if (t_prev_end.tv_sec != 0) {
      sum_other += TS_MS(t_prev_end, t0);
      sum_wait += TS_MS(t0, t1_);
      sum_conv += TS_MS(t1_, t2_);
      sum_dq += g_dbg_dqbuf_ms;
      sum_dec += g_dbg_decode_ms;
      sum_kdt += g_dbg_kernel_dt_ms;
      n_t++;
      if (n_t == 60) {
          if (printFPS) {
              fprintf(stderr, "frame budget (avg of 60): wait-for-camera %.1f ms | yuyv->rgb %.1f ms | our processing+display %.1f ms\n",
                      sum_wait / n_t, sum_conv / n_t, sum_other / n_t);
              fprintf(stderr, "   inside grab: DQBUF block %.1f ms | memcpy+jpeg_decode %.1f ms | kernel frame spacing %.1f ms | frames dropped by driver so far: %u\n",
                      sum_dq / n_t, sum_dec / n_t, sum_kdt / n_t, g_dbg_seq_gap_total);
              {
                  unsigned bt_calls, bt_over; double bt_avg, bt_max;
                  drive_get_bt_stats(&bt_calls, &bt_over, &bt_avg, &bt_max);
                  fprintf(stderr, "   BT commands (last 60 frames): %u sent, %u overwritten before sending | BT call time avg %.0f ms, max %.0f ms\n",
                          bt_calls, bt_over, bt_avg, bt_max);
              }
              long rss_pages = 0;
              // We read this special linux file to get stats about ourselves. Note that this is only
              // called every 60 frames, ~2 seconds, so it's not a performance issue. If any of these
              // numbers suddenly spike, then something might be very wrong. Be sure that whatever is
              // causing said spike is intentional. I needed this to verify OpenMP was actually doing
              // its thing
              FILE *sm = fopen("/proc/self/statm", "r");
              if (sm) {
                long sz;
                if (fscanf(sm, "%ld %ld", &sz, &rss_pages) != 2)
                  rss_pages = 0;
                fclose(sm);
              }
              fprintf(stderr, "   our processing split (avg ms/frame): bg-subtract %.1f | field-unwarp %.1f | blob-detect %.1f | AI(track+logic+log) %.1f | render-blobs %.1f | display/GL %.1f || blobs=%d  RSS=%ld MB  OpenMP threads=%d\n",
                      g_stage_ms[ST_BGSUB] / n_t, g_stage_ms[ST_UNWARP] / n_t, g_stage_ms[ST_BLOBS] / n_t,
                      g_stage_ms[ST_AI] / n_t, g_stage_ms[ST_RENDER] / n_t, g_stage_ms[ST_DISPLAY] / n_t,
                      g_dbg_nblobs, rss_pages * 4096 / (1024 * 1024),
                      OPENMP_THREADS);
          }
          for (int k = 0; k < ST_N; k++)
            g_stage_ms[k] = 0;
          sum_wait = sum_conv = sum_other = sum_dq = sum_dec = sum_kdt = 0;
          n_t = 0;
      }
  }
  t_prev_end = t2_;

	// Print FPS if needed. This used to print frameNo / (whole seconds since
	// time1), a running average from program start.
	frameNo++;
  static struct timespec stamps[FPS_WINDOW];
  static int nstamps = 0, head = 0;
  struct timespec now;
  clock_gettime(CLOCK_MONOTONIC, &now);
  if (nstamps == FPS_WINDOW) {
      struct timespec old = stamps[head];
      double span = (now.tv_sec - old.tv_sec) + (now.tv_nsec - old.tv_nsec) / 1e9;
      if (printFPS && span > 0)
          fprintf(stderr, "FPS= %.1f (last %d frames, %.0f ms/frame)\n",
                  (FPS_WINDOW) / span, FPS_WINDOW, 1000.0 * span / FPS_WINDOW);
  } else {
      nstamps++;
  }
  stamps[head] = now;
  head = (head + 1) % FPS_WINDOW;
  (void)dtime;
}

void closeCam(struct vdIn *videoIn)
{
	close_v4l2(videoIn);
	free(videoIn);
}

/*********************************************************************
End of Webcam manipulation code
*********************************************************************/

