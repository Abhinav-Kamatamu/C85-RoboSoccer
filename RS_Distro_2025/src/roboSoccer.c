/************************************************************************************
 CSC C85 - UTSC RoboSoccer
 
 Main - this sets up communications with the Lego bot, creates an AI data structure
        with the appropriate mode, and starts the image processing/AI main loop

        You only need to modify this file to set up your EV3's hex ID. Other than
        that you should *NOT* change anything here.

 roboSoccer.c - by Per Parker, Summer 2013
 updated by F. Estrada, Jul. 2022.
************************************************************************************/

/***********************************************************
 *  OVERVIEW of the whole process
 * 
 * roboSoccer.c
 *  - This is the main() entry point for the robo soccer software
 *      * it sets up a socket for communicating with the EV3
 *      * It then starts the imageCapture loop
 *      * Once started, the imageCapture loop takes over 
 * 
 *  imageCapture.c
 *  Image Capture loop
 *  - Sets up the image processing parameters (field location and
 *    size, robot calibration, etc. See the handout for details)
 *  - Once the corners of the playfield have been set up, it 
 *    processes each input frame to extract blobs and compute
 *    blob parameters. See the handout for instructions on how
 *    to fine-tune the camera parameters and the image capture
 *    loop thresholds to make the blob detection as good as possible!
 *    (this is ESSENTIAL for you to learn - crappy blobs->toast)
 *  - It processes input from the keyboard so you can 
 *    * Capture corners of the playfield
 *    * Do robot calibration
 *    * Toggle the AI on/off
 *    * Reset the bot (all stop!)
 *    * Manual control of the bot
 *  - Calls the AI once each frame to do its job - This works
 *    because the image capture loop has one AI data structure
 *    variable (aptly called 'skynet'. Look for it, and make
 *    sure you understand what it stores. You can also look
 *    in the image capture code and see when/how this is used
 *    to call your AI routines.
 *  - The imageCapture loop is in charge until the program
 *    exits!
 * 
 *  roboAI.c
 *  - This is where you will do most of your work, your AI
 *    state machine will be there, as will be any code that
 *    you implement to handle robot movement and control
 *  - The code here is called by the image capture loop, 
 *    once per frame, with the current values for any
 *    detected blobs.
 *  - The AI data structure has a display list that you can
 *    use to add graphical objects and markers you want the
 *    image capture loop to display on-screen. Use this to
 *    debug and test your AI routines (e.g. to plot the
 *    location you want your bot to go, to show directions
 *    of motion, to show the motion plan you want to
 *    carry out, etc.).
 *  
 *  Be careful to understand the flow of program execution as
 *  described above! you need to understand it so you know what
 *  is happening at different points in time, and where it is
 *  that something may have gone wrong.
 *************************************************************/

#include "imagecapture/imageCapture.h"
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <signal.h>
#include <GL/glut.h>
#include "roboAI.h"
#include "API/btcomm.h"
#include "logic/drive.h"

// Replace your robot's hex identifier here so the code can talk to it.
#ifndef HEXKEY
	#define HEXKEY "00:16:53:56:55:D9"
#endif

// glutMainLoop() never returns in normal operation, so Ctrl+C (SIGINT) is
// the only realistic way this program ends - without this handler it was
// just the OS default (immediate kill, no cleanup), which left anything
// still spinning (the drive wheels, or the top/ball-roller motor on port
// C added 2026-12-01) running forever on the bot until the battery died or
// someone pulled it. BT_all_stop() already covers all four motor ports
// (A/B/C/D), not just the two drive wheels - see its own comment in
// API/btcomm.c.
static void stop_everything_and_exit(int sig) {
	(void)sig;
	fprintf(stderr, "\n[roboSoccer] caught signal, stopping all motors and exiting\n");
	// Was BT_all_stop(1) direct from the signal handler - the same "two
	// threads on one BT socket" bug as every other direct BT_* call site
	// found this session (gyro, top motor, imageCapture's quit key), just
	// never checked here. Confirmed real 2026-12-03: Ctrl+C made the real
	// robot spin hard instead of stopping - this races the dedicated BT
	// thread (always mid-send, every frame) and can garble the in-flight
	// command. drive_raw_stop_sync() routes through that same thread and
	// blocks until the stop is actually sent, same as imageCapture.c's
	// quit handler.
	drive_raw_stop_sync(1);
	_exit(0);
}

int main(int argc, char **argv)
{
  // Activate OpenMP so that we can have faster processing
  if (getenv("OMP_WAIT_POLICY") == NULL) {
    setenv("OMP_WAIT_POLICY", "PASSIVE", 1);
    // ROBO_FAST=1: the whole fast setup of 2026-12-07 with one switch (anything set explicitly still wins). Attack = blitz.c, defence = guard.c, swinger on, the older routines (wall balls) configured
    // as tested in the lab on 2026-12-06 ("balanced"). ROBOSOCCER_AUTO_AI starts the brain without a key press.
    if (getenv("ROBO_FAST") && atoi(getenv("ROBO_FAST")) > 0) {
      static const char *fast[][2] = {{"ROBO_BRAIN", "1"}, {"ROBOSOCCER_AUTO_AI", "1"}, {"ROBO_SWING", "1"}, {"ROBO_CURVE", "1"}, {"ROBO_BLITZ", "2"}, {"ROBO_GUARD", "1"},
                                      {"ROBO_DEFENCE", "0"}, {"ROBO_TPATH", "1"}, {"ROBO_TPATH_GATE", "40"}, {"ROBO_TPATH_HEAD", "0.45"}, {"ROBO_CAPTURE", "1"},
                                      {"ROBO_STRIKE_HOLD", "14"}, {"ROBO_SOFTPLAN", "1"}, {"SWING_DBG", "1"}};
      for (unsigned i = 0; i < sizeof fast / sizeof fast[0]; i++) setenv(fast[i][0], fast[i][1], 0);
      fprintf(stderr, "[fast] ROBO_FAST: blitz attack + guard defence\n");
    }
    execvp(argv[0], argv);
    perror("roboSoccer: re-exec for OMP_WAIT_POLICY failed, continuing anyway");
  }

  if (argc<4||(atoi(argv[2])>1||atoi(argv[2])<0)||(atoi(argv[3])>2||atoi(argv[3])<0))
  {
   fprintf(stderr,"roboSoccer: Incorrect number of parameters.\n");
   fprintf(stderr,"USAGE: roboSoccer video_device own_colour mode [colours_file] [logItems]\n");
   fprintf(stderr,"  video_device - path to camera (typically /dev/video0 or /dev/video1)\n");
   fprintf(stderr,"  own_colour - colour of the EV3 bot controlled by this program, 0 = BLUE, 1 = RED\n");
   fprintf(stderr,"  mode - AI mode: 0 = SOCCER, 1 = PENALTY, 2 = CHASE\n");
   fprintf(stderr,"  colours_file - optional: a saved colour calibration to use instead of colours.dat\n");
   fprintf(stderr,"                 (keep several around for different lighting, e.g. colours_labroom.dat)\n");
   fprintf(stderr,"  logItems - optional bitmask, default 0. bit0 unused (world.log always logs\n");
   fprintf(stderr,"             regardless of this flag). bit1 = processed/annotated frames (the\n");
   fprintf(stderr,"             same red/blue/ball/bbox overlay the display window shows). bit2 =\n");
   fprintf(stderr,"             raw camera frames. Both are periodic snapshots (expensive - opt in\n");
   fprintf(stderr,"             explicitly), e.g. 6 = annotated+camera, 7 = everything.\n");
   fprintf(stderr,"             See imageCaptureStartup().\n");
   exit(0);
  }

  // -c ... -f ...
  // but for now, jus
  const char *coloursCalFile = (argc >= 5) ? argv[4] : NULL;
  int logItems = 0;
  if (argc >= 6) {
    char *endptr;
    int l = (int) strtol(argv[5], &endptr, 10);
    if (*endptr == '\0')
      logItems = l;
  }

  //Connect to device
  // Set ROBOSOCCER_NO_BT=1 to skip the real connection attempt. This is useful
  // for testing the camera/calibration without the robot connected or
  // even powered on.
  if (getenv("ROBOSOCCER_NO_BT")==NULL) {
   // BT_open()'s return value used to be silently discarded - a failed
   // connection (brick off, out of range, already paired elsewhere, wrong
   // MAC) printed a perror() line but then the program just continued
   // running normally: vision and AI kept working, every motor command
   // silently went nowhere. Confirmed real 2026-12-01 ("literally did not
   // move" with no crash/hang/error anyone noticed). Now fatal, loud,
   // and impossible to miss instead of a one-line perror in scrolling
   // startup output.
   if (BT_open(HEXKEY) != 0) {
    fprintf(stderr, "\n*** FATAL: could not connect to the EV3 at %s ***\n"
                     "Check: is the brick powered on, already connected to\n"
                     "another device, in range, and is HEXKEY (roboSoccer.c)\n"
                     "the right MAC address? Use ROBOSOCCER_NO_BT=1 if you\n"
                     "deliberately want to run vision-only with no robot.\n\n",
            HEXKEY);
    exit(1);
   }
  } else {
   fprintf(stderr,"ROBOSOCCER_NO_BT set -- not connecting to any device, running vision-only.\n");
   BT_open_offline();
  }

  // Force every motor port (A/B/C/D) to a known-off state before anything
  // else runs - a prior run that was kill -9'd (not caught by the signal
  // handler below) could have left port C's top/ball-roller motor still
  // spinning on the bot.
  BT_all_stop(1);

  // Swinger arm: home it NOW, while the robot sits idle, not in the first second of play. Real logs (5 swinger runs, 17:20-22:37 on 2026-12-05) show the wheels barely moving for ~1.4 s at the start
  // although the brain commands ~42 cm/s and the powers really are sent: the robot only passes 20 cm/s 0.52-0.60 s AFTER the first-frame arm-homing command ends (the same arm motor during/after kicks does
  // NOT slow the wheels, so it is something about the first aux command of a run). Homing here moves that cost to idle time; the brain's own first-frame homing is switched off below.
  // env ROBO_SWING_PREHOME=0 disables this (and the brain homes on its first frame again).
  if (getenv("ROBOSOCCER_NO_BT") == NULL) {
    const char *sw = getenv("ROBO_SWING"), *ph = getenv("ROBO_SWING_PREHOME");
    if (sw && sw[0] != '0' && !(ph && ph[0] == '0')) {
      fprintf(stderr, "[swinger] homing the arm before the run (idle) ...\n");
      BT_motor_port_start((char)0x04, (char)25);   // SWINGER_PORT, same power/duration as the in-brain homing (SWING_RETURN_S 0.85 s)
      usleep(900000);
      BT_motor_port_stop((char)0x04, 1);
      usleep(200000);
      setenv("ROBO_SWING_HOME", "-1", 0);          // already homed: the brain must not do it again (an explicit ROBO_SWING_HOME from the user wins)
    }
  }
  signal(SIGINT, stop_everything_and_exit);
  signal(SIGTERM, stop_everything_and_exit);

  // Loads .local/adaptive_state.txt (falls back to logic/adaptive_seeds.h's
  // guesses if absent) before anything can call drive_set() and need a gain.

  // Start GLUT
  glutInit(&argc, argv);

  // Launch imageCapture
  if (imageCaptureStartup(argv[1], 1280, 720, atoi(argv[2]), atoi(argv[3]), coloursCalFile, logItems)) {
    fprintf(stderr, "Couldn't start image capture, terminating...\n");
    exit(0);
  }

  return 0;
}
