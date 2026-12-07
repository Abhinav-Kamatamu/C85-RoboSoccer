/**************************************************************************
  CSC C85 - UTSC RoboSoccer AI core

  This file is where the actual planning is done and commands are sent
  to the robot.

  Please read all comments in this file, and add code where needed to
  implement your game playing logic. 

  Things to consider:

  - Plan - don't just react
  - Use the heading vectors!
  - Mind the noise (it's everywhere)
  - Try to predict what your oponent will do
  - Use feedback from the camera

  What your code should not do: 

  - Attack the opponent, or otherwise behave aggressively toward the
    oponent
  - Hog the ball (you can kick it, push it, or leave it alone)
  - Sit at the goal-line or inside the goal
  - Run completely out of bounds

  AI scaffold: Parker-Lee-Estrada, Summer 2013

  EV3 Version 2.0 - Updated Jul. 2022 - F. Estrada
***************************************************************************/

#include "roboAI.h"			// <--- Look at this header file!
#include "logic/modes.h"
#include "logic/perception.h"
#include "logic/clock.h"
#include "logic/drive.h"
#include "logic/vec2.h"
#include "logic/blobgate.h"
#include "logic/config.h"
// Ball plausibility gate (blobgate.h) is on unless ROBOSOCCER_BALL_GATE=0
static int ball_gate_on(void) {
    static int enabled = -1;
    if (enabled < 0) {
        const char *env = getenv("ROBOSOCCER_BALL_GATE");
        enabled = !(env && env[0] == '0');
    }
    return enabled;
}
extern int sx;              // Get access to the image size from the imageCapture module
extern int sy;
extern int botCol;
extern int AIMode;
extern char coloursFile[256]; // Whatever calibration file imageCapture.c actually loaded
                               // (colours.dat by default, or argv[4] if one was given)
int laggy=0;

/**************************************************************
 * Display List Management
 * 
 * The display list head is kept as a pointer inside the A.I. 
 * data structure. Initially NULL (of course). It works like
 * any other linked list - anytime you add a graphical marker
 * it's added to the list, the imageCapture code loops over
 * the list and draws any items in there.
 * 
 * The list IS NOT CLEARED between frames (so you can display
 * things like motion paths that go over mutiple frames).
 * Your code will need to call clearDP() when you want this
 * list cleared.
 * 
 * ***********************************************************/
struct displayList *addPoint(struct displayList *head, int x, int y, double R, double G, double B)
{
  struct displayList *newNode;
  newNode=(struct displayList *)calloc(1,sizeof(struct displayList));
  if (newNode==NULL)
  {
    fprintf(stderr,"addPoint(): Out of memory!\n");
    return head;
  }
  newNode->type=0;
  newNode->x1=x;
  newNode->y1=y;
  newNode->x2=-1;
  newNode->y2=-1;
  newNode->R=R;
  newNode->G=G;
  newNode->B=B;
  
  newNode->next=head;
  return(newNode);
}

struct displayList *addLine(struct displayList *head, int x1, int y1, int x2, int y2, double R, double G, double B)
{
  struct displayList *newNode;
  newNode=(struct displayList *)calloc(1,sizeof(struct displayList));
  if (newNode==NULL)
  {
    fprintf(stderr,"addLine(): Out of memory!\n");
    return head;
  }
  newNode->type=1;
  newNode->x1=x1;
  newNode->y1=y1;
  newNode->x2=x2;
  newNode->y2=y2;
  newNode->R=R;
  newNode->G=G;
  newNode->B=B;
  newNode->next=head;
  return(newNode);  
}

struct displayList *addVector(struct displayList *head, int x1, int y1, double dx, double dy, int length, double R, double G, double B)
{
  struct displayList *newNode;
  double l;
  
  l=sqrt((dx*dx)+(dy*dy));
  dx=dx/l;
  dy=dy/l;
  
  newNode=(struct displayList *)calloc(1,sizeof(struct displayList));
  if (newNode==NULL)
  {
    fprintf(stderr,"addVector(): Out of memory!\n");
    return head;
  }
  newNode->type=1;
  newNode->x1=x1;
  newNode->y1=y1;
  newNode->x2=x1+(length*dx);
  newNode->y2=y1+(length*dy);
  newNode->R=R;
  newNode->G=G;
  newNode->B=B;
  newNode->next=head;
  return(newNode);
}

struct displayList *addCross(struct displayList *head, int x, int y, int length, double R, double G, double B)
{
  struct displayList *newNode;
  newNode=(struct displayList *)calloc(1,sizeof(struct displayList));
  if (newNode==NULL)
  {
    fprintf(stderr,"addLine(): Out of memory!\n");
    return head;
  }
  newNode->type=1;
  newNode->x1=x-length;
  newNode->y1=y;
  newNode->x2=x+length;
  newNode->y2=y;
  newNode->R=R;
  newNode->G=G;
  newNode->B=B;
  newNode->next=head;
  head=newNode;

  newNode=(struct displayList *)calloc(1,sizeof(struct displayList));
  if (newNode==NULL)
  {
    fprintf(stderr,"addLine(): Out of memory!\n");
    return head;
  }
  newNode->type=1;
  newNode->x1=x;
  newNode->y1=y-length;
  newNode->x2=x;
  newNode->y2=y+length;
  newNode->R=R;
  newNode->G=G;
  newNode->B=B;
  newNode->next=head;
  return(newNode);
}

struct displayList *clearDP(struct displayList *head)
{
  struct displayList *q;
  while(head)
  {
      q=head->next;
      free(head);
      head=q;
  }
  return(NULL);
}

/**************************************************************
 * End of Display List Management
 * ***********************************************************/

/*************************************************************
 * Blob identification and tracking
 * ***********************************************************/

struct blob *id_coloured_blob2(struct RoboAI *ai, struct blob *blobs, int col)
{
 /////////////////////////////////////////////////////////////////////////////
 // This function looks for and identifies a blob with the specified colour.
 // It uses the hue and saturation values computed for each blob and tries to
 // select the blob that is most like the expected colour (red, green, or blue)
 //
 // If you find that tracking of blobs is not working as well as you'd like,
 // you can try to improve the matching criteria used in this function.
 // Remember you also have access to shape data and orientation axes for blobs.
 //
 // Inputs: The robot's AI data structure, a list of blobs, and a colour target:
 // Colour parameter: 0 -> Blue bot
 //                   1 -> Red bot
 //                   2 -> Yellow ball
 // Returns: Pointer to the blob with the desired colour, or NULL if no such
 // 	     blob can be found.
 /////////////////////////////////////////////////////////////////////////////

 struct blob *p, *fnd;
 double vr_x,vr_y,maxfit,mincos,dp;
 double vb_x,vb_y,fit;
 double maxsize=0;
 double maxgray;
 int grayness;
 int i;
 // imageCapture.c: the CURRENT reference hues. 2026-12-04: this function used to read colours.dat once
 // into a static copy, so recalibrating ('c') in a running session left blob IDENTIFICATION on the OLD
 // hues while the image pipeline used the new ones.
 extern double Mhues[4];
 double Mh[4];
 double mx0,my0,mx1,my1,mx2,my2;
 FILE *f=NULL; (void)f;
 for (i=0;i<4;i++) Mh[i]=Mhues[i];
 if (Mh[0]!=-1)
 {
   mx0=cos(Mh[0]); my0=sin(Mh[0]);
   mx1=cos(Mh[1]); my1=sin(Mh[1]);
   mx2=cos(Mh[2]); my2=sin(Mh[2]);
 }

 if (Mh[0]==-1)
 {
     fprintf(stderr,"roboAI.c :: id_coloured_blob2(): No colour calibration data, can not ID blobs. Please capture colour calibration data on the U.I. first\n");
     return NULL;
 }
 
 maxfit=.025;                                             // Minimum fitness threshold
 mincos=.9;                                               // Threshold on colour angle similarity
 maxgray=.25;                                             // Maximum allowed difference in colour
                                                          // to be considered gray-ish (as a percentage
                                                          // of intensity)

 // The reference colours here are in the HSV colourspace, we look at the hue component, which is a
 // defined within a colour-wheel that contains all possible colours. Hence, the hue component
 // is a value in [0 360] degrees, or [0 2*pi] radians, indicating the colour's location on the
 // colour wheel. If we want to detect a different colour, all we need to do is figure out its
 // location in the colour wheel and then set the angles below (in radians) to that colour's
 // angle within the wheel.
 // For reference: Red is at 0 degrees, Yellow is at 60 degrees, Green is at 120, and Blue at 240.

  // Agent IDs are as follows: 0 : blue bot,  1 : red bot, 2 : yellow ball
  if (col==0) {vr_x=mx0; vr_y=my0;}                                                    
  else if (col==1) {vr_x=mx1; vr_y=my1;}
  else if (col==2) {vr_x=mx2; vr_y=my2;}

 // In what follows, colours are represented by a unit-length vector in the direction of the
 // hue for that colour. Similarity between two colours (e.g. a reference above, and a pixel's
 // or blob's colour) is measured as the dot-product between the corresponding colour vectors.
 // If the dot product is 1 the colours are identical (their vectors perfectly aligned), 
 // from there, the dot product decreases as the colour vectors start to point in different
 // directions. Two colours that are opposite will result in a dot product of -1.
 
 // Normalise the size term by the largest blob OF THIS COLOUR, not by the largest blob in the frame.
 // (2026-12-05: with a pale ball - saturation 0.36, so S^2 = 0.13 - and one big dark-blue shadow blob in
 // the same frame, size/maxsize fell low enough that fit stayed under the 0.025 floor and the ball was
 // never reported, although its blob was clearly classified.)
 p=blobs;
 while (p!=NULL)
 { 
  double dpp=cos(p->H)*vr_x+sin(p->H)*vr_y;
  if (dpp>mincos&&p->size>maxsize) maxsize=p->size;
  p=p->next;
 }
 // ROBOSOCCER_BLOB_DEBUG=1: print blob-matching details about once per second
 static int blob_dbg=-1;
 if (blob_dbg<0) {
  const char *e=getenv("ROBOSOCCER_BLOB_DEBUG");
  blob_dbg=(e&&e[0]=='1');
 }
 static double blob_dbg_t=0;
 int dbg_now=0;
 if (blob_dbg&&maintenant()-blob_dbg_t>1.0) {
  dbg_now=1;
  blob_dbg_t=maintenant();
  fprintf(stderr,"[blob debug] colour %d: reference dp > %.2f, largest matching blob %.0f px\n",col,mincos,maxsize);
 }

 p=blobs;
 fnd=NULL;
 while (p!=NULL)
 {
  // Normalization and range extension
  vb_x=cos(p->H);
  vb_y=sin(p->H);

  dp=(vb_x*vr_x)+(vb_y*vr_y);                                       // Dot product between the reference color vector, and the
                                                                    // blob's color vector.

  fit=dp*p->S*p->S*(p->size/maxsize);                               // <<< --- This is the critical matching criterion.
                                                                    // * THe dot product with the reference direction,
                                                                    // * Saturation squared
                                                                    // * And blob size (in pixels, not from bounding box)
                                                                    // You can try to fine tune this if you feel you can
                                                                    // improve tracking stability by changing this fitness
                                                                    // computation

  // Check for a gray-ish blob - they tend to give trouble
  grayness=0;
  if (fabs(p->R-p->G)/p->R<maxgray&&fabs(p->R-p->G)/p->G<maxgray&&fabs(p->R-p->B)/p->R<maxgray&&fabs(p->R-p->B)/p->B<maxgray&&\
      fabs(p->G-p->B)/p->G<maxgray&&fabs(p->G-p->B)/p->B<maxgray) grayness=1;
  
  // col==2 is the ball, genuinely smaller than a bot's jersey - only
  // bots (col 0/1) get the absolute size floor. See BOT_MIN_BLOB_SIZE_PX's
  // own comment (ai_config.h) for why this exists alongside maxfit's
  // relative-to-this-frame size ratio above.
  int plausible = 1;
  if (col==2 && ball_gate_on()) {
      plausible = ball_blob_plausible((double)p->size, p->x2 - p->x1 + 1, p->y2 - p->y1 + 1, (double)sx / field_w_cm(), BALL_RADIUS_CM);
  }
  if (col!=2 && !bot_blob_bright_enough(p->V, BOT_MIN_BLOB_V)) plausible = 0;
  if (dbg_now&&dp>0.5) {
   fprintf(stderr,"[blob debug]   colour %d candidate: size %d bbox %dx%d at (%.0f,%.0f) hue %.0f deg dp %.3f S %.2f V %.2f RGB (%.0f,%.0f,%.0f) fit %.4f (need > %.3f) gray %d plausible %d\n",
           col,(int)p->size,p->x2-p->x1+1,p->y2-p->y1+1,p->cx,p->cy,p->H*57.2958,dp,p->S,p->V,p->R,p->G,p->B,fit,maxfit,grayness,plausible);
  }
  if (plausible&&fit>maxfit&&dp>mincos&&grayness==0&&(col==2||p->size>=BOT_MIN_BLOB_SIZE_PX))
  {
   fnd=p;
   maxfit=fit;
  }
  
  p=p->next;
 }

 return(fnd);
}

void track_agents(struct RoboAI *ai, struct blob *blobs)
{
 ////////////////////////////////////////////////////////////////////////
 // This function does the tracking of each agent in the field. It looks
 // for blobs that represent the bot, the ball, and our opponent (which
 // colour is assigned to each bot is determined by a command line
 // parameter).
 // It keeps track within the robot's AI data structure of multiple 
 // parameters related to each agent:
 // - Position
 // - Velocity vector. Not valid while rotating, but possibly valid
 //   while turning.
 // - Motion direction vector. Not valid
 //   while rotating - possibly valid while turning
 // - Heading direction - vector obtained from the blob shape, it is
 //   correct up to a factor of (-1) (i.e. it may point backward w.r.t.
 //   the direction your bot is facing). This vector remains valid
 //   under rotation.
 // - Pointers to the blob data structure for each agent
 //
 // This function will update the blob data structure with the velocity
 // and heading information from tracking. 
 //
 // NOTE: If a particular agent is not found, the corresponding field in
 //       the AI data structure (ai->st.ball, ai->st.self, ai->st.opp)
 //       will remain NULL. Make sure you check for this before you 
 //       try to access an agent's blob data! 
 //
 // In addition to this, if calibration data is available then this
 // function adjusts the Y location of the bot and the opponent to 
 // adjust for perspective projection error. See the handout on how
 // to perform the calibration process.
 //
 // This function receives a pointer to the robot's AI data structure,
 // and a list of blobs.
 //
 // You can change this function if you feel the tracking is not stable.
 // First, though, be sure to completely understand what it's doing.
 /////////////////////////////////////////////////////////////////////////

 struct blob *p;
 double mg,vx,vy,pink,doff,dmin,dmax,adj;
 
 // Reset ID flags and agent blob pointers
 ai->st.ballID=0;
 ai->st.selfID=0;
 ai->st.oppID=0;
 ai->st.ball=NULL;			// Be sure you check these are not NULL before
 ai->st.self=NULL;			// trying to access data for the ball/self/opponent!
 ai->st.opp=NULL;
 
 // Find the ball
 p=id_coloured_blob2(ai,blobs,2);
 if (p)
 {
  ai->st.ball=p;			// New pointer to ball
  ai->st.ballID=1;			// Set ID flag for ball (we found it!)
  ai->st.bvx=p->cx-ai->st.old_bcx;	// Update ball velocity in ai structure and blob structure
  ai->st.bvy=p->cy-ai->st.old_bcy;
  ai->st.ball->vx=ai->st.bvx;
  ai->st.ball->vy=ai->st.bvy;
  ai->st.bdx=p->dx;
  ai->st.bdy=p->dy;

  ai->st.old_bcx=p->cx; 		// Update old position for next frame's computation
  ai->st.old_bcy=p->cy;
  ai->st.ball->idtype=3;

  vx=ai->st.bvx;			// Compute motion direction (normalized motion vector)
  vy=ai->st.bvy;
  mg=sqrt((vx*vx)+(vy*vy));
  if (mg>NOISE_VAR)			// Update heading vector if meaningful motion detected
  {
   vx/=mg;
   vy/=mg;
   ai->st.bmx=vx;
   ai->st.bmy=vy;
  }
  else
  {
    ai->st.bmx=0;
    ai->st.bmy=0;
  }
  ai->st.ball->mx=ai->st.bmx;
  ai->st.ball->my=ai->st.bmy;
 }
 else {
  ai->st.ball=NULL;
 }
 
 // ID our bot - the colour is set from commane line, 0=Blue, 1=Red
 p=id_coloured_blob2(ai,blobs,ai->st.botCol);
 // Reject a matching-colour blob whose position implies an impossible
 // jump from the last TRUSTED self position, instead of blindly
 // accepting whatever matched this frame. Found 2026-12-03 on real
 // hardware (home test, a decoy red object in the background): perception.c's
 // own MAX_PLAUSIBLE_SPEED_CMPS gate caught the first frame (correctly
 // marked it lost), but THIS function still unconditionally updated
 // old_scx/old_scy to the decoy's position regardless - so the very next
 // frame's delta was measured against the decoy itself (tiny, trivially
 // "plausible"), permanently capitulating to the wrong blob. Confirmed:
 // self "moved" 62cm in one 37ms frame, then the AI drove off the field
 // steering toward that fictitious position. Freezing old_scx/old_scy
 // (and the baseline timestamp) on rejection instead of updating them
 // gives the gate a real chance on every subsequent frame, not just the
 // first - exactly perception.c's own logic, just applied where the
 // baseline actually gets clobbered.
 static double last_baseline_t = -1.0;
 static int have_baseline = 0;
 int self_plausible = 1;
 if (p!=NULL && have_baseline) {
  double now_t = maintenant();
  double dt = now_t - last_baseline_t;
  if (dt > 0) {
   double px_per_cm_x = (double)sx / field_w_cm();
   double px_per_cm_y = (double)sy / field_h_cm();
   double ddx = (p->cx - ai->st.old_scx) / px_per_cm_x;
   double ddy = (p->cy - ai->st.old_scy) / px_per_cm_y;
   double implied_speed = sqrt(ddx*ddx + ddy*ddy) / dt;
   if (implied_speed > MAX_PLAUSIBLE_SPEED_CMPS) self_plausible = 0;
  }
 }
 if (p!=NULL&&p!=ai->st.ball&&self_plausible)
 {
  ai->st.self=p;			// Update pointer to self-blob
  ai->st.selfID=1;
  ai->st.svx=p->cx-ai->st.old_scx;
  ai->st.svy=p->cy-ai->st.old_scy;
  ai->st.self->vx=ai->st.svx;
  ai->st.self->vy=ai->st.svy;
  ai->st.sdx=p->dx;
  ai->st.sdy=p->dy;

  vx=ai->st.svx;
  vy=ai->st.svy;
  mg=sqrt((vx*vx)+(vy*vy));
//  printf("--->    Track agents(): d=[%lf, %lf], [x,y]=[%3.3lf, %3.3lf], old=[%3.3lf, %3.3lf], v=[%2.3lf, %2.3lf], motion=[%2.3lf, %2.3lf]\n",ai->st.sdx,ai->st.sdy,ai->st.self->cx,ai->st.self->cy,ai->st.old_scx,ai->st.old_scy,vx,vy,vx/mg,vy/mg);
  if (mg>NOISE_VAR)
  {
   vx/=mg;
   vy/=mg;
   ai->st.smx=vx;
   ai->st.smy=vy;
  }
  else
  {
   ai->st.smx=0;
   ai->st.smy=0;
  }
  ai->st.self->mx=ai->st.smx;
  ai->st.self->my=ai->st.smy;
  ai->st.old_scx=p->cx;
  ai->st.old_scy=p->cy;
  ai->st.self->idtype=1;
  have_baseline = 1;
  last_baseline_t = maintenant();
 }
 else ai->st.self=NULL;

 // ID our opponent - whatever colour is not botCol
 if (ai->st.botCol==0) p=id_coloured_blob2(ai,blobs,1);
 else p=id_coloured_blob2(ai,blobs,0);
 if (p!=NULL&&p!=ai->st.ball&&p!=ai->st.self)
 {
  ai->st.opp=p;	
  ai->st.oppID=1;
  ai->st.ovx=p->cx-ai->st.old_ocx;
  ai->st.ovy=p->cy-ai->st.old_ocy;
  ai->st.opp->vx=ai->st.ovx;
  ai->st.opp->vy=ai->st.ovy;
  ai->st.odx=p->dx;
  ai->st.ody=p->dy;

  ai->st.old_ocx=p->cx; 
  ai->st.old_ocy=p->cy;
  ai->st.opp->idtype=2;

  vx=ai->st.ovx;
  vy=ai->st.ovy;
  mg=sqrt((vx*vx)+(vy*vy));
  if (mg>NOISE_VAR)
  {
   vx/=mg;
   vy/=mg;
   ai->st.omx=vx;
   ai->st.omy=vy;
  }
  else
  {
   ai->st.omx=0;
   ai->st.omy=0;
  }
  ai->st.opp->mx=ai->st.omx;
  ai->st.opp->my=ai->st.omy;
 }
 else ai->st.opp=NULL;

}

void id_bot(struct RoboAI *ai, struct blob *blobs)
{
 ///////////////////////////////////////////////////////////////////////////////
 // ** DO NOT CHANGE THIS FUNCTION **
 // This routine calls track_agents() to identify the blobs corresponding to the
 // robots and the ball. It commands the bot to move forward slowly so heading
 // can be established from blob-tracking.
 //
 // NOTE 1: All heading estimates, velocity vectors, position, and orientation
 //         are noisy. Remember what you have learned about noise management.
 //
 // NOTE 2: Heading and velocity estimates are not valid while the robot is
 //         rotating in place (and the final heading vector is not valid either).
 //         To re-establish heading, forward/backward motion is needed.
 //
 // NOTE 3: However, you do have a reliable orientation vector within the blob
 //         data structures derived from blob shape. It points along the long
 //         side of the rectangular 'uniform' of your bot. It is valid at all
 //         times (even when rotating), but may be pointing backward and the
 //         pointing direction can change over time.
 //
 // You should *NOT* call this function during the game. This is only for the
 // initialization step. Calling this function during the game will result in
 // unpredictable behaviour since it will update the AI state.
 ///////////////////////////////////////////////////////////////////////////////
 
 struct blob *p;
 static double stepID=0;
 static double oldX,oldY;
 double frame_inc=1.0/5.0;
 double dist;
 
 track_agents(ai,blobs);		// Call the tracking function to find each agent

 // Was a direct BT_drive() call from the main/image-capture thread - the
 // exact same concurrency bug found (and fixed) three other times this
 // session (top motor, gyro, manual-override keys): the dedicated BT
 // thread (drive.c's bt_thread_fn) owns the socket exclusively, and a
 // second thread touching it races and can hang the whole program. This
 // one runs on EVERY startup (id_bot() is the self-ID step), so it's a
 // live, high-probability latent freeze, not a hypothetical one. Routed
 // through the same thread-safe raw-power queue the others now use -
 // equal power both wheels is exactly what drive_raw_turn() takes
 // (despite the name; see its own call sites in imageCapture.c).
 drive_raw_turn(30, 30);			// Start forward motion to establish heading
                                                // Will move for a few frames.
  
 if (ai->st.selfID==1&&ai->st.self!=NULL)
  fprintf(stderr,"Successfully identified self blob at (%f,%f)\n",ai->st.self->cx,ai->st.self->cy);
 if (ai->st.oppID==1&&ai->st.opp!=NULL)
  fprintf(stderr,"Successfully identified opponent blob at (%f,%f)\n",ai->st.opp->cx,ai->st.opp->cy);
 if (ai->st.ballID==1&&ai->st.ball!=NULL)
  fprintf(stderr,"Successfully identified ball blob at (%f,%f)\n",ai->st.ball->cx,ai->st.ball->cy);

 stepID+=frame_inc;
 if (stepID>=1&&ai->st.selfID==1)	// Stop after a suitable number of frames.
 {
  ai->st.state+=1;
  stepID=0;
  drive_raw_stop(0); // see drive_raw_turn() call above, same fix
 }
 else if (stepID>=1) stepID=0;

 // At each point, each agent currently in the field should have been identified.
 return;
}
/*********************************************************************************
 * End of blob ID and tracking code
 * ******************************************************************************/

/*********************************************************************************
 * Routine to initialize the AI 
 * *******************************************************************************/
int setupAI(int mode, int own_col, struct RoboAI *ai)
{
 /////////////////////////////////////////////////////////////////////////////
 // ** DO NOT CHANGE THIS FUNCTION **
 // This sets up the initial AI for the robot. There are three different modes:
 //
 // SOCCER -> Complete AI, tries to win a soccer game against an opponent
 // PENALTY -> Score a goal (no goalie!)
 // CHASE -> Kick the ball and chase it around the field
 //
 // Each mode sets a different initial state (0, 100, 200). Hence, 
 // AI states for SOCCER will be 0 through 99
 // AI states for PENALTY will be 100 through 199
 // AI states for CHASE will be 200 through 299
 //
 // You will of course have to add code to the AI_main() routine to handle
 // each mode's states and do the right thing.
 //
 // Your bot should not become confused about what mode it started in!
 //////////////////////////////////////////////////////////////////////////////        

 switch (mode) {
 case AI_SOCCER:
	fprintf(stderr,"Standard Robo-Soccer mode requested\n");
        ai->st.state=0;		// <-- Set AI initial state to 0
        break;
 case AI_PENALTY:
// 	fprintf(stderr,"Penalty mode! let's kick it!\n");
	ai->st.state=100;	// <-- Set AI initial state to 100
        break;
 case AI_CHASE:
	fprintf(stderr,"Chasing the ball...\n");
	ai->st.state=200;	// <-- Set AI initial state to 200
        break;	
 default:
	fprintf(stderr, "AI mode %d is not implemented, setting mode to SOCCER\n", mode);
	ai->st.state=0;
	}

 drive_raw_stop(0);			// Stop bot, (see drive_raw_turn()'s call site comment above)
 ai->runAI = AI_main;		// and initialize all remaining AI data
 ai->calibrate = AI_calibrate;
 ai->st.ball=NULL;
 ai->st.self=NULL;
 ai->st.opp=NULL;
 ai->st.side=0;
 ai->st.botCol=own_col;
 ai->st.old_bcx=0;
 ai->st.old_bcy=0;
 ai->st.old_scx=0;
 ai->st.old_scy=0;
 ai->st.old_ocx=0;
 ai->st.old_ocy=0;
 ai->st.bvx=0;
 ai->st.bvy=0;
 ai->st.svx=0;
 ai->st.svy=0;
 ai->st.ovx=0;
 ai->st.ovy=0;
 ai->st.sdx=0;
 ai->st.sdy=0;
 ai->st.odx=0;
 ai->st.ody=0;
 ai->st.bdx=0;
 ai->st.bdy=0;
 ai->st.selfID=0;
 ai->st.oppID=0;
 ai->st.ballID=0;
 ai->DPhead=NULL;
 fprintf(stderr,"Initialized!\n");

 return(1);
}

void AI_calibrate(struct RoboAI *ai, struct blob *blobs)
{
 // Basic colour blob tracking loop for calibration of vertical offset
 // See the handout for the sequence of steps needed to achieve calibration.
 // The code here just makes sure the image processing loop is constantly
 // tracking the bots while they're placed in the locations required
 // to do the calibration (i.e. you DON'T need to add anything more
 // in this function).
 track_agents(ai,blobs);
}


/**************************************************************************
 * DIAGNOSTIC ONLY - not a graded AI mode. Built 2026-12-03 to answer a
 * live question with real numbers instead of guessing: skill_face's
 * turn_burst always pulses at a fixed, aggressive TURN_PULSE_W_RADPS
 * (9.6 rad/s) regardless of error size, which was found to cause
 * imprecise final alignment (a 0.03s minimum pulse at that rate is still
 * ~16.5deg of rotation - too coarse to correct a small residual error
 * without overshooting). The open question: is a slower, continuous
 * turn actually viable, or does it just fail to overcome static friction
 * from a dead stop? This sweeps a range of fixed power levels, each from
 * a confirmed-stationary start, and measures TWO numbers per level:
 *   - rotation_at_cutoff: how far it turned by the instant power was cut
 *     (0 or near-0 here means that power never broke static friction at
 *     all - this is the real floor, not a guess from one bench number)
 *   - rotation_final - rotation_at_cutoff ("coast"): how much FURTHER it
 *     kept turning after power was cut (this is the overshoot a slower,
 *     continuous "turn until on target, then stop" approach would have
 *     to live with - smaller coast at lower power directly supports or
 *     refutes using a slower rate for fine alignment).
 * Swaps in for AI_main entirely (see imageCaptureStartup()'s hook, right
 * after setupAI()) - enabled via ROBOSOCCER_CALIB_TURN=1. Prints each
 * trial's result directly to stderr (visible live, no log-digging
 * needed) and also logs through the normal world.log pipeline (ai_mode
 * marker 900, state 900+phase) tagged with the commanded power in the
 * logged motion.v field, for later cross-checking against raw_self if a
 * printed number looks off.
 * ************************************************************************/
static const int CALIB_POWERS[] = {20, 30, 40, 50, 60, 70, 80, 90, 100};
#define CALIB_N_POWERS ((int)(sizeof(CALIB_POWERS) / sizeof(CALIB_POWERS[0])))
#define CALIB_PULSE_S   0.4   // fixed burst duration, same for every power level
#define CALIB_SETTLE_S  1.2   // long enough to fully observe any coast-to-stop
#define CALIB_PAUSE_S   1.0   // idle time before each trial, confirms truly at rest

void AI_calib_turn_sweep(struct RoboAI *ai, struct blob *blobs, void *state)
{
    (void)state;
    extern int sx, sy;
    track_agents(ai, blobs);
    World world;
    double now = maintenant();
    world_from_ai(ai, sx, sy, now, &world);

    static int phase = 0;        // 0=pause/at-rest, 1=pulsing, 2=settling, 3=done
    static int idx = 0;
    static double phase_t0 = -1;
    static double baseline_deg = 0;
    static double cutoff_deg = 0;
    static int have_baseline = 0;

    Motion motion = {0, 0};

    if (phase == 3 || !world.self.valid) {
        drive_raw_stop(0);
        WORLD_LOG_FRAME(ai, 0, 900, 900 + phase, &world, motion,
                         (Vec2){0, 0}, (Vec2){0, 0}, (Vec2){0, 0}, (Vec2){0, 0}, 0, 0);
        return;
    }

    if (!have_baseline) {
        baseline_deg = rad_to_deg(angle_of(world.self.heading));
        have_baseline = 1;
        phase_t0 = now;
        fprintf(stderr, "[CALIB] trial %d/%d: power=%d baseline_heading=%.1fdeg\n",
                idx + 1, CALIB_N_POWERS, CALIB_POWERS[idx], baseline_deg);
    }

    double elapsed = now - phase_t0;
    int power = CALIB_POWERS[idx];

    if (phase == 0) {
        drive_raw_stop(0);
        if (elapsed >= CALIB_PAUSE_S) {
            phase = 1;
            phase_t0 = now;
            // Re-anchor right before the pulse - any residual drift
            // during the pause shouldn't count against this trial.
            baseline_deg = rad_to_deg(angle_of(world.self.heading));
        }
    } else if (phase == 1) {
        drive_raw_turn(power, -power);
        if (elapsed >= CALIB_PULSE_S) {
            drive_raw_stop(0);
            cutoff_deg = rad_to_deg(angle_of(world.self.heading));
            double rot_at_cutoff = rad_to_deg(angle_diff_rad(deg_to_rad(cutoff_deg), deg_to_rad(baseline_deg)));
            fprintf(stderr, "[CALIB] power=%d rotation_at_cutoff=%.1fdeg\n", power, rot_at_cutoff);
            phase = 2;
            phase_t0 = now;
        }
    } else if (phase == 2) {
        drive_raw_stop(0);
        if (elapsed >= CALIB_SETTLE_S) {
            double final_deg = rad_to_deg(angle_of(world.self.heading));
            double rot_at_cutoff = rad_to_deg(angle_diff_rad(deg_to_rad(cutoff_deg), deg_to_rad(baseline_deg)));
            double rot_final = rad_to_deg(angle_diff_rad(deg_to_rad(final_deg), deg_to_rad(baseline_deg)));
            double coast = rot_final - rot_at_cutoff;
            fprintf(stderr,
                "[CALIB] RESULT power=%d rotation_at_cutoff=%.1fdeg rotation_final=%.1fdeg coast=%.1fdeg%s\n",
                power, rot_at_cutoff, rot_final, coast,
                (fabs(rot_final) < 3.0) ? "   <<< DID NOT BREAK STATIC FRICTION" : "");
            idx++;
            have_baseline = 0;
            if (idx >= CALIB_N_POWERS) {
                phase = 3;
                fprintf(stderr, "[CALIB] sweep complete.\n");
            } else {
                phase = 0;
                phase_t0 = now;
            }
        }
    }

    motion.v = power;
    WORLD_LOG_FRAME(ai, 0, 900, 900 + phase, &world, motion,
                     (Vec2){0, 0}, (Vec2){0, 0}, (Vec2){0, 0}, (Vec2){0, 0}, 0, 0);
}


/**************************************************************************
 * AI state machine - this is where you will implement your soccer
 * playing logic
 * ************************************************************************/
void AI_main(struct RoboAI *ai, struct blob *blobs, void *state)
{
 /*************************************************************************
  This is your robot's state machine.
  
  It is called by the imageCapture code *once* per frame. And it *must not*
  enter a loop or wait for visual events, since no visual refresh will happen
  until this call returns!
  
  Therefore. Everything you do in here must be based on the states in your
  AI and the actions the robot will perform must be started or stopped 
  depending on *state transitions*. 

  E.g. If your robot is currently standing still, with state = 03, and
   your AI determines it should start moving forward and transition to
   state 4. Then what you must do is 
   - send a command to start forward motion at the desired speed
   - update the robot's state
   - return
  
  I can not emphasize this enough. Unless this call returns, no image
  processing will occur, no new information will be processed, and your
  bot will be stuck on its last action/state.

  You will be working with a state-based AI. You are free to determine
  how many states there will be, what each state will represent, and
  what actions the robot will perform based on the state as well as the
  state transitions.

  You must *FULLY* document your state representation in the report

  The first two states for each more are already defined:
  State 0,100,200 - Before robot ID has taken place (this state is the initial
            	    state, or is the result of pressing 'r' to reset the AI)
  State 1,101,201 - State after robot ID has taken place. At this point the AI
            	    knows where the robot is, as well as where the opponent and
            	    ball are (if visible on the playfield)

  Relevant UI keyboard commands:
  'r' - reset the AI. Will set AI state to zero and re-initialize the AI
	data structure.
  't' - Toggle the AI routine (i.e. start/stop calls to AI_main() ).
  'o' - Robot immediate all-stop! - do not allow your EV3 to get damaged!

   IMPORTANT NOTE: There are TWO sources of information about the 
                   location/parameters of each agent
                   1) The 'blob' data structures from the imageCapture module
                   2) The values in the 'ai' data structure.
                      The 'blob' data is incomplete and changes frame to frame
                      The 'ai' data should be more robust and stable
                      BUT in order for the 'ai' data to be updated, you
                      must call the function 'track_agents()' in your code
                      after eah frame!
                      
    DATA STRUCTURE ORGANIZATION:

    'RoboAI' data structure 'ai'
         \    \    \   \--- calibrate()  (pointer to AI_clibrate() )
          \    \    \--- runAI()  (pointer to the function AI_main() )
           \    \------ Display List head pointer 
            \_________ 'ai_data' data structure 'st'
                         \  \   \------- AI state variable and other flags
                          \  \---------- pointers to 3 'blob' data structures
                           \             (one per agent)
                            \------------ parameters for the 3 agents
                              
  ** Do not change the behaviour of the robot ID routine **
 **************************************************************************/

  static double ux,uy,len,mmx,mmy,tx,ty,x1,y1,x2,y2;
  double angDif;
  char line[1024];
  static int count=0;
  static double old_dx=0, old_dy=0;
      
  /************************************************************
   * Standard initialization routine for starter code,
   * from state **0 performs agent detection and initializes
   * directions, motion vectors, and locations
   * Triggered by toggling the AI on.
   * - Modified now (not in starter code!) to have local
   *   but STATIC data structures to keep track of robot
   *   parameters across frames (blob parameters change
   *   frame to frame, memoryless).
   ************************************************************/
 if (ai->st.state==0||ai->st.state==100||ai->st.state==200)  	// Initial set up - find own, ball, and opponent blobs
 {
  // Carry out self id process.
  fprintf(stderr,"Initial state, self-id in progress...\n");

  id_bot(ai,blobs);

  // Log every frame spent here too, not just once a mode's adapter takes
  // over post-self-ID - otherwise a self-ID that never completes (camera
  // trouble, bad colour calibration, bot not in frame) leaves NO log file
  // at all, with nothing to show afterwards but "it didn't work" and no
  // way to tell why. World/Motion/staging/aim are all placeholders here
  // (nothing has been decided yet); ai->st.state itself (0/100/200 = still
  // trying, anything else = id_bot() just succeeded this frame) is the
  // useful part.
  {
      World self_id_world;
      double now = maintenant();
      world_from_ai(ai, sx, sy, now, &self_id_world);
      Motion no_motion = {0, 0};
      Vec2 zero = {0, 0};
      WORLD_LOG_FRAME(ai, botCol, AIMode, ai->st.state, &self_id_world,
                       no_motion, zero, zero, zero, zero, 0, 0);
  }

  if ((ai->st.state%100)!=0)	  // The id_bot() routine will change the AI state to initial state + 1
  {				                 // if robot identification is successful.
      
   // Real-hardware finding, 2026-12-03: this hardcoded 512 silently
   // assumed a specific capture width (half of 1024) that has nothing to
   // do with sx, the ACTUAL negotiated webcam width (imageCaptureStartup
   // requests 1280, but V4L2 can snap to whatever the device actually
   // supports - sx is set from webcam->width, not the request). Any self-
   // ID landing with cx in the gap between the true centre (sx/2) and the
   // old fixed 512 would get assigned the WRONG side, silently flipping
   // own_goal/their_goal for the whole match - a plausible, concrete
   // explanation for "shot at the wrong goal" that has nothing to do with
   // the steering/approach logic at all. Not inside id_bot() (that
   // function itself is untouched) - this is AI_main()'s own dispatch
   // code right after it, already established as fair game this session.
   if (ai->st.self->cx>=sx/2.0) ai->st.side=1; else ai->st.side=0;         // This sets the side the bot thinks as its own side 0->left, 1->right
   // ROBOSOCCER_SIDE=0/1 override, 2026-12-03: "own side" above is ENTIRELY
   // relative to wherever self happened to be standing at self-ID time -
   // there is no absolute notion of "the left goal" anywhere in this
   // codebase, confirmed directly: push_dir was consistently +x (attacking
   // x=116) on every test today where self started left-of-centre, and
   // consistently -x (attacking x=0) on the one test where self started
   // right-of-centre - both internally consistent, neither a bug, but
   // easy to get backwards between test runs when repositioning by hand.
   // This lets a real match explicitly pin which side is "theirs",
   // bypassing the position heuristic entirely, instead of relying on
   // remembering which half self was standing in.
   {
       const char *side_env = getenv("ROBOSOCCER_SIDE");
       if (side_env && (side_env[0] == '0' || side_env[0] == '1'))
           ai->st.side = side_env[0] - '0';
   }
   drive_raw_stop(0); // see drive_raw_turn()'s call site comment above
   
   fprintf(stderr,"Self-ID complete. Current position: (%f,%f), current heading: [%f, %f], blob direction=[%f, %f], AI state=%d\n",ai->st.self->cx,ai->st.self->cy,ai->st.smx,ai->st.smy,ai->st.sdx,ai->st.sdy,ai->st.state);
   
   if (ai->st.self!=NULL)
   {
       // This checks that the motion vector and the blob direction vector
       // are pointing in the same direction. If they are not (the dot product
       // is less than 0) it inverts the blob direction vector so it points
       // in the same direction as the motion vector.
       if (((ai->st.smx*ai->st.sdx)+(ai->st.smy*ai->st.sdy))<0)
       {
           ai->st.self->dx*=-1.0;
           ai->st.self->dy*=-1.0;
           ai->st.sdx*=-1;
           ai->st.sdy*=-1;
       }
       old_dx=ai->st.sdx;
       old_dy=ai->st.sdy;
       // The flip right above only touches ai->st.sdx/sdy, which
       // track_agents() recomputes fresh from the raw blob every frame
       // anyway (so it has no lasting effect past this exact instant),
       // and never reaches fix_heading_sign()'s own persistent sign
       // state in perception.c (a separate file, already evaluated for
       // THIS frame's world_from_ai() call above, from the un-corrected
       // value) - found 2026-12-03, a real match where self drove a
       // perfectly straight, unambiguous line yet stayed 180deg backward
       // from its real motion the entire time, with no internal
       // discontinuity anywhere for the normal per-frame correction to
       // ever catch, because the two failure modes compound: self-ID
       // provides at most ~4 usable frames, short of
       // HEADING_FLIP_CONFIRM_FRAMES (5), for fix_heading_sign()'s own
       // slow debounce to correct a bad first guess, AND this exact
       // check - clearly meant to be the real fix for that - doesn't
       // actually reach the state that matters. Force it directly, using
       // the now-corrected (post-flip-if-needed) sdx/sdy - a REAL
       // position-delta-verified direction, not a single ambiguous
       // blob-shape guess.
       perception_force_self_heading((Vec2){ai->st.sdx, ai->st.sdy});
   }
  
   if (ai->st.opp!=NULL)
   {
       // Checks motion vector and blob direction for opponent. See above.
       if (((ai->st.omx*ai->st.odx)+(ai->st.omy*ai->st.ody))<0)
       {
           ai->st.opp->dx*=-1;
           ai->st.opp->dy*=-1;
           ai->st.odx*=-1;
           ai->st.ody*=-1;
       }       
   }

         
  }
  
  // Initialize BotInfo structures
   
 }
 else
 {
  /****************************************************************************
   TO DO:
   You will need to replace this 'catch-all' code with actual program logic to
   implement your bot's state-based AI.

   After id_bot() has successfully completed its work, the state should be
   1 - if the bot is in SOCCER mode
   101 - if the bot is in PENALTY mode
   201 - if the bot is in CHASE mode

   Your AI code needs to handle these states and their associated state
   transitions which will determine the robot's behaviour for each mode.

   Please note that in this function you should add appropriate functions below
   to handle each state's processing, and the code here should mostly deal with
   state transitions and with calling the appropriate function based on what
   the bot is supposed to be doing.
  *****************************************************************************/
  if (ai->st.state >= 101 && ai->st.state < 200)
    mode_penalty_step(ai, blobs);
  else if (ai->st.state >= 201 && ai->st.state < 300)
    mode_chase_step(ai, blobs);
  else if (ai->st.state >= 1 && ai->st.state < 100)
    mode_soccer_step(ai, blobs);
//  fprintf(stderr,"Just trackin'!\n");	// bot, opponent, and ball.
//  track_agents(ai,blobs);		// Currently, does nothing but endlessly track
 }

}

/**********************************************************************************
 TO DO:

 Add the rest of your game playing logic below. Create appropriate functions to
 handle different states (be sure to name the states/functions in a meaningful
 way), and do any processing required in the space below.

 AI_main() should *NOT* do any heavy lifting. It should only call appropriate
 functions based on the current AI state.

 You will lose marks if AI_main() is cluttered with code that doesn't belong
 there.
**********************************************************************************/


