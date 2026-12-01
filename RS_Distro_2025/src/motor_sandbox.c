/***************************************************
 Motor sandbox: drive an external motor on EV3 port C, interactively.
 Standalone; not part of the roboSoccer build.

 Build (from src/):
   gcc -O2 -g motor_sandbox.c API/btcomm.c -lbluetooth -lm -o motor_sandbox
 Run:
   ./motor_sandbox

 Keys (no Enter needed):
   p  power mode      (asks for power, open-loop, runs until another key)
   s  speed mode      (asks for speed, regulated, runs until another key)
   a  angle mode      (asks for target angle in degrees + speed, absolute)
   r  relative angle  (asks for degrees to turn from here + speed)
   +/-  adjust the running power/speed by 5
   z  zero: call the current position 0 degrees
   g  print current angle
   SPACE  stop (brake)       c  stop (coast)       q  quit

 Angles are relative to wherever you last pressed 'z' (or program start).
***************************************************/

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <signal.h>
#include <termios.h>
#include <sys/select.h>
#include <sys/time.h>
#include <sys/socket.h>
#include <math.h>
#include "API/btcomm.h"

#define EXT_MOTOR     MOTOR_C
#define WHEEL_MOTORS  (MOTOR_A | MOTOR_D)   // released (coast) so the wheels turn freely
#define EXT_MOTOR_IDX 2          // opOUTPUT_GET_COUNT takes a port index 0-3 (A-D), not a mask

// Defined in btcomm.c, not declared in btcomm.h
extern int *socket_id;


#ifndef HEXKEY
	#define HEXKEY "00:16:53:56:55:D9"
#endif

/* ======================================================================
 *  EV3 extensions (candidates to move into btcomm.c)
 * ====================================================================== */

// Send a direct command and read the reply. Stamps the message counter.
// Returns 0 if the brick replied "direct command OK" (0x02), -1 otherwise.
static int ev3_send(unsigned char *cmd, int len, unsigned char *reply)
{
    cmd[2] = message_id_counter & 0xFF;
    cmd[3] = (message_id_counter >> 8) & 0xFF;
    memset(reply, 0, 1024);
    {   // drop any stale/late replies so we never pair a command with the wrong answer
        unsigned char junk[1024];
        while (recv(*socket_id, junk, sizeof junk, MSG_DONTWAIT) > 0) ;
    }
    if (write(*socket_id, cmd, len) < 0) return -1;
    if (read(*socket_id, reply, 1023) <= 0) return -1;
    message_id_counter++;
    return (reply[4] == 0x02) ? 0 : -1;
}

// Open-loop POWER on any set of ports. Replacement for BT_motor_port_start(), whose
// command header is 0x80 ("no reply") yet it then read()s for a reply, so it blocks.
int BT_motor_port_power(char port_ids, char power)
{
    unsigned char reply[1024];
    unsigned char cmd[15] = {
        0x0D, 0x00,  0x00, 0x00,  0x00,  0x00, 0x00,
        opOUTPUT_POWER, 0x00, 0x00, 0x81, 0x00,
        opOUTPUT_START, 0x00, 0x00
    };
    if (power > 100 || power < -100 || port_ids <= 0 || port_ids > 0x0F) {
        fprintf(stderr, "BT_motor_port_power: bad arguments\n");
        return -1;
    }
    cmd[9]  = port_ids;
    cmd[11] = (unsigned char)power;
    cmd[14] = port_ids;
    return ev3_send(cmd, 15, reply);
}

// Regulated SPEED on any set of ports (opOUTPUT_SPEED + opOUTPUT_START).
// BT_turn_speed does the same, but needs two ports.
int BT_motor_port_speed(char port_ids, char speed)
{
    unsigned char reply[1024];
    unsigned char cmd[15] = {
        0x0D, 0x00,  0x00, 0x00,  0x00,  0x00, 0x00,
        opOUTPUT_SPEED, 0x00, 0x00, 0x81, 0x00,
        opOUTPUT_START, 0x00, 0x00
    };
    if (speed > 100 || speed < -100 || port_ids <= 0 || port_ids > 0x0F) {
        fprintf(stderr, "BT_motor_port_speed: bad arguments\n");
        return -1;
    }
    cmd[9]  = port_ids;
    cmd[11] = (unsigned char)speed;
    cmd[14] = port_ids;
    return ev3_send(cmd, 15, reply);
}

// Read the motor's tacho count in degrees (opOUTPUT_GET_COUNT).
// port_idx is 0-3 for A-D. Returns 0 on success, -1 on failure.
int BT_motor_get_count(int port_idx, int *degrees)
{
    unsigned char reply[1024];
    unsigned char cmd[11] = {
        0x09, 0x00,  0x00, 0x00,  0x00,  0x04, 0x00,     // 4 bytes of global vars
        opOUTPUT_GET_COUNT, 0x00, 0x00, 0x60             // layer, port idx, -> GV0
    };
    int v;
    cmd[9] = (unsigned char)port_idx;
    if (ev3_send(cmd, 11, reply) != 0) return -1;
    memcpy(&v, &reply[5], sizeof(int));
    *degrees = v;
    return 0;
}

// Rotate by `degrees` (relative, sign = direction) at |speed| in [1,100],
// using the brick's own regulated step command (opOUTPUT_STEP_SPEED) with a
// short ramp-up / ramp-down. Returns immediately; poll BT_motor_get_count.
// brake: 1 = brake at the end, 0 = coast.
int BT_motor_step_speed(char port_ids, char speed, int degrees, int brake)
{
    unsigned char reply[1024];
    unsigned char cmd[29];
    int mag = abs(degrees);
    int ramp, s1, s2, s3, sp;

    if (speed == 0 || speed > 100 || speed < -100 || port_ids <= 0 || port_ids > 0x0F) {
        fprintf(stderr, "BT_motor_step_speed: bad arguments\n");
        return -1;
    }
    if (mag == 0) return 0;

    sp = (degrees < 0) ? -abs(speed) : abs(speed);    // direction via speed's sign
    ramp = mag / 4 < 30 ? mag / 4 : 30;                 // ramp up/down degrees
    s1 = ramp;
    s3 = ramp;
    s2 = mag - s1 - s3;

    int i = 0;
    cmd[i++] = 27; cmd[i++] = 0;            // length - 2
    cmd[i++] = 0;  cmd[i++] = 0;            // message counter
    cmd[i++] = 0;                           // direct command, reply wanted
    cmd[i++] = 0;  cmd[i++] = 0;            // no global/local vars
    cmd[i++] = opOUTPUT_STEP_SPEED;
    cmd[i++] = 0x00;                        // layer
    cmd[i++] = (unsigned char)port_ids;     // port mask
    cmd[i++] = 0x81; cmd[i++] = (unsigned char)sp;
    int steps[3] = {s1, s2, s3};
    for (int k = 0; k < 3; k++) {
        cmd[i++] = 0x83;
        cmd[i++] = steps[k] & 0xFF;
        cmd[i++] = (steps[k] >> 8) & 0xFF;
        cmd[i++] = (steps[k] >> 16) & 0xFF;
        cmd[i++] = (steps[k] >> 24) & 0xFF;
    }
    cmd[i++] = 0x81; cmd[i++] = brake ? 1 : 0;
    return ev3_send(cmd, i, reply);
}

/* ======================================================================
 *  Terminal helpers
 * ====================================================================== */

static struct termios g_cooked, g_raw;

static void term_raw(void)    { tcsetattr(STDIN_FILENO, TCSANOW, &g_raw); }
static void term_cooked(void) { tcsetattr(STDIN_FILENO, TCSANOW, &g_cooked); }

static void shutdown_all(void)
{
    BT_motor_port_stop(EXT_MOTOR, 1);
    BT_motor_port_stop(WHEEL_MOTORS, 0);
    BT_close();
    term_cooked();
}

static void on_signal(int sig)
{
    (void)sig;
    BT_motor_port_stop(EXT_MOTOR, 1);
    BT_motor_port_stop(WHEEL_MOTORS, 0);
    term_cooked();
    _exit(0);
}

// Prompt for a number in cooked mode. Returns 0 on success, -1 if blank/invalid.
static int ask_int(const char *prompt, int lo, int hi, int *out)
{
    char line[64];
    tcflush(STDIN_FILENO, TCIFLUSH);
    term_cooked();
    printf("\n%s [%d..%d]: ", prompt, lo, hi);
    fflush(stdout);
    int ok = 0;
    if (fgets(line, sizeof line, stdin)) {
        char *end;
        long v = strtol(line, &end, 10);
        if (end != line && v >= lo && v <= hi) { *out = (int)v; ok = 1; }
    }
    term_raw();
    if (!ok) printf("(cancelled)\n");
    return ok ? 0 : -1;
}

static int clampi(int v, int lo, int hi) { return v < lo ? lo : v > hi ? hi : v; }

/* ======================================================================
 *  Modes
 * ====================================================================== */

typedef enum { M_IDLE, M_POWER, M_SPEED } RunMode;

static int g_zero = 0;     // tacho count that counts as 0 degrees

static int angle_now(int *ang)
{
    int c;
    if (BT_motor_get_count(EXT_MOTOR_IDX, &c) != 0) return -1;
    *ang = c - g_zero;
    return 0;
}

// Go to an absolute angle (relative to g_zero). Blocks until settled, timed out,
// or any key is pressed (which aborts and brakes).
static void goto_angle(int target, int speed)
{
    int ang, last = 0x7fffffff, stable = 0;

    if (angle_now(&ang) != 0) { printf("angle read failed\n"); return; }
    int delta = target - ang;
    printf("\nat %d deg -> target %d deg (move %d) at speed %d\n", ang, target, delta, speed);
    if (abs(delta) <= 1) { printf("already there\n"); return; }
    if (BT_motor_step_speed(EXT_MOTOR, (char)speed, delta, 1) != 0) {
        printf("step command failed\n");
        return;
    }

    for (int t = 0; t < 200; t++) {          // up to 10 s at 20 Hz
        usleep(50000);
        fd_set fds; struct timeval tv = {0, 0};
        FD_ZERO(&fds); FD_SET(STDIN_FILENO, &fds);
        if (select(STDIN_FILENO + 1, &fds, NULL, NULL, &tv) > 0) {      // key pressed -> abort
            char junk; read(STDIN_FILENO, &junk, 1);
            BT_motor_port_stop(EXT_MOTOR, 1);
            printf("\naborted\n");
            return;
        }
        if (angle_now(&ang) != 0) continue;
        printf("\r  angle: %6d deg   ", ang); fflush(stdout);
        stable = (ang == last) ? stable + 1 : 0;
        last = ang;
        if (abs(ang - target) <= 3 && stable >= 3) break;
        if (stable >= 20) break;                         // stalled for 1 s
    }
    printf("\nsettled at %d deg (error %d)\n", ang, ang - target);
}

static void print_menu(void)
{
    printf("\n[p]ower  [s]peed  [a]ngle  [r]elative-angle  [+/-] adjust  [z]ero  [g]et angle  [SPACE] stop  [c]oast  [q]uit\n");
}

int main(int argc, char **argv)
{

    if (BT_open(HEXKEY) != 0) {
        fprintf(stderr, "BT_open(%s) failed\n", HEXKEY);
        return 1;
    }

    // Never block forever waiting on the brick: every read() in btcomm.c (and
    // ours) gives up after 500 ms, so the keyboard loop always gets control back.
    {
        struct timeval rt = {0, 500000};
        setsockopt(*socket_id, SOL_SOCKET, SO_RCVTIMEO, &rt, sizeof rt);
    }

    // Unlock the wheels: the brick holds A/D until told otherwise. Stop with
    // brake=0 (coast) so they spin freely.
    BT_motor_port_stop(WHEEL_MOTORS, 0);

    tcgetattr(STDIN_FILENO, &g_cooked);
    g_raw = g_cooked;
    g_raw.c_lflag &= ~(ICANON | ECHO);
    g_raw.c_cc[VMIN] = 1;
    g_raw.c_cc[VTIME] = 0;
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    term_raw();

    RunMode mode = M_IDLE;
    int level = 0;
    int ang;

    if (angle_now(&ang) == 0) g_zero = ang + g_zero;    // start at 0
    print_menu();

    int idle_ticks = 0;
    for (;;) {
        // Poll the keyboard every 50 ms; refresh the angle readout every 10 ticks.
        // (The refresh is a Bluetooth round trip, so don't do it on every pass.)
        fd_set fds; struct timeval tv = {0, 50000};
        FD_ZERO(&fds); FD_SET(STDIN_FILENO, &fds);
        if (select(STDIN_FILENO + 1, &fds, NULL, NULL, &tv) <= 0) {
            if (++idle_ticks < 10) continue;
            idle_ticks = 0;
            if (angle_now(&ang) == 0) {
                printf("\r  mode=%s level=%d  angle=%6d deg   ",
                       mode == M_POWER ? "power" : mode == M_SPEED ? "speed" : "idle",
                       level, ang);
                fflush(stdout);
            }
            continue;
        }

        char k;
        if (read(STDIN_FILENO, &k, 1) <= 0) break;

        if (k == 'q') break;
        else if (k == ' ') { BT_motor_port_stop(EXT_MOTOR, 1); mode = M_IDLE; printf("\nstopped (brake)\n"); }
        else if (k == 'c') { BT_motor_port_stop(EXT_MOTOR, 0); mode = M_IDLE; printf("\nstopped (coast)\n"); }
        else if (k == 'z') { if (angle_now(&ang) == 0) { g_zero += ang; printf("\nzeroed\n"); } }
        else if (k == 'g') { if (angle_now(&ang) == 0) printf("\nangle = %d deg\n", ang); }
        else if (k == 'p' || k == 's') {
            int v;
            if (ask_int(k == 'p' ? "power" : "speed", -100, 100, &v) == 0) {
                level = v;
                mode = (k == 'p') ? M_POWER : M_SPEED;
                if (mode == M_POWER) BT_motor_port_power(EXT_MOTOR, (char)level);
                else                 BT_motor_port_speed(EXT_MOTOR, (char)level);
            }
        }
        else if ((k == '+' || k == '-' || k == '=') && mode != M_IDLE) {
            level = clampi(level + (k == '-' ? -5 : 5), -100, 100);
            if (mode == M_POWER) BT_motor_port_power(EXT_MOTOR, (char)level);
            else                 BT_motor_port_speed(EXT_MOTOR, (char)level);
        }
        else if (k == 'a' || k == 'r') {
            int tgt, spd;
            if (ask_int(k == 'a' ? "target angle (deg, relative to zero)" : "degrees to turn (+/-)",
                        -36000, 36000, &tgt) == 0 &&
                ask_int("speed (magnitude)", 1, 100, &spd) == 0) {
                if (k == 'r') {
                    if (angle_now(&ang) != 0) { printf("angle read failed\n"); continue; }
                    tgt += ang;
                }
                BT_motor_port_stop(EXT_MOTOR, 1);
                mode = M_IDLE;
                goto_angle(tgt, spd);
            }
        }
        else print_menu();
    }

    shutdown_all();
    printf("\nbye\n");
    return 0;
}
