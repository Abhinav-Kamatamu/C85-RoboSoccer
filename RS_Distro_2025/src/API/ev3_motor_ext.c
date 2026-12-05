/***********************************************************************************************************************
 *
 *      ev3_motor_ext.c - Extended EV3 motor API (regulated speed, tacho/encoder reads,
 *      synchronized step/time moves). See ev3_motor_ext.h for provenance.
 *
 ***********************************************************************************************************************/
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "btcomm.h"
#include "ev3_motor_ext.h"

extern int *socket_id;	// Defined in btcomm.c

static int BT_motor_valid_ports(char port_ids)
{
 if (port_ids<=0 || port_ids>0x0F)
 {
  fprintf(stderr,"Motor command: port mask must be in [1, 15]\n");
  return(0);
 }
 return(1);
}

// opOUTPUT_SET_TYPE, opOUTPUT_READ and opOUTPUT_GET_COUNT take a port *number*
// (A=0 ... D=3), unlike every other output opcode, which takes a bit mask.
static int BT_motor_valid_port_no(int port_no)
{
 if (port_no<0 || port_no>3)
 {
  fprintf(stderr,"Motor command: port number must be in [0, 3] (A=0, B=1, C=2, D=3)\n");
  return(0);
 }
 return(1);
}

static int BT_motor_port_count(char port_ids)
{
 int count=0;
 int bit;
 for (bit=0; bit<4; bit++)
  if (port_ids&(1<<bit)) count++;
 return(count);
}

static void BT_motor_append_lc0(unsigned char *payload, int *length, int value)
{
 payload[(*length)++]=(unsigned char)LC0(value);
}

static void BT_motor_append_lc1(unsigned char *payload, int *length, int value)
{
 payload[(*length)++]=(unsigned char)LC1_byte0();
 payload[(*length)++]=(unsigned char)value;
}

static void BT_motor_append_lc2(unsigned char *payload, int *length, int value)
{
 unsigned int encoded=(unsigned int)value;
 payload[(*length)++]=(unsigned char)LC2_byte0();
 payload[(*length)++]=(unsigned char)(encoded&0xFF);
 payload[(*length)++]=(unsigned char)((encoded>>8)&0xFF);
}

static void BT_motor_append_lc4(unsigned char *payload, int *length, int value)
{
 unsigned int encoded=(unsigned int)value;
 payload[(*length)++]=(unsigned char)(PRIMPAR_LONG|PRIMPAR_CONST|PRIMPAR_4_BYTES);
 payload[(*length)++]=(unsigned char)(encoded&0xFF);
 payload[(*length)++]=(unsigned char)((encoded>>8)&0xFF);
 payload[(*length)++]=(unsigned char)((encoded>>16)&0xFF);
 payload[(*length)++]=(unsigned char)((encoded>>24)&0xFF);
}

static void BT_motor_append_gv1(unsigned char *payload, int *length, int offset)
{
 payload[(*length)++]=(unsigned char)(PRIMPAR_LONG|PRIMPAR_VARIABEL|PRIMPAR_GLOBAL|PRIMPAR_1_BYTE);
 payload[(*length)++]=(unsigned char)(offset&0xFF);
}

static void BT_motor_append_gv4(unsigned char *payload, int *length, int offset)
{
 payload[(*length)++]=(unsigned char)(PRIMPAR_LONG|PRIMPAR_VARIABEL|PRIMPAR_GLOBAL|PRIMPAR_4_BYTES);
 payload[(*length)++]=(unsigned char)(offset&0xFF);
 payload[(*length)++]=(unsigned char)((offset>>8)&0xFF);
 payload[(*length)++]=(unsigned char)((offset>>16)&0xFF);
 payload[(*length)++]=(unsigned char)((offset>>24)&0xFF);
}

static int BT_motor_send_command(const unsigned char *payload, int payload_length,
                                 int global_memory_size, unsigned char *reply)
{
 unsigned char command[64];
 int command_length=payload_length+7;
 int bytes_written=0;
 int bytes_read=0;
 int reply_length;
 int sent_id=message_id_counter&0xFFFF;
 int stale_replies=0;
 unsigned char discarded_reply[1024];
 unsigned char *reply_buffer=reply;

 // The firmware allows at most 1021 bytes of global (reply) memory per direct command
 if (payload_length<1 || command_length>(int)sizeof(command) ||
     global_memory_size<0 || global_memory_size>1021)
 {
  fprintf(stderr,"Motor command: invalid command size\n");
  return(-1);
 }

 memset(command,0,sizeof(command));
 command[0]=(unsigned char)((command_length-2)&0xFF);
 command[1]=(unsigned char)((command_length-2)>>8);
 command[2]=(unsigned char)(message_id_counter&0xFF);
 command[3]=(unsigned char)((message_id_counter>>8)&0xFF);
 command[4]=0x00;
 command[5]=(unsigned char)(global_memory_size&0xFF);
 command[6]=(unsigned char)((global_memory_size>>8)&0xFF);
 memcpy(&command[7],payload,payload_length);

 while (bytes_written<command_length)
 {
  int written=(int)write(*socket_id,&command[bytes_written],command_length-bytes_written);
  if (written<=0)
  {
   perror("Motor command write failed");
   message_id_counter++;
   return(-1);
  }
  bytes_written+=written;
 }
 message_id_counter++;

 if (reply_buffer==NULL) reply_buffer=discarded_reply;
 for (;;)
 {
  bytes_read=0;
  memset(reply_buffer,0,1024);
  while (bytes_read<2)
  {
   int received=(int)read(*socket_id,&reply_buffer[bytes_read],2-bytes_read);
   if (received<=0)
   {
    perror("Motor command reply read failed");
    return(-1);
   }
   bytes_read+=received;
  }
  reply_length=(int)reply_buffer[0]+((int)reply_buffer[1]<<8)+2;
  if (reply_length<5 || reply_length>1024)
  {
   fprintf(stderr,"Motor command: invalid reply length\n");
   return(-1);
  }
  while (bytes_read<reply_length)
  {
   int received=(int)read(*socket_id,&reply_buffer[bytes_read],reply_length-bytes_read);
   if (received<=0)
   {
    perror("Motor command reply read failed");
    return(-1);
   }
   bytes_read+=received;
  }
  // The EV3 echoes the message id. A reply carrying another id belongs to an
  // earlier command, so its payload must not be handed back as this one's.
  if (((int)reply_buffer[2]+((int)reply_buffer[3]<<8))==sent_id) break;
  if (++stale_replies>8)
  {
   fprintf(stderr,"Motor command: no reply with matching message id\n");
   return(-1);
  }
 }
 if (reply_buffer[4]!=0x02)
 {
  fprintf(stderr,"Motor command failed (reply type 0x%02X)\n",reply_buffer[4]);
  return(-1);
 }
 return(0);
}

static int BT_motor_send_ports(unsigned char opcode, char port_ids,
                               unsigned char *reply)
{
 unsigned char payload[8];
 int length=0;
 if (!BT_motor_valid_ports(port_ids)) return(-1);
 payload[length++]=opcode;
 BT_motor_append_lc0(payload,&length,0);
 BT_motor_append_lc0(payload,&length,(unsigned char)port_ids);
 return BT_motor_send_command(payload,length,0,reply);
}

////////////////////////////////////////////////////////////////////////////////
// Selects the motor type that the EV3 associates with one output port.
// Inputs: port_no - port NUMBER, not a mask (MOTOR_NO_A=0 through MOTOR_NO_D=3)
//         motor_type - 7 for a Large Motor or 8 for a Medium Motor
// Returns: 0 on success; -1 for invalid input or a communication error
// Note: the EV3 detects motor types by itself and overwrites this value, so
//       this call is rarely needed.
////////////////////////////////////////////////////////////////////////////////
int BT_motor_set_type(char port_no, int motor_type)
{
 unsigned char payload[8];
 int length=0;
 if (!BT_motor_valid_port_no(port_no)) return(-1);
 if (motor_type!=7 && motor_type!=8)
 {
  fprintf(stderr,"BT_motor_set_type: type must be 7 (large) or 8 (medium)\n");
  return(-1);
 }
 payload[length++]=opOUTPUT_SET_TYPE;
 BT_motor_append_lc0(payload,&length,0);
 BT_motor_append_lc0(payload,&length,port_no);
 BT_motor_append_lc0(payload,&length,motor_type);
 return BT_motor_send_command(payload,length,0,NULL);
}

////////////////////////////////////////////////////////////////////////////////
// Resets the selected motor output(s): zeroes the step count that the
// step/time moves and BT_motor_get_reading use. It does not change the count
// read by BT_motor_get_count / BT_motor_get_position (see BT_motor_clear_count).
// Inputs: port_ids - one or more output port bits (MOTOR_A through MOTOR_D)
// Returns: 0 on success; -1 for invalid input or a communication error
////////////////////////////////////////////////////////////////////////////////
int BT_motor_reset(char port_ids)
{
 return BT_motor_send_ports(opOUTPUT_RESET,port_ids,NULL);
}

////////////////////////////////////////////////////////////////////////////////
// Sets the open-loop power value for the selected motor output(s).
// Inputs: port_ids - one or more output port bits (MOTOR_A through MOTOR_D)
//         power - power percentage in [-100, 100]
// Returns: 0 on success; -1 for invalid input or a communication error
////////////////////////////////////////////////////////////////////////////////
int BT_motor_set_power(char port_ids, int power)
{
 unsigned char payload[8];
 int length=0;
 if (!BT_motor_valid_ports(port_ids)) return(-1);
 if (power < -100 || power > 100)
 {
  fprintf(stderr,"BT_motor_set_power: power must be in [-100, 100]\n");
  return(-1);
 }
 payload[length++]=opOUTPUT_POWER;
 BT_motor_append_lc0(payload,&length,0);
 BT_motor_append_lc0(payload,&length,(unsigned char)port_ids);
 BT_motor_append_lc1(payload,&length,power);
 return BT_motor_send_command(payload,length,0,NULL);
}

////////////////////////////////////////////////////////////////////////////////
// Sets the regulated speed percentage for the selected motor output(s).
// Inputs: port_ids - one or more output port bits (MOTOR_A through MOTOR_D)
//         speed - speed percentage in [-100, 100]
// Returns: 0 on success; -1 for invalid input or a communication error
////////////////////////////////////////////////////////////////////////////////
int BT_motor_set_speed(char port_ids, int speed)
{
 unsigned char payload[8];
 int length=0;
 if (!BT_motor_valid_ports(port_ids)) return(-1);
 if (speed < -100 || speed > 100)
 {
  fprintf(stderr,"BT_motor_set_speed: speed must be in [-100, 100]\n");
  return(-1);
 }
 payload[length++]=opOUTPUT_SPEED;
 BT_motor_append_lc0(payload,&length,0);
 BT_motor_append_lc0(payload,&length,(unsigned char)port_ids);
 BT_motor_append_lc1(payload,&length,speed);
 return BT_motor_send_command(payload,length,0,NULL);
}

////////////////////////////////////////////////////////////////////////////////
// Starts the selected motor output(s) using the previously configured values.
// Inputs: port_ids - one or more output port bits (MOTOR_A through MOTOR_D)
// Returns: 0 on success; -1 for invalid input or a communication error
////////////////////////////////////////////////////////////////////////////////
int BT_motor_start(char port_ids)
{
 return BT_motor_send_ports(opOUTPUT_START,port_ids,NULL);
}

////////////////////////////////////////////////////////////////////////////////
// Sets the direction convention for the selected motor output(s).
// Inputs: port_ids - one or more output port bits (MOTOR_A through MOTOR_D)
//         polarity - -1 for backward, 0 for opposite, or 1 for forward
// Returns: 0 on success; -1 for invalid input or a communication error
////////////////////////////////////////////////////////////////////////////////
int BT_motor_set_polarity(char port_ids, int polarity)
{
 unsigned char payload[8];
 int length=0;
 if (!BT_motor_valid_ports(port_ids)) return(-1);
 if (polarity < -1 || polarity > 1)
 {
  fprintf(stderr,"BT_motor_set_polarity: polarity must be -1, 0, or 1\n");
  return(-1);
 }
 payload[length++]=opOUTPUT_POLARITY;
 BT_motor_append_lc0(payload,&length,0);
 BT_motor_append_lc0(payload,&length,(unsigned char)port_ids);
 BT_motor_append_lc0(payload,&length,polarity);
 return BT_motor_send_command(payload,length,0,NULL);
}

////////////////////////////////////////////////////////////////////////////////
// Reads the measured speed and the move step count of one motor output.
// Inputs: port_no - port NUMBER, not a mask (MOTOR_NO_A=0 through MOTOR_NO_D=3)
//         speed - non-NULL output pointer for the signed speed percentage
//         tacho_count - non-NULL output pointer for the signed step count
// Returns: 0 on success; -1 for invalid input or a communication error
// Note: this step count is the EV3's per-move counter. The firmware zeroes it
//       whenever the motor is stopped (and on BT_motor_reset), so it is not an
//       odometer - use BT_motor_get_count / BT_motor_get_position for that.
////////////////////////////////////////////////////////////////////////////////
int BT_motor_get_reading(char port_no, int *speed, int *tacho_count)
{
 unsigned char payload[16];
 unsigned char reply[1024];
 int length=0;
 if (!BT_motor_valid_port_no(port_no)) return(-1);
 if (speed==NULL || tacho_count==NULL)
 {
  fprintf(stderr,"BT_motor_get_reading: output pointers must not be NULL\n");
  return(-1);
 }
 // Reply memory: 4-byte tacho at offset 0, 1-byte speed at offset 4. The EV3
 // writes the tacho with a 32-bit store, so it is kept on a 4-byte boundary.
 payload[length++]=opOUTPUT_READ;
 BT_motor_append_lc0(payload,&length,0);
 BT_motor_append_lc0(payload,&length,port_no);
 BT_motor_append_gv1(payload,&length,4);
 BT_motor_append_gv4(payload,&length,0);
 if (BT_motor_send_command(payload,length,5,reply)<0) return(-1);
 *tacho_count=(int)((unsigned int)reply[5] |
                    ((unsigned int)reply[6]<<8) |
                    ((unsigned int)reply[7]<<16) |
                    ((unsigned int)reply[8]<<24));
 *speed=(int)(signed char)reply[9];
 return(0);
}

////////////////////////////////////////////////////////////////////////////////
// Checks whether any selected motor output is currently busy.
// Inputs: port_ids - one or more output port bits (MOTOR_A through MOTOR_D)
// Returns: 1 if any selected output is busy, 0 if idle, or -1 on error
////////////////////////////////////////////////////////////////////////////////
int BT_motor_is_busy(char port_ids)
{
 unsigned char payload[8];
 unsigned char reply[1024];
 int length=0;
 if (!BT_motor_valid_ports(port_ids)) return(-1);
 payload[length++]=opOUTPUT_TEST;
 BT_motor_append_lc0(payload,&length,0);
 BT_motor_append_lc0(payload,&length,(unsigned char)port_ids);
 BT_motor_append_gv1(payload,&length,0);
 if (BT_motor_send_command(payload,length,1,reply)<0) return(-1);
 return reply[5]!=0;
}

////////////////////////////////////////////////////////////////////////////////
// Blocks the EV3 command until the selected motor output(s) are ready.
// Inputs: port_ids - one or more output port bits (MOTOR_A through MOTOR_D)
// Returns: 0 on success; -1 for invalid input or a communication error
// Note: this call does not return until the step/time/sync move finishes, and
//       the EV3 ignores other commands meanwhile. A motor that is blocked and
//       never reaches its target keeps it waiting - poll BT_motor_is_busy
//       instead when a timeout is needed.
////////////////////////////////////////////////////////////////////////////////
int BT_motor_wait(char port_ids)
{
 return BT_motor_send_ports(opOUTPUT_READY,port_ids,NULL);
}

static int BT_motor_step_or_time(unsigned char opcode, char port_ids, int power_or_speed,
                                 int ramp_up, int duration, int ramp_down, int brake)
{
 unsigned char payload[32];
 int length=0;
 if (!BT_motor_valid_ports(port_ids)) return(-1);
 if (power_or_speed < -100 || power_or_speed > 100 ||
     ramp_up<0 || duration<0 || ramp_down<0 ||
     (brake!=0 && brake!=1))
 {
  fprintf(stderr,"Motor move: invalid power, duration, ramp, or brake value\n");
  return(-1);
 }
 payload[length++]=opcode;
 BT_motor_append_lc0(payload,&length,0);
 BT_motor_append_lc0(payload,&length,(unsigned char)port_ids);
 BT_motor_append_lc1(payload,&length,power_or_speed);
 BT_motor_append_lc4(payload,&length,ramp_up);
 BT_motor_append_lc4(payload,&length,duration);
 BT_motor_append_lc4(payload,&length,ramp_down);
 BT_motor_append_lc0(payload,&length,brake);
 return BT_motor_send_command(payload,length,0,NULL);
}

////////////////////////////////////////////////////////////////////////////////
// Runs an open-loop power move for a tacho distance with acceleration ramps.
// Inputs: port_ids - one or more output port bits (MOTOR_A through MOTOR_D)
//         power - power percentage in [-100, 100]
//         ramp_up_degrees/run_degrees/ramp_down_degrees - tacho degrees
//         brake - 1 to brake at the end, 0 to coast
// Returns: 0 on command success; -1 for invalid input or a communication error
////////////////////////////////////////////////////////////////////////////////
int BT_motor_step_power(char port_ids, int power, int ramp_up_degrees,
                        int run_degrees, int ramp_down_degrees, int brake)
{
 return BT_motor_step_or_time(opOUTPUT_STEP_POWER,port_ids,power,
                              ramp_up_degrees,run_degrees,ramp_down_degrees,brake);
}

////////////////////////////////////////////////////////////////////////////////
// Runs an open-loop power move for a duration with acceleration ramps.
// Inputs: port_ids - one or more output port bits (MOTOR_A through MOTOR_D)
//         power - power percentage in [-100, 100]
//         ramp_up_ms/run_ms/ramp_down_ms - durations in milliseconds
//         brake - 1 to brake at the end, 0 to coast
// Returns: 0 on command success; -1 for invalid input or a communication error
////////////////////////////////////////////////////////////////////////////////
int BT_motor_time_power(char port_ids, int power, int ramp_up_ms,
                        int run_ms, int ramp_down_ms, int brake)
{
 return BT_motor_step_or_time(opOUTPUT_TIME_POWER,port_ids,power,
                              ramp_up_ms,run_ms,ramp_down_ms,brake);
}

////////////////////////////////////////////////////////////////////////////////
// Runs a regulated-speed move for a tacho distance with acceleration ramps.
// Inputs: port_ids - one or more output port bits (MOTOR_A through MOTOR_D)
//         speed - speed percentage in [-100, 100]
//         ramp_up_degrees/run_degrees/ramp_down_degrees - tacho degrees
//         brake - 1 to brake at the end, 0 to coast
// Returns: 0 on command success; -1 for invalid input or a communication error
////////////////////////////////////////////////////////////////////////////////
int BT_motor_step_speed(char port_ids, int speed, int ramp_up_degrees,
                        int run_degrees, int ramp_down_degrees, int brake)
{
 return BT_motor_step_or_time(opOUTPUT_STEP_SPEED,port_ids,speed,
                              ramp_up_degrees,run_degrees,ramp_down_degrees,brake);
}

////////////////////////////////////////////////////////////////////////////////
// Runs a regulated-speed move for a duration with acceleration ramps.
// Inputs: port_ids - one or more output port bits (MOTOR_A through MOTOR_D)
//         speed - speed percentage in [-100, 100]
//         ramp_up_ms/run_ms/ramp_down_ms - durations in milliseconds
//         brake - 1 to brake at the end, 0 to coast
// Returns: 0 on command success; -1 for invalid input or a communication error
////////////////////////////////////////////////////////////////////////////////
int BT_motor_time_speed(char port_ids, int speed, int ramp_up_ms,
                        int run_ms, int ramp_down_ms, int brake)
{
 return BT_motor_step_or_time(opOUTPUT_TIME_SPEED,port_ids,speed,
                              ramp_up_ms,run_ms,ramp_down_ms,brake);
}

static int BT_motor_sync(unsigned char opcode, char port_ids, int speed_or_power,
                         int turn_ratio, int distance_or_time, int brake)
{
 unsigned char payload[24];
 int length=0;
 if (!BT_motor_valid_ports(port_ids)) return(-1);
 if (BT_motor_port_count(port_ids)!=2)
 {
  // The EV3 motor driver keeps exactly two entries for a synchronized pair
  fprintf(stderr,"Motor sync: exactly two motor ports must be selected\n");
  return(-1);
 }
 if (speed_or_power < -100 || speed_or_power > 100 ||
     turn_ratio < -200 || turn_ratio > 200 || distance_or_time<0 ||
     (brake!=0 && brake!=1))
 {
  fprintf(stderr,"Motor sync: invalid speed, turn, duration, or brake value\n");
  return(-1);
 }
 payload[length++]=opcode;
 BT_motor_append_lc0(payload,&length,0);
 BT_motor_append_lc0(payload,&length,(unsigned char)port_ids);
 BT_motor_append_lc1(payload,&length,speed_or_power);
 BT_motor_append_lc2(payload,&length,turn_ratio);
 BT_motor_append_lc4(payload,&length,distance_or_time);
 BT_motor_append_lc0(payload,&length,brake);
 return BT_motor_send_command(payload,length,0,NULL);
}

////////////////////////////////////////////////////////////////////////////////
// Drives a pair of motors in sync for a tacho distance with a steering ratio.
// Inputs: port_ids - mask selecting exactly two motor outputs (MOTOR_A|MOTOR_D)
//         speed - speed percentage in [-100, 100]
//         turn_ratio - steering ratio in [-200, 200]
//         degrees - tacho degrees to move; 0 runs until stopped
//         brake - 1 to brake at the end, 0 to coast
// Returns: 0 on command success; -1 for invalid input or a communication error
////////////////////////////////////////////////////////////////////////////////
int BT_motor_step_sync(char port_ids, int speed, int turn_ratio, int degrees, int brake)
{
 return BT_motor_sync(opOUTPUT_STEP_SYNC,port_ids,speed,turn_ratio,degrees,brake);
}

////////////////////////////////////////////////////////////////////////////////
// Drives a pair of motors in sync for a duration with a steering ratio.
// Inputs: port_ids - mask selecting exactly two motor outputs (MOTOR_A|MOTOR_D)
//         speed - speed percentage in [-100, 100]
//         turn_ratio - steering ratio in [-200, 200]
//         time_ms - duration in milliseconds; 0 runs until stopped
//         brake - 1 to brake at the end, 0 to coast
// Returns: 0 on command success; -1 for invalid input or a communication error
////////////////////////////////////////////////////////////////////////////////
int BT_motor_time_sync(char port_ids, int speed, int turn_ratio, int time_ms, int brake)
{
 return BT_motor_sync(opOUTPUT_TIME_SYNC,port_ids,speed,turn_ratio,time_ms,brake);
}

////////////////////////////////////////////////////////////////////////////////
// Sets to 0 the tacho count read by BT_motor_get_count / BT_motor_get_position.
// Inputs: port_ids - one or more output port bits (MOTOR_A through MOTOR_D)
// Returns: 0 on success; -1 for invalid input or a communication error
////////////////////////////////////////////////////////////////////////////////
int BT_motor_clear_count(char port_ids)
{
 return BT_motor_send_ports(opOUTPUT_CLR_COUNT,port_ids,NULL);
}

////////////////////////////////////////////////////////////////////////////////
// Reads the tacho sensor count (degrees) of one motor output. This count keeps
// running across moves and stops; only BT_motor_clear_count sets it to 0.
// Inputs: port_no - port NUMBER, not a mask (MOTOR_NO_A=0 through MOTOR_NO_D=3)
//         tacho_count - non-NULL output pointer for the signed tacho count
// Returns: 0 on success; -1 for invalid input or a communication error
////////////////////////////////////////////////////////////////////////////////
int BT_motor_get_count(char port_no, int *tacho_count)
{
 unsigned char payload[16];
 unsigned char reply[1024];
 int length=0;
 if (!BT_motor_valid_port_no(port_no)) return(-1);
 if (tacho_count==NULL)
 {
  fprintf(stderr,"BT_motor_get_count: output pointer must not be NULL\n");
  return(-1);
 }
 payload[length++]=opOUTPUT_GET_COUNT;
 BT_motor_append_lc0(payload,&length,0);
 BT_motor_append_lc0(payload,&length,port_no);
 BT_motor_append_gv4(payload,&length,0);
 if (BT_motor_send_command(payload,length,4,reply)<0) return(-1);
 *tacho_count=(int)((unsigned int)reply[5] |
                    ((unsigned int)reply[6]<<8) |
                    ((unsigned int)reply[7]<<16) |
                    ((unsigned int)reply[8]<<24));
 return(0);
}

////////////////////////////////////////////////////////////////////////////////
// Reads the tacho sensor counts of two motors in a single Bluetooth round trip
// (half the time of two BT_motor_get_count calls - useful inside a control loop).
// Inputs: port_no_a, port_no_b - port NUMBERS, not masks (MOTOR_NO_A=0 through MOTOR_NO_D=3)
//         count_a, count_b - non-NULL output pointers for the signed tacho counts
// Returns: 0 on success; -1 for invalid input or a communication error
////////////////////////////////////////////////////////////////////////////////
int BT_motor_get_count_pair(char port_no_a, char port_no_b, int *count_a, int *count_b)
{
 unsigned char payload[24];
 unsigned char reply[1024];
 int length=0;
 if (!BT_motor_valid_port_no(port_no_a) || !BT_motor_valid_port_no(port_no_b)) return(-1);
 if (count_a==NULL || count_b==NULL)
 {
  fprintf(stderr,"BT_motor_get_count_pair: output pointers must not be NULL\n");
  return(-1);
 }
 // Two opOUTPUT_GET_COUNT opcodes in one command; counts land at reply offsets 0 and 4
 payload[length++]=opOUTPUT_GET_COUNT;
 BT_motor_append_lc0(payload,&length,0);
 BT_motor_append_lc0(payload,&length,port_no_a);
 BT_motor_append_gv4(payload,&length,0);
 payload[length++]=opOUTPUT_GET_COUNT;
 BT_motor_append_lc0(payload,&length,0);
 BT_motor_append_lc0(payload,&length,port_no_b);
 BT_motor_append_gv4(payload,&length,4);
 if (BT_motor_send_command(payload,length,8,reply)<0) return(-1);
 *count_a=(int)((unsigned int)reply[5] |
                ((unsigned int)reply[6]<<8) |
                ((unsigned int)reply[7]<<16) |
                ((unsigned int)reply[8]<<24));
 *count_b=(int)((unsigned int)reply[9] |
                ((unsigned int)reply[10]<<8) |
                ((unsigned int)reply[11]<<16) |
                ((unsigned int)reply[12]<<24));
 return(0);
}


////////////////////////////////////////////////////////////////////////////////
// ONE Bluetooth round trip that (1) sets the two drive powers and starts both motors (same opcodes as BT_turn), (2) reads both wheel tacho counts and
// (3) optionally reads the EV3 gyro (same READY_RAW sequence as BT_read_gyro: angle, rate). Added 2026-12-04: reading sensors in the SAME telegram as the
// drive command costs no extra blocking round trip (a separate read was ~44 ms each, the same as a drive command).
// Inputs: lport/rport - motor port MASKS (MOTOR_A.. as for BT_turn); lpower/rpower in [-100,100]
//         count_port_l/count_port_r - port NUMBERS (MOTOR_NO_A..) whose counts to read
//         gyro_port - sensor port index as passed to BT_read_gyro, or -1 to skip the gyro read (never read a gyro that is not plugged in: the brick may not answer)
//         out: counts (signed), gyro raw angle (deg, NOT referenced) and rate (deg/s); gyro outputs may be NULL when gyro_port<0
// Returns: 0 on success; -1 on invalid input or a communication error (the motors may or may not have been commanded)
////////////////////////////////////////////////////////////////////////////////
int BT_turn_read(char lport, int lpower, char rport, int rpower, int count_port_l, int count_port_r, int gyro_port,
                 int *count_l, int *count_r, int *gyro_angle, int *gyro_rate)
{
 unsigned char payload[48];
 unsigned char reply[1024];
 int length=0;
 if (lpower<-100 || lpower>100 || rpower<-100 || rpower>100)
 {
  fprintf(stderr,"BT_turn_read: power must be in [-100, 100]\n");
  return(-1);
 }
 if (!BT_motor_valid_ports(lport) || !BT_motor_valid_ports(rport) ||
     !BT_motor_valid_port_no(count_port_l) || !BT_motor_valid_port_no(count_port_r) || count_l==NULL || count_r==NULL ||
     (gyro_port>=0 && (gyro_port>4 || gyro_angle==NULL || gyro_rate==NULL)))
 {
  fprintf(stderr,"BT_turn_read: invalid argument\n");
  return(-1);
 }
 payload[length++]=opOUTPUT_POWER; BT_motor_append_lc0(payload,&length,0); BT_motor_append_lc0(payload,&length,(unsigned char)lport); BT_motor_append_lc1(payload,&length,lpower);
 payload[length++]=opOUTPUT_POWER; BT_motor_append_lc0(payload,&length,0); BT_motor_append_lc0(payload,&length,(unsigned char)rport); BT_motor_append_lc1(payload,&length,rpower);
 payload[length++]=opOUTPUT_START; BT_motor_append_lc0(payload,&length,0); BT_motor_append_lc0(payload,&length,(unsigned char)(lport|rport));
 payload[length++]=opOUTPUT_GET_COUNT; BT_motor_append_lc0(payload,&length,0); BT_motor_append_lc0(payload,&length,count_port_l); BT_motor_append_gv4(payload,&length,0);
 payload[length++]=opOUTPUT_GET_COUNT; BT_motor_append_lc0(payload,&length,0); BT_motor_append_lc0(payload,&length,count_port_r); BT_motor_append_gv4(payload,&length,4);
 int gsize=8;
 if (gyro_port>=0)
 {
  // opINPUT_DEVICE READY_RAW(0x1C) layer 0, port, type 0x20 (EV3 gyro), mode 3 (angle+rate), 2 values -> global offsets 8 and 12 (compact global-variable encoding 0x60|offset)
  payload[length++]=opINPUT_DEVICE; payload[length++]=0x1C; BT_motor_append_lc0(payload,&length,0); BT_motor_append_lc0(payload,&length,gyro_port);
  BT_motor_append_lc1(payload,&length,0x20); BT_motor_append_lc0(payload,&length,3); BT_motor_append_lc0(payload,&length,2);
  payload[length++]=(unsigned char)(0x60|8); payload[length++]=(unsigned char)(0x60|12);
  gsize=16;
 }
 if (BT_motor_send_command(payload,length,gsize,reply)<0) return(-1);
 #define RD32(o) ((int)((unsigned int)reply[o]|((unsigned int)reply[(o)+1]<<8)|((unsigned int)reply[(o)+2]<<16)|((unsigned int)reply[(o)+3]<<24)))
 *count_l=RD32(5); *count_r=RD32(9);
 if (gyro_port>=0) { *gyro_angle=RD32(13); *gyro_rate=RD32(17); }
 #undef RD32
 return(0);
}

////////////////////////////////////////////////////////////////////////////////
// Reads the current position of one motor in tacho degrees.
// Inputs: port_id - exactly one output port bit (MOTOR_A, MOTOR_B, MOTOR_C or MOTOR_D)
//         position - non-NULL output pointer for the signed position
// Returns: 0 on success; -1 for invalid input or a communication error
// Note: same value as BT_motor_get_count, selected by port bit instead of port
//       number. opOUTPUT_POSITION cannot be used for this: it is a "set
//       position" opcode that the EV3 firmware never implemented, and the
//       brick answers it with an error reply.
////////////////////////////////////////////////////////////////////////////////
int BT_motor_get_position(char port_id, int *position)
{
 int port_no=0;
 if (!BT_motor_valid_ports(port_id)) return(-1);
 if (BT_motor_port_count(port_id)!=1)
 {
  fprintf(stderr,"BT_motor_get_position: exactly one motor port must be selected\n");
  return(-1);
 }
 if (position==NULL)
 {
  fprintf(stderr,"BT_motor_get_position: output pointer must not be NULL\n");
  return(-1);
 }
 while (!(port_id&(1<<port_no))) port_no++;
 return BT_motor_get_count((char)port_no,position);
}

////////////////////////////////////////////////////////////////////////////////
// Sends the EV3 program-stop motor opcode to stop program output activity.
// Inputs: none
// Returns: 0 on command success; -1 on a communication error
////////////////////////////////////////////////////////////////////////////////
int BT_motor_program_stop(void)
{
 unsigned char payload[1]={opOUTPUT_PRG_STOP};
 return BT_motor_send_command(payload,1,0,NULL);
}
