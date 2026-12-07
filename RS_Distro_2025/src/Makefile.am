bin_PROGRAMS = roboSoccer
roboSoccer_SOURCES = roboSoccer.c imagecapture/imageCapture.c imagecapture/avilib.c imagecapture/color.c imagecapture/gui.c imagecapture/imageProc.c imagecapture/svdDynamic.c imagecapture/utils.c imagecapture/v4l2uvc.c \
			API/btcomm.c API/ev3_motor_ext.c roboAI.c \
			logic/vec2.c logic/drive.c logic/fsm.c logic/perception.c logic/gyro.c logic/modes.c logic/ident.c logic/field.c logic/plan.c logic/ballmem.c logic/role.c logic/mpc.c logic/tpath.c logic/defence.c logic/blitz.c logic/guard.c logic/soccer.c
CC=g++
AM_CPPFLAGS=-fpermissive
# OpenMP: the vision code (fieldUnwarp2, bgSubtract3, display copy, imageProc)
# is full of "#pragma omp parallel for". Without -fopenmp those are
# IGNORED!!!!! and the whole pipeline runs on A SINGULAR thread (Insert Barfing
# emoji cuz EWWWWWWWWWW). AM_CFLAGS is used for both
# compiling and linking here, so this also ropes in libgomp. The same flag is
# in compile_standalone.sh.
AM_CFLAGS=-fopenmp
