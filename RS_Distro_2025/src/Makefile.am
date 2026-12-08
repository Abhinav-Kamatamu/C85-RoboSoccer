bin_PROGRAMS = roboSoccer
roboSoccer_SOURCES = roboSoccer.c imagecapture/imageCapture.c imagecapture/avilib.c imagecapture/color.c imagecapture/gui.c imagecapture/imageProc.c imagecapture/svdDynamic.c imagecapture/utils.c imagecapture/v4l2uvc.c \
			API/btcomm.c roboAI.c \
			logic/geometry.c logic/drive.c logic/fsm.c logic/perception.c logic/pose.c logic/plan.c logic/tpath.c logic/ballmem.c logic/role.c \
			logic/skills.c logic/skill_shot.c logic/skill_wall.c logic/skill_attack.c logic/skill_defend.c logic/skill_recover.c logic/skill_safety.c logic/skill_swinger.c logic/skill_kick.c logic/soccer_sense.c \
			logic/mode_soccer.c logic/mode_soccer_adapter.c logic/mode_penalty.c logic/mode_penalty_adapter.c logic/mode_chase.c logic/mode_chase_adapter.c
CC=g++
AM_CPPFLAGS=-fpermissive
# without this the vision loops run on one thread
AM_CFLAGS=-fopenmp
