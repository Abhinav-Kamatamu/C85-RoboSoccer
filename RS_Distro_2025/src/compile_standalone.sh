#gcc -O3 -g ./roboSoccer.c ./roboAI.c ./logic/*.c ./API/btcomm.c ./imagecapture/*.c -lpthread -lm -lbluetooth -lglut -lSDL -lGLU -lGL -o roboSoccer
gcc -O3 -fopenmp -g ./roboSoccer.c ./roboAI.c ./logic/*.c ./API/btcomm.c ./imagecapture/*.c -lpthread -lm -lbluetooth -ljpeg -lglut -lSDL -lGLU -lGL -o roboSoccer
