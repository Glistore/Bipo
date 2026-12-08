###################### Compile
echo -e "motor1 -  Testing libs"
echo -e "Compiling motor1"
gcc  -c motor1.c
echo -e "Compiling utils"
gcc -c libs/utils1_0.c -o libs/utils1_0.o
echo -e "Compilig EPOS_CAN1_0"
gcc -c libs/EPOS_CAN1_0.c -o libs/EPOS_CAN1_0.o
echo -e "Compiling libs/lib"
gcc -c libs/lib.c -o libs/lib.o
echo -e "Compiling track"
gcc -c libs/track_v1.c -o libs/track_v1.o
echo -e "Compiling lookup table"
gcc -c libs/lut_5ch.c -o libs/lut_5ch.o
echo -e "Linking executable"
gcc -pthread motor1.o \
    libs/utils1_0.o libs/EPOS_CAN1_0.o libs/lib.o \
    libs/track_v1.o libs/lut_5ch.o \
    -o motor1 -lwiringPi -lm -lrt -lcrypt
#gcc -fcommon -pthread motor1.o libs/utils1_0.o libs/EPOS_CAN1_0.o libs/lib.o libs/track_v1.o -o motor1 -lwiringPi -lm -lrt -lcrypt
echo -e "motor1 - compile complete"
