###################### Compile

echo -e "motor1 -  Testing libs"
echo -e "Compiling motor1"
gcc -c motor1.c
echo -e "Compiling utils"
gcc -c libs/utils1_0.c -o libs/utils1_0.o
echo -e "Compilig EPOS_CAN1_0"
gcc -c libs/EPOS_CAN1_0.c -o libs/EPOS_CAN1_0.o
echo -e "Compiling libs/lib"
gcc -c libs/lib.c -o libs/lib.o
echo -e "Compiling track"
gcc -c libs/track_v1.c -o libs/track_v1.o
echo -e "Compiling executable"
gcc -o -pthread  motor1.c -o motor1 libs/lib.o libs/utils1_0.c libs/EPOS_CAN1_0.c libs/track_v1.c -lwiringPi -lm -lrt -lcrypt 
echo -e "motor1 - compile complete"

