###################### Compile

echo -e "\e[33marduino read\e[39m -  Testing libs"
gcc -c arduinoRead.c
gcc -c libs/utils1_0.c -o libs/utils1_0.o
gcc -c libs/EPOS_CAN1_0.c -o libs/EPOS_CAN1_0.o
#gcc -c libs/lib.c -o libs/lib.o
gcc -c libs/track_v1.c -o libs/track_v1.o
gcc -o -pthread  arduinoRead.c -o arduinoRead libs/lib.o libs/utils1_0.c libs/EPOS_CAN1_0.c libs/track_v1.c -lwiringPi -lm -lrt -lcrypt 
echo -e "\e[33marduinoRead\e[39m - compile complete"

###################### Run

echo -e "press \e[32m[enter]\e[39m to run \e[33marduinoRead\e[39m or \e[32m[esc]\e[39m to quit"

read  -N 1 key

if [ "$key" = $'\e' ]; then
        echo -e " \e[32m[ESC]\e[39m Pressed \n"
elif [ "$key" == $'\x0a' ] ;then
        echo -e " \e[32mrunning\e[39m arduinoRead\n"
        sudo ./arduinoRead
fi

###################### Notes

echo -e "\e[31mNote:\e[39m The slave code is an arduino code named CANSlave.ino"
echo -e "Node 701 = Strain Gauge"

