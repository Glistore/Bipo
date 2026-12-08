#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>

/** CAN libs **/
#include <sys/ioctl.h>
#include <net/if.h>
#include <linux/can/raw.h>
#include <wiringPi.h>

// New libs
#include "libs/terminal.h"    
#include "libs/lib.h"
#include "libs/EPOS_CAN1_0.h"
#include "libs/utils1_0.h"
#include "libs/track_v1.h"

#define HOME 0
#define SEND 1
#define FORCE 2
#define ENC 3
#define SIN 4

static int data;


static volatile int running = 1;
static unsigned char *getPos[3];
static unsigned char *getVel[3];
static unsigned char *getCur[3];

void motorInit(int motor){
	setMotor(motor);
	doStart(motor);
	PDOconfig(motor);
	buildMsg(&get_actual_position, &getPos[motor]);
	buildMsg(&get_actual_velocity, &getVel[motor]);
	buildMsg(&get_actual_current,  &getCur[motor]);
}

int main(int argc, char **argv){	
	fd_set rdfs;
	int s;
	FILE * f;
	struct ifreq ifr;
	struct sockaddr_can addr;
	struct can_frame frame;
	int mode =0; 

	unsigned int act_pos[3];
		
	memset(&ifr, 0x0, sizeof(ifr));
	memset(&addr, 0x0, sizeof(addr));
	memset(&frame, 0x0, sizeof(frame));
	
	f = fopen("/home/raspex/Poliana2/graphs/teste.dat", "w");
	
	// CAN init
	s = socket(PF_CAN, SOCK_RAW, CAN_RAW);	      // open CAN_RAW socket 
	strcpy(ifr.ifr_name, "can0");	              // convert interface sting "can0" into interface index 
	ioctl(s, SIOCGIFINDEX, &ifr);
	addr.can_ifindex = ifr.ifr_ifindex;	          // setup address for bind 
	addr.can_family = AF_CAN;	                  // bind socket to the can0 interface 
	bind(s, (struct sockaddr *)&addr, sizeof(addr));	

	//initialize motors and EPOS
	motorInit(1);
	motorInit(2);

	struct timeval tv;
    int rc;
    
    //Set all microSwitchs as input
    if (wiringPiSetup() < 0)return 1 ;              // Sets the pin as input redundance.
    pinMode(MS[1],INPUT);                             // Sets the Pull-up mode for the pin.
    pinMode(MS[2],INPUT);                             // Sets the Pull-up mode for the pin.
    pinMode(MS[3],INPUT);                             // Sets the Pull-up mode for the pin.
    pinMode(MS[4],INPUT);                             // Sets the Pull-up mode for the pin.
    
    pullUpDnControl(MS[1], PUD_UP); //utiliza um resistor de pullup no rasp
    pullUpDnControl(MS[2], PUD_UP);
    pullUpDnControl(MS[3], PUD_UP);
    pullUpDnControl(MS[4], PUD_UP);
  
	while (running) {
		FD_ZERO(&rdfs);		
		FD_SET(s, &rdfs);

		tv.tv_sec = 0;
	    tv.tv_usec = 1000;                          // 1000 microseconds -> 1kHz 

	    rc = select(s+1, &rdfs, NULL, NULL, &tv);   // rc == 0 - timeout
	    
	    if (!rc) {
            // write your CAN frame
	        canSend(getPos[1]);
	        canSend(getVel[1]);
	        canSend(getCur[1]);	
	        canSend(getPos[2]);
	        canSend(getVel[2]);
	        canSend(getCur[2]);	
	        moveTo[1] = position[1];
	        
	        
	        //mode = 1;
	        switch(mode){
				case HOME:
					if (homingFlag[1] == 0)	homingPosition2(1, -80000); // nao bate entre -10000 e -20000
					if (homingFlag[2] == 0)	homingPosition2(2, 70000); // nao bate entre -20000 e -30000
					if (homingFlag[1] == 1 && homingFlag[2] == 1){ 
							moveTo[1] = position[1];
							moveTo[2] = position[2];
							printf("Escolha o modo de operacao:\n");
							printf("1: send; 2: Force; 3: Encoder; 4: Sin\n");
							scanf("%d", &mode);
					}//endif both flags
					break; //end HOME
					
				// run the chosen track
				case SEND:
				goTo();
				/*
					setVelocity(2); // 4000 rpm
					//printf("\nmove %d pos %d\n", moveTo[1], position[1]);
					//printf("move %d pos %d\n", moveTo[2], position[2]);
					if(position[1] == moveTo[1] && position[2] == moveTo[2]){
						printf("\n Escolha a posição do motor 1:\n");
						scanf("%d", &moveTo[1]);
						printf("\n Escolha a posição do motor 2:\n");
						scanf("%d", &moveTo[2]);
					}*/
					break; //end SEND	
				
				case FORCE:
					//setVelocity(0);
					moveTo[1] = 100*strain-10000;
					moveTo[2] = 100*strain-120000;
					break; //end FORCE
			
				case ENC:
					setVelocity(0);
					moveTo[1] = 100*encoder - 10000;
					break; //end ENC
				
				case SIN:
					setMotor(1); setVelocity(0);
					setMotor(2); setVelocity(0);
					moveTo[1] = sinTable(1, -80000);
					moveTo[2] = sinTable(1, 70000);
					break;
			}//end Switch case
			
			if(mode !=0){	
				setMotor(1);
				goToPosition(moveTo[1]);		
				
				setMotor(2);
				goToPosition(moveTo[2]);
				
				usleep(100);
			}
			/** Useful Prints **/
			printParams();
			printMS();
			printf(" \n");
			//printInFile(f); 
			plotInFile(f);
			//printTrack(f);
			fprintf(f, " \n");
			
	    }
	    //read parameters from can
		if (FD_ISSET(s, &rdfs)) {
			//Read CAN nodes and frames
			read(s, &frame, sizeof(frame));	
			
			//rx Strain Gauge
			if(frame.can_id == 0x701) deCode(frame, 0);
			
			//rx Encoder
			if(frame.can_id == 0x751) deCode(frame, 0);

			//Leitura do motor 1
			setMotor(1);
			if(frame.can_id == 0x581) deCode(frame, 1);
			
			//Leitura do motor 2		
			setMotor(2);
			if(frame.can_id == 0x582) deCode(frame, 2);
			
		}//end if
		out_fflush:
			fflush(stdout);
	} //end running
	fclose(f);
	close(s);
	return 0;
}
