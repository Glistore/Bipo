#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <signal.h>
#include <ctype.h>
#include <libgen.h>
#include <time.h>
#include <math.h>

#include <sys/time.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <sys/uio.h>
#include <net/if.h>
#include <wiringPi.h>

#include <linux/can.h>
#include <linux/can/raw.h>

#include "libs/terminal.h"    
#include "libs/lib.h"
#include "libs/EPOS_CAN1_0.h"


static volatile int running = 1;

int main(int argc, char **argv){
	double zeroVec[2] = {0, 0};
	double refVec[2]  = {0, 0};
	int count = 0;
	int angleToSend;
	int angleToAdapt;
	double auxiliar;
	long int init_time = 0;
	long int Time = 0;

	FILE *fp;
	fp = fopen("output.txt","w");

	fd_set rdfs;
	int s;
	struct ifreq ifr;
	struct sockaddr_can addr;
	struct can_frame frame;
		
	memset(&ifr, 0x0, sizeof(ifr));
	memset(&addr, 0x0, sizeof(addr));
	memset(&frame, 0x0, sizeof(frame));
	
	//CAN init
	s = socket(PF_CAN, SOCK_RAW, CAN_RAW);// open CAN_RAW socket 
	strcpy(ifr.ifr_name, "can0");// convert interface sting "can0" into interface index 
	ioctl(s, SIOCGIFINDEX, &ifr);
	addr.can_ifindex = ifr.ifr_ifindex;	// setup address for bind 
	addr.can_family = AF_CAN;
	bind(s, (struct sockaddr *)&addr, sizeof(addr));	// bind socket to the can0 interface 

	printf("Preparing EPOS\n");
	doStart(1);
	PDOconfig(1);	
	
	unsigned char *getPos;
	buildMsg(&get_actual_position, &getPos);

	unsigned char *getVel;
	buildMsg(&get_actual_velocity, &getVel);

	unsigned char *getCur;
	buildMsg(&get_actual_current, &getCur);

	unsigned int moveTo; //Position
	unsigned int moveAt; //velocity
	unsigned int moveWith; //current

	/*if(argc == 2){
		char *p = argv[1];
		moveTo = atoi(p);
	}else{
		printf("I will move to 115000\n");
		moveTo = 115000;
	}*/
	 
	struct timeval tv;
	int rc;
    
	//int flag = 0;

	printf("Entering Loop\n");
	State = 11;

	//#define Startup               1
	//#define PDOConfiguration      2
	//#define Operational           3
	//#define followUpControl       4
	//#define AdmittanceControl      5
	//#define pureCPGControl        6
	//#define hybridCPGControl      7
	//#define GoHome                8
	//#define SetPreOperational     9
	//#define SetOperational        10
	//#define Testing               11

	init_time = microSec();
	while (running) {	
		FD_ZERO(&rdfs);		
		FD_SET(s, &rdfs);

		tv.tv_sec = 0;	
		tv.tv_usec = 1000; // 1000 microseconds -> 1kHz 

		rc = select(s+1, &rdfs, NULL, NULL, &tv); //rc == 0 - timeout


		if (!rc) {
			// write your CAN frame	    	
			canSend(getPos);
			canSend(getVel);
			canSend(getCur);
			//setPosition(moveTo);
			//Selects the current control
			//printf("Current state is: %d", State);
			switch(State){
				case followUpControl:
					torqueControl();
					break;
				case AdmittanceControl:
					admittanceControl(zeroVec);
					break;
				case pureCPGControl:
					cpgControl();
					setMotor(1);
					if(count%1 == 0){
						auxiliar = kneeOut*encoder_resolution_1*reduction_1/360;
						angleToSend = (int)auxiliar;
						auxiliar = curKnee*encoder_resolution_1*reduction_1/360;
						angleToAdapt = (int)auxiliar;
						Time = microSec() - init_time;
						//printf("Sending %lf on motor 1  |  ", kneeOut*encoder_resolution_1*4*reduction_1/360);
						//printf("Sending %lf on motor 1  |  \n", kneeOut);
						//printf("%ld; %d; %d; %d\n",Time, angleToAdapt, angleToSend, position[1]);
						if(Time < 150*1000000){
							fprintf(fp, "%ld; %d; %d; %d\n",Time, angleToAdapt, angleToSend, position[1]);
						}
						else{
							fclose(fp);
							return 0;
						}
						setPosition(angleToSend);
					}
					//setMotor(2);
					//printf("Sending %lf on motor 2\n", ankleOut);
					//setPosition(ankleOut*encoder_resolution_2*4*reduction_2/360);
					count++;
					break;
				case hybridCPGControl:		
					cpgControl();
					refVec[0] = kneeOut*encoder_resolution_1*4*reduction_1/360;
					refVec[1] = ankleOut*encoder_resolution_1*4*reduction_1/360;
					admittanceControl(refVec);
					break;
				case Testing:
					printf("| position: %06d qc |", position[1]);	  
					printf(" velocity: %06d rpm |", velocity[1]);
					printf(" current: %06d mA | ", current[1]);

					printf(" strain %06d|", strain[1]);
					printf(" Current state: %d", State);
					printf("\n");
					break;
				case 12:
					if ( count <= 100000){ 
						setPosition(1000 + count);
						count = count + 10;
					}/*
					else
						setPosition(1000 - count);
						count = count - 1000;*/
					printf("Count %d   |  ", count);
					printf("Receiving %d on motor 1  |  \n", position[1]);
					printf("Sending %d on motor 1  |  \n", 1000 + count);
					
			}					

		}
//	    	frame.can_id = 0x701; 
		deCode(frame, 0);	
		if (FD_ISSET(s, &rdfs)) {			
			//printf("ola");			
			read(s, &frame, sizeof(frame));

			if(frame.can_id == 0x701) deCode(frame, 0);
			if(frame.can_id == 0x581) deCode(frame, 1);
			
		}
		out_fflush:
		fflush(stdout);
	}
	close(s);
	return 0;
}
