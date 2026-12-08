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


static volatile int running = 	1;

int main(int argc, char **argv){
	double zeroVec[2] = {0, 0};
	double refVec[2]  = {0, 0};
	int count = 0;
	int angleToSend;
	int angleToAdapt;
	double auxiliar;
	long int init_time = 0;
	long int Time = 0;
	long int myTime = 0;

	int OK = 0;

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

	usleep(50);

	doStart(2);
	PDOconfig(2);

	usleep(50);

	printf("Waiting for user input.\n");
	printf("Which State do you want to go?\n");
	printf("4 = Follow up control.\n");
	printf("5 = Admittance.\n");
	printf("6 = Pure CPG.\n");
	printf("7 = Hybrid CPG.\n");
	
	
	while(!OK){
		scanf("%d", &State);

		if((State > 3) && (State < 16)){
			OK = 1;
		}
	}

	unsigned char *getPos;
	buildMsg(&get_actual_position, &getPos);

	unsigned char *getVel;
	buildMsg(&get_actual_velocity, &getVel);

	unsigned char *getCur;
	buildMsg(&get_actual_current, &getCur);

	unsigned char *getDemandCur;
	buildMsg(&get_demand_current, &getDemandCur);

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
	//#define Startup               1
	//#define PDOConfiguration      2
	//#define Operational           3
	//#define followUpControl       4
	//#define AdmittanceControl     5
	//#define pureCPGControl        6
	//#define hybridCPGControl      7
	//#define GoHome                8
	//#define SetPreOperational     9
	//#define SetOperational        10
	//#define Testing               11
	
	//for postion matrix
	int sec_time=60;
	int micro_time=500;
	int posMatrix[micro_time][sec_time];
	time_t startTime, endTime;
	double secondsPassed;
	int i=0;

	init_time = microSec();
	while (running) {	
		FD_ZERO(&rdfs);		
		FD_SET(s, &rdfs);

		tv.tv_sec = 0;	
		tv.tv_usec = 1000; // 1000 microseconds -> 1kHz 

		rc = select(s+1, &rdfs, NULL, NULL, &tv); //rc == 0 - timeout


		//printf("Current rc is %d\n", rc);

		if (!rc) {
			// write your CAN frame	    	
			canSend(getPos);
			canSend(getVel);
			canSend(getCur);

			//printf("Checking state.\n");
			switch(State){
				case followUpControl:
					//printf("I entered the Torque control loop\n");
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
						printf("Sending to position %d.\n", angleToSend);
						setPosition(angleToSend);
					}
					setMotor(2);
					if(count%1 == 0){
						auxiliar = ankleOut*encoder_resolution_2*reduction_2/360;
						angleToSend = (int)auxiliar;
						setPosition(angleToSend);
					}
					count++;
					break;
				case hybridCPGControl:		
					cpgControl();
					refVec[0] = kneeOut*(2*M_PI)/360;
					refVec[1] = ankleOut*(2*M_PI)/360;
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
					break;
				case 13:
					printf("I am alive!!\n");
					setCurrentMode();
					setCurrent(-2000);
					usleep(3000000);
					setCurrent(2000);
					usleep(3000000);
					break;
				case 14:
					printf("Will rotate 1 time");
					setPosition(encoder_resolution_1*reduction_1);
					printf("Sleeping");
					usleep(3000000);
					printf("Will go back to home");
					setPosition(0);
					printf("Sleeping");
					usleep(3000000);
					printf("Will rotate -1 time");
					setPosition(-encoder_resolution_1*reduction_1);
					printf("Sleeping");
					usleep(3000000);
					printf("Will go back to home");
					setPosition(0);
					printf("Sleeping");
					usleep(3000000);
					
				case 15:	
					time(&startTime);
					
					while(1){
						time(&endTime);
						secondsPassed=difftime(endTime,startTime);
						printf("Elapsed time: %d", secondsPassed);
							if (secondsPassed>=sec_time){
								break;
							}
							
							for (int j=0; j<micro_time; j++){
								posMatrix[j][i]=position[1];
							}
						i++;
					}
				
					for (int i=0; i < sec_time; i++){
						for (int j=0; j<micro_time; j++){
							printf("|\%d |%d |%d|",posMatrix[j][i],j,i);
						}	
						printf("\n");
					}			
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
