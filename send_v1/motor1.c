#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <signal.h>
#include <ctype.h>
#include <libgen.h>
#include <time.h>
#include <math.h>
#include <stdbool.h>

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
#include "libs/lut_5ch.h"

bool printDebug = false;

static volatile int running = 	1;

long long int stepPeriod = 550000;

unsigned long long microSec1(){
	struct timeval timer_usec;
	unsigned long long timestamp_usec; /* timestamp in microsecond */
	if (!gettimeofday(&timer_usec, NULL)) {
		timestamp_usec = ((unsigned long long) timer_usec.tv_sec) * 1000000ll + (unsigned long long) timer_usec.tv_usec;
	}
	else {
		timestamp_usec = -1;
	}

	return(timestamp_usec);
}

int main(int argc, char **argv){
	double zeroVec[2] = {0, 0};
	double refVec[2]  = {0, 0};
	int count = 0;
	int angleToSend;
	int angleToAdapt;
	double auxiliar;
	long long int init_time = 0;
	long int Time = 0;
	long int myTime = 0;

	int motorIndex = 2;

	long double init_elapsed;
	init_elapsed=((double)(clock())/CLOCKS_PER_SEC)*1000000;

	bool rightSupport = true;

	int curStepTaken = 0;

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

for(motorIndex = 2; motorIndex<=5; motorIndex++){
		doStart(motorIndex);
		PDOconfig(motorIndex);

		usleep(50);
	}

	printf("Waiting for user input.\n");
	printf("Which State do you want to go?\n");
	printf("4 = Follow up control.\n");
	printf("5 = Admittance.\n");
	printf("6 = Pure CPG.\n");
	printf("7 = Hybrid CPG.\n");

	while(!OK){
		scanf("%d", &State);

		if((State > 3) && (State < 18)){
			OK = 1;
		}
	}

	//Motor 2
	setMotor(2);
	unsigned char *getPos2;
	buildMsg(&get_actual_position, &getPos2);

	unsigned char *getVel2;
	buildMsg(&get_actual_velocity, &getVel2);

	unsigned char *getCur2;
	buildMsg(&get_actual_current, &getCur2);

	unsigned char *getDemandCur2;
	buildMsg(&get_demand_current, &getDemandCur2);

	//unsigned char *getForceReading2;
	//buildMsgPeriferals(&get_load_cell_reading, &getForceReading2, "752#");

	//Motor 3
	setMotor(3);
	unsigned char *getPos3;
	buildMsg(&get_actual_position, &getPos3);

	unsigned char *getVel3;
	buildMsg(&get_actual_velocity, &getVel3);

	unsigned char *getCur3;
	buildMsg(&get_actual_current, &getCur3);

	unsigned char *getDemandCur3;
	buildMsg(&get_demand_current, &getDemandCur3);

	//unsigned char *getForceReading3;
	//buildMsgPeriferals(&get_load_cell_reading, &getForceReading3, "753#");

	//Motor 4
        setMotor(4);
        unsigned char *getPos4;
        buildMsg(&get_actual_position, &getPos4);

        unsigned char *getVel4;
        buildMsg(&get_actual_velocity, &getVel4);

        unsigned char *getCur4;
        buildMsg(&get_actual_current, &getCur4);

        unsigned char *getDemandCur4;
        buildMsg(&get_demand_current, &getDemandCur4);

        //unsigned char *getForceReading4;
        //buildMsgPeriferals(&get_load_cell_reading, &getForceReading4, "754#");

	//Motor 5
        setMotor(5);
        unsigned char *getPos5;
        buildMsg(&get_actual_position, &getPos5);

        unsigned char *getVel5;
        buildMsg(&get_actual_velocity, &getVel5);

        unsigned char *getCur5;
        buildMsg(&get_actual_current, &getCur5);

        unsigned char *getDemandCur5;
        buildMsg(&get_demand_current, &getDemandCur5);

        //unsigned char *getForceReading5;
        //buildMsgPeriferals(&get_load_cell_reading, &getForceReading5, "755#");

	unsigned int moveTo;   //Position
	unsigned int moveAt;   //velocity
	unsigned int moveWith; //current

	struct timeval tv;
	int rc;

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

	time_t start_time;

	//creation of output file => [position, velocity, current, strain, elapsed time]
	//printf("there\n");
	FILE *fp=fopen("output.txt", "w");
	//printf("here\n");

	init_time = microSec1();
	long long int current_time_CPG;
	long long int elapsed_CPG;
	long long int diff;
	//test_start_time = microSec()


	while (running) {
		FD_ZERO(&rdfs);
		FD_SET(s, &rdfs);

		tv.tv_sec = 0;
		tv.tv_usec = 1000; // 1000 microseconds -> 1kHz; 10000 -> 100Hz

		rc = select(s+1, &rdfs, NULL, NULL, &tv); //rc == 0 - timeout


		//printf("Current rc is %d\n", rc);

		long long int current_time=microSec1();
		long long int elapsed= current_time-init_time;

		if (!rc) {
			// write your CAN frame

			// Motor 2
			canSend(getPos2);
			canSend(getVel2);
			canSend(getCur2);
			//canSend(getForceReading2);

			// Motor 3
                        canSend(getPos3);
                        canSend(getVel3);
                        canSend(getCur3);
                        //canSend(getForceReadin3);

			// Motor 4
                        canSend(getPos4);
                        canSend(getVel4);
                        canSend(getCur4);
                        //canSend(getForceReading4);

			// Motor 5
                        canSend(getPos5);
                        canSend(getVel5);
                        canSend(getCur5);
                        //canSend(getForceReading5);

			//printf("Checking state.\n");

			switch(State){
				case Testing:
					printf("| position: %06d qc |", position[1]);
					printf(" velocity: %06d rpm |", velocity[1]);
					printf(" current: %06d mA | ", current[1]);

					printf(" strain %06d|", strain[1]);
					printf(" strain %06d|", strain[2]);
					printf(" Current state: %d", State);
					printf("\n");
					break;
				case 14:
					printf("Movement testing\n");
					int quadratureToMove = (int)(encoder_resolution*reduction*90*4/360);
					for (motorIndex = 2; motorIndex <=5; motorIndex++){
						setMotor(motorIndex);
						printf("Starting motor %d\n", motorIndex);
						printf("Will move 15 degrees positive\n");
						printf("In quadratures it is %d\n", quadratureToMove);
						setPosition(quadratureToMove);
						printf("Sleeping\n");
						usleep(300000);
						printf("Will go back to home\n");
						setPosition(0);
						printf("Sleeping\n");
						usleep(300000);
						printf("Will move 15 degrees negative\n");
						setPosition(-quadratureToMove);
						printf("Sleeping\n");
						usleep(300000);
						printf("Will go back to home\n");
						setPosition(0);
						printf("Sleeping\n");
						usleep(300000);
					}
					break;

				case 15:
					if(printDebug){
						printf("Will perform a step\n"); fflush(stdout);
						printf("I am now checking the first if\n"); fflush(stdout);

						printf("I am entering here - stepPeriod=%lld\n", stepPeriod);
					}

					fflush(stdout);

					if(stepPeriod == 0) {
						printf("ERROR: stepPeriod is ZERO!\n");
						break;
					}

					long long int curStepT = elapsed % stepPeriod;

					if(printDebug){printf("Calculated curStepT=%lld\n", curStepT);}
					fflush(stdout);

					if(true){

						float progress = (float)curStepT / (float)stepPeriod;

						float curAngles[LUT_CH];
						float correction[LUT_CH] = {0.0, 0.0, 0.0, 3.14, 0.0};
						int directionCorrection[LUT_CH] = {1, 1, 1, 1, 1};
						LUT_Get5(progress, curAngles);

						float safetyMult = 1;
						if(printDebug){printf("Checking this here");}
						if(curStepTaken < elapsed/stepPeriod){
                        	                        rightSupport = !rightSupport;
                	                                curStepTaken  =  curStepTaken + 1;
        	                                        if(printDebug){printf("Flipping leg\n");}
	                                        }

						if(printDebug){printf("Will start motor loop - \n");}

						for (motorIndex = 2; motorIndex <=5; motorIndex++){

							if(printDebug){printf("Will compute the quadrature\n");}
							int quadratureToMove = (int)(encoder_resolution*reduction*4*safetyMult*directionCorrection[motorIndex-1]*(curAngles[motorIndex-1]+correction[motorIndex-1])/6.28);
							if(printDebug){
								printf("I have completed the quadrature\n");

								printf("q = %d\n", quadratureToMove);
								printf("i = %d\n", motorIndex);

								printf("I will now check the support side\n");
							}
							if(rightSupport){
								setMotor(motorIndex);
								setPosition(quadratureToMove);
							}
							else{
								setMotor(7-motorIndex);
								setPosition(-quadratureToMove);

							}
							usleep(200);
						}

						if(printDebug){printf("Progress is %f\n", progress);}
					}

					if(printDebug){printf("I have now finished this loop\n");}

					break;

				default:
					printf("Undefined case, will do nothing\n");
					break;
			}
		}

		//static double init_elapsed;
		//init_elapsed = ((double)(clock())/CLOCKS_PER_SEC)*1000000;
		//long double elapsed;
		//elapsed=((double)(clock())/CLOCKS_PER_SEC)*1000000;

		if(elapsed>0 && elapsed<660000000){
			//printf("difference is = %d\n", elapsed-init_elapsed);
			//print results in a text file
			fprintf(fp, "| Pos2: %06d qc | Pos3: %06d qc | Pos4: %06d qc | Pos5: %06d qc |",position[2], position[3], position[4], position[5]);
			fprintf(fp, " Vel2: %06d rpm | Vel3: %06d rpm | Vel4: %06d rpm | Vel5: %06d rpm |",velocity[2], velocity[3], velocity[4], velocity[5]);
			fprintf(fp, " Cur2: %06d mA | Cur3: %06d mA | Cur4: %06d mA | Cur5: %06d mA |\n",current[2], current[3], current[4], current[5]);
			//fprintf(fp,"| Position: %06d qc |", position[2]);
			//fprintf(fp," Velocity: %06d rpm |", velocity[2]);
			//fprintf(fp," Current: %06d mA | ", current[2]);
			//fprintf(fp," Strain %06d|", strain[1]);
			//fprintf(fp, " ------ ");
			//fprintf(fp,"| Position: %06d qc |", position[2]);
			//fprintf(fp," Velocity: %06d rpm |", velocity[2]);
			//fprintf(fp," Current: %06d mA | ", current[2]);
			//fprintf(fp," Strain %06d|", strain[2]);
			//printf("elapsed is = %.lld\n",current_time-init_time);
			fprintf(fp," Elapsed time: %.lld microseconds\n", elapsed);
		}

		deCode(frame, 0);
		if (FD_ISSET(s, &rdfs)) {
			//printf("ola");
			read(s, &frame, sizeof(frame));

			//if(frame.can_id == 0x702) deCode(frame, 0);
			if(frame.can_id == 0x582) deCode(frame, 2);

			//if(frame.can_id == 0x703) deCode(frame, 0);
                        if(frame.can_id == 0x583) deCode(frame, 3);

			//if(frame.can_id == 0x704) deCode(frame, 0);
                        if(frame.can_id == 0x584) deCode(frame, 4);

			//if(frame.can_id == 0x705) deCode(frame, 0);
                        if(frame.can_id == 0x585) deCode(frame, 5);

		}
		out_fflush:
		fflush(stdout);
	}

	close(s);
	return 0;
}
