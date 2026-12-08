#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <signal.h>
#include <ctype.h>
#include <libgen.h>
#include <time.h>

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
	
	setPositionMode();
	//setVelocityMode();
	//setCurrentMode();

	if(argc == 2){
		char *p = argv[1];
		moveTo = atoi(p);
	}else{
		moveTo = 115000;
	}	
	
	/*
	if(argc == 2){
		char *p = argv[1];
		moveAt = atoi(p);
	}else{
		moveAt = 0;
	}	
	*/
	/*
	if(argc == 2){
		char *p = argv[1];
		moveWith = atoi(p);
	}else{
		moveWith = 0;
	}
	*/	
	//usleep(100000); //wait 5 senconds

	struct timeval tv;
    int rc;
    
    //int flag = 0;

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
	        setPosition(moveTo);
	        //setVelocity(moveAt);
	        //setCurrent(moveWith);
	    	printf("| position: %06d qc |", position[1]);	  
	    	printf(" velocity: %06d rpm |", velocity[1]);
	    	printf(" current: %06d mA | ", current[1]);
	    	
	    	printf(" strain %06d|", strain);
	    	printf("\n");
	    	
	    	
	    	//if (position[1] == moveTo) running = 0;
	    	
	    	/*To repeat
	    	 * if(position == moveTo){
	    		moveTo = 0;
	    	}	
	    		if(position == 0){
	    		moveTo = -115000;
	    	}
	    	*/	
	    	//printf("%d \n", flag);
	    	//flag++;
	    }
	    //frame.can_id = 0x701; deCode(frame, 0);	
		if (FD_ISSET(s, &rdfs)) {			
			
				read(s, &frame, sizeof(frame));
				//fprint_long_canframe(stdout, &frame, NULL, 0);				
				//printf("\n");	
				if(frame.can_id == 0x701) deCode(frame, 0);
				
				//read(s, &frame, sizeof(frame));
				if(frame.can_id == 0x581) deCode(frame, 1);		
				//printf("oi");			
				
				
			}
		out_fflush:
			fflush(stdout);
	}
	close(s);
	return 0;
}
