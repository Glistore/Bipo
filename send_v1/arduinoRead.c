#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <signal.h>
#include <ctype.h>
#include <libgen.h>
#include <time.h>

/** CAN libs **/
#include <sys/time.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <sys/uio.h>
#include <net/if.h>
#include <linux/can/raw.h>
#include <wiringPi.h>

// New libs
#include "libs/terminal.h"    
#include "libs/lib.h"
#include "libs/EPOS_CAN1_0.h"
#include "libs/utils1_0.h"
#include "libs/track_v1.h"

static int data;

static volatile int running = 1;

int main(int argc, char **argv){	
	fd_set rdfs;
	int s;
	FILE * f;
	struct ifreq ifr;
	struct sockaddr_can addr;
	struct can_frame frame;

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

	struct timeval tv;
    int rc;
  
	while (running) {
		FD_ZERO(&rdfs);		
		FD_SET(s, &rdfs);

		tv.tv_sec = 0;
	    tv.tv_usec = 1000;                          // 1000 microseconds -> 1kHz 

	    rc = select(s+1, &rdfs, NULL, NULL, &tv);   // rc == 0 - timeout
	    
	    if (!rc) {
			printf("%d", strain);
	   		/** Useful Prints **/
			//printAnalog();
			printf("\n");

	    }
	    //read parameters from can
		if (FD_ISSET(s, &rdfs)) {
			//Read CAN nodes and frames
			printf("oi");
			read(s, &frame, sizeof(frame));	
			
			//Potenciometro
			if(frame.can_id == 0x701) deCode(frame, 0);
			
		}//end if
		out_fflush:
			fflush(stdout);
	} //end running
	fclose(f);
	close(s);
	return 0;
}
