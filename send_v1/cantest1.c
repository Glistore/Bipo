#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <sys/ioctl.h>
#include <net/if.h>

/** CAN libs **/
#include <sys/ioctl.h>
#include <net/if.h>
#include <linux/can/raw.h>
#include <wiringPi.h>
#include "libs/terminal.h"    
#include "libs/lib.h"

int rx = 0; 
static volatile int running = 1;

int canSend(char* code){	
	int s; /* can raw socket */ 
	int nbytes;
	struct sockaddr_can addr;
	struct can_frame frame;
	struct ifreq ifr;

	if (parse_canframe(code, &frame)){
		printf("nope\n");		
		return 1;
	}

	/* open socket */
	if ((s = socket(PF_CAN, SOCK_RAW, CAN_RAW)) < 0) {
		perror("socket");
		return 1;
	}	

	addr.can_family = AF_CAN;

	strcpy(ifr.ifr_name, "can0");
	if (ioctl(s, SIOCGIFINDEX, &ifr) < 0) {
		perror("SIOCGIFINDEX");
		return 1;
	}
	addr.can_ifindex = ifr.ifr_ifindex;

	/* disable default receive filter on this RAW socket */
	/* This is obsolete as we do not read from the socket at all, but for */
	/* this reason we can remove the receive list in the Kernel to save a */
	/* little (really a very little!) CPU usage.                          */
	setsockopt(s, SOL_CAN_RAW, CAN_RAW_FILTER, NULL, 0);

	if (bind(s, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
		perror("bind");
		return 1;
	}

	/* send frame */
	if ((nbytes = write(s, &frame, sizeof(frame))) != sizeof(frame)) {
		perror("write");
		return 1;
	}

	//fprint_long_canframe(stdout, &frame, "\n", 0);

	close(s);
	return 0;
}

void deCode(struct can_frame frame){
	
	int data;
	data = frame.data[7];
    data <<=8;    
    data = data | frame.data[6];
    data <<=8;    
    data = data | frame.data[5];
    data <<=8;
    data = data | frame.data[4];

    int code;
	code = frame.data[3];
    code <<=8;    
    code = code | frame.data[2];
    code <<=8;    
    code = code | frame.data[1];
    code <<=8;
    code = code | frame.data[0];
    

    if(frame.can_id == 0x701){ 
		rx = data;
	}
}


int main(int argc, char **argv){	
	fd_set rdfs;
	int s;
	struct ifreq ifr;
	struct sockaddr_can addr;
	struct can_frame frame;
		
	memset(&ifr, 0x0, sizeof(ifr));
	memset(&addr, 0x0, sizeof(addr));
	memset(&frame, 0x0, sizeof(frame));
	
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
	    tv.tv_usec = 100000;                          // 1000 microseconds -> 1kHz 

	    rc = select(s+1, &rdfs, NULL, NULL, &tv);   // rc == 0 - timeout
	    
	    if (!rc) {
			printf("%d", rx);
			printf("\n");

	    }
	    //read parameters from can
	    
		if (FD_ISSET(s, &rdfs)) {
			//Read CAN nodes and frames
			printf("oi");
			read(s, &frame, sizeof(frame));	
			
			//Potenciometro
			if(frame.can_id == 0x701) deCode(frame);
			
		}//end if
		out_fflush:
			fflush(stdout);
	} //end running
	close(s);
	return 0;
}
