#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#include <linux/can/raw.h>

#include "utils1_0.h"
#include "EPOS_CAN1_0.h"
#include <wiringPi.h>

char MS[5]  = {0, 9, 8, 2, 3};
int homingFlag[3] = {0,0,0};
unsigned int moveTo[3] = {0, 0, 0};

int homingPosition(int motor, int home){
	depart = 40000;
	setMotor(motor);
	setVelocity(motor); //2000rpm for motor1 //833rpm for motor2
	
	//Goes to some random switch
	if(digitalRead(MS[2*motor-1]) == 1 && digitalRead(MS[2*motor]) == 1 ){
		if(motor == 1)	setPosition(home); 
		if(motor == 2)  setPosition(home);
		prev_pos[motor] = position[motor];

		usleep(1000); //wait to get different positions
	}
	
	//put away from switch
	else{
		if(abs(prev_pos[motor]) > abs(position[motor])) {
	 	//if(abs(prev_pos[motor]) >= abs(position[motor])) {
			//Two different gearboxes
			if(motor == 1)
				setPosition(prev_pos[motor] + depart); //depart/2.4);
			if(motor == 2)
				setPosition(prev_pos[motor] + depart); 
		}
		//if(abs(prev_pos[motor]) < abs(position[motor])){
		if(abs(prev_pos[motor]) <= abs(position[motor])){ //debug
			if(motor == 1 )
				setPosition(prev_pos[motor] - depart); //depart/2.4);
			if(motor == 2)
				setPosition(prev_pos[motor] - depart); 
		}
		//else goToPosition(prev_pos[motor]);  //comment for debug
		
		usleep(1000); //wait till the motor reach a safer position //DO NOT REMOVE
		//setVelocity(10);
		moveTo[motor] = position[motor];
		if(position[motor] == moveTo[motor]) homingFlag[motor] =1;
		return *prev_pos;
	}
}

int homingPosition2(int motor, int home){
	depart = 20000;
	setMotor(motor);
	setVelocity(motor); //2000rpm for motor1 //833rpm for motor2
	

	//Goes to some random switch
	if(digitalRead(MS[2*motor-1]) == 1 && digitalRead(MS[2*motor]) == 1 ){
		if(motor == 1)	setPosition(home); 
		if(motor == 2)  setPosition(home);
		prev_pos[motor] = position[motor];

		usleep(1000); //wait to get different positions
	}
	else{
		if (MS[3] || MS[2]){
			setPosition(prev_pos[motor] - depart);
		}
		else if (MS[1] || MS[4]){
			setPosition(prev_pos[motor] + depart);
		}
		else setPosition(prev_pos[motor]);  //comment for debug
		
		usleep(1000); //wait till the motor reach a safer position //DO NOT REMOVE
		//setVelocity(10);
		moveTo[motor] = position[motor];
		if(position[motor] == moveTo[motor]) homingFlag[motor] =1;
		return *prev_pos;
	}
}

void printParams(){
	/** Useful Prints **/
	printf("P1: %06d qc|", position[1]);	  
	printf("V1: %06d rpm|", velocity[1]);
	printf("C1: %05d mA|", current[1]);
	//printf("P2: %06d qc|", position[2]);	  
	//printf("V2: %06d rpm|", velocity[2]);
	//printf("C2: %05d mA||", current[2]);
	//printf("S1: %06d u|", strain);
	//printf("E1: %06d s|", encoder);
}

void printInFile(FILE * f){
	/** Make a .txt file**/
	fprintf(f, "%06d;", position[1]);	  
	fprintf(f, "%06d;", velocity[1]);
	fprintf(f, "%06d;", current[1]);
	fprintf(f, "%06d;", position[2]);	  
	fprintf(f, "%06d;", velocity[2]);
	fprintf(f, "%06d;", current[2]);
	fprintf(f, "%06d;", strain[1]);
}
int i =0;
void plotInFile(FILE * f){
	
	fprintf(f, "%06d ", i);	
	fprintf(f, "%06d ", position[1]);	  
	fprintf(f, "%06d ", velocity[1]);
	fprintf(f, "%06d ", position[2]);	  
	fprintf(f, "%06d ", velocity[2]);
	i++;
}

void printMSFile(FILE * f){
	/** Make a .txt file**/
	
	if (!digitalRead(MS[1]) == 1) fprintf(f, "1;");     else  fprintf(f,"0;");
	if (!digitalRead(MS[2]) == 1) fprintf(f, "1;");     else  fprintf(f,"0;");
	if (!digitalRead(MS[3]) == 1) fprintf(f, "1;");     else  fprintf(f,"0;");
	if (!digitalRead(MS[4]) == 1) fprintf(f, "1;");     else  fprintf(f,"0;");
}


void printMS(){
	/** Debug Prints **/
	if (!digitalRead(MS[1]) == 1) printf(" MS1: E |");     else  printf(" MS1: U |" ); 
	if (!digitalRead(MS[2]) == 1) printf(" MS2: E |");     else  printf(" MS2: U |" ); 
	if (!digitalRead(MS[3]) == 1) printf(" MS3: E |");     else  printf(" MS3: U |" ); 
	if (!digitalRead(MS[4]) == 1) printf(" MS4: E |");     else  printf(" MS4: U |" ); 
}

void printTrack(FILE * f){
	fprintf(f, "%06d;", moveTo[1]);
	fprintf(f, "%06d;", moveTo[2]);
}

void printAnalog(){
	printf("P1: %06d qc|", strain[1]);  
}

