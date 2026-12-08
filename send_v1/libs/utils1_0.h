#ifndef utils1_0_H
#define utils1_0_H

/*************** global variables *******/

//unsigned int dof = 2; //degrees of freedom used to define vectors length
static volatile int depart;

/******* MicroSwitches ******
 * Motor 1
 * MS1 = 9;  // GPIO3 pino fisico  5 
 * MS2 = 8;  // GPIO2 pino fisico  3
 * 
 * Motor2
 * MS3 = 2;  // GPIO3 pino fisico 13
 * MS4 = 3;  // GPIO2 pino fisico 15
*/

char MS[5]; 			//Starts on 0

int homingFlag[3];		//flag updates when homing is finished
unsigned int moveTo[3]; //new setpoint

/*************** static variables *******/

static int prev_pos[3]; 		//Previous position memory

/*************** Homing Functions *******/
/*                                                  
* Moves the chosen motor till hits the MicroSwitch
* returns the qc corresponding value
* Note: two MS for each motor (motor 1 = MS1/MS2 // motor 2 = MS3/MS4 etc)
*/
int homingPosition(int motor, int home); 	//homing based on encoder
int homingPosition2(int motor, int home); 	//homing based on MS


/*************** Print Functions *******/

void printParams(); 			//print Pn | Vn |Cn | ...
void printInFile(FILE * f);		//print params in file
void plotInFile(FILE * f);		//print params in file
void printMS();					//print MSn | MSn+1 | ...
void printTrack(FILE * f);
void printAnalog();

#endif /* motorConfig_H */
