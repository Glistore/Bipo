#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <math.h>
#include <stdbool.h>

#include <linux/can/raw.h>
#include <sys/time.h>
#include <time.h>

#include "terminal.h"
#include "lib.h"
#include "EPOS_CAN1_0.h"

//#include "HX711.h"

static double freqMult = 3;
double curKnee = 0;

int State = Startup;
int desiredState = 4;

double isNan = 0;

double **humanVector1;
double **humanVector2;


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

bool MFlag= true; //Never touch (always true)
bool startingMotor = true; // Never touch (always true)

bool isMPosNull = false; //true = predefined trajectory; false = learning

unsigned char* slaveAdress = "601#";
//{0, initM1, initM2}
int strain[6]   = {0,  0,  0,  0,  0, 0};
int position[6] = {0, -1, -1, -1, -1, -1};
int velocity[6] = {0,  0,  0,  0,  0, 0};
int current[6]  = {0,  0,  0,  0,  0, 0};
int encoder = 0;
int MaxCurrent = 6000;
//int MaxCurrent = 3000;

/***************************
* EPOS2 CANOpen Communication
* ***************************
*/

// Data comes with Lowest Bit First

// Statemachine
unsigned char *set_preoperational 	= "8000";
unsigned char *set_operational 		= "0100";
unsigned char *enable_epos  		= "2B4060003F000000";
unsigned char *disable_epos 		= "2B40600006000000";
unsigned char *current_mode 		= "22606000FD000000";
unsigned char *velocity_mode 		= "22606000FE000000";
unsigned char *position_mode 		= "2F60600001000000";

// PDO Configuration
unsigned char *pdo_sync = "00";

//Motor 601 (0x81), 602 (0x82), if you need more motors, add here
unsigned char *pdo_actual_position_1[6] = {"0", "2202180181030000", "2202180182030000", "2202180182030000", "2202180182030000", "2202180182030000"};
unsigned char *pdo_actual_position_2[6] = {"0", "2202180201000000", "2202180201000000", "2202180201000000", "2202180201000000", "2202180201000000"};

unsigned char *pdo_actual_velocity_1[6] = {"0", "2202180281030000", "2202180282030000", "2202180282030000", "2202180282030000", "2202180282030000"};
unsigned char *pdo_actual_velocity_2[6] = {"0", "2202180201000000", "2202180201000000", "2202180201000000", "2202180201000000", "2202180201000000"};

unsigned char *pdo_actual_current_1 =  "22001A0000000000";
unsigned char *pdo_actual_current_2 =  "22001A0110007860";
unsigned char *pdo_actual_current_3 =  "22001A0210002720";
unsigned char *pdo_actual_current_4 =  "2200180201000000";
unsigned char *pdo_actual_current_5 =  "22001A0001000000";

/*****************
* Object Writing
******************/
// // Objects [Index(LSB), Index(MSB), Sub-Index]
// unsigned char modes_of_operation[8] = {0x60, 0x60, 0x00};
// unsigned char set_homing_method[8] = {0x98, 0x60, 0x00};
// unsigned char controlword[8] = {0x40, 0x60, 0x00};
// unsigned char position_setting_value[8] = {0x00, 0x62, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00};

// Parameters
unsigned char *set_max_following_error = "22656000D0070000";
//unsigned char *set_max_acceleration = "23C5600088130000"; // 0x1388 = 5000; 0x2710 = 10000
unsigned char *set_max_acceleration = "23C5600010270000"; // 0x1388 = 5000; 0x2710 = 10000
//01F4 500
/*
 *  max_velocity = "227F6000f4010000"; // 500  ( 0x01f4 ) rpm
 *  max_velocity = "227F6000D0070000"; // 2000 ( 0x07d0 )
 *  max_velocity = "227F6000C4090000"; // 2500 ( 0x09C4 )
 *  max_velocity = "227F6000B80B0000"; // 3000 ( 0x0BB8 )
 *  max_velocity = "227F6000a00f0000"; // 4000 ( 0x0fa0 )
 *  max_velocity = "227F6000640f0000"; // 3940 ( 0x0f64 ) = velMax M2 igual a velMax M1 (13.8/5.75 = 2.4) ;;  9450 /2.4 = 3940 =
 *  max_velocity = "227F6000ea240000"; // 9450 ( 0x24ea ) = velMax sem reducao
*/
//{"0", motor1, motor2, ... }
unsigned char *set_max_profile_velocity[6] = {"0", "237F6000640F0000", "237F6000640F0000", "237F6000640F0000", "237F6000640F0000", "237F6000640F0000"};

/*** 0x607D = min/max index pag 61 // 0x01/02 subindex
unsigned char *set_max_position_limit = "227D6002E0930400"; // 300000qc = 0x000493E0
*/

unsigned char *set_min_position_limit = "237D60017F7BE1FF"; //-2000000qc=0xFFE17B7F
unsigned char *set_max_position_limit = "237D600280841E00"; // 2000000qc= 0x001E8480

/*
unsigned char set_PID1_P[3] = "22FB600140060000"; //0x320
unsigned char set_PID1_I[3] = "22FB600218000000"; //0x0A
unsigned char set_PID1_D[3] = "22FB600300000000";
*/

// Commanding
unsigned char *setpoint_position = "2262200000000000";
unsigned char *setpoint_current  = "2230200000000000";//{0x22, 0x30, 0x20, 0x00, 0, 0, 0, 0} 0x30, 0x20,

/*****************
// Object Reading
 *****************/

// Actual Values
unsigned char *get_actual_position   = "4064600000000000";
unsigned char *get_actual_velocity   = "406C600000000000";
unsigned char *get_actual_current    = "4078600000000000";
//to read the right current
unsigned char *get_demand_current    = "4031200000000000"; //{0x40, 0x31, 0x20, 0, 0, 0, 0, 0};
unsigned char *get_load_cell_reading = "0000000000000000";

// ------------------------------------------------------------------------- //
// --------------------------- System Variables ---------------------------- //
// ------------------------------------------------------------------------- //

float encoder_resolution = 2048;
float reduction = 15;

float encoder_resolution_1 = 2048;
float reduction_1 = 15;

float encoder_resolution_2 = 2048;
float reduction_2 = 15;

char Mode = positionMode; // p = position, v = velocity, c = current

// ------------------------------------------------------------------------- //
// --------------------------- System Parameters --------------------------- //
// ------------------------------------------------------------------------- //

//Load cell 1
long reading = 0;

// LoadCell Calibration
// [[loadcell_data_double = A*(force) + B]]
double myB1 = 3900;
double myA1 = -15.01;

//Load cell 2
//HX711 scale2;

// LoadCell Calibration
// [[loadcell_data_double = A*(force) + B]]
double myB2 = 4000;
double myA2 = -56.50;

// Mechanic parameters
float d = 0.105;
double contactForce;
double contactTorque;

//Motor torque parameters
double minCurrent_1  = 2000.0;
double torqueConst_1 = 70.5/1000.0;
double FLower_1 = 0.1;
double FUpper_1 = 0.2;

double Fup_b_1 = 0.1;
double Fup_1   = 0.8;
double Fdw_b_1 = 0;
double Fdw_1   = 0.7;

double FA_start_1     = -1114.41;
double Fx0_start_1    = 0.1;
double Fy0_start_1    = 1114.41;
double Falpha_start_1 = 4.40539;

double FA_stop_1     = -1024.74;
double Fx0_stop_1    = 0.0;
double Fy0_stop_1    = 1024.74;
double Falpha_stop_1 = 4.46598;

double minCurrent_2 = 3000.0; //mA
double torqueConst_2 = 70.5/1000.0;//70.5/1000; //Nm/A
double FLower_2 = 0.1;	//Nm //Obsolete
double FUpper_2 = 0.2;	//Nm //Obsolete

double Fup_b_2 = 0.3;
double Fup_2   = 1;
double Fdw_b_2 = 0;
double Fdw_2   = 0.7;

double FA_start_2     = -1142.75;
double Fx0_start_2    = 0.3;
double Fy0_start_2    = 1142.75;
double Falpha_start_2 = 4.40748;

double FA_stop_2     = -1100.23;
double Fx0_stop_2    = 0.0;
double Fy0_stop_2    = 1100.23;
double Falpha_stop_2 = 4.40431;

// CPG outputs
double kneeOut  = 0;
double ankleOut = 0;

double kneeMax  =  15.0; //90;
double kneeMin  = -75.0;//-90;
double ankleMax =  16.0;
double ankleMin = -35.0;

int sec_time   = 60; //number of seconds
int micro_time = 20; //number of reading per seconds

// ------------------------------------------------------------------------- //
// ------------------------------- Functions ------------------------------- //
// ------------------------------------------------------------------------- //

/*
 * Starts the auxiliary matrices for getFixedLearning
*/

void creatMatrices(){

	humanVector1 = (double **)malloc(micro_time*sizeof(double*));
	humanVector2 = (double **)malloc(micro_time*sizeof(double*));

	for(int i=0;i<micro_time;i++){
		humanVector1[i]=(double *)malloc(sec_time*sizeof(double));
		humanVector2[i]=(double *)malloc(sec_time*sizeof(double));
	}

	for(int j = 0; j < micro_time; j++){
		for(int i = 0; i < sec_time; i++){
			humanVector1[j][i] = 0;
			humanVector2[j][i] = 0;
		}
	}
}


/*
* Set slaveAdress for a given motor number
*/
void setMotor(int motor){
    if (motor == 1) slaveAdress = "601#";
    if (motor == 2) slaveAdress = "602#";
    if (motor == 3) slaveAdress = "603#";
    if (motor == 4) slaveAdress = "604#";
    if (motor == 5) slaveAdress = "605#";
}

/*
returns the motor number for the current slaveAdress
*/

int getMotor(){
    int motor;

    if(strcmp(slaveAdress, "601#") == 0) motor = 1;
    if(strcmp(slaveAdress, "602#") == 0) motor = 2;
    if(strcmp(slaveAdress, "603#") == 0) motor = 3;
    if(strcmp(slaveAdress, "604#") == 0) motor = 4;
    if(strcmp(slaveAdress, "605#") == 0) motor = 5;

    return motor;
}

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
		close(s);
		return 1;
	}

	//fprint_long_canframe(stdout, &frame, "\n", 0);

	close(s);
	return 0;
}

void buildMsg(unsigned char **data, unsigned char **msg){
	//unsigned char *slave = "123#";

	*msg = malloc(strlen(slaveAdress)+1+strlen(*data));
	strcpy(*msg, slaveAdress);
	strcat(*msg, *data);
}

void buildMsgPeriferals(unsigned char **data, unsigned char **msg, unsigned char* periferalAddress){
	//unsigned char *slave = "123#";

	*msg = malloc(strlen(periferalAddress)+1+strlen(*data));
	strcpy(*msg, periferalAddress);
	strcat(*msg, *data);
}

//********************//
// EPOS COMMUNICATION //
//********************//

void doStart(int motor){

	unsigned char* msg;
	int wait = 10000; //uS

	setMotor(motor);

	if(Mode == positionMode){
		setPositionMode();
		printf("Setting position mode\n");
	}
	if(Mode == velocityMode){
		setVelocityMode();
		printf("Setting velocity mode\n");
	}
	if(Mode == currentMode){
		setCurrentMode();
		printf("Setting current mode\n");
	}

	buildMsg(&position_mode, &msg);						canSend(msg); 	usleep(wait);
	//buildMsg(&velocity_mode, &msg);						canSend(msg); 	usleep(wait);
	//buildMsg(&current_mode, &msg);						canSend(msg); 	usleep(wait);
	buildMsg(&disable_epos, &msg);  					canSend(msg); 	usleep(wait);
	buildMsg(&enable_epos, &msg);   					canSend(msg);	usleep(wait);
	//buildMsg(&set_max_following_error, &msg);			canSend(msg);	usleep(wait);
	buildMsg(&set_max_acceleration, &msg);				canSend(msg);	usleep(wait);
	buildMsg(&set_max_profile_velocity[motor], &msg); 	canSend(msg);	usleep(wait);
	//buildMsg(&set_min_position_limit, &msg);			canSend(msg);	usleep(wait);
	//buildMsg(&set_max_position_limit, &msg);			canSend(msg);	usleep(wait);

	free(msg);

	printf("Finished starting motor %d.\n", motor);

	usleep(1000000);

	State = PDOConfiguration;

}

void PDOconfig(int motor){
	int wait = 10000;
	unsigned char* msg;

	setMotor(motor);
	printf("set_motor_finished \n");
	buildMsg(&set_preoperational, &msg);			canSend(msg);	usleep(wait);
	buildMsg(&pdo_actual_position_1[motor], &msg);	canSend(msg);	usleep(wait);
	buildMsg(&pdo_actual_position_2[motor], &msg);	canSend(msg);	usleep(wait);
	buildMsg(&pdo_actual_velocity_1[motor], &msg);	canSend(msg);	usleep(wait);
	buildMsg(&pdo_actual_velocity_2[motor], &msg);	canSend(msg);	usleep(wait);
	buildMsg(&pdo_actual_current_1, &msg);			canSend(msg);	usleep(wait);
	buildMsg(&pdo_actual_current_2, &msg);			canSend(msg);	usleep(wait);
	buildMsg(&pdo_actual_current_3, &msg);			canSend(msg);	usleep(wait);
	buildMsg(&pdo_actual_current_4, &msg);			canSend(msg);	usleep(wait);
	buildMsg(&pdo_actual_current_5, &msg);			canSend(msg);	usleep(wait);
	buildMsg(&set_operational, &msg); 				canSend(msg);	usleep(wait);
	/// no ModExo.h é 0x00 (= broadcast (eu acho))
	//talvez o certo seja colocar o operacional só depois de configurar todos os EPOS
	free(msg);
	
	printf("Finished setting the PDO of motor %d.\n", motor);
	
	usleep(1000000);

	State = desiredState;

	//printf("Current State is: %d\n", State);

}

void setPositionMode(){
	unsigned char* msg;
	buildMsg(&position_mode, &msg);			canSend(msg);
}

void setVelocityMode(){
	unsigned char* msg;
	buildMsg(&velocity_mode, &msg);			canSend(msg);
}

void setCurrentMode(){
	unsigned char* msg;
	buildMsg(&current_mode, &msg);			canSend(msg);
}

    //position mode setting value 2062
    //velocity mode setting value 206B //mas não funcionou, não sei pq
    //current mode setting value 2030

/*void setPosition(unsigned int angled){ //Talvez tenha que copiar para fazer um setVelocity

    // Setting Target Position
    unsigned char p1 = angled & 0xFF;           // orientação de significancia p4 p3 p2 p1
    unsigned char p2 = (angled >> 8) & 0xFF;
    unsigned char p3 = (angled >> 16) & 0xFF;
    unsigned char p4 = (angled >> 24) & 0xFF;

    char *pos;
    pos = malloc(sizeof(p1));
    sprintf(pos, "%02X", p1);

    char *init = "237A6000";

    unsigned char *data;

    data = malloc(16);
#    strcpy((char*)data, init);
    strcat((char*)data, pos);

    sprintf(pos, "%02X", p2);
    strcat((char*)data, pos);

    sprintf(pos, "%02X", p3);
    strcat((char*)data, pos);

    sprintf(pos, "%02X", p4);
    strcat((char*)data, pos);

    usleep(500);

    unsigned char* msg;

    buildMsg(&data, &msg);
    canSend(msg);

    free(data);
    free(pos);

    // Now that target position was set, sending the command word

    init = "22406000";

    // Data of the controlword
    // Bit    15: endless mode
    // Bit 14..9: reserved
    // Bit     8: Halt
    // Bit     7: Fault reset
    // Bit     6: Abs (0) or rel (1)
    // Bit     5: Change Immediatelly/abort previous
    // Bit     4: New set point (0) does not assume target position, 0 -> 1 assumes target position
    // Bit     3: Enable operation
    // Bit     2: Quickstop
    // Bit     1: Enable Voltage
    // Bit     0: Switched on

    unsigned short controlword = 0x003B;  // same as binary 0000 0000 0011 1011

    pos = malloc(3);
    data = malloc(16);

    strcpy((char*)data, init);

    sprintf(pos, "%02X", (unsigned char)(controlword & 0xFF));
    strcat((char*)data, pos);

    sprintf(pos, "%02X", (unsigned char)((controlword >> 8) & 0xFF));
    strcat((char*)data, pos);

    usleep(500);

    buildMsg(&data, &msg);
    canSend(msg);

    free(data);
    free(pos);
}*/

void setPosition(unsigned int angled){ //Talvez tenha que copiar para fazer um setVelocity

    // Setting Target Position
    unsigned char p1 = angled & 0xFF;           // orientação de significancia p4 p3 p2 p1
    unsigned char p2 = (angled >> 8) & 0xFF;
    unsigned char p3 = (angled >> 16) & 0xFF;
    unsigned char p4 = (angled >> 24) & 0xFF;
    char *pos;
    pos = malloc(sizeof(p1)); ///segmentation fault: core damped SOLVED
    sprintf(pos, "%02X", p1);
    char *init = "227A6000";
    unsigned char *data;
    data = malloc(16);
    strcpy(data, init);
    strcat(data, pos);
    sprintf(pos, "%02X", p2);
    strcat(data, pos);
    sprintf(pos, "%02X", p3);
    strcat(data, pos);
    sprintf(pos, "%02X", p4);
    strcat(data, pos);
    usleep(500);
    unsigned char* msg;
    buildMsg(&data, &msg);
    canSend(msg);
    free(data);
    free(pos);

    // Now that target position was set, sending the command word
    // First we send with bit 4 equal 0 as per instructions bellow
    char *init2 = "22406000";  // Changed variable name to avoid redeclaration
    // Data of the controlword
    // Bit    15: endless mode
    // Bit 14..9: reserved
    // Bit     8: Halt
    // Bit     7: Fault reset
    // Bit     6: Abs (0) or rel (1)
    // Bit     5: Change Immediatelly/abort previous
    // Bit     4: New set point (0) does not assume target position, 0 -> 1 assumes target position
    // Bit     3: Enable operation
    // Bit     2: Quickstop
    // Bit     1: Enable Voltage
    // Bit     0: Switched on
    unsigned short controlword1 = 0b00000000000000000000000000001111;

    unsigned char c11 = controlword1 & 0xFF;           // orientação de significancia p4 p3 p2 p1
    unsigned char c21 = (controlword1 >> 8) & 0xFF;
    unsigned char c31 = (controlword1 >> 16) & 0xFF;
    unsigned char c41 = (controlword1 >> 24) & 0xFF;
    char *cpos1;

    cpos1 = malloc(sizeof(c11)); ///segmentation fault: core damped SOLVED
    sprintf(cpos1, "%02X", c11);

    unsigned char *data21;
    data21 = malloc(16);
    strcpy(data21, init2);
    strcat(data21, cpos1);
    sprintf(cpos1, "%02X", c21);
    strcat(data21, cpos1);
    sprintf(cpos1, "%02X", c31);
    strcat(data21, cpos1);
    sprintf(cpos1, "%02X", c41);
    strcat(data21, cpos1);
    usleep(500);
    unsigned char* msg21;
    buildMsg(&data21, &msg21);
    canSend(msg21);
    free(data21);
    free(cpos1);


    //Now we send with bit 4 equal 1

    unsigned short controlword2 = 0b00000000000000000000000000011111;

    unsigned char c12 = controlword2 & 0xFF;           // orientação de significancia p4 p3 p2 p1
    unsigned char c22 = (controlword2 >> 8) & 0xFF;
    unsigned char c32 = (controlword2 >> 16) & 0xFF;
    unsigned char c42 = (controlword2 >> 24) & 0xFF;
    char *cpos2;

    cpos2 = malloc(sizeof(c12)); ///segmentation fault: core damped SOLVED
    sprintf(cpos2, "%02X", c12);

    unsigned char *data22;
    data22 = malloc(16);
    strcpy(data22, init2);
    strcat(data22, cpos2);
    sprintf(cpos2, "%02X", c22);
    strcat(data22, cpos2);
    sprintf(cpos2, "%02X", c32);
    strcat(data22, cpos2);
    sprintf(cpos2, "%02X", c42);
    strcat(data22, cpos2);
    usleep(500);
    unsigned char* msg22;
    buildMsg(&data22, &msg22);
    canSend(msg22);
    free(data22);
    free(cpos2);
}

void setVelocity(unsigned int velocity){ //Talvez tenha que copiar para fazer um setVelocity

    unsigned char v1 = velocity & 0xFF;           // orientação de significancia p4 p3 p2 p1
    unsigned char v2 = (velocity >> 8) & 0xFF;
    unsigned char v3 = (velocity >> 16) & 0xFF;
    unsigned char v4 = (velocity >> 24) & 0xFF;

    char *vel;
    vel = malloc(sizeof(v1)); ///segmentation fault: core damped SOLVED
    sprintf(vel, "%02X", v1);

    char *init = "226B2000";

    unsigned char *data;

    data = malloc(16);
    strcpy(data, init);
    strcat(data, vel);

    sprintf(vel, "%02X", v2);
    strcat(data, vel);

    sprintf(vel, "%02X", v3);
    strcat(data, vel);

    sprintf(vel, "%02X", v4);
    strcat(data, vel);

	//usleep(50000);

    unsigned char* msg;

    buildMsg(&data, &msg);
	canSend(msg);

	free(data);
	free(vel);
}

void setCurrent(unsigned int current){ //Talvez tenha que copiar para fazer um setVelocity

	//if(current> MaxCurrent) current = MaxCurrent;

	/*if(getMotor() == 1){
		printf("Current I am working with is %d.\n", current);
	}*/

	unsigned char c1 = current & 0xFF;           // orientação de significancia p4 p3 p2 p1
	unsigned char c2 = (current >> 8) & 0xFF;

	char *cur;
	cur = malloc(sizeof(c1)); ///segmentation fault: core damped SOLVED
	sprintf(cur, "%02X", c1);

	char *init = "22302000";

	unsigned char *data;

	data = malloc(16);
	strcpy(data, init);
	strcat(data, cur);

	sprintf(cur, "%02X", c2);
	strcat(data, cur);

	//usleep(50000);

	unsigned char* msg;

	buildMsg(&data, &msg);
	canSend(msg);

	free(data);
	free(cur);
}

void deCode(struct can_frame frame, int motor){

	setMotor(motor);

	int data;
	data = frame.data[7];

	//printf("Id é: %d", frame.can_id);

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

    if(code == 0x00606443){
    	position[motor] = data;
    }
    if(code == 0x00606C43){
    	velocity[motor] = data;
    }
    if(code == 0x0060784B){
    	current[motor] = data;
    }

    /*if(frame.can_id == 0x701){
		strain[1] = data;
    }

    if(frame.can_id == 0x702){
		strain[2] = data;
    }

    if(frame.can_id == 0x703){
                strain[3] = data;
    }

    if(frame.can_id == 0x704){
                strain[4] = data;
    }

    if(frame.can_id == 0x705){
                strain[5] = data;
    }*/
}

unsigned long long microSec(){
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


//********************
// Control Functions
//********************
/*void startHX711(){
	scale1.begin(LOADCELL_DOUT_PIN_1, LOADCELL_SCK_PIN_1);
	scale2.begin(LOADCELL_DOUT_PIN_2, LOADCELL_SCK_PIN_2);
}*/

//----------------------------------------------------

/***********************/
/*** Torque Control ***/
/***********************/
void torqueControl(){ //Ok
	static int current = 0;//Current to be applied
	static double desCur = 0;	//Desired current to be applied
	static int moving_1 = 0;	//State that signifies it is applying non-zero current on motor 1
	static int moving_2 = 0;	//State that signifies it is applying non-zero current on motor 2

	if(Mode != currentMode){
		Mode = currentMode;
		setMotor(1);
		setCurrentMode();
		usleep(100);
		setMotor(2);
		setCurrentMode();
		printf("Setting current mode\n");
		usleep(10000);
		return;
	}

	if((State != Startup) && (State != PDOConfiguration)){
		//Motor 1
		setMotor(1);

		//reading = scale1.read();
		reading = strain[1];

		contactForce = (reading - myB1)/myA1;
		contactTorque = contactForce*d;
		
		// State machine with 7 states:
		// Not moving: State = 0
		// Starting to move positive: State = 1
		// Moving positive: State = 2
		// Stoping to move positive: State = 3
		// Starting to move negative: State = -1
		// Moving negative: State = -2
		// Stoping to move negative: State = -3

		//Params used
		/*double minCurrent_1 = 2000.0; //mA
		double torqueConst_1 = 70.5/1000.0; //Nm/A

		double Fup_b_1;
		double Fup_1;
		double Fdw_b_1;
		double Fdw_1;

		double FA_start_1;
		double Fx0_start_1;
		double Fy0_start_1;
		double Falpha_start_1;

		double FA_stop_1;
		double Fx0_stop_1;
		double Fy0_stop_1;
		double Falpha_stop_1;*/
		
		switch (moving_1) {
			// Possible cases marked with # are attention cases that should, ideally, be avoided
			
			case 0:
				// We are not moving, should check direction and intensity
				
				// Posible cases
				// Still not moving
				// Start to move on positive direction
				// Start to move on negative direction
				// Skip movement start on positive direction #
				// Skip movement start on negative direction #
				
				if(contactTorque > Fup_b_1) { //Moving in the positive direction
					
					if (contactTorque > Fup_1) { // Skip movement start on positive direction #
						
						printf(" Warning ! \n");
						printf(" ATTENTION !!!!! \n State swap from stopped to high positive movement ! \n");
						
						moving_1 = 2;
						desCur = 1000*contactTorque/(torqueConst_1*reduction_1) + minCurrent_1; //mA
					}
					
					else{ // Start to move on positive direction
						
						moving_1 = 1;
						desCur = FA_start_1*cos(Falpha_start_1*(contactTorque - Fx0_start_1)) + Fy0_start_1;
					}
					
				}
				
				else{
					
					if(contactTorque < -Fup_b_1){ // Wants to move on the negative direction
						
						if(contactTorque < - Fup_1){// Skip movement start on negative direction #
							
							printf(" Warning ! \n");
							printf(" ATTENTION !!!!! \n State swap from stopped to high negative movement ! \n");
						
							moving_1 = -2;
							desCur = 1000*contactTorque/(torqueConst_1*reduction_1) - minCurrent_1; //mA
						}
						else{ // Start to move on negative direction
							
							moving_1 = -1;
							desCur = -FA_start_1*cos(-Falpha_start_1*(contactTorque + Fx0_start_1)) - Fy0_start_1;
						}
					}
					else{ // Still not moving
						
						moving_1 = 0;
						desCur = 0;
					}
				}
						
				break;
			
			case 1:
				
				// I am starting to move on the positive direction
				
				// Posible cases
				// Keep low movement
				// Start to move faster on positive direction
				// Stop moving
				// Start to move in negative direction #
				// Skip movement start in negative direction #
				
				if(contactTorque > Fup_b_1) { //Moving in the positive direction
					
					if (contactTorque > Fup_1) { // Start to move faster on positive direction
						
						moving_1 = 2;
						desCur = 1000*contactTorque/(torqueConst_1*reduction_1) + minCurrent_1; //mA
					}
					
					else{ // Keep low movement
						
						moving_1 = 1;
						desCur = FA_start_1*cos(Falpha_start_1*(contactTorque - Fx0_start_1)) + Fy0_start_1;
					}
					
				}
				
				else{
					
					if(contactTorque < -Fup_b_1){ // wants to move on the negative direction #
						
						if(contactTorque < - Fup_1){ // Skip movement start in negative direction #
							
							printf(" Warning ! \n");
							printf(" ATTENTION !!!!! \n State swap from start positive movement to high negative movement ! \n");
						
							moving_1 = -2;
							desCur = 1000*contactTorque/(torqueConst_1*reduction_1) - minCurrent_1; //mA
						}
						else{ // Start to move in negative direction #
							
							printf(" Warning ! \n");
							printf(" ATTENTION !!!!! \n State swap from start positive movement to start negative movement ! \n");
							
							moving_1 = -1;
							desCur = -FA_start_1*cos(-Falpha_start_1*(contactTorque + Fx0_start_1)) - Fy0_start_1;
						}
					}
					else{ // Stop moving
						
						moving_1 = 0;
						desCur = 0;
					}
				}
						
				break;
			
			case 2:
			
				// I am moving on the positive direction
				
				// Posible cases
				// Keep high movement
				// Start to stop on the positive direction
				// Stop moving #
				// Start to move in negative direction #
				// Skip movement start in negative direction #
				
				if(contactTorque > Fdw_b_1) { //Moving in the positive direction
					
					if (contactTorque > Fdw_1) { // Keep high movement
						
						moving_1 = 2;
						desCur = 1000*contactTorque/(torqueConst_1*reduction_1) + minCurrent_1; //mA
					}
					
					else{ // Start to stop on the positive direction
						
						moving_1 = 3;
						desCur = FA_stop_1*cos(Falpha_stop_1*(contactTorque - Fx0_stop_1)) + Fy0_stop_1;
					}
					
				}
				
				else{
					
					if(contactTorque < -Fup_b_1){ //Moving in the negative direction
						
						if(contactTorque < - Fup_1){ // Skip movement start in negative direction #
							
							printf(" Warning ! \n");
							printf(" ATTENTION !!!!! \n State swap from high positive movement to high negative movement ! \n");
						
							moving_1 = -2;
							desCur = 1000*contactTorque/(torqueConst_1*reduction_1) - minCurrent_1; //mA
						}
						else{ // Start to move in negative direction #
							
							printf(" Warning ! \n");
							printf(" ATTENTION !!!!! \n State swap from high positive movement to high start negative movement ! \n");
							
							moving_1 = -1;
							desCur = -FA_start_1*cos(-Falpha_start_1*(contactTorque + Fx0_start_1)) - Fy0_start_1;
						}
					}
					else{ // Stop moving #
						
						printf(" Warning ! \n");
						printf(" ATTENTION !!!!! \n State swap from high positive to stopped ! \n");
							
						moving_1 = 0;
						desCur = 0;
					}
				}
				
				break;
			
			case 3:
			
				// I am stoping my movement on the positive direction
				
				// Posible cases
				// Back to high movement
				// Keep stopping
				// Stop moving
				// Start to move in negative direction #
				// Skip movement start in negative direction #
				
				if(contactTorque > Fdw_b_1) { //Moving in the positive direction
					
					if (contactTorque > Fdw_1) { // Back to high movement
						
						moving_1 = 2;
						desCur = 1000*contactTorque/(torqueConst_1*reduction_1) + minCurrent_1; //mA
					}
					
					else{ // Keep stopping
						
						moving_1 = 3;
						desCur = FA_stop_1*cos(Falpha_stop_1*(contactTorque - Fx0_stop_1)) + Fy0_stop_1;
					}
					
				}
				
				else{
					
					if(contactTorque < -Fup_b_1){ // Start to move in negative direction #
						
						if(contactTorque < - Fup_1){
							
							printf(" Warning ! \n");
							printf(" ATTENTION !!!!! \n State swap from stop positive movement to high negative movement ! \n");
						
							moving_1 = -2;
							desCur = 1000*contactTorque/(torqueConst_1*reduction_1) - minCurrent_1; //mA
						}
						else{ // Skip movement start in negative direction #
							
							printf(" Warning ! \n");
							printf(" ATTENTION !!!!! \n State swap from stop positive movement to start negative movement ! \n");
							moving_1 = -1;
							desCur = -FA_start_1*cos(-Falpha_start_1*(contactTorque + Fx0_start_1)) - Fy0_start_1;
						}
					}
					else{ // Stop moving
						moving_1 = 0;
						desCur = 0;
					}
				}
				
				break;
			
			case -1:
			
				// I am starting to move on the negative direction
				
				// Posible cases
				// Keep low negative movement
				// Start to move faster on negative direction
				// Stop moving
				// Start to move in positive direction #
				// Skip movement start in positive direction #
				
				if(contactTorque > Fup_b_1) { //Moving in the positive direction
					
					if (contactTorque > Fup_1) { // Skip movement start in positive direction #
						
						printf(" Warning ! \n");
						printf(" ATTENTION !!!!! \n State swap from start negative movement to high positive movement ! \n");
						
						moving_1 = 2;
						desCur = 1000*contactTorque/(torqueConst_1*reduction_1) + minCurrent_1; //mA
					}
					
					else{ // Start to move in positive direction #
						
						printf(" Warning ! \n");
						printf(" ATTENTION !!!!! \n State swap from start negative movement to start positive movement ! \n");
						
						moving_1 = 1;
						desCur = FA_start_1*cos(Falpha_start_1*(contactTorque - Fx0_start_1)) + Fy0_start_1;
					}
					
				}
				
				else{
					
					if(contactTorque < -Fup_b_1){ // Start to move faster on negative direction
						
						if(contactTorque < - Fup_1){ // Start to move faster on negative direction

							moving_1 = -2;
							desCur = 1000*contactTorque/(torqueConst_1*reduction_1) - minCurrent_1; //mA
						}
						else{ // Keep low negative movement
							moving_1 = -1;
							desCur = -FA_start_1*cos(-Falpha_start_1*(contactTorque + Fx0_start_1)) - Fy0_start_1;
						}
					}
					else{ // Stop moving
						moving_1 = 0;
						desCur = 0;
					}
				}
				
				break;
			
			case -2:
			
				// I am moving on the negative direction
				
				// Posible cases
				// Keep high negative movement
				// Start to stop on the negative direction
				// Stop moving #
				// Start to move in positive direction #
				// Skip movement start in positive direction #
				
				if(contactTorque > Fup_b_1) { //Moving in the positive direction
					
					if (contactTorque > Fup_1) { // Skip movement start in positive direction #
						
						printf(" Warning ! \n");
						printf(" ATTENTION !!!!! \n State swap from high negative movement to high positive movement ! \n");
						
						moving_1 = 2;
						desCur = 1000*contactTorque/(torqueConst_1*reduction_1) + minCurrent_1; //mA
					}
					
					else{ // Start to move in positive direction #
						
						printf(" Warning ! \n");
						printf(" ATTENTION !!!!! \n State swap from high negative movement to start positive movement ! \n");
						
						moving_1 = 1;
						desCur = FA_start_1*cos(Falpha_start_1*(contactTorque - Fx0_start_1)) + Fy0_start_1;
					}
					
				}
				
				else{
					
					if(contactTorque < -Fdw_b_1){ // Keep high negative movement
						
						if(contactTorque < - Fdw_1){ // Keep high negative movement

							moving_1 = -2;
							desCur = 1000*contactTorque/(torqueConst_1*reduction_1) - minCurrent_1; //mA
						}
						else{ // Start to stop on the negative direction
							
							moving_1 = -3;
							desCur = -FA_stop_1*cos(-Falpha_stop_1*(contactTorque + Fx0_stop_1)) - Fy0_stop_1;
						}
					}
					else{ // Stop moving #
						
						printf(" Warning ! \n");
						printf(" ATTENTION !!!!! \n State swap from high negative movement to stop ! \n");
						
						moving_1 = 0;
						desCur = 0;
					}
				}
				
				break;
			
			case -3:
			
				// I am stoping on the negative direction
				
				// Posible cases
				// Back to high negative movement
				// Continue to stop on the negative direction
				// Stop moving
				// Start to move in positive direction #
				// Skip movement start in negative direction #
				
				if(contactTorque > Fup_b_1) { //Moving in the positive direction
					
					if (contactTorque > Fup_1) { // Skip movement start in negative direction #
						
						printf(" Warning ! \n");
						printf(" ATTENTION !!!!! \n State swap from stop negative movement to high positive movement ! \n");
						
						moving_1 = 2;
						desCur = 1000*contactTorque/(torqueConst_1*reduction_1) + minCurrent_1; //mA
					}
					
					else{ // Start to move in positive direction #
						
						printf(" Warning ! \n");
						printf(" ATTENTION !!!!! \n State swap from stop negative movement to start positive movement ! \n");
						
						moving_1 = 1;
						desCur = FA_start_1*cos(Falpha_start_1*(contactTorque - Fx0_start_1)) + Fy0_start_1;
					}
					
				}
				
				else{
					
					if(contactTorque < -Fdw_b_1){ // Start to move faster on negative direction
						
						if(contactTorque < - Fdw_1){ // Back to high negative movement

							moving_1 = -2;
							desCur = 1000*contactTorque/(torqueConst_1*reduction_1) - minCurrent_1; //mA
						}
						else{ // Continue to stop on the negative direction
							moving_1 = -3;
							desCur = -FA_stop_1*cos(-Falpha_stop_1*(contactTorque + Fx0_stop_1)) - Fy0_stop_1;
						}
					}
					else{ // Stop moving
						moving_1 = 0;
						desCur = 0;
					}
				}
				
				break;
			
			default:
			
				//This is an untreated case on which we should never arive. As a precaution, if we get here, I'll stop movement and send error message.
				printf("Warning! \n");
				printf(" ATTENTION!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!\n *** \n *** \n We should not be in here.\n");
				moving_1 = 0;
				desCur = 0;
				
				break;
			
		}
		
			
		current = (int)desCur;


		printf("Will apply a current of %d mA on motor 1 because I have a reading of %ld. So I have torque = %f and moving = %d \n", current, reading, contactTorque, moving_1);

		if(reading != 0){
			setCurrent(current);
		}

		//Motor2
		setMotor(2);

		//reading = scale2.read();
		reading = strain[2];

		contactForce = (reading - myB2)/myA2;
		contactTorque = contactForce*d;

		if(moving_2 == 0){ //Is at rest.
			if(contactTorque > FUpper_2){
				moving_2 = 1;
				desCur = 1000*contactTorque/(torqueConst_2*reduction_2) + minCurrent_2; //mA
			}
			else{
				if(contactTorque < -FUpper_2){
					moving_2 = -1;
					desCur = 1000*contactTorque/(torqueConst_2*reduction_2) - minCurrent_2; //mA
				}
				else{
					moving_2 = 0;
					desCur = 0;
				}
			}
		}
		else{
			if(moving_2 == 1){ //Is moving on the positive direction.
				if(contactTorque > FLower_2){
					desCur = 1000*contactTorque/(torqueConst_2*reduction_2) + minCurrent_2; //mA
				}
				else{
					desCur = 0;
					moving_2 = 0;
				}
			}
			if(moving_2 == -1){ //Is moving on the negative direction.
				if(contactTorque < -FLower_2){
					desCur = 1000*contactTorque/(torqueConst_2*reduction_2) - minCurrent_2; //mA
				}
				else{
					desCur = 0;
					moving_2 = 0;
				}
			}
		}

		current = (int)desCur;

		//printf("Will apply a current of %d mA on motor 2 because I have a reading of %ld.\n", current, reading);

		if(reading != 0){
			setCurrent(current);
		}
	}
}

//-----------------------------------------------------------------------------------------------------------------------------------------------------------------------
/***********************/
/** Impedance Control **/
/***********************/
void admittanceControl(double *refPos, double GFlag){
	static int initializing = 1;

	static long long int prev_time = 0;

	static double llPos1 = 0.0;
	static double  lPos1 = 0.0;
	static double llPos2 = 0.0;
	static double  lPos2 = 0.0;

	static double llTorque1 = 0.0;
	static double  lTorque1 = 0.0;
	static double llTorque2 = 0.0;
	static double  lTorque2 = 0.0;	
	

	//Please note that the parameter J, B, K form a secon order filter for the position. They must be tunned to obtain the desired performance in terms of oscillation and response time.
	// Always remember the cannonical form of a second order system: 1/(s^2 + 2*zeta*wn*s + wn^w).
	// A critically damped system has zeta = 1; Remeber that it must be, at least, sqrt(2)/2 to avoid oscillations.
	
	static int k = 0;
	int k_limit = 10;
	static long long int test_start_time;
	static long long int experiment_start_time;
	
	//Random time addition for admittance control
	
	long long int lower_bound = -5*1000000; //-5 seconds
	long long int upper_bound = 5*1000000; //5 seconds
	long long int range = upper_bound - lower_bound + 1;
	static long long int random_time;
	
	
	//printf(" Current time is: %lld\n", test_start_time);
	long long int test_duration = 60 * 1000000;
	static double gain1 = 1.0;
	static double gain2 = 1.0;
	
	//Changing gain
	if(!GFlag && !initializing){
		//printf(" Elapsed time is: %lld\n", microSec() - test_start_time);
		if((microSec() - experiment_start_time) < 10 * 60 * 1000000){
			//printf("random time is : %lld \n", random_time);
			if((microSec() - test_start_time) > (test_duration-random_time)){ 
				//printf("random time is : %lld \n", random_time); 
				//printf(" in loop\n");
				if( k < 0.5 * k_limit){ // test half time 
					gain1 = gain1 - 0.03;
					k++;
					printf("Gain 1 = %f, k is =%d \n", gain1,k );
					random_time = rand() % range + lower_bound;
					printf("random time is : %lld, and time of gain change is: %lld \n", random_time, microSec()-experiment_start_time); 
					test_start_time = microSec();
				}
				else{
					if(k < k_limit){ // second half test 
						gain1 = gain1 + 0.03; 
						k++;
						printf("Gain 1= %f , k is =%d \n", gain1,k);
						random_time = rand() % range + lower_bound;
						printf("random time is : %lld, and time of gain change is: %lld \n", random_time, microSec()-experiment_start_time); 
						test_start_time = microSec();
					}
					else{
						GFlag = true ; // end of test G is not modified anymore
						printf("test:Test is over and gain will remain constant \n");
						}
				}
			}
		}
		else{
			GFlag = true ; // end of test G is not modified anymore
			printf("here:Test is over and gain will remain constant \n");
		}
						
	}
	
	//Gain3: inertia has to be low, B is good not too fast, stiffness okay makes no diff if we decrease it, still some force has to be applied to move exo and come back is a bit strong
	//Knee
    //printf("Gain1= %d \n", gain1);
	static double Jeq1_base = 0.005*4;//0.220;//0.05;//0.005*5;
	static double Beq1_base = 1.5;//1.714               ;;//1.8;
	static double Keq1_base = 3.5;//5.0; //1.0;
	
	if ((State == hybridCPGControl) || (State == PureHybridCPGControl)){
			Jeq1_base = 0.005*5*1.25; //0.005*10
			Beq1_base = 2.0*1.25;
			Keq1_base = 6.0*1.25;
	}
	
	double Jeq1 = Jeq1_base/gain1;
	double Beq1 = Beq1_base/gain1;
	double Keq1 = Keq1_base/gain1;

	//Ankle
   
	static double Jeq2_base = 0.1;
	static double Beq2_base = 0.25;
	static double Keq2_base = 1.0;
	
	double Jeq2 = Jeq2_base/gain2;
	double Beq2 = Beq2_base/gain2;
	double Keq2 = Keq2_base/gain2;
	

	/*//Actual desired filter
	static double J = 1;
	static double B = 18;
	static double K = 100;
	static double T = 1/sampFreq;*/

	static double desPos = 0.0;
	static int Position = 0;

	if(initializing == 1){
		initializing = 0;

		prev_time = microSec();
		test_start_time = microSec();
		experiment_start_time= microSec();
		srand((unsigned int)time(NULL));
		random_time = rand() % range + lower_bound;
		//printf("random time is : %lld \n", random_time); 

		llPos1 = (double)position[1]*2*M_PI/(reduction_1*encoder_resolution_1);
		lPos1  = (double)position[1]*2*M_PI/(reduction_1*encoder_resolution_1);

		llPos2 = (double)position[2]*2*M_PI/(reduction_2*encoder_resolution_2);
		lPos2  = (double)position[2]*2*M_PI/(reduction_2*encoder_resolution_2);
	}

	// We use the classical notation relating impedance to velocity: Z(s) = J.s + B + K/s -> F(s)/(X(s).s) = Z(s)
	// We use tusting method to discretize the system.
	// s.Z(s) = J.s^2 + B.s + K -> s = 2/T * (1 - z^-1)/(1 + z^-1)
	// Let T be the sampling time and Y(s) = 1/s.Z(s) -> Y(z) = T^2.(1+2.z_1 + z_2)/((4.J + 2.B.T + K.T.T) + (-8.J + 2.K.T.T).z_1 + (4.J - 2.B.T + K.T.T)z_2)



	//SERIAL.println("It has been " + (String)((micros() - prev_time)/1000) + "ms since the last interruption");
	//double T = 1/1000;
	double T = (double)(microSec() - prev_time)/1000000.0;
	prev_time = microSec();
	//printf("Elapsed time since last loop: %2.6f \n", T);
	
	//First things first, we check to see if we are on position mode.
	// Otherwise que will change the desired mode to position, return and restart the whole startup proccess.
	if(Mode != positionMode){
		printf("Setting position mode\n");
		Mode = positionMode;
		setMotor(1);
		setPositionMode();
		usleep(100);
		setMotor(2);
		setPositionMode();
		usleep(10000);
		return;
	}

	// The first step is to check if we are on the correct step and retrieve the torque acting on the system via the load cell.
	// Note that, contrary to the nullForce control, we DON'T need to take the static friction into account since we are controlling on position mode.erá feito por controle de posições.

    
	if((State != Startup) && (State != PDOConfiguration)){
		//Motor 1
		setMotor(1);

		//reading = scale1.read();
		reading = strain[1];

		if(reading != 0){

			contactForce = (reading - myB1)/myA1;
			contactTorque = contactForce*d;
			//printf("torque= %2.6f \n",contactTorque);
			
			// Now we apply the desired filter
				desPos = (T*T*(contactTorque + 2*lTorque1 + llTorque1) - (2*Keq1*T*T - 8*Jeq1)*lPos1 - (4*Jeq1 - 2*Beq1*T + Keq1*T*T)*llPos1)/(4*Jeq1 + 2*Beq1*T + Keq1*T*T);

				//printf("I am reading: %f. ", contactTorque);
				//printf("Which means an addition of: %f on motor 1. \n", desPos);

				//printf("lPos1=%2.6f, desPos=%2.6f \n", lPos1, desPos);
				//printf("%2.6f %2.6f %2.6f %2.6f %2.6f %2.6f || %2.6f \n", contactTorque, lTorque1, llTorque1, desPos, lPos1, llPos1, T);
				
				if(fabs(lPos1-desPos)<0.001){
					desPos=lPos1;
					//printf("Entered here.\n");
				}

				//Updates the fields
				llPos1 = lPos1;
				lPos1  = desPos;

				llTorque1 = lTorque1;
				lTorque1  = contactTorque;
				
				

				//We add the reference position that comes from elsewhere, in radians
				desPos = desPos + refPos[0];

				//The result of the filter is in radians, so we need to pass it to quadratures
				desPos = desPos*reduction_1*encoder_resolution_1/(2*M_PI); //in qc

				//now we will round the value to the closest integer and apply it to the motor
				Position = (int) desPos;
				
				if(Position > kneeMax*encoder_resolution_1*reduction_1/360){
					Position = kneeMax*encoder_resolution_1*reduction_1/360;
					//printf("Limitted here too. \n");
				}
				if(Position < kneeMin*encoder_resolution_1*reduction_1/360){
					Position = kneeMin*encoder_resolution_1*reduction_1/360;
					//printf("Limitted there too. \n");
				}
			
				//printf("I am sending motor the following: %d \n", Position);
			
				setPosition(Position);
			
			
		}
		
	}

		// --------------------------------------------

		//Motor 2
		setMotor(2);
		reading = strain[2];

		if(reading != 0){
					
			contactForce = (reading - myB2)/myA2;
			contactTorque = contactForce*d;

			// Now we apply the desired filter
			desPos = (T*T*(contactTorque + 2*lTorque2 + llTorque2) - (2*Keq2*T*T - 8*Jeq2)*lPos2 - (4*Jeq2 - 2*Beq2*T + Keq2*T*T)*llPos2)/(4*Jeq2 + 2*Beq2*T + Keq2*T*T);

			//printf("I am reading: %f.\n ", contactTorque);
			//printf("Which means an addition of: %f. on motor 2 \n", desPos);

			//printf("Torque: %2.4f, Pos: %2.4f, Elapsed time: %2.4f", contactTorque, desPos, T);
			
			/*if(fabs(lPos2-desPos)<0.003){
				desPos=lPos2;
			}*/

			//Updates the fields
			llPos2 = lPos2;
			lPos2  = desPos;

			llTorque2 = lTorque2;
			lTorque2  = contactTorque;

			//We add the reference position that comes from elsewhere
			desPos = desPos + refPos[1];

			//The result of the filter is in radians, so we need to pass it to quadratures
			desPos = desPos*reduction_2*encoder_resolution_2/(2*M_PI); //in qc

			//now we will round the value to the closest integer and apply it to the motor
			Position = (int) desPos;
			
			//printf(" || Pos qd: %d \n", Position);
			//printf("Because I have that [Keq2, Beq2, Jeq2] = [%2.1f, %2.1f, %2.1f] \n", Keq2, Beq2, Jeq2);
			
			if(Position > ankleMax*encoder_resolution_2*reduction_2/360){
				Position = ankleMax*encoder_resolution_2*reduction_2/360;
			}
			if(Position < ankleMin*encoder_resolution_2*reduction_2/360){
				Position = ankleMin*encoder_resolution_2*reduction_2/360;
			}
			
			setPosition(Position);
		}

	
}

//------------------------------------------------------------------------------------------------------------------------------------------------------------------------

// SignalVector will contain first the knee then the ankle
void getFixedLearningSignal(double *signalVector, double curTime, int micro_time, int sec_time, bool isMPosNull) { 
	
	double stepTime = 1.0*freqMult; //s
  	double increment = stepTime/50;
  	double curTimePlanned=0;
  	double curTimeRecorded=0;
  
  	int humanVectorRows    = micro_time;
  	int humanVectorColumns = sec_time;
  	int humanVectorSize=humanVectorRows*humanVectorColumns;
  	double incrementPos=(double)(humanVectorColumns/humanVectorSize); //position matrix (500*60) matrix

  	//constant inputs
  	int index = 0;
  	double d2 = 0;

  	double fractpart = 0;
  	double   intpart = 0;
  	double  auxiliar = 0;
  	
  	
  	//position matrix initialization
  	//double humanVector1[10][30];
	//double humanVector2[10][30];
	
	//static bool humanVectorFlag[10][9];

  	//position matrix
  	int indexPos=0;
  	double d2Pos=0;
  	static int i=0;
  	static int j=0;
  	static int last_knee_pos  = 0;
  	static int last_ankle_pos = 0;
  	static unsigned long long init_time;
  	static unsigned long long time_now;
  	static unsigned long long last_time;


  	double fractpartPos = 0;
  	double   intpartPos = 0;
  	double  auxiliarPos = 0;


  	double KneeRef[]  = {-8.1019, -10.3978, -13.1964, -16.5230, -20.1315,
					  -23.6102, -27.2163, -31.4015, -35.9951, -40.4231,
					  -44.2407, -47.3474, -49.6350, -50.9269, -51.2464,
					  -50.6033, -48.9702, -46.4574, -43.1611, -39.1133,
					  -34.2758, -28.3893, -21.3020, -12.9523,  -3.8636,
					    4.0458,   8.2720,   7.9736,   4.7461,   0.7923,
					   -2.6062,  -5.0429,  -6.7126,  -8.1485,  -9.4019,
					  -10.0459, -10.1897, -10.0191,  -9.4965,  -8.9710,
					   -8.6245,  -8.2277,  -7.7867,  -7.5727,  -7.6259,
					   -7.5726,  -7.1384,  -6.6962,  -6.6790,  -7.0034,
					   -7.7245};

  	double AnkleRef[] = {12.2295,  14.2226,  15.4534,  15.2750,  13.7910,
					   10.9907,   6.3048,  -1.2964, -11.3525, -21.2139,
					  -28.3748, -31.3538, -30.6020, -28.5961, -26.7254,
					  -24.7613, -22.5041, -19.8767, -17.2696, -14.8098,
					  -12.4248,  -9.8179,  -7.2482,  -5.6785,  -5.8401,
					   -6.4813,  -6.1915,  -5.7545,  -6.2317,  -7.5057,
					   -9.0055, -10.1805, -10.5268,  -9.7283,  -8.2464,
					   -6.7683,  -5.3771,  -4.1455,  -3.1957,  -2.1707,
					   -0.8538,   0.5674,   2.1877,   4.2049,   6.1380,
					    7.1774,   7.3006,   7.4248,   8.2427,   9.5599,
					   10.9609};


	
	
  	//Creating position matrices
  	if(!MFlag){//implement MFlag in parameters

		
		signalVector[0] =  position[1]*(360/(encoder_resolution_1*reduction_1));
		signalVector[1] =  position[2]*(360/(encoder_resolution_2*reduction_2));
		
		if( (i == 0) && ( j == 0)){
			printf("I got here\n");
			humanVector1[0][0]=position[1];
  			humanVector2[0][0]=position[2];
  			printf("And here");

  			last_knee_pos = position[1];
  			last_ankle_pos = position[2];
			//printf("here\n");
  			j++;
  			init_time = microSec();
  			last_time = init_time;  			
  			
		}

		else{
			//printf("here\n");

  			time_now=(microSec()-init_time);
			//printf("Time is %lld\n", time_now);
			//printf("Time matrix is %lld \n", (double)(1000000.0/micro_time)*(j + micro_time*i));
  			if(time_now>(double)(1000000.0/micro_time)*(j + micro_time*i)){
	  			humanVector1[j][i] = (double)(last_knee_pos)  + (double)(((1000000.0/micro_time)*(j + micro_time*i) - last_time)/(time_now - last_time) * (position[1] - last_knee_pos));
				humanVector2[j][i] = (double)(last_ankle_pos) + (double)(((1000000.0/micro_time)*(j + micro_time*i) - last_time)/(time_now - last_time) * (position[2] - last_ankle_pos));
				//humanVectorFlag[j][i]=true;
				//printf("hereeeeeeeeee\n");
				//printf("[j,i]=[%d,%d]   ----   time: [array] = [%f, %f]. Note that pos = %d \n",j,i,humanVector1[j][i],humanVector2[j][i], position[1]);
				if(humanVector1[j][i]>800*((encoder_resolution_1*reduction_1)/360) || humanVector1[j][i]<-800*((encoder_resolution_1*reduction_1)/360) || humanVector2[j][i]<-800*((encoder_resolution_1*reduction_1)/360) || humanVector2[j][i]>800*((encoder_resolution_1*reduction_1)/360)){
					printf("[j,i]=[%d,%d]   ----   humanVector1 [array] = [%f]  --- last knee pos : %d --- last time: %llu ---- time now : %llu . Note that pos = %d \n",j,i,humanVector1[j][i], last_knee_pos, last_time, time_now, position[1]);
					exit(-99);
				}
	  			if(++j==micro_time){
					j=0;
					i++;
					if(i==sec_time){
						//printf("Flag == true\n");
						MFlag=true;
					}
				}
	  		}

	  		last_time = time_now;
	  		last_knee_pos = position[1];
  			last_ankle_pos = position[2];

		}

  		//printf("M1|%d |%d |%d|\n",j,i,M1Pos[j][i]);
  		//printf("M2|%d |%d |%d|\n",M2Pos[j][i],j,i);
  		
  	}
 	else{
		/*i=floor(indexPos/humanVectorRows);//columns
		j=indexPos-i*humanVectorRows;// rows
		printf("i=%d,j=%d\n",i,j);*/
		if(isMPosNull == true){
			auxiliar = curTime/stepTime;
			intpart = (int)auxiliar;
			fractpart = auxiliar - intpart;
			curTimePlanned = fractpart*stepTime;

			auxiliar = curTimePlanned/increment;

			intpart = (int)auxiliar;
			fractpart = auxiliar - intpart;
			index   = intpart;
			d2      = fractpart;

			//printf(" not using human postition\n");
			signalVector[0] =  KneeRef[index]*(1-d2) +  KneeRef[index+1]*d2; //Knee
			signalVector[1] = AnkleRef[index]*(1-d2) + AnkleRef[index+1]*d2; //Ankle
		}
		else{
				auxiliarPos = curTime/humanVectorColumns;
				intpartPos = (int)auxiliarPos;
				fractpartPos = auxiliarPos - intpartPos;
				auxiliarPos = fractpartPos*humanVectorColumns*humanVectorRows;

				intpartPos = (int)auxiliarPos;
				fractpartPos = auxiliarPos - intpartPos;
				indexPos   = intpartPos;
				d2Pos      = fractpartPos;

				i=floor(indexPos/humanVectorRows);//columns
				j=indexPos-i*humanVectorRows;// rows
				printf("i=%d,j=%d\n",i,j);
				printf("using human postition\n");
				printf("humanvector= %f, j=%d, i=%d \n", humanVector1[j][i], j, i);
				
				printf("HumanVector Columns = %d and HumanVector Rows = %d \n", humanVectorColumns, humanVectorRows);
				
				printf("Also, micro_time is %d and sec_time = %d \n", micro_time, sec_time);
			
			
			if( j == humanVectorRows - 1){
				
				if( i == humanVectorColumns - 1){
					printf("Case 1: %d and %d \n", j, i);
					
					signalVector[0] =  humanVector1[j][i]*(360/(encoder_resolution_1*reduction_1))*(1-d2Pos) +  humanVector1[0][0]*(360/(encoder_resolution_1*reduction_1))*d2Pos; //Knee
					signalVector[1] =  humanVector2[j][i]*(360/(encoder_resolution_2*reduction_2))*(1-d2Pos) +  humanVector2[0][0]*(360/(encoder_resolution_2*reduction_2))*d2Pos; //Ankle

					printf("The current signal is %f and the one after is %f \n", humanVector1[j][i]*(360/(encoder_resolution_1*reduction_1)), humanVector1[0][0]*(360/(encoder_resolution_1*reduction_1)));
				}
				else{
					printf("Case 2: %d and %d \n", j, i);
					
					signalVector[0] =  humanVector1[j][i]*(360/(encoder_resolution_1*reduction_1))*(1-d2Pos) +  humanVector1[j][i+1]*(360/(encoder_resolution_1*reduction_1))*d2Pos; //Knee
					signalVector[1] =  humanVector2[j][i]*(360/(encoder_resolution_2*reduction_2))*(1-d2Pos) +  humanVector2[j][i+1]*(360/(encoder_resolution_2*reduction_2))*d2Pos; //Ankle

					printf("The current signal is %f and the one after is %f \n", humanVector1[j][i]*(360/(encoder_resolution_1*reduction_1)), humanVector1[j][i+1]*(360/(encoder_resolution_1*reduction_1)));
					
				}

			}
			else {
				
				if( i == humanVectorColumns- 1){
					printf("Case 3: %d and %d \n", j, i);
					
					signalVector[0] =  humanVector1[j][i]*(360/(encoder_resolution_1*reduction_1))*(1-d2Pos) +  humanVector1[j+1][i]*(360/(encoder_resolution_1*reduction_1))*d2Pos; //Knee
					signalVector[1] =  humanVector2[j][i]*(360/(encoder_resolution_2*reduction_2))*(1-d2Pos) +  humanVector2[j+1][i]*(360/(encoder_resolution_2*reduction_2))*d2Pos; //Ankle

					printf("The current signal is %f and the one after is %f \n", humanVector1[j][i]*(360/(encoder_resolution_1*reduction_1)), humanVector1[j+1][i]*(360/(encoder_resolution_1*reduction_1)));
				}
				else{
					printf("Case 4: %d and %d \n", j, i);
					
					signalVector[0] =  humanVector1[j][i]*(360/(encoder_resolution_1*reduction_1))*(1-d2Pos) +  humanVector1[j+1][i]*(360/(encoder_resolution_1*reduction_1))*d2Pos; //Knee
					signalVector[1] =  humanVector2[j][i]*(360/(encoder_resolution_2*reduction_2))*(1-d2Pos) +  humanVector2[j+1][i]*(360/(encoder_resolution_2*reduction_2))*d2Pos; //Ankle

					printf("The current signal is %f and the one after is %f \n", humanVector1[j][i]*(360/(encoder_resolution_1*reduction_1)), humanVector1[j+1][i]*(360/(encoder_resolution_1*reduction_1)));
				}
				
			}
  		}
	}
	
	printf("Current Learning signal : [%f, %f] in degrees at index [%d, %d] and dpos = %1.6f \n", signalVector[0], signalVector[1], j, i, d2Pos);
	//printf("Matrix[%d][%d]=%f\n", j,i,humanVector1[j][i]*(360/(encoder_resolution_1*reduction_1)));
	//printf("Finished with CPGGG: kneeOut = %f \n", kneeOut);

	
	
	if( isNan == 1 ){
		
		for(int auxI = 0; auxI < sec_time; auxI++){
			for(int auxJ = 0; auxJ < micro_time; auxJ++){
				
				//printf("The value at pos [%d, %d] = %f, and flag is %d\n", auxJ, auxI, humanVector1[auxJ][auxI]*360/(encoder_resolution_1*reduction_1), humanVectorFlag[auxJ][auxI]);
				printf("The value at pos [%d, %d] = %f\n", auxJ, auxI, humanVector1[auxJ][auxI]*360/(encoder_resolution_1*reduction_1));

			}
		}
	}

}

/************************/
/****** CPG Update ******/
/****** No Learning *****/
/************************/
// Calcula as derivadas da posição X e Y do oscilador e o ângulo theta.
// Retorna como resposta a a saída do oscilador o alpha*x
// O array params contém, em ordem, [lastx, lasty, lastdx, lastdy, omega, domega, phi, dphi, alpha, dalpha, theta0, omega0, gamma, mu, tau, eps, eta, FT, ST, gammaFeed, facc]
double cpgUpdateNoLearning(double *params, double dT, double Error, int isZero, int isTrueZero){
	int signX = 1;

	double lastX     = params[0];
	double lastY     = params[1];
	double lastdX    = params[2];
	double lastdY    = params[3];
	double omega     = params[4];
	double phi       = params[6];
	double alpha     = params[8];
	double theta0    = params[10];
	double omega0    = params[11];
	double gamma     = params[12];
	double mu        = params[13];
	double tau       = params[14];
	double eps       = params[15];
	double FT        = params[17];
	double ST        = params[18];
	double gammaFeed = params[19];
	double facc      = params[20];

	double curX = lastX + dT*lastdX;
	double curY = lastY + dT*lastdY;

	if(curX > 0){
		signX = 1;
	}
	else{
		if(curX < 0){
			signX = -1;
		}
		else{
			signX = 0;
		}
	}

	double r = sqrt(curX*curX + curY*curY);
	double theta = signX*acos(-curY/r);

	if(isTrueZero == 1){
		theta0 = theta;
		omega0 = omega;

		params[10] = theta0;
		params[11] = omega0;
	}

	double curdX = (gamma*(mu-r*r)*curX - omega*(1+facc*FT)*curY + eps*Error + tau*sin(theta-phi) + gammaFeed*(curX/r))*(1-ST);
	double curdY = (gamma*(mu-r*r)*curY + omega*(1+facc*FT)*curX +  gammaFeed*(curY/r))*(1-ST);

	//params = [lastx, lasty, lastdx, lastdy, omega, domega, phi, dphi, alpha, dalpha, theta0, omega0, gamma, mu, tau, eps, eta, FT, ST, gammaFeed, facc]
	params[0] = curX;
	params[1] = curY;
	params[2] = curdX;
	params[3] = curdY;

	if(isZero == 1){
		params[10] = theta;
		params[11] = omega;
	}

	//Output of this oscillator
	double Resp = alpha*curX;

	return(Resp);
  
}

//--------------------------------------------------------------------------------------------------------------------------------------------------------------------

/************************/
/****** CPG Update ******/
/***** With Learning ****/
/************************/
// Calcula as derivadas da posição X e Y do oscilador e o ângulo theta. Calcula também as derivadas de omega, phi e alpha. Não usa feedback, apenas modulação de fase.
// Retorna como resposta a a saída do oscilador o alpha*x
// O array params contém, em ordem, [lastx, lasty, lastdx, lastdy, omega, domega, phi, dphi, alpha, dalpha, theta0, omega0, gamma, mu, tau, eps, eta, FT, ST, gammaFeed, facc]
double cpgUpdateLearning(double *params, double dT, double Error, int isZero, int isTrueZero){
	int signX = 1;

	double lastX     = params[0];
	double lastY     = params[1];
	double lastdX    = params[2];
	double lastdY    = params[3];
	double omega     = params[4];
	double domega    = params[5];
	double phi       = params[6];
	double dphi      = params[7];
	double alpha     = params[8];
	double dalpha    = params[9];
	double theta0    = params[10];
	double omega0    = params[11];
	double gamma     = params[12];
	double mu        = params[13];
	double tau       = params[14];
	double eps       = params[15];
	double eta       = params[16];
	double FT        = params[17];
	double ST        = params[18];
	double gammaFeed = params[19];
	double facc      = params[20];

	double curX      = lastX + dT*lastdX;
	double curY      = lastY + dT*lastdY;
	double curomega  = omega + dT*domega;
	double curphi    = phi   + dT*dphi;
	double curalpha  = alpha + dT*dalpha;

	if(curX > 0){
		signX = 1;
	}
	else{
		if(curX < 0){
			signX = -1;
		}
		else{
			signX = 0;
		}
	}

	double r = sqrt(curX*curX + curY*curY);
	double theta = signX*acos(-curY/r);

	if(isTrueZero == 1){
		theta0 = theta;
		omega0 = curomega;

		params[10] = theta0;
		params[11] = curomega;
	}

	double curdX     = (gamma*(mu-r*r)*curX - curomega*(1+facc*FT)*curY + eps*Error + tau*sin(theta-curphi))*(1-ST);
	double curdY     = (gamma*(mu-r*r)*curY + curomega*(1+facc*FT)*curX)*(1-ST);
	double curdomega = -eps*Error*(curY/r);
	double curdphi   = sin((curomega/omega0)*theta0 - theta - curphi);
	double curdalpha = eta*curX*Error;

	//params = [lastx, lasty, lastdx, lastdy, omega, domega, phi, dphi, alpha, dalpha, theta0, omega0, gamma, mu, tau, eps, eta, FT, ST, gammaFeed, facc]
	params[0]  = curX;
	params[1]  = curY;
	params[2]  = curdX;
	params[3]  = curdY;
	params[4]  = curomega;
	params[5]  = curdomega;
	params[6]  = curphi;
	params[7]  = curdphi;
	params[8]  = curalpha;
	params[9]  = curdalpha;

	if(isZero == 1){
		params[10] = theta;
		params[11] = curomega;
	}

	//Output of this oscillator
	double Resp = alpha*curX;

	return(Resp);

}

//------------------------------------------------------------------------------------------------------------------------------------------------

/************************/
/***** CPG Control ******/
/************************/
void cpgControl(int micro_time, int sec_time, bool isMPosNull){
	//First things first, we check to see if we are on position mode.
	// Otherwise que will change the desired mode to position, return and restart the whole startup proccess.
	if((Mode != positionMode) && (MFlag == true)){
		Mode = positionMode;
		setMotor(1);
		setPositionMode();
		usleep(100);
		setMotor(2);
		setPositionMode();
		printf("Setting position mode\n");
		usleep(10000);
		return;
	}

	//We are not subtracting the average of the learning signal before learning and adding it afterwards. Instead we have an extra oscillator to control it.
	//We just need to make sure that oscillator 1 will not converge to frequency 0 or omega 0 will be 0.

	static int learning = 1;		//Weather or not we use the brain oscillator and error signal.
	//Note that not using the error signal will cause a drift on the signal due to integration errors.
	static int Initializing = 1;	//Needs to be set to 1 to set the initial values of all oscillators.
	static long long prev_time = 0;
	static long long init_time = 0;
	static double dT = 0.0;
	static double Time = 0.0;
	static double ErrorKnee  = 0.0;
	static double ErrorAnkle = 0.0;
	static int humanOnLoop = 0;
	
	if (State == hybridCPGControl){
			humanOnLoop = 1;
	}
	
	//If case 17 : 1 min torque, 1 min torque +learning Pure CPG, 9 minutes hybrid 
	
	if (State == PureHybridCPGControl){
		
		if(MFlag==true){
			humanOnLoop = 1;
		}
	}
		
	static double curAngle[2];

	/************ Spine ************/
	//Knee
	static double params00[21];
	static double params01[21];
	static double params02[21];
	static double params03[21];

	//Ankle
	static double params10[21];
	static double params11[21];
	static double params12[21];
	static double params13[21];
	static double params14[21];

	/************ Brain ************/
	//Knee
	static double params00_brain[21];
	static double params01_brain[21];
	static double params02_brain[21];
	static double params03_brain[21];

	//Ankle
	static double params10_brain[21];
	static double params11_brain[21];
	static double params12_brain[21];
	static double params13_brain[21];
	static double params14_brain[21];

	//Auxiliary output variables
	double out1 = 0.0;
	double out2 = 0.0;
	double out3 = 0.0;
	double out4 = 0.0;
	double out5 = 0.0;

	//for each oscillator we will have: params = [lastx, lasty, lastdx, lastdy, omega, domega, phi, dphi, alpha, dalpha, theta0, omega0, gamma, mu, tau, eps, eta, FT, ST, gammaFeed, facc]

	//We will use 4 different oscillators for the knee joint and 4 for the ankle joint.
	if(Initializing){
		//modify these parameters based on the identified intention.
		//knee: We force the initial omegas to be all multiple of the fundamental, 0 oscillator
		// ATENTION: The output is given in degrees!!!!! It is passed to radians outside of this function.
		//X
		params00[0] = -0.0102;
		params01[0] =  1.0433;
		params02[0] =  0.8088;
		params03[0] = -1.0000;

		//Y
		params00[1] =  1.0268;
		params01[1] = -0.2487;
		params02[1] = -1.0292;
		params03[1] =  0.0000;

		//dX
		params00[2] = 0.0;
		params01[2] = 0.0;
		params02[2] = 0.0;
		params03[2] = 0.0;

		//dY
		params00[3] = 0.0;
		params01[3] = 0.0;
		params02[3] = 0.0;
		params03[3] = 0.0;

		//omega
		params00[4] = 6.0453/freqMult;
		params01[4] = 2*params00[4]/freqMult;
		params02[4] = 4*params00[4]/freqMult;
		params03[4] = 0.0000/freqMult;

		//domega
		params00[5] = 0.0;
		params01[5] = 0.0;
		params02[5] = 0.0;
		params03[5] = 0.0;

		//phi
		params00[6] = 0.0000;
		params01[6] = 5.0643;
		params02[6] = 5.9206;
		params03[6] = 1.5708;

		//dphi
		params00[7] = 0.0;
		params01[7] = 0.0;
		params02[7] = 0.0;
		params03[7] = 0.0;

		//alpha
		params00[8] = 18.8379;
		params01[8] = 12.6452;
		params02[8] = 01.6107;
		params03[8] = 18.0113;

		//dalpha
		params00[9] = 0.0;
		params01[9] = 0.0;
		params02[9] = 0.0;
		params03[9] = 0.0;

		//This is wrong. Theta0 needs to be calculated at the beginning of a new step of the algorithm. So it doesn't really matter the value at which we iniate it.
		//The isZero flag was added to the update function.
		/*//calculates theta0.
		if(params00[0] > 0){
			sign = 1;
		}
		else{
			if(params00[0] < 0){
				sign = -1;
			}
			else{
				sign = 0;
			}
		}

		theta0 = sign*acos(-params00[1]/sqrt(params00[0]*params00[0] + params00[1]*params00[1]));

		//theta0
		params00[10] = theta0;
		params01[10] = theta0;
		params02[10] = theta0;
		params03[10] = theta0;*/

		//Read disclaimer above the commented out section just before this
		//theta0
		params00[10] = 0.0;
		params01[10] = 0.0;
		params02[10] = 0.0;
		params03[10] = 0.0;

		//omega0
		params00[11] = 0.0;
		params01[11] = 0.0;
		params02[11] = 0.0;
		params03[11] = 0.0;

		//gamma
		//params00[12] = 8.0;
		//params01[12] = 8.0;
		//params02[12] = 8.0;
		//params03[12] = 8.0;
		
		params00[12] = 2.0;
		params01[12] = 2.0;
		params02[12] = 2.0;
		params03[12] = 2.0;

		//mu
		params00[13] = 1.0;
		params01[13] = 1.0;
		params02[13] = 1.0;
		params03[13] = 1.0;
		
		//params00[13] = 0.25;
		//params01[13] = 0.25;
		//params02[13] = 0.25;
		//params03[13] = 0.25;

		//tau
		params00[14] = 0.05;
		params01[14] = 0.05;
		params02[14] = 0.05;
		params03[14] = 0.05;

		//eps
		params00[15] = 0.3;
		params01[15] = 0.3;
		params02[15] = 0.3;
		params03[15] = 0.3;

		//eta
		params00[16] = 0.1;
		params01[16] = 0.1;
		params02[16] = 0.1;
		params03[16] = 0.1;

		//FT
		params00[17] = 0.0;
		params01[17] = 0.0;
		params02[17] = 0.0;
		params03[17] = 0.0;

		//ST
		params00[18] = 0.0;
		params01[18] = 0.0;
		params02[18] = 0.0;
		params03[18] = 0.0;

		//gammaFeed
		params00[19] = 0.0;
		params01[19] = 0.0;
		params02[19] = 0.0;
		params03[19] = 0.0;

		//facc
		params00[20] = 1.0;
		params01[20] = 1.0;
		params02[20] = 1.0;
		params03[20] = 1.0;

		//Brain is initialized with the exact same parameters
		for(int i = 0; i < 21; i++){
			params00_brain[i] = params00[i];
			params01_brain[i] = params01[i];
			params02_brain[i] = params02[i];
			params03_brain[i] = params03[i];
		}
		//---------------------------------------------------------------------------------------------------------------------------------------------------//

		// ankle: We force the initial omegas to be all multiple of the fundamental, 0 oscillator
		// ATENTION: The output is given in degrees!!!!! It is passed to radians outside this function.
		//X
		params10[0] =  0.8374;
		params11[0] =  1.0656;
		params12[0] = -0.0442;
		params13[0] = -1.0000;
		params14[0] = -0.8689;

		//Y
		params10[1] =  0.5810;
		params11[1] = -0.1594;
		params12[1] = -1.1854;
		params13[1] =  0.0000;
		params14[1] = -0.9998;

		//dX
		params10[2] = 0.0;
		params11[2] = 0.0;
		params12[2] = 0.0;
		params13[2] = 0.0;
		params14[2] = 0.0;

		//dY
		params10[3] = 0.0;
		params11[3] = 0.0;
		params12[3] = 0.0;
		params13[3] = 0.0;
		params14[3] = 0.0;

		//omega
		params10[4] = params00[4]/freqMult;
		params11[4] = params10[4]*2/freqMult;
		params12[4] = params10[4]*3/freqMult;
		params13[4] = 0.0/freqMult;
		params14[4] = params10[4]*4/freqMult;

		//domega
		params10[5] = 0.0;
		params11[5] = 0.0;
		params12[5] = 0.0;
		params13[5] = 0.0;
		params14[5] = 0.0;

		//phi
		params10[6] = 0.9422;
		params11[6] = 2.9871;
		params12[6] = 0.4527;
		params13[6] = 1.5708;
		params14[6] = 3.6577;

		//dphi
		params10[7] = 0.0;
		params11[7] = 0.0;
		params12[7] = 0.0;
		params13[7] = 0.0;
		params14[7] = 0.0;

		//alpha
		params10[8] = 12.5894;
		params11[8] = 09.3477;
		params12[8] = 04.5956;
		params13[8] = 06.1386;
		params14[8] = 01.5825;

		//dalpha
		params10[9] = 0.0;
		params11[9] = 0.0;
		params12[9] = 0.0;
		params13[9] = 0.0;
		params14[9] = 0.0;

		//This is wrong. Theta0 needs to be calculated at the beginning of a new step of the algorithm. So it doesn't really matter the value at which we iniate it.
		//The isZero flag was added to the update function.
		/*//calculates theta0.
		if(params10[0] > 0){
			sign = 1;
		}
		else{
			if(params10[0] < 0){
				sign = -1;
			}
			else{
				sign = 0;
			}
		}

		theta0 = sign*acos(-params10[1]/sqrt(params10[0]*params10[0] + params10[1]*params10[1]));

		//theta0
		params00[10] = theta0;
		params01[10] = theta0;
		params02[10] = theta0;
		params03[10] = theta0;*/

		//Read disclaimer above the commented out section just before this
		//theta0
		params00[10] = 0.0;
		params01[10] = 0.0;
		params02[10] = 0.0;
		params03[10] = 0.0;
		params14[10] = 0.0;

		//omega0
		params00[11] = 0.0;
		params01[11] = 0.0;
		params02[11] = 0.0;
		params03[11] = 0.0;
		params14[11] = 0.0;

		//gamma
		//params10[12] = 8.0;
		//params11[12] = 8.0;
		//params12[12] = 8.0;
		//params13[12] = 8.0;
		//params14[12] = 8.0;
		
		params10[12] = 2.0;
		params11[12] = 2.0;
		params12[12] = 2.0;
		params13[12] = 2.0;
		params14[12] = 2.0;

		//mu
		//params10[13] = 1.0;
		//params11[13] = 1.0;
		//params12[13] = 1.0;
		//params13[13] = 1.0;
		//params14[13] = 1.0;
		
		params10[13] = 0.25;
		params11[13] = 0.25;
		params12[13] = 0.25;
		params13[13] = 0.25;
		params14[13] = 0.25;

		//tau
		params10[14] = 0.05;
		params11[14] = 0.05;
		params12[14] = 0.05;
		params13[14] = 0.05;
		params14[14] = 0.05;

		//eps
		params10[15] = 0.3;
		params11[15] = 0.3;
		params12[15] = 0.3;
		params13[15] = 0.3;
		params14[15] = 0.3;

		//eta
		params10[16] = 0.1;
		params11[16] = 0.1;
		params12[16] = 0.1;
		params13[16] = 0.1;
		params14[16] = 0.1;

		//FT
		params10[17] = 0.0;
		params11[17] = 0.0;
		params12[17] = 0.0;
		params13[17] = 0.0;
		params14[17] = 0.0;

		//ST
		params10[18] = 0.0;
		params11[18] = 0.0;
		params12[18] = 0.0;
		params13[18] = 0.0;
		params14[18] = 0.0;

		//gammaFeed
		params10[19] = 0.0;
		params11[19] = 0.0;
		params12[19] = 0.0;
		params13[19] = 0.0;
		params14[19] = 0.0;

		//facc
		params10[20] = 1.0;
		params11[20] = 1.0;
		params12[20] = 1.0;
		params13[20] = 1.0;
		params14[20] = 1.0;

		//Brain is initialized with the exact same parameters
		for(int i = 0; i < 21; i++){
			params10_brain[i] = params10[i];
			params11_brain[i] = params11[i];
			params12_brain[i] = params12[i];
			params13_brain[i] = params13[i];
			params14_brain[i] = params14[i];
		}
		Initializing = 0;
		prev_time = microSec();
		init_time = microSec();
	}

	dT = (double)(microSec() - prev_time)/1000000.0;
	prev_time = microSec();
	//printf("Current Time is: %lf  |  ", dT);

	//Calculate error.
	//Error is initialized at zero so if we are not trying to learn anything and rather limiting ourselves to reproducing a signal, we don't need to worry with it.
	//That is why it is only calculated inside this loop.
	if(learning){
		if(humanOnLoop == 1){
			curAngle[0] = 360*position[1]/(encoder_resolution_1*reduction_1);
			curAngle[1] = 360*position[2]/(encoder_resolution_2*reduction_2);
		}
		else{
			Time = (double)((microSec() - init_time)/1000000.0);
			getFixedLearningSignal(curAngle, Time, micro_time, sec_time, isMPosNull);
		}
		
		
		if(curAngle[0] > kneeMax){
			curAngle[0] = kneeMax;
		}
		if(curAngle[0] < kneeMin){
			curAngle[0] = kneeMin;
		}
		if(curAngle[1] > ankleMax){
			curAngle[1] = ankleMax;
		}
		if(curAngle[1] < ankleMin){
			curAngle[1] = ankleMin;
		}
		
		ErrorKnee  = curAngle[0] - kneeOut;
		ErrorAnkle = curAngle[1] - ankleOut;
		curKnee = curAngle[0];
		
		printf("I have that: %f, %f, %f \n", curAngle[0], kneeOut, ErrorKnee);


		//We need to begin with the "brain" CPGs as they are the ones that learn the new needed parameters for the current iteration.
		//We begin by calculating theta0 to pass it to the CPGs of the same structure

		//Knee "Brain"
		//WRONG! Read commented out section on iniatilizing for reason.
		/*//Calculates theta0
		if(params00_brain[0] > 0){
			sign = 1;
		}
		else{
			if(params00_brain[0] < 0){
				sign = -1;
			}
			else{
				sign = 0;
			}
		}

		theta0 = sign*acos(-params00_brain[1]/sqrt(params00_brain[0]*params00_brain[0] + params00_brain[1]*params00_brain[1]));*/

		//updates the values. We don't get the output as only the parameters are of interest.
		//The first cpg has the isZero flag and outputs the current theta0 and omega0 for all others
		cpgUpdateLearning(params00_brain, dT, ErrorKnee, 1, 1);

		//updates theta0
		params01_brain[10] = params00_brain[10];
		params02_brain[10] = params00_brain[10];
		params03_brain[10] = params00_brain[10];
		
		//updates omega0
		params01_brain[11] = params00_brain[11];
		params02_brain[11] = params00_brain[11];
		params03_brain[11] = params00_brain[11];

		cpgUpdateLearning(params01_brain, dT, ErrorKnee, 0, 0);
		cpgUpdateLearning(params02_brain, dT, ErrorKnee, 0, 0);
		cpgUpdateLearning(params03_brain, dT, ErrorKnee, 0, 0);

		//Updates the spine parameters omega, phi and alpha. 

		//params = [lastx, lasty, lastdx, lastdy, omega, domega, phi, dphi, alpha, dalpha, theta0, omega0, gamma, mu, tau, eps, eta, FT, ST, gammaFeed, facc]

		//Update omega
		params00[4] = params00_brain[4];
		params01[4] = params01_brain[4];
		params02[4] = params02_brain[4];
		params03[4] = params03_brain[4];

		//Update phi
		params00[6] = params00_brain[6];
		params01[6] = params01_brain[6];
		params02[6] = params02_brain[6];
		params03[6] = params03_brain[6];

		//Update alpha
		params00[8] = params00_brain[8];
		params01[8] = params01_brain[8];
		params02[8] = params02_brain[8];
		params03[8] = params03_brain[8];

		//--------------------------------------------------

		//Ankle "Brain"
		//WRONG! Read comented out section on initializing for reason
		/*//Calculates theta0
		if(params10_brain[0] > 0){
			sign = 1;
		}
		else{
			if(params10_brain[0] < 0){
				sign = -1;
			}
			else{
				sign = 0;
			}
		}

		theta0 = sign*acos(-params10_brain[1]/sqrt(params10_brain[0]*params10_brain[0] + params10_brain[1]*params10_brain[1]));*/

		//updates the values. We don't get the output as only the parameters are of interest.
		//The first cpg has the isZero flag and outputs the current theta0 and omega0 for all others

		//We need to update theta0 of the ankle. Since it is lower in the hierarchy compared to the knee, we use the knee theta0 for the ankle theta0.
		params10_brain[10] = params00_brain[10];

		//Same for omega0
		params10_brain[11] = params00_brain[11];

		//Then we calculate everything for the oscillator 0 of the ankle using thetha0 of the knee.
		//However, now the fields Theta0 and omega0 will be updated with this theta0 and omega0 for the others to use.
		cpgUpdateLearning(params10_brain, dT, ErrorAnkle, 1, 0);

		//updates theta0
		params11_brain[10] = params10_brain[10];
		params12_brain[10] = params10_brain[10];
		params13_brain[10] = params10_brain[10];
		params14_brain[10] = params10_brain[10];

		//updates omega0
		params11_brain[11] = params10_brain[11];
		params12_brain[11] = params10_brain[11];
		params13_brain[11] = params10_brain[11];
		params14_brain[11] = params10_brain[11];

		cpgUpdateLearning(params11_brain, dT, ErrorAnkle, 0, 0);
		cpgUpdateLearning(params12_brain, dT, ErrorAnkle, 0, 0);
		cpgUpdateLearning(params13_brain, dT, ErrorAnkle, 0, 0);
		cpgUpdateLearning(params14_brain, dT, ErrorAnkle, 0, 0);

		//Updates the spine parameters omega, phi and alpha.

		//params = [lastx, lasty, lastdx, lastdy, omega, domega, phi, dphi, alpha, dalpha, theta0, omega0, gamma, mu, tau, eps, eta, FT, ST, gammaFeed, facc]

		//Update omega
		params10[4] = params10_brain[4];
		params11[4] = params11_brain[4];
		params12[4] = params12_brain[4];
		params13[4] = params13_brain[4];
		params14[4] = params14_brain[4];

		//Update phi
		params10[6] = params10_brain[6];
		params11[6] = params11_brain[6];
		params12[6] = params12_brain[6];
		params13[6] = params13_brain[6];
		params14[6] = params14_brain[6];

		//Update alpha
		params10[8] = params10_brain[8];
		params11[8] = params11_brain[8];
		params12[8] = params12_brain[8];
		params13[8] = params13_brain[8];
		params14[8] = params14_brain[8];


	}
	//End of learning. Now we will simply use these values to compute the spine values which dictate the CPG output.

	//Knee
	out1 = cpgUpdateNoLearning(params00, dT, ErrorKnee, 1, 1);
	out2 = cpgUpdateNoLearning(params01, dT, ErrorKnee, 0, 0);
	out3 = cpgUpdateNoLearning(params02, dT, ErrorKnee, 0, 0);
	out4 = cpgUpdateNoLearning(params03, dT, ErrorKnee, 0, 0);

	kneeOut = (out1 + out2 + out3 + out4);

	printf("Finished with CPG: kneeOut = %f \n", kneeOut);

	//Ankle
	out1 = cpgUpdateNoLearning(params10, dT, ErrorAnkle, 1, 0);
	out2 = cpgUpdateNoLearning(params11, dT, ErrorAnkle, 0, 0);
	out3 = cpgUpdateNoLearning(params12, dT, ErrorAnkle, 0, 0);
	out4 = cpgUpdateNoLearning(params13, dT, ErrorAnkle, 0, 0);
	out5 = cpgUpdateNoLearning(params14, dT, ErrorAnkle, 0, 0);

	ankleOut = (out1 + out2 + out3 + out4 + out5);

	//Checks for the safety limits //kneeout in degrees
	if(kneeOut > kneeMax){
		kneeOut = kneeMax;
	}
	if(kneeOut < kneeMin){
		kneeOut = kneeMin;
	}
	if(ankleOut > ankleMax){
		ankleOut = ankleMax;
	}
	if(ankleOut < ankleMin){
		ankleOut = ankleMin;
	}

	if( isnan(kneeOut) || isnan(ankleOut) ){

		isNan = 1;

		if(learning){
			if(humanOnLoop == 0){
			Time = (double)((microSec() - init_time)/1000000.0);
			getFixedLearningSignal(curAngle, Time, micro_time, sec_time, isMPosNull);
		}
		}

		exit(-99);
	}

}

//------------------------------------------------------------------------------------------------------------------------------------------------

/************************************************ BIPO FUNCTIONS ************************************************/

/************************/
/***** CPG Control ******/
/************************/

//void cpgControl(int us_disered_time, int us_current_time, bool swingLeg){

