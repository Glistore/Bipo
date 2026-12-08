//#ifndef EPOS_CAN3_2_H
//#define EPOS_CAN3_2_H
#include <stdbool.h>
/****
* EPOS Adress (machanically setted)
* There are 8 switches, only two are being used:
* 1 = 601#
* 2 = 602#
* note that you can use 2^8 different EPOS adresses. Check the adresses on EPOS manual
*/

// Define States
#define Startup               1
#define PDOConfiguration      2
#define Operational           3
#define followUpControl       4
#define AdmittanceControl      5
#define pureCPGControl        6
#define hybridCPGControl      7
#define GoHome                8
#define SetPreOperational     9
#define SetOperational        10
#define Testing               11
#define VariableAdmittance    15
#define PureHybridCPGControl  17

#define positionMode 'p'
#define velocityMode 'v'
#define  currentMode 'c'

bool MFlag; //Never touch
bool startingMotor; // Never touch

bool isMPosNull; //True = predefined trajectory; False = learning

static double freqMult;
double curKnee;

int State;
extern int desiredState;

extern unsigned char* slaveAdress;
//{0, initM1, initM2}
extern int strain[6];
int position[6];
int velocity[6];
int current[6];
extern int encoder;

// ***************************
// EPOS2 CANOpen Communication
// ***************************  // Data comes with Lowest Bit First

// Statemachine
unsigned char *set_preoperational;
unsigned char *set_operational;
unsigned char *enable_epos;
unsigned char *disable_epos;

// PDO Configuration
unsigned char *pdo_sync;

//Motor 601, 602
unsigned char *pdo_actual_position_1[6];
unsigned char *pdo_actual_position_2[6];

unsigned char *pdo_actual_velocity_1[6];
unsigned char *pdo_actual_velocity_2[6];


unsigned char *pdo_actual_current_1;
unsigned char *pdo_actual_current_2;
unsigned char *pdo_actual_current_3;
unsigned char *pdo_actual_current_4;
unsigned char *pdo_actual_current_5;

// *****************
// Object Writing
// *****************

// // Objects [Index(LSB), Index(MSB), Sub-Index]
// unsigned char modes_of_operation[8] = {0x60, 0x60, 0x00};
// unsigned char set_homing_method[8] = {0x98, 0x60, 0x00};
// unsigned char controlword[8] = {0x40, 0x60, 0x00};
// unsigned char position_setting_value[8] = {0x00, 0x62, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00};

// Parameters
unsigned char *set_max_following_error;
unsigned char *set_max_acceleration; // 0x1388  0d5000
/***
 *  max_velocity = "227F6000f4010000"; // 500  ( 0x01f4 ) rpm
 *  max_velocity = "227F6000D0070000"; // 2000 ( 0x07d0 )
 *  max_velocity = "227F6000a00f0000"; // 4000 ( 0x0fa0 )
 *  max_velocity = "227F6000640f0000"; // 3940 ( 0x0f64 ) = velMax M2 igual a velMax M1 (13.8/5.75 = 2.4) ;;  9450 /2.4 = 3940 =
 *  max_velocity = "227F6000ea240000"; // 9450 ( 0x24ea ) = velMax sem reducao
*/
//{"0", motor1, motor2, ... }
unsigned char *set_max_profile_velocity[6];

/*** 0x607D = min/max index pag 61 // 0x01/02 subindex
unsigned char *set_min_position_limit = "227D6001206CFBFF"; //-300000qc = 0xFFFB6C2
unsigned char *set_max_position_limit = "227D6002E0930400"; // 300000qc = 0x000493E0
*/

unsigned char *set_min_position_limit; //-2000000qc=0xFFE17B7F
unsigned char *set_max_position_limit; // 2000000qc= 0x001E8480

// Commanding
unsigned char *setpoint_position; //Refazer um moveTo usando isso?
unsigned char *setpoint_current ;//{0x22, 0x30, 0x20, 0x00, 0, 0, 0, 0} 0x30, 0x20,

// *****************
// Object Reading
// *****************

// Actual Values
unsigned char *get_actual_position;
unsigned char *get_actual_velocity;
unsigned char *get_actual_current;
//to read the right current
unsigned char *get_demand_current; //{0x40, 0x31, 0x20, 0, 0, 0, 0, 0};
unsigned char *get_load_cell_reading ;

// ------------------------------------------------------------------------- //
// --------------------------- System Variables ---------------------------- //
// ------------------------------------------------------------------------- //

float encoder_resolution;
float reduction;

float encoder_resolution_1;
float reduction_1;

float encoder_resolution_2;
float reduction_2;

char Mode;

// ------------------------------------------------------------------------- //
// --------------------------- System Parameters --------------------------- //
// ------------------------------------------------------------------------- //

//Load cell 1
const int LOADCELL_DOUT_PIN_1;
const int LOADCELL_SCK_PIN_1;

//HX711 scale1;
long reading;

// LoadCell Calibration
// [[loadcell_data_double = A*(force) + B]]
double myB1; //8388607 //61510
double myA1; //59385   //57499

//Load cell 2
const int LOADCELL_DOUT_PIN_2;
const int LOADCELL_SCK_PIN_2;

//HX711 scale2;

// LoadCell Calibration
// [[loadcell_data_double = A*(force) + B]]
double myB2; //8388607 //61510
double myA2; //59385   //57499

// Mechanic parameters
float d; ////distancia entre os centros dos aros da celula de carga=10,5cm
double contactForce;
double contactTorque;

//Position matrix
int micro_time;
int sec_time;


//Motor torque parameters
double minCurrent; //mA
double torqueConst;//70.5/1000; //Nm/A

// CPG outputs
double kneeOut;
double ankleOut;

double kneeMax;
double kneeMin;
double ankleMax;
double ankleMin;

// ------------------------------------------------------------------------- //
// ------------------------------- Functions ------------------------------- //
// ------------------------------------------------------------------------- //

void creatMatrices();

/*
* Set slaveAdress for a given motor number
*/
extern void setMotor(int motor);

/*
returns the motor number for the current slaveAdress
*/

int getMotor();

int canSend(char* code);
void buildMsg(unsigned char **data, unsigned char **msg);
void buildMsgPeriferals(unsigned char **data, unsigned char **msg, unsigned char* periferalAddress);
void doStart(int motor);
void PDOconfig(int motor);

void setPositionMode();
void setVelocityMode();
void setCurrentMode();

void setVelocity(unsigned int velocity);
void setCurrent(unsigned int current);
void setPosition(unsigned int angled);

void deCode(struct can_frame frame, int motor);

unsigned long long microSec();
//void startHX711();
void torqueControl();
void admittanceControl(double *refPos, double GFlag);
void getFixedLearningSignal(double *signalVector, double curTime, int micro_time, int sec_time, bool isMPosNull);
double cpgUpdateNoLearning(double *params, double dT, double Error, int isZero, int isTrueZero);
double cpgUpdateLearning(double *params, double dT, double Error, int isZero, int isTrueZero);
void cpgControl(int micro_time, int sec_time, bool isMPosNull);

//#endif /* CAN_H */
