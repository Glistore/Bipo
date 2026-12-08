#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#include <linux/can/raw.h>

#include "track_v1.h"
#include "EPOS_CAN1_0.h"
#include "utils1_0.h"

/*
Set different tracks based on LookUpTable, file or setted values
*/

static volatile int x=0;
//static volatile int ScaleLT;
//static volatile int OffsetLT;
static volatile int mode = 0;

float LookUpTable_Knee[100]=
{
07.8220852, 09.0222247,  10.4282276, 11.9831529,  13.80088253, 15.5923316,  17.1954377,  18.991267,  20.6118933,  21.8821140,
22.7143276, 22.9771318,  22.9333311, 22.5172243,  21.92591477, 21.0718008,  20.2614876,  19.560676,  18.8160641,  18.2247545,
17.7429466, 17.1954377,  16.6479288, 16.2099217,  15.70621354, 15.2244057,  14.6987971,  14.238889,  13.8446832,  13.5161779,
13.2752739, 13.2752739,  13.6256796, 14.1731885,  15.00540213, 16.2099217,  17.7210463,  19.350432,  21.0849410,  23.1085340,
25.1452671, 27.0834487,  29.2515839, 31.3605883,  33.05129583, 35.0135677,  36.8006368,  38.909641,  41.0580661,  43.2130612,
45.4687979, 47.0565737,  48.8633531, 51.0971895,  52.83169776, 54.9516522,  56.7036807,  58.685663,  60.6566951,  62.5291755,
64.3688055, 65.9894319,  66.9530475, 67.0625493,  66.47123975, 65.2229194,  63.4752709,  61.707912,  59.9011328,  57.8972502,
56.0904708, 54.3384422,  52.3455098, 50.7467838,  48.81955246, 46.6295168,  44.4219608,  42.402748,  40.2346127,  38.2526304,
36.1699065, 33.9711108,  31.8730566, 28.9953498,  26.86663518, 25.1671675,  23.2399361,  21.190062,  19.3964236,  17.3049395,
15.0930035, 13.2533736,  11.3151920, 09.2587486,  07.47167952, 06.4423627,  06.2890602,  06.880369,  07.8001848,  07.8184866,
};

int LookUpTable_Sine[100]=
{
0x800,0x881,0x901,0x980,0x9fd, 0xa79,0xaf2,0xb68,0xbdb, 0xc49,
0xcb4,0xd19,0xd7a,0xdd5,0xe2a, 0xe79,0xec1,0xf03,0xf3d, 0xf70,
0xf9c,0xfc0,0xfdc,0xff0,0xffc,0x1000,0xffc,0xff0,0xfdc, 0xfc0,
0xf9c,0xf70,0xf3d,0xf03,0xec1, 0xe79,0xe2a,0xdd5,0xd7a, 0xd19,
0xcb4,0xc49,0xbdb,0xb68,0xaf2, 0xa79,0x9fd,0x980,0x901, 0x881,
0x800,0x77f,0x6ff,0x680,0x603, 0x587,0x50e,0x498,0x425, 0x3b7,
0x34c,0x2e7,0x286,0x22b,0x1d6, 0x187,0x13f, 0xfd, 0xc3,  0x90,
0x64,  0x40, 0x24, 0x10,  0x4,   0x1,  0x4, 0x10, 0x24,  0x40,
0x64,  0x90, 0xc3, 0xfd,0x13f, 0x187,0x1d6,0x22b,0x286, 0x2e7,
0x34c,0x3b7,0x425,0x498,0x50e, 0x587,0x603,0x680,0x6ff, 0x77f
};

int sinTable(int ScaleLT, int OffsetLT){
    int position=0;
	x = x+1;
	if(x>=100) x=0;
    position = LookUpTable_Sine[x];
    position = (position*ScaleLT)+OffsetLT;

    return position;
}

void goTo(){
	int error = 5;
	setVelocity(2); // 4000 rpm
	//printf("\nmove %d pos %d\n", moveTo[1], position[1]);
	//printf("move %d pos %d\n", moveTo[2], position[2]);
	if(position[1] == moveTo[1] && position[2] == moveTo[2]){
		printf("\n Escolha a posição do motor 1:\n");
		scanf("%d", &moveTo[1]);
		printf("\n Escolha a posição do motor 2:\n");
		scanf("%d", &moveTo[2]);
	}
}
