#ifndef track_v1_H
#define track_v1_H

#endif /* track_v1_H */

static volatile int x;
static volatile int ScaleLT;
static volatile int OffsetLT;
static volatile int mode;

float LookUpTable_Knee[100];
int LookUpTable_Sine[100];

int sinTable(int ScaleLT, int OffsetLT);

void doHoming();
void goTo();
