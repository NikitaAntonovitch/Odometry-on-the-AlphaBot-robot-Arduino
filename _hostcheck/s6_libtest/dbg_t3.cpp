#include "TRSensors.h"
static TRSensors trs;
static unsigned int sv[5];
static void setRaw(int s0,int s1,int s2,int s3,int s4){
  g_tlc_raw[0]=s0;g_tlc_raw[1]=s1;g_tlc_raw[2]=s2;g_tlc_raw[3]=s3;g_tlc_raw[4]=s4;g_tlc_raw[5]=0;
}
int main(){
  // replicate T2 calibration
  setRaw(800,800,800,800,800);
  for(int i=0;i<50;i++) trs.calibrate();
  for(int s=0;s<5;s++){
    int r[5]={800,800,800,800,800}; r[s]=200;
    setRaw(r[0],r[1],r[2],r[3],r[4]);
    for(int i=0;i<40;i++) trs.calibrate();
  }
  printf("MIN: %u %u %u %u %u\n",trs.calibratedMin[0],trs.calibratedMin[1],trs.calibratedMin[2],trs.calibratedMin[3],trs.calibratedMin[4]);
  printf("MAX: %u %u %u %u %u\n",trs.calibratedMax[0],trs.calibratedMax[1],trs.calibratedMax[2],trs.calibratedMax[3],trs.calibratedMax[4]);
  setRaw(200,500,800,200,100);
  printf("raw programmed: %d %d %d %d %d (g_tlc_raw now %d %d %d %d %d)\n",200,500,800,200,100,
         g_tlc_raw[0],g_tlc_raw[1],g_tlc_raw[2],g_tlc_raw[3],g_tlc_raw[4]);
  trs.AnalogRead(sv);
  printf("AnalogRead: %u %u %u %u %u\n",sv[0],sv[1],sv[2],sv[3],sv[4]);
  trs.readCalibrated(sv);
  printf("readCalibrated: %u %u %u %u %u\n",sv[0],sv[1],sv[2],sv[3],sv[4]);
  return 0;
}
