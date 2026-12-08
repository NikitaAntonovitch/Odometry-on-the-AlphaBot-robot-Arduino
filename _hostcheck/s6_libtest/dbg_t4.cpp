#include "TRSensors.h"
static TRSensors trs;
static unsigned int sv[5];
static void setRaw(int s0,int s1,int s2,int s3,int s4){
  g_tlc_raw[0]=s0;g_tlc_raw[1]=s1;g_tlc_raw[2]=s2;g_tlc_raw[3]=s3;g_tlc_raw[4]=s4;g_tlc_raw[5]=0;
}
int main(){
  setRaw(800,800,800,800,800);
  for(int i=0;i<50;i++) trs.calibrate();
  for(int s=0;s<5;s++){
    int r[5]={800,800,800,800,800}; r[s]=200;
    setRaw(r[0],r[1],r[2],r[3],r[4]);
    for(int i=0;i<40;i++) trs.calibrate();
  }
  setRaw(200,500,800,200,100);
  // manual AnalogRead into a scratch array + replicate the rescale with prints
  unsigned int v[5];
  trs.AnalogRead(v);
  printf("raw from AnalogRead: %u %u %u %u %u\n",v[0],v[1],v[2],v[3],v[4]);
  for(int i=0;i<5;i++){
    unsigned int denominator = trs.calibratedMax[i] - trs.calibratedMin[i];
    signed int x = 0;
    if(denominator != 0)
      x = (((signed long)v[i]) - trs.calibratedMin[i]) * 1000 / denominator;
    if(x<0) x=0; else if(x>1000) x=1000;
    printf("i=%d raw=%u min=%u max=%u denom=%u -> cal=%d\n", i, v[i], trs.calibratedMin[i], trs.calibratedMax[i], denominator, x);
  }
  trs.readCalibrated(sv);
  printf("readCalibrated says: %u %u %u %u %u\n",sv[0],sv[1],sv[2],sv[3],sv[4]);
  return 0;
}
