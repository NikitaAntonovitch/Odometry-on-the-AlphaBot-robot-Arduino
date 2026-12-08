#include <cstdio>
int main(){float filt=0,prev=0; filt=0; prev=filt; filt+=0.25f*(100-filt); printf("tick2: filt=%.2f d=%.1f
", filt, 1.0f*(filt-prev)*50.0f); return 0;}
