// host check 1: does the deadBandCompensate formula overflow 16-bit int on UNO?
// sketch line 443: int mapped = PWM_MIN + ((PWM_MAX - PWM_MIN) * mag) / PWM_MAX;
// mag is int, PWM_MAX 255 -> (170*255)=43350 does NOT fit in int (max 32767)
// on avr-gcc int = 16 bit
#include <stdio.h>
int main(void) {
    // emulate avr int = 16 bit signed
    short pwm_min = 85, pwm_max = 255;
    for (short mag = 190; mag <= 195; mag++) {
        // C promotion: short*short -> int (still 16b on avr); here emulate with 32b host int
        // then truncate to 16 bits to see what avr computes
        int host = (int)pwm_min + ((int)(pwm_max - pwm_min) * (int)mag) / (int)pwm_max;
        // avr: both operands int16 -> product int16 (wraps)
        short prod16 = (short)((pwm_max - pwm_min) * mag);      // 170*mag, int16 math
        short div16  = (short)(prod16 / pwm_max);
        short avr    = (short)(pwm_min + div16);
        printf("mag=%3d  host(32b)=%4d  avr(16b prod=%6d div=%4d result=%4d) %s\n",
               mag, host, prod16, div16, avr,
               (avr == host) ? "same" : "DIFFERS");
    }
    // also check the max legit input path: pwm=255 request
    return 0;
}
