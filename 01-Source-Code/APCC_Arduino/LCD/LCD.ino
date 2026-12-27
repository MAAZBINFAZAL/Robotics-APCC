// Mega 2560 standalone monitor. No commands or EEPROM required.
// Percent means voltage relative to 12.80 V, not remaining capacity.
// Keep the same power arrangement as during the 11.40 V measurement.
const float anchorADC=13.20f*1023.0f/(5.0f*(11.40f/2.62f));
float volts(float adc){return adc*11.32f/anchorADC*(11.40f/10.60f);}
float percent(float v){return v>=12.8f?100.0f:(v<=0?0:v*100.0f/12.8f);}
#ifdef HOST_TEST
#include <cstdio>
#include <cassert>
#include <cmath>
int main(){
 assert(fabs(volts(anchorADC*10.60f/11.32f)-11.40)<0.001);
 assert(fabs(percent(volts(anchorADC*10.60f/11.32f))-89.0625)<0.001);
 assert(percent(14)==100 && percent(0)==0);
 for(int i=1;i<=1023;i++)assert(percent(volts(i))>=percent(volts(i-1)));
 for(int i=0;i<4;i++){float a=anchorADC+i*20;printf("%.2f %.2f %.2f\n",a,volts(a),percent(volts(a)));}
}
#else
#include <LiquidCrystal.h>
LiquidCrystal lcd(22,23,24,25,26,27);
void setup(){
 lcd.begin(16,2);
 analogReference(DEFAULT);
 analogRead(A9);
}
void loop(){
 unsigned long sum=0;
 for(int i=0;i<100;i++){sum+=analogRead(A9);delay(4);}
 float adc=sum/100.0f;
 lcd.setCursor(0,0);
 if(adc>=1022){
   lcd.print("A9 out of range ");
   lcd.setCursor(0,1);lcd.print("Check input     ");
   return;
 }
 float v=volts(adc);
 lcd.print("Battery ");lcd.print(v,2);lcd.print(" V   ");
 lcd.setCursor(0,1);
 lcd.print("V level ");lcd.print(percent(v),2);lcd.print("%  ");
}
#endif
