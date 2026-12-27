const float anchorADC=13.20f*1023.0f/(5.0f*(11.40f/2.62f));
float volts(float adc){return adc*11.32f/anchorADC*(11.40f/10.60f);}
float percent(float v){return v>=12.8f?100.0f:(v<=0?0:v*100.0f/12.8f);}
#include <Arduino.h>
#include <LiquidCrystal.h>
LiquidCrystal lcd(22,23,24,25,26,27);
const unsigned long BT_BAUD=115200;
volatile unsigned long rightEdges=0,leftEdges=0;
void countR(){rightEdges++;}
void countL(){leftEdges++;}
int rightPWM=0,leftPWM=0;
bool locked=false;
unsigned long lastMove=0,lastReport=0,lastSample=0,sumADC=0;
unsigned int samples=0;
void wheel(byte a,byte b,int v){
 analogWrite(a,0);analogWrite(b,0);
 if(v>0)analogWrite(a,v);
 if(v<0)analogWrite(b,-v);
}
void drive(int r,int l){
 if(r==rightPWM && l==leftPWM && (r||l))return;
 rightPWM=r;leftPWM=l;
 wheel(6,7,-r);wheel(8,9,l);
 digitalWrite(4,r!=0);digitalWrite(5,r!=0);
 digitalWrite(10,l!=0);digitalWrite(11,l!=0);
}
void command(char c){
 if(c=='\r'||c=='\n'||c==' ')return;
 if(c>='a'&&c<='z')c-=32;
 if(c=='X')locked=true;
 if(locked){drive(0,0);return;}
 switch(c){
 case 'F':drive(55,50);break;
 case 'B':drive(-55,-50);break;
 case 'L':drive(50,-50);break;
 case 'R':drive(-50,50);break;
 default:drive(0,0);return;
 }
 lastMove=millis();
}
void setup(){
 for(byte i=4;i<=11;i++){digitalWrite(i,LOW);pinMode(i,OUTPUT);}
 drive(0,0);
 Serial.begin(115200);Serial1.begin(BT_BAUD);
 pinMode(2,INPUT_PULLUP);pinMode(20,INPUT_PULLUP);
 attachInterrupt(digitalPinToInterrupt(2),countR,CHANGE);
 attachInterrupt(digitalPinToInterrupt(20),countL,CHANGE);
 lcd.begin(16,2);analogReference(DEFAULT);analogRead(A9);
 lastReport=millis();
}
void loop(){
 if(Serial.available())command(Serial.read());
 if(Serial1.available())command(Serial1.read());
 unsigned long now=millis();
 if((rightPWM||leftPWM)&&now-lastMove>=600)drive(0,0);
 if(now-lastSample>=2){lastSample=now;sumADC+=analogRead(A9);samples++;}
 if(now-lastReport<250||!samples)return;
 unsigned long dt=now-lastReport;lastReport=now;
 noInterrupts();
 unsigned long r=rightEdges,l=leftEdges;rightEdges=leftEdges=0;
 interrupts();
 float adc=sumADC/(float)samples;sumADC=0;samples=0;
 bool valid=adc>1&&adc<1022;
 float v=valid?volts(adc):-1,p=valid?percent(v):-1;
 lcd.setCursor(0,0);
 if(valid){lcd.print("Battery ");lcd.print(v,2);lcd.print(" V   ");}
 else lcd.print("Check A9        ");
 lcd.setCursor(0,1);
 if(locked)lcd.print("LOCKED - reset  ");
 else if(valid){lcd.print("V level ");lcd.print(p,2);lcd.print("%  ");}
 else lcd.print("No voltage      ");
 Serial.print("RightPWM:");Serial.print(rightPWM);
 Serial.print("\tLeftPWM:");Serial.print(leftPWM);
 Serial.print("\tRightEdges_s:");Serial.print(r*1000.0/dt);
 Serial.print("\tLeftEdges_s:");Serial.print(l*1000.0/dt);
 Serial.print("\tBattery_V:");Serial.print(v);
 Serial.print("\tVoltage_pct:");Serial.print(p);
 Serial.print("\tADC:");Serial.print(adc);
 Serial.print("\tLocked:");Serial.println(locked);
}
