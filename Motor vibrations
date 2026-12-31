#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <math.h>

// Set positive limits only after characterizing your machine. Zero disables.
constexpr float V_LIMIT = 0.0f;   // m/s^2, three-axis AC RMS
constexpr float T_LIMIT = 0.0f;   // degrees C
constexpr int CLK_PIN=18, CS_PIN=27, SO_PIN=19;
WiFiUDP udp;
uint8_t addr=0, chip=0;
constexpr int N=200;
float xyz[3][N], gyro[3], dieTemp;

uint32_t due, windowStart, seq=0;
unsigned countOK=0, misses=0;

char packet[512]="";

bool regWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg); Wire.write(value);
  return Wire.endTransmission()==0;
}
bool regRead(uint8_t reg, uint8_t *out, size_t len) {
  Wire.beginTransmission(addr); Wire.write(reg);
  if(Wire.endTransmission(false)!=0 || Wire.requestFrom(addr,len)!=len) return false;
  for(size_t i=0;i<len;i++) out[i]=Wire.read();
  return true;
}
bool startIMU() {
  for(int a=0x68;a<=0x69;a++) {
    addr=a;
    uint8_t id=0;
    if(!regRead(0x75,&id,1)) continue;
    Serial.printf("I2C=0x%02X WHO_AM_I=0x%02X\n",addr,id);
    if(id!=0x68 && id!=0x70) continue;
    chip=id;
    if(!regWrite(0x6B,1)) continue;
    delay(100);
    // 1 kHz / 5, +/-4 g. 0x70 uses a separate accel filter.
    if(regWrite(0x6C,0) && regWrite(0x1A,3) && regWrite(0x19,4)
       && regWrite(0x1B,0) && regWrite(0x1C,8) && (id!=0x70 || regWrite(0x1D,3))) return true;
  }
  addr=0;
  return false;
}
int16_t signedPair(const uint8_t *b) {
  return int16_t((uint16_t(b[0])<<8)|b[1]);
}
void takeSample() {
  uint8_t b[14];
  if(!addr || !regRead(0x3B,b,14)) { misses++; return; }
  for(int i=0;i<3;i++) {
    int raw=signedPair(b+2*i);
    if(abs(raw)>=32760) { misses++; return; }
    xyz[i][countOK]=raw*(9.80665f/8192.0f);
    gyro[i]=signedPair(b+8+2*i)/131.0f;
  }
  int rawTemp=signedPair(b+6);
  dieTemp=chip==0x70 ? rawTemp/333.87f+21 : rawTemp/340.0f+36.53f;
  countOK++;
}
// Tachometer output must be 3.3 V logic or open collector pulled up to 3.3 V.
constexpr int TACH_PIN=25;
constexpr unsigned PULSES_PER_REV=1;
static_assert(PULSES_PER_REV>0,"Set pulses per revolution");
constexpr uint32_t MIN_US=1000, TIMEOUT_US=3000000;
portMUX_TYPE tachLock=portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t edgeUs=0, periodUs=0;
volatile bool seenEdge=false;
void IRAM_ATTR tachEdge() {
  uint32_t now=micros();
  portENTER_CRITICAL_ISR(&tachLock);
  uint32_t dt=now-edgeUs;
  if(!seenEdge || dt>=MIN_US) {
    periodUs=seenEdge && dt<TIMEOUT_US ? dt : 0;
    edgeUs=now;
    seenEdge=true;
  }
  portEXIT_CRITICAL_ISR(&tachLock);
}
float readRPM() {
  portENTER_CRITICAL(&tachLock);
  if(uint32_t(micros()-edgeUs)>=TIMEOUT_US) {
    periodUs=0; seenEdge=false;
  }
  uint32_t dt=periodUs;
  portEXIT_CRITICAL(&tachLock);
  return dt ? 60000000.0f/dt/PULSES_PER_REV : NAN;
}
float vibrationRMS() {
  double energy=0;
  for(int j=0;j<3;j++) {
    double sum=0;
    for(int i=0;i<N;i++) sum+=xyz[j][i];
    double mean=sum/N;
    for(int i=0;i<N;i++) {
      double x=xyz[j][i]-mean;
      energy+=x*x;
    }
  }
  return sqrt(energy/N);
}
const char* readProbe(float &t) {
  uint16_t word=0;
  digitalWrite(CS_PIN,LOW); delayMicroseconds(5);
  for(int i=0;i<16;i++) {
    digitalWrite(CLK_PIN,HIGH); delayMicroseconds(3);
    word=(word<<1)|digitalRead(SO_PIN);
    digitalWrite(CLK_PIN,LOW); delayMicroseconds(3);
  }
  digitalWrite(CS_PIN,HIGH);
  if(word & 0x8002) return "CHECK_SPI";
  if(word & 4) return "OPEN_PROBE";
  t=((word>>3)&4095)*0.25f;
  return T_LIMIT>0 && t>=T_LIMIT ? "HIGH":"OK";
}
void publishWindow() {
  bool good=countOK==N && !misses;
  float vib=good?vibrationRMS():NAN, temp=NAN, rpm=readRPM();
  const char* vs=(!addr || !countOK)?"CHECK_IMU":
    !good?"SAMPLE_ERROR":(V_LIMIT>0 && vib>=V_LIMIT)?"HIGH":"OK";
  const char* ts=readProbe(temp);
  char v[20]="null",t[20]="null",r[20]="null",mpu[235];
  if(good) snprintf(v,sizeof v,"%.4f",vib);
  if(isfinite(temp)) snprintf(t,sizeof t,"%.2f",temp);
  if(isfinite(rpm)) snprintf(r,sizeof r,"%.1f",rpm);
  ++seq;
  Serial.printf("#%lu | VIB=%s m/s^2 [%s] | RPM=%s | PROBE=%s C [%s] | n=%u missed=%u\n",
    (unsigned long)seq,v,vs,isfinite(rpm)?r:"NO PULSE",t,ts,countOK,misses);
  if(countOK) {
    int i=countOK-1;
    float x=xyz[0][i],y=xyz[1][i],z=xyz[2][i];
    Serial.printf("ACC X=%.3f Y=%.3f Z=%.3f m/s^2 | GYRO X=%.2f Y=%.2f Z=%.2f deg/s | MPU=%.2f C\n",
      x,y,z,gyro[0],gyro[1],gyro[2],dieTemp);
    snprintf(mpu,sizeof mpu,
      "\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,\"die\":%.2f",
      x,y,z,gyro[0],gyro[1],gyro[2],dieTemp);
  } else {
    Serial.println("MPU data unavailable");
    strcpy(mpu,"\"ax\":null,\"ay\":null,\"az\":null,\"gx\":null,\"gy\":null,\"gz\":null,\"die\":null");
  }
  snprintf(packet,sizeof packet,
    "{\"seq\":%lu,\"v\":%s,\"t\":%s,\"rpm\":%s,\"vs\":\"%s\",\"ts\":\"%s\",\"n\":%u,\"vl\":%.4f,\"tl\":%.2f,%s}",
    (unsigned long)seq,v,t,r,vs,ts,countOK,V_LIMIT,T_LIMIT,mpu);
  bool retry=countOK==0;
  countOK=misses=0;
  if(retry) startIMU();
}
void setup() {
  Serial.begin(115200);
  pinMode(TACH_PIN,INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(TACH_PIN),tachEdge,FALLING);
  pinMode(CS_PIN,OUTPUT); digitalWrite(CS_PIN,HIGH);
  pinMode(CLK_PIN,OUTPUT); digitalWrite(CLK_PIN,LOW);
  pinMode(SO_PIN,INPUT_PULLUP);
  Wire.begin(21,22,400000); Wire.setTimeOut(3);
  startIMU();
  WiFi.mode(WIFI_AP);
  if(!WiFi.softAP("VibeStation","Monitor8264") || !udp.begin(4210))
    Serial.println("Network failed - restart board");
  Serial.print("Dashboard host IP: "); Serial.println(WiFi.softAPIP());
  windowStart=due=micros();
}
void loop() {
  uint32_t now=micros();
  if(uint32_t(now-windowStart)>=1000000UL) {
    publishWindow();
    windowStart=due=micros();
  }
  now=micros();
  if(countOK<N && int32_t(now-due)>=0) {
    uint32_t skipped=(now-due)/5000UL;
    misses+=skipped;
    due+=(skipped+1)*5000UL;
    takeSample();
  }
  if(udp.parsePacket()>0) {
    char query[12]={};
    int len=udp.read((uint8_t*)query,sizeof(query)-1);
    while(udp.available()) udp.read();
    if(len==4 && !strcmp(query,"READ") && packet[0]) {
      udp.beginPacket(udp.remoteIP(),udp.remotePort());
      udp.write((const uint8_t*)packet,strlen(packet)); udp.endPacket();
    }
  }
  delay(1);
}
