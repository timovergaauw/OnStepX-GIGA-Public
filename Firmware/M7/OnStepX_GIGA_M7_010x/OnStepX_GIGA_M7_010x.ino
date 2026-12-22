#include "Ephemeris.hpp"
#include "GpsNmea.h"
#include "GpsSync.h"
#define SWS_HOTSPOT_NAME "OnStep-SWS"
#include <cstdlib>
#include <atomic>
#include <mbed.h>
#include <cmath>
#include <Arduino.h>
#include <RPC.h>
#include <Arduino_GigaDisplay_GFX.h>
#include <Arduino_GigaDisplayTouch.h>
#include <Arduino_USBHostMbed5.h>
#include <FATFileSystem.h>
#include <cstdio>
#include <cstring>
#include <cerrno>
#include <File.h>
// Test67: local ATGM336H, UART3 in Arduino Mbed core 4.6.0 = D16 TX / D17 RX.
static GpsNmea gpsMonitor;
static void serviceGps(){ for(unsigned i=0;i<256&&Serial3.available();++i){int c=Serial3.read();if(c>=0)gpsMonitor.feed(char(c),millis());} }
GigaDisplay_GFX display;
Arduino_GigaDisplayTouch touch;
USBHostMSD usb;
mbed::FATFileSystem fs("usb");
constexpr size_t N=32768;
static uint8_t data[N];
const char *paths[]={"/usb/OSX_A.BIN","/usb/OSX_B.BIN"};
int y=48;
bool mounted=false;
int mountUSB(){
 if(mounted)return 0;
 unsigned long t=millis();
 t=millis();Serial.println("USB FAT MOUNT begin");
 int r=fs.mount(&usb);
 Serial.print("USB FAT MOUNT result: ");Serial.print(r);Serial.print(" ms: ");Serial.println(millis()-t);
 if(r==0)mounted=true;return r;
}
int unmountUSB(){if(!mounted)return 0;int r=fs.unmount();if(r==0)mounted=false;return r;}
void line(const char *s,bool ok=true){display.setCursor(12,y);display.setTextColor(ok?0x07E0:0xF800);display.println(s);Serial.println(s);y+=26;}
uint32_t crc32(const uint8_t *p,size_t n){uint32_t c=0xffffffffu;while(n--){c^=*p++;for(int i=0;i<8;i++)c=(c>>1)^((c&1)?0xedb88320u:0u);}return c^0xffffffffu;}
void put32(uint8_t *p,uint32_t v){for(int i=0;i<4;i++)p[i]=(uint8_t)(v>>(8*i));}
uint32_t get32(const uint8_t *p){uint32_t v=0;for(int i=0;i<4;i++)v|=(uint32_t)p[i]<<(8*i);return v;}
// 0 absent, 1 valid, 2 invalid/unreadable
int inspect(int bank,uint32_t &seq){uint8_t h[24];errno=0;FILE *f=fopen(paths[bank],"rb");if(!f)return errno==ENOENT?0:2;bool ok=fread(h,1,sizeof(h),f)==sizeof(h);if(ok)ok=memcmp(h,"OSX1",4)==0&&get32(h+4)==1&&get32(h+12)==N&&get32(h+20)==crc32(h,20);if(ok){seq=get32(h+8);ok=seq!=0&&fread(data,1,N,f)==N&&fgetc(f)==EOF&&!ferror(f)&&crc32(data,N)==get32(h+16);}if(fclose(f)!=0)ok=false;return ok?1:2;}
// Read-only keep-alive using the currently valid bank.
void stop(const char *s){line(s,false);unmountUSB();}

static uint8_t snapshot[N];
int active=-1; uint32_t seq=0, savedGeneration=0; bool saved=false, running=false;
bool keepAlive(){
 if(active<0)return true;
 mbed::File f; int r=f.open(&fs,active==0?"OSX_A.BIN":"OSX_B.BIN",O_RDONLY);
 if(r!=0){Serial.print("KEEPALIVE OPEN error: ");Serial.println(r);return false;}
 uint8_t h[24]; int n=f.read(h,sizeof(h)); r=f.close();
 if(n!=24 || r!=0 || memcmp(h,"OSX1",4)!=0 || get32(h+8)!=seq || get32(h+20)!=crc32(h,20)){
 Serial.println("KEEPALIVE header/read/close error");return false;}
 return true;
}
// Only the worker accesses FAT while a hand keep-alive is outstanding.
// Main-loop FAT operations are deferred until the worker has finished.
// No RPC, display or touch calls from this worker.
static std::atomic<int> handUsbState{0}; // 0 idle, 1 requested/busy, 2 OK, 3 failed
static rtos::Thread handUsbThread(osPriorityBelowNormal, 8192);
static bool handUsbWorkerReady=false;
static std::atomic<bool> handUsbExit{false};
static bool shutdownConfirm=false;
static void shutdownSystem();
static void stopGpsAuto(const char *why);
static void handUsbWorker(){
 while(!handUsbExit.load()){
   if(handUsbState.load()==1) handUsbState.store(keepAlive()?2:3);
   rtos::ThisThread::sleep_for(std::chrono::milliseconds(20));
 }
}
std::string command(const char *cmd, bool noReply=false) {
 int submitted=RPC.call(noReply?"gigaSend":"gigaSubmit",std::string(cmd)).as<int>();
 if(submitted==-1)return "@NOTREADY";
 if(submitted==-2)return "@INVALID_FRAME";
 if(submitted==0)return "@BUSY";
 if(submitted!=1)return "@SUBMIT_ERROR";
 unsigned long ka=millis(); bool usbOK=true;
 for(int i=0;i<100;i++){delay(50); serviceGps(); auto r=RPC.call("gigaResult").as<std::string>(); if(r!="@PENDING")return usbOK?r:"@USB_ERROR";
 if(millis()-ka>=1000UL){ka=millis(); if(!keepAlive())usbOK=false;}}
 return "@TIMEOUT";
}
// Mount controls use the original command broker.
static bool uiReady=false,touchOK=false,night=false,wasDown=false;
static int heldDirection=0, selectedRate=2;
static unsigned long lastHandBeat=0;
static int visualDirection=0;
static bool stopFlash=false;
static unsigned long stopFlashAt=0;
static int page=0,pollIndex=0,morePage=-1;
static unsigned long lastPoll=0;
static const char *tabs[]={"Controller","Mount","Hand Control","Settings","More"};
static const char *queries[]={":GVN#",":GR#",":GD#",":Gt#",":GU#",":Gg#",":GX80#",":GX81#",":GS#",":GA#",":GZ#",":Gr#",":Gd#"};
static std::string values[13];
static const char *extras[]={"Rotator","Focuser","Auxiliary","Encoders","Network","Object library"};
static int dimLevel=0;
uint16_t dimColor(uint16_t c){int divisor=dimLevel+1;return (((c>>11)/divisor)<<11)|((((c>>5)&63)/divisor)<<5)|((c&31)/divisor);}
uint16_t ink(){return night?0xB000:0xFFFF;}
uint16_t muted(){return night?0x7800:0xBDF7;}
uint16_t panel(){return night?0x1800:0x18E3;}
uint16_t bg(){return night?0:0x0841;}
void uiText(int x,int y,const char *s,uint16_t color=0xffff,int size=2){display.setTextSize(size);display.setTextColor(dimColor(night?(color==0xffff?ink():muted()):color));display.setCursor(x,y);display.print(s);}
void uiFooter(const char *msg,uint16_t color=0x07e0){display.fillRect(0,438,800,42,panel());std::string v=msg;int size=v.size()>64?1:2;if(v.size()>129)v.resize(129);uiText(12,459-4*size,v.c_str(),color,size);}
void tile(int x,int y,int w,int h){display.fillRoundRect(x,y,w,h,6,panel());}
void buttonUI(int x,int y,int w,int h,const char *s,bool selected=false){
 uint16_t fill=selected?(night?0x6000:0x2450):(night?0x3000:0x3186);
 display.fillRoundRect(x,y,w,h,5,fill);
 int size=strlen(s)*12>w-6?1:2;
 int tx=x+(w-(int)strlen(s)*6*size)/2; if(tx<x+4)tx=x+4;
 uiText(tx,y+(h-8*size)/2,s,0xffff,size);
}
void handButton(int d,int x,int y,const char *label){
 bool pressed=d==5?stopFlash:visualDirection==d;
 if(!pressed){buttonUI(x,y,110,75,label);return;}
 uint16_t color=night?0xF800:(d==5?0xF800:0x05E0);
 display.fillRoundRect(x,y,110,75,5,dimColor(color));
 display.setTextSize(2);display.setTextColor(night?0:0xffff);display.setCursor(x+8,y+(75-16)/2);display.print(label);
}
void drawHandButtons(){
 handButton(1,145,140,"   N");handButton(2,25,225,"   W");handButton(5,145,225," STOP");handButton(3,265,225,"   E");handButton(4,145,310,"   S");
}
std::string shown(int i){auto v=values[i];if(v.empty()||v[0]=='@'||v=="0#" && i==4)return "--";if(v.back()=='#')v.pop_back();if(v.size()>23)v.resize(23);return v;}
bool statusValid(){return !values[4].empty()&&values[4][0]!='@'&&values[4].back()=='#' && values[4].size()>3;}
bool flag(char c){return values[4].find(c)!=std::string::npos;}
const char *trackingText(){return !statusValid()?"Unknown":!flag('N')?"GoTo":flag('n')?"Off":"On";}
const char *parkText(){return !statusValid()?"Unknown":flag('F')?"Failed":flag('I')?"Parking":flag('P')&&!flag('p')?"Parked":"Not parked";}
const char *homeText(){return !statusValid()?"Unknown":flag('h')?"Homing":flag('H')?"At home":"Not home";}
void field(int x,int y,int w,const char *label,const char *value){
 display.fillRect(x,y,w,26,panel());uiText(x,y+4,label,muted());
 std::string v=value;int room=w-156;int size=(int)v.size()*12>room?1:2;
 if((int)v.size()*6*size>room)v.resize(room/(6*size));
 uiText(x+156,y+(26-8*size)/2,v.c_str(),0xffff,size);
}
void valueField(int x,int y,int w,const char *label,int i){auto v=shown(i);field(x,y,w,label,v.c_str());}
static int detailPage=-1;
void liveFields(){
 if(detailPage>=0)return;
 if(page==0){valueField(24,166,440,"Firmware",0);valueField(24,202,440,"RA",1);valueField(24,238,440,"DEC",2);valueField(24,274,440,"Latitude",3);field(24,310,440,"Tracking",trackingText());field(24,346,440,"Park",parkText());field(24,382,440,"Home",homeText());}
 if(page==1){valueField(24,166,365,"RA",1);valueField(24,202,365,"DEC",2);valueField(24,238,365,"Altitude",9);valueField(24,274,365,"Azimuth",10);valueField(24,310,365,"Target RA",11);valueField(24,346,365,"Target DEC",12);field(420,166,350,"Tracking",trackingText());field(420,202,350,"Park",parkText());field(420,238,350,"Home",homeText());display.fillRect(420,308,350,26,panel());auto raw=shown(4);uiText(420,312,raw.c_str(),muted(),2);}
 if(page==2){valueField(420,160,350,"RA",1);valueField(420,196,350,"DEC",2);field(420,232,350,"Tracking",trackingText());}
 if(page==3){valueField(24,166,365,"Latitude",3);valueField(24,202,365,"Longitude",5);valueField(24,238,365,"UTC time",6);valueField(24,274,365,"UTC date",7);valueField(24,310,365,"LST",8);}
}
// Preview pages: no command submission from touch handlers.
static const char *detailTitles[]={"Reserved","Limits / alignment","Advanced settings","Location / time","GoTo / guide rate","Object library","Rotator","Focuser","Auxiliary","Encoders","Network","Tracking / PEC","Reserved","Focuser settings","Focuser home","Auxiliary settings","Mount advanced","Home settings"};
static const char *detailLabels[][8]={
 {},
 {"Horizon limit","Overhead limit","Meridian east","Meridian west","Backlash axis 1 (arcsec)","Backlash axis 2 (arcsec)","Open alignment",""},
 {"Advanced settings","Driver status","Servo monitor","StallGuard","Ambient data","Axis 1-9","Configuration","Save"},
 {"Latitude","Longitude","UTC offset","Local date","Local time","Site slot (0-3)","Active site name","Save"},
 {"Target RA","Target DEC","Guide: hand controller","Slew: Mount advanced","GoTo","Sync","Stop","Cancel"},
 {"Catalog (0-6)","New object name","New object type","RA","DEC","Use target","Previous object","Next object"},
 {"Position","Target angle (deg)","Slew rate","Backlash (steps)","Home","De-rotation","Move","Stop"},
 {"Focuser selection","Target position (um)","Slew rate","Backlash","Temperature comp.","Home","Move","Stop"},
 {"Feature selection","Switch state","Analog output","Dew heater","Temperature","Intervalometer","Apply","Stop"},
 {"Encoder axis selection","Encoder position","Encoder type","Axis direction","Sync threshold","Sync to mount","Sync to encoders","Apply"},
 {"WiFi mode","SSID","IP address","Gateway","Subnet","Access point","Web server","Save"},
 {"Tracking rate","Sidereal","Lunar","Solar","PEC status","PEC record","PEC play","PEC clear"}, {}, {"Backlash (steps)","Coefficient (um/C)","Deadband (steps)","Compensation (0/1)"}, {}, {"Zero / exposure","Span / delay","Count"}, {}, {"Axis 1 offset (arcsec)","Axis 2 offset (arcsec)"}};
// Local preview only: no RPC or NV writes from these editors.
static std::string drafts[18][8];
static int auxSettingsType=0;
static int editRow=-1, encoderAxis=1;
static std::string encoderDrafts[9][8];
static bool alpha=false, invalidInput=false;
static int alphaPage=0;
static std::string configLive[12][8];
static bool configError=false;
bool saveSnapshot();
static int libraryCatalog=0;
static std::string libraryCurrent, libraryFree;
static bool librarySelected=false;


std::string &draft(int d,int i){return d==9?encoderDrafts[encoderAxis-1][i]:drafts[d][i];}
static const char *letters[4][16]={{"A","B","C","D","E","F","G","H","I","J","K","L","M","N","SPACE","DEL"},{"O","P","Q","R","S","T","U","V","W","X","Y","Z","-","_","SPACE","DEL"},{"a","b","c","d","e","f","g","h","i","j","k","l","m","n","SPACE","DEL"},{"o","p","q","r","s","t","u","v","w","x","y","z","/",".","SPACE","DEL"}};
bool textField(int d,int i){return (d==3&&i==6)||(d==5&&(i==1||i==2))||(d==10&&i>=1&&i<=4)||(d==9&&i==2);}
bool validDraft(int d,int i,const std::string &v){
 if(v.empty())return false;
 if(d==3&&i==6)return v.size()<=15&&v.find_first_of("#:")==std::string::npos;
 if(textField(d,i))return true;
 if((d==3&&(i==0||i==1||i==2||i==3||i==4))||(d==4&&i<2)||(d==5&&(i==3||i==4))){bool digit=false;for(char c:v){if(c>='0'&&c<='9')digit=true;else if(c!='+'&&c!='-'&&c!='.'&&c!=':'&&c!='*'&&c!='/')return false;}return digit;}
 char *end=nullptr;double n=strtod(v.c_str(),&end);if(end==v.c_str()||*end||!std::isfinite(n))return false;
 if(d==17)return i<2&&n==floor(n)&&fabs(n)<=7200;
 if(d==15){if(auxSettingsType==3)return i<2&&n>=-5&&n<=20&&fabs(n*10-round(n*10))<0.00001;return auxSettingsType==4&&i<3&&n>= (i==1?1:0)&&n<=(i==2?255:3600)&&n==floor(n);}
 if(d==8&&i==2)return n>=0&&n<=255&&n==floor(n);
 if(d==6&&i==1)return fabs(n)<=360;
 if(d==6&&i==3)return n==floor(n)&&n>=0&&n<=10000;
 if(d==13){if(i==1)return fabs(n)<1000;return n==floor(n)&&n>= (i==2?1:0)&&n<=(i==3?1:10000);}
 if(d==7&&i==1)return n==floor(n)&&n>=-500000&&n<=500000;
 if(d==1&&i>=4)return i<6&&n>=0&&n<=3600&&n==floor(n);
 if(d==3&&i==5)return n>=0&&n<=3&&n==(int)n;
 return true;
}
static std::string editValue;
static const char *keys[]={"7","8","9","-","4","5","6",".","1","2","3",":","0","*","+","DEL"};
void drawPage();
static std::string actionMessage;
static unsigned long actionAt=0;

static bool actionFlash=false;
void flashAction(int x,int y,int w,int h,const char *label){
 actionAt=millis();actionFlash=true;
 display.fillRoundRect(x,y,w,h,5,dimColor(night?0xF800:0x05E0));
 uiText(x+8,y+(h-16)/2,label);
}
void resultAction(const char *label,const std::string &r){
 actionMessage=std::string(label)+": "+(r.empty()?"No response":r); Serial.println(actionMessage.c_str());
 uiFooter(actionMessage.c_str()); lastPoll=millis()-500UL;pollIndex=4;
}
void mountAction(const char *label,const char *cmd,bool blind,int x,int y,int w,int h){
 stopGpsAuto("Auto skipped - mount control used");
 flashAction(x,y,w,h,label); auto r=command(cmd,blind);resultAction(label,r);
}
bool coordOK(const std::string &v,bool dec){
 size_t off=dec?1:0; if(dec?(v.size()!=6&&v.size()!=9):v.size()!=8)return false;
 if(dec&&(v[0]!='+'&&v[0]!='-'))return false;
 if(v[off+2]!=(dec?'*':':'))return false;
 if(v.size()>off+5&&v[off+5]!=':')return false;
 for(size_t i=off;i<v.size();i++)if(i!=off+2&&i!=off+5&&(v[i]<'0'||v[i]>'9'))return false;
 int a=(v[off]-'0')*10+v[off+1]-'0', b=(v[off+3]-'0')*10+v[off+4]-'0';
 int c=v.size()>off+5?(v[off+6]-'0')*10+v[off+7]-'0':0;
 return b<60&&c<60&&(dec?(a<90||(a==90&&b==0&&c==0)):a<24);
}
// Original SWS SiteTile / LimitsTile commands. Date and time are LOCAL, not UTC.
static const char *siteGet[]={":GtH#",":GgH#",":GG#",":GC#",":GL#"};
static const char *siteSet[]={":St",":Sg",":SG",":SC",":SL"};
static const char *limitGet[]={":Gh#",":Go#",":GXE9#",":GXEA#",":%BR#",":%BD#"};
static const char *limitSet[]={":Sh",":So",":SXE9,",":SXEA,",":$BR",":$BD"};
std::string cleanReply(std::string r){if(!r.empty()&&r.back()=='#')r.pop_back();return r;}
bool accepted(const std::string &r){return r=="1"||r=="1#";}
bool numberOK(const std::string &v,double &n){char *e=nullptr;n=strtod(v.c_str(),&e);return e!=v.c_str()&&!*e&&std::isfinite(n);}
void configResult(const char *msg,bool ok){configError=!ok;actionMessage=msg;Serial.println(msg);drawPage();uiFooter(msg,ok?0x07e0:0xf800);}
void readConfig(int d){
 if(d==3){auto r=cleanReply(command(":W?#"));configLive[d][5]=(r.size()==1&&r[0]>='0'&&r[0]<='3')?r:"--"; configLive[d][6]="--"; if(configLive[d][5]!="--"){std::string c=":GM#";c[2]+=r[0]-'0';auto name=cleanReply(command(c.c_str()));if(!name.empty()&&name[0]!='@')configLive[d][6]=name;} }
 for(int i=0;i<(d==3?5:6);i++){
  auto r=cleanReply(command(d==3?siteGet[i]:limitGet[i]));
  if(r.empty()||r[0]=='@'){configLive[d][i]="--";continue;}
  if(d==1&&i<2&&!r.empty()&&r.back()=='*')r.pop_back();
  if(d==1&&i>=2&&i<4){double n;if(numberOK(r,n)){char b[24];snprintf(b,sizeof(b),"%.2f",n/4.0);r=b;}}
  configLive[d][i]=r;
 }
}
bool digitsAt(const std::string &v,size_t p,size_t n){if(p+n>v.size())return false;for(size_t j=p;j<p+n;j++)if(v[j]<'0'||v[j]>'9')return false;return true;}
int two(const std::string &v,size_t p){return (v[p]-'0')*10+v[p+1]-'0';}
bool siteAngle(const std::string &v,bool lat,double &out){
 size_t w=lat?2:3, m=w+2, sec=w+5, base=w+4;
 if(v.size()!=base&&v.size()!=base+3&&v.size()!=base+7)return false;
 if(v[0]!='+'&&v[0]!='-')return false;
 if(!digitsAt(v,1,w)||v[w+1]!='*'||!digitsAt(v,m,2))return false;
 int deg=0;for(size_t j=1;j<=w;j++)deg=deg*10+v[j]-'0';
 int minute=two(v,m);double seconds=0;
 if(v.size()>base){if(v[base]!=':'||!digitsAt(v,sec,2))return false;seconds=two(v,sec);}
 if(v.size()==base+7){if(v[sec+2]!='.'||!digitsAt(v,sec+3,3))return false;seconds+=atoi(v.substr(sec+3).c_str())/1000.0;}
 int maxDeg=lat?90:180;
 if(deg>maxDeg||minute>=60||seconds>=60||(deg==maxDeg&&(minute||seconds)))return false;
 out=(deg+minute/60.0+seconds/3600.0)*(v[0]=='-'?-1:1);return true;
}
bool siteValid(int i,const std::string &v){
 if(i<2){double n;return siteAngle(v,i==0,n);}
 if(i==2){if(v.size()!=6||(v[0]!='+'&&v[0]!='-')||!digitsAt(v,1,2)||v[3]!=':'||!digitsAt(v,4,2))return false;int m=two(v,4);double h=(two(v,1)+m/60.0)*(v[0]=='-'?-1:1);return (m==0||m==30||m==45)&&h>=-13.75&&h<=12;}
 if(i==3){if(v.size()!=8||v[2]!='/'||v[5]!='/'||!digitsAt(v,0,2)||!digitsAt(v,3,2)||!digitsAt(v,6,2))return false;int m=two(v,0),d=two(v,3),y=2000+two(v,6);if(m<1||m>12)return false;int days[]={31,28,31,30,31,30,31,31,30,31,30,31};return d>=1&&d<=days[m-1]+(m==2&&y%4==0);}
 return coordOK(v,false);
}
void saveConfig(int d){
 if(!running||!mounted||heldDirection){configResult("Save unavailable",false);return;}
 if(d==3&&!draft(d,5).empty()){
  auto slot=draft(d,5);if(slot.size()!=1||slot[0]<'0'||slot[0]>'3'){configResult("Invalid site slot",false);return;}
  for(int i=0;i<7;i++)if(i!=5&&!draft(d,i).empty()){configResult("Save site selection separately",false);return;}
  auto st=cleanReply(command(":GU#"));
  if(st.size()<4||st[0]=='@'||st.find('N')==std::string::npos||st.find_first_of("IhgGf")!=std::string::npos|| (st.find('P')!=std::string::npos&&st.find('p')==std::string::npos)){configResult("Stop motion / unpark first",false);return;}
  auto r=command((std::string(":W")+slot+"#").c_str(),true);
  bool verified=false;
  if(r=="@QUEUED_NO_REPLY")for(int j=0;j<5;j++){if(cleanReply(command(":W?#"))==slot){verified=true;break;}delay(20);}
  readConfig(3);
  if(verified){draft(d,5).clear();configResult("Site selected / runtime only",true);}else configResult("Site selection not verified",false);
  return;
 }
 if(d==3&&!draft(d,6).empty()){
  for(int i=0;i<5;i++)if(!draft(d,i).empty()){configResult("Save site name separately",false);return;}
  auto name=draft(d,6);auto slot=cleanReply(command(":W?#"));
  if(!validDraft(d,6,name)||slot.size()!=1||slot[0]<'0'||slot[0]>'3'||slot!=configLive[d][5]){configResult("Invalid name / site changed",false);return;}
  std::string set=":SM",get=":GM#";set[2]+=slot[0]-'0';get[2]+=slot[0]-'0';set+=name+"#";
  bool ok=accepted(command(set.c_str()));bool verified=cleanReply(command(get.c_str()))==name;
  bool persisted=saveSnapshot();readConfig(d);
  if(ok&&verified&&persisted){draft(d,6).clear();configResult("Site name saved / verified",true);}else configResult("Site name save not verified",false);
  return;
 }
 std::string cmds[6];int count=d==3?5:6;bool any=false;
 for(int i=0;i<count;i++){auto v=draft(d,i);if(v.empty())continue;any=true;
  if(d==3){if(!siteValid(i,v)){configResult("Invalid site/date/time format",false);return;}cmds[i]=std::string(siteSet[i])+v+"#";}
  else {double n;if(!numberOK(v,n)||n!=floor(n)||n<(i==0?-30:i==1?60:i<4?-270:0)||n>(i==0?30:i==1?90:i<4?270:3600)){configResult("Invalid limit / backlash (integer)",false);return;}cmds[i]=std::string(limitSet[i])+std::to_string((int)n*(i>=2&&i<4?4:1))+"#";}
 }
 if(!any){configResult("No changes",true);return;}
 // Apply timezone before local date/time. Stop on first rejection; no atomic rollback.
 int order[]={0,1,2,3,4,5};bool ok=true;
 for(int j=0;j<count;j++){int i=order[j];if(cmds[i].empty())continue;auto r=command(cmds[i].c_str());Serial.print(cmds[i].c_str());Serial.print(" -> ");Serial.println(r.c_str());if(!accepted(r)){ok=false;break;} }
 bool persisted=saveSnapshot();readConfig(d);
 if(d==1)for(int i=0;i<6;i++)if(!cmds[i].empty()){double wanted,actual;if(!numberOK(draft(d,i),wanted)||!numberOK(configLive[d][i],actual)||fabs(wanted-actual)>0.001)ok=false;}
 if(d==3)for(int i=0;i<2;i++)if(!cmds[i].empty()){double wanted,actual;if(!siteAngle(draft(d,i),i==0,wanted)||!siteAngle(configLive[d][i],i==0,actual)||fabs(wanted-actual)>0.001/3600.0+1e-10)ok=false;}
 if(ok&&persisted){for(int i=0;i<count;i++)draft(d,i).clear();configResult(d==1?"Limits saved / readback verified":"Saved / NV verified; clock is runtime",true);}
 else configResult(persisted?"Partial apply / NV saved; review edits":"USB save failed; review edits",false);
}
void targetAction(bool sync){
 stopGpsAuto("Auto skipped - target control used");
 const auto ra=drafts[4][0],de=drafts[4][1];
 if(!coordOK(ra,false)||!coordOK(de,true)){resultAction("Target","Enter RA HH:MM:SS and DEC +DD*MM[:SS]");return;}
 auto r=command((std::string(":Sr")+ra+"#").c_str());if(r!="1"&&r!="1#"){resultAction("RA rejected",r);return;}
 r=command((std::string(":Sd")+de+"#").c_str());if(r!="1"&&r!="1#"){resultAction("DEC rejected",r);return;}
 resultAction(sync?"Sync":"GoTo",command(sync?":CM#":":MS#"));
}

std::string detailValue(int d,int i){
 if(!draft(d,i).empty())return draft(d,i);
 if(d==5&&i==0)return std::to_string(libraryCatalog);
 if((d==3||d==1)&&!configLive[d][i].empty())return configLive[d][i];
 if(d==4){if(i==0)return shown(11);if(i==1)return shown(12);}
 if(d==9&&i==0)return std::string(1,char('0'+encoderAxis));
 return "--";
}
bool editable(int d,int i){
 if(d==3)return i<7;
 if(d==4)return i<2;
 if(d==9)return i==0||i==2||i==3||i==4;
 if(d==5)return i>=1&&i<5;
 if(d==6)return i>=1&&i<=3;
 if(d==7)return i<5;
 if(d==8)return i==0||i==2||i==3||i==5;
 if(d==10)return i>=1&&i<=4;
 if(d==1)return i<6;
 return false;
}
// Test18: SWS TrackingTile commands, staged locally until Save.
static int trackingDraft[3]={-1,-1,-1};
static const char *trackingLabels[9]={"Sidereal","Lunar","Solar","King","Comp off","Refraction","Full model","Single axis","Dual axis"};
static const char *trackingCommands[9]={":TQ#",":TL#",":TS#",":TK#",":Tn#",":Tr#",":To#",":T1#",":T2#"};
static int trackingActual=-1;
static double trackingHz=0;
static bool trackingFrequencyKnown=false;
static void readTrackingRate(){
 trackingActual=-1;trackingFrequencyKnown=false;
 values[4]=command(":GU#");
 if(!statusValid()||flag('n')||!flag('N'))return;
 auto r=command(":GT#");double hz;
 if(r.empty()||r.back()!='#'||!numberOK(cleanReply(r),hz))return;
 trackingHz=hz;trackingFrequencyKnown=true;
 const double rates[]={60.164,57.900,60.000,60.136};
 for(int i=0;i<4;i++)if(fabs(hz-rates[i])<0.001)trackingActual=i;
}
static int trackingGroup(int i){return i<4?0:i<7?1:2;}
// Test19: original SWS base clock and PEC controls.
static bool trackingExtra=false;
static int extraDraft=-1;
static bool pecAvailable=false;
static std::string pecState;
static const char *extraLabels[]={"Clock +0.02 Hz","Clock -0.02 Hz","Clock reset","PEC record","PEC play","PEC stop","PEC clear","PEC write NV"};
static const char *extraCommands[]={":T+#",":T-#",":TR#",":$QZ/#",":$QZ+#",":$QZ-#",":$QZZ#",":$QZ!#"};
void refreshPec(){
 auto r=command(":GU#");
 pecAvailable=r.size()>3&&r.back()=='#'&&r[0]!='@'&&r.find_first_of("R/,~;^")!=std::string::npos;
 pecState.clear();
 if(pecAvailable){auto v=cleanReply(command(":$QZ?#"));if((v.size()==1||(v.size()==2&&v[1]=='.'))&&std::string("IpPrR").find(v[0])!=std::string::npos)pecState=v;}
}
const char *pecText(){if(!pecAvailable)return "Unavailable";if(pecState.empty())return "Unknown";switch(pecState[0]){case 'I':return "Idle";case 'p':return "Waiting play";case 'P':return "Playing";case 'r':return "Waiting record";case 'R':return "Recording";}return "Unknown";}
static bool pecSetup=false,pecEditing=false;
static std::string pecStored,pecActive,pecBuffer,pecRate,pecDraft;
static bool pecNumber(const std::string &v){return !v.empty()&&v.size()<=9&&v.find_first_not_of("0123456789")==std::string::npos&&strtol(v.c_str(),nullptr,10)<129600000;}
static void readPecSetup(){refreshPec();pecStored=cleanReply(command(":GXE7#"));pecActive=cleanReply(command(":VW#"));pecBuffer=cleanReply(command(":GXE8#"));pecRate=cleanReply(command(":GXE6#"));}
static void drawPecSetup(){
 tile(10,122,780,304);uiText(24,138,"PEC worm parameters");
 if(pecEditing){uiText(24,180,pecDraft.c_str());for(int i=0;i<10;i++)buttonUI(390+(i%4)*96,150+(i/4)*56,90,50,std::to_string(i).c_str());buttonUI(582,262,90,50,"DEL");buttonUI(24,320,155,48,"Accept");buttonUI(190,320,155,48,"Cancel");return;}
 uiText(24,180,("Stored: "+pecStored).c_str());uiText(24,210,("Active: "+pecActive).c_str());uiText(24,240,("Buffer: "+pecBuffer).c_str());uiText(24,270,("Steps/sec: "+pecRate).c_str());
 if(pecNumber(pecStored)&&pecNumber(pecActive)&&strtol(pecStored.c_str(),nullptr,10)!=strtol(pecActive.c_str(),nullptr,10))uiText(24,300,"Reboot required");
 buttonUI(410,174,350,48,("Edit: "+pecDraft).c_str());buttonUI(24,378,170,40,"Back");buttonUI(205,378,170,40,"Cancel");buttonUI(395,378,170,40,"Read");buttonUI(585,378,180,40,"Save");
}
static void pecSetupTouch(int x,int y){
 if(pecEditing){if(x>=390&&x<774&&y>=150&&y<318&&(x-390)%96<90&&(y-150)%56<50){int k=((y-150)/56)*4+(x-390)/96;if(k<10&&pecDraft.size()<9)pecDraft+=char('0'+k);else if(k==10&&!pecDraft.empty())pecDraft.pop_back();drawPage();return;}if(y>=320&&y<368){if(x>=24&&x<179){if(!pecNumber(pecDraft))return;pecEditing=false;}else if(x>=190&&x<345){pecDraft=pecStored;pecEditing=false;}drawPage();}return;}
 if(x>=410&&x<760&&y>=174&&y<222){pecEditing=true;drawPage();return;}
 
 if(y<378||y>=418)return;
 if(x>=24&&x<194){pecSetup=false;pecDraft.clear();drawPage();return;}
 if(x>=205&&x<375){pecDraft=pecStored;drawPage();return;}
 if(x>=395&&x<565){readPecSetup();drawPage();return;}
 if(x<585||x>=765)return;
 if(!running||!mounted||heldDirection||!pecNumber(pecDraft)){configResult("Invalid value / Save unavailable",false);return;}
 readPecSetup();if(!pecAvailable||pecState.empty()||pecState[0]!='I'||!pecNumber(pecStored)){configResult("PEC unavailable or not idle",false);return;}
 long wanted=strtol(pecDraft.c_str(),nullptr,10);bool ok=accepted(command((":SXE7,"+std::to_string(wanted)+"#").c_str()));readPecSetup();bool verified=ok&&pecNumber(pecStored)&&strtol(pecStored.c_str(),nullptr,10)==wanted;bool persisted=verified&&saveSnapshot();configResult(persisted?"Saved / verified; reboot required":"PEC save or verification failed",persisted);
}
void drawTrackingExtra(){
 if(pecSetup){drawPecSetup();return;}
 tile(10,122,780,304);uiText(24,138,"Base clock / PEC");uiText(420,138,pecText());
 for(int i=0;i<8;i++){if(i>=3&&!pecAvailable)continue;buttonUI(24+(i%3)*250,174+(i/3)*58,240,48,extraLabels[i],extraDraft==i);}
 buttonUI(524,290,240,48,"Read status");buttonUI(24,342,360,32,"Worm parameters");
 buttonUI(24,378,180,40,"Back");buttonUI(215,378,180,40,"Cancel edits");buttonUI(410,378,360,40,"Execute");
}
void trackingExtraTouch(int x,int y){
 if(pecSetup){pecSetupTouch(x,y);return;}
 if(x>=24&&x<384&&y>=342&&y<374){pecSetup=true;pecEditing=false;readPecSetup();pecDraft=pecStored;drawPage();return;}
 if(y>=378&&y<418){
  if(x>=24&&x<204){trackingExtra=false;extraDraft=-1;drawPage();return;}
  if(x>=215&&x<395){extraDraft=-1;configResult("Edits cancelled",true);return;}
  if(x>=410&&x<770){
   if(extraDraft<0){configResult("Select an action first",false);return;}
   if(!running||!mounted||heldDirection){configResult("Save unavailable",false);return;}
   int i=extraDraft;
   if(i>=3){refreshPec();if(!pecAvailable||pecState.empty()){configResult("PEC unavailable / unknown",false);return;}
    if((i==3||i==4||i==6||i==7)&&pecState[0]!='I'){configResult("Stop PEC first",false);return;}}
   auto r=command(extraCommands[i],true);
   if(r!="@QUEUED_NO_REPLY"){configResult("Command queue failed",false);return;}
   extraDraft=-1;
   // A following query gives status, not proof of execution of a blind command.
   refreshPec();bool persisted=saveSnapshot();
   configResult(persisted?"Queued; NV snapshot OK; check status":"Queued; NV save failed",persisted);return;
  }
 }
 if(x>=524&&x<764&&y>=290&&y<338){refreshPec();drawPage();return;}
 if(x>=24&&x<774&&y>=174&&y<348&&(x-24)%250<240&&(y-174)%58<48){int i=((y-174)/58)*3+(x-24)/250;if(i<8&&(i<3||pecAvailable)){extraDraft=i;drawPage();}}
}
static void readMountAdvanced();
static void mountDraftReset();
void drawTracking(){
 if(trackingExtra){drawTrackingExtra();return;}
 tile(10,122,780,304);buttonUI(275,126,235,40,"Mount advanced");uiText(24,138,"Tracking settings");buttonUI(524,126,240,40,"Clock / PEC");
 for(int i=0;i<9;i++)buttonUI(24+(i%3)*250,174+(i/3)*58,240,48,trackingLabels[i],(trackingDraft[trackingGroup(i)]==i||(i<4&&trackingDraft[0]<0&&trackingActual==i)));
 char rateInfo[80];if(trackingFrequencyKnown)snprintf(rateInfo,sizeof(rateInfo),"Active: %s / %.3f Hz%s",trackingActual>=0?trackingLabels[trackingActual]:"Custom",trackingHz,trackingDraft[0]>=0?" / edit pending":"");else snprintf(rateInfo,sizeof(rateInfo),"Tracking: %s / rate unverified",trackingText());uiText(24,350,rateInfo,0xffff,2);
 buttonUI(24,378,170,40,"Back");buttonUI(205,378,170,40,"Cancel");buttonUI(395,378,170,40,"Read");buttonUI(585,378,180,40,"Save");
}
void trackingTouch(int x,int y){
 if(trackingExtra){trackingExtraTouch(x,y);return;}
 if(x>=275&&x<510&&y>=126&&y<166){detailPage=16;mountDraftReset();readMountAdvanced();drawPage();return;}
 if(x>=524&&x<764&&y>=126&&y<166){trackingExtra=true;extraDraft=-1;refreshPec();drawPage();return;}
 if(y>=378&&y<418){
  if(x>=24&&x<194){detailPage=-1;drawPage();return;}
  if(x>=205&&x<375){for(int &v:trackingDraft)v=-1;configResult("Tracking edits cancelled",true);return;}
  if(x>=395&&x<565){readTrackingRate();configResult(trackingFrequencyKnown?"Tracking frequency read":statusValid()?"Tracking inactive or frequency unavailable":"Status unavailable",trackingFrequencyKnown);return;}
  if(x>=585&&x<765){
   if(!running||!mounted||heldDirection){configResult("Save unavailable",false);return;}
   bool ok=true,queued=false,changed=false;int wantedRate=trackingDraft[0];
   for(int &v:trackingDraft){if(v<0)continue;changed=true;bool blind=v<4;auto r=command(trackingCommands[v],blind);
    if(blind?r=="@QUEUED_NO_REPLY":accepted(r)){queued|=blind;v=-1;}else{ok=false;break;}}
   if(!changed){configResult("No tracking edits",true);return;}
   // A blind reply confirms queue acceptance only. Subsequent automatic NV snapshots remain active.
   bool persisted=saveSnapshot();
   readTrackingRate();bool verified=!queued||trackingActual==wantedRate;configResult(!persisted?"NV save failed":!ok?"Partial apply - check settings":!verified?"Rate not verified; check tracking / Read":"Tracking settings saved",ok&&persisted&&verified);return;
  }
 }
 if(x>=24&&x<774&&y>=174&&y<348&&(x-24)%250<240&&(y-174)%58<48){int i=((y-174)/58)*3+(x-24)/250;trackingDraft[trackingGroup(i)]=i;drawPage();}
}

// Test20: original SWS alignment protocol; no model computation on M7.
static int alignMax=0, alignCurrent=0, alignLast=0, alignChoice=0;
static bool alignKnown=false, alignCorrections=false;
static std::string alignCoefficients[13];
static const char alignKeys[]="012345678abcd";
static const char *alignLabels[]={"Axis 1 index","Axis 2 index","Polar altitude","Polar azimuth","Cone error","Orthogonality","Fork flexure","Declination flexure","Tube flexure","HA phase (deg)","HA amplitude","Dec phase (deg)","Dec amplitude"};
static void readAlignCoefficients(){for(int i=0;i<13;i++){char q[]={':','G','X','0',alignKeys[i],'#',0};auto r=command(q);if(!r.empty()&&r.back()=='#')r.pop_back();double n;alignCoefficients[i]=numberOK(r,n)?r:"--";}}
static std::string alignMount, alignAlt, alignAz;
static std::string alignRead(const char *q){auto r=command(q);if(!r.empty()&&r.back()=='#')r.pop_back();return r;}
static bool alignHas(char c){return alignMount.find(c)!=std::string::npos;}
static bool alignActiveUI(){return alignKnown&&alignCurrent>0&&alignCurrent<=alignLast;}
static bool alignIdle(){return alignMount.size()>3&&alignMount[0]!='@'&&alignHas('N')&&!alignHas('I')&&!alignHas('h')&&!alignHas('g')&&!alignHas('G')&&!alignHas('f')&&(!alignHas('P')||alignHas('p'));}
static bool alignEquatorial(){return alignHas('E')||alignHas('K')||alignHas('k');}
void refreshAlignment(){
 auto r=alignRead(":A?#");alignKnown=r.size()==3&&r[0]>='1'&&r[0]<='9'&&r[1]>='0'&&r[1]<=':'&&r[2]>='0'&&r[2]<='9'&&r[2]<=r[0];
 alignMax=alignKnown?r[0]-'0':0;alignCurrent=alignKnown?r[1]-'0':0;alignLast=alignKnown?r[2]-'0':0;
 if(alignChoice>alignMax)alignChoice=0;
 alignMount=alignRead(":GU#");alignAlt=alignAz="--";
 if(alignMax>1){auto a=alignRead(":GX02#"),b=alignRead(":GX03#");double n;if(numberOK(a,n))alignAlt=a;if(numberOK(b,n))alignAz=b;}
}
void drawAlignment(){
 tile(10,122,780,304);
 if(alignCorrections){uiText(24,138,"Model corrections (arcsec unless noted)");for(int i=0;i<13;i++){int x=24+(i/7)*380,y=166+(i%7)*28;auto v=std::string(alignLabels[i])+": "+alignCoefficients[i];uiText(x,y,v.c_str());}buttonUI(24,378,180,40,"Back");buttonUI(215,378,180,40,"Read status");return;}
 uiText(24,138,"Alignment / pointing model");
 char b[80];if(alignKnown)snprintf(b,sizeof(b),"Max %d | accepted %d | target %d",alignMax,alignCurrent>0?alignCurrent-1:0,alignLast);else snprintf(b,sizeof(b),"Alignment unavailable - Read status");uiText(24,166,b);
 for(int i=1;i<=alignMax;i++){char n[4];snprintf(n,sizeof(n),"%d",i);buttonUI(24+(i-1)*82,198,74,40,n,alignChoice==i);}
 buttonUI(24,250,180,44,"Start align");buttonUI(215,250,180,44,"Add star");buttonUI(410,250,180,44,"STOP");buttonUI(600,250,164,44,"Read status");
 if(alignMax>1){auto v=std::string("Alt: ")+alignAlt+"  Az: "+alignAz+" arcsec (raw)";uiText(24,310,v.c_str());buttonUI(24,334,370,36,"Model corrections");buttonUI(215,378,180,40,"Save model");if(alignEquatorial())buttonUI(410,378,350,40,"Refine polar (GoTo)");}
 buttonUI(24,378,180,40,"Back");
}
void alignmentTouch(int x,int y){
 if(alignCorrections){if(y>=378&&y<418&&x>=24&&x<204){alignCorrections=false;drawPage();}else if(y>=378&&y<418&&x>=215&&x<395){readAlignCoefficients();drawPage();}return;}
 if(alignMax>1&&y>=334&&y<370&&x>=24&&x<394){readAlignCoefficients();alignCorrections=true;drawPage();return;}
 if(y>=198&&y<238&&x>=24&&x<762&&(x-24)%82<74){int n=(x-24)/82+1;if(n<=alignMax){alignChoice=n;drawPage();}return;}
 if(y>=378&&y<418&&x>=24&&x<204){detailPage=1;drawPage();return;}
 if(y>=250&&y<294&&x>=410&&x<590){RPC.call("handStop",1).as<int>();configResult("STOP requested",true);return;}
 bool start=y>=250&&y<294&&x>=24&&x<204, accept=y>=250&&y<294&&x>=215&&x<395, read=y>=250&&y<294&&x>=600&&x<764, save=y>=378&&y<418&&x>=215&&x<395, polar=y>=378&&y<418&&x>=410&&x<760;
 if(!(start||accept||read||save||polar))return;
 refreshAlignment();if(read){configResult("Alignment status refreshed",alignKnown);return;}
 if(!alignKnown||!alignIdle()){configResult("Mount not ready / moving / parked",false);return;}
 bool tracking=!alignHas('n');
 if(start){stopGpsAuto("Auto skipped - alignment requested");if(tracking||!alignHas('H')||alignChoice<1||alignActiveUI()){configResult("Home, tracking off, select stars",false);return;}char q[]={':','A',char('0'+alignChoice),'#',0};bool ok=accepted(command(q));refreshAlignment();configResult(ok&&alignActiveUI()?"Alignment started":"Start not verified",ok&&alignActiveUI());return;}
 if(accept){if(!tracking||!alignActiveUI()){configResult("No active alignment",false);return;}int before=alignCurrent;bool ok=accepted(command(":A+#"));refreshAlignment();bool verified=ok&&alignKnown&&alignCurrent>before;configResult(verified?"Star accepted":"Accept not verified; read status",verified);return;}
 if(save){if(alignMax<2||alignActiveUI()||alignCurrent<2||!mounted||!running){configResult("No completed model / USB unavailable",false);return;}bool ok=accepted(command(":AW#"));bool nv=ok&&saveSnapshot();configResult(nv?"Model write accepted; NV verified":"Model save failed",nv);return;}
 if(polar){if(alignMax<2||!alignEquatorial()||!tracking||alignActiveUI()||alignCurrent<2){configResult("Polar refine unavailable",false);return;}auto r=alignRead(":MP#");configResult(r=="0"?"Polar GoTo accepted; adjust mount":"Polar GoTo rejected",r=="0");}
}

void libraryRead(){
 libraryFree=cleanReply(command(":L?#"));
 libraryCurrent=cleanReply(command(":LI#"));
}
void librarySelect(){
 auto q=std::string(":Lo")+std::to_string(libraryCatalog)+"#";
 librarySelected=accepted(command(q.c_str()));
 if(librarySelected)libraryRead();else libraryCurrent="Catalog rejected";
}
void librarySave(){
 if(!running||!mounted||heldDirection||!librarySelected){configResult("Select catalog / USB required",false);return;}
 auto name=drafts[5][1],type=drafts[5][2],ra=drafts[5][3],de=drafts[5][4];
 const std::string types=",UNK,OC,GC,PN,DN,SG,EG,IG,KNT,SNR,GAL,CN,STR,PLA,CMT,AST,";
 if(name.empty()||name.size()>11||name[0]=='$'||name.find_first_of(",#:")!=std::string::npos||type.empty()||type.size()>3||type.find(',')!=std::string::npos||types.find(","+type+",")==std::string::npos||!coordOK(ra,false)||!coordOK(de,true)){configResult("Check name, type and coordinates",false);return;}
 if(!accepted(command((":Sr"+ra+"#").c_str()))||!accepted(command((":Sd"+de+"#").c_str()))){configResult("Target rejected",false);return;}
 bool ok=accepted(command((":LW"+name+","+type+"#").c_str()));
 bool nv=ok&&saveSnapshot();libraryRead();
 if(ok)for(int i=1;i<=4;i++)drafts[5][i].clear();
 configResult(nv?"Object write accepted; NV verified":ok?"Object written; USB save failed":"Object write rejected",nv);
}
// USB catalog files: name,type,RA,DEC (coordinates of date, not J2000).
static int usbCat=-1, usbIndex=0, usbMenu=0;
static bool usbSearching=false, usbEditing=false, usbDeleteConfirm=false;

static bool usbLegacy=false, usbAdding=false, usbObjectOK=false;
static std::string usbObject[4], usbMessage;
static const char *usbCatNames[]={"Named Stars","Bright Stars","Messier","NGC","IC","User Objects","Solar System","Caldwell","Herschel 400","Collinder"};
static const char *usbCatPaths[]={"/usb/NamedStars.csv","/usb/BrightStars.csv","/usb/Messier.csv","/usb/NGC.csv","/usb/IC.csv","/usb/UserObjects.csv",nullptr,"/usb/Caldwell.csv","/usb/Herschel400.csv","/usb/Collinder.csv"};
static bool usbParse(char *line,std::string *out){
 char *p=line; for(int i=0;i<4;i++){char *q=strchr(p,',');if(i<3){if(!q)return false;*q=0;}else if(q)return false;out[i]=p;if(i<3)p=q+1;}
 return !out[0].empty()&&out[0].size()<=24&&out[1].size()<=24&&coordOK(out[2],false)&&coordOK(out[3],true);
}
static bool catalogDate(int &d,int &m,int &y){
 auto v=cleanReply(command(":GX81#")); int yy=0;
 if(sscanf(v.c_str(),"%d/%d/%d",&m,&d,&yy)!=3||m<1||m>12||d<1||d>31||yy<0||yy>99)return false;
 y=2000+yy;return true;
}
static bool catalogFormat(EquatorialCoordinates c,std::string &ra,std::string &de){
 if(!isfinite(c.ra)||!isfinite(c.dec)||fabs(c.dec)>90)return false;
 long r=lround(fmod(c.ra+48.0,24.0)*3600)%86400, d=lround(fabs(c.dec)*3600);char a[20],b[20];
 snprintf(a,sizeof(a),"%02ld:%02ld:%02ld",r/3600,r/60%60,r%60);snprintf(b,sizeof(b),"%c%02ld*%02ld:%02ld",c.dec<0?'-':'+',d/3600,d/60%60,d%60);ra=a;de=b;return true;
}
static bool catalogConvert(std::string &ra,std::string &de){
 int d,m,y,h,n,t,a,b,c; if(!catalogDate(d,m,y)||sscanf(ra.c_str(),"%d:%d:%d",&h,&n,&t)!=3||sscanf(de.c_str()+1,"%d*%d:%d",&a,&b,&c)!=3)return false;
 EquatorialCoordinates p; p.ra=h+n/60.0+t/3600.0;p.dec=(a+b/60.0+c/3600.0)*(de[0]=='-'?-1:1);
 return catalogFormat(Ephemeris::equatorialEquinoxToEquatorialJNowAtDateAndTime(p,2000,d,m,y,0,0,0),ra,de);
}
static bool solarRead(){
 static const char *names[]={"Sun","Mercury","Venus","Mars","Jupiter","Saturn","Uranus","Neptune","Moon"};
 static const SolarSystemObjectIndex ids[]={Sun,Mercury,Venus,Mars,Jupiter,Saturn,Uranus,Neptune,EarthsMoon};
 int d,m,y,h,n,t; double lat,lon;
 auto utc=cleanReply(command(":GX80#"));
 if(!running||usbIndex<0||usbIndex>=9||!catalogDate(d,m,y)||sscanf(utc.c_str(),"%d:%d:%d",&h,&n,&t)!=3||h<0||h>23||n<0||n>59||t<0||t>59||!siteAngle(cleanReply(command(":Gt#")),true,lat)||!siteAngle(cleanReply(command(":Gg#")),false,lon)){usbMessage="UTC / site unavailable";return false;}
 Ephemeris eph; eph.setLocationOnEarth(lat,lon);eph.flipLongitude(true);eph.setAltitude(100);
 auto obj=eph.solarSystemObjectAtDateAndTime(ids[usbIndex],d,m,y,h,n,t);
 usbObject[0]=names[usbIndex];usbObject[1]="Solar System";
 if(!catalogFormat(obj.equaCoordinates,usbObject[2],usbObject[3])){usbMessage="Ephemeris failed";return false;}
 usbMessage="JNow - UTC / site from OnStep";return true;
}
static std::string usbLower(std::string v){std::string r;for(char c:v){if(c==' '||c=='\t')continue;if(c>='A'&&c<='Z')c+=32;r+=c;}return r;}
static bool usbSearch(const std::string &query){
 if(!mounted||usbCat<0||usbCat>=10||usbCat==6)return false;
 auto q=usbLower(query);if(q.empty()){usbMessage="Empty search";return false;}
 FILE *f=fopen(usbCatPaths[usbCat],"r");if(!f){usbMessage="Catalog file not found";return false;}
 char b[160];int n=0,found=-1,best=0;
 while(fgets(b,sizeof(b),f)){b[strcspn(b,"\r\n")]=0;std::string v[4];if(!usbParse(b,v))continue;auto name=usbLower(v[0]);int rank=0;
 if(name==q)rank=3;else if(name.compare(0,q.size(),q)==0&&q.back()>='0'&&q.back()<='9'&&name.size()>q.size()&&!(name[q.size()]>='0'&&name[q.size()]<='9'))rank=2;else if(name.find(q)!=std::string::npos)rank=1;
 if(rank>best){best=rank;found=n;}++n;if(rank==3)break;}
 fclose(f);if(found>=0)usbIndex=found;else usbMessage="No matching object";return found>=0;
}
static void usbReadObject(){
 usbObjectOK=false;usbMessage="No object";if(usbCat==6){usbObjectOK=solarRead();return;}if(!mounted){usbMessage="USB not mounted";return;}if(usbCat<0||usbCat>=10||!usbCatPaths[usbCat])return;
 FILE *f=fopen(usbCatPaths[usbCat],"r");if(!f){usbMessage="Catalog file not found";return;}
 char b[160];int n=0;while(fgets(b,sizeof(b),f)){if(!strchr(b,'\n')&&!feof(f)){int c;while((c=fgetc(f))!=EOF&&c!='\n'){}continue;}b[strcspn(b,"\r\n")]=0;std::string v[4];if(!usbParse(b,v))continue;if(n++==usbIndex){for(int i=0;i<4;i++)usbObject[i]=v[i];usbObjectOK=true;break;}}
 fclose(f);if(usbObjectOK)usbMessage=usbCat==5?"Coordinates of date":"J2000 - converted on Use target";else usbMessage="End / no valid objects";
}
// Rewrite only UserObjects, preserving the original until the replacement is closed.
static bool usbReplaceUser(bool removeObject,const std::string &record){
 const char *path=usbCatPaths[5],*tmp="/usb/UserObjects.tmp",*bak="/usb/UserObjects.bak";
 FILE *in=fopen(path,"r");if(!in)return false;
 FILE *out=fopen(tmp,"w");if(!out){fclose(in);return false;}
 char line[160];int n=0;bool ok=true,found=false;
 while(fgets(line,sizeof(line),in)){char copy[160];strcpy(copy,line);copy[strcspn(copy,"\r\n")]=0;std::string v[4];bool valid=usbParse(copy,v);if(valid&&n++==usbIndex){found=true;if(!removeObject&&fputs(record.c_str(),out)<0)ok=false;}else if(fputs(line,out)<0)ok=false;}
 if(ferror(in))ok=false;fclose(in);if(fclose(out)!=0)ok=false;
 if(!ok||!found){remove(tmp);return false;}
 // Do not overwrite an existing recovery backup.
 FILE *old=fopen(bak,"r");if(old){fclose(old);remove(tmp);return false;}
 if(rename(path,bak)!=0){remove(tmp);return false;}
 if(rename(tmp,path)!=0){rename(bak,path);return false;}
 remove(bak);return true;
}
static void usbSaveObject(){
 auto a=drafts[5][1],b=drafts[5][2],c=drafts[5][3],d=drafts[5][4];
 if(!mounted||a.empty()||b.empty()||a.size()>24||b.size()>24||a.find_first_of(",\r\n")!=std::string::npos||b.find_first_of(",\r\n")!=std::string::npos||!coordOK(c,false)||!coordOK(d,true)){configResult("Check USB, name, type, RA and DEC",false);return;}
 if(usbEditing){bool ok=usbReplaceUser(false,a+","+b+","+c+","+d+"\n");if(ok){usbAdding=false;usbEditing=false;usbReadObject();}configResult(ok?"User object updated":"USB update failed",ok);return;}
 FILE *f=fopen(usbCatPaths[5],"a");if(!f){configResult("User file open failed",false);return;}bool ok=fprintf(f,"%s,%s,%s,%s\n",a.c_str(),b.c_str(),c.c_str(),d.c_str())>0; if(fclose(f)!=0)ok=false;
 if(ok){usbAdding=false;usbIndex=0;usbReadObject();for(int i=1;i<=4;i++)drafts[5][i].clear();}configResult(ok?"User object saved to USB":"USB write failed",ok);
}
static void drawUsbLibrary(){
 tile(10,122,780,304);uiText(24,138,"Object Library / USB");
 if(usbCat<0){for(int i=0;i<8;i++){int j=usbMenu*8+i;if(j<10)buttonUI(24+(i%2)*380,174+(i/2)*49,360,43,usbCatNames[j]);else if(j==10)buttonUI(24+(i%2)*380,174+(i/2)*49,360,43,"OnStep library");}buttonUI(24,378,170,40,"Back");buttonUI(395,378,170,40,usbMenu?"Previous page":"Next page");return;}
 if(usbDeleteConfirm){uiText(24,174,"Delete selected user object?");uiText(24,220,usbObject[0].c_str());buttonUI(205,378,170,40,"Cancel");buttonUI(585,378,180,40,"Delete");return;}
 uiText(24,174,usbCatNames[usbCat]);{uiText(24,210,usbMessage.c_str());if(usbObjectOK){uiText(24,240,usbObject[0].c_str());uiText(404,240,usbObject[1].c_str());uiText(24,270,usbObject[2].c_str());uiText(404,270,usbObject[3].c_str());buttonUI(404,321,360,43,"Use target");if(usbCat==5){buttonUI(404,280,170,36,"Edit object");buttonUI(585,280,180,36,"Delete object");}}buttonUI(24,321,170,43,"Previous");buttonUI(205,321,170,43,"Next");if(usbCat==5)buttonUI(585,378,180,40,"Add object");buttonUI(395,378,170,40,"Read");if(usbCat!=6)buttonUI(205,378,170,40,"Search");}buttonUI(24,378,170,40,"Back");
}
static void usbLibraryTouch(int x,int y){
 if(usbDeleteConfirm){if(y>=378&&y<418){if(x>=205&&x<375){usbDeleteConfirm=false;drawPage();}else if(x>=585&&x<765){usbDeleteConfirm=false;bool ok=mounted&&usbReplaceUser(true,"");if(ok){usbReadObject();if(!usbObjectOK&&usbIndex>0){--usbIndex;usbReadObject();}}configResult(ok?"User object deleted":"USB delete failed",ok);}}return;}
 if(usbCat==5&&usbObjectOK&&y>=280&&y<316){if(x>=404&&x<574){usbAdding=true;usbEditing=true;for(int i=1;i<=4;i++)drafts[5][i]=usbObject[i-1];drawPage();return;}if(x>=585&&x<765){usbDeleteConfirm=true;drawPage();return;}}

 if(y>=378&&y<418&&x>=24&&x<194){if(usbCat<0)detailPage=-1;else usbCat=-1;drawPage();return;}
 if(usbCat<0){if(y>=378&&y<418&&x>=395&&x<565){usbMenu=1-usbMenu;drawPage();return;}if(x>=24&&x<764&&y>=174&&y<364&&(x-24)%380<360&&(y-174)%49<43){int i=usbMenu*8+((y-174)/49)*2+(x-24)/380;if(i==10){usbLegacy=true;librarySelect();}else if(i<10){usbCat=i;usbIndex=0;usbReadObject();}drawPage();}return;}

 if(y>=378&&y<418){if(x>=205&&x<375&&usbCat!=6){usbSearching=true;editRow=1;alpha=true;alphaPage=0;editValue.clear();invalidInput=false;}else if(x>=395&&x<565)usbReadObject();else if(x>=585&&x<765&&usbCat==5){usbAdding=true;usbEditing=false;for(int i=1;i<=4;i++)drafts[5][i].clear();}drawPage();return;}
 if(y>=321&&y<364){if(x>=24&&x<194){if(usbIndex>0)--usbIndex;usbReadObject();}else if(x>=205&&x<375&&usbObjectOK&&(usbCat!=6||usbIndex<8)){++usbIndex;usbReadObject();}else if(x>=404&&x<764&&usbObjectOK){if(usbCat==6&&!solarRead()){usbObjectOK=false;drawPage();return;}auto ra=usbObject[2],de=usbObject[3];if(usbCat!=5&&usbCat!=6&&!catalogConvert(ra,de)){usbMessage="UTC date / conversion failed";}else{drafts[4][0]=ra;drafts[4][1]=de;detailPage=4;}}drawPage();}
}
static int focusId=0;
static std::string focusPos,focusStatus,focusMin,focusMax;
void focusRead(){
 auto a=cleanReply(command(":FA#"));
 focusId=(a.size()==1&&a[0]>='1'&&a[0]<='6')?a[0]-'0':0;
 focusPos.clear();focusStatus.clear();focusMin.clear();focusMax.clear();
 if(focusId){focusPos=cleanReply(command(":FG#"));focusStatus=cleanReply(command(":FT#"));focusMin=cleanReply(command(":FI#"));focusMax=cleanReply(command(":FM#"));}
}
static int focusSettingsId=0;
static std::string focusSettings[4],focusTemp;
static const char *focusCodes[]={":Fb",":FC",":Fd",":Fc"};
void focusSettingsRead(){
 for(int i=0;i<4;i++){auto q=std::string(focusCodes[i])+"#";focusSettings[i]=cleanReply(command(q.c_str()));}
 focusTemp=cleanReply(command(":Ft#"));
}
void drawFocusSettings(){
 tile(10,122,780,304);uiText(24,138,"Focuser settings");
 auto h=std::string("Focuser ")+std::to_string(focusSettingsId)+" | Temp "+focusTemp;uiText(310,138,h.c_str());
 for(int i=0;i<4;i++){int y=174+i*49;buttonUI(24,y,360,43,detailLabels[13][i]);auto v=draft(13,i).empty()?focusSettings[i]:draft(13,i)+" *";uiText(420,y+12,v.c_str());}
 buttonUI(24,378,170,40,"Back");buttonUI(205,378,170,40,"Cancel");buttonUI(395,378,170,40,"Read");buttonUI(585,378,180,40,"Save");
}
void focusSettingsTouch(int x,int y){
 if(y>=378&&y<418){
 if(x>=24&&x<194){for(int i=0;i<4;i++)draft(13,i).clear();detailPage=7;focusRead();drawPage();return;}
 if(x>=205&&x<375){for(int i=0;i<4;i++)draft(13,i).clear();drawPage();return;}
 if(x>=395&&x<565){focusRead();if(focusId==focusSettingsId)focusSettingsRead();drawPage();return;}
 if(x<585||x>=765)return;
 focusRead();if(focusId!=focusSettingsId||focusStatus.empty()||focusStatus[0]!='S'||!mounted||!running){configResult("Focuser changed / moving / USB unavailable",false);return;}
 bool any=false,ok=true;
 for(int i=0;i<4;i++)if(!draft(13,i).empty()){any=true;if(!validDraft(13,i,draft(13,i))){configResult("Invalid setting",false);return;}}
 if(!any){configResult("No changes",true);return;}
 for(int i=0;i<4;i++){auto v=draft(13,i);if(v.empty())continue;auto q=std::string(focusCodes[i])+v+"#";if(!accepted(command(q.c_str()))){ok=false;break;}}
 bool nv=saveSnapshot();focusSettingsRead();
 for(int i=0;i<4;i++){if(draft(13,i).empty())continue;double a,b;if(numberOK(draft(13,i),a)&&numberOK(focusSettings[i],b)&&fabs(a-b)<0.00002){if(nv)draft(13,i).clear();}else ok=false;}
 configResult(ok&&nv?"Settings saved / readback verified":"Partial apply / readback or USB failed",ok&&nv);return;
 }
 if(x>=24&&x<384&&y>=174&&y<364){int i=(y-174)/49;if(i<4&&(y-174)%49<43){editRow=i;alpha=false;alphaPage=0;invalidInput=false;editValue=draft(13,i).empty()?focusSettings[i]:draft(13,i);drawPage();}}
}
void drawFocus(){
 tile(10,122,780,304);uiText(24,138,"Focuser");
 if(!focusId){uiText(24,185,"No active focuser / no response");}
 else {
 auto v=std::string("Focuser ")+std::to_string(focusId)+" | "+focusPos+" um | "+focusStatus;uiText(220,138,v.c_str());
 buttonUI(24,174,360,43,"Next available focuser");buttonUI(404,174,360,43,"STOP focuser");
 buttonUI(24,223,360,43,"Target position (um)");auto t=draft(7,1);if(!t.empty())uiText(250,237,t.c_str(),muted(),1);
 buttonUI(404,223,360,43,"GoTo target");
 buttonUI(24,272,360,43,"GoTo rate slower");buttonUI(404,272,360,43,"GoTo rate faster");
 buttonUI(24,321,360,43,"Home / step movement");buttonUI(404,321,360,43,"Settings");
 }
 buttonUI(24,378,180,40,"Back");buttonUI(410,378,360,40,"Read status");
}
void focusTouch(int x,int y){
 if(y>=378&&y<418){if(x>=24&&x<204){detailPage=-1;draft(7,1).clear();drawPage();}else if(x>=410&&x<770){focusRead();drawPage();}return;}
 if(!focusId)return;
 bool left=x>=24&&x<384,right=x>=404&&x<764;
 if(y>=174&&y<217&&right){auto r=command(":FQ#",true);configResult(r=="@QUEUED_NO_REPLY"?"Stop queued":"Stop request failed",r=="@QUEUED_NO_REPLY");return;}
 if(y>=174&&y<217&&left){focusRead();if(!focusId){drawPage();return;}if(focusStatus.empty()||focusStatus[0]!='S'){configResult("Stop focuser first",false);return;}int initial=focusId;for(int j=1;j<6;j++){int n=(initial-1+j)%6+1;auto q=std::string(":FA")+std::to_string(n)+"#";if(accepted(command(q.c_str())))break;}draft(7,1).clear();focusRead();drawPage();return;}
 if(y>=223&&y<266&&left){editRow=1;alpha=false;alphaPage=0;invalidInput=false;editValue=draft(7,1);if(editValue.empty())editValue=focusPos;drawPage();return;}
 if(y>=223&&y<266&&right){int initial=focusId;focusRead();double n,lo,hi;if(focusId!=initial||!numberOK(draft(7,1),n)||!numberOK(focusMin,lo)||!numberOK(focusMax,hi)||n!=floor(n)||n<lo||n>hi||n< -500000||n>500000){configResult("Invalid target / focuser changed",false);return;}auto q=std::string(":FS")+std::to_string((long)n)+"#";bool ok=accepted(command(q.c_str()));if(ok)draft(7,1).clear();configResult(ok?"Target accepted":"Target rejected",ok);return;}
 if(y>=272&&y<315&&(left||right)){focusRead();if(focusStatus.size()!=2||focusStatus[0]!='S'||focusStatus[1]<'1'||focusStatus[1]>'5'){configResult("Stop focuser / read rate first",false);return;}int rate=focusStatus[1]-'0'+(left?-1:1);if(rate<1||rate>5)return;char q[]={':','F',char('4'+rate),'#',0};auto r=command(q,true);focusRead();configResult(r=="@QUEUED_NO_REPLY"?"Rate requested; check status":"Rate request failed",r=="@QUEUED_NO_REPLY");return;}
 if(y>=321&&y<364&&left){detailPage=14;focusRead();drawPage();return;}
 if(y>=321&&y<364&&right){focusRead();if(!focusId){drawPage();return;}focusSettingsId=focusId;for(int i=0;i<4;i++)draft(13,i).clear();focusSettingsRead();detailPage=13;drawPage();}
}
void drawFocusHome(){
 tile(10,122,780,304);uiText(24,138,"Focuser home / bounded steps");
 if(focusId){auto v=std::string("Position: ")+focusPos+" | "+focusStatus;uiText(24,165,v.c_str());
 buttonUI(24,200,360,43,"Go to home");buttonUI(404,200,360,43,"STOP focuser");
 buttonUI(24,250,360,43,"Step -10 um");buttonUI(404,250,360,43,"Step +10 um");}
 buttonUI(24,378,180,40,"Back");buttonUI(410,378,360,40,"Read status");
}
void focusHomeTouch(int x,int y){
 if(y>=378&&y<418){if(x>=24&&x<204)detailPage=7;else if(x<410||x>=770)return;focusRead();drawPage();return;}
 bool left=x>=24&&x<384,right=x>=404&&x<764;
 if(y>=200&&y<243&&right){auto r=command(":FQ#",true);configResult(r=="@QUEUED_NO_REPLY"?"Stop queued":"Stop failed",r=="@QUEUED_NO_REPLY");return;}
 int initial=focusId;focusRead();if(!initial||focusId!=initial||focusStatus.empty()||focusStatus[0]!='S'){configResult("Focuser changed / moving",false);return;}
 if(y>=200&&y<243&&left){auto r=command(":Fh#",true);configResult(r=="@QUEUED_NO_REPLY"?"Home queued; read status":"Home request failed",r=="@QUEUED_NO_REPLY");return;}
 if(y>=250&&y<293&&(left||right)){double n,lo,hi;if(!numberOK(focusPos,n)||!numberOK(focusMin,lo)||!numberOK(focusMax,hi)){configResult("Position / limits unavailable",false);return;}n+=left?-10:10;if(n<lo||n>hi||n< -500000||n>500000||n!=floor(n)){configResult("Step outside limits",false);return;}auto q=std::string(":FS")+std::to_string((long)n)+"#";bool ok=accepted(command(q.c_str()));configResult(ok?"Step accepted":"Step rejected",ok);}
}

static std::string rotAvail,rotPos,rotStatus,rotMin,rotMax,rotBack,rotRate;
static bool rotExtra=false;
static int rotConfirm=0;
void rotRead(){
 rotAvail=cleanReply(command(":GX98#"));rotPos.clear();rotStatus.clear();rotMin.clear();rotMax.clear();rotBack.clear();rotRate.clear();
 if(rotAvail!="R"&&rotAvail!="D")return;
 rotPos=cleanReply(command(":rG#"));rotStatus=cleanReply(command(":rT#"));rotMin=cleanReply(command(":rI#"));rotMax=cleanReply(command(":rM#"));rotBack=cleanReply(command(":rb#"));rotRate=cleanReply(command(":rW#"));
}
void drawRot(){
 tile(10,122,780,304);uiText(24,138,"Rotator");
 if(rotExtra){
  if(rotAvail=="R"||rotAvail=="D"){
   auto v=rotPos+" | "+rotStatus+" | "+rotRate+" deg/s";uiText(24,165,v.c_str());
   if(rotConfirm){uiText(24,210,rotConfirm==1?"Set current position to zero?":"Set current position to half travel?");buttonUI(24,272,360,43,"Cancel");buttonUI(404,272,360,43,"Confirm reference");}
   else {if(rotAvail=="D"){buttonUI(24,200,360,43,rotStatus.find('R')==std::string::npos?"Reverse: OFF":"Reverse: ON");buttonUI(404,200,360,43,"Go to parallactic angle");}
    buttonUI(24,250,360,43,"Set zero reference");buttonUI(404,250,360,43,"Set half travel reference");}
   if(rotAvail=="D"&&!rotConfirm)buttonUI(24,321,360,43,"Toggle derotation");buttonUI(404,321,360,43,"STOP / derotation OFF");
  }else uiText(24,185,"No rotator / no response");
  buttonUI(24,378,180,40,"Back");buttonUI(215,378,180,40,"Read status");return;
 }
 if(rotAvail!="R"&&rotAvail!="D")uiText(24,185,"No rotator / no response");else{
 auto v=rotPos+" deg | "+rotStatus;uiText(230,138,v.c_str());
 auto t=std::string("Target deg: ")+draft(6,1);buttonUI(24,174,360,43,t.c_str());buttonUI(404,174,360,43,"Go to target");
 buttonUI(24,223,360,43,"Rate -");buttonUI(404,223,360,43,"Rate +");
 auto b=std::string("Backlash steps: ")+(draft(6,3).empty()?rotBack:draft(6,3));buttonUI(24,272,360,43,b.c_str());buttonUI(404,272,360,43,"More / derotation");
 buttonUI(24,321,360,43,"Home / half travel");buttonUI(404,321,360,43,"STOP rotator");
 }
 buttonUI(24,378,170,40,"Back");buttonUI(205,378,170,40,"Cancel");buttonUI(395,378,170,40,"Read");buttonUI(585,378,180,40,"Save");
}
void rotTouch(int x,int y){
 bool left=x>=24&&x<384,right=x>=404&&x<764;
 if(rotExtra){
  if(y>=378&&y<418){rotConfirm=0;if(x>=24&&x<204)rotExtra=false;else if(x<215||x>=395)return;rotRead();drawPage();return;}
  if(y>=321&&y<364&&right){rotConfirm=0;auto a=command(":r-#",true);auto b=command(":rQ#",true);rotRead();configResult("Stop / derotation off requested",a=="@QUEUED_NO_REPLY"&&b=="@QUEUED_NO_REPLY");return;}
  rotRead();if(rotAvail!="R"&&rotAvail!="D"){rotConfirm=0;drawPage();return;}
  if(rotStatus.empty()||rotStatus[0]!='S'){rotConfirm=0;configResult("Stop rotator first",false);return;}
  bool der=rotStatus.find('D')!=std::string::npos;const char *q=nullptr;
  if(rotConfirm){if(y>=272&&y<315&&left){rotConfirm=0;drawPage();return;}if(y>=272&&y<315&&right&&!der){q=rotConfirm==1?":rZ#":":rF#";}rotConfirm=0;}
  else if(y>=200&&y<243&&rotAvail=="D"){if(left)q=":rR#";else if(right&&!der)q=":rP#";}
  else if(y>=250&&y<293&&(left||right)&&!der){rotConfirm=left?1:2;drawPage();return;}
  else if(y>=321&&y<364&&left&&rotAvail=="D")q=der?":r-#":":r+#";
  if(q){bool ok=command(q,true)=="@QUEUED_NO_REPLY";rotRead();configResult(ok?"Requested; verify position / status":"Request failed",ok);}else drawPage();return;
 }
 if(y>=272&&y<315&&right){rotExtra=true;rotConfirm=0;rotRead();drawPage();return;}
 if(y>=378&&y<418&&x>=24&&x<194){draft(6,1).clear();draft(6,3).clear();detailPage=-1;drawPage();return;}
 if(y>=378&&y<418&&x>=205&&x<375){draft(6,1).clear();draft(6,3).clear();drawPage();return;}
 if(y>=378&&y<418&&x>=395&&x<565){rotRead();drawPage();return;}
 if(y>=321&&y<364&&right){auto r=command(":rQ#",true);configResult("STOP requested",r=="@QUEUED_NO_REPLY");return;}
 rotRead();if(rotAvail!="R"&&rotAvail!="D"){drawPage();return;}
 if(left&&((y>=174&&y<217)||(y>=272&&y<315))){editRow=y<217?1:3;alpha=false;alphaPage=0;invalidInput=false;editValue=draft(6,editRow);if(editRow==3&&editValue.empty())editValue=rotBack;drawPage();return;}
 if(rotStatus.empty()||rotStatus[0]!='S'){configResult("Stop rotator first",false);return;}
 const char *q=nullptr;char buf[32];
 if(y>=174&&y<217&&right){double n,lo,hi;if(!numberOK(draft(6,1),n)||!numberOK(rotMin,lo)||!numberOK(rotMax,hi)||fabs(n)>360||n<lo||n>hi||rotStatus.find('D')!=std::string::npos){configResult("Invalid target / derotation active",false);return;}long m=lround(fabs(n)*60);double actual=(n<0?-1:1)*m/60.0;if(actual<lo||actual>hi){configResult("Rounded target outside limits",false);return;}snprintf(buf,sizeof(buf),":rS%c%03ld*%02ld#",n<0?'-':'+',m/60,m%60);bool ok=accepted(command(buf));if(ok)draft(6,1).clear();configResult(ok?"Target accepted":"Target rejected",ok);return;}
 if(y>=223&&y<266&&(left||right)){int rate=rotStatus.back()-'0';if(rate<1||rate>5)return;rate+=left?-1:1;if(rate<1||rate>5)return;snprintf(buf,sizeof(buf),":r%d#",rate+4);q=buf;}
 if(y>=378&&y<418&&x>=585&&x<765){double n;if(!mounted||!running||!numberOK(draft(6,3),n)||n<0||n>10000||n!=floor(n)){configResult("Invalid backlash / USB unavailable",false);return;}snprintf(buf,sizeof(buf),":rb%ld#",(long)n);bool ok=accepted(command(buf));rotRead();double actual;bool read=numberOK(rotBack,actual)&&actual==n;bool nv=ok&&saveSnapshot();if(ok&&read&&nv)draft(6,3).clear();configResult(ok&&read&&nv?"Backlash saved / verified":"Backlash apply / readback / USB failed",ok&&read&&nv);return;}
 if(y>=321&&y<364&&left&&rotStatus.find('D')==std::string::npos)q=":rC#";
 
 if(q){bool ok=command(q,true)=="@QUEUED_NO_REPLY";rotRead();configResult(ok?"Requested; check status":"Request failed",ok);}
}


static std::string auxMask,auxName,auxValue;
static int auxId=0,auxType=0;
void auxRead(bool next=false){
 auxMask=cleanReply(command(":GXY0#"));auxName.clear();auxValue.clear();auxType=0;
 if(auxMask.size()!=8||auxMask.find_first_not_of("01")!=std::string::npos){auxId=0;return;}
 if(next||auxId<1||auxId>8||auxMask[auxId-1]!='1'){
  int start=auxId;auxId=0;for(int k=0;k<8;k++){int i=(start+k)%8;if(auxMask[i]=='1'){auxId=i+1;break;}}
 }
 if(!auxId)return;
 char q[20];snprintf(q,sizeof(q),":GXY%d#",auxId);auto r=cleanReply(command(q));auto p=r.rfind(',');
 if(p==std::string::npos)return;double n;if(!numberOK(r.substr(p+1),n)||n<1||n>4||n!=floor(n))return;
 auxType=(int)n;auxName=r.substr(0,p);snprintf(q,sizeof(q),":GXX%d#",auxId);auxValue=cleanReply(command(q));
}
static int auxSettingsId=0;
static std::string auxSettingsName,auxLive[3];
static double auxState=0;
bool auxSettingsRead(){
 auxRead(); if(auxId!=auxSettingsId||auxType!=auxSettingsType||auxName!=auxSettingsName)return false;
 auto r=auxValue.substr(0,auxValue.find(';')); size_t start=0;
 for(int i=0;i<4;i++){size_t end=r.find(',',start);if(i<3&&end==std::string::npos)return false;auto v=r.substr(start,end==std::string::npos?end:end-start);double n;if(i==0){if(!numberOK(v,auxState))return false;}else if(i<3||auxType==4){if(!numberOK(v,n))return false;auxLive[i-1]=v;}if(end==std::string::npos)break;start=end+1;}
 return true;
}
void auxSettingsOpen(){auxSettingsId=auxId;auxSettingsType=auxType;auxSettingsName=auxName;for(int i=0;i<3;i++)draft(15,i).clear();if(!auxSettingsRead()){configResult("Accessory status unavailable",false);return;}detailPage=15;drawPage();}
void drawAuxSettings(){
 tile(10,122,780,304);uiText(24,138,auxSettingsName.c_str());
 const char *labelsD[]={"Zero (C)","Span (C)"};const char *labelsI[]={"Exposure (s)","Delay (s)","Count (runtime)"};
 for(int i=0;i<(auxSettingsType==3?2:3);i++){int y=174+i*49;buttonUI(24,y,360,43,auxSettingsType==3?labelsD[i]:labelsI[i]);auto v=draft(15,i).empty()?auxLive[i]:draft(15,i)+" *";uiText(420,y+12,v.c_str());}
 buttonUI(24,378,170,40,"Back");buttonUI(205,378,170,40,"Cancel");buttonUI(395,378,170,40,"Read");buttonUI(585,378,180,40,"Save");
}
void auxSettingsTouch(int x,int y){
 int count=auxSettingsType==3?2:3;
 if(y>=378&&y<418){
 if(x>=24&&x<194){for(int i=0;i<3;i++)draft(15,i).clear();detailPage=8;auxRead();drawPage();return;}
 if(x>=205&&x<375){for(int i=0;i<3;i++)draft(15,i).clear();drawPage();return;}
 if(x>=395&&x<565){if(!auxSettingsRead()){configResult("Accessory changed",false);return;}drawPage();return;}
 if(x<585||x>=765)return;
 if(!mounted||!running||!auxSettingsRead()){configResult("USB / accessory unavailable",false);return;}
 if(auxSettingsType==4&&auxState!=0){configResult("Stop intervalometer first",false);return;}
 double target[3]={},old[3]={};bool any=false;
 for(int i=0;i<count;i++){if(!numberOK(auxLive[i],old[i]))return;target[i]=old[i];if(!draft(15,i).empty()){any=true;if(!validDraft(15,i,draft(15,i))||!numberOK(draft(15,i),target[i])){configResult("Invalid setting",false);return;}}}
 if(!any){configResult("No changes",true);return;}
 if(auxSettingsType==3&&target[0]>=target[1]){configResult("Zero must be below span",false);return;}
 int order[3]={0,1,2};if(auxSettingsType==3&&target[0]>=old[1]){order[0]=1;order[1]=0;}
 bool ok=true;const char *codes=auxSettingsType==3?"ZS":"EDC";
 for(int j=0;j<count;j++){int i=order[j];if(draft(15,i).empty())continue;char q[48];snprintf(q,sizeof(q),":SXX%d,%c%.1f#",auxSettingsId,codes[i],target[i]);if(!accepted(command(q))){ok=false;break;}}
 bool read=auxSettingsRead();for(int i=0;i<count&&read;i++){double n;read=numberOK(auxLive[i],n)&&fabs(n-target[i])<0.051;}
 bool nv=saveSnapshot();if(ok&&read&&nv)for(int i=0;i<count;i++)draft(15,i).clear();configResult(ok&&read&&nv?(auxSettingsType==4?"Saved; count is runtime":"Saved / NV verified"):"Partial apply / readback / USB failed",ok&&read&&nv);return;
 }
 if(x>=24&&x<384&&y>=174&&y<174+count*49&&(y-174)%49<43){int i=(y-174)/49;editRow=i;alpha=false;alphaPage=0;invalidInput=false;editValue=draft(15,i).empty()?auxLive[i]:draft(15,i);drawPage();}
}
void drawAux(){
 tile(10,122,780,304);uiText(24,138,"Auxiliary");
 if(!auxId||!auxType)uiText(24,185,"No supported accessory / no response");else{
  auto h=std::to_string(auxId)+" | "+auxName;uiText(24,174,h.c_str());
  auto v=auxValue;if(v.size()>55)v.resize(55);uiText(24,205,v.c_str());
  if(auxType==1||auxType==3||auxType==4){buttonUI(24,250,360,43,"OFF / stop");buttonUI(404,250,360,43,"ON / start");}
  if(auxType==2){auto t=std::string("PWM 0-255: ")+draft(8,2);buttonUI(24,250,360,43,t.c_str());buttonUI(404,250,360,43,"Apply output");}
  if(auxType>=3)buttonUI(24,321,740,43,"Settings");
 }
 buttonUI(24,378,180,40,"Back");buttonUI(215,378,180,40,"Read status");buttonUI(410,378,360,40,"Next accessory");
}
void auxTouch(int x,int y){
 if(y>=378&&y<418){if(x>=24&&x<204){detailPage=-1;draft(8,2).clear();}else if(x>=215&&x<395)auxRead();else if(x>=410&&x<770){draft(8,2).clear();auxRead(true);}drawPage();return;}
 if(y>=321&&y<364&&x>=24&&x<764&&auxId&&auxType>=3){auxSettingsOpen();return;}
 if(y<250||y>=293||!auxId||!auxType)return;
 bool left=x>=24&&x<384,right=x>=404&&x<764;if(!left&&!right)return;
 int id=auxId,type=auxType;auto name=auxName;auxRead();if(id!=auxId||type!=auxType||name!=auxName){draft(8,2).clear();configResult("Accessory changed",false);return;}
 if(type==2&&left){editRow=2;alpha=false;alphaPage=0;invalidInput=false;editValue=draft(8,2);drawPage();return;}
 double n=right?1:0;if(type==2&&(!numberOK(draft(8,2),n)||n<0||n>255||n!=floor(n))){configResult("PWM must be 0-255",false);return;}
 char q[32];snprintf(q,sizeof(q),":SXX%d,V%d#",id,(int)n);bool ok=accepted(command(q));auxRead();if(ok)draft(8,2).clear();configResult(ok?"Runtime action accepted; check status":"Accessory command rejected",ok);
}

// Test29: native mount telemetry only; zero counts do not prove encoder presence.
static std::string encTelemetry[4];
static std::string encMountStatus;
static bool encConfirm=false;
void encoderRead(){
 encConfirm=false;
 encMountStatus=cleanReply(command(":GU#"));
 const char *q[]={":GX42#",":GX43#",":GX44#",":GX45#"};
 for(int i=0;i<4;i++){auto r=cleanReply(command(q[i]));double n;encTelemetry[i]=numberOK(r,n)&&(i<2||n==floor(n))?r:"Unavailable";}
}
void drawEncoder(){
 tile(10,122,780,304);uiText(24,138,"Native mount encoder telemetry");
 const char *labels[]={"Axis 1 instrument deg: ","Axis 2 instrument deg: ","Axis 1 encoder counts: ","Axis 2 encoder counts: "};
 for(int i=0;i<4;i++){auto v=std::string(labels[i])+encTelemetry[i];uiText(24,175+i*35,v.c_str());}
 uiText(24,320,"Zero counts do not confirm encoder hardware",muted());
 bool valid=encMountStatus.find('N')!=std::string::npos || encMountStatus.find('p')!=std::string::npos;
 uiText(24,345,!valid?"Sync status unknown":encMountStatus.find('e')!=std::string::npos?"Sync: OnStep to encoders only":"Sync: external SWS allowed",muted());
 buttonUI(24,378,180,40,"Back");buttonUI(215,378,180,40,"Read status");
 if(encMountStatus.find('e')!=std::string::npos)buttonUI(410,378,360,40,encConfirm?"Confirm allow SWS sync":"Allow external SWS sync");
}
void encoderTouch(int x,int y){
 if(y<378||y>=418)return;
 if(x>=24&&x<204){encConfirm=false;detailPage=-1;}else if(x>=215&&x<395)encoderRead();
 else if(x>=410&&x<770&&encMountStatus.find('e')!=std::string::npos){
  if(!encConfirm){encConfirm=true;drawPage();return;}
  encoderRead();
  if(!running||heldDirection||encMountStatus.find('n')==std::string::npos||encMountStatus.find('N')==std::string::npos||encMountStatus.find('p')==std::string::npos||encMountStatus.find('g')!=std::string::npos||encMountStatus.find('G')!=std::string::npos||encMountStatus.find('h')!=std::string::npos||encMountStatus.find('e')==std::string::npos){configResult("Stop tracking / motion; check sync status",false);return;}
  bool ok=accepted(command(":SX43,0#"));encoderRead();
  ok=ok&&encMountStatus.find('N')!=std::string::npos&&encMountStatus.find('e')==std::string::npos;
  configResult(ok?"External sync allowed (runtime only)":"Sync mode not verified",ok);return;
 }else return;
 drawPage();
}

// Read-only controller diagnostics; one axis at a time.
static int diagAxis=1;
static std::string diagWeather[5],diagDriver;
static const char *diagQueries[]={":GX9A#",":GX9B#",":GX9C#",":GX9E#",":GX9F#"};
static std::string servoDelta,servoVelocity,sgValue,sgTrip,sgBad,sgState;
static bool servoAvailable=false,sgAvailable=false,diagMotorPage=false;
static bool diagCsv(const std::string &r,double *v,int count){
 size_t start=0;
 for(int i=0;i<count;i++){
  size_t end=i==count-1?r.size():r.find(',',start);
  if(end==std::string::npos||end<start||!numberOK(r.substr(start,end-start),v[i]))return false;
  start=end+1;
 }
 return true;
}
static void readMotorTelemetry(){
 char q[20],b[32];double v[5];
 snprintf(q,sizeof(q),":GXS%d#",diagAxis);
 servoAvailable=diagCsv(cleanReply(command(q)),v,2)&&v[0]==floor(v[0]);
 if(servoAvailable){snprintf(b,sizeof(b),"%.0f",v[0]);servoDelta=b;snprintf(b,sizeof(b),"%.3f",v[1]);servoVelocity=b;}
 snprintf(q,sizeof(q),":GXSG%d#",diagAxis);
 sgAvailable=diagCsv(cleanReply(command(q)),v,5);
 if(sgAvailable){for(int i=0;i<5;i++)if(v[i]!=floor(v[i]))sgAvailable=false;
  sgAvailable=sgAvailable&&v[0]>=-1&&v[1]>=0&&v[2]>=0&&(v[3]==0||v[3]==1)&&(v[4]==0||v[4]==1);}
 if(sgAvailable){snprintf(b,sizeof(b),"%.0f",v[0]);sgValue=v[0]==-1?"No sample":b;snprintf(b,sizeof(b),"%.0f",v[1]);sgTrip=b;snprintf(b,sizeof(b),"%.0f",v[2]);sgBad=b;sgState=v[4]?"Latched":v[3]?"Armed":"Idle";}
}
static void readDiagDriver(){
 char q[16];snprintf(q,sizeof(q),":GXU%d#",diagAxis);
 auto r=cleanReply(command(q));
 const char *tokens[]={"ST","OA","OB","GA","GB","OT","PW","GF"};
 size_t start=0;bool valid=true;
 for(int i=0;i<8;i++){
  size_t end=i==7?r.size():r.find(',',start);
  if(end==std::string::npos||end<start){valid=false;break;}
  auto t=r.substr(start,end-start);if(!t.empty()&&t!=tokens[i]){valid=false;break;}start=end+1;
 }
 diagDriver=valid?(r==",,,,,,,"?"OK (no flags)":r):"Unavailable / unknown";
}
static void readDiagnostics(){
 for(int i=0;i<5;i++){auto r=cleanReply(command(diagQueries[i]));double n;diagWeather[i]=numberOK(r,n)?r:"Unavailable";}
 readDiagDriver();
 readMotorTelemetry();
}
static void drawDiagnostics(){
 if(diagMotorPage){
  tile(10,122,780,304);char b[40];snprintf(b,sizeof(b),"Motor telemetry: axis %d",diagAxis);uiText(24,138,b);
  if(servoAvailable){field(24,174,365,"Servo delta (counts)",servoDelta.c_str());field(24,209,365,"Velocity %",servoVelocity.c_str());}
  else uiText(24,174,"Servo unavailable",muted());
  if(sgAvailable){field(410,174,360,"SG value",sgValue.c_str());field(410,209,360,"Trip",sgTrip.c_str());field(410,244,360,"Bad ms",sgBad.c_str());field(410,279,360,"State",sgState.c_str());}
  else uiText(410,174,"StallGuard unavailable",muted());
  buttonUI(410,322,170,40,"Prev axis");buttonUI(590,322,180,40,"Next axis");
  buttonUI(24,378,180,40,"Back");buttonUI(410,378,360,40,"Refresh telemetry");return;
 }
 tile(10,122,780,304);uiText(24,138,"Controller diagnostics");
 const char *labels[]={"Ambient C","Pressure hPa","Humidity %","Dew point C","MCU temp C"};
 for(int i=0;i<5;i++)field(24,174+i*35,365,labels[i],diagWeather[i].c_str());
 char b[40];snprintf(b,sizeof(b),"Driver status: axis %d",diagAxis);uiText(410,174,b);
 uiText(410,207,diagDriver.c_str(),muted());
 uiText(410,241,"ST=standstill GF=fault",muted());
 uiText(410,265,"OA/OB=open GA/GB=short",muted());
 uiText(410,289,"OT=overheat PW=warning",muted());
 buttonUI(410,322,170,40,"Prev axis");buttonUI(590,322,180,40,"Next axis");
 buttonUI(24,378,180,40,"Back");buttonUI(214,378,186,40,"Motor telemetry");buttonUI(410,378,360,40,"Refresh diagnostics");
}
static void diagnosticsTouch(int x,int y){
 if(y>=378&&y<418&&x>=24&&x<204){if(diagMotorPage)diagMotorPage=false;else detailPage=-1;}
 else if(!diagMotorPage&&y>=378&&y<418&&x>=214&&x<400){diagMotorPage=true;readMotorTelemetry();}
 else if(y>=378&&y<418&&x>=410&&x<770){if(diagMotorPage)readMotorTelemetry();else readDiagnostics();}
 else if(y>=322&&y<362&&x>=410&&x<770){if(x<580)diagAxis=(diagAxis+7)%9+1;else if(x>=590)diagAxis=diagAxis%9+1;else return;if(diagMotorPage)readMotorTelemetry();else readDiagDriver();}
 else return;
 drawPage();
}


// Test35: staged mount presets; actual rate is read back in us/step.
static int mountDraft=-1, mountFlip=-1, mountPier=-1, mountBuzzer=-1;
static void mountDraftReset(){mountDraft=mountFlip=mountPier=mountBuzzer=-1;}
static std::string mountRate, mountBase, mountFast, mountSide, mountAuto, mountPref;
static int mountBuzzerLive=-1;
static bool mountFlipAvailable(){return mountSide=="0"||mountSide=="1"||mountSide=="2";}
static void readMountAdvanced(){
 mountRate=cleanReply(command(":GX92#"));mountBase=cleanReply(command(":GX93#"));mountFast=cleanReply(command(":GX99#"));
 mountSide=cleanReply(command(":GX94#"));mountAuto=cleanReply(command(":GX95#"));mountPref=cleanReply(command(":GX96#"));
 auto status=cleanReply(command(":GU#"));mountBuzzerLive=status.size()>3&&status[0]!='@'?(status.find('z')!=std::string::npos):-1;
}
static void openHomeSettings();
static void drawMountAdvanced(){
 tile(10,122,780,304);uiText(24,138,"Mount advanced / GoTo presets");buttonUI(560,126,205,40,"Home settings");
 auto v=std::string("Current us/step: ")+mountRate;uiText(24,166,v.c_str());
 const char *names[]={"0.5x","0.67x","1x","1.5x","2x"};
 for(int i=0;i<5;i++)buttonUI(24+i*150,195,140,42,names[i],mountDraft==i);
 if(mountFlipAvailable()){
  buttonUI(24,250,175,42,"Auto flip OFF",mountFlip==0);buttonUI(210,250,175,42,"Auto flip ON",mountFlip==1);
  v="Flip: "+mountAuto+"  Preferred: "+mountPref;uiText(410,262,v.c_str());
  const char *sides[]={"East","West","Best","Auto"};for(int i=0;i<4;i++)buttonUI(24+i*190,305,180,42,sides[i],mountPier==i);
 }else uiText(24,260,"Meridian flip unavailable");
 if(mountBuzzerLive>=0){buttonUI(24,349,175,27,"Buzzer OFF",(mountBuzzer<0?mountBuzzerLive:mountBuzzer)==0);buttonUI(210,349,175,27,"Buzzer ON",(mountBuzzer<0?mountBuzzerLive:mountBuzzer)==1);}
 buttonUI(24,378,170,40,"Back");buttonUI(205,378,170,40,"Cancel");buttonUI(395,378,170,40,"Read");buttonUI(585,378,180,40,"Save");
}
static void mountAdvancedTouch(int x,int y){
 if(x>=560&&x<765&&y>=126&&y<166){openHomeSettings();return;}
 if(y>=195&&y<237&&x>=24&&x<774&&(x-24)%150<140){mountDraft=(x-24)/150;drawPage();return;}
 if(mountFlipAvailable()&&y>=250&&y<292){if(x>=24&&x<199)mountFlip=0;else if(x>=210&&x<385)mountFlip=1;drawPage();return;}
 if(mountFlipAvailable()&&y>=305&&y<347&&x>=24&&x<784&&(x-24)%190<180){mountPier=(x-24)/190;drawPage();return;}
 if(y>=349&&y<376&&mountBuzzerLive>=0){if(x>=24&&x<199)mountBuzzer=0;else if(x>=210&&x<385)mountBuzzer=1;drawPage();return;}
 if(y<378||y>=418)return;
 if(x>=24&&x<194){mountDraft=mountFlip=mountPier=mountBuzzer=-1;detailPage=11;drawPage();return;}
 if(x>=205&&x<375){mountDraft=mountFlip=mountPier=mountBuzzer=-1;drawPage();return;}
 if(x>=395&&x<565){readMountAdvanced();drawPage();return;}
 if(x<585||x>=765)return;
 if(mountDraft<0&&mountFlip<0&&mountPier<0&&mountBuzzer<0){configResult("No changes",true);return;}
 refreshAlignment();if(!running||!mounted||heldDirection||!alignIdle()){configResult("Stop motion / check USB",false);return;}
 readMountAdvanced();double base,fast,actual;double expected=0;
 if((mountFlip>=0||mountPier>=0)&&!mountFlipAvailable()){configResult("Flip unavailable",false);return;}
 if(mountDraft>=0){if(!numberOK(mountBase,base)||!numberOK(mountFast,fast)||base<=0||fast<=0){configResult("Rate unavailable",false);return;}const double factors[]={2,1.5,1,1.0/1.5,0.5};expected=base*factors[mountDraft];if(expected<fast)expected=fast;}
 bool ok=true;char q[32];
 if(mountDraft>=0){snprintf(q,sizeof(q),":SX93,%d#",5-mountDraft);ok=command(q,true)=="@QUEUED_NO_REPLY";}
 if(mountFlip>=0){snprintf(q,sizeof(q),":SX95,%d#",mountFlip);ok=accepted(command(q))&&ok;}
 if(mountPier>=0){snprintf(q,sizeof(q),":SX96,%c#","EWBA"[mountPier]);ok=accepted(command(q))&&ok;}
 if(mountBuzzer>=0){snprintf(q,sizeof(q),":SX97,%d#",mountBuzzer);ok=accepted(command(q))&&ok;}
 readMountAdvanced();if(mountBuzzer>=0)ok=mountBuzzerLive==mountBuzzer&&ok;
 if(mountDraft>=0)ok=numberOK(mountRate,actual)&&fabs(actual-expected)<0.005&&ok;
 if(mountFlip>=0)ok=mountAuto==std::to_string(mountFlip)&&ok;
 if(mountPier>=0)ok=mountPref==std::string(1,"EWBA"[mountPier])&&ok;
 bool nv=saveSnapshot();if(ok&&nv){mountDraft=mountFlip=mountPier=mountBuzzer=-1;}
 configResult(ok&&nv?"Verified; memory depends on Config.h":"Partial apply / readback or USB failed",ok&&nv);
}


static long homeOffset[2];
static bool homeKnown=false, homeSense=false;
static int homeMode=-1, homeModeDraft=-1;
static int autoHomeDraft=-1;
static bool homeMore=false;
static int homeConfirm=0;
static void readHomeSettings(){
 auto r=cleanReply(command(":h?#"));int sense=-1;long a=0,b=0;char extra;
 homeKnown=sscanf(r.c_str(),"%d,%ld,%ld%c",&sense,&a,&b,&extra)==3&&(sense==0||sense==1);
 homeSense=homeKnown&&sense==1;homeOffset[0]=a;homeOffset[1]=b;
 mountSide=cleanReply(command(":GX94#"));refreshAlignment();
 homeMode=mountFlipAvailable()&&alignMount.size()>3&&alignMount[0]!='@'?(alignHas('u')?2:alignHas('v')?1:0):-1;
}
static void openHomeSettings(){
 draft(17,0).clear();draft(17,1).clear();homeModeDraft=-1;autoHomeDraft=-1;homeMore=false;homeConfirm=0;readHomeSettings();detailPage=17;drawPage();
}
static bool homeStatusValid(){return alignMount.size()>3&&alignMount[0]!='@';}
static void executeSetHome(){
 readHomeSettings();
 if(!running||!mounted||heldDirection||!homeStatusValid()||!alignHas('N')||alignHas('I')||alignHas('h')||alignHas('g')||alignHas('G')||alignHas('f')){configResult("Stop motion / check status and USB",false);return;}
 bool queued=command(":hF#",true)=="@QUEUED_NO_REPLY";
 if(!queued){configResult("Set Home queue failed",false);return;}
 readHomeSettings();values[4]=command(":GU#");
 bool verified=homeStatusValid()&&alignHas('H')&&(!alignHas('P')||alignHas('p'));
 bool persisted=saveSnapshot();
 configResult(!persisted?"Home NV save failed":verified?"Home status verified; NV saved":"Home reset queued; check status",verified&&persisted);
}
static bool handHomeConfirm=false;
static void drawHomeMore(){
 tile(10,122,780,304);uiText(24,138,"Home actions / automatic at boot");
 if(homeSense&&homeStatusValid()){
 buttonUI(24,174,240,42,"Auto Home OFF",(autoHomeDraft<0?alignHas('B'):autoHomeDraft)==0);
 buttonUI(274,174,240,42,"Auto Home ON",(autoHomeDraft<0?alignHas('B'):autoHomeDraft)==1);
 buttonUI(24,225,360,42,homeConfirm==1?"Confirm reverse axis 1":"Reverse sensor axis 1");
 buttonUI(404,225,360,42,homeConfirm==2?"Confirm reverse axis 2":"Reverse sensor axis 2");}
 buttonUI(24,276,360,42,homeConfirm==3?"Confirm physical Home":"Set Home");
 if(homeStatusValid()&&alignHas('w'))buttonUI(404,276,360,42,"Continue flip");
 buttonUI(24,327,360,40,"STOP");
 buttonUI(24,378,170,40,"Back");buttonUI(205,378,170,40,"Cancel");buttonUI(395,378,170,40,"Read");buttonUI(585,378,180,40,"Save");
}
static void homeMoreTouch(int x,int y){
 if(y>=378&&y<418){
 if(x>=24&&x<194){homeMore=false;homeConfirm=0;autoHomeDraft=-1;drawPage();return;}
 if(x>=205&&x<375){homeConfirm=0;autoHomeDraft=-1;drawPage();return;}
 if(x>=395&&x<565){homeConfirm=0;readHomeSettings();drawPage();return;}
 if(x>=585&&x<765){readHomeSettings();if(!running||!mounted||heldDirection||!alignIdle()||!homeSense||autoHomeDraft<0){configResult("No edit / stop motion / check USB",false);return;}
 bool queued=command(autoHomeDraft?":hA1#":":hA0#",true)=="@QUEUED_NO_REPLY";readHomeSettings();bool verified=queued&&homeStatusValid()&&alignHas('B')==(autoHomeDraft==1);bool saved=queued&&saveSnapshot();if(verified&&saved)autoHomeDraft=-1;configResult(verified&&saved?"Auto Home saved":"Auto Home not verified",verified&&saved);return;}}
 if(y>=327&&y<367&&x>=24&&x<384){homeConfirm=0;RPC.call("handStop",1).as<int>();readHomeSettings();configResult("STOP requested",true);return;}
 if(y>=174&&y<216&&homeSense&&homeStatusValid()){if(x>=24&&x<264)autoHomeDraft=0;else if(x>=274&&x<514)autoHomeDraft=1;homeConfirm=0;drawPage();return;}
 int action=0;if(y>=225&&y<267&&homeSense&&homeStatusValid()){if(x>=24&&x<384)action=1;else if(x>=404&&x<764)action=2;}
 if(y>=276&&y<318){if(x>=24&&x<384)action=3;else if(x>=404&&x<764&&homeStatusValid()&&alignHas('w'))action=4;}
 if(!action)return;
 if(action!=4&&homeConfirm!=action){homeConfirm=action;drawPage();return;}
 homeConfirm=0;if(action==3){executeSetHome();return;}readHomeSettings();if(!running||heldDirection||!homeStatusValid()){configResult("Status unavailable",false);return;}
 if(action==4){bool ok=alignHas('w')&&accepted(command(":SX99,1#"));readHomeSettings();configResult(ok?"Resume accepted; check motion":"Resume rejected",ok);return;}
 if(!mounted||!alignIdle()||(action<3&&!homeSense)){configResult("Stop motion / check Home and USB",false);return;}
 bool queued=command(action==1?":hC1,R#":action==2?":hC2,R#":":hF#",true)=="@QUEUED_NO_REPLY";
 readHomeSettings();bool saved=queued&&saveSnapshot();configResult(saved?"Queued; NV saved; action not verified":"Queue or USB failed",false);
}
static void drawHomeSettings(){
 if(homeMore){drawHomeMore();return;}
 tile(10,122,780,304);uiText(24,138,"Home settings / flip via Home");buttonUI(560,126,205,40,"More / actions");
 if(homeSense){for(int i=0;i<2;i++){int y=174+i*49;buttonUI(24,y,360,43,detailLabels[17][i]);auto v=draft(17,i).empty()?std::to_string(homeOffset[i]):draft(17,i)+" *";uiText(420,y+12,v.c_str());}}
 else uiText(24,185,homeKnown?"No Home sensors configured":"Home status unavailable");
 if(homeMode>=0){const char *names[]={"Direct","Visit Home","Pause at Home"};uiText(24,278,"Meridian flip mode:");for(int i=0;i<3;i++)buttonUI(24+i*250,305,240,42,names[i],(homeModeDraft<0?homeMode:homeModeDraft)==i);}
 buttonUI(24,378,170,40,"Back");buttonUI(205,378,170,40,"Cancel");buttonUI(395,378,170,40,"Read");buttonUI(585,378,180,40,"Save");
}
static void homeSettingsTouch(int x,int y){
 if(homeMore){homeMoreTouch(x,y);return;}
 if(x>=560&&x<765&&y>=126&&y<166){homeMore=true;homeConfirm=0;autoHomeDraft=-1;readHomeSettings();drawPage();return;}
 if(homeSense&&x>=24&&x<384&&y>=174&&y<266&&(y-174)%49<43){editRow=(y-174)/49;alpha=false;alphaPage=0;invalidInput=false;editValue=draft(17,editRow).empty()?std::to_string(homeOffset[editRow]):draft(17,editRow);drawPage();return;}
 if(homeMode>=0&&y>=305&&y<347&&x>=24&&x<774&&(x-24)%250<240){homeModeDraft=(x-24)/250;drawPage();return;}
 if(y<378||y>=418)return;
 if(x>=24&&x<194){draft(17,0).clear();draft(17,1).clear();homeModeDraft=-1;detailPage=16;drawPage();return;}
 if(x>=205&&x<375){draft(17,0).clear();draft(17,1).clear();homeModeDraft=-1;drawPage();return;}
 if(x>=395&&x<565){readHomeSettings();drawPage();return;}
 if(x<585||x>=765)return;
 readHomeSettings();if(!running||!mounted||heldDirection||!alignIdle()){configResult("Stop motion / check USB",false);return;}
 bool offsets=!draft(17,0).empty()||!draft(17,1).empty();
 if(!offsets&&homeModeDraft<0){configResult("No changes",true);return;}
 if((offsets&&!homeSense)||(homeModeDraft>=0&&homeMode<0)){configResult("Hardware unavailable",false);return;}
 for(int i=0;i<2;i++)if(!draft(17,i).empty()&&!validDraft(17,i,draft(17,i))){configResult("Invalid offset",false);return;}
 bool ok=true;char q[40];
 for(int i=0;i<2;i++)if(!draft(17,i).empty()){snprintf(q,sizeof(q),":hC%d,%ld#",i+1,strtol(draft(17,i).c_str(),nullptr,10));ok=(command(q,true)=="@QUEUED_NO_REPLY")&&ok;}
 if(homeModeDraft>=0){snprintf(q,sizeof(q),":SX94,%d#",homeModeDraft);ok=accepted(command(q))&&ok;}
 readHomeSettings();for(int i=0;i<2;i++)if(!draft(17,i).empty())ok=homeSense&&homeOffset[i]==strtol(draft(17,i).c_str(),nullptr,10)&&ok;
 if(homeModeDraft>=0)ok=homeMode==homeModeDraft&&ok;
 bool nv=saveSnapshot();if(ok&&nv){draft(17,0).clear();draft(17,1).clear();homeModeDraft=-1;}
 configResult(ok&&nv?"Verified; flip mode memory depends on Config.h":"Partial apply / readback or USB failed",ok&&nv);
}

static void drawSiteValues(){
 const char *labels[]={"Latitude","Longitude","UTC offset","Local date","Local time","Active site","Site name"};
 for(int i=0;i<7;i++){int x=24+(i%2)*380,y=174+(i/2)*49;field(x,y,360,labels[i],configLive[3][i].empty()?"--":configLive[3][i].c_str());}
}
static bool coordinateEditor(){return ((detailPage==4&&editRow>=0&&editRow<2)||(detailPage==5&&!usbSearching&&editRow>=3&&editRow<=4));}
static bool coordinateDec(){return detailPage==4?editRow==1:editRow==4;}
static void coordinateKey(int k){
 bool dec=coordinateDec();
 if(k==15){if(!editValue.empty())editValue.pop_back();return;}
 char c=keys[k][0];
 if(dec&&(c=='+'||c=='-')){if(editValue.empty())editValue+=c;else if(editValue[0]=='+'||editValue[0]=='-')editValue[0]=c;return;}
 if(c<'0'||c>'9')return;
 if(dec&&editValue.empty())editValue="+";
 size_t off=dec?1:0;
 if(editValue.size()==off+2)editValue+=dec?'*':':';
 if(editValue.size()==off+5)editValue+=':';
 if(editValue.size()<off+8)editValue+=c;
}

#include "AuxQuick.h"
// V1.1 optional boot synchronization. M4 and its NV format are unchanged.
// Independent USB preference: invalid/missing record means OFF.
static bool gpsAutoPref=false,gpsAutoArmed=false;
static uint32_t gpsAutoStarted=0,gpsAutoLastCheck=0;
static std::string gpsSyncMessage="Not synchronized";
static bool gpsSyncError=false;
static const char *gpsPrefFile="GPSAUTO.BIN";

static bool readGpsPref(bool &enabled){
 enabled=false;mbed::File f;uint8_t rec[12];uint8_t extra;
 if(f.open(&fs,gpsPrefFile,O_RDONLY)!=0)return false;
 int n=f.read(rec,sizeof(rec));int tail=f.read(&extra,1);int closed=f.close();
 if(n!=int(sizeof(rec))||tail!=0||closed!=0||memcmp(rec,"GPS1",4)!=0||
    get32(rec+4)>1||crc32(rec,8)!=get32(rec+8))return false;
 enabled=get32(rec+4)==1;return true;
}
static bool writeGpsPref(bool enabled){
 if(!mounted||handUsbState.load()==1)return false;
 uint8_t rec[12];memcpy(rec,"GPS1",4);put32(rec+4,enabled?1:0);put32(rec+8,crc32(rec,8));
 mbed::File f;if(f.open(&fs,gpsPrefFile,O_WRONLY|O_CREAT|O_TRUNC)!=0)return false;
 bool ok=f.write(rec,sizeof(rec))==int(sizeof(rec));
 if(ok)ok=f.sync()==0;
 if(f.close()!=0)ok=false;
 bool actual=false;
 return ok&&readGpsPref(actual)&&actual==enabled;
}
static void gpsReport(const char *message,bool error=false){
 gpsSyncMessage=message;gpsSyncError=error;Serial.println(message);
 if(detailPage==18)drawPage();
}
static void stopGpsAuto(const char *why){
 if(!gpsAutoArmed)return;
 gpsAutoArmed=false;gpsReport(why);
}
static void syncGps(bool automatic){
 gpsAutoArmed=false; // exactly one attempt; manual also consumes the boot attempt
 if(!running||!mounted||heldDirection||shutdownConfirm||handUsbState.load()==1){
   gpsReport("GPS sync unavailable",true);return;
 }
 gpsReport(automatic?"Auto sync in progress...":"GPS sync in progress...");
 const auto result=GpsSync::apply(gpsMonitor,
   [](const char *q){
     auto r=command(q);
     // Keep the UTC/site-offset wire replies visible for the hardware test.
     if(!strncmp(q,":SC",3)||!strncmp(q,":SL",3)||!strcmp(q,":GG#")||
        !strcmp(q,":GX80#")||!strcmp(q,":GX81#")||!strcmp(q,":GX89#")){
       Serial.print("GPS sync ");Serial.print(q);Serial.print(" -> ");Serial.println(r.c_str());
     }
     return r;
   },
   [](){return uint32_t(millis());},[](){serviceGps();});
 if(!result.ok){
   auto msg=std::string(result.attempted?"Partial sync - ":"")+result.message;
   gpsReport(msg.c_str(),true);return;
 }
 if(!saveSnapshot()){gpsReport("GPS applied; USB save not verified",true);return;}
 gpsReport(result.message);
}
static void toggleGpsAuto(){
 // Changing the setting affects the next start, not a live mount session.
 gpsAutoArmed=false;
 bool wanted=!gpsAutoPref;
 if(!writeGpsPref(wanted)){
   bool actual=false;gpsAutoPref=readGpsPref(actual)&&actual;
   gpsReport("Auto setting not saved - check USB",true);return;
 }
 gpsAutoPref=wanted;
 gpsReport(wanted?"Auto ON saved - next boot":"Auto OFF saved");
}
static void serviceGpsAuto(){
 if(!gpsAutoArmed)return;
 if(heldDirection||shutdownConfirm){stopGpsAuto("Auto skipped - mount in use");return;}
 if(millis()-gpsAutoStarted>=600000UL){stopGpsAuto("Auto expired - use Sync GPS");return;}
 if(millis()-gpsAutoLastCheck<2000UL)return;
 gpsAutoLastCheck=millis();
 auto cmd=[](const char *q){return command(q);};
 if(!GpsSync::idle(cmd)){stopGpsAuto("Auto skipped - Home / idle required");return;}
 serviceGps();
 if(GpsSync::validFix(gpsMonitor,millis()))syncGps(true);
}
static void drawGpsValues(){
 uint32_t now=millis();bool fix=gpsMonitor.fix(now);
 const char *status=fix?"FIX":gpsMonitor.nmea(now)?"Waiting for fix":gpsMonitor.receiving(now)?"No valid NMEA":"No GPS data";
 char b[48];
 field(24,178,365,"Status",status);
 if(fix)snprintf(b,sizeof(b),"%+.6f deg",gpsMonitor.latitude);else strcpy(b,"--");
 field(24,218,365,"Latitude",b);
 if(fix)snprintf(b,sizeof(b),"%+.6f deg",gpsMonitor.longitude);else strcpy(b,"--");
 field(24,258,365,"Longitude E+",b);
 if(gpsMonitor.altitudeValid(now))snprintf(b,sizeof(b),"%.1f m",gpsMonitor.altitude);else strcpy(b,"--");
 field(24,298,365,"Altitude",b);
 if(gpsMonitor.utcValid(now))snprintf(b,sizeof(b),"%02d:%02d:%02d",gpsMonitor.hour,gpsMonitor.minute,gpsMonitor.second);else strcpy(b,"--");
 field(420,178,350,"UTC time",b);
 if(gpsMonitor.utcValid(now))snprintf(b,sizeof(b),"%04d-%02d-%02d",gpsMonitor.year,gpsMonitor.month,gpsMonitor.day);else strcpy(b,"--");
 field(420,218,350,"UTC date",b);
 if(gpsMonitor.ggaFresh(now))snprintf(b,sizeof(b),"%d",gpsMonitor.satellites);else strcpy(b,"--");
 field(420,258,350,"Satellites",b);
 if(gpsMonitor.ggaFresh(now))snprintf(b,sizeof(b),"%d",gpsMonitor.quality);else strcpy(b,"--");
 field(420,298,350,"Fix quality",b);
}
static void drawGpsPage(){
 tile(10,122,780,304);uiText(24,138,"ATGM336H GPS - live");
 drawGpsValues();
 uiText(24,338,gpsSyncMessage.c_str(),gpsSyncError?0xf800:0x07e0,gpsSyncMessage.size()>60?1:2);
 buttonUI(24,378,180,40,"Back");
 buttonUI(215,378,260,40,"Sync GPS");
 buttonUI(486,378,278,40,gpsAutoPref?"Auto boot ON":"Auto boot OFF",gpsAutoPref);
}

void drawDetail(){
 if(detailPage==18){drawGpsPage();return;}
 if(detailPage==3){tile(10,122,780,304);uiText(24,138,"Location / time - read only");drawSiteValues();buttonUI(24,378,180,40,"Back");buttonUI(410,378,360,40,"Refresh");return;}

 if(detailPage==17&&editRow<0){drawHomeSettings();return;}
 if(detailPage==16){drawMountAdvanced();return;}
 if(detailPage==2){drawDiagnostics();return;}
 if(detailPage==9){drawEncoder();return;}
 if(detailPage==15&&editRow<0){drawAuxSettings();return;}
 if(detailPage==8&&editRow<0){drawAux();return;}
 if(detailPage==6&&editRow<0){drawRot();return;}
 if(detailPage==14){drawFocusHome();return;}
 if(detailPage==13&&editRow<0){drawFocusSettings();return;}
 if(detailPage==7&&editRow<0){drawFocus();return;}
 if(detailPage==12){drawAlignment();return;}
 if(detailPage==11){drawTracking();return;}
 if(detailPage==5&&editRow<0&&!usbLegacy&&!usbAdding){drawUsbLibrary();return;}
 tile(10,122,780,304);uiText(24,138,detailTitles[detailPage]);
 if(detailPage==5&&editRow<0&&usbLegacy){auto v=std::string("Cat ")+std::to_string(libraryCatalog)+" | "+libraryCurrent+" | free "+libraryFree; if(v.size()>60)v.resize(60);uiText(230,138,v.c_str(),muted());}
 if(editRow>=0){
  uiText(24,170,usbSearching&&detailPage==5?"Search name / number":detailLabels[detailPage][editRow]);
  uiText(24,205,editValue.c_str(),0xffff,2);
  for(int i=0;i<16;i++)buttonUI(390+(i%4)*96,150+(i/4)*56,90,50,alpha?letters[alphaPage][i]:keys[i]);
  buttonUI(24,320,155,48,"Accept");buttonUI(190,320,155,48,"Cancel");
  if(!coordinateEditor())buttonUI(24,260,155,42,alpha?"123":"ABC");if(alpha){buttonUI(190,260,155,42,"Next letters");buttonUI(190,210,155,42,alphaPage<2?"abc":"ABC");}uiText(24,390,invalidInput?"Invalid input":coordinateEditor()?"Digits / DEC +/-; auto separators":"Accept = edit; Save = apply",muted());return;
 }
 for(int i=0;i<8;i++){if((detailPage==1&&i==7)||(detailPage==5&&usbAdding&&(i==0||i>4)))continue;int x=24+(i%2)*380,y=174+(i/2)*49;
  if(editable(detailPage,i)){display.fillRoundRect(x,y,360,43,5,night?0x3000:0x3186);uiText(x+8,y+5,detailLabels[detailPage][i],muted());}else buttonUI(x,y,360,43,detailLabels[detailPage][i]);
  if(editable(detailPage,i)){auto v=detailValue(detailPage,i);if(v.size()>24)v.resize(24);uiText(x+8,y+26,v.c_str(),0xffff,1);if(!draft(detailPage,i).empty())uiText(x+260,y+26,"EDITED",muted(),1);}
 }
 if(detailPage==1||detailPage==5){buttonUI(24,378,170,40,"Back");buttonUI(205,378,170,40,"Cancel");buttonUI(395,378,170,40,"Read");buttonUI(585,378,180,40,"Save");return;}
 buttonUI(24,378,180,40,"Back");buttonUI(215,378,180,40,"Cancel edits");if(detailPage==5){buttonUI(410,378,180,40,"Read / select");buttonUI(600,378,170,40,"Previous object");}else if(detailPage==4)uiText(410,390,"Enter both target coordinates",muted());else if(detailPage==1){buttonUI(410,378,170,40,"Read");buttonUI(585,378,180,40,"Save");}else uiText(410,390,"Local preview only",muted());
}
void detailTouch(int x,int y){
 if(detailPage==18){
  if(y>=378&&y<418){
   if(x>=24&&x<204){detailPage=-1;drawPage();}
   else if(x>=215&&x<475)syncGps(false);
   else if(x>=486&&x<764)toggleGpsAuto();
  }return;
 }
 if(detailPage==3){if(y>=378&&y<418){if(x>=24&&x<204){detailPage=-1;drawPage();}else if(x>=410&&x<770){readConfig(3);drawSiteValues();}}return;}

 if(detailPage==17&&editRow<0){homeSettingsTouch(x,y);return;}
 if(detailPage==16){mountAdvancedTouch(x,y);return;}
 if(detailPage==2){diagnosticsTouch(x,y);return;}
 if(detailPage==9){encoderTouch(x,y);return;}
 if(detailPage==15&&editRow<0){auxSettingsTouch(x,y);return;}
 if(detailPage==8&&editRow<0){auxTouch(x,y);return;}
 if(detailPage==6&&editRow<0){rotTouch(x,y);return;}
 if(detailPage==14){focusHomeTouch(x,y);return;}
 if(detailPage==13&&editRow<0){focusSettingsTouch(x,y);return;}
 if(detailPage==7&&editRow<0){focusTouch(x,y);return;}
 if(detailPage==12){alignmentTouch(x,y);return;}
 if(detailPage==1&&editRow<0&&y>=321&&y<364&&x>=24&&x<384){detailPage=12;alignChoice=0;alignCorrections=false;refreshAlignment();drawPage();return;}
 if(detailPage==11){trackingTouch(x,y);return;}
 if(detailPage==5&&editRow<0&&!usbLegacy&&!usbAdding){usbLibraryTouch(x,y);return;}
 if(detailPage==5&&editRow<0&&usbAdding){
 if(y>=378&&y<418){if(x>=24&&x<194||x>=205&&x<375){usbAdding=false;usbEditing=false;drawPage();}else if(x>=395&&x<565){for(int i=1;i<=4;i++)drafts[5][i]=usbEditing?usbObject[i-1]:"";drawPage();}else if(x>=585&&x<765)usbSaveObject();return;}
 if(y<174||y>=315)return;int i=((y-174)/49)*2+(x-24)/380;if(i<1||i>4)return;
 }
 if(detailPage==5&&editRow<0&&usbLegacy){
  if(y>=378&&y<418){if(x>=24&&x<194){detailPage=-1;drawPage();}else if(x>=205&&x<375){for(int i=1;i<=4;i++)draft(5,i).clear();drawPage();}else if(x>=395&&x<565){librarySelect();drawPage();}else if(x>=585&&x<765)librarySave();return;}
  if(y>=378&&y<418&&x>=410&&x<590){librarySelect();drawPage();return;}
  if(y>=174&&y<217&&x>=24&&x<384){libraryCatalog=(libraryCatalog+1)%7;librarySelect();drawPage();return;}
  if(y>=321&&y<364&&x>=24&&x<384){if(librarySelected){command(":LB#",true);libraryRead();}drawPage();return;}
  if(y>=321&&y<364&&x>=404&&x<764){if(librarySelected){command(":LN#",true);libraryRead();}drawPage();return;}
  if(y>=272&&y<315&&x>=404&&x<764){if(!librarySelected||libraryCurrent.empty()||libraryCurrent[0]=='@'||libraryCurrent[0]==','){configResult("No object selected",false);return;}auto r=command(":LIG#",true);configResult(r=="@QUEUED_NO_REPLY"?"Target requested; no slew":"Target request failed",r=="@QUEUED_NO_REPLY");return;}
 }


 if(editRow>=0){
  if(alpha&&x>=190&&x<345&&y>=210&&y<252){alphaPage=(alphaPage+2)%4;drawPage();return;}
  if(y>=260&&y<302&&x>=24&&x<345){if(coordinateEditor())return;if(x<179)alpha=!alpha;else if(alpha)alphaPage=alphaPage^1;drawPage();return;}
  if(x>=390&&x<774&&y>=150&&y<374){int c=(x-390)/96,r=(y-150)/56;if((x-390)%96<90&&(y-150)%56<50){int k=r*4+c;if(coordinateEditor()&&!alpha){coordinateKey(k);}else if(k==15){if(!editValue.empty())editValue.pop_back();}else if(editValue.size()<24)editValue+=alpha?(k==14?" ":letters[alphaPage][k]):keys[k];invalidInput=false;drawPage();}return;}
  if(y>=320&&y<368&&x>=24&&x<345){if(usbSearching&&detailPage==5){usbSearching=false;editRow=-1;if(x<179&&!editValue.empty()){if(usbSearch(editValue))usbReadObject();}drawPage();return;}if(x<179){if(!(coordinateEditor()?coordOK(editValue,coordinateDec()):validDraft(detailPage,editRow,editValue))){invalidInput=true;drawPage();return;}draft(detailPage,editRow)=editValue;}editRow=-1;drawPage();}return;
 }
 if(detailPage==1&&y>=378&&y<418){if(x>=24&&x<194){detailPage=-1;drawPage();}else if(x>=205&&x<375){for(int i=0;i<8;i++)draft(1,i).clear();drawPage();}else if(x>=395&&x<565){readConfig(1);drawPage();}else if(x>=585&&x<765)saveConfig(1);return;}
 if(y>=378&&y<418){if(x>=24&&x<204){detailPage=-1;drawPage();}else if(x>=215&&x<395){for(int i=0;i<8;i++)draft(detailPage,i).clear();drawPage();}return;}
 if(x<24||x>=784||y<174||y>=370)return;
 int i=((y-174)/49)*2+(x-24)/380;
 if((x-24)%380>=360||(y-174)%49>=43)return;
 if(detailPage==4&&i>=4){if(i==4||i==5){flashAction(24+(i%2)*380,174+(i/2)*49,360,43,i==4?"GoTo":"Sync");targetAction(i==5);}else if(i==6){RPC.call("handStop",1).as<int>();flashAction(24,321,360,43,"STOP");resultAction("STOP","Requested");}else {detailPage=-1;drawPage();}return;}
 if(detailPage==1&&i==7)return;
 if(!editable(detailPage,i))return;
 if(detailPage==9&&i==0){encoderAxis=encoderAxis%9+1;drawPage();return;}
 if(detailPage==9&&i==3){auto v=detailValue(detailPage,i);draft(detailPage,i)=v=="ON"?"OFF":"ON";drawPage();return;}
 if(detailPage==4&&i==2){auto v=detailValue(detailPage,i);int n=v.size()==2&&v[0]=='R'?v[1]-'0':-1;drafts[4][2]=std::string("R")+char('0'+(n+1)%10);drawPage();return;}
 editRow=i;alpha=textField(detailPage,i);alphaPage=0;invalidInput=false;editValue=detailValue(detailPage,i);if(editValue=="--")editValue.clear();drawPage();
}
// Read-only capability discovery, on entry to Extras or explicit refresh.
static bool extraEnabled[6]={false,false,false,true,false,true};
static void detectExtras(){
 auto r=cleanReply(command(":GX98#"));
 extraEnabled[0]=(r=="R"||r=="D");
 r=cleanReply(command(":FA#"));
 extraEnabled[1]=(r.size()==1&&r[0]>='1'&&r[0]<='6');
 r=cleanReply(command(":GXY0#"));
 extraEnabled[2]=(r.size()==8&&r.find_first_not_of("01")==std::string::npos&&r.find('1')!=std::string::npos);
}
void drawPage(){
 if(shutdownConfirm){display.fillScreen(bg());uiText(24,70,"Shutdown system?",0xffff,3);uiText(24,145,"Stop mount and safely close USB storage.");uiText(24,185,"Disconnect SWS / app control before shutdown.");uiText(24,225,"Unsaved edits will not be applied.");buttonUI(24,350,240,60,"Cancel");buttonUI(520,350,240,60,"Shutdown",true);return;}
 display.fillScreen(bg());display.fillRect(0,0,800,55,panel());uiText(12,13,"OnStepX GIGA",0xffff,3);uiText(310,18,"V1.1a / M4 0.08f",muted(),1);buttonUI(670,8,120,38,night?"Day":"Night");buttonUI(570,8,90,38,"Dim");buttonUI(450,8,110,38,"Power");
 // Main navigation: fixed size 2; 12 characters fit in 152 pixels.
 for(int i=0;i<5;i++){
   int x=8+i*158;
   uint16_t fill=i==page?(night?0x6000:0x2450):(night?0x3000:0x3186);
   display.fillRoundRect(x,64,152,46,5,fill);
   uiText(x+(152-(int)strlen(tabs[i])*12)/2,79,tabs[i],0xffff,2);
 }
 if(detailPage>=0){drawDetail();uiFooter(actionMessage.empty()?(detailPage==18?"Home, tracking OFF, before alignment | UTC / E+":detailPage==3?"Location and time via SWS / OnStepX":detailPage==4?"GoTo / Sync active":detailPage==12?"Read status after GoTo / centering":detailPage==11?"Select settings; Save to apply":"Read / edit / apply"):actionMessage.c_str(),configError?0xf800:0x07e0);return;}
 if(page==0){tile(10,122,470,304);tile(492,122,298,304);uiText(24,138,"Controller status");uiText(506,138,"USB storage");char b[40];snprintf(b,sizeof(b),"Bank %c / seq %lu",active==0?'A':active==1?'B':'-',(unsigned long)seq);uiText(506,176,b);uiText(506,208,mounted?"Mounted":"Not mounted");uiText(506,240,saved?"Snapshot verified":"Not verified");uiText(506,274,"Motor setup via SWS",muted());uiText(506,302,touchOK?"Touch ready":"Touch unavailable");uiText(506,326,"SWS hotspot (configured)",muted(),1);uiText(506,343,SWS_HOTSPOT_NAME,0xffff,strlen(SWS_HOTSPOT_NAME)<=23?2:1);drawQuickAux();}
 if(page==1){tile(10,122,390,304);tile(406,122,384,304);uiText(24,138,"Coordinates");uiText(420,138,"Mount status");uiText(420,284,"Raw status:",muted());auto v=shown(4);display.fillRect(420,308,350,26,panel());uiText(420,312,v.c_str(),muted(),2);buttonUI(414,365,120,48,"Track ON");buttonUI(540,365,120,48,"Track OFF");buttonUI(666,365,120,48,"Tracking");}
 if(page==2){tile(10,122,390,304);tile(406,122,384,304);drawHandButtons();uiText(24,400,"Hold to move",muted());uiText(420,138,"Current position");static const char *rateNames[]={"0.25x","0.5x","1x","2x","4x","8x","20x","48x","50% GoTo","100% GoTo"};buttonUI(420,270,45,40,"-");buttonUI(470,270,120,40,rateNames[selectedRate],true);buttonUI(595,270,45,40,"+");buttonUI(650,270,120,40,handHomeConfirm?"Confirm Home":"Set Home",handHomeConfirm);buttonUI(420,320,110,40,"GoTo");buttonUI(540,320,110,40,"Sync");buttonUI(660,320,110,40,"Park");buttonUI(420,370,110,40,"Home");buttonUI(540,370,110,40,"Unpark");buttonUI(660,370,110,40,"Set Park");}
 if(page==3){tile(10,122,390,304);tile(406,122,384,304);uiText(24,138,"Site / time");uiText(420,138,"Configuration");buttonUI(420,175,350,48,"Limits / alignment");buttonUI(420,235,350,48,"Advanced settings");buttonUI(420,295,350,48,"Location / time");uiText(420,375,"Motor setup via SWS",muted());buttonUI(24,350,365,48,"GPS monitor");}
 if(page==4){tile(10,122,780,304);if(morePage<0){for(int i=0;i<6;i++)if(extraEnabled[i])buttonUI(24+(i%2)*380,145+(i/2)*85,360,65,extras[i]);buttonUI(24,395,360,28,"Refresh hardware");uiText(404,401,"Network via SWS",muted()); for(int i=0;i<6;i++)if(!extraEnabled[i]&&i!=4){int x=24+(i%2)*380,y=145+(i/2)*85;display.drawRoundRect(x,y,360,65,5,muted());uiText(x+12,y+12,extras[i],muted());uiText(x+12,y+38,"Not detected",muted(),1);}}else{uiText(24,145,extras[morePage],0xffff,3);uiText(24,210,"Reserved - not implemented",muted());buttonUI(24,350,180,48,"Back");}}
 liveFields();char msg[65];snprintf(msg,sizeof(msg),"%s | NV bank %c | seq %lu",page==2?"Hold to move":"OnStepX ready",active==0?'A':active==1?'B':'-',(unsigned long)seq);uiFooter(msg);
}
int handHit(int x,int y) {
 if(page!=2 || detailPage>=0)return 0;
 if(x>=145&&x<255&&y>=140&&y<215)return 1;
 if(x>=25&&x<135&&y>=225&&y<300)return 2;
 if(x>=265&&x<375&&y>=225&&y<300)return 3;
 if(x>=145&&x<255&&y>=310&&y<385)return 4;
 return 0;
}
void releaseHand(){
 heldDirection=0; RPC.call("handStop",0).as<int>(); visualDirection=0; drawHandButtons(); uiFooter("Direction released - stop requested");
}
void serviceUI(){
 if(!uiReady)return;
 if(touchOK){GDTpoint_t points[5];uint8_t count=touch.getTouchPoints(points);int x=count?points[0].y:-1,y=count?479-points[0].x:-1;
 if(shutdownConfirm){if(count==1&&!wasDown&&y>=350&&y<410){if(x>=24&&x<264){shutdownConfirm=false;drawPage();}else if(x>=520&&x<760){shutdownSystem();}}wasDown=count!=0;return;}
 if(actionFlash && millis()-actionAt>=250UL){actionFlash=false;drawPage();if(!actionMessage.empty())uiFooter(actionMessage.c_str(),configError?0xf800:0x07e0);}
 if(stopFlash && millis()-stopFlashAt>=250UL){stopFlash=false;if(page==2&&detailPage<0)drawHandButtons();}
 if(!heldDirection && visualDirection && (count!=1 || handHit(x,y)!=visualDirection)){visualDirection=0;if(page==2&&detailPage<0)drawHandButtons();}
 if(heldDirection){
   if(count!=1 || handHit(x,y)!=heldDirection){releaseHand();wasDown=count!=0;return;}
   if(millis()-lastHandBeat>=80){lastHandBeat=millis();if(RPC.call("handKeep",heldDirection).as<int>()!=1 || RPC.call("handStatus").as<int>()<0){releaseHand();uiFooter("Hand control stopped / rejected",0xf800);}}
   wasDown=true;return;
 }
 if(count==1&&!wasDown){Serial.print("TOUCH x=");Serial.print(x);Serial.print(" y=");Serial.println(y);
 if(!(page==2&&detailPage<0&&x>=650&&x<770&&y>=270&&y<310))handHomeConfirm=false;
 if(handHit(x,y)){
   stopGpsAuto("Auto skipped - hand control used");
   int d=handHit(x,y); visualDirection=d; handButton(d,d==2?25:d==3?265:145,d==1?140:d==4?310:225,d==1?"   N":d==2?"   W":d==3?"   E":"   S"); if(RPC.call("handStart",d,selectedRate).as<int>()==1){heldDirection=d;lastHandBeat=millis();uiFooter("Direction requested - hold to move");}else uiFooter("Hand control rejected",0xf800);
 }
 else if(page==2&&detailPage<0&&x>=145&&x<255&&y>=225&&y<300){RPC.call("handStop",1).as<int>();stopFlash=true;stopFlashAt=millis();handButton(5,145,225," STOP");uiFooter("STOP requested");}
 else if(x>=450&&x<560&&y>=8&&y<46){stopGpsAuto("Auto skipped - shutdown requested");shutdownConfirm=true;drawPage();}
 else if(x>=570&&x<660&&y>=8&&y<46){dimLevel=(dimLevel+1)%3;drawPage();}
 else if(x>=670&&x<790&&y>=8&&y<46){night=!night;drawPage();}
 else if(y>=64&&y<110&&x>=8&&x<798){int next=(x-8)/158;if(next<5){handHomeConfirm=false;homeConfirm=0;page=next;morePage=-1;detailPage=-1;editRow=-1;if(page==4)detectExtras();if(page==0)quickAuxRead(true);drawPage();}}
 else if(detailPage>=0){detailTouch(x,y);}
  else if(page==0&&x>=506&&x<776&&y>=370&&y<412){quickAuxTouch();}
  else if(page==3&&x>=24&&x<389&&y>=350&&y<398){detailPage=18;actionMessage.clear();drawPage();}
 else if(page==3&&x>=420&&x<770){int d=-1;if(y>=175&&y<223)d=1;else if(y>=235&&y<283)d=2;else if(y>=295&&y<343)d=3;if(d>=0){detailPage=d;if(d==2)readDiagnostics();if(d==3||d==1)readConfig(d);drawPage();}}
 else if(page==1&&x>=414&&x<786&&y>=365&&y<413){if(x<534)mountAction("Track ON",":Te#",false,414,365,120,48);else if(x>=540&&x<660)mountAction("Track OFF",":Td#",false,540,365,120,48);else if(x>=666){detailPage=11;trackingExtra=false;extraDraft=-1;readTrackingRate();drawPage();}}
 else if(page==2&&x>=420&&x<770){if(y>=270&&y<310){if(x>=650){if(handHomeConfirm){handHomeConfirm=false;executeSetHome();}else{handHomeConfirm=true;drawPage();uiFooter("Confirm only when physically at Home");}}else if(x<465|| (x>=595&&x<640)){handHomeConfirm=false;if(x<465&&selectedRate>0)selectedRate--;else if(x>=595&&selectedRate<9)selectedRate++;drawPage();}}else if(y>=320&&y<360){if(x<530||(x>=540&&x<650)){detailPage=4;drawPage();}else if(x>=660)mountAction("Park",":hP#",false,660,320,110,40);}else if(y>=370&&y<410){if(x<530)mountAction("Home",":hC#",true,420,370,110,40);else if(x>=540&&x<650)mountAction("Unpark",":hR#",false,540,370,110,40);else if(x>=660)mountAction("Set Park",":hQ#",false,660,370,110,40);}}
 else if(page==4&&x>=24&&x<384&&y>=395&&y<423){detectExtras();drawPage();}
 else if(page==4&&x>=24&&x<784&&y>=145&&y<380){int col=(x-24)/380,row=(y-145)/85;if((x-24)%380<360&&(y-145)%85<65&&row<3){int i=row*2+col;if(!extraEnabled[i]){wasDown=true;return;}detailPage=i==5?5:6+i;if(detailPage==5){usbCat=-1;usbMenu=0;usbLegacy=false;usbAdding=false;usbEditing=false;usbDeleteConfirm=false;usbSearching=false;}if(detailPage==6){rotExtra=false;rotConfirm=0;draft(6,1).clear();draft(6,3).clear();rotRead();}if(detailPage==7){draft(7,1).clear();focusRead();}if(detailPage==9)encoderRead();if(detailPage==8){auxId=0;draft(8,2).clear();auxRead();}drawPage();}}

 }wasDown=count!=0;}
 if(shutdownConfirm||!running||heldDirection)return;
 if(detailPage==18){static unsigned long lastGpsDraw=0;if(millis()-lastGpsDraw>=1000UL){lastGpsDraw=millis();drawGpsValues();}return;}
 if(page==0&&detailPage<0&&millis()-lastAuxPoll>=2000UL){int before=quickAuxState;quickAuxRead();if(before!=quickAuxState)drawQuickAux();return;}
 if(detailPage==8&&editRow<0&&millis()-lastAuxPoll>=3000UL){lastAuxPoll=millis();std::string before=auxValue;int beforeType=auxType;auxRead();if(before!=auxValue||beforeType!=auxType)drawPage();return;}
 if(detailPage==3){static unsigned long lastSitePoll=0;if(millis()-lastSitePoll>=5000UL){lastSitePoll=millis();readConfig(3);drawSiteValues();}return;}
 if(millis()-lastPoll>=500UL){lastPoll=millis();int i=pollIndex;pollIndex=(pollIndex+1)%13;auto v=command(queries[i]);if(v!=values[i]){values[i]=v;liveFields();}}
}
bool failSave(const char *stage, int detail=0){
 Serial.print("FAIL stage: "); Serial.print(stage); Serial.print(" detail: "); Serial.println(detail);
 if(uiReady){uiFooter(stage,0xf800);return false;}
 display.fillRect(0,390,800,85,0); display.setCursor(12,390); display.setTextColor(0xF800); display.print("FAIL: "); display.println(stage); display.print("Detail: "); display.println(detail); return false;
}
bool saveSnapshot(){
 int r=RPC.call("nvRequest").as<int>(); if(r!=1)return failSave("NV REQUEST",r);
 bool ready=false; for(int i=0;i<100;i++){delay(20);if(RPC.call("nvReady").as<int>()==1){ready=true;break;}}
 if(!ready)return failSave("NV READY timeout");
 uint32_t gen=RPC.call("nvGeneration").as<uint32_t>();
 if(saved && gen==savedGeneration){r=RPC.call("nvRelease").as<int>();return r==1?true:failSave("NV RELEASE unchanged",r);}
 Serial.print("NV TRANSFER generation ");Serial.println(gen);
 bool linkOK=true; unsigned long ka=millis();
 for(int i=0;i<8192;i++){put32(snapshot+i*4,RPC.call("nvWord",i).as<uint32_t>());if((i&31)==0)serviceGps();if(millis()-ka>=1000UL){ka=millis();if(!keepAlive()){linkOK=false;break;}}}
 Serial.println("NV TRANSFER done");
 Serial.println("NV RELEASE begin");
 r=RPC.call("nvRelease").as<int>(); if(r!=1)return failSave("NV RELEASE",r);
 Serial.println("NV RELEASE OK");
 if(!linkOK)return failSave("KEEPALIVE during transfer");
 if(!keepAlive())return failSave("KEEPALIVE before write");
 if(seq==0xffffffffu)return failSave("SEQ overflow");
 int target=active==0?1:0; uint8_t h[24]; memcpy(h,"OSX1",4);put32(h+4,1);put32(h+8,seq+1);put32(h+12,N);put32(h+16,crc32(snapshot,N));put32(h+20,crc32(h,20));
 r=mountUSB();if(r!=0)return failSave("USB MOUNT",r);
 Serial.println("USB mounted for save");
 Serial.print("USB OPEN ");Serial.println(paths[target]);
 mbed::File f;
 r=f.open(&fs, target==0?"OSX_A.BIN":"OSX_B.BIN", O_WRONLY | O_CREAT | O_TRUNC);
 if(r!=0)return failSave("USB OPEN",r);
 const char *err=nullptr; int detail=0;
 r=f.write(h,24);
 if(r!=24){err="USB HEADER";detail=r;}
 else {r=f.write(snapshot,N);if(r!=static_cast<int>(N)){err="USB WRITE";detail=r;}}
 if(!err){r=f.sync();if(r!=0){err="USB SYNC";detail=r;}}
 r=f.close();if(r!=0 && !err){err="USB CLOSE";detail=r;}
 if(err)return failSave(err,detail);
 Serial.println("USB WRITE OK");

 uint32_t check=0; r=inspect(target,check);if(r!=1)return failSave("NEW BANK inspect",r);
 if(check!=seq+1)return failSave("NEW BANK sequence",check);
 if(memcmp(data,snapshot,N)!=0)return failSave("NEW BANK compare");
 Serial.println("NEW BANK verified");
 if(active>=0){uint32_t old=0;r=inspect(active,old);if(r!=1)return failSave("OLD BANK inspect",r);if(old!=seq)return failSave("OLD BANK sequence",old);}
 Serial.println("USB remains mounted");
 active=target;seq=check;savedGeneration=gen;saved=true;
 Serial.println("SAVE verified"); Serial.print("Active bank: "); Serial.println(active==0?"A":"B"); return true;
}
// Called only on main loop, after outstanding worker FAT access has finished.
static void shutdownSystem(){
 shutdownConfirm=false;
 display.fillScreen(bg());uiText(24,70,"Shutting down...",0xffff,3);
 uiText(24,140,"Stopping mount and saving USB");
 RPC.call("handStop",1).as<int>();
 bool stopped=false;
 if(command(":Q#",true)=="@QUEUED_NO_REPLY"){
   for(int i=0;i<30;i++){
     delay(200);auto status=command(":GU#");
     if(status.size()>3&&status[0]!='@'&&status.back()=='#'&&status.find('N')!=std::string::npos&&status.find_first_of("IhgGf")==std::string::npos){stopped=true;break;}
   }
 }
 bool off=stopped&&accepted(command(":Td#"));
 auto status=off?command(":GU#"):std::string();
 off=off&&status.size()>3&&status[0]!='@'&&status.back()=='#'&&status.find('n')!=std::string::npos&&status.find('N')!=std::string::npos&&status.find_first_of("IhgGf")==std::string::npos;
 if(!off){drawPage();uiFooter("Shutdown aborted: mount stop not verified",0xf800);return;}
 if(!saveSnapshot()){running=false;display.fillScreen(bg());uiText(24,90,"Final save FAILED",0xf800,3);uiText(24,160,"USB not safe - check serial log",0xf800);return;}
 handUsbExit.store(true);
 if(handUsbWorkerReady)handUsbThread.join();
 int r=unmountUSB();running=false;
 display.fillScreen(bg());
 if(r==0){uiText(24,90,"SYSTEM SHUTDOWN",0x07e0,3);uiText(24,165,"USB storage safely unmounted");uiText(24,225,"You can now switch off the power");Serial.println("SHUTDOWN: USB unmounted");}
 else{uiText(24,90,"USB UNMOUNT FAILED",0xf800,3);uiText(24,165,"Do not remove USB - check serial log",0xf800);Serial.println(r);}
}
void setup(){
 Serial.begin(115200);Serial3.begin(9600);display.begin();display.setRotation(1);display.fillScreen(0);display.setTextSize(2);display.setTextColor(0xffff);display.setCursor(12,12);display.println("GIGA V1.1a - GPS Edition");
 Serial.println("M7 port: V1.1a (0.10x GPS)"); RPC.begin();delay(2000);
 auto version=RPC.call("gigaPortVersion").as<std::string>();
 Serial.print("M4 port: ");Serial.println(version.c_str());
 if(version!="0.08f"){line("M4 version mismatch",false);return;}
 pinMode(PA_15,OUTPUT);digitalWrite(PA_15,HIGH);line("Waiting for USB...");
 unsigned long t=millis();while(!usb.connect()){if(millis()-t>30000UL){line("USB timeout - M4 held",false);return;}delay(250);}
 Serial.println("USB connected");
 if(mountUSB()!=0){line("Mount FAILED",false);return;}
 uint32_t a=0,b=0;int va=inspect(0,a),vb=inspect(1,b);active=va==1?(vb==1&&b>a?1:0):vb==1?1:-1;
 if(active<0&&(va!=0||vb!=0)){stop("No valid bank - M4 held");return;}
 if(active>=0){if(inspect(active,seq)!=1){stop("Recovery FAILED");return;}for(int i=0;i<8192;i++){if(RPC.call("nvLoadWord",i,get32(data+i*4)).as<int>()!=1){stop("RPC load FAILED");return;}}line("NV recovered");saved=true;savedGeneration=0;}
 else {line("Blank NV - first boot");}
 if(RPC.call("nvBoot",active<0?1:0).as<int>()!=1){stop("Boot request FAILED");return;}
 int status=0;for(int i=0;i<120;i++){delay(500);status=RPC.call("gigaStatus").as<int>();if(status!=0)break;}
 if(status!=1){stop("OnStepX startup FAILED");return;}line("OnStepX startup OK");
 auto lat=command(":Gt#");line(lat.c_str());
 if(!saveSnapshot()){stop("Initial save FAILED");return;}line("NV saved / verified");line("Serial: enter :command#");Serial.println("! : no-reply prefix, e.g. !:Q#");Serial.println("B=20 read commands");line("U=save/unmount, C=check NV");running=true;
 handUsbWorkerReady=(handUsbThread.start(handUsbWorker)==osOK);
 if(!handUsbWorkerReady)Serial.println("Hand USB worker unavailable; using idle-only keepalive");
 touchOK=touch.begin();uiReady=true;quickAuxRead(true);
 readGpsPref(gpsAutoPref);
 // Discard UART backlog accumulated before startup; only new NMEA can arm sync.
 while(Serial3.available())Serial3.read();
 gpsMonitor=GpsNmea();
 gpsAutoArmed=gpsAutoPref;gpsAutoStarted=millis();gpsAutoLastCheck=gpsAutoStarted-2000UL;
 if(gpsAutoArmed)gpsSyncMessage="Auto waiting for fix (Home / idle)";
 drawPage();
 Serial.println("UI V1.1a ready - mount controls active");
}
void loop(){
 serviceGps();
 if(!running){delay(100);return;}
 // Touch and hand watchdog always take priority over background USB I/O.
 static unsigned long lastHandUsb=0;
 if(heldDirection){
   stopGpsAuto("Auto skipped - hand control used");
   serviceUI();
 }
 int usbState=handUsbState.load();
 if(usbState==3){
   if(heldDirection)releaseHand();
   handUsbState.store(0);
   failSave("KEEPALIVE hand USB");running=false;return;
 }
 if(usbState==2){handUsbState.store(0);usbState=0;}
 if(heldDirection){
   if(handUsbWorkerReady && usbState==0 && millis()-lastHandUsb>=1000UL){
     lastHandUsb=millis();handUsbState.store(1);
   }
   delay(20);return;
 }
 // Never overlap worker FAT access with commands, save or unmount.
 // No new movement starts until the outstanding read completes.
 if(usbState==1){delay(20);return;}
 // Nonblocking line input; never forward a truncated or partial frame.
 static char input[40]; static size_t used=0; static bool overflow=false;
 if(!shutdownConfirm&&Serial.available()) {
   char c=Serial.read();
   if(c=='\r' || c=='\n') {
     if(overflow) Serial.println("@INPUT_TOO_LONG");
     else if(used) {
       input[used]=0;
       if(strcmp(input,"U")==0) {
         shutdownSystem();used=0;overflow=false;return;
       } else if(strcmp(input,"D")==0) {
         auto diag=RPC.call("gigaDiag").as<std::string>(); Serial.println(diag.c_str());
         auto io=RPC.call("gigaIoDiag").as<std::string>(); Serial.println(io.c_str());
       } else if(strcmp(input,"C")==0) {
         uint32_t before=seq; bool ok=saveSnapshot();
         Serial.println(ok && seq==before?"UNCHANGED CHECK: PASS (no new bank)":"UNCHANGED CHECK: FAIL");
         if(!ok){running=false;return;}
       } else if(strcmp(input,"B")==0) {
         unsigned long t=millis(); int ok=0;
         for(int i=0;i<20;i++){auto reply=command(":Gt#"); if(!reply.empty() && reply[0]!='@' && reply.back()=='#')++ok; else {Serial.println(reply.c_str());break;} if(!keepAlive())break;}
         Serial.print("BURST replies: ");Serial.print(ok);Serial.print("/20 ms: ");Serial.println(millis()-t);
       } else {
         Serial.print("CMD: ");Serial.println(input);
         bool noReply=input[0]=='!';
         stopGpsAuto("Auto skipped - serial control used");
         auto reply=command(input+(noReply?1:0),noReply);
         Serial.print("REPLY: ");Serial.println(reply.c_str());
       }
     }
     used=0;overflow=false;
   } else if(!overflow) {
     if(c<32 || c>126 || used>=sizeof(input)-1) overflow=true;
     else input[used++]=c;
   }
 }
 static unsigned long lastKA=0; if(millis()-lastKA>=1000UL){lastKA=millis();if(!keepAlive()){failSave("KEEPALIVE idle");running=false;return;}}
 static unsigned long last=0;if(millis()-last>=2000){last=millis();uint32_t old=seq;if(!saveSnapshot()){Serial.println("SAVE FAILED - stop test");unmountUSB();running=false;return;}if(seq!=old){Serial.print("Saved seq ");Serial.println(seq);if(uiReady&&!shutdownConfirm&&detailPage<0&&page==0)drawPage();}}
 serviceUI();
 if(running&&!heldDirection&&!wasDown)serviceGpsAuto();
 delay(20);
}

