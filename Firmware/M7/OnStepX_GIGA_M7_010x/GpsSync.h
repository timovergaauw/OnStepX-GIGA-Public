#pragma once
// V1.1: M7-side GPS -> standard OnStepX commands. Host-testable C++11.
// GPS = UTC, east positive; OnStepX = local standard time and west positive.
#include "GpsNmea.h"
#include <string>
#include <cstdio>
#include <cmath>

namespace GpsSync {
struct Calendar { int year, month, day, hour, minute, second; };
inline int daysInMonth(int y, int m) {
  static const int days[] = {31,28,31,30,31,30,31,31,30,31,30,31};
  return m>=1 && m<=12 ? days[m-1]+(m==2 && y%4==0 && (y%100!=0 || y%400==0)) : 0;
}
inline bool toSeconds(const Calendar &c, int64_t &t) {
  if(c.year<2000||c.year>2099||c.month<1||c.month>12||c.day<1||
     c.day>daysInMonth(c.year,c.month)||c.hour<0||c.hour>23||
     c.minute<0||c.minute>59||c.second<0||c.second>59)return false;
  int days=0;
  for(int y=2000;y<c.year;++y)days+=365+(daysInMonth(y,2)==29);
  for(int m=1;m<c.month;++m)days+=daysInMonth(c.year,m);
  t=(int64_t(days+c.day-1)*24+c.hour)*3600+c.minute*60+c.second;
  return true;
}
inline bool fromSeconds(int64_t t, Calendar &c) {
  if(t<0||t>=36525LL*86400)return false;
  int days=int(t/86400), s=int(t%86400);
  c.year=2000;
  while(days>=365+(daysInMonth(c.year,2)==29)){days-=365+(daysInMonth(c.year,2)==29);++c.year;}
  c.month=1;
  while(days>=daysInMonth(c.year,c.month)){days-=daysInMonth(c.year,c.month);++c.month;}
  c.day=days+1;c.hour=s/3600;c.minute=s/60%60;c.second=s%60;return true;
}
inline bool digits(const std::string &s,size_t pos,size_t n) {
  if(pos+n>s.size())return false;
  while(n--){if(s[pos]<'0'||s[pos]>'9')return false;++pos;}
  return true;
}
inline int two(const std::string &s,size_t pos){return (s[pos]-'0')*10+s[pos+1]-'0';}
inline std::string unframe(std::string s){if(!s.empty()&&s.back()=='#')s.pop_back();return s;}
inline bool accepted(const std::string &s){return s=="1"||s=="1#";}
inline bool parseTimezone(const std::string &s,int &minutes) {
  if(s.size()!=6||(s[0]!='+'&&s[0]!='-')||s[3]!=':'||!digits(s,1,2)||!digits(s,4,2))return false;
  int m=two(s,4);if(m!=0&&m!=30&&m!=45)return false;
  minutes=(two(s,1)*60+m)*(s[0]=='-'?-1:1);
  return minutes>=-825&&minutes<=720;
}
inline bool validFix(const GpsNmea &gps,uint32_t now){
  // RMC A is required. If GGA is present, reject estimated/manual/simulated fixes.
  return gps.utcValid(now)&&(!gps.ggaFresh(now)||(gps.quality>=1&&gps.quality<=5));
}
inline bool utcNow(const GpsNmea &gps,uint32_t now,int64_t &utc) {
  if(!validFix(gps,now))return false;
  Calendar c={gps.year,gps.month,gps.day,gps.hour,gps.minute,gps.second};
  if(!toSeconds(c,utc))return false;
  utc+=gps.utcAge(now)/1000U;return true;
}
inline std::string date(const Calendar &c,bool fourDigit=true){
  char b[20];if(fourDigit)snprintf(b,sizeof(b),"%02d/%02d/%04d",c.month,c.day,c.year);
  else snprintf(b,sizeof(b),"%02d/%02d/%02d",c.month,c.day,c.year%100);
  return b;
}
// M4 0.08f Site::strToDate checks strlen after advancing its input pointer.
// Four-digit years lose their final two digits. Use its standard YY wire format.
// Its native YY mapping assigns 00..20 to 2100..2120, so reject those years.
inline std::string onstepDate(const Calendar &c){
  return c.year>=2021&&c.year<=2099?date(c,false):"";
}
inline std::string time(const Calendar &c){
  char b[16];snprintf(b,sizeof(b),"%02d:%02d:%02d",c.hour,c.minute,c.second);return b;
}
inline bool parseClock(const std::string &d,const std::string &t,int64_t &seconds){
  if(d.size()!=8||d[2]!='/'||d[5]!='/'||!digits(d,0,2)||!digits(d,3,2)||!digits(d,6,2)||
     t.size()!=8||t[2]!=':'||t[5]!=':'||!digits(t,0,2)||!digits(t,3,2)||!digits(t,6,2))return false;
  Calendar c={2000+two(d,6),two(d,0),two(d,3),two(t,0),two(t,3),two(t,6)};
  return toSeconds(c,seconds);
}
inline std::string dms(double value,bool lat) {
  if(!std::isfinite(value)||fabs(value)>(lat?90.0:180.0))return "";
  long n=lround(fabs(value)*3600000.0);
  long deg=n/3600000, min=n/60000%60, sec=n/1000%60, ms=n%1000;
  char b[24];snprintf(b,sizeof(b),lat?"%c%02ld*%02ld:%02ld.%03ld":"%c%03ld*%02ld:%02ld.%03ld",value<0?'-':'+',deg,min,sec,ms);
  return b;
}
inline bool parseDms(const std::string &s,bool lat,double &v) {
  size_t w=lat?2:3;
  if(s.size()!=w+11|| (s[0]!='+'&&s[0]!='-') ||s[w+1]!='*'||s[w+4]!=':'||s[w+7]!='.'||
     !digits(s,1,w)||!digits(s,w+2,2)||!digits(s,w+5,2)||!digits(s,w+8,3))return false;
  int deg=0;for(size_t i=1;i<=w;++i)deg=deg*10+s[i]-'0';
  double min=two(s,w+2),sec=two(s,w+5)+atoi(s.substr(w+8).c_str())/1000.0;
  if(min>=60||sec>=60||deg>(lat?90:180)||(deg==(lat?90:180)&&(min||sec)))return false;
  v=(deg+min/60.0+sec/3600.0)*(s[0]=='-'?-1:1);return true;
}
inline bool angleMatches(const std::string &reply,double want,bool lat) {
  double got;if(!parseDms(unframe(reply),lat,got))return false;
  double delta=fabs(got-want);if(!lat&&delta>180)delta=fabs(360-delta);
  return delta<=0.002/3600.0;
}
// Strict pre-flight: home, idle, tracking off, no alignment started/completed.
inline bool mountSafe(const std::string &s){
  return s.size()>4&&s[0]!='@'&&s.back()=='#'&&s.find('n')!=std::string::npos&&
    s.find('N')!=std::string::npos&&s.find('H')!=std::string::npos&&
    s.find_first_of("IhGgFfw")==std::string::npos&&
    (s.find('p')!=std::string::npos||s.find('P')!=std::string::npos);
}
inline bool alignmentSafe(const std::string &s){
  return s.size()==4&&s.back()=='#'&&s[0]>='1'&&s[0]<='9'&&s[1]=='0'&&s[2]=='0';
}
inline bool siteSlot(const std::string &s){return s.size()==2&&s[0]>='0'&&s[0]<='3'&&s[1]=='#';}
struct Result { bool ok; bool attempted; const char *message; };
template<class Command> bool idle(Command &cmd){
  return mountSafe(cmd(":GU#"))&&alignmentSafe(cmd(":A?#"));
}
// No rollback of accepted commands; report partial state. Each write rechecks
// the mount, alignment, site slot, timezone and fresh GPS. External clients
// must not issue other commands during this short, sequential transaction.
template<class Command,class Now,class Service>
Result apply(GpsNmea &gps,Command cmd,Now now,Service service){
  bool attempted=false;
  auto fail=[&](const char *why)->Result{return {false,attempted,why};};
  if(!validFix(gps,now()))return fail("GPS fix / UTC required");
  if(!idle(cmd))return fail("Home / tracking OFF / align idle required");
  const auto slot=cmd(":W?#");
  const auto zone=unframe(cmd(":GG#"));
  int offset=0;
  if(!siteSlot(slot)||!parseTimezone(zone,offset))return fail("Site / timezone unavailable");
  service();
  if(!validFix(gps,now()))return fail("GPS fix lost");
  double lat=gps.latitude,lon=-gps.longitude,alt=gps.altitude;
  bool useAlt=gps.altitudeValid(now())&&std::isfinite(alt)&&alt>=-100.0&&alt<=8848.0;
  auto guard=[&](){
    if(cmd(":W?#")!=slot||unframe(cmd(":GG#"))!=zone||
       !alignmentSafe(cmd(":A?#"))||!mountSafe(cmd(":GU#")))return false;
    service();return validFix(gps,now());
  };
  auto send=[&](const std::string &s){attempted=true;return accepted(cmd(s.c_str()));};
  const std::string a=dms(lat,true),b=dms(lon,false);
  if(a.empty()||b.empty())return fail("GPS coordinates invalid");
  // Validate time and the timezone-adjusted calendar before any setters.
  int64_t utc;Calendar local;
  if(!utcNow(gps,now(),utc)||!fromSeconds(utc-int64_t(offset)*60,local)||onstepDate(local).empty())return fail("GPS date / timezone range");
  if(!guard()||!send(":St"+a+"#")||!angleMatches(cmd(":GtH#"),lat,true))return fail("Latitude not verified");
  if(!guard()||!send(":Sg"+b+"#")||!angleMatches(cmd(":GgH#"),lon,false))return fail("Longitude not verified");
  if(useAlt){
    char v[24];snprintf(v,sizeof(v),"%.1f",alt);
    if(!guard()||!send(std::string(":Sv")+v+"#"))return fail("Elevation not accepted");
    auto reply=unframe(cmd(":Gv#"));char *end=nullptr;double read=strtod(reply.c_str(),&end);
    if(end==reply.c_str()||*end||!std::isfinite(read)||fabs(read-alt)>0.11)return fail("Elevation not verified");
  }
  if(!guard()||!utcNow(gps,now(),utc)||!fromSeconds(utc-int64_t(offset)*60,local))return fail("GPS date unavailable");
  auto localDate=onstepDate(local);
  if(localDate.empty())return fail("GPS year outside M4 range");
  if(!send(":SC"+localDate+"#"))return fail("Date not accepted");
  if(!guard()||!utcNow(gps,now(),utc)||!fromSeconds(utc-int64_t(offset)*60,local))return fail("GPS time unavailable");
  auto currentDate=onstepDate(local);
  if(currentDate.empty())return fail("GPS year outside M4 range");
  if(currentDate!=localDate){
    if(!send(":SC"+currentDate+"#")||!guard()||!utcNow(gps,now(),utc)||
       !fromSeconds(utc-int64_t(offset)*60,local)||onstepDate(local)!=currentDate)return fail("Date rollover; retry");
  }
  if(!send(":SL"+time(local)+"#"))return fail("Time not accepted");
  // Verify UT1 (UTC treated as UT1, as with standard SWS setters).
  // Date on both sides of the time query avoids a mixed midnight reading.
  bool verified=false;
  for(int i=0;i<2;++i){
    auto d1=unframe(cmd(":GX81#"));
    auto t=unframe(cmd(":GX80#"));
    auto d2=unframe(cmd(":GX81#"));
    int64_t actual=0;
    service();
    if(d1==d2&&parseClock(d1,t,actual)&&utcNow(gps,now(),utc)&&llabs(actual-utc)<=3){verified=true;break;}
  }
  if(!verified)return fail("UTC readback not verified");
  auto ready=cmd(":GX89#");
  if(ready!="0"&&ready!="0#")return fail("Mount clock not ready");
  if(!guard())return fail("Mount / site changed during sync");
  return {true,attempted,useAlt?"GPS site / UTC verified":"GPS site / UTC verified (no elevation)"};
}
} // namespace GpsSync
