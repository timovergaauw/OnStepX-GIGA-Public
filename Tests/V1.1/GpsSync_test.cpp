#include "GpsSync.h"
#include <cassert>
#include <vector>
#include <iostream>

static void feed(GpsNmea &gps,const char *payload,uint32_t now) {
 unsigned char sum=0;for(auto p=payload;*p;++p)sum^=*p;
 char tail[8];snprintf(tail,sizeof(tail),"*%02X\r\n",sum);
 for(char c:std::string("$")+payload+tail)gps.feed(c,now);
}
static GpsNmea fix(uint32_t now=100){
 GpsNmea gps;
 feed(gps,"GNRMC,233559.00,A,4807.038,N,01131.000,E,0.0,0.0,311226,,,A",now);
 feed(gps,"GNGGA,233559.00,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,",now);
 return gps;
}
// Model the documented OnStepX standard wire protocol, including local time.
// Real-board RPC/command execution remains a separate integration test.
struct Mock {
 std::string status="nNpHEo440#", align="900#", site="0#",zone="-01:00#";
 std::string lat,lon,alt,localDate="01/01/2027",localTime="00:00:00";
 std::vector<std::string> writes;
 std::string reject, corrupt;
 int unsafeAfter=999,siteAfter=999;
 std::string cmd(const char *q) {
   std::string s(q);
   if(s==":GU#")return int(writes.size())>=unsafeAfter?"NpHEo440#":status;
   if(s==":A?#")return align;
   if(s==":W?#")return int(writes.size())>=siteAfter?"1#":site;
   if(s==":GG#")return zone;
   if(s==":GtH#")return corrupt==s?"+00*00:00.000#":lat+"#";
   if(s==":GgH#")return lon+"#";
   if(s==":Gv#")return alt+"#";
   if(s==":GX89#")return "0";
   if(s==":GX81#"||s==":GX80#"){
     if(corrupt==s)return "00/00/00#";
     std::string d=localDate.substr(0,6)+localDate.substr(8,2);
     int offset;int64_t sec;GpsSync::Calendar utc;
     assert(GpsSync::parseTimezone(GpsSync::unframe(zone),offset));
     assert(GpsSync::parseClock(d,localTime,sec));
     assert(GpsSync::fromSeconds(sec+int64_t(offset)*60,utc));
     return (s==":GX81#"?GpsSync::date(utc,false):GpsSync::time(utc))+"#";
   }
   assert(s[0]==':'&&s[1]=='S');
   writes.push_back(s);
   if(s.compare(0,3,reject)==0&&!reject.empty())return "0";
   auto v=s.substr(3,s.size()-4);
   switch(s[2]){
     case 't':lat=v;break;
     case 'g':lon=v;break;
     case 'v':alt=v;break;
     case 'C':{
       // Model the actual native M4 0.08f Site::strToDate behavior:
       // a four-digit input is silently truncated to the first two digits.
       assert(v.size()==8||v.size()==10);
       int yy=GpsSync::two(v,6), year=yy+(yy>20?2000:2100);
       localDate=v.substr(0,6)+std::to_string(year);break;
     }
     case 'L':localTime=v;break;
     default:assert(false);
   }return "1";
 }
};
static GpsSync::Result run(GpsNmea &g,Mock &m,uint32_t now=100) {
 return GpsSync::apply(g,[&](const char *q){return m.cmd(q);},[&](){return now;},[](){});
}
int main(){
 using namespace GpsSync;
 int offset;assert(parseTimezone("-05:45",offset)&&offset==-345);assert(parseTimezone("+12:00",offset)&&offset==720);
 assert(!parseTimezone("-14:00",offset)&&!parseTimezone("+01:15",offset)&&!parseTimezone("garbage",offset));
 int64_t seconds;
 Calendar c={2024,2,29,23,59,59};assert(toSeconds(c,seconds));assert(fromSeconds(seconds+1,c)&&date(c)=="03/01/2024");
 c={2026,1,1,0,0,0};assert(toSeconds(c,seconds));assert(fromSeconds(seconds-1,c)&&date(c)=="12/31/2025");
 c={2099,12,31,23,59,59};assert(toSeconds(c,seconds)&&!fromSeconds(seconds+1,c));
 assert(dms(89.999999999,true)=="+90*00:00.000");
 assert(dms(-179.999999999,false)=="-180*00:00.000");
 assert(dms(-0.25,true)=="-00*15:00.000");
 assert(angleMatches("+180*00:00.000#", -180,false));
 assert(!angleMatches("+001*00:00.000#",-1,false));
 assert(!mountSafe("nNpHhEo440#")&&!mountSafe("NpHEo440#")&&!mountSafe("nNpEo440#")&&!mountSafe("nNpHEo440"));
 assert(!alignmentSafe("911#")&&!alignmentSafe("921#")&&alignmentSafe("900#"));
 auto gps=fix();Mock m;auto r=run(gps,m);assert(r.ok&&r.attempted&&m.writes.size()==5);
 assert(m.lat=="+48*07:02.280"&&m.lon=="-011*31:00.000"&&m.alt=="545.4");
 assert(m.localDate=="01/01/2027"&&m.localTime=="00:35:59");
 assert(m.writes[3]==":SC01/01/27#");
 Mock nativeBug;assert(nativeBug.cmd(":SC12/21/2026#")=="1"&&nativeBug.localDate=="12/21/2120");
 assert(nativeBug.cmd(":SC12/21/26#")=="1"&&nativeBug.localDate=="12/21/2026");
 Mock east;east.zone="-05:45#";r=run(gps,east);assert(r.ok&&east.localTime=="05:20:59"&&east.localDate=="01/01/2027");
 Mock west;west.zone="+12:00#";r=run(gps,west);assert(r.ok&&west.localDate=="12/31/2026"&&west.localTime=="11:35:59");
 GpsNmea southern;feed(southern,"GPRMC,000001,A,4807.038,S,01131.000,W,0.0,0.0,010127,,,A",100);
 Mock sw;sw.zone="+01:00#";r=run(southern,sw);assert(r.ok&&sw.writes.size()==4&&sw.lat=="-48*07:02.280"&&sw.lon=="+011*31:00.000"&&sw.localDate=="12/31/2026"&&sw.localTime=="23:00:01");
 GpsNmea old;feed(old,"GPRMC,000001,A,4807.038,N,01131.000,E,0.0,0.0,010120,,,A",100);
 Mock obsolete;r=run(old,obsolete);assert(!r.ok&&!r.attempted&&obsolete.writes.empty());
 GpsNmea none;Mock n;r=run(none,n);assert(!r.ok&&!r.attempted&&n.writes.empty());
 auto estimated=fix();feed(estimated,"GNGGA,233559.00,4807.038,N,01131.000,E,6,08,0.9,545.4,M,46.9,M,,",100);
 Mock est;r=run(estimated,est);assert(!r.ok&&est.writes.empty());
 Mock stale;r=run(gps,stale,5100);assert(!r.ok&&stale.writes.empty());
 Mock tracking;tracking.status="NpHEo440#";r=run(gps,tracking);assert(!r.ok&&!r.attempted&&tracking.writes.empty());
 Mock align;align.align="921#";r=run(gps,align);assert(!r.ok&&align.writes.empty());
 Mock zoneBad;zoneBad.zone="@TIMEOUT";r=run(gps,zoneBad);assert(!r.ok&&zoneBad.writes.empty());
 Mock moving;moving.unsafeAfter=1;r=run(gps,moving);assert(!r.ok&&r.attempted&&moving.writes.size()==1);
 Mock slotChanged;slotChanged.siteAfter=1;r=run(gps,slotChanged);assert(!r.ok&&r.attempted&&slotChanged.writes.size()==1);
 Mock rejected;rejected.reject=":Sg";r=run(gps,rejected);assert(!r.ok&&r.attempted&&rejected.writes.size()==2);
 Mock wrong;wrong.corrupt=":GtH#";r=run(gps,wrong);assert(!r.ok&&wrong.writes.size()==1);
 Mock clock;clock.corrupt=":GX80#";r=run(gps,clock);assert(!r.ok&&clock.writes.size()==5);
 Mock lost;auto changing=fix();r=apply(changing,[&](const char *q){return lost.cmd(q);},[](){return 100U;},[&](){if(!lost.writes.empty())feed(changing,"GPRMC,233559,V,,,,,,,311226,,,N",100);});assert(!r.ok&&lost.writes.size()==1);
 auto rollover=fix(UINT32_MAX-10);int64_t ep;assert(utcNow(rollover,1000,ep));assert(fromSeconds(ep,c)&&c.second==0&&c.minute==36);
 std::cout<<"GPS sync tests passed (calendar, offset, longitude, command sequence, guards, failures)\n";
}
