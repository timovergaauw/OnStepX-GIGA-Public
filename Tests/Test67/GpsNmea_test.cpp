#include "GpsNmea.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <string>

static void send(GpsNmea &p,const char* payload,uint32_t now,bool corrupt=false) {
  unsigned char sum=0;
  for (const char* q=payload;*q;q++) sum^=*q;
  char tail[8];snprintf(tail,sizeof(tail),"*%02X\r\n",sum^(corrupt?1:0));
  std::string sentence=std::string("$")+payload+tail;
  for(char c:sentence)p.feed(c,now);
}
int main(){
  GpsNmea p;
  assert(!p.receiving(0)&&!p.fix(0));
  send(p,"GNRMC,123519.00,A,4807.038,N,01131.000,E,0.0,0.0,211226,,,A",100);
  send(p,"GNGGA,123519.00,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,",100);
  assert(p.fix(100)&&p.utcValid(100)&&p.altitudeValid(100)&&p.satellites==8&&p.quality==1);
  assert(p.year==2026&&p.month==12&&p.day==21&&p.hour==12&&p.minute==35&&p.second==19);
  assert(std::fabs(p.latitude-48.1173)<1e-6&&std::fabs(p.longitude-11.5166666667)<1e-6);
  assert(std::fabs(p.altitude-545.4)<1e-6);
  send(p,"GPRMC,000000,A,4807.038,S,01131.000,W,0.0,0.0,221226,,,A",1100);
  assert(p.fix(1100)&&p.latitude<0&&p.longitude<0&&p.day==22);
  send(p,"GPRMC,000000,V,,,,,,,221226,,,N",1200,true);
  assert(p.fix(1200)&&p.badSentences==1);
  send(p,"GPRMC,000000,V,,,,,,,221226,,,N",1300);
  assert(!p.fix(1300));
  send(p,"GPRMC,000001,A,4807.038,N,01131.000,E,0,0,221226,,,A",1400);
  assert(p.fix(1400));
  send(p,"GNGGA,000001,,,,,0,00,99.99,,,,,,",1500);
  assert(!p.fix(1500)&&!p.altitudeValid(1500)&&p.satellites==0);
  send(p,"GNGGA,000002,4807.038,N,01131.000,E,1,08,0.9,10.2,M,46.9,M,,",1600);
  assert(p.fix(1600));
  assert(!p.fix(6600)&&!p.nmea(6600)&&!p.receiving(6600));
  send(p,"GNRMC,123519,A,4860.038,N,01131.000,E,0,0,211226,,,A",7000);
  assert(!p.fix(7000));
  send(p,"GNRMC,123519,A,4807.038,N,01131.000,E,0,0,310226,,,A",7100);
  assert(p.fix(7100)&&!p.utcValid(7100));
  p.feed('$',7200);for(int i=0;i<200;++i)p.feed('A',7200);p.feed('\n',7200);
  assert(p.badSentences==2);
  send(p,"GNRMC,123520,A,0000.000,N,00000.000,E,0,0,211226,,,A",7300);
  assert(p.fix(7300)&&p.utcValid(7300)&&p.latitude==0&&p.longitude==0);
  GpsNmea wrap;
  send(wrap,"GNRMC,123520,A,0000.000,N,00000.000,E,0,0,211226,,,A",UINT32_MAX-10);
  assert(wrap.fix(20)&&!wrap.fix(6000));
  std::puts("GPS NMEA tests passed");
}
