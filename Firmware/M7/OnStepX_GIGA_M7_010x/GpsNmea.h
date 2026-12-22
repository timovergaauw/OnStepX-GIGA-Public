#pragma once
// ATGM336H NMEA0183 monitor. No Arduino dependencies; no dynamic allocation.
// GPS longitude is conventional east-positive, not OnStepX west-positive.
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

class GpsNmea {
 public:
  static constexpr uint32_t FreshMs = 5000;
  double latitude = 0, longitude = 0, altitude = 0;
  int year = 0, month = 0, day = 0, hour = 0, minute = 0, second = 0;
  int satellites = 0, quality = 0;
  uint32_t validSentences = 0, badSentences = 0;

  bool receiving(uint32_t now) const { return received && now - lastByte < FreshMs; }
  bool nmea(uint32_t now) const { return validSentences && now - lastSentence < FreshMs; }
  bool fix(uint32_t now) const {
    return nmea(now) && rmcFix && now - lastRmc < FreshMs &&
           !(ggaSeen && now - lastGga < FreshMs && quality == 0);
  }
  bool ggaFresh(uint32_t now) const { return ggaSeen && now - lastGga < FreshMs; }
  bool altitudeValid(uint32_t now) const { return fix(now) && ggaFresh(now) && hasAltitude; }
  bool utcValid(uint32_t now) const { return fix(now) && hasUtc; }
  uint32_t utcAge(uint32_t now) const { return now - lastRmc; }

  void feed(char c, uint32_t now) {
    received = true; lastByte = now;
    if (c == '$') { used = 0; collecting = true; return; }
    if (!collecting) return;
    if (c == '\r' || c == '\n') {
      collecting = false; line[used] = 0;
      if (!parse(now)) ++badSentences;
      return;
    }
    if (c < 32 || c > 126 || used >= sizeof(line)-1) {
      collecting = false; ++badSentences; return;
    }
    line[used++] = c;
  }

 private:
  char line[128]{};
  unsigned used = 0;
  bool collecting = false, received = false, rmcFix = false, hasUtc = false;
  bool ggaSeen = false, hasAltitude = false;
  uint32_t lastByte = 0, lastSentence = 0, lastRmc = 0, lastGga = 0;
  static int hex(char c) {
    if (c >= '0' && c <= '9') return c-'0';
    if (c >= 'A' && c <= 'F') return c-'A'+10;
    if (c >= 'a' && c <= 'f') return c-'a'+10;
    return -1;
  }
  static bool digit(char c) { return c >= '0' && c <= '9'; }
  static int two(const char *s) { return (s[0]-'0')*10+s[1]-'0'; }
  static bool decimal(const char *s, double &out) {
    if (!s || !*s) return false;
    const char *p=s;
    if (*p=='+'||*p=='-') ++p;
    bool digits=false, dot=false;
    for (;*p;++p) {
      if (digit(*p)) digits=true;
      else if (*p=='.'&&!dot) dot=true;
      else return false;
    }
    if (!digits) return false;
    char *end=nullptr; out=strtod(s,&end);
    return end && *end==0 && isfinite(out);
  }
  static bool integer(const char *s,int &out,int max) {
    if (!s||!*s) return false;
    int n=0;
    for (;*s;++s) { if (!digit(*s)) return false; n=n*10+(*s-'0'); if (n>max) return false; }
    out=n; return true;
  }
  static bool coordinate(const char *s,const char *hem,bool lat,double &out) {
    const int d=lat?2:3, limit=lat?90:180;
    if (!s || !hem || strlen(hem)!=1 || strlen(s)<unsigned(d+2)) return false;
    for (int i=0;i<d+2;++i) if (!digit(s[i])) return false;
    if (s[d+2] && s[d+2]!='.') return false;
    double raw;
    if (!decimal(s,raw)) return false;
    int deg=int(raw/100); double mins=raw-deg*100;
    if (mins<0||mins>=60||deg>limit||(deg==limit&&mins>0)) return false;
    if (hem[0]!=(lat?'N':'E')&&hem[0]!=(lat?'S':'W')) return false;
    out=(deg+mins/60.0)*(hem[0]=='S'||hem[0]=='W'?-1.0:1.0);
    return true;
  }
  bool dateTime(const char *t,const char *d) {
    if (strlen(t)<6||strlen(d)!=6) return false;
    for (int i=0;i<6;++i) if (!digit(t[i])||!digit(d[i])) return false;
    if (t[6]) { if (t[6]!='.'||!t[7]) return false; for (const char *p=t+7;*p;++p) if (!digit(*p)) return false; }
    int h=two(t),m=two(t+2),s=two(t+4),dd=two(d),mm=two(d+2),yy=2000+two(d+4);
    static const int days[]={31,28,31,30,31,30,31,31,30,31,30,31};
    if (h>23||m>59||s>59||mm<1||mm>12||dd<1||
        dd>days[mm-1]+(mm==2&&yy%4==0?1:0)) return false;
    year=yy;month=mm;day=dd;hour=h;minute=m;second=s;return true;
  }
  bool parse(uint32_t now) {
    char *star=strchr(line,'*');
    if (!star||strlen(star)!=3) return false;
    int hi=hex(star[1]),lo=hex(star[2]); if (hi<0||lo<0) return false;
    uint8_t sum=0; for (char *p=line;p<star;++p) sum^=uint8_t(*p);
    if (sum!=uint8_t(hi*16+lo)) return false;
    *star=0;
    char *f[24]; unsigned n=1; f[0]=line;
    for (char *p=line;*p;++p) if (*p==',') {
      if(n>=24) return false;
      *p=0; f[n++]=p+1;
    }
    if (strlen(f[0])!=5) return false;
    ++validSentences; lastSentence=now;
    // GP/GN/BD/GL/GA talker prefixes all use the same RMC/GGA layout.
    if (!strcmp(f[0]+2,"RMC")) {
      lastRmc=now; rmcFix=false; hasUtc=false;
      if (n<10||strcmp(f[2],"A")) return true;
      double lat,lon;
      if (!coordinate(f[3],f[4],true,lat)||!coordinate(f[5],f[6],false,lon)) return true;
      latitude=lat;longitude=lon;rmcFix=true;hasUtc=dateTime(f[1],f[9]);
    } else if (!strcmp(f[0]+2,"GGA")) {
      ggaSeen=true;lastGga=now;quality=0;satellites=0;hasAltitude=false;
      if(n<11||!integer(f[6],quality,9)||!integer(f[7],satellites,99)) { quality=0; return true; }
      double value;
      if(quality>0&&!strcmp(f[10],"M")&&decimal(f[9],value)) { altitude=value;hasAltitude=true; }
    }
    return true;
  }
};

