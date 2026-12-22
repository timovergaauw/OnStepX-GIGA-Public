#include <string>
#include <cassert>
#include <cstdio>
static unsigned long clockNow=100;
static unsigned long millis(){return clockNow;}
static int state=0,writes=0;static bool enabled=true, reject=false,badFrame=false;
static bool resultOk=false;static std::string message;
static std::string command(const char *q){
 std::string c=q;
 if(c==":GXY1#")return enabled?"AUX,1#":"0";
 if(c==":GXX1#")return badFrame?"0":state?"1#":"0#";
 if(c==":SXX1,V1#"||c==":SXX1,V0#"){++writes;if(reject)return "0";state=c==":SXX1,V1#";return "1";}
 assert(false);return "";
}
static bool accepted(const std::string&r){return r=="1"||r=="1#";}
static void configResult(const char*m,bool ok){message=m;resultOk=ok;}
static void buttonUI(int,int,int,int,const char*,bool){}
#include "AuxQuick.h"
int main(){
 assert(quickAuxRead(true)==0);drawQuickAux();
 quickAuxTouch();assert(state==1&&writes==1&&resultOk);
 state=0;quickAuxTouch();assert(state==0&&writes==1&&resultOk);
 quickAuxTouch();assert(state==1&&writes==2&&resultOk);
 reject=true;quickAuxTouch();assert(state==1&&writes==3&&!resultOk);
 reject=false;badFrame=true;quickAuxTouch();assert(writes==3&&!resultOk&&quickAuxState==-1);
 badFrame=false;enabled=false;quickAuxTouch();assert(writes==3&&!resultOk);
 puts("AUX command and readback tests passed");
}

