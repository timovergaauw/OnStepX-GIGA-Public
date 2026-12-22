/*
 * Title       OnStepX
 * by          Howard Dutton
 *
 * Copyright (C) 2021-2026 Howard Dutton
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 * Description:
 *   Full featured telescope control for
 *   Equatorial and Alt-Az mounts
 *   Rotator
 *   Focusers
 *   Accessories (automatic covers, dew heaters, etc.)
 *
 * Author: Howard Dutton
 *   http://www.stellarjourney.com
 *   hjd1964@gmail.com
 *
 * Revision history, and newer versions:
 *   See GitHub: https://github.com/hjd1964/OnStep
 *
 * Documentation:
 *   https://groups.io/g/onstep/wiki/home
 *
 * Discussion, Questions, ...etc
 *   https://groups.io/g/onstep
 */

// Use tabs "Config..." to configure OnStep to your requirements

// Firmware version ----------------------------------------------------------------------------------------------------------------
#define FirmwareName                "On-Step"
#define FirmwareVersionMajor        10
#define FirmwareVersionMinor        29     // minor version 00 to 99
#define FirmwareVersionPatch        "g"    // for example major.minor patch: 10.03c
#define FirmwareVersionConfig       6      // internal, for tracking configuration file changes

#include <RPC.h>
#include <atomic>
#include <cstdio>
#include "src/telescope/mount/guide/Guide.h"
#include "src/Common.h"
#include "src/Validate.h"
#include "src/lib/nv/Nv.h"
#include "src/lib/analog/Analog.h"
#include "src/lib/gpioEx/GpioEx.h"
#include "src/lib/sense/Sense.h"
#include "src/lib/tasks/OnTask.h"

#include "src/telescope/Telescope.h"
extern Telescope telescope;

#include "src/plugins/Plugins.config.h"

#if DEBUG == PROFILER
  extern void profiler();
#endif

void sensesPoll() {
  sense.poll();
}

// Bench RPC mailbox: RPC callbacks never run telescope commands themselves.
#include "src/libApp/commands/CommandBroker.h"
static std::atomic<int> rpcState{0}; // 0 idle, 1 filling, 2 queued, 3 running, 4 reply
static std::atomic<int> startup{0};
static char rpcCmd[40], rpcReply[80];
static uint8_t rpcHandle = 0;
static bool rpcNoReply = false;
std::string gigaPortVersion() { return "0.08f"; }
// RPC callbacks access only staging buffers, never the live NV device.
uint8_t gigaNvBytes[32768];
uint32_t gigaNvGeneration=0;
static uint8_t nvStage[32768];
static std::atomic<int> nvState{0}; // 0 loading, 1 boot requested, 2 idle, 3 snapshot requested, 4 snapshot ready
static int loadNext=0;
static uint32_t snapGeneration=0;
int nvLoadWord(int index,uint32_t word) {
  if(nvState.load()!=0 || index!=loadNext || index<0 || index>=8192) return 0;
  for(int j=0;j<4;j++) nvStage[index*4+j]=uint8_t(word>>(8*j));
  ++loadNext; return 1;
}
int nvBoot(int blank) {
  if(nvState.load()!=0 || (blank!=1 && loadNext!=8192)) return 0;
  if(blank==1) memset(nvStage,255,sizeof(nvStage));
  nvState.store(1); return 1;
}
int nvRequest() { int e=2; return nvState.compare_exchange_strong(e,3)?1:0; }
int nvReady() { return nvState.load()==4; }
uint32_t nvGeneration() { return snapGeneration; }
uint32_t nvWord(int index) {
  if(nvState.load()!=4 || index<0 || index>=8192) return 0;
  uint32_t v=0; for(int j=0;j<4;j++) v|=uint32_t(nvStage[index*4+j])<<(8*j); return v;
}
int nvRelease() { int e=4; return nvState.compare_exchange_strong(e,2)?1:0; }
void nvSnapshotService() {
  if(nvState.load()==3) { memcpy(nvStage,gigaNvBytes,sizeof(nvStage)); snapGeneration=gigaNvGeneration; nvState.store(4); }
}
int gigaStatus() { return startup.load(); }
int gigaSubmitMode(std::string cmd, bool noReply) {
  if (startup.load() != 1) return -1;
  // One printable, colon-framed command; reserve space for the NUL.
  if (cmd.size()<3 || cmd.size()>=sizeof(rpcCmd) ||
      cmd.size()>=COMMAND_BROKER_COMMAND_LEN || cmd.front()!=':' || cmd.back()!='#') return -2;
  for (size_t i=1;i+1<cmd.size();++i) {
    unsigned char c=cmd[i];
    if (c<32 || c>126 || c=='#') return -2;
  }
  int expected=0;
  if (!rpcState.compare_exchange_strong(expected,1)) return 0;
  rpcNoReply = noReply;
  memcpy(rpcCmd,cmd.c_str(),cmd.size()+1);
  rpcState.store(2); return 1;
}
int gigaSubmit(std::string cmd) { return gigaSubmitMode(cmd,false); }
int gigaSend(std::string cmd) { return gigaSubmitMode(cmd,true); }
std::string gigaResult() {
  int expected=4;
  if (!rpcState.compare_exchange_strong(expected,1)) return "@PENDING";
  std::string result(rpcReply); rpcState.store(0); return result;
}
void gigaService() {
  if (rpcState.load()==2) {
    if (rpcNoReply) {
      strcpy(rpcReply,commandBroker.send(rpcCmd)?"@QUEUED_NO_REPLY":"@QUEUE_ERROR");
      rpcState.store(4);
      return;
    }
    rpcHandle=commandBroker.request(rpcCmd,1000);
    if (!rpcHandle) { strcpy(rpcReply,"@QUEUE_ERROR"); rpcState.store(4); }
    else rpcState.store(3);
  }
  if (rpcState.load()==3) {
    auto state=commandBroker.result(rpcHandle,rpcReply,sizeof(rpcReply));
    if (state==CB_DONE) rpcState.store(4);
    else if (state==CB_TIMEOUT || state==CB_FREE) { strcpy(rpcReply,"@TIMEOUT"); rpcState.store(4); }
  }
}
// Touch hand control: all guide calls run in the OnStepX main loop.
#include "src/telescope/mount/guide/Guide.h"
static std::atomic<int> handWanted{0}, handRate{2}, handResult{0};
static std::atomic<uint32_t> handBeat{0};
static int handRunning=0;
int handStart(int d,int rate) {
  if(startup.load()!=1 || d<1 || d>4 || rate<0 || rate>9 || handWanted.load()!=0) return 0;
  handRate.store(rate); handBeat.store(millis()); handResult.store(0); handWanted.store(d); return 1;
}
int handKeep(int d) {
  if(d<1 || d>4 || handWanted.load()!=d || uint32_t(millis()-handBeat.load())>=350) return 0;
  handBeat.store(millis()); return 1;
}
int handStop(int all) { handWanted.store(all ? -1 : 0); return 1; }
int handStatus() { return handResult.load(); }
#ifdef MOUNT_PRESENT
CommandError handGuide(char c0,char c1) {
  char reply[80]={}, cmd[3]={c0,c1,0}, param[1]={0};
  bool suppress=false,numeric=true; CommandError error=CE_NONE;
  guide.command(reply,cmd,param,&suppress,&numeric,&error); return error;
}
#endif
void handService() {
  int d=handWanted.load();
  if(d>0 && uint32_t(millis()-handBeat.load())>=350) {
    int expected=d; handWanted.compare_exchange_strong(expected,0); d=handWanted.load(); handResult.store(-2);
  }
#ifdef MOUNT_PRESENT
  if(d==-1) { handGuide('Q',0); handRunning=0; int expected=-1; handWanted.compare_exchange_strong(expected,0); return; }
  if(handRunning && d!=handRunning) { handGuide('Q'," nwes"[handRunning]); handRunning=0; }
  if(d>0 && !handRunning) {
    handGuide('R',char('0'+handRate.load()));
    auto e=handGuide('M'," nwes"[d]);
    if(e==CE_NONE) { handRunning=d; handResult.store(1); }
    else { handResult.store(-3); int expected=d; handWanted.compare_exchange_strong(expected,0); }
  }
#else
  handWanted.store(0); handResult.store(-3);
#endif
}
extern std::string gigaTimerDiag();
extern std::string gigaMotorDiag();
extern std::string gigaCommandDiag();
static std::atomic<unsigned long> guideSnapshot{0};
// Read GPIO input registers without changing pin mode or output state.
static int gigaPinLevel(int pin) {
  PinName pn = digitalPinToPinName(pin);
  if (pn == NC) return -1;
  unsigned int port = ((unsigned int)pn >> 4) & 15U;
  unsigned int bit = (unsigned int)pn & 15U;
  GPIO_TypeDef * const ports[] = {GPIOA,GPIOB,GPIOC,GPIOD,GPIOE,GPIOF,GPIOG,GPIOH,GPIOI,GPIOJ,GPIOK};
  if(port >= sizeof(ports)/sizeof(ports[0])) return -1;
  return (ports[port]->IDR >> bit) & 1U;
}
std::string gigaIoDiag() {
  char b[220]; unsigned long g=guideSnapshot.load();
  snprintf(b,sizeof(b),"%lu ms GUIDE state=%lu RA=%lu DEC=%lu\nGPIO RA STEP=%d DIR=%d EN=%d DEC STEP=%d DIR=%d EN=%d\n",(unsigned long)millis(),g>>2,g&1UL,(g>>1)&1UL,gigaPinLevel(22),gigaPinLevel(23),gigaPinLevel(26),gigaPinLevel(24),gigaPinLevel(25),gigaPinLevel(27));
  return std::string(b)+gigaCommandDiag();
}
std::string gigaDiag() { return std::to_string(millis()) + " ms\n" + gigaMotorDiag() + gigaTimerDiag(); }

void setup() {
  RPC.begin();
  RPC.bind("handStart",handStart); RPC.bind("handKeep",handKeep); RPC.bind("handStop",handStop); RPC.bind("handStatus",handStatus);
  RPC.bind("gigaStatus",gigaStatus);
  RPC.bind("gigaDiag",gigaDiag);
  RPC.bind("gigaIoDiag",gigaIoDiag);
  RPC.bind("gigaPortVersion",gigaPortVersion);
  RPC.bind("gigaSend",gigaSend);
  RPC.bind("gigaSubmit",gigaSubmit);
  RPC.bind("gigaResult",gigaResult);
  RPC.bind("nvLoadWord",nvLoadWord); RPC.bind("nvBoot",nvBoot);
  RPC.bind("nvRequest",nvRequest); RPC.bind("nvReady",nvReady);
  RPC.bind("nvGeneration",nvGeneration); RPC.bind("nvWord",nvWord); RPC.bind("nvRelease",nvRelease);
  while(nvState.load()!=1) delay(10);
  memcpy(gigaNvBytes,nvStage,sizeof(nvStage)); nvState.store(2);
  #if ADDON_SELECT_PIN != OFF
    pinModeEx2(ADDON_SELECT_PIN, OUTPUT, HIGH);
  #endif

  #if DEBUG != OFF
    SERIAL_DEBUG.begin(SERIAL_DEBUG_BAUD);
    delay(2000);
  #endif

  // let any special processing the pinmap needs happen
  #ifdef PIN_INIT
    PIN_INIT();
  #endif

  // say hello
  VLF("");
  VF("MSG: OnStepX, version "); V(FirmwareVersionMajor); V("."); V(FirmwareVersionMinor); VL(FirmwareVersionPatch);
  VF("MSG: OnStepX, MCU "); VLF(MCU_STR);
  VF("MSG: OnStepX, pinmap "); VLF(PINMAP_STR);

  // start low level hardware
  VLF("MSG: System, HAL initialize");
  HAL_INIT();
  WIRE_INIT();

  analog.begin();

  nv().setGate(&xBusy);
  if (!nv().init()) {
    DLF("ERR: Setup, NV (EEPROM/FRAM/Flash/etc.) device not found!");
  }
  delay(2000);

  #if defined(NV_WIPE) && NV_WIPE == ON
    nv().wipe();
  #endif

  // start input sense polling task
  int pollingRate = round((1000.0F/HAL_FRACTIONAL_SEC)/2.0F);
  if (pollingRate < 1) pollingRate = 1;
  VF("MSG: System, start input sense service task (rate "); V(pollingRate); VF("ms priority 7)... ");
  if (tasks.add(pollingRate, 0, true, 7, sensesPoll, "SysSens")) { VLF("success"); } else { VLF("FAILED!"); }

  // start telescope object
  telescope.init(FirmwareName, FirmwareVersionMajor, FirmwareVersionMinor, FirmwareVersionPatch, FirmwareVersionConfig);

  // start command channel tasks
  commandChannelInit();

  tasks.yield(2000);

  // start any plugins
  #if PLUGIN1 != OFF
    PLUGIN1.init();
  #endif
  #if PLUGIN2 != OFF
    PLUGIN2.init();
  #endif
  #if PLUGIN3 != OFF
    PLUGIN3.init();
  #endif
  #if PLUGIN4 != OFF
    PLUGIN4.init();
  #endif
  #if PLUGIN5 != OFF
    PLUGIN5.init();
  #endif
  #if PLUGIN6 != OFF
    PLUGIN6.init();
  #endif
  #if PLUGIN7 != OFF
    PLUGIN7.init();
  #endif
  #if PLUGIN8 != OFF
    PLUGIN8.init();
  #endif

  // start task manager debug events
  #if DEBUG == PROFILER
    tasks.add(142, 0, true, 7, profiler, "Profilr");
  #endif

  sense.poll();

  telescope.ready = true;
  startup.store((initError.nv || initError.value || initError.driver || initError.gpio || initError.tls || initError.weather) ? -1 : 1);
}

void loop() {
  guideSnapshot.store(((unsigned long)guide.state<<2) | (guide.activeAxis1()?1UL:0UL) | (guide.activeAxis2()?2UL:0UL));
  handService();
  gigaService();
  nvSnapshotService();
  tasks.yield();
}
