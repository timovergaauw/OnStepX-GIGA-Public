#pragma once
// Test67: use OnStepX Feature 1; never drive the relay directly from the display core.
static int quickAuxState=-1;
static bool quickAuxVerified=false;
static unsigned long lastAuxPoll=0;
static int quickAuxRead(bool verify=false){
 lastAuxPoll=millis();
 if(verify||!quickAuxVerified)quickAuxVerified=(command(":GXY1#")=="AUX,1#");
 if(!quickAuxVerified){quickAuxState=-1;return -1;}
 auto r=command(":GXX1#");
 quickAuxState=r=="0#"?0:r=="1#"?1:-1;
 if(quickAuxState<0)quickAuxVerified=false;
 return quickAuxState;
}
static void drawQuickAux(){
 buttonUI(506,370,270,42,quickAuxState==1?"AUX ON - switch OFF":quickAuxState==0?"AUX OFF - switch ON":"AUX - read status",quickAuxState==1);
}
static void quickAuxTouch(){
 // Re-read before action; if remote SWS/ASCOM changed state, show it, don't blindly toggle.
 int shownState=quickAuxState, live=quickAuxRead(true);
 if(live<0){configResult("AUX unavailable - check Feature 1",false);return;}
 if(live!=shownState){configResult("AUX status refreshed - tap again",true);return;}
 int wanted=1-live;
 bool acceptedWrite=accepted(command(wanted?":SXX1,V1#":":SXX1,V0#"));
 bool verified=quickAuxRead()==wanted;
 configResult(acceptedWrite&&verified?(wanted?"AUX ON":"AUX OFF"):"AUX command / readback failed",acceptedWrite&&verified);
}
