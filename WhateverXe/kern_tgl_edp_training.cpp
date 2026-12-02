// AI 修改: opt-in internal eDP training fix (-wex-edp-fix-training).
// Moved verbatim from kern_xe.cpp; no logic changes. Upstream state is read
// through the Host/State indirection documented in the header.
#include "kern_tgl_edp_training.hpp"
#include "kern_vbt.hpp"
#include "kern_xelp_platform.hpp"
#include "kern_xelp_display_resources.hpp"
#include <Headers/kern_patcher.hpp>
#include <Headers/kern_util.hpp>
#include <IOKit/IOLib.h>
#include <IOKit/IORegistryEntry.h>
#include <libkern/libkern.h>
#include <string.h>

namespace TGLEDPTraining {
namespace {
State *state {};
Host host {};

uint32_t wrapLightUp(void *controller,void *fb,void *path,const void *timing);
uint32_t wrapFramebufferPower(void *fb,uint32_t powerState);

// Internal panel DDI for the eDP fix. Unlike tglPanelDepthPort this does not
// require the port to be active (+0x117), because the fix may run during a
// wake or teardown transition.
uint32_t panelAuxDDI(void *port) {
 auto p=static_cast<uint8_t *>(port);
 auto c=host.observationController ?
  static_cast<uint8_t *>(*host.observationController) : nullptr;
 if(!p || !c || !host.active || !*host.active)return 9;
 auto cfg=*reinterpret_cast<uint32_t **>(p+0x548);
 if(!cfg || cfg[0]>1 || cfg[2]!=0 || cfg[3]!=0)return 9;
 if(!host.ports)return 9;
 const auto &ports=*host.ports;
 if(!ports.valid() || !(ports.present&(1U<<cfg[0])) ||
    !ports.port[cfg[0]].internal() || !ports.port[cfg[0]].dp())return 9;
 return cfg[0];
}

// DDI/PG power-domain repair (part of -wex-edp-fix-training). Only stale
// internal-panel references are corrected: the panel DDI/AUX reference counts
// are drained and re-established, while the donor's display-engine bring-up is
// limited to an unpowered engine with no other DDI active and is never run
// while the donor marks the controller suspended. This keeps an active HDMI/DP
// output out of the internal-panel wake path.
void powerDomainRepair(void *controller,uint32_t ddi) {
 auto s=state;
 if(!s || !s->powerDomainReady || !controller ||
    !host.observationController || ddi>1)return;
 auto ctl=static_cast<uint8_t *>(controller);
 if(ctl!=static_cast<uint8_t *>(*host.observationController))return;
 auto power=*reinterpret_cast<uint8_t **>(ctl+0xC8);
 auto access=*reinterpret_cast<void **>(ctl+0xC40);
 if(!power || *reinterpret_cast<void **>(power+0x10)!=controller ||
    *reinterpret_cast<void **>(power+0x78)!=access)return;
 using RefFn=void (*)(void *,uint32_t);
 using EngineFn=void (*)(void *);
 const auto enableAux=reinterpret_cast<RefFn>(s->powerWellEnableAux);
 const auto disableAux=reinterpret_cast<RefFn>(s->powerWellDisableAux);
 const auto enableDDI=reinterpret_cast<RefFn>(s->powerWellEnableDDI);
 const auto disableDDI=reinterpret_cast<RefFn>(s->powerWellDisableDDI);
 const auto engine=reinterpret_cast<EngineFn>(s->powerWellEnableEngine);
 if(!enableAux || !disableAux || !enableDDI || !disableDDI || !engine)return;
 // The donor counters are plain load/store fields, so one repair at a time;
 // a concurrent hotplug must never observe a half-drained state.
 if(!__sync_bool_compare_and_swap(&s->repairBusy,0U,1U))return;
 const auto orgRead=host.orgRegisterRead ? *host.orgRegisterRead : 0;
 using ReadFn=uint32_t (*)(void *,unsigned long);
 const auto readFn=reinterpret_cast<ReadFn>(orgRead);
 const auto read=[&](uint32_t reg)->uint32_t {
  return readFn ? readFn(access,reg) : UINT32_MAX;};
 auto &ddiRef=*reinterpret_cast<volatile uint32_t *>(power+0x30+4*ddi);
 auto &auxRef=*reinterpret_cast<volatile uint32_t *>(power+0x54+4*ddi);
 // One state bit per DDI, as written by the donor's hwSetPowerWellState*
 // entries to 0x45454 (DDI) and 0x45444 (AUX).
 const uint32_t panelBit=1U<<(2*ddi+1);
 constexpr uint32_t ddiMask=0x2AAAAU;
 const uint32_t mainBefore=read(0x45404),ddiStateBefore=read(0x45454);
 const uint32_t auxStateBefore=read(0x45444);
 uint32_t engineState=2;
 const uint32_t engineA=read(0x46070),engineB=read(0x45008);
 if(mainBefore!=UINT32_MAX && engineA!=UINT32_MAX && engineB!=UINT32_MAX)
  engineState=(mainBefore&1) && (engineA&(1U<<30)) && (engineB&(1U<<30)) ? 1 : 0;
 const bool external=((ddiStateBefore!=UINT32_MAX && (ddiStateBefore&ddiMask&~panelBit)) ||
   (auxStateBefore!=UINT32_MAX && (auxStateBefore&ddiMask&~panelBit)));
 uint32_t ddiDrained=0,auxDrained=0,engineCalled=0,flags=0;
 if(external)flags|=1U<<5;
 // {5, ddi, ddiBefore, auxBefore, ddiDrained, auxDrained, engineCalled,
 //  ddiAfter, auxAfter, mainBefore, ddiStateBefore, mainAfter, ddiStateAfter,
 //  suspended, flags, engineState, auxStateBefore, auxStateAfter,
 //  panelBitsBefore, panelBitsAfter}
 uint32_t rec[20] {};
 rec[0]=5;rec[1]=ddi;rec[2]=ddiRef;rec[3]=auxRef;
 rec[9]=mainBefore;rec[10]=ddiStateBefore;rec[16]=auxStateBefore;
 rec[18]=(ddiStateBefore!=UINT32_MAX && (ddiStateBefore&panelBit) ? 1U:0U) |
   (auxStateBefore!=UINT32_MAX && (auxStateBefore&panelBit) ? 2U:0U);
 auto finish=[&]() {
  rec[4]=ddiDrained;rec[5]=auxDrained;rec[6]=engineCalled;
  rec[7]=ddiRef;rec[8]=auxRef;
  rec[11]=read(0x45404);rec[12]=read(0x45454);rec[17]=read(0x45444);
  rec[13]=power[0x18];rec[14]=flags;rec[15]=engineState;
  rec[19]=(rec[12]!=UINT32_MAX && (rec[12]&panelBit) ? 1U:0U) |
   (rec[17]!=UINT32_MAX && (rec[17]&panelBit) ? 2U:0U);
  IORegistryEntry::getRegistryRoot()->setProperty("TGLEDPPowerDomainLast",rec,sizeof(rec));
  __atomic_store_n(&s->repairBusy,0U,__ATOMIC_RELEASE);
 };
 // The donor's suspended state owns the whole power transition; forcing a
 // well or the engine here would fight the native sleep/resume sequence.
 if(power[0x18]) {flags|=1U<<0;finish();return;}
 // Engine up and both panel wells already powered: nothing is stale.
 if(engineState==1 && rec[18]==3) {flags|=1U<<2;finish();return;}
 while(ddiRef && ddiDrained<16) {disableDDI(power,ddi);++ddiDrained;}
 while(auxRef && auxDrained<16) {disableAux(power,ddi);++auxDrained;}
 if(ddiRef || auxRef) {
  // Another owner kept the reference live. Restore what was removed and leave
  // the shared well/engine untouched from this path.
  if(ddiDrained)enableDDI(power,ddi);
  if(auxDrained)enableAux(power,ddi);
  flags|=1U<<10;finish();return;
 }
 if(power[0x18]) {
  // Suspended during the drain: never run the engine, only restore refs.
  if(ddiDrained)enableDDI(power,ddi);
  if(auxDrained)enableAux(power,ddi);
  flags|=1U<<9;finish();return;
 }
 // The engine sequence rewrites CDCLK, DBUF and every combo port. Run it only
 // when the engine is down and no other DDI is powered.
 if(engineState==0 && !external) {
  engine(power);engineCalled=1;flags|=1U<<4;
 } else flags|=1U<<6;
 // Restore only references removed here; a zero reference is left to the
 // native light-up so the donor count stays balanced.
 if(ddiDrained)enableDDI(power,ddi);
 if(auxDrained)enableAux(power,ddi);
 if(ddiDrained || auxDrained) {
  const uint32_t io=read(0x45454),au=read(0x45444);
  if(io==UINT32_MAX || !(io&panelBit) || au==UINT32_MAX || !(au&panelBit))
   flags|=1U<<7;
 }
 finish();
}

// Independent internal eDP sink reset. The donor's own hwSetPanelPower entry
// cycles the panel supply before the native internal LightUpEDP, mirroring a
// proven display sleep/wake so the sink link/scrambler state is re-initialized.
// It runs before every internal light-up (cold boot and each wake) and never
// changes the native result.
uint32_t wrapLightUp(void *controller,void *fb,void *path,const void *timing) {
 auto s=state;
 auto ctl=static_cast<uint8_t *>(controller);
 auto pb=path?*reinterpret_cast<uint8_t **>(static_cast<uint8_t *>(path)+0x3648):nullptr;
 auto cfg=pb?*reinterpret_cast<uint32_t **>(pb+0x548):nullptr;
 auto access=ctl?*reinterpret_cast<void **>(ctl+0xC40):nullptr;
 const auto observation=host.observationController ?
  static_cast<uint8_t *>(*host.observationController) : nullptr;
 const auto orgRead=host.orgRegisterRead ? *host.orgRegisterRead : 0;
 // Cycle only the qualified internal panel path.
 const bool qualified=s && s->trainingFixReady && s->panelPowerFunctionReady && s->panelPowerFunction &&
    orgRead && observation && ctl==observation && access && !s->wakeCycleBusy &&
    fb==*reinterpret_cast<void **>(ctl+0xD60) && cfg && cfg[0]==0 && cfg[2]==0 && cfg[3]==0;
 // A cold boot starts from the firmware (GOP) image already on screen. Cycling
 // the sink here blanks the Apple logo and forces a fresh link training that
 // shows up as color blocks before the logo returns. Skip that first cycle by
 // default and cycle only on wake. -wex-edp-full-cycle restores the legacy
 // cold-boot cycle and donor T12 for troubleshooting a black cold boot.
 const bool coldFirst=qualified && !s->coldCycleDone;
 if(qualified)s->coldCycleDone=true;
 auto root=IORegistryEntry::getRegistryRoot();
 if(coldFirst && !s->fullCycle)root->setProperty("TGLPanelColdCycleSkipped",true);
 if(qualified && (s->fullCycle || !coldFirst)) {
  using ReadFn=uint32_t (*)(void *,unsigned long);
  const auto read=reinterpret_cast<ReadFn>(orgRead);
  // {2, seq, statusBefore, controlBefore, surface, mainPower, ioPower,
  //  offResult, t12, onResult, statusAfter, 0}
  uint32_t rec[12] {};
  rec[0]=2;rec[1]=__sync_add_and_fetch(&s->cycleSeq,1);
  rec[2]=read(access,0xC7200);rec[3]=read(access,0xC7204);
  rec[4]=read(access,0x7019C);rec[5]=read(access,0x45404);rec[6]=read(access,0x45454);
  using PanelPowerFn=uint32_t (*)(void *,uint32_t);
  const auto panel=reinterpret_cast<PanelPowerFn>(s->panelPowerFunction);
  rec[7]=panel(ctl,0);
  uint32_t t12=*reinterpret_cast<uint32_t *>(ctl+0x1558);
  if(s->fullCycle) {
   if(!t12 || t12>31)t12=6;
  } else {
   // Keep the smallest donor T12 slice (1 x 100 ms) plus the 100 ms margin;
   // longer values only prolong the black/backlit window on wake.
   if(!t12 || t12>1)t12=1;
  }
  // Donor T12 is expressed in 100 ms units; add 100 ms margin.
  rec[8]=t12;
  IOSleep(t12*100+100);
  rec[9]=panel(ctl,2);
  rec[10]=read(access,0xC7200);
  root->setProperty("TGLPanelCycle",rec,sizeof(rec));
  if(coldFirst)root->setProperty("TGLPanelColdCycle",rec,sizeof(rec));
 }
 // DDI/PG power-domain repair, as late as possible before the native light-up.
 if(s && s->trainingFixReady && s->powerDomainReady) {
  const auto ddi=panelAuxDDI(pb);
  if(ddi<=1)powerDomainRepair(controller,ddi);
 }
 // Always run the native light-up and keep its result unchanged.
 if(!s || !s->orgLightUp)return 0;
 using LightUpFn=uint32_t (*)(void *,void *,void *,const void *);
 return reinterpret_cast<LightUpFn>(s->orgLightUp)(controller,fb,path,timing);
}

// Wake path: the donor's Doze/long-idle resume can reach Phase 2 training while
// the display controller still owns suspended DDI/PG state. Replay a completed
// power cycle (on -> doze -> on) once after a real display-off transition. The
// first cold-boot on is never armed, and only the bound internal framebuffer
// participates.
uint32_t wrapFramebufferPower(void *fb,uint32_t powerState) {
 auto s=state;
 if(!s || !s->orgFramebufferPower)return kIOReturnNotReady;
 using PowerFn=uint32_t (*)(void *,uint32_t);
 const auto call=reinterpret_cast<PowerFn>(s->orgFramebufferPower);
 auto ctl=host.observationController ?
  static_cast<uint8_t *>(*host.observationController) : nullptr;
 const bool panel=s->wakeCycleReady && host.active && *host.active && ctl &&
  fb==*reinterpret_cast<void **>(ctl+0xD60);
 if(!panel)return call(fb,powerState);
 const uint32_t previous=s->wakeCycleLast;
 if(previous==2U && (powerState==0U || powerState==1U))s->wakeCycleArmed=true;
 if(s->wakeCycleArmed && powerState==2U && previous!=2U && !s->wakeCycleBusy) {
  s->wakeCycleBusy=true;
  const uint32_t on1=call(fb,2);
  const uint32_t off=call(fb,1);
  const uint32_t on2=call(fb,2);
  s->wakeCycleBusy=false;
  s->wakeCycleArmed=false;
  s->wakeCycleLast=2;
  ++s->wakeCycleCount;
  uint32_t rec[]={1,previous,powerState,on1,off,on2,s->wakeCycleCount};
  IORegistryEntry::getRegistryRoot()->setProperty("TGLEDPWakeCycle",rec,sizeof(rec));
  return on2;
 }
 const auto result=call(fb,powerState);
 s->wakeCycleLast=powerState;
 return result;
}

} // namespace

bool install(State &inState, KernelPatcher &patcher, size_t index,
 mach_vm_address_t address, size_t size, const Host &inHost) {
 state=&inState;host=inHost;
 const bool trainingFix=checkKernelArgument("-wex-edp-fix-training");
 inState.fullCycle=checkKernelArgument("-wex-edp-full-cycle");
 auto root=IORegistryEntry::getRegistryRoot();
 root->setProperty("TGLEDPTrainingFix",trainingFix);
 root->setProperty("TGLEDPFullCycle",inState.fullCycle);
 if(trainingFix) {
  // Resolve the donor DDI/PG/AUX power-well entries.
  const char *auxOn="__ZN19AppleIntelPowerWell18enablePowerWellAuxEj";
  const char *auxOff="__ZN19AppleIntelPowerWell19disablePowerWellAuxEj";
  const char *ddiOn="__ZN19AppleIntelPowerWell18enablePowerWellDDIEj";
  const char *ddiOff="__ZN19AppleIntelPowerWell19disablePowerWellDDIEj";
  const char *engine="__ZN19AppleIntelPowerWell19enableDisplayEngineEv";
  const auto auxOnFn=patcher.solveSymbol(index,auxOn,address,size);patcher.clearError();
  const auto auxOffFn=patcher.solveSymbol(index,auxOff,address,size);patcher.clearError();
  const auto ddiOnFn=patcher.solveSymbol(index,ddiOn,address,size);patcher.clearError();
  const auto ddiOffFn=patcher.solveSymbol(index,ddiOff,address,size);patcher.clearError();
  const auto engineFn=patcher.solveSymbol(index,engine,address,size);patcher.clearError();
  inState.powerDomainReady=auxOnFn==address+0x5C4BA && auxOffFn==address+0x5AE0A &&
   ddiOnFn==address+0x5BFA8 && ddiOffFn==address+0x5AA86 && engineFn==address+0x5A6A8 &&
   size>0x5CA12;
  if(inState.powerDomainReady){
   inState.powerWellEnableAux=auxOnFn;inState.powerWellDisableAux=auxOffFn;
   inState.powerWellEnableDDI=ddiOnFn;inState.powerWellDisableDDI=ddiOffFn;
   inState.powerWellEnableEngine=engineFn;
  }
  root->setProperty("TGLEDPPowerDomainReady",inState.powerDomainReady);
  const char *edp="__ZN31AppleIntelFramebufferController10LightUpEDPEP21AppleIntelFramebufferP21AppleIntelDisplayPathPK29IODetailedTimingInformationV2";
  const uint8_t lightEntry[]={0x55,0x48,0x89,0xe5,0x41,0x57,0x41,0x56,0x41,0x55,0x41,0x54,0x53,0x50,0x49,0x89,0xcf};
  const auto lightFn=patcher.solveSymbol(index,edp,address,size);patcher.clearError();
  bool ready=size>=0x508c4 && lightFn==address+0x5063e &&
   !memcmp(reinterpret_cast<void *>(lightFn),lightEntry,sizeof(lightEntry));
  // Never collide with another already-installed LightUpEDP route.
  if(ready && !inHost.adlsLightUp && !inState.orgLightUp) {
   KernelPatcher::RouteRequest route(edp,wrapLightUp,inState.orgLightUp);
   ready=patcher.routeMultiple(index,&route,1,address,size);
   patcher.clearError();
  }
  inState.lightUpReady=ready && inState.orgLightUp;
  root->setProperty("TGLPanelLightUpReady",inState.lightUpReady);
  // Retain the donor PPS entry used for the sink reset.
  const char *pps="__ZN31AppleIntelFramebufferController15hwSetPanelPowerEj";
  const uint8_t ppsEntry[]={0x55,0x48,0x89,0xe5,0x41,0x57,0x41,0x56,0x53,0x48,0x83,0xec,0x28,0x89,0xf3,0x49,0x89,0xff};
  const uint8_t ppsConfig[]={0x8b,0xb7,0x48,0x0d,0x00,0x00,0xe8,0x30,0xb1,0xff,0xff,0x83,0xfb,0x02};
  const auto ppsFn=patcher.solveSymbol(index,pps,address,size);patcher.clearError();
  inState.panelPowerFunctionReady=ppsFn==address+0x48652 && size>0x48B88 &&
   !memcmp(reinterpret_cast<void *>(ppsFn),ppsEntry,sizeof(ppsEntry)) &&
   !memcmp(reinterpret_cast<void *>(address+0x4866b),ppsConfig,sizeof(ppsConfig));
  if(inState.panelPowerFunctionReady)inState.panelPowerFunction=ppsFn;
  root->setProperty("TGLPanelPowerFunctionReady",inState.panelPowerFunctionReady);
 }
 // Independent of -wex-edp-fix-training: replay a framebuffer power cycle on
 // display wake for donors whose Doze/long-idle resume fails Phase 2 training.
 const bool wakeCycle=checkKernelArgument("-wex-edp-wake-cycle");
 if(wakeCycle && !inState.orgFramebufferPower) {
  const char *symbol="__ZN21AppleIntelFramebuffer24setFramebufferPowerStateEj";
  const uint8_t entry[]={0x55,0x48,0x89,0xe5,0x41,0x57,0x41,0x56,0x53,0x50,0x41,0x89,0xf6,0x49,0x89,0xff};
  const auto fn=patcher.solveSymbol(index,symbol,address,size);patcher.clearError();
  bool known=fn && !memcmp(reinterpret_cast<void *>(fn),entry,sizeof(entry));
  if(known) {
   KernelPatcher::RouteRequest route(symbol,wrapFramebufferPower,inState.orgFramebufferPower);
   known=patcher.routeMultiple(index,&route,1,address,size);
   patcher.clearError();
  }
  inState.wakeCycleReady=known && inState.orgFramebufferPower;
  inState.wakeCycleArmed=false;inState.wakeCycleBusy=false;inState.wakeCycleLast=UINT32_MAX;
 } else if(wakeCycle) {
  inState.wakeCycleReady=true;
 } else {
  inState.wakeCycleReady=false;
 }
 root->setProperty("TGLEDPWakeCycleReady",inState.wakeCycleReady);
 inState.trainingFixReady=trainingFix && inState.panelPowerFunctionReady && inState.lightUpReady;
 root->setProperty("TGLEDPTrainingFixReady",inState.trainingFixReady);
 return trainingFix;
}

namespace {
constexpr uint32_t OptionalRateLinkRate=0x001;
constexpr uint32_t OptionalRateTable=0x010;
constexpr uint32_t OptionalRateBwSet=0x100;
constexpr uint32_t OptionalRateRateSet=0x115;
bool optReady {},optResolved {};
uint32_t optBusy {},optIndex {},optLanes {};
uint8_t optLegacy {};
bool *optActive {};
void **optObservation {};
const XELP::VBT::Ports *optPorts {};
const XELP::Profile *optProfile {};
mach_vm_address_t *optOrgRead {},*optOrgWrite {};

using AuxReadFn=uint32_t (*)(void *,uint32_t,void *,uint32_t);
using AuxWriteFn=uint32_t (*)(void *,uint32_t,void *,uint32_t);

uint32_t nativeRead(void *port,uint32_t address,void *data,uint32_t length) {
 const auto fn=optOrgRead ? *optOrgRead : 0;
 return fn ? reinterpret_cast<AuxReadFn>(fn)(port,address,data,length) : kIOReturnNotReady;
}
uint32_t nativeWrite(void *port,uint32_t address,void *data,uint32_t length) {
 const auto fn=optOrgWrite ? *optOrgWrite : 0;
 return fn ? reinterpret_cast<AuxWriteFn>(fn)(port,address,data,length) : kIOReturnNotReady;
}
// Apple only understands the legacy RBR/HBR/HBR2 codes; map the matching eDP
// optional-rate entries (200 kHz units) so the sink and source agree.
int legacyFor(uint32_t rate) {
 if(rate==0x1FA4)return 0x06; // 1.62 G
 if(rate==0x34BC)return 0x0A; // 2.70 G
 if(rate==0x6978)return 0x14; // 5.40 G
 return -1;
}
// Same bound-port evidence as the panel adapter, but never touches external
// TC/DP ports: VBT must mark this DDI as an internal DisplayPort.
bool panelPort(void *port) {
 if(!optReady || !optActive || !*optActive || !optProfile || optProfile->overridden())return false;
 if(XELP::displayAdapter(optProfile->family)!=XELP::DisplayAdapter::TGL)return false;
 if(!port || !optObservation || !*optObservation || !optPorts || !optPorts->valid() ||
    !optPorts->panel.valid)return false;
 const auto ddi=optPorts->panel.ddi;
 if(ddi>=2 || !(optPorts->present&(1U<<ddi)) ||
    !optPorts->port[ddi].internal() || !optPorts->port[ddi].dp())return false;
 auto bytes=static_cast<uint8_t *>(port);
 auto cfg=*reinterpret_cast<uint32_t **>(bytes+0x548);
 auto access=*reinterpret_cast<void **>(bytes+0x578);
 return cfg && cfg[0]==ddi && cfg[2]==0 && cfg[3]==0 && !bytes[0x117] && access &&
  access==*reinterpret_cast<void **>(static_cast<uint8_t *>(*optObservation)+0xC40);
}
// Read the sink's optional-rate table once. The highest entry that maps to a
// legacy code Apple accepts is selected; a table without such an entry fails
// closed so the native training path remains untouched.
bool resolve(void *port) {
 if(optResolved)return optLegacy!=0;
 uint32_t idle=0;
 if(!__atomic_compare_exchange_n(&optBusy,&idle,1,false,__ATOMIC_ACQUIRE,__ATOMIC_RELAXED))
  return false;
 uint8_t lanes=0,table[16] {};
 bool ok=false;
 if(!nativeRead(port,0x002,&lanes,1) && (lanes&0x1F)>=1 && (lanes&0x1F)<=4 &&
    !nativeRead(port,OptionalRateTable,table,sizeof(table))) {
  for(int i=7;i>=0;--i) {
   const auto rate=static_cast<uint32_t>(table[2*i]|(table[2*i+1]<<8));
   const auto legacy=legacyFor(rate);
   if(rate && legacy>0) {
    optIndex=static_cast<uint32_t>(i);
    optLegacy=static_cast<uint8_t>(legacy);
    optLanes=lanes&0x1F;
    ok=true;
    break;
   }
  }
 }
 __atomic_store_n(&optBusy,0,__ATOMIC_RELEASE);
 optResolved=true;
 uint32_t record[] {1,ok?1U:0U,optIndex,optLegacy,optLanes,
  static_cast<uint32_t>(table[14]|(table[15]<<8))};
 IORegistryEntry::getRegistryRoot()->setProperty("WEXEDPOptionalRate",record,sizeof(record));
 if(!ok)SYSLOG("igfx","eDP optional-rate table/lane decode failed");
 return ok;
}
}

void configureOptionalRate(bool requested,bool *active,void **observationController,
 const XELP::VBT::Ports *ports,const XELP::Profile *profile,
 mach_vm_address_t *orgReadAUX,mach_vm_address_t *orgWriteAUX) {
 optActive=active;optObservation=observationController;optPorts=ports;optProfile=profile;
 optOrgRead=orgReadAUX;optOrgWrite=orgWriteAUX;
 optReady=requested && active && observationController && ports && profile &&
  orgReadAUX && orgWriteAUX &&
  XELP::displayAdapter(profile->family)==XELP::DisplayAdapter::TGL && !profile->overridden();
 optResolved=false;optIndex=0;optLanes=0;optLegacy=0;optBusy=0;
 IORegistryEntry::getRegistryRoot()->setProperty("WEXEDPOptionalRateReady",optReady);
}

void optionalRateFixRead(void *port,uint32_t address,void *data,uint32_t length) {
 if(!optReady || !data || !panelPort(port))return;
 auto bytes=static_cast<uint8_t *>(data);
 const bool linkRate=address<=OptionalRateLinkRate && length>OptionalRateLinkRate-address;
 const bool bandwidth=address==OptionalRateBwSet && length;
 if((!linkRate && !bandwidth) || !resolve(port))return;
 // MAX_LINK_RATE=0 sinks need a legacy code for the driver, while 0x115 is
 // programmed with the real optional-rate index on the matching write.
 if(bandwidth) {
  if(!bytes[0])bytes[0]=optLegacy;
 } else {
  const auto at=OptionalRateLinkRate-address;
  if(!bytes[at])bytes[at]=optLegacy;
 }
}

uint32_t optionalRateWrite(void *port,uint32_t address,void *data,uint32_t length) {
 auto bytes=static_cast<uint8_t *>(data);
 if(address!=OptionalRateBwSet || !bytes || !length || length>16 || !optReady ||
    !panelPort(port) || !resolve(port) || bytes[0]!=optLegacy)
  return nativeWrite(port,address,data,length);
 // 0x115 must be programmed before LINK_BW_SET; the reordered sequence is what
 // keeps this sink training without a retry/hang.
 uint32_t idle=0;
 if(!__atomic_compare_exchange_n(&optBusy,&idle,1,false,__ATOMIC_ACQUIRE,__ATOMIC_RELAXED))
  return kIOReturnBusy;
 uint32_t error=0;
 uint8_t rate=0;
 if(!(error=nativeRead(port,OptionalRateRateSet,&rate,1))) {
  rate=static_cast<uint8_t>((rate&0xF8U)|(optIndex&7U));
  error=nativeWrite(port,OptionalRateRateSet,&rate,1);
 }
 if(!error) {
  IODelay(100);
  uint8_t translated[16] {};
  memcpy(translated,bytes,length);
  translated[0]=0;
  error=nativeWrite(port,address,translated,length);
 }
 if(!error) {
  uint8_t verify=0;
  error=nativeRead(port,OptionalRateRateSet,&verify,1);
  if(!error && (verify&7U)!=(optIndex&7U))error=kIOReturnIOError;
 }
 __atomic_store_n(&optBusy,0,__ATOMIC_RELEASE);
 if(!error)
  IORegistryEntry::getRegistryRoot()->setProperty("WEXEDPOptionalRateIndex",optIndex,32);
 return error;
}

} // namespace TGLEDPTraining
