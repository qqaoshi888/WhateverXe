// AI 修改: opt-in internal eDP training fix (-wex-edp-fix-training).
// Extracted from kern_xe.cpp so upstream updates merge with a minimal diff.
// The fix installs a TGL LightUpEDP hook that runs the donor PPS off/T12/on
// sink reset and the DDI/PG power-domain repair before the native internal
// light-up. It is the 0.8.2 implementation, moved without logic changes.
//
// Upstream contract: all XE state is reached through Host pointers filled at
// the single call site in XE::processNativePanel. If upstream renames or
// relocates those members, only that small call site fails to compile.
#ifndef KERN_TGL_EDP_TRAINING_HPP
#define KERN_TGL_EDP_TRAINING_HPP
#include <stdint.h>
#include <stddef.h>
#include <mach/mach_types.h>

class KernelPatcher;
namespace XELP { struct Profile; namespace VBT { struct Ports; } }

namespace TGLEDPTraining {
struct State {
 bool lightUpReady {};
 mach_vm_address_t orgLightUp {};
 mach_vm_address_t panelPowerFunction {};
 bool panelPowerFunctionReady {},coldCycleDone {};
 bool fullCycle {}; // -wex-edp-full-cycle: legacy cold sink reset + donor T12
 bool trainingFixReady {};
 bool powerDomainReady {};
 uint32_t repairBusy {};
 uint32_t cycleSeq {};
 mach_vm_address_t powerWellEnableAux {},powerWellDisableAux {};
 mach_vm_address_t powerWellEnableDDI {},powerWellDisableDDI {};
 mach_vm_address_t powerWellEnableEngine {};
 // Independent opt-in: replay a framebuffer power cycle on display wake.
 mach_vm_address_t orgFramebufferPower {};
 bool wakeCycleReady {},wakeCycleArmed {},wakeCycleBusy {};
 uint32_t wakeCycleLast {UINT32_MAX};
 uint32_t wakeCycleCount {};
};
// Live upstream state needed while the hooks run. Member addresses stay valid
// for the XE singleton lifetime; adlsLightUp is a snapshot taken after the
// ADLS panel block inside processNativePanel.
struct Host {
 bool *active {};
 void **observationController {};
 mach_vm_address_t *orgRegisterRead {};
 const XELP::VBT::Ports *ports {};
 mach_vm_address_t adlsLightUp {};
};
bool install(State &state, KernelPatcher &patcher, size_t index,
 mach_vm_address_t address, size_t size, const Host &host);

// Independent opt-in adapter for receivers that report MAX_LINK_RATE=0 by
// advertising optional link rates instead (WhateverXe #154). It rides on the
// AUX wrappers owned by kern_xe.cpp and is independent of -wex-edp-fix-training.
void configureOptionalRate(bool requested, bool *active, void **observationController,
 const XELP::VBT::Ports *ports, const XELP::Profile *profile,
 mach_vm_address_t *orgReadAUX, mach_vm_address_t *orgWriteAUX);
void optionalRateFixRead(void *port, uint32_t address, void *data, uint32_t length);
uint32_t optionalRateWrite(void *port, uint32_t address, void *data, uint32_t length);
}
#endif
