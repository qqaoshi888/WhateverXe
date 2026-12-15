// Tiger Lake IntelAccelerator::gatherKeyRingData(IGHwCsType) CCS0 ForceWake
// refcount underflow fix.
//
// In the pinned AppleIntelTGLGraphics donor, gatherKeyRingData (0x2DBAC) sets
// %eax = 0 and %ebx = 4 (FW_DOMAIN_MEDIA_VDBOX0) before dispatching through the
// 6-entry relative jump table at 0x2E448:
//   [0] RCS0  -> 0x2DC09 (SafeForceWake(true, 1)  ... SafeForceWake(false, 1))
//   [1] CCS0  -> 0x2E3D1 (BUG: jumps straight to shared tail without acquiring
//                         SafeForceWake(true, 4) or setting a CSB base in %eax;
//                         reads BAR+0x0..0x2C then calls SafeForceWake(false, 4),
//                         underflowing domain-4 refcount 0 -> -1 and pinning GT
//                         ForceWake ON -> 0% RC6 after any GPU reset!)
//   [2] BCS0  -> 0x2DDF8 (balanced acquire/release)
//   [3] VCS0  -> 0x2DFEA (balanced acquire/release)
//   [4] VCS2  -> 0x2E438 (clean epilogue returning false, zero ForceWake calls)
//   [5] VECS0 -> 0x2E1DC (balanced acquire/release)
//
// Redirect entry [1] (CCS0) from 0x2E3D1 (-0x77) to 0x2E438 (-0x10), matching
// case 4 (VCS2) clean epilogue return.
//
// Pure standalone header (no kernel headers) for host CPU unit tests.
#ifndef kern_tgl_hang_wake_fix_hpp
#define kern_tgl_hang_wake_fix_hpp

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace TGLHangWakeFix {

constexpr uint32_t GatherKeyRingDataOffset = 0x2DBACU;
constexpr uint32_t CCS0BadCaseOffset = 0x2E3D1U;
constexpr uint32_t EpilogueOffset = 0x2E438U;
constexpr uint32_t JumpTableOffset = 0x2E448U;
constexpr size_t JumpTableEntries = 6U;
constexpr size_t JumpTableBytes = JumpTableEntries * 4U;

constexpr uint8_t Prologue[16] {
	0x55, 0x48, 0x89, 0xE5, 0x41, 0x57, 0x41, 0x56,
	0x41, 0x55, 0x41, 0x54, 0x53, 0x50, 0x89, 0xF3
};

constexpr uint8_t Epilogue[16] {
	0x48, 0x83, 0xC4, 0x08, 0x5B, 0x41, 0x5C, 0x41,
	0x5D, 0x41, 0x5E, 0x41, 0x5F, 0x5D, 0xC3, 0x90
};

constexpr uint8_t Find[JumpTableBytes] {
	0xC1, 0xF7, 0xFF, 0xFF, // [0] RCS0  -> 0x2DC09
	0x89, 0xFF, 0xFF, 0xFF, // [1] CCS0  -> 0x2E3D1 (unbalanced SafeForceWake(false, 4))
	0xB0, 0xF9, 0xFF, 0xFF, // [2] BCS0  -> 0x2DDF8
	0xA2, 0xFB, 0xFF, 0xFF, // [3] VCS0  -> 0x2DFEA
	0xF0, 0xFF, 0xFF, 0xFF, // [4] VCS2  -> 0x2E438 (clean epilogue)
	0x94, 0xFD, 0xFF, 0xFF  // [5] VECS0 -> 0x2E1DC
};

constexpr uint8_t Replace[JumpTableBytes] {
	0xC1, 0xF7, 0xFF, 0xFF, // [0] RCS0  -> 0x2DC09
	0xF0, 0xFF, 0xFF, 0xFF, // [1] CCS0  -> 0x2E438 (clean epilogue, no ForceWake underflow)
	0xB0, 0xF9, 0xFF, 0xFF, // [2] BCS0  -> 0x2DDF8
	0xA2, 0xFB, 0xFF, 0xFF, // [3] VCS0  -> 0x2DFEA
	0xF0, 0xFF, 0xFF, 0xFF, // [4] VCS2  -> 0x2E438
	0x94, 0xFD, 0xFF, 0xFF  // [5] VECS0 -> 0x2E1DC
};

inline uint32_t readLE32(const uint8_t *p) {
	return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

inline int32_t readLE32S(const uint8_t *p) {
	return static_cast<int32_t>(readLE32(p));
}

inline bool verifyJumpTableInvariants() {
	for (size_t i = 0; i < JumpTableEntries; ++i) {
		const int32_t oldRel = readLE32S(Find + i * 4U);
		const int32_t newRel = readLE32S(Replace + i * 4U);
		const uint32_t oldTarget = static_cast<uint32_t>(static_cast<int32_t>(JumpTableOffset) + oldRel);
		const uint32_t newTarget = static_cast<uint32_t>(static_cast<int32_t>(JumpTableOffset) + newRel);
		if (i == 1U) {
			if (oldTarget != CCS0BadCaseOffset) return false;
			if (newTarget != EpilogueOffset) return false;
		} else {
			if (oldRel != newRel) return false;
			if (i == 4U && oldTarget != EpilogueOffset) return false;
		}
	}
	return true;
}

inline bool matchesDonorBytes(const uint8_t *image, size_t size) {
	if (!image || size < JumpTableOffset + JumpTableBytes) return false;
	return !memcmp(image + GatherKeyRingDataOffset, Prologue, sizeof(Prologue)) &&
		!memcmp(image + EpilogueOffset, Epilogue, sizeof(Epilogue)) &&
		!memcmp(image + JumpTableOffset, Find, JumpTableBytes);
}

} // namespace TGLHangWakeFix

#endif
