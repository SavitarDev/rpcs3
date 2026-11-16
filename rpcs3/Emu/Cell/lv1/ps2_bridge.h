#pragma once

#include "util/types.hpp"

// The PS2 bridge of the CECHA01 (CXD9208GP on the COK-001 board): the PCI device 104d:820e behind the south
// bridge, between the Cell and the EE+GS chip (CXD2953AGB) with its RDRAM. ps2_emu.self does not emulate the
// Emotion Engine or the Graphics Synthesizer; it emulates the I/O processor in software and the bridge gives
// the EE what the IOP side of a PlayStation 2 gave it:
//
// - the memory the EE reaches through its bus to the IOP (the IOP's RAM and the boot ROM), which the bridge
//   masters in partition memory through two DMA windows ps2_emu programs (+0x10/+0x14 and +0x20/+0x24);
// - the IOP's DMA controllers, the SIF registers and ICFG, at +0x200 (0x1f801080), +0x280 (0x1f801500),
//   +0x300 (0x1d000000) and +0x3c0 (0x1f801450), little-endian as the IOP has them;
// - the interrupt sources the IOP gets from the EE side (DMA, SBUS, vertical blank start and end), each
//   delivered by storing a word at a bus address ps2_emu programs (+0x80..+0xbc), which it points at the
//   signal notification register of the SPE that runs its "sif" program.
//
// Nothing about the device is public: every register here is read out of ps2_emu.elf 4.93 (its "sif" SPU
// program at 0x4ae9a8 is the driver; the PPE reaches the registers through that program's mailboxes) and out
// of the accesses it makes while a PlayStation 2 boots. PS2_CORE_INTEGRATION.md has the whole map and says
// what of it is established and what is inferred.

// An access to BAR0, the bytes in bus order
void ps2_bridge_access(u32 offset, u8* data, u32 size, bool store);
