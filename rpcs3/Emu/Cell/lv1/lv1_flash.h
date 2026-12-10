#pragma once

#include <array>

#include "util/types.hpp"
#include "lv1.h"

// The flash of the PlayStation 3 (storage device 1, type 0xe). Its region 2 is dev_flash, a FAT16 file system
// (what ps2_emu's FAT reader at 0xfb3e8 parses: the boot sector's 0x55aa signature and BIOS parameter block,
// then its FATs and directories). ps2_emu reads the PS3's system fonts for its menu from it.
//
// What lv1 4.93 does: the flash device (class vtable 0x35e6e8, made at 0x27a94c) has 512-byte sectors and as many
// as the flash's ID data gives (its words 4 and 6) less 512 (0x27ae6c): the first 0x40000 bytes of the NAND, the
// boot loader's, are not part of the device. Its regions are not constants of lv1. When the device is probed lv1
// makes region 0, the whole device (0x25aed0), and reads the others from a table on the flash (0x25b858: magic
// 0x0face0ff, then 0xdeadface or a variant; per region its start, its size and eight access list entries of LAID
// and rights, the format 0x25aba8 writes back), which the system's installer wrote. If the first read does not
// show the magic, lv1 reads the table again through the console's cipher (state 2, 0x25b920) and marks every
// region it makes from it as enciphered (+81, 0x25bbc4 -> 0x25d5ec). A read checks the region, its bounds and the
// request's access bits (see lv1_storage_read in lv1.cpp), then queues the sectors for the device.
//
// DERIVED WITH PUBLIC FACTS: the CECHA01's NAND flash is 256 MB, and its table is enciphered per console by the
// ENCDEC device, the eFlash header (0x0face0ff, 0xdeadface) at 0xf00000 of the NAND (psdevwiki, Flash). That is
// sector 0x7600 of the device, the gap between regions 1 and 2 of the table below. The table is the one of the
// public repository dump of a 3.41 GameOS (psdevwiki, Repository Node - 3.41 GameOS, bus 4 device 4: a console
// whose flash is a NOR, where the same layout is the one of the vflash lv1 makes on the disk, type 0xe and crypto
// 1 on regions 1 to 6). Region 2 is dev_flash, region 3 dev_flash2 and region 4 dev_flash3 (psdevwiki, Flash).
//
// PROOF OF CONCEPT: without the console's flash, region 2 is a read-only FAT16 volume made from the emulator's
// /dev_flash (the installed firmware), as large as the region, built in memory when it is first read, its file
// contents read from the host when their sectors are. Its cluster size is the model's, not the console's, and its
// access list is not modelled (ps2_emu's partition reads it). The other regions have no contents in the model,
// and writes are dropped.

// The sectors of the flash device: the 256 MB NAND's, less the boot loader's 0x40000 bytes
constexpr u64 lv1_flash_sectors = 0x10000000 / 512 - 0x200;

// The flash's regions as lv1 makes them: region 0, the whole device, then the table's
constexpr std::array<lv1_storage_region, 7> lv1_flash_regions
{{
	{0, lv1_flash_sectors, false},
	{0x8, 0x75f8, true},
	{0x7800, 0x63e00, true}, // dev_flash
	{0x6b600, 0x8000, true}, // dev_flash2
	{0x73600, 0x400, true}, // dev_flash3
	{0x73a00, 0x2000, true},
	{0x77c00, 0x200, true},
}};

// The sectors of a region of the flash whose contents the model has (0: none)
u64 lv1_flash_region_sectors(u64 region_id);

// Reads count 512-byte sectors of a region of the flash from sector on
void lv1_flash_read(u64 region_id, u64 sector, u64 count, u8* out);
