#pragma once

#include "util/types.hpp"

// The flash of the PlayStation 3 (storage device 1, type 0xe). Its region 2 is dev_flash, a FAT16 file system
// (what ps2_emu's FAT reader at 0xfb3e8 parses: the boot sector's 0x55aa signature and BIOS parameter block,
// then its FATs and directories). ps2_emu reads the PS3's system fonts for its menu from it.
//
// What lv1 4.93 does: the flash's regions are not constants of lv1. At boot it reads them from a table on the
// flash itself (0x25b858: magic 0x0face0ff, then 0xdeadface or a variant; per region its start, its size and
// eight access list entries of LAID and rights, the format 0x25aba8 writes back), which the system's installer
// wrote. A read checks the region, its bounds and the request's access bits (see lv1_storage_read in lv1.cpp),
// then queues the sectors for the device; the read path does not transform the data.
//
// PROOF OF CONCEPT: without the console's flash, region 2 is a read-only FAT16 volume made from the emulator's
// /dev_flash (the installed firmware), built in memory when it is first read, its file contents read
// from the host when their sectors are. Its geometry (cluster size, the region's size) is the model's, not the
// console's table's, and its access list is not modelled (ps2_emu's partition reads it). No other region of
// the flash exists in the model, and writes are dropped.

// The sectors of a region of the flash (0: the model has no such region)
u64 lv1_flash_region_sectors(u64 region_id);

// Reads count 512-byte sectors of a region of the flash from sector on
void lv1_flash_read(u64 region_id, u64 sector, u64 count, u8* out);
