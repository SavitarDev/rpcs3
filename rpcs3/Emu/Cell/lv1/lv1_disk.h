#pragma once

#include <vector>

#include "util/types.hpp"
#include "lv1.h"

// The hard disk of the PlayStation 3 (storage device 3, type 0), as lv1 4.93 hands it to a partition.
//
// The disk's regions are not constants of lv1. When the disk is probed lv1 makes region 0, the whole device,
// for the LAID 0x1070000001000001 (0x25aed0), and reads the others from a table in the first 4096 bytes of the
// disk (0x25b858): at +0x10 the magic 0x0face0ff, at +0x18 0xdeadface, at +0x20 a version, at +0x28 a word that
// has to be 1 or 2, and from +0x30 eight entries of 0x90 bytes, each a start sector, a size in sectors (0: no
// region) and eight access list entries of LAID and rights. The layout is the one of the disk label of the
// Linux PS3 patches (struct disklabel, d_magic1 and d_magic2, d_partitions[8] with p_acl[8]).
//
// A request names a region by its position among the regions a partition may see, in the table's order after
// region 0: the ones whose first access list entry has rights -1 or bit 3 clear (0x25b14c). lv1_storage_read
// and lv1_storage_write check the request (0x254fb8, 0x254cb4) and the partition's access (0x25b5ac), add the
// region's start and queue the sectors for the device.
//
// The model's disk holds what a console's holds where ps2_emu looks: a region table, and in region 1 the GameOS's
// file system, which is the emulator's /dev_hdd0 (lv1_ufs2.h). On the console the sectors are enciphered on the
// medium with keys of the console and lv1 deciphers them on the way; the model's are plain, as lv1 hands them to
// a partition, and the cipher is not part of the model. ps2_emu reads region 1 with its own UFS2 code: its boot
// parameters and the memory card images of /savedata/vmc are files of /dev_hdd0 (0x20368, 0x43dc8).

// The request of lv1_storage_read (write = false) or lv1_storage_write on the disk for a partition with that
// LAID: lv1's status, and with LV1_SUCCESS the first sector of the device the request names
lv1_result lv1_disk_request(u64 laid, u64 region_id, u64 start_sector, u64 sector_count, u64 flags, bool write, u64& device_sector);

// The disk as lv1 registers it on bus 4 of the repository: its sectors, and the regions a partition may see in
// the order the region probe gives them ids (0x25b16c). The model's table is read in the clear, so none is
// enciphered.
u64 lv1_disk_sectors();
std::vector<lv1_storage_region> lv1_disk_visible_regions();

// The word at +0x28 of the region table lv1 keeps with the device ([[dev + 0x90] + 0x930]): 0 without a table
u64 lv1_disk_table_word();

// Sectors of the device, 512 bytes each
void lv1_disk_read(u64 device_sector, u64 count, u8* out);
void lv1_disk_write(u64 device_sector, u64 count, const u8* in);
