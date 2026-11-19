#pragma once

#include "util/types.hpp"

#include <memory>
#include <string>

// A UFS2 file system that is a host directory: the GameOS file system of the PlayStation 3's disk (region 1,
// /dev_hdd0), as the model's disk holds it. The GameOS formats that region as UFS2 (FreeBSD's layout,
// sys/ufs/ffs/fs.h and sys/ufs/ufs/dinode.h, big-endian), and the PS2 partition reads it with its own UFS2 code:
// ps2_emu's boot parameters (/tmp/game/ps2bootparam.dat, 0x20368) and memory card images (/savedata/vmc,
// 0x43dc8) are files of the GameOS's /dev_hdd0.
//
// The emulator keeps /dev_hdd0 as a host directory, so the volume is made from it: its metadata (superblock,
// cylinder groups, inodes, directories, indirect blocks) is built when the volume is made and kept in memory,
// and a file's data is read from and written to the host file. Where each inode and block lies is the volume's
// own placement, as the placement on a console's disk is the GameOS's: it is not a property of the console.
//
// A write to a file's data goes to the host file. A write that would change anything else (the metadata, a free
// block) is a change of the file system's structure, which is not implemented: the emulation stops.
class lv1_ufs2_volume
{
public:
	lv1_ufs2_volume(const std::string& host_root, u64 free_bytes);
	~lv1_ufs2_volume();

	lv1_ufs2_volume(const lv1_ufs2_volume&) = delete;
	lv1_ufs2_volume& operator=(const lv1_ufs2_volume&) = delete;

	// The volume's size in 512-byte sectors
	u64 sectors() const;

	void read(u64 sector, u64 count, u8* out);
	void write(u64 sector, u64 count, const u8* in);

private:
	struct impl;
	std::unique_ptr<impl> m;
};
