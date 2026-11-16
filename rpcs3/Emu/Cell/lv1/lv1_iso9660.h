#pragma once

#include "util/types.hpp"

#include <memory>
#include <string>

// A disc made from a folder: the files of a PlayStation 2 disc copied out of it (SYSTEM.CNF, the executable,
// the data folders) put back together as an ISO 9660 volume (ECMA-119), the file system of the PlayStation 2's
// discs, which ps2_emu reads sector by sector through the BD drive (its descriptor at sector 16, then the path
// table, the directories and the files where those point).
//
// PROOF OF CONCEPT: the files' places on the volume are the model's (in directory order after the directories),
// not those of the pressed disc. A game that finds its data by sector numbers it keeps itself, rather than through
// the file system, reads the wrong sectors; such a game needs an image of the disc.
struct lv1_folder_disc
{
	virtual ~lv1_folder_disc() = default;

	// The volume's size in 2048-byte sectors
	virtual u64 sectors() const = 0;

	// Reads count sectors from lba on (past the end they read as zeroes)
	virtual void read(u64 lba, u32 count, u8* out) = 0;

	// The volume made from the folder, or null when there is nothing in it to make one from
	static std::shared_ptr<lv1_folder_disc> open(const std::string& path);
};
