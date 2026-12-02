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

	// The logical block address layer 1 begins at on a disc with two layers, 0 on a disc with one
	virtual u64 layer1_start() const { return 0; }

	// Whether the disc is an image (otherwise a folder made into a volume)
	virtual bool image() const { return false; }

	// The volume made from the folder, or null when there is nothing in it to make one from
	static std::shared_ptr<lv1_folder_disc> open(const std::string& path);

	// The disc an image file holds, or null when the folder holds none
	static std::shared_ptr<lv1_folder_disc> open_image(const std::string& path);
};

// A disc image: a file holding the disc's 2048-byte sectors one after the other from logical block address 0, the
// user data of every sector of both layers (an ".iso"), in the folder /dev_ps2disc names. The image is used when
// the folder holds no SYSTEM.CNF and exactly one ".iso" file.
//
// A PlayStation 2 DVD with two layers carries a volume on each (as PCSX2's isoFile reader also finds them): the
// primary volume descriptor of layer 0 at sector 16 gives that volume's size in sectors (ECMA-119 8.4.8, byte 80),
// and layer 1 begins at the sector after it, which holds the second volume's primary volume descriptor. An image
// whose sectors go past the first volume and that has a primary volume descriptor there is a disc with two layers,
// layer 1 beginning there.
