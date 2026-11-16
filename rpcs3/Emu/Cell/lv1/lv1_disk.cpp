#include "stdafx.h"
#include "lv1_disk.h"

#include "Emu/IdManager.h"
#include "Emu/system_config.h"
#include "Utilities/File.h"

#include <array>
#include <mutex>
#include <vector>

LOG_CHANNEL(lv1_disk);

namespace
{
	constexpr u64 sector_size = 512;

	// The LAID lv1 gives region 0 to (0x25af9c), and the one of the PS2 partition, which 0x25b77c names
	constexpr u64 laid_region0 = 0x1070000001000001;
	constexpr u64 laid_ps2 = 0x1020000003000001;

	// What the ATA disk's class answers (vtable 0x35e1c8): its type (+296, 0x26d9d0) and its place on the ATA
	// controller (+312, 0x26dbb4: port * 2 + drive). The disk is the master of port 1 (see the repository's
	// storage devices in lv1.cpp).
	constexpr u64 disk_type = 0;
	constexpr u64 disk_place = 2;

	struct access_entry
	{
		u64 laid;
		u64 rights;
	};

	struct region
	{
		u64 start;
		u64 size;
		std::array<access_entry, 8> access;

		// 0x25b14c
		bool visible() const
		{
			return access[0].rights == umax || !(access[0].rights & 8);
		}
	};

	struct disk_state
	{
		std::mutex mutex;
		fs::file image;
		u64 sectors = 0;
		u64 table_word = 0;
		std::vector<region> regions;
		bool probed = false;

		// What lv1 does when it probes the disk: region 0, then the table (0x25aed0, 0x25b858)
		void probe()
		{
			if (std::exchange(probed, true))
			{
				return;
			}

			const std::string path = g_cfg.ps2_emu.disk_image.to_string();

			if (path.empty())
			{
				lv1_disk.notice("No disk image is set: the disk has no region table");
				return;
			}

			if (!image.open(path, fs::read + fs::write))
			{
				fmt::throw_exception("lv1: the disk image '%s' could not be opened for reading and writing (%s)", path, fs::g_tls_error);
			}

			if (image.size() % sector_size || image.size() < 0x1000)
			{
				fmt::throw_exception("lv1: the disk image '%s' (0x%x bytes) is not a whole number of 512-byte sectors that holds a region table", path, image.size());
			}

			sectors = image.size() / sector_size;
			regions.push_back({0, sectors, {{{laid_region0, 3}}}});

			std::array<u8, 0x1000> table{};
			image.seek(0);

			if (image.read(table.data(), table.size()) != table.size())
			{
				fmt::throw_exception("lv1: the disk image '%s' could not be read", path);
			}

			const auto word = [&](u32 offset) -> u64
			{
				return read_from_ptr_unsafe<be_t<u64>>(table.data(), offset);
			};

			// With another magic lv1 reads again before it settles on a disk with no table (state 2), with
			// 0xdeadbeef or 0xc01dbeef the table is of another kind, and up to version 2 it is one of a chain of
			// tables: none of the three has been followed
			if (word(0x10) != 0x0face0ff || word(0x18) != 0xdeadface || word(0x20) <= 2)
			{
				fmt::throw_exception("lv1: the disk image '%s' has no region table of the kind followed at sector 0 (0x%x, 0x%x, version %u)", path, word(0x10), word(0x18), word(0x20));
			}

			table_word = word(0x28);

			// 0x25bdac: the word has to be 1 or 2, else no entry is taken
			if (table_word - 1 <= 1)
			{
				for (u32 entry = 0x30; entry < 0x30 + 8 * 0x90; entry += 0x90)
				{
					region r{word(entry), word(entry + 8), {}};

					if (!r.size)
					{
						continue;
					}

					for (u32 i = 0; i < 8; i++)
					{
						r.access[i] = {word(entry + 0x10 + i * 0x10), word(entry + 0x18 + i * 0x10)};
					}

					regions.push_back(r);
				}
			}

			lv1_disk.success("Disk image '%s': 0x%x sectors, %u regions", path, sectors, regions.size());

			for (const region& r : regions)
			{
				lv1_disk.notice("Region: start 0x%x, 0x%x sectors, first access entry 0x%x rights 0x%x%s", r.start, r.size, r.access[0].laid, r.access[0].rights, r.visible() ? "" : " (not visible)");
			}
		}

		// A region by its position among the visible ones, or among all of them
		const region* find(u64 region_id, bool among_all) const
		{
			u64 position = 0;

			for (const region& r : regions)
			{
				if (!among_all && !r.visible())
				{
					continue;
				}

				if (position++ == region_id)
				{
					return &r;
				}
			}

			return nullptr;
		}

		// The access check of a partition other than lv1's own (0x25b5ac), past what would let any request
		// through: the access check switched off (sys.ac.misc) and the capability ios.ata.region0.access
		lv1_result access(u64 laid, u64 region_id, u64 flags, u64 wanted) const
		{
			const bool restricted = laid & 0xff || laid >> 63;

			if (restricted && flags & 2)
			{
				return LV1_ILLEGAL_PARAMETER_VALUE;
			}

			if (!table_word)
			{
				return LV1_DENIED_BY_POLICY;
			}

			const region* r = find(region_id, false);

			if (!r)
			{
				return LV1_NO_ENTRY;
			}

			// 0x25d59c
			const auto entry = std::find_if(r->access.begin(), r->access.end(), [&](const access_entry& e) { return e.laid == laid; });

			if (entry == r->access.end())
			{
				// Region 1 of the disk at this place is the PS2 partition's without an entry (0x25b6f8..0x25b794)
				return disk_type == 0 && disk_place == 2 && region_id == 1 && laid == laid_ps2 ? LV1_SUCCESS : LV1_DENIED_BY_POLICY;
			}

			if (!(entry->rights & wanted))
			{
				return LV1_DENIED_BY_POLICY;
			}

			if (restricted && wanted & 4)
			{
				return LV1_ILLEGAL_PARAMETER_VALUE;
			}

			return LV1_SUCCESS;
		}
	};
}

lv1_result lv1_disk_request(u64 laid, u64 region_id, u64 start_sector, u64 sector_count, u64 flags, bool write, u64& device_sector)
{
	auto& disk = g_fxo->get<disk_state>();
	std::lock_guard lock(disk.mutex);
	disk.probe();

	// Requests with neither bit 0 nor bit 1 go through the access check when the device has it on (its method
	// +336, the byte at +7904 the disk is made with, 0x287f90, which has not been followed), and inside it
	// sys.ac.misc and a capability let any request through. Every one of those ways agrees when the check
	// finds nothing against the request; when it does, what lv1 answers is not determined.
	if (!(flags & 3))
	{
		if (const lv1_result status = disk.access(laid, region_id, flags, flags | (write ? 2 : 1)))
		{
			fmt::throw_exception("lv1_storage_%s(): region %u of the disk for LAID 0x%x with flags 0x%x is refused by the region's access list (%d); whether the disk's access check is on has not been determined", write ? "write" : "read", region_id, laid, flags, +status);
		}
	}

	// A write checks its flags before it looks for the region (0x254d60), a read after the bounds (0x2551c8)
	if (write && flags & 0xfffffff800ffffc1ull)
	{
		return LV1_ILLEGAL_PARAMETER_VALUE;
	}

	// Bit 0, and bit 1 of a write, name the region among all of them instead of the visible ones. From region 1
	// on a disk without a table has none (0x255114, 0x254d98).
	const bool among_all = flags & 1 || (write && flags & 2);

	if (region_id && !disk.table_word)
	{
		return LV1_NO_ENTRY;
	}

	const region* r = disk.find(region_id, among_all);

	if (!r)
	{
		return LV1_NO_ENTRY;
	}

	if (start_sector > r->size || sector_count > r->size - start_sector)
	{
		return LV1_ILLEGAL_PARAMETER_VALUE;
	}

	if (!write && flags & 0xfffffffe00ffffd9ull)
	{
		return LV1_ILLEGAL_PARAMETER_VALUE;
	}

	device_sector = r->start + start_sector;
	lv1_disk.trace("%s: region %u, sector 0x%x (0x%x of the device), 0x%x sectors", write ? "write" : "read", region_id, start_sector, device_sector, sector_count);

	if (device_sector > disk.sectors || sector_count > disk.sectors - device_sector)
	{
		fmt::throw_exception("lv1_storage_%s(): sectors 0x%x..0x%x of region %u are past the end of the disk (0x%x sectors); what the device answers has not been followed", write ? "write" : "read", device_sector, device_sector + sector_count, region_id, disk.sectors);
	}

	return LV1_SUCCESS;
}

u64 lv1_disk_table_word()
{
	auto& disk = g_fxo->get<disk_state>();
	std::lock_guard lock(disk.mutex);
	disk.probe();
	return disk.table_word;
}

void lv1_disk_read(u64 device_sector, u64 count, u8* out)
{
	auto& disk = g_fxo->get<disk_state>();
	std::lock_guard lock(disk.mutex);

	disk.image.seek(device_sector * sector_size);

	if (disk.image.read(out, count * sector_size) != count * sector_size)
	{
		fmt::throw_exception("lv1: reading 0x%x sectors at 0x%x of the disk image failed (%s)", count, device_sector, fs::g_tls_error);
	}
}

void lv1_disk_write(u64 device_sector, u64 count, const u8* in)
{
	auto& disk = g_fxo->get<disk_state>();
	std::lock_guard lock(disk.mutex);

	disk.image.seek(device_sector * sector_size);

	if (disk.image.write(in, count * sector_size) != count * sector_size)
	{
		fmt::throw_exception("lv1: writing 0x%x sectors at 0x%x of the disk image failed (%s)", count, device_sector, fs::g_tls_error);
	}
}
