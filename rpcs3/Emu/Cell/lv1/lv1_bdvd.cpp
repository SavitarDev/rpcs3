#include "stdafx.h"
#include "lv1_bdvd.h"
#include "lv1_iso9660.h"

#include "Emu/system_utils.hpp"
#include "Emu/vfs_config.h"
#include "Utilities/File.h"
#include "Utilities/StrUtil.h"
#include "Utilities/mutex.h"
#include "util/asm.hpp"

#include <cstring>
#include <functional>
#include <optional>

#ifdef _WIN32
#include <Windows.h>
#include <ntddscsi.h>
#endif

LOG_CHANNEL(bdvd_log, "lv1_bdvd");

// A host optical drive packets are put to (SavitarDev/rpcs3 disc-stuff cea1ccb14, sys_storage's optical_drive):
// the volume /dev_ps2disc names, reached past its file system as "\\.\D:" through SCSI pass through
struct lv1_host_drive
{
#ifdef _WIN32
	// The sense buffer has to live in the same allocation as the request: the driver is told at which offset of
	// the block the sense data begins
	struct pass_through
	{
		SCSI_PASS_THROUGH_DIRECT request;
		u8 sense[32];
	};

	HANDLE handle = INVALID_HANDLE_VALUE;
	u8* bounce = nullptr;
	u32 bounce_size = 0;
#endif

	std::string name;
	shared_mutex mutex;

	lv1_host_drive() = default;
	lv1_host_drive(const lv1_host_drive&) = delete;
	lv1_host_drive& operator=(const lv1_host_drive&) = delete;

	~lv1_host_drive()
	{
#ifdef _WIN32
		if (handle != INVALID_HANDLE_VALUE)
		{
			CloseHandle(handle);
		}

		_aligned_free(bounce);
#endif
	}

	// The drive the path is on, if it is an optical one
	static std::shared_ptr<lv1_host_drive> open(const std::string& path)
	{
#ifdef _WIN32
		// Only an optical drive: a folder standing in for a disc has no ATAPI bus to ask, and one on a fixed disk
		// would otherwise aim these packets at a hard drive
		if (path.size() < 2 || path[1] != ':')
		{
			return nullptr;
		}

		const std::string root = path.substr(0, 2) + "\\";

		if (GetDriveTypeA(root.c_str()) != DRIVE_CDROM)
		{
			bdvd_log.notice("'%s' is not an optical drive: no host drive holds the disc", root);
			return nullptr;
		}

		auto drive = std::make_shared<lv1_host_drive>();
		drive->name = "\\\\.\\" + path.substr(0, 2);

		// Read and write rights are what the pass through interface asks for even to read
		drive->handle = CreateFileA(drive->name.c_str(), GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_EXISTING, 0, nullptr);

		if (drive->handle == INVALID_HANDLE_VALUE)
		{
			bdvd_log.error("Cannot open '%s' (error 0x%x): the tray is empty", drive->name, +GetLastError());
			return nullptr;
		}

		bdvd_log.success("Packets go to the host drive '%s'", drive->name);
		return drive;
#else
		static_cast<void>(path);
		return nullptr;
#endif
	}

	// Put a packet to the drive. Returns false when it never reached the drive; otherwise status is lv1's
	// (0 or CHECK CONDITION with the drive's sense) and transferred what the drive moved.
	bool send(std::span<const u8> packet, u8* data, u32 size, bool to_host, u64& status, u32& transferred)
	{
		status = 0;
		transferred = 0;

#ifdef _WIN32
		std::lock_guard lock(mutex);

		// The guest's buffer is copied through one aligned for the adapter
		if (size > bounce_size)
		{
			_aligned_free(bounce);
			bounce_size = utils::align<u32>(size, 0x10000);
			bounce = static_cast<u8*>(_aligned_malloc(bounce_size, 0x1000));
		}

		if (size && !to_host)
		{
			std::memcpy(bounce, data, size);
		}

		pass_through request{};
		request.request.Length = sizeof(SCSI_PASS_THROUGH_DIRECT);
		request.request.CdbLength = static_cast<u8>(std::min<usz>(packet.size(), sizeof(request.request.Cdb)));
		request.request.SenseInfoLength = sizeof(request.sense);
		request.request.SenseInfoOffset = offsetof(pass_through, sense);
		request.request.DataIn = !size ? SCSI_IOCTL_DATA_UNSPECIFIED : to_host ? SCSI_IOCTL_DATA_IN : SCSI_IOCTL_DATA_OUT;
		request.request.DataTransferLength = size;
		request.request.DataBuffer = size ? bounce : nullptr;

		// Seconds: a bound so that a drive that stops answering does not hold the guest forever
		request.request.TimeOutValue = 10;
		std::memcpy(request.request.Cdb, packet.data(), request.request.CdbLength);

		DWORD returned = 0;

		if (!DeviceIoControl(handle, IOCTL_SCSI_PASS_THROUGH_DIRECT, &request, sizeof(request), &request, sizeof(request), &returned, nullptr))
		{
			bdvd_log.error("Opcode 0x%02x could not be put to '%s' (error 0x%x)", packet[0], name, +GetLastError());
			return false;
		}

		transferred = std::min<u32>(request.request.DataTransferLength, size);

		if (size && to_host)
		{
			std::memcpy(data, bounce, transferred);
		}

		if (request.request.ScsiStatus)
		{
			status = u64{request.request.ScsiStatus} << 24 | u64{request.sense[2] & 0xfu} << 16 | u64{request.sense[12]} << 8 | request.sense[13];
		}

		return true;
#else
		static_cast<void>(packet), static_cast<void>(data), static_cast<void>(size), static_cast<void>(to_host);
		return false;
#endif
	}
};

namespace
{
	std::string describe(std::span<const u8> packet)
	{
		std::string text;

		for (u8 byte : packet)
		{
			fmt::append(text, "%02x", byte);
		}

		return text;
	}

	// MODE SENSE(10) and MODE SELECT(10) (MMC-5 7.3.2 and 7.4.2 via SPC-3): an 8-byte header without block
	// descriptors (MMC devices have none) followed by the pages
	u64 mode_sense_10(lv1_bdvd& drive, std::span<const u8> packet, u8* data, u32 size)
	{
		const u8 page_control = packet[2] >> 6;
		const u8 page_code = packet[2] & 0x3f;
		const u32 allocation = packet[7] << 8 | packet[8];

		if (page_code != 0x1a || page_control != 0)
		{
			fmt::throw_exception("BD drive: MODE SENSE(10) of page 0x%x (page control %u) is not implemented", page_code, page_control);
		}

		// Power Condition (MMC-5 7.8.8): page code, page length 10, then the saved Idle/Standby bits and timers.
		// APPROXIMATION (lv1.md, "Approximations"): the values the drive starts with are its firmware's and have
		// not been determined; the model starts with no timer (all 0). ps2_emu reads the two timers, keeps
		// them (0x22688..0x226e8) and then selects the page with both timers off (0x22700..0x22780).
		std::array<u8, 20> reply{};
		reply[1] = 18; // mode data length, the bytes after this field
		reply[8] = 0x1a;
		reply[9] = 10;
		std::memcpy(reply.data() + 10, drive.power_condition.data(), drive.power_condition.size());

		std::memcpy(data, reply.data(), std::min<u32>({size, allocation, static_cast<u32>(reply.size())}));
		return 0;
	}

	u64 mode_select_10(lv1_bdvd& drive, std::span<const u8> packet, const u8* data, u32 size)
	{
		const u32 length = packet[7] << 8 | packet[8];

		// PF set (pages as the standard lays them out), one page after the header
		if (!(packet[1] & 0x10) || length < 20 || size < 20 || data[6] || data[7] || (data[8] & 0x3f) != 0x1a || data[9] != 10)
		{
			fmt::throw_exception("BD drive: MODE SELECT(10) %s is not implemented", describe(packet));
		}

		std::memcpy(drive.power_condition.data(), data + 10, drive.power_condition.size());
		return 0;
	}

	// The host path of /dev_ps2disc (vfs.yml): the medium in the tray, a host optical drive's root or a folder
	// holding a disc's files
	std::string ps2disc_path()
	{
		return g_cfg_vfs.get(g_cfg_vfs.dev_ps2disc, rpcs3::utils::get_emu_dir());
	}

	// The key of a SYSTEM.CNF that names the disc's executable: "BOOT2" for a PlayStation 2 disc, "BOOT" for a
	// PlayStation one, empty when it names neither. The file is read one line at a time and the whole key
	// compared, so that a "BOOT2" in a value or on a stray line does not count; BOOT2 wins when both are there (a
	// PlayStation 2 disc may carry a PlayStation loader entry).
	std::string system_cnf_boot_key(std::string_view text)
	{
		std::string key;

		for (const std::string& line : fmt::split(text, {"\n"}))
		{
			const usz separator = line.find('=');

			if (separator == umax)
			{
				continue;
			}

			const std::string_view name = fmt::trim_sv(std::string_view(line).substr(0, separator));

			if (name == "BOOT2")
			{
				key = "BOOT2";
			}
			else if (name == "BOOT" && key.empty())
			{
				key = "BOOT";
			}
		}

		return key;
	}

	// The same for the SYSTEM.CNF at the root of a host folder or mounted volume, empty when there is none
	std::string folder_boot_key(const std::string& path)
	{
		if (path.empty())
		{
			return {};
		}

		const bool ends_with_separator = path.back() == '/' || path.back() == '\\';
		const fs::file cnf(path + (ends_with_separator ? "" : "/") + "SYSTEM.CNF");

		return cnf ? system_cnf_boot_key(cnf.to_string()) : std::string{};
	}

	// The key of the SYSTEM.CNF in the root directory of a disc whose sectors read reads, through the disc's ISO 9660
	// file system (ECMA-119 8.4 and 9.1): the primary volume descriptor in sector 16, its root directory record at
	// byte 156 (the extent at +2 and the data length at +10, both-endian fields read from their little-endian
	// half), then the directory's records, each with its length in byte 0 and its file identifier at +33.
	std::string disc_boot_key(const std::function<bool(u32, u32, u8*)>& read)
	{
		const auto le32 = [](const u8* p) { return u32{p[0]} | u32{p[1]} << 8 | u32{p[2]} << 16 | u32{p[3]} << 24; };

		std::vector<u8> pvd(2048);

		if (!read(16, 1, pvd.data()) || pvd[0] != 1 || std::memcmp(pvd.data() + 1, "CD001", 5) != 0)
		{
			return {};
		}

		const u32 root = le32(pvd.data() + 156 + 2);
		const u32 root_size = le32(pvd.data() + 156 + 10);

		if (!root_size || root_size > 0x40000)
		{
			return {};
		}

		std::vector<u8> dir(utils::align<u32>(root_size, 2048));

		if (!read(root, static_cast<u32>(dir.size() / 2048), dir.data()))
		{
			return {};
		}

		for (u32 pos = 0; pos + 34 <= root_size;)
		{
			const u8 length = dir[pos];

			// A record does not cross a sector: the rest of one is padded with zeros
			if (!length)
			{
				pos = utils::align<u32>(pos + 1, 2048);
				continue;
			}

			if (length < 34 || pos + length > dir.size())
			{
				break;
			}

			const std::string_view name(reinterpret_cast<const char*>(dir.data() + pos + 33), std::min<u32>(dir[pos + 32], length - 33));

			if (name == "SYSTEM.CNF;1" || name == "SYSTEM.CNF")
			{
				const u32 extent = le32(dir.data() + pos + 2);
				const u32 size = le32(dir.data() + pos + 10);

				if (!size || size > 0x10000)
				{
					return {};
				}

				std::vector<u8> cnf(utils::align<u32>(size, 2048));

				if (!read(extent, static_cast<u32>(cnf.size() / 2048), cnf.data()))
				{
					return {};
				}

				return system_cnf_boot_key(std::string_view(reinterpret_cast<const char*>(cnf.data()), size));
			}

			pos += length;
		}

		return {};
	}

	// The same for the medium in a host drive, its sectors read with READ(10)
	std::string host_disc_boot_key(lv1_host_drive& host)
	{
		return disc_boot_key([&](u32 lba, u32 count, u8* out)
		{
			u8 read10[12]{0x28};
			write_to_ptr<be_t<u32>>(read10, 2, lba);
			write_to_ptr<be_t<u16>>(read10, 7, static_cast<u16>(count));

			u64 status = 0;
			u32 transferred = 0;
			return host.send(read10, out, count * 2048, true, status, transferred) && !status && transferred == count * 2048;
		});
	}

	// The same for a disc the model holds (a folder made into a volume, or an image)
	std::string model_disc_boot_key(lv1_folder_disc& disc)
	{
		return disc_boot_key([&](u32 lba, u32 count, u8* out)
		{
			if (u64{lba} + count > disc.sectors())
			{
				return false;
			}

			disc.read(lba, count, out);
			return true;
		});
	}

	constexpr u64 illegal_lba = lv1_atapi_check_condition(0x05, 0x21, 0x00); // LOGICAL BLOCK ADDRESS OUT OF RANGE
	constexpr u64 illegal_opcode = lv1_atapi_check_condition(0x05, 0x20, 0x00); // INVALID COMMAND OPERATION CODE

	// A drive holding the disc made from a folder: the commands ps2_emu sends to a PlayStation 2 DVD (as the
	// host drive's log shows them), answered from the volume as MMC-5 lays the answers out. Returns nothing for a
	// command not answered here.
	std::optional<u64> folder_packet(lv1_bdvd& drive, std::span<const u8> packet, u8* data, u32 size, bool to_host)
	{
		lv1_folder_disc& disc = *drive.folder;
		const u64 sectors = disc.sectors();

		if (to_host && data)
		{
			std::memset(data, 0, size);
		}

		switch (packet[0])
		{
		case 0x00: // TEST UNIT READY
		case 0x1b: // START STOP UNIT
		case 0x1e: // PREVENT ALLOW MEDIUM REMOVAL
		case 0xbb: // SET CD SPEED
		{
			return 0;
		}
		case 0x03: // REQUEST SENSE: no sense
		{
			if (to_host && size >= 14)
			{
				data[0] = 0x70;
				data[7] = 10;
			}

			return 0;
		}
		case 0x25: // READ CAPACITY: the last logical block address and the block length (MMC-5 6.23)
		{
			if (to_host && size >= 8)
			{
				write_to_ptr_unsafe<be_t<u32>>(data, 0, static_cast<u32>(sectors - 1));
				write_to_ptr_unsafe<be_t<u32>>(data, 4, 2048);
			}

			return 0;
		}
		case 0x28: // READ(10)
		case 0xa8: // READ(12)
		{
			const u32 lba = read_from_ptr_unsafe<be_t<u32>>(packet.data(), 2);
			const u32 count = packet[0] == 0x28 ? u32{read_from_ptr_unsafe<be_t<u16>>(packet.data(), 7)} : u32{read_from_ptr_unsafe<be_t<u32>>(packet.data(), 6)};

			if (u64{lba} + count > sectors)
			{
				return illegal_lba;
			}

			if (!to_host || !data || u64{count} * 2048 > size)
			{
				fmt::throw_exception("BD drive: %s for 0x%x bytes is not implemented", describe(packet), size);
			}

			disc.read(lba, count, data);
			return 0;
		}
		case 0x46: // GET CONFIGURATION: the feature header with the current profile, a PlayStation 2 DVD (0xff61)
		{
			if (to_host && size >= 8)
			{
				data[3] = 4;
				data[6] = 0xff;
				data[7] = 0x61;
			}

			return 0;
		}
		case 0x4a: // GET EVENT STATUS NOTIFICATION: the media class, no event, a medium present
		{
			if (to_host && size >= 4)
			{
				if (packet[4] & 0x10)
				{
					const u8 reply[8]{0x00, 0x06, 0x04, 0x56, 0x00, 0x02, 0x00, 0x00};
					std::memcpy(data, reply, std::min<u32>(size, 8));
				}
				else
				{
					data[1] = 2;
					data[3] = 0x56;
				}
			}

			return 0;
		}
		case 0xad: // READ DISC STRUCTURE
		{
			// Format 0, the physical format information (MMC-5 6.22.3.2.1) of the layer packet byte 6 names. ps2_emu
			// asks for layer 0 (0x24ea0..0x24ee0), takes the number of layers from byte 6 and the data area from
			// bytes 8..15 (0x24ef8..0x24f68) and passes the 17 bytes from byte 4 on to the PlayStation 2 side.
			if (packet[7] != 0 || packet[6] > (disc.layer1_start() ? 1 : 0))
			{
				return lv1_atapi_check_condition(0x05, 0x24, 0x00);
			}

			if (to_host && size >= 4 + 16)
			{
				u8 reply[4 + 16]{0x08, 0x02};

				if (!disc.image())
				{
					// The disc made from a folder: the first bytes as the host drive gave them for a PlayStation 2
					// DVD (book type and version, disc size and rate, layers and type), the data area from physical
					// sector 0x30000 to the volume's last
					const u8 head[4]{0x25, 0x0f, 0x02, 0x00};
					std::memcpy(reply + 4, head, 4);
				}
				else
				{
					// An image: the values ECMA-267 (13.1) gives a read-only disc, book type DVD-ROM part version 1,
					// a 120 mm disc at 10.08 Mbit/s, an embossed layer, 0.267 um a bit on a disc with one layer and
					// 0.293 um on one with two, a 0.74 um track pitch.
					// APPROXIMATION: an image does not record the disc's track path. A disc with two layers is
					// reported with parallel track paths (byte 6 bit 4 clear), each layer's data area beginning at
					// physical sector 0x30000 (ECMA-267 14.2), as PCSX2 reports an image; a disc pressed with an
					// opposite track path reports bit 4 set and numbers layer 1's sectors from the complement of
					// layer 0's last.
					const u8 head[4]{0x01, 0x02, static_cast<u8>(disc.layer1_start() ? 0x21 : 0x01), static_cast<u8>(disc.layer1_start() ? 0x10 : 0x00)};
					std::memcpy(reply + 4, head, 4);
				}

				// The data area of the layer: from physical sector 0x30000 to its last
				const u64 layer_sectors = !disc.layer1_start() ? sectors : packet[6] ? sectors - disc.layer1_start() : disc.layer1_start();
				const u32 end = static_cast<u32>(0x30000 + layer_sectors - 1);
				reply[9] = 0x03;
				reply[13] = static_cast<u8>(end >> 16);
				reply[14] = static_cast<u8>(end >> 8);
				reply[15] = static_cast<u8>(end);
				std::memcpy(data, reply, sizeof(reply));
			}

			return 0;
		}
		default:
		{
			return std::nullopt;
		}
		}
	}
}

u64 lv1_bdvd_packet(lv1_bdvd& drive, std::span<const u8> packet, u8* data, u32 size, bool to_host)
{
	bdvd_log.trace("packet %s, %u bytes %s", describe(packet), size, to_host ? "in" : "out");

	if (packet[0] == 0x5a && to_host)
	{
		return mode_sense_10(drive, packet, data, size);
	}

	if (packet[0] == 0x55 && !to_host)
	{
		return mode_select_10(drive, packet, data, size);
	}

	if (!drive.host_checked)
	{
		drive.host_checked = true;

		// What the disc is, read from its file system before the drive is opened past it
		const std::string path = ps2disc_path();
		drive.boot_key = folder_boot_key(path);
		drive.host = lv1_host_drive::open(path);

		// A folder holding a disc image: the disc the image holds, its SYSTEM.CNF read from its volume
		if (!drive.host && drive.boot_key.empty())
		{
			if (auto image = lv1_folder_disc::open_image(path))
			{
				drive.boot_key = model_disc_boot_key(*image);

				if (drive.boot_key == "BOOT2")
				{
					drive.folder = std::move(image);
				}
			}
		}
		// A folder holding a PlayStation 2 disc's files: the disc made from it
		else if (!drive.host && drive.boot_key == "BOOT2")
		{
			drive.folder = lv1_folder_disc::open(path);
		}

		if (drive.boot_key.empty())
		{
			bdvd_log.warning("'%s' holds no SYSTEM.CNF naming BOOT or BOOT2 (%s)", path, fs::g_tls_error);
		}
	}

	if ((drive.host || drive.folder) && packet[0] == 0xd1 && to_host && data)
	{
		// 0xD1, a command of the PS3's drive that MMC does not define: ps2_emu reads the PlayStation 2's DVD
		// sectors with it whole, 2064 bytes each (0x22b78..0x22b98), the start address in bytes 2..5 and the count
		// in bytes 6..9. 2064 bytes is a DVD data frame (ECMA-267 16): the ID (the sector information byte and
		// the 24-bit physical sector number), the IED, CPR_MAI (6 bytes), the 2048 bytes of user data and the EDC.
		// PROOF OF CONCEPT: a host drive does not have the command, so the user data is read with READ(10) (or
		// from the disc the model holds) and the frame put around it: the physical sector number is the address
		// plus 0x30000, where the data area of a layer begins (ECMA-267 14.2), the information byte 0x20 for layer
		// 0 (what PCSX2 also gives), and the IED, CPR_MAI and EDC are left 0. A host drive's disc is taken to have
		// one layer.
		const u32 lba = u32{packet[2]} << 24 | u32{packet[3]} << 16 | u32{packet[4]} << 8 | packet[5];
		const u32 count = u32{packet[6]} << 24 | u32{packet[7]} << 16 | u32{packet[8]} << 8 | packet[9];

		if (u64{count} * 2064 > size)
		{
			fmt::throw_exception("BD drive: %s for 0x%x bytes is not implemented", describe(packet), size);
		}

		std::memset(data, 0, size);
		std::vector<u8> sectors(u64{count} * 2048);

		if (drive.folder && u64{lba} + count > drive.folder->sectors())
		{
			return illegal_lba;
		}

		if (drive.folder)
		{
			drive.folder->read(lba, count, sectors.data());
		}
		else if (count)
		{
			// All the sectors with one READ(10) (its count is 16 bits): a packet per sector costs the drive a round
			// trip each
			if (count > 0xffff)
			{
				fmt::throw_exception("BD drive: %s of 0x%x sectors is not implemented", describe(packet), count);
			}

			u8 read10[12]{0x28};
			write_to_ptr<be_t<u32>>(read10, 2, lba);
			write_to_ptr<be_t<u16>>(read10, 7, static_cast<u16>(count));

			u64 status = 0;
			u32 transferred = 0;

			if (!drive.host->send(read10, sectors.data(), count * 2048, true, status, transferred) || status || transferred != count * 2048)
			{
				bdvd_log.error("packet %s: READ(10) of %u sectors from 0x%x failed, status 0x%x, %u bytes moved", describe(packet), count, lba, status, transferred);
				return status ? status : lv1_atapi_check_condition(0x03, 0x11, 0x00);
			}
		}

		// On a disc with two layers (an image, see READ DISC STRUCTURE), a sector of layer 1 has bit 0 of the
		// information byte set (ECMA-267 16.2, the layer number) and its physical sector number counted from
		// 0x30000 again
		const u64 layer1 = drive.folder ? drive.folder->layer1_start() : 0;

		for (u32 i = 0; i < count; i++)
		{
			u8* frame = data + u64{i} * 2064;
			const bool second = layer1 && lba + i >= layer1;
			const u32 psn = static_cast<u32>(lba + i - (second ? layer1 : 0) + 0x30000);
			frame[0] = second ? 0x21 : 0x20;
			frame[1] = static_cast<u8>(psn >> 16);
			frame[2] = static_cast<u8>(psn >> 8);
			frame[3] = static_cast<u8>(psn);
			std::memcpy(frame + 12, sectors.data() + u64{i} * 2048, 2048);
		}

		return 0;
	}

	if (drive.folder)
	{
		if (const auto status = folder_packet(drive, packet, data, size, to_host))
		{
			bdvd_log.trace("folder disc: packet %s (%u bytes %s): status 0x%x", describe(packet), size, to_host ? "in" : "out", *status);
			return *status;
		}

		bdvd_log.error("folder disc: packet %s (%u bytes %s) is not implemented: INVALID COMMAND OPERATION CODE", describe(packet), size, to_host ? "in" : "out");
		return illegal_opcode;
	}

	if (drive.host)
	{
		if (to_host && data)
		{
			std::memset(data, 0, size);
		}

		u64 status = 0;
		u32 transferred = 0;

		if (drive.host->send(packet, data, size, to_host, status, transferred))
		{
			if (packet[0] == 0x46 && !status && transferred >= 8)
			{
				// GET CONFIGURATION: the current profile (header bytes 6..7, MMC-5 5.3.1). The PS3's drive reports
				// a PlayStation disc with Sony's own profiles, which ps2_emu turns into the PS2's disc types
				// (0x245b8..0x245c8, 0x24d8c..0x24db0, 0x25400..0x25424): 0xff50 a PlayStation CD (0x10), 0xff60
				// a PlayStation 2 CD (0x12), 0xff61 a PlayStation 2 DVD (0x14), and any other profile of a DVD
				// 0xfe (a video DVD), the codes of the PS2's sceCdGetDiskType. A drive that is not Sony's reports
				// the medium's plain profile, so a PlayStation 2 disc (SYSTEM.CNF naming BOOT2) is given its own.
				const u16 profile = data[6] << 8 | data[7];
				const bool cd = profile >= 0x08 && profile <= 0x0a;
				const bool dvd = profile >= 0x10 && profile <= 0x2b;

				// A drive that was spun down may not have shown its file system to the host yet when the tray was
				// first read: the medium the drive now reports is read through the drive itself
				if (drive.boot_key.empty() && (cd || dvd))
				{
					drive.boot_key = host_disc_boot_key(*drive.host);
				}

				if ((cd || dvd) && drive.boot_key == "BOOT2")
				{
					const u16 sony = dvd ? 0xff61 : 0xff60;
					data[6] = static_cast<u8>(sony >> 8);
					data[7] = static_cast<u8>(sony);
					bdvd_log.notice("The drive's profile 0x%04x is reported as 0x%04x (a PlayStation 2 %s)", profile, sony, dvd ? "DVD" : "CD");
				}
			}

			bdvd_log.trace("packet %s (%u bytes %s): status 0x%x, %u bytes moved", describe(packet), size, to_host ? "in" : "out", status, transferred);
			return status;
		}
	}

	// PROOF OF CONCEPT: the drive has no medium (the tray is empty). The status of a command that fails is
	// CHECK CONDITION with the sense in its low 24 bits (Linux's decode_lv1_status): NOT READY, MEDIUM NOT
	// PRESENT (MMC-5 Table F.1).
	constexpr u64 not_ready_no_medium = 0x02'02'3a'00;

	if (to_host && data)
	{
		std::memset(data, 0, size);
	}

	switch (packet[0])
	{
	case 0x00: // TEST UNIT READY
	{
		return not_ready_no_medium;
	}
	case 0x03: // REQUEST SENSE: fixed format sense data
	{
		if (to_host && size >= 14)
		{
			data[0] = 0x70;
			data[2] = 0x02;
			data[7] = 10;
			data[12] = 0x3a;
		}

		return 0;
	}
	case 0x12: // INQUIRY: a CD/DVD device (peripheral type 5), removable
	{
		if (to_host && size >= 36)
		{
			data[0] = 0x05;
			data[1] = 0x80;
			data[2] = 0x05;
			data[3] = 0x32;
			data[4] = 31;
			std::memcpy(data + 8, "SONY    PS-SYSTEM       0000", 28);
		}

		return 0;
	}
	case 0x46: // GET CONFIGURATION: the feature header, current profile 0 (no medium, MMC-5 5.3.1)
	{
		if (to_host && size >= 8)
		{
			data[3] = 4;
		}

		return 0;
	}
	case 0x4a: // GET EVENT STATUS NOTIFICATION: no event of the class asked (NEA clear, no class supported)
	{
		if (to_host && size >= 4)
		{
			data[1] = 2;
			data[2] = packet[4] & 0x10 ? 4 : 0;
			data[3] = 0x10;
		}

		return 0;
	}
	default: break;
	}

	bdvd_log.warning("packet %s (%u bytes %s) is answered with NOT READY, MEDIUM NOT PRESENT", describe(packet), size, to_host ? "in" : "out");
	return not_ready_no_medium;
}
