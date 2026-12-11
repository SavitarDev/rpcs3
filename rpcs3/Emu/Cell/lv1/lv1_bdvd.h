#pragma once

#include "util/types.hpp"

#include <array>
#include <memory>
#include <span>
#include <string>

struct lv1_host_drive;
struct lv1_folder_disc;

// The BD drive of the PlayStation 3, the ATAPI device on the south bridge's ATA port 0 that lv1 presents as
// storage device 2 (type 5) and passes packet commands to (lv1_storage_send_device_command, command 1). The
// drive is modelled from the MMC command set (SCSI Multimedia Commands); what a command answers that MMC leaves
// to the drive is documented where it is used.
//
// The tray holds the medium /dev_ps2disc names. When that is a host optical drive holding the disc, packets are
// put to that drive (the commands of SavitarDev/rpcs3 disc-stuff cea1ccb14, "Put ATAPI packets to the drive the
// medium is in"): lv1 hands the packet to the BD drive, so the truthful answer about a real disc is the one a real
// drive gives. When it is a folder holding a PlayStation 2 disc's files, the disc is that folder made into an ISO
// 9660 volume (lv1_iso9660.h) and the drive answers the commands ps2_emu sends as a drive holding a PlayStation 2
// DVD; a disc image (an ".iso" file, or a folder holding one and no SYSTEM.CNF) holds the disc in that image, both
// layers of a disc with two. Otherwise the tray is empty.
// What the tray holds stays across a boot of the next executable the system software starts (Emulator's continuous
// mode, the XMB starting a PlayStation 2 disc's ps2_emu): the console's drive is the same. Forgotten when emulation
// stops for good.
std::string lv1_bdvd_carried_path();
bool lv1_bdvd_carried_tray_open();
void lv1_bdvd_forget_tray();

struct lv1_bdvd
{
	// Mode page 0x1a (Power Condition) as MODE SELECT last set it, from byte 2 on: the Idle and Standby bits
	// and the two condition timers
	std::array<u8, 10> power_condition{};

	// The host drive the medium is in, opened on the first packet that needs it
	std::shared_ptr<lv1_host_drive> host;
	bool host_checked = false;

	// The disc made from a folder, or the disc in an image the folder holds
	std::shared_ptr<lv1_folder_disc> folder;

	// The SYSTEM.CNF key of the disc in the tray: "BOOT2" for a PlayStation 2 disc, "BOOT" for a PlayStation one
	std::string boot_key;

	// The host path of the medium the tray holds: /dev_ps2disc's when the drive is first used, then the one a
	// disc inserted while the system runs came from
	std::string medium_path = lv1_bdvd_carried_path();

	// The tray is open: there is no medium until it closes
	bool tray_open = lv1_bdvd_carried_tray_open();

	// The media event GET EVENT STATUS NOTIFICATION has not reported yet (MMC-5 Table 125): 2 NewMedia, 3
	// MediaRemoval, 0 none
	u8 media_event = 0;

	// The drive has a unit attention to report since a medium was loaded (MMC-5 4.1.6.1: NOT READY TO READY
	// CHANGE, MEDIUM MAY HAVE CHANGED)
	bool unit_attention = false;
};

// The tray opens: the medium is taken out (a host drive's medium is no longer read), MediaRemoval is reported
void lv1_bdvd_open_tray(lv1_bdvd& drive);

// The tray closes holding the medium at path (empty for the one it held): NewMedia is reported and the next
// command gets the unit attention of a medium loaded
void lv1_bdvd_close_tray(lv1_bdvd& drive, std::string path);

// The result of a packet command: 0 when it succeeds, otherwise CHECK CONDITION with its sense data as lv1
// reports a command's status (Linux ps3rom.c, decode_lv1_status: status >> 24 the SCSI status, then the sense
// key, the additional sense code and its qualifier)
constexpr u64 lv1_atapi_check_condition(u8 key, u8 asc, u8 ascq)
{
	return u64{0x02} << 24 | u64{key} << 16 | u64{asc} << 8 | ascq;
}

// Run a packet command. packet holds the command bytes; data is the transfer buffer of size bytes (the
// partition's memory), filled for a transfer to the host (to_host) and read otherwise. Returns the status.
u64 lv1_bdvd_packet(lv1_bdvd& drive, std::span<const u8> packet, u8* data, u32 size, bool to_host);
