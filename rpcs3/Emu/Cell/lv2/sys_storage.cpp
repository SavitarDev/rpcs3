#include "stdafx.h"
#include "Emu/IdManager.h"

#include "Emu/Cell/ErrorCodes.h"
#include "sys_event.h"
#include "sys_fs.h"
#include "util/shared_ptr.hpp"

#include "sys_storage.h"
#include "lv2_lv1.h"
#include "Emu/Cell/lv2/sys_process.h"

LOG_CHANNEL(sys_storage);

error_code sys_storage_open(u64 device, u64 mode, vm::ptr<u32> fd, u64 flags)
{
	sys_storage.trace("sys_storage_open(device=0x%x, mode=0x%x, fd=*0x%x, flags=0x%x)", device, mode, fd, flags);

	// lv2 4.93 0x27bb78: root only (CELL_EPERM), no device 0 (CELL_ENOENT), then the handle (280 bytes) and its part
	// in the storage manager (0x27d5f4), an id for it (object type 69) and the id written out (CELL_EFAULT)
	if (!g_ps3_process_info.has_root_perm())
	{
		return CELL_EPERM;
	}

	if (device == 0)
	{
		return CELL_ENOENT;
	}

	std::shared_ptr<lv2_storage_medium_port> medium;

	if (const u32 error = lv2_storage_open(device, medium))
	{
		return error_code{static_cast<s32>(error)};
	}

	fs::file file;

	if (const u32 id = idm::make<lv2_storage>(device, std::move(file), mode, flags))
	{
		idm::check_unlocked<lv2_storage>(id)->medium = medium;

		if (!fd)
		{
			idm::remove<lv2_storage>(id);
			lv2_storage_close(medium);
			return CELL_EFAULT;
		}

		*fd = id;
		return CELL_OK;
	}

	lv2_storage_close(medium);
	return CELL_EAGAIN;
}

error_code sys_storage_close(u32 fd)
{
	sys_storage.trace("sys_storage_close(fd=0x%x)", fd);

	// lv2 4.93 0x27bd88: the id taken from the process (0x12410 with object type 69, then 0x11288), CELL_ENOENT when
	// it has none; then the handle is torn down (its first virtual method) and freed
	if (const auto handle = idm::withdraw<lv2_storage>(fd))
	{
		lv2_storage_close(handle->medium);
		return CELL_OK;
	}

	return CELL_ENOENT;
}

error_code sys_storage_read(u32 fd, u32 mode, u32 start_sector, u32 num_sectors, vm::ptr<void> bounce_buf, vm::ptr<u32> sectors_read, u64 flags)
{
	sys_storage.todo("sys_storage_read(fd=0x%x, mode=0x%x, start_sector=0x%x, num_sectors=0x%x, bounce_buf=*0x%x, sectors_read=*0x%x, flags=0x%x)", fd, mode, start_sector, num_sectors, bounce_buf, sectors_read, flags);

	if (!bounce_buf || !sectors_read)
	{
		return CELL_EFAULT;
	}

	std::memset(bounce_buf.get_ptr(), 0, num_sectors * 0x200ull);
	const auto handle = idm::get_unlocked<lv2_storage>(fd);

	if (!handle)
	{
		return CELL_ESRCH;
	}

	if (handle->file)
	{
		handle->file.seek(start_sector * 0x200ull);
		const u64 size = num_sectors * 0x200ull;
		const u64 result = lv2_file::op_read(handle->file, bounce_buf, size);
		num_sectors = ::narrow<u32>(result / 0x200ull);
	}

	*sectors_read = num_sectors;

	return CELL_OK;
}

error_code sys_storage_write(u32 fd, u32 mode, u32 start_sector, u32 num_sectors, vm::ptr<void> data, vm::ptr<u32> sectors_wrote, u64 flags)
{
	sys_storage.todo("sys_storage_write(fd=0x%x, mode=0x%x, start_sector=0x%x, num_sectors=0x%x, data=*=0x%x, sectors_wrote=*0x%x, flags=0x%llx)", fd, mode, start_sector, num_sectors, data, sectors_wrote, flags);

	if (!sectors_wrote)
	{
		return CELL_EFAULT;
	}

	const auto handle = idm::get_unlocked<lv2_storage>(fd);

	if (!handle)
	{
		return CELL_ESRCH;
	}

	*sectors_wrote = num_sectors;

	return CELL_OK;
}

error_code sys_storage_send_device_command(u32 dev_handle, u64 cmd, vm::ptr<void> in, u64 inlen, vm::ptr<void> out, u64 outlen)
{
	sys_storage.todo("sys_storage_send_device_command(dev_handle=0x%x, cmd=0x%llx, in=*0x%x, inlen=0x%x, out=*0x%x, outlen=0x%x)", dev_handle, cmd, in, inlen, out, outlen);

	return CELL_OK;
}

error_code sys_storage_async_configure(u32 fd, u32 io_buf, u32 equeue_id, u32 unk)
{
	sys_storage.warning("sys_storage_async_configure(fd=0x%x, io_buf=0x%x, equeue_id=0x%x, unk=*0x%x)", fd, io_buf, equeue_id, unk);

	// lv2 4.93 0x27c908: the handle (object type 69), then the storage manager (0x27efcc) configures the io buffer for
	// it when the last argument is not 0, or takes its configuration down; a configuration's port word is written to
	// the last argument (4 bytes)
	const auto handle = idm::get_unlocked<lv2_storage>(fd);

	if (!handle)
	{
		return CELL_ESRCH;
	}

	u32 port = 0;

	if (const u32 error = lv2_storage_async_configure(*handle->medium, io_buf, equeue_id, unk != 0, port))
	{
		return error_code{error};
	}

	if (unk)
	{
		const vm::ptr<u32> out = vm::cast(unk);

		if (!vm::check_addr(out.addr(), vm::page_writable, 4))
		{
			return CELL_EFAULT;
		}

		*out = port;
	}

	return CELL_OK;
}

error_code sys_storage_async_send_device_command(u32 dev_handle, u64 cmd, vm::ptr<void> in, u64 inlen, vm::ptr<void> out, u64 outlen, u64 unk)
{
	sys_storage.trace("sys_storage_async_send_device_command(dev_handle=0x%x, cmd=0x%llx, in=*0x%x, inlen=0x%x, out=*0x%x, outlen=0x%x, unk=0x%x)", dev_handle, cmd, in, inlen, out, outlen, unk);

	// lv2 4.93 0x27cbdc: the handle (object type 69), then the storage manager (0x27e790) sends the command (its
	// low word) with the last argument as its tag
	const auto handle = idm::get_unlocked<lv2_storage>(dev_handle);

	if (!handle)
	{
		return CELL_ESRCH;
	}

	if (const u32 error = lv2_storage_async_send_device_command(handle->medium, static_cast<u32>(cmd), in.addr(), inlen, out.addr(), outlen, unk))
	{
		return error_code{error};
	}

	return CELL_OK;
}

error_code sys_storage_async_read()
{
	sys_storage.todo("sys_storage_async_read()");

	return CELL_OK;
}

error_code sys_storage_async_write()
{
	sys_storage.todo("sys_storage_async_write()");

	return CELL_OK;
}

error_code sys_storage_async_cancel()
{
	sys_storage.todo("sys_storage_async_cancel()");

	return CELL_OK;
}

error_code sys_storage_get_device_info(u64 device, vm::ptr<StorageDeviceInfo> buffer)
{
	sys_storage.trace("sys_storage_get_device_info(device=0x%x, buffer=*0x%x)", device, buffer);

	// lv2 4.93 0x27b6a8: root only, the region's info from the storage manager (an internal error goes through
	// 0x27cfe8), then 64 bytes written out: the name ("unnamed", 0x278204), two words 0, the sectors, the block size,
	// 1 and the flags
	if (!g_ps3_process_info.has_root_perm())
	{
		return CELL_EPERM;
	}

	lv2_storage_region_info info;

	if (const s32 error = lv2_storage_get_device_info(device, info))
	{
		return error_code{lv2_storage_error(error)};
	}

	StorageDeviceInfo out{};
	std::memcpy(out.name, "unnamed", 7);
	out.zero = 0;
	out.zero2 = 0;
	out.sector_count = info.sectors;
	out.sector_size = info.block_size;
	out.one = 1;
	std::memcpy(out.flags, info.flags, sizeof(out.flags));

	if (!buffer)
	{
		return CELL_EFAULT;
	}

	*buffer = out;
	return CELL_OK;
}

error_code sys_storage_get_device_config(vm::ptr<u32> storages, vm::ptr<u32> devices)
{
	sys_storage.trace("sys_storage_get_device_config(storages=*0x%x, devices=*0x%x)", storages, devices);

	// lv2 4.93 0x27ba40: root only; the manager's two counts (0x278f90), written out one after the other
	if (!g_ps3_process_info.has_root_perm())
	{
		return CELL_EPERM;
	}

	u32 count = 0;
	u32 regions = 0;
	lv2_storage_get_device_config(count, regions);

	if (!storages)
	{
		return CELL_EFAULT;
	}

	*storages = count;

	if (!devices)
	{
		return CELL_EFAULT;
	}

	*devices = regions;
	return CELL_OK;
}

error_code sys_storage_report_devices(u32 storages, u32 start, u32 devices, vm::ptr<u64> device_ids)
{
	sys_storage.trace("sys_storage_report_devices(storages=0x%x, start=0x%x, devices=0x%x, device_ids=*0x%x)", storages, start, devices, device_ids);

	// lv2 4.93 0x27b8dc: root only; the ids (0x278d5c) into a kernel buffer of devices * 8 bytes, then written out
	if (!g_ps3_process_info.has_root_perm())
	{
		return CELL_EPERM;
	}

	std::vector<u64> ids;

	if (const s32 error = lv2_storage_report_devices(storages, start, devices, ids))
	{
		return error_code{lv2_storage_error(error)};
	}

	if (!device_ids)
	{
		return CELL_EFAULT;
	}

	for (u32 i = 0; i < ids.size(); i++)
	{
		device_ids[i] = ids[i];
	}

	return CELL_OK;
}

error_code sys_storage_configure_medium_event(u32 fd, u32 equeue_id, vm::ptr<u32> c)
{
	sys_storage.notice("sys_storage_configure_medium_event(fd=0x%x, equeue_id=0x%x, c=*0x%x)", fd, equeue_id, c);

	// lv2 4.93 0x27c4b0: root only (CELL_EPERM); fd 0 is the storage manager's own port, otherwise the handle's
	// (object type 69, CELL_ESRCH without it); the port's id written to c (4 bytes)
	if (!g_ps3_process_info.has_root_perm())
	{
		return CELL_EPERM;
	}

	std::shared_ptr<lv2_storage_medium_port> medium;

	if (fd)
	{
		const auto handle = idm::get_unlocked<lv2_storage>(fd);

		if (!handle)
		{
			return CELL_ESRCH;
		}

		medium = handle->medium;
	}

	u32 port_id = 0;

	if (const u32 error = lv2_storage_configure_medium_event(medium.get(), equeue_id, port_id))
	{
		return error_code{static_cast<s32>(error)};
	}

	if (!c)
	{
		return CELL_EFAULT;
	}

	*c = port_id;
	return CELL_OK;
}

error_code sys_storage_set_medium_polling_interval(u32 fd, u32 interval)
{
	sys_storage.notice("sys_storage_set_medium_polling_interval(fd=0x%x, interval=%u)", fd, interval);

	// lv2 4.93 0x27c3e8: fd 0 names the storage manager's own object (*0x479b08), another fd a handle (object type 69,
	// CELL_ESRCH without it, 0x12410). Then 0x27d444: an interval from 1 to 499999 is CELL_EINVAL (0 and 500000 or
	// more pass), and an object without a session on a device (+16 0, as the manager's own object always is) takes
	// it without anything else; a handle's session gives it to its device (lv2_storage_set_medium_polling_interval).
	std::shared_ptr<lv2_storage_medium_port> medium;

	if (fd)
	{
		const auto handle = idm::get_unlocked<lv2_storage>(fd);

		if (!handle)
		{
			return CELL_ESRCH;
		}

		medium = handle->medium;
	}

	if (interval - 1 <= 499998)
	{
		return CELL_EINVAL;
	}

	if (medium)
	{
		lv2_storage_set_medium_polling_interval(*medium, interval);
	}

	return CELL_OK;
}

error_code sys_storage_create_region()
{
	sys_storage.todo("sys_storage_create_region()");

	return CELL_OK;
}

error_code sys_storage_delete_region()
{
	sys_storage.todo("sys_storage_delete_region()");

	return CELL_OK;
}

error_code sys_storage_execute_device_command(u32 fd, u64 cmd, vm::ptr<char> cmdbuf, u64 cmdbuf_size, vm::ptr<char> databuf, u64 databuf_size, vm::ptr<u32> driver_status)
{
	sys_storage.todo("sys_storage_execute_device_command(fd=0x%x, cmd=0x%llx, cmdbuf=*0x%x, cmdbuf_size=0x%llx, databuf=*0x%x, databuf_size=0x%llx, driver_status=*0x%x)", fd, cmd, cmdbuf, cmdbuf_size, databuf, databuf_size, driver_status);

	// cmd == 2 is get device info,
	// databuf, first byte 0 == status ok?
	// byte 1, if < 0 , not ata device
	return CELL_OK;
}

error_code sys_storage_check_region_acl()
{
	sys_storage.todo("sys_storage_check_region_acl()");

	return CELL_OK;
}

error_code sys_storage_set_region_acl()
{
	sys_storage.todo("sys_storage_set_region_acl()");

	return CELL_OK;
}

error_code sys_storage_get_region_offset()
{
	sys_storage.todo("sys_storage_get_region_offset()");

	return CELL_OK;
}

error_code sys_storage_set_emulated_speed()
{
	sys_storage.todo("sys_storage_set_emulated_speed()");

	// todo: only debug kernel has this
	return CELL_ENOSYS;
}
