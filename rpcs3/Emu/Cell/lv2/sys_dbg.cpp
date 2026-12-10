#include "stdafx.h"
#include "sys_dbg.h"

#include "Emu/Cell/ErrorCodes.h"
#include "Emu/IdManager.h"
#include "sys_event.h"

#include "Emu/Cell/PPUInterpreter.h"
#include "Emu/Cell/Modules/sys_lv2dbg.h"
#include "Emu/Memory/vm_locking.h"

#include "util/asm.hpp"

void ppu_register_function_at(u32 addr, u32 size, ppu_intrp_func_t ptr = nullptr);

LOG_CHANNEL(sys_dbg);

error_code sys_dbg_read_process_memory(s32 pid, u32 address, u32 size, vm::ptr<void> data)
{
	sys_dbg.warning("sys_dbg_read_process_memory(pid=0x%x, address=0x%llx, size=0x%x, data=*0x%x)", pid, address, size, data);

	// Todo(TGEnigma): Process lookup (only 1 process exists right now)
	if (pid != 1)
	{
		return CELL_LV2DBG_ERROR_DEINVALIDARGUMENTS;
	}

	if (!size || !data)
	{
		return CELL_LV2DBG_ERROR_DEINVALIDARGUMENTS;
	}

	ensure(cpu_thread::get_current())->state += cpu_flag::wait;
	vm::writer_lock lock;

	// Check if data destination is writable
	if (!vm::check_addr(data.addr(), vm::page_writable, size))
	{
		return CELL_EFAULT;
	}

	// Check if the source is readable
	if (!vm::check_addr(address, vm::page_readable, size))
	{
		return CELL_EFAULT;
	}

	std::memmove(data.get_ptr(), vm::base(address), size);

	return CELL_OK;
}

error_code sys_dbg_write_process_memory(s32 pid, u32 address, u32 size, vm::cptr<void> data)
{
	sys_dbg.warning("sys_dbg_write_process_memory(pid=0x%x, address=0x%llx, size=0x%x, data=*0x%x)", pid, address, size, data);

	// Todo(TGEnigma): Process lookup (only 1 process exists right now)
	if (pid != 1)
	{
		return CELL_LV2DBG_ERROR_DEINVALIDARGUMENTS;
	}

	if (!size || !data)
	{
		return CELL_LV2DBG_ERROR_DEINVALIDARGUMENTS;
	}

	// Check if data source is readable
	if (!vm::check_addr(data.addr(), vm::page_readable, size))
	{
		return CELL_EFAULT;
	}

	// Check destination (can be read-only actually)
	if (!vm::check_addr(address, vm::page_readable, size))
	{
		return CELL_EFAULT;
	}

	ensure(cpu_thread::get_current())->state += cpu_flag::wait;
	vm::writer_lock lock;

	// Again
	if (!vm::check_addr(data.addr(), vm::page_readable, size) || !vm::check_addr(address, vm::page_readable, size))
	{
		return CELL_EFAULT;
	}

	const u8* data_ptr = static_cast<const u8*>(data.get_ptr());

	if ((address >> 28) == 0xDu)
	{
		// Stack pages (4k pages is the exception here)
		std::memmove(vm::base(address), data_ptr, size);
		return CELL_OK;
	}

	const u32 end = address + size;

	for (u32 i = address, exec_update_size = 0; i < end;)
	{
		const u32 op_size = std::min<u32>(utils::align<u32>(i + 1, 0x10000), end) - i;

		const bool is_exec = vm::check_addr(i, vm::page_executable | vm::page_readable);

		if (is_exec)
		{
			exec_update_size += op_size;
			i += op_size;
		}

		if ((!is_exec || i >= end) && exec_update_size > 0)
		{
			// Commit executable data update
			// The read memory is also super ptr so memmove can work correctly on all implementations
			const u32 before_addr = i - exec_update_size;
			std::memmove(vm::get_super_ptr(before_addr), vm::get_super_ptr(data.addr() + (before_addr - address)), exec_update_size);
			ppu_register_function_at(before_addr, exec_update_size);
			exec_update_size = 0;

			if (i >= end)
			{
				break;
			}
		}

		if (!is_exec)
		{
			std::memmove(vm::base(i), data_ptr + (i - address), op_size);
			i += op_size;
		}
	}

	return CELL_OK;
}

namespace
{
	// lv2 4.93's PPU exception handler of the process: the event queue sys_dbg_initialize_ppu_exception_handler took
	// (the process object's +592) and the two kernel event ports it connected to it (+600, name 0x8000111100000001;
	// +608, name 0x8000111100000002), under the lock at *0x406820 (0x921b4, 0x921ac)
	struct ppu_exception_handler
	{
		shared_mutex mutex;
		shared_ptr<lv2_event_queue> queue;
		bool ports = false;
	};

	constexpr u64 ppu_exception_handler_port1 = 0x8000111100000001;
}

error_code sys_dbg_initialize_ppu_exception_handler(u32 equeue_id)
{
	sys_dbg.notice("sys_dbg_initialize_ppu_exception_handler(equeue_id=0x%x)", equeue_id);

	// lv2 4.93 0x8e5cc, under the lock: the event queue by id (0x12600, object type 141, CELL_ESRCH without it), and
	// CELL_LV2DBG_ERROR_DEHANDLERALREADYREGISTERED when the process has a queue or a port already (+592, +600,
	// +608). Two kernel ports are made (0x13078) and connected to the queue (0x2b2f4 -> 0x2c574); a failure there,
	// for want of kernel memory, takes back what was made. Port 2 carries the exceptions of the process's threads
	// (0x3d190: thread id << 32 | the exception, its two words). The emulator stops on a PPU thread's exception
	// instead, so nothing is sent on it here.
	auto& h = g_fxo->get<ppu_exception_handler>();
	std::lock_guard lock(h.mutex);

	const auto queue = idm::get_unlocked<lv2_obj, lv2_event_queue>(equeue_id);

	if (!queue)
	{
		return CELL_ESRCH;
	}

	if (h.queue || h.ports)
	{
		return CELL_LV2DBG_ERROR_DEHANDLERALREADYREGISTERED;
	}

	h.queue = queue;
	h.ports = true;
	return CELL_OK;
}

error_code sys_dbg_finalize_ppu_exception_handler(u32 equeue_id)
{
	sys_dbg.notice("sys_dbg_finalize_ppu_exception_handler(equeue_id=0x%x)", equeue_id);

	// lv2 4.93 0x8e7f4. The check of the caller's rights (0x22a548, 0x3560 with the mask at 0x2d9110, then 0x3b38;
	// CELL_LV2DBG_ERROR_DEINVALIDPROCESSID when it has none) is not modelled: the VSH, the caller seen, passes it, as
	// it joins its handler thread, which only this call's event stops, before it reboots. Then, under the lock:
	// CELL_LV2DBG_ERROR_DEHANDLENOTREGISTERED without a queue and ports, the queue by id (CELL_ESRCH without it),
	// CELL_LV2DBG_ERROR_DEINVALIDHANDLER for another queue than the process's.
	auto& h = g_fxo->get<ppu_exception_handler>();
	std::lock_guard lock(h.mutex);

	if (!h.queue && !h.ports)
	{
		return CELL_LV2DBG_ERROR_DEHANDLENOTREGISTERED;
	}

	const auto queue = idm::get_unlocked<lv2_obj, lv2_event_queue>(equeue_id);

	if (!queue)
	{
		return CELL_ESRCH;
	}

	if (queue != h.queue)
	{
		return CELL_LV2DBG_ERROR_DEINVALIDHANDLER;
	}

	// 0x920c0: port 1 sends (-1, 0, 0) to the queue (0x2b204, its result not used); both ports are disconnected and
	// destroyed (0x2b0bc, 0x134e0) and the three fields cleared
	queue->send(ppu_exception_handler_port1, umax, 0, 0);

	h.queue.reset();
	h.ports = false;
	return CELL_OK;
}
