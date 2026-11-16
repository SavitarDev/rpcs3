#include "stdafx.h"
#include "lv1_gpu.h"
#include "lv1.h"

#include "Emu/Memory/vm.h"
#include "Emu/Memory/vm_var.h"
#include "Emu/CPU/CPUThread.h"
#include "Emu/Cell/ErrorCodes.h"
#include "Emu/Cell/lv2/sys_rsx.h"
#include "Emu/RSX/RSXThread.h"

LOG_CHANNEL(lv1);

// The syscalls change the emulator's memory and wait for the RSX thread, so the calling thread is marked as
// waiting for their duration, as the GameOS's syscall dispatcher does, and looks at its state afterwards.

u32 lv1_gpu_allocate_local_memory(cpu_thread& cpu, u32 size)
{
	cpu.state += cpu_flag::wait;
	u32 result = 0;

	{
		vm::var<u32, vm::page_allocator<>> handle;
		vm::var<u64, vm::page_allocator<>> addr;

		if (sys_rsx_memory_allocate(cpu, handle, addr, size, 0, 0, 0, 0) == CELL_OK)
		{
			result = static_cast<u32>(*addr);
		}
	}

	cpu.check_state();
	return result;
}

bool lv1_gpu_allocate_context(cpu_thread& cpu, u64 flags, lv1_gpu_context& context)
{
	cpu.state += cpu_flag::wait;
	bool ok = false;

	{
		vm::var<u32, vm::page_allocator<>> id;
		vm::var<u64, vm::page_allocator<>> dma_control;
		vm::var<u64, vm::page_allocator<>> driver_info;
		vm::var<u64, vm::page_allocator<>> reports;

		// The memory handle is not looked at by the emulator's RSX: there is one local memory
		if (sys_rsx_context_allocate(cpu, id, dma_control, driver_info, reports, 0x5a5a5a5a, flags) == CELL_OK)
		{
			context.id = *id;
			context.dma_control = static_cast<u32>(*dma_control);
			context.driver_info = static_cast<u32>(*driver_info);
			context.reports = static_cast<u32>(*reports);
			ok = true;
		}
	}

	cpu.check_state();
	return ok;
}

s64 lv1_gpu_iomap(cpu_thread& cpu, u32 context_id, u64 io, u64 ea, u64 size, u64 flags)
{
	const bool ok = sys_rsx_context_iomap(cpu, context_id, io, ea, size, flags) == CELL_OK;
	cpu.check_state();
	return ok ? LV1_SUCCESS : LV1_ILLEGAL_PARAMETER_VALUE;
}

s64 lv1_gpu_iounmap(cpu_thread& cpu, u32 context_id, u64 io, u64 size)
{
	const bool ok = sys_rsx_context_iounmap(cpu, context_id, io, size) == CELL_OK;
	cpu.check_state();
	return ok ? LV1_SUCCESS : LV1_ILLEGAL_PARAMETER_VALUE;
}

s64 lv1_gpu_context_attribute(cpu_thread& cpu, u32 context_id, u32 operation, u64 p1, u64 p2, u64 p3, u64 p4)
{
	const bool ok = sys_rsx_context_attribute(context_id, operation, p1, p2, p3, p4) == CELL_OK;
	cpu.check_state();
	return ok ? LV1_SUCCESS : LV1_ILLEGAL_PARAMETER_VALUE;
}
