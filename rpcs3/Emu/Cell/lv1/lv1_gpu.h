#pragma once

#include "util/types.hpp"

class cpu_thread;

// lv1's RSX driver as a partition uses it, on the emulator's RSX. The GameOS's sys_rsx syscalls are thin
// wrappers of the same hypervisor calls, and ps2_emu links the same libgcm a game does, so the calls are
// served by the emulator's implementation of those syscalls. Results are lv1 status codes.

// The emulator address of the local memory lv1_gpu_memory_allocate gave, 0 if the allocation failed
u32 lv1_gpu_allocate_local_memory(cpu_thread& cpu, u32 size);

// The emulator addresses of what lv1_gpu_context_allocate returns as logical partition addresses
struct lv1_gpu_context
{
	u32 id = 0;
	u32 dma_control = 0;
	u32 driver_info = 0;
	u32 reports = 0;
};

bool lv1_gpu_allocate_context(cpu_thread& cpu, u64 flags, lv1_gpu_context& context);

// io is the RSX I/O offset and ea the emulator address of the partition memory mapped there
s64 lv1_gpu_iomap(cpu_thread& cpu, u32 context_id, u64 io, u64 ea, u64 size, u64 flags);
s64 lv1_gpu_iounmap(cpu_thread& cpu, u32 context_id, u64 io, u64 size);

s64 lv1_gpu_context_attribute(cpu_thread& cpu, u32 context_id, u32 operation, u64 p1, u64 p2, u64 p3, u64 p4);
