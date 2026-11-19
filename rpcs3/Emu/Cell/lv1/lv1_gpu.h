#pragma once

#include "util/types.hpp"

class cpu_thread;

// The emulator's RSX behind lv1's RSX driver: the hardware changes lv1's calls make (local memory, the
// context, the I/O map, the context's operations) are made by the emulator's RSX the way it makes them for the
// GameOS's sys_rsx syscalls, which pass the same operations on to lv1. lv1.cpp follows the calls' arguments and
// statuses; these functions only apply the change. Results are lv1 status codes.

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

s64 lv1_gpu_context_attribute(cpu_thread& cpu, u32 context_id, u32 operation, u64 p1, u64 p2, u64 p3, u64 p4);
