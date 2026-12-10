#pragma once

#include "Emu/Memory/vm_ptr.h"
#include "Utilities/mutex.h"

#include <deque>
#include <vector>

// lv2 4.93's io buffer (object type 68, 168 bytes, built by 0x92550 and set up by 0x928a0): block_count blocks
// of block_size bytes, each block's stride the block size rounded up to the alignment, in pages of the size the
// flags select (0x92474: 0x400 1 MB, 0x200 64 KB, 0x100 4 KB) taken from lv2's kernel memory and mapped into the
// process. Each block has a descriptor of 88 bytes (+56 the pages' real address, +64 the process address, +72 the
// stride); the descriptors start on the free list (+64), in order, and sys_io_buffer_allocate moves the first to the
// used list (+96). Storage takes the pages' address while an async configuration holds the buffer (+128).
struct lv2_io_buf
{
	static const u32 id_base = 0x44000000;
	static const u32 id_step = 1;
	static const u32 id_count = 2048;
	SAVESTATE_INIT_POS(41);

	const u64 block_count; // +16
	const u64 block_size; // +24
	const u64 align; // +32
	const u64 flags; // +40

	u64 stride = 0; // +144
	u64 page_size = 0; // the page size the flags select (0x92474)
	u64 size = 0;
	u64 lpar = 0; // +136, the pages' address as lv1 knows them
	u32 addr = 0; // +152, the process address of the first block

	shared_mutex mutex;
	std::deque<u64> free_blocks; // block indices
	std::vector<u64> used_blocks;
	bool in_use = false; // +128

	lv2_io_buf(u64 block_count, u64 block_size, u64 align, u64 flags)
		: block_count(block_count)
		, block_size(block_size)
		, align(align)
		, flags(flags)
	{
	}

	~lv2_io_buf();

	// 0x27e230's search of the used blocks: the block addr lies in (the block at addr minus addr's offset modulo
	// the block size), the real address of addr and the bytes left in the block
	bool find_used(u32 addr, u64& real, u64& avail);
};

// SysCalls

class ppu_thread;

error_code sys_io_buffer_create(ppu_thread& ppu, u32 block_count, u32 block_size, u32 blocks, u32 unk1, vm::ptr<u32> handle);
error_code sys_io_buffer_destroy(u32 handle);
error_code sys_io_buffer_allocate(ppu_thread& ppu, u32 handle, vm::ptr<u32> block);
error_code sys_io_buffer_free(ppu_thread& ppu, u32 handle, u32 block);
