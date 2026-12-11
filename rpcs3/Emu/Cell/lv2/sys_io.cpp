#include "stdafx.h"
#include "Emu/Memory/vm.h"
#include "Emu/IdManager.h"
#include "Emu/Cell/ErrorCodes.h"
#include "Emu/Cell/PPUThread.h"

#include "sys_io.h"
#include "lv2_lv1.h"

#include "util/asm.hpp"

LOG_CHANNEL(sys_io);

lv2_io_buf::~lv2_io_buf()
{
	// 0x923b4: the pages go back
	if (lpar)
	{
		lv2_lv1_give_back_io_pages({lpar, addr}, size);
	}
}

bool lv2_io_buf::find_used(u32 a, u64& real, u64& avail)
{
	std::lock_guard lock(mutex);

	const u64 offset = (u64{a} - addr) % block_size;
	const u64 block_addr = a - offset;

	for (const u64 i : used_blocks)
	{
		if (addr + i * stride == block_addr)
		{
			real = lpar + i * stride + offset;
			avail = stride - offset;
			return true;
		}
	}

	return false;
}

error_code sys_io_buffer_create(ppu_thread& ppu, u32 block_count, u32 block_size, u32 blocks, u32 unk1, vm::ptr<u32> handle)
{
	sys_io.warning("sys_io_buffer_create(block_count=0x%x, block_size=0x%x, blocks=0x%x, unk1=0x%x, handle=*0x%x)", block_count, block_size, blocks, unk1, handle);

	// lv2 4.93 0x92d60: the object (0x92550: count +16, block size +24, alignment +32, flags +40), set up by 0x928a0,
	// then given an id (0x11fb0, type 68) written out as a word
	if (!handle)
	{
		return CELL_EFAULT;
	}

	auto io = stx::make_shared<lv2_io_buf>(block_count, block_size, blocks, unk1);

	// 0x928a0: a count or a block size of 0 and an alignment that is not a power of two are CELL_EINVAL; the stride
	// is the block size rounded up to the alignment
	if (!block_count || !block_size || (blocks & (0 - blocks)) != blocks)
	{
		return CELL_EINVAL;
	}

	// 0x92474: the page size the flags select; flags with none of the three stop lv2
	u64 page_size = 0;

	if (unk1 & 0x400)
	{
		page_size = 0x100000;
	}
	else if (unk1 & 0x200)
	{
		page_size = 0x10000;
	}
	else if (unk1 & 0x100)
	{
		page_size = 0x1000;
	}
	else
	{
		fmt::throw_exception("sys_io_buffer_create(): flags 0x%x select no page size; lv2 stops there (0x924d4)", unk1);
	}

	// 0x92920: the stride is (block size + alignment - 1) & -alignment, so an alignment of 0 (which the power of two
	// test lets through) gives a stride of 0 and a size of 0: every block is at the start of the pages. lv2's page
	// allocator (0x600c0 -> 0x75e2c -> 0x655b4 -> 0x66ebc) takes 0 pages as the first free page with none marked
	// used, as the model's pool does.
	io->stride = blocks ? utils::align<u64>(block_size, blocks) : 0;
	io->page_size = page_size;
	io->size = utils::align<u64>(block_count * io->stride, page_size);

	// The pages (0x60394, lv2's kernel memory) and their mapping into the process (0x60530, flag 0x40000)
	ppu.state += cpu_flag::wait;
	const lv2_io_pages pages = lv2_lv1_take_io_pages(io->size, page_size);
	ppu.check_state();

	if (!pages.lpar)
	{
		return CELL_ENOMEM;
	}

	io->lpar = pages.lpar;
	io->addr = pages.addr;

	for (u64 i = 0; i < block_count; i++)
	{
		io->free_blocks.push_back(i);
	}

	const u32 id = idm::import_existing<lv2_io_buf>(io);

	if (id == id_manager::id_traits<lv2_io_buf>::invalid)
	{
		return CELL_EAGAIN;
	}

	*handle = id;
	return CELL_OK;
}

error_code sys_io_buffer_destroy(u32 handle)
{
	sys_io.warning("sys_io_buffer_destroy(handle=0x%x)", handle);

	// lv2 4.93 0x92f0c: the id goes (0x11288), then the pages (0x923b4) with the object
	if (!idm::remove<lv2_io_buf>(handle))
	{
		return CELL_ESRCH;
	}

	return CELL_OK;
}

error_code sys_io_buffer_allocate(ppu_thread& ppu, u32 handle, vm::ptr<u32> block)
{
	ppu.state += cpu_flag::wait;

	sys_io.trace("sys_io_buffer_allocate(handle=0x%x, block=*0x%x)", handle, block);

	// lv2 4.93 0x92ff4 -> 0x927cc: the first free block goes to the used list, its process address written out as
	// a word; CELL_EBUSY when none is free
	const auto io = idm::get_unlocked<lv2_io_buf>(handle);

	if (!io)
	{
		return CELL_ESRCH;
	}

	u32 addr = 0;
	{
		std::lock_guard lock(io->mutex);

		if (io->free_blocks.empty())
		{
			return CELL_EBUSY;
		}

		const u64 i = io->free_blocks.front();
		io->free_blocks.pop_front();
		io->used_blocks.push_back(i);
		addr = static_cast<u32>(io->addr + i * io->stride);
	}

	ppu.check_state();

	if (!block)
	{
		return CELL_EFAULT;
	}

	*block = addr;
	return CELL_OK;
}

error_code sys_io_buffer_free(ppu_thread& ppu, u32 handle, u32 block)
{
	ppu.state += cpu_flag::wait;

	sys_io.trace("sys_io_buffer_free(handle=0x%x, block=0x%x)", handle, block);

	// lv2 4.93 0x93128 -> 0x925d4: the used block at that process address goes to the end of the free list;
	// CELL_ESRCH when no used block is there
	const auto io = idm::get_unlocked<lv2_io_buf>(handle);

	if (!io)
	{
		return CELL_ESRCH;
	}

	std::lock_guard lock(io->mutex);

	for (auto it = io->used_blocks.begin(); it != io->used_blocks.end(); ++it)
	{
		if (io->addr + *it * io->stride == block)
		{
			io->free_blocks.push_back(*it);
			io->used_blocks.erase(it);
			return CELL_OK;
		}
	}

	return CELL_ESRCH;
}
