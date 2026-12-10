#include "stdafx.h"
#include "lv1.h"

#include "Emu/System.h"
#include "Emu/system_config.h"
#include "Emu/IdManager.h"
#include "Emu/Memory/vm.h"
#include "Emu/Cell/PPUThread.h"
#include "Emu/Cell/timers.hpp"
#include "Emu/Cell/lv2/sys_process.h"
#include "Emu/Cell/lv2/sys_memory.h"
#include "util/asm.hpp"

LOG_CHANNEL(lv1);
LOG_CHANNEL(ps2_emu);

extern void ppu_register_range(u32 addr, u32 size);

// The address of the guest's diagnostic print routine, 0 if the image has none (lv1_guest_print)
static u32 s_guest_print_addr = 0;

u32 lv1_guest_print_addr()
{
	return s_guest_print_addr;
}

// ps2_emu.elf (4.93) calls a printf at 0x3bc4 that was compiled out: it stores r4 to r10 in the caller's
// parameter save area and returns. The routine is recognised by those instructions.
static u32 find_guest_print_routine()
{
	static constexpr u32 routine[]
	{
		0xf8810038, // std r4, 56(r1)
		0xf8a10040, // std r5, 64(r1)
		0xf8c10048, // std r6, 72(r1)
		0xf8e10050, // std r7, 80(r1)
		0xf9010058, // std r8, 88(r1)
		0xf9210060, // std r9, 96(r1)
		0xf9410068, // std r10, 104(r1)
		0x4e800020, // blr
	};

	constexpr u32 addr = 0x3bc4;

	for (u32 i = 0; i < std::size(routine); i++)
	{
		if (vm::read32(addr + i * 4) != routine[i])
		{
			return 0;
		}
	}

	return addr;
}

// A string of the guest at an effective address, read through the thread's own address translation
static std::string read_guest_string(ppu_thread& ppu, u64 ea, u32 max_size = 0x400)
{
	std::string result;

	try
	{
		for (u32 i = 0; i < max_size; i++)
		{
			const char c = vm::read8(ppu_supervisor_translate(ppu, ea + i, 1, false));

			if (!c)
			{
				break;
			}

			result += c;
		}
	}
	catch (const ppu_storage_interrupt&)
	{
		result += "<unmapped>";
	}

	return result;
}

void lv1_guest_print(ppu_thread& ppu)
{
	// The format in r3, the arguments in r4 to r10 (the routine takes no more than the register ones)
	const std::string format = read_guest_string(ppu, ppu.gpr[3]);
	std::string text;
	u32 arg = 4;

	for (usz i = 0; i < format.size(); i++)
	{
		if (format[i] != '%')
		{
			text += format[i];
			continue;
		}

		// Flags, width and precision are kept as they are for the host's formatter
		std::string spec = "%";
		usz j = i + 1;

		while (j < format.size() && std::strchr("-+ #0123456789.", format[j]))
		{
			spec += format[j++];
		}

		bool is_long = false;

		while (j < format.size() && (format[j] == 'l' || format[j] == 'h' || format[j] == 'z'))
		{
			is_long |= format[j++] == 'l';
		}

		if (j >= format.size())
		{
			break;
		}

		const char conv = format[j];
		const u64 value = arg <= 10 ? ppu.gpr[arg] : 0;
		char buf[64]{};

		switch (conv)
		{
		case '%':
		{
			text += '%';
			break;
		}
		case 's':
		{
			text += read_guest_string(ppu, value);
			arg++;
			break;
		}
		case 'c':
		{
			text += static_cast<char>(value);
			arg++;
			break;
		}
		case 'd':
		case 'i':
		{
			std::snprintf(buf, sizeof(buf), (spec + "lld").c_str(), is_long ? static_cast<s64>(value) : s64{static_cast<s32>(value)});
			text += buf;
			arg++;
			break;
		}
		case 'u':
		case 'x':
		case 'X':
		case 'p':
		{
			std::snprintf(buf, sizeof(buf), (spec + "ll" + (conv == 'p' ? 'x' : conv)).c_str(), is_long || conv == 'p' ? value : u64{static_cast<u32>(value)});
			text += buf;
			arg++;
			break;
		}
		default:
		{
			text += spec;
			text += conv;
			arg++;
			break;
		}
		}

		i = j;
	}

	while (!text.empty() && (text.back() == '\n' || text.back() == '\r'))
	{
		text.pop_back();
	}

	ps2_emu.notice("%s", text);
}

// Book III v2.02 Figure 35: a System Reset leaves IR, DR, FE0, FE1, EE, RI, BE, FP, PMM, PR and SE clear
// and sets SF. HV is left clear because the thread is started by lv1 for a guest, never in hypervisor
// state. The guest replaces the whole MSR at once with its own rfid at 0x110.
constexpr u64 guest_reset_msr = 1ull << 63;

bool lv1_load_guest_os(const ppu_exec_object& elf, const std::string& path)
{
	if (elf != elf_error::ok)
	{
		return false;
	}

	// An image lv1 loads is laid out by its program headers alone: there is no process parameter
	// block, no TLS and no module to link (ps2_emu.elf has a single PT_LOAD at address 0).
	for (const auto& prog : elf.progs)
	{
		if (prog.p_type == 0x1u /* LOAD */ && prog.p_memsz && ((prog.p_vaddr | prog.p_memsz) > u32{umax} || prog.p_vaddr + prog.p_memsz > lv1_guest_region0_size))
		{
			lv1.error("lv1_load_guest_os(): segment out of the modelled range (vaddr=0x%llx, memsz=0x%llx)", prog.p_vaddr, prog.p_memsz);
			return false;
		}
	}

	// The address space of the partition is the emulator's 4 GB view: nothing of lv2 runs, only the
	// containers the emulator's own global objects expect are brought up, as ppu_load_exec() does.
	lv1_set_ps2_partition();
	ensure(g_fxo->init<id_manager::id_map<lv2_memory_container>>());
	ensure(g_fxo->init<lv2_memory_container>(lv1_guest_region0_size));

	// The image is entered in real mode and its interrupt vectors live in the first 64 KB, which a
	// GameOS process never has mapped.
	if (!vm::map(0, 0x10000, vm::block_size_4k))
	{
		lv1.error("lv1_load_guest_os(): failed to map the page at address 0");
		return false;
	}

	// The partition's memory from logical partition address 0 is committed whole, the first 64 KB in the block
	// mapped above and the rest in the main area: the image uses all of it, placing its own regions below the
	// top of it before it enables translation
	const auto main_area = vm::reserve_map(vm::main, 0x10000, 0x0fff0000, vm::block_size_64k);

	// The executable segments' pages are marked executable (ppu_register_range) up to the next 64 KB, and the
	// main area is committed as two allocations split there: the emulator releases an allocation only when all
	// its pages carry the same flags
	u32 exec_end = 0x10000;

	for (const auto& prog : elf.progs)
	{
		if (prog.p_type == 0x1u /* LOAD */ && prog.p_memsz && prog.p_flags & 0x1 /* X */)
		{
			exec_end = std::max<u32>(exec_end, utils::align<u32>(static_cast<u32>(prog.p_vaddr + prog.p_memsz), 0x10000));
		}
	}

	if (!vm::falloc(0, 0x10000) || !main_area || !main_area->falloc(0x10000, exec_end - 0x10000) ||
		(exec_end < lv1_guest_region0_size && !main_area->falloc(exec_end, lv1_guest_region0_size - exec_end)))
	{
		lv1.error("lv1_load_guest_os(): failed to commit the partition memory");
		return false;
	}

	// Privileged instructions and the reset vector at address 0 are handled by the interpreter only
	// (the recompiler's analysis refuses an image based at 0), so the guest runs interpreted.
	g_cfg.core.ppu_decoder.set(ppu_decoder_type::_static);

	// The image's SPU programs take interrupts (ps2_emu's "sif" and "timer" ones are driven by them). The
	// emulator's SPU takes them where a branch enables them, at writes of the event channels and of MFC
	// commands, and (spu_thread::get_ch_value) while it waits for SPU_RdInMbox, where the "sif" program spends
	// its time; the decrementer interrupts of the "timer" one need its busy checking, which needs the MFC
	// command queue (spu_thread::mfc_shuffling_used leaves it to the SPEs that need it).
	g_cfg.core.mfc_transfers_shuffling.set(1);

	// The console's RSX flips a buffer at the display's vertical blank, which paces ps2_emu's display loop
	// (0x78f94..0x7907c waits for its flips' label 64): the emulator's other frame limits pace flips on the host's
	// clock at another rate, and that loop then drifts against the video input's signal, capturing a field twice
	// or not at all at each turn (see lv1_video_in). The rate follows the video mode ps2_emu sets through AVB_PARAM
	// (avb_param_to_display). APPROXIMATION: before that, the head runs in the mode the GameOS left, which depends
	// on the system's settings; it is taken as an NTSC one.
	g_cfg.video.frame_limit.set(frame_limit_type::_ps3);
	g_cfg.video.vblank_rate.set(60);
	g_cfg.video.vblank_ntsc.set(true);

	for (const auto& prog : elf.progs)
	{
		lv1.notice("** Segment: p_type=0x%x, p_vaddr=0x%llx, p_filesz=0x%llx, p_memsz=0x%llx, flags=0x%x", prog.p_type, prog.p_vaddr, prog.p_filesz, prog.p_memsz, prog.p_flags);

		if (prog.p_type != 0x1u /* LOAD */ || !prog.p_memsz)
		{
			continue;
		}

		const u32 addr = static_cast<u32>(prog.p_vaddr);
		const u32 size = static_cast<u32>(prog.p_memsz);

		if (prog.bin.size() > size || prog.bin.size() != prog.p_filesz)
		{
			lv1.error("lv1_load_guest_os(): invalid binary size (0x%llx, memsz=0x%x)", prog.bin.size(), size);
			return false;
		}

		std::memcpy(vm::base(addr), prog.bin.data(), prog.bin.size());

		if (prog.p_flags & 0x1 /* X */)
		{
			ppu_register_range(addr, utils::align<u32>(addr + size, 0x10000) - addr);
		}
	}

	// ps2_emu.self (4.93) emulates the PS2's I/O processor in software, with an interpreter core at 0x4aa78..0x4d16c (one function)
	// (its MIPS instruction fetch and dispatch, and the reads of the IOP's RAM) that takes nearly all of its time.
	// The console runs that PPE code natively; here it can be compiled with LLVM as an island the guest's
	// interpreter enters (ppu_compile_supervisor_island). Recognized by the instruction that loads the
	// "bdelay" message's address (0x4ab1c, ld r3,-0x6440(r2)).
	if (g_cfg.ps2_emu.iop_core == ps2_cpu_core_type::recompiler && vm::check_addr(0x4ab1c) && vm::read32(0x4ab1c) == 0xe8629bc0u)
	{
		extern bool ppu_compile_supervisor_island(u32 begin, u32 end);

		if (!ppu_compile_supervisor_island(0x4aa78, 0x4d16c))
		{
			lv1.error("lv1_load_guest_os(): ps2_emu's IOP core could not be compiled; it runs interpreted");
		}
	}

	// The emulator's own global objects (profiler, renderer, input handlers) come up as for any executable;
	// no HLE function table is created for the partition
	void init_fxo_for_exec(utils::serial* ar, bool full);
	init_fxo_for_exec(nullptr, false);

	// The entry point names a 64-bit function descriptor: the address of the system reset vector and a
	// TOC (0x100 and 0 for ps2_emu.elf, whose reset vector sets its own r2 at 0x128).
	const u32 opd = static_cast<u32>(elf.header.e_entry);

	if (!vm::check_addr(opd, vm::page_readable, 16))
	{
		lv1.error("lv1_load_guest_os(): entry descriptor 0x%x is not in the image", opd);
		return false;
	}

	ppu_thread_params p{};
	p.entry.addr = static_cast<u32>(vm::read64(opd));
	p.entry.rtoc = static_cast<u32>(vm::read64(opd + 8));

	lv1.success("Guest operating system %s: reset vector 0x%x", path, p.entry.addr);

	s_guest_print_addr = find_guest_print_routine();

	// A PPE core has two hardware threads and both come out of reset at the same vector: the image
	// tells them apart by CTRL[CT] (0x130) and each waits for the other through low memory (0x2d24 and
	// 0x2d3c), so neither can start without the other.
	u32 thread_ids[2]{};

	for (u32 hw_thread = 0; hw_thread < 2; hw_thread++)
	{
		auto ppu = idm::make_ptr<named_thread<ppu_thread>>(p, hw_thread ? "PPE thread 1" : "PPE thread 0", 0, 1);
		thread_ids[hw_thread] = ppu->id;

		ppu->supervisor = std::make_unique<ppu_supervisor_state>();
		ppu->supervisor->hw_thread = hw_thread;
		ppu->supervisor->msr = guest_reset_msr;
		// The Decrementer the thread enters the partition with: 0. lv1 keeps the Decrementer of each thread of a
		// logical PU as an absolute timebase deadline in the thread's context (+1632 of the area r13 points
		// 0x6f80 into, which 0x2000 switches to the thread's): it saves the timebase plus DEC there when the
		// thread leaves the partition (0x2c6110..0x2c613c) and, when it enters it with no Decrementer interrupt
		// held back (+1830 clear), writes DEC from the deadline less the timebase, 0 for a deadline passed and
		// 0x7fffffff for one further away (0x2c5f04..0x2c5f48). construct_logical_pu (0x2e0df8 -> 0x2e1048 ->
		// 0x2c55c4) builds each thread's context with 0x2c3cf0, which clears the deadline (0x2c3f44) and +1830
		// (0x2c3fc8). Only the contexts lv1 builds for itself at boot get the deadline 0x7fffffff (0x2c429c,
		// from 0x2c75b4). So the guest's threads enter with a deadline passed, and DEC goes negative, raising a
		// Decrementer exception, at the timebase's next tick.
		ppu->supervisor->dec_value = 0;
		ppu->supervisor->dec_timebase = lv1_timebase();
		ppu->supervisor->print_addr = s_guest_print_addr;

		// The page the thread's accesses to device registers go through (see ppu_supervisor_state)
		ppu->supervisor->mmio_scratch = vm::alloc(0x10000, vm::main);

		if (!ppu->supervisor->mmio_scratch)
		{
			lv1.error("lv1_load_guest_os(): failed to allocate the device access page");
			return false;
		}

		// GPR contents after a reset are undefined; the image sets r1 and r2 before using them
		ppu->gpr[1] = 0;

		if (hw_thread == 0)
		{
			ppu->cmd_push({ppu_cmd::initialize, 0});
		}

		ppu->cmd_push({ppu_cmd::entry_call, 0});
	}

	lv1_register_guest_threads(thread_ids[0], thread_ids[1]);
	return true;
}
