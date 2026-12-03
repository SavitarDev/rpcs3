#include "stdafx.h"
#include "ps2_bridge.h"
#include "lv1.h"
#include "ps2_chip_interface.h"

#include "Emu/IdManager.h"
#include "Emu/system_config.h"
#include "Utilities/mutex.h"

#ifdef _WIN32
#include <Windows.h>
#endif

#include <array>

LOG_CHANNEL(ps2_bridge);
LOG_CHANNEL(ps2_chip_log, "ps2_chip");

namespace
{
	// BAR0 offsets (see ps2_bridge.h). Registers below 0x100 are the bridge's own, which ps2_emu's PPE code
	// stores as big-endian words; the ones from 0x200 mirror IOP registers and are little-endian.
	enum : u32
	{
		reg_control = 0x000, // the "sif" program stores byte 0 = 1, then waits for bit 1 of byte 0
		reg_iop_ram_base = 0x010, // bus address of the IOP's RAM
		reg_iop_ram_mask = 0x014,
		reg_rom_base = 0x020, // bus address of the boot ROM
		reg_rom_mask = 0x024,
		reg_notify = 0x080, // four entries of 16 bytes: bus address, word to store, a word not understood, 0x80
		reg_iop_dmac1 = 0x200, // 0x1f801080..0x1f8010ff
		reg_iop_dmac2 = 0x280, // 0x1f801500..0x1f80157f
		reg_sif = 0x300, // 0x1d000000..0x1d00007f
		reg_iop_end = 0x380,

		// ICFG, 0x1f801450..0x1f80145f: ps2_emu registers that IOP range at 0x6718 with handlers (0x66a8, 0x66e0)
		// that take 0x1f801090 off the address, which puts it at 0x3c0
		reg_icfg = 0x3c0,
		reg_icfg_end = 0x3d0,
	};

	// The EE+GS core, a shared library built apart (ps2_chip_interface.h)
	struct ps2_chip_core
	{
		decltype(&ps2_chip_interface_version) interface_version = nullptr;
		decltype(&ps2_chip_create) create = nullptr;
		decltype(&ps2_chip_destroy) destroy = nullptr;
		decltype(&ps2_chip_reset) reset = nullptr;
		decltype(&ps2_chip_iop_register_written) iop_written = nullptr;
		decltype(&ps2_chip_iop_register_read) iop_read = nullptr;

		ps2_chip* chip = nullptr;
		bool load_failed = false;
	};

	struct ps2_bridge_state
	{
		shared_mutex mutex;

		// The registers as the bus holds them
		std::array<u8, 0x1000> regs{};

		ps2_chip_core core;

		ps2_bridge_state() = default;
		ps2_bridge_state(const ps2_bridge_state&) = delete;
		ps2_bridge_state& operator=(const ps2_bridge_state&) = delete;

		// The EE runs on a thread of the core's own, which has to stop before the emulator's memory goes away
		~ps2_bridge_state()
		{
			if (core.chip && core.destroy)
			{
				core.destroy(core.chip);
			}
		}
	};

	u32 read_be(const ps2_bridge_state& bridge, u32 offset)
	{
		return read_from_ptr_unsafe<be_t<u32>>(bridge.regs.data(), offset);
	}

	// The IOP register a bridge offset from 0x200 stands for. ps2_emu's IOP drives the SIF's DMA through the
	// block at 0x280 laid out as a DMA controller: channel 2 (0x2a0) is SIF0 and channel 3 (0x2b0) SIF1, with
	// DPCR at 0x2f0 and DICR at 0x2f4, which are channels 9 and 10 of the IOP's second DMA controller
	// (0x1f801500) with DPCR2 and DICR2. The block at 0x200 has the same layout, with DPCR and DICR at 0x270 and
	// 0x274: the IOP's first DMA controller (0x1f801080).
	u32 iop_address(u32 offset)
	{
		if (offset < reg_iop_dmac2)
		{
			return 0x1f801080 + (offset - reg_iop_dmac1);
		}

		if (offset < reg_sif)
		{
			return 0x1f801500 + (offset - reg_iop_dmac2);
		}

		if (offset >= reg_icfg)
		{
			return 0x1f801450 + (offset - reg_icfg);
		}

		return 0x1d000000 + (offset - reg_sif);
	}

	// An interrupt the EE side gives the IOP: the bridge stores the entry's word at the entry's bus address (an
	// SPE's signal notification register, where ps2_emu's "sif" SPU program takes it). The words ps2_emu
	// programs are the IOP's I_STAT bits (8 DMA, 2 SBUS, 1 and 0x800 the vertical blank's start and end), so an
	// entry is taken when its word has a bit of the interrupt.
	void core_iop_interrupt(void*, u32 i_stat_bits)
	{
		auto& bridge = g_fxo->get<ps2_bridge_state>();

		for (u32 entry = reg_notify; entry < reg_notify + 0x40; entry += 0x10)
		{
			const u32 bus_addr = read_be(bridge, entry);
			const u32 word = read_be(bridge, entry + 4);

			if (bus_addr && word & i_stat_bits && !lv1_ps2_bridge_dma_store_register(bus_addr, word))
			{
				ps2_bridge.error("interrupt 0x%x: the store to bus address 0x%x reached no register", i_stat_bits, bus_addr);
			}
		}
	}

	void core_log(void*, int level, const char* message)
	{
		switch (level)
		{
		case 0: ps2_chip_log.trace("%s", message); break;
		case 1: ps2_chip_log.notice("%s", message); break;
		case 2: ps2_chip_log.warning("%s", message); break;
		default: ps2_chip_log.error("%s", message); break;
		}
	}

	// The GS's video signal goes to the RSX's video input, as on the console
	void core_field(void*, const u32* pixels, u32 width, u32 lines, u32 pitch, u32 x0, u32 y0, u32 background, u32 field, u32 standard, u32 interlaced)
	{
		lv1_video_in_field(pixels, width, lines, pitch, x0, y0, background, field, standard, interlaced);
	}

	// Load the core next to the emulator and create the EE+GS on the memory the bridge reaches
	bool core_create(ps2_bridge_state& bridge)
	{
		auto& core = bridge.core;

		if (core.chip)
		{
			return true;
		}

		if (core.load_failed)
		{
			return false;
		}

#ifdef _WIN32
		const HMODULE library = LoadLibraryW(L"ps2_chip.dll");

		if (!library)
		{
			ps2_bridge.error("ps2_chip.dll could not be loaded (error %u): the PS2 bridge has no EE+GS behind it", GetLastError());
			core.load_failed = true;
			return false;
		}

		const auto get = [&](auto& fn, const char* name)
		{
			fn = reinterpret_cast<std::remove_reference_t<decltype(fn)>>(GetProcAddress(library, name));
			return fn != nullptr;
		};

		if (!get(core.interface_version, "ps2_chip_interface_version") || !get(core.create, "ps2_chip_create") || !get(core.destroy, "ps2_chip_destroy") || !get(core.reset, "ps2_chip_reset") ||
			!get(core.iop_written, "ps2_chip_iop_register_written") || !get(core.iop_read, "ps2_chip_iop_register_read") || core.interface_version() != PS2_CHIP_INTERFACE_VERSION)
		{
			ps2_bridge.error("ps2_chip.dll does not have interface version %u", +PS2_CHIP_INTERFACE_VERSION);
			core.load_failed = true;
			return false;
		}
#else
		// Loading the core is only written for Windows so far
		ps2_bridge.error("No EE+GS core can be loaded on this platform: the PS2 bridge has nothing behind it");
		core.load_failed = true;
		return false;
#endif

		// The IOP's RAM (2 MB) and the boot ROM (4 MB) through the bridge's DMA windows
		ps2_chip_host host{};
		host.iop_ram = lv1_ps2_bridge_dma(read_be(bridge, reg_iop_ram_base), 0x200000);
		host.rom = lv1_ps2_bridge_dma(read_be(bridge, reg_rom_base), 0x400000);
		host.iop_interrupt = core_iop_interrupt;
		host.log = core_log;
		host.field = core_field;
		host.ee_core = g_cfg.ps2_emu.ee_core == ps2_cpu_core_type::recompiler ? 1 : 0;
		host.vu0_core = g_cfg.ps2_emu.vu0_core == ps2_cpu_core_type::recompiler ? 1 : 0;
		host.vu1_core = g_cfg.ps2_emu.vu1_core == ps2_cpu_core_type::recompiler ? 1 : 0;

		if (!host.iop_ram || !host.rom)
		{
			ps2_bridge.error("the bridge's DMA windows (IOP RAM 0x%x, ROM 0x%x) do not reach memory", read_be(bridge, reg_iop_ram_base), read_be(bridge, reg_rom_base));
			core.load_failed = true;
			return false;
		}

		core.chip = core.create(&host);

		if (!core.chip)
		{
			ps2_bridge.error("ps2_chip_create() failed");
			core.load_failed = true;
			return false;
		}

		ps2_bridge.success("EE+GS core created (IOP RAM at %p, ROM at %p)", host.iop_ram, host.rom);
		return true;
	}
}

void ps2_bridge_access(u32 offset, u8* data, u32 size, bool store)
{
	auto& bridge = g_fxo->get<ps2_bridge_state>();
	std::lock_guard lock(bridge.mutex);

	if (offset + u64{size} > bridge.regs.size())
	{
		fmt::throw_exception("PS2 bridge: access to 0x%x (0x%x bytes, %s) past the registers followed", offset, size, store ? "store" : "load");
	}

	// The IOP's registers the bridge carries: the EE+GS core holds them
	if (((offset >= reg_iop_dmac1 && offset < reg_iop_end) || (offset >= reg_icfg && offset < reg_icfg_end)) && bridge.core.chip)
	{
		if (size % 4 || offset % 4)
		{
			fmt::throw_exception("PS2 bridge: access to IOP register 0x%08x with 0x%x bytes (%s) is not implemented", iop_address(offset), size, store ? "store" : "load");
		}

		for (u32 i = 0; i < size; i += 4)
		{
			const u32 iop_addr = iop_address(offset + i);

			if (store)
			{
				const u32 value = read_from_ptr_unsafe<le_t<u32>>(data, i);
				ps2_bridge.trace("IOP register 0x%08x <- 0x%08x", iop_addr, value);
				bridge.core.iop_written(bridge.core.chip, iop_addr, value);
			}
			else
			{
				const u32 value = bridge.core.iop_read(bridge.core.chip, iop_addr);
				ps2_bridge.trace("IOP register 0x%08x -> 0x%08x", iop_addr, value);
				write_to_ptr_unsafe<le_t<u32>>(data, i, value);
			}
		}

		return;
	}

	if (store)
	{
		std::memcpy(bridge.regs.data() + offset, data, size);
		ps2_bridge.trace("store 0x%03x, 0x%x bytes", offset, size);

		// Enabling the bridge (byte 0 of the control register) resets the EE, which starts at its boot ROM.
		// ps2_emu enables it once it has put the BIOS in the ROM window (EMU_START).
		if (offset == reg_control && data[0] & 1 && core_create(bridge))
		{
			bridge.core.reset(bridge.core.chip);
		}

		return;
	}

	// PROOF OF CONCEPT: the bridge reports itself ready as soon as it is enabled. The "sif" program stores
	// byte 0 = 1 and waits for 0x02000000 of the big-endian word, bit 1 of byte 0 (0x2b8..0x324); what the bit
	// waits for on the console has not been determined.
	if (bridge.regs[reg_control] & 1)
	{
		bridge.regs[reg_control] |= 2;
	}

	std::memcpy(data, bridge.regs.data() + offset, size);
	ps2_bridge.trace("load 0x%03x, 0x%x bytes", offset, size);
}
