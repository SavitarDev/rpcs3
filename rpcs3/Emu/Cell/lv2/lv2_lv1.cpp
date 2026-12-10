#include "stdafx.h"
#include "lv2_lv1.h"

#include "Emu/Cell/lv1/lv1.h"
#include "Emu/IdManager.h"
#include "Emu/Memory/vm.h"
#include "Emu/System.h"
#include "Emu/Cell/ErrorCodes.h"
#include "Emu/Cell/lv2/sys_event.h"
#include "Emu/Cell/lv2/sys_io.h"
#include "Utilities/Thread.h"
#include "Utilities/mutex.h"
#include "util/asm.hpp"

#include <bit>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <deque>
#include <future>
#include <functional>
#include <optional>
#include <span>

LOG_CHANNEL(lv2_lv1);

namespace
{
	// lv1's hypervisor calls lv2 4.93 makes here, by number (Linux's arch/powerpc/include/asm/lv1call.h names them)
	enum : u64
	{
		hv_allocate_memory = 0,
		hv_configure_irq_state_bitmap = 11,
		hv_connect_irq_plug_ext = 12,
		hv_disconnect_irq_plug_ext = 17,
		hv_construct_event_receive_port = 18,
		hv_end_of_interrupt_ext = 30,
		hv_did_update_interrupt_mask = 31,
		hv_get_logical_ppe_id = 69,
		hv_read_repository_node = 91,
		hv_read_virtual_uart = 162,
		hv_write_virtual_uart = 163,
		hv_set_virtual_uart_param = 164,
		hv_get_virtual_uart_param = 165,
		hv_configure_virtual_uart_irq = 166,
		hv_open_device = 170,
		hv_allocate_device_dma_region = 174,
		hv_free_device_dma_region = 175,
		hv_map_device_dma_region = 176,
		hv_unmap_device_dma_region = 177,
		hv_connect_interrupt_event_receive_port = 197,
		hv_storage_read = 245,
		hv_storage_write = 246,
		hv_storage_send_device_command = 248,
		hv_storage_get_async_status = 249,
	};

	// A plug's handler: a kernel interrupt thread woken through signals (lv2 4.93's interrupt thread objects,
	// 0x13e1c / 0x13ec8 / 0x13d2c), or a handler lv2 runs in the External exception itself and ends at once
	// (0x8c90..0x8cb0, then 0x8d68..0x8d9c)
	struct plug_entry
	{
		u64 outlet = umax;
		std::function<void()> handler;
		bool in_exception = false;
		atomic_t<u32> signals{0};
	};

	struct interrupt_thread_context
	{
		u32 cpu;
		u32 plug;
		std::shared_ptr<plug_entry> entry;

		void operator()();
	};

	struct external_context
	{
		u32 cpu;

		void operator()();
	};

	// lv2 4.93's interrupt core (0x7b50..0x9200): per PPE thread, the state bitmap lv1 keeps the plugs' status in
	// and lv2 writes their mask to (Linux's struct ps3_bmp: 256 status bits, then 256 mask bits, plug n at bit
	// 63 - n % 64 of word n / 64), the plugs lv2 took (+224 of the per-CPU block, taken lowest first by 0x7ab4)
	// and the plugs in service, masked until their interrupt thread ends the interrupt (+288).
	struct lv2_lv1_interrupt_core
	{
		struct cpu_state
		{
			u64 ppe_id = umax;
			u64 thread_id = 0;
			u32 bitmap = 0; // the emulator address of the state bitmap
			std::array<u64, 4> taken{};
			std::array<u64, 4> in_service{};
			std::array<std::shared_ptr<plug_entry>, 256> plugs{};
			std::array<std::unique_ptr<named_thread<interrupt_thread_context>>, 256> threads{};
			std::unique_ptr<named_thread<external_context>> external;
		};

		shared_mutex mutex;
		cpu_state cpus[2]{};
		bool booted = false;

		// The region of lv2's kernel memory taken from lv1 at boot, and how much of it is given out
		u64 kernel_lpar = 0;
		u64 kernel_used = 0;

		lv2_lv1_interrupt_core() = default;
		~lv2_lv1_interrupt_core();

		void boot();

		void boot_cpu(u32 cpu, u64 bitmap_lpar);
		s64 connect(u32 cpu, u64 outlet, std::shared_ptr<plug_entry> entry, u32& plug);
		void update_mask(cpu_state& c);
	};

	u64 hcall(u64 code, std::initializer_list<u64> args, u64* out = nullptr)
	{
		const auto r = lv1_gameos_hypercall(code, args);

		if (out)
		{
			*out = r[1];
		}

		return r[0];
	}

	be_t<u64>& bitmap_word(const lv2_lv1_interrupt_core::cpu_state& c, u32 index)
	{
		return *vm::get_super_ptr<be_t<u64>>(c.bitmap + index * 8);
	}

	// lv2 4.93 0x7e94: the mask the thread gets is the plugs lv2 took that are not in service; lv2 writes it into
	// the bitmap and tells lv1 with lv1_did_update_interrupt_mask when a word changed (0x7fec, 0x807c, 0x8e54).
	// lv2's levels (+192 of the per-CPU block, which mask everything at level 0 and choose per-level masks above
	// it) belong to kernel code RPCS3's lv2 does not run: the threads here take interrupts at any time.
	void lv2_lv1_interrupt_core::update_mask(cpu_state& c)
	{
		bool changed = false;

		for (u32 i = 0; i < 4; i++)
		{
			u64 wanted = 0;

			for (u64 bits = c.taken[i]; bits; bits &= bits - 1)
			{
				const u32 plug = i * 64 + 63 - std::countr_zero(bits);

				if (c.plugs[plug])
				{
					wanted |= u64{1} << (63 - plug % 64);
				}
			}

			wanted &= ~c.in_service[i];

			auto& word = bitmap_word(c, 4 + i);

			if (word != wanted)
			{
				word = wanted;
				changed = true;
			}
		}

		if (changed)
		{
			if (const u64 status = hcall(hv_did_update_interrupt_mask, {c.ppe_id, c.thread_id}))
			{
				fmt::throw_exception("lv1_did_update_interrupt_mask(0x%x, %u) failed (0x%x)", c.ppe_id, c.thread_id, status);
			}
		}
	}

	// lv2 4.93 0x7d28, run by each PPE thread when lv2 starts it: lv1_get_logical_ppe_id, the thread from CTRL's
	// thread bits, lv1_configure_irq_state_bitmap with the per-CPU block's bitmap (+448, its logical partition
	// address from 0x77760), then an event receive port connected to a plug of the thread for lv2's calls between
	// the PPE threads (0x8728, then 0x865c with priority 2)
	void lv2_lv1_interrupt_core::boot_cpu(u32 cpu, u64 bitmap_lpar)
	{
		auto& c = cpus[cpu];

		if (const u64 status = hcall(hv_get_logical_ppe_id, {}, &c.ppe_id))
		{
			fmt::throw_exception("lv1_get_logical_ppe_id() failed (0x%x)", status);
		}

		c.thread_id = cpu;

		// lv2 reaches the block through its own page table; RPCS3's lv2 has the emulator's memory map instead, which
		// is where lv1 placed the region
		c.bitmap = ensure(lv1_memory_address(bitmap_lpar)).value();
		std::memset(vm::base(c.bitmap), 0, 64);

		if (const u64 status = hcall(hv_configure_irq_state_bitmap, {c.ppe_id, c.thread_id, bitmap_lpar}))
		{
			fmt::throw_exception("lv1_configure_irq_state_bitmap(0x%x, %u, 0x%x) failed (0x%x)", c.ppe_id, c.thread_id, bitmap_lpar, status);
		}

		c.external = std::make_unique<named_thread<external_context>>(fmt::format("lv2 External %u", cpu), external_context{cpu});

		u64 port = 0;

		if (const u64 status = hcall(hv_construct_event_receive_port, {}, &port))
		{
			fmt::throw_exception("lv1_construct_event_receive_port() failed (0x%x)", status);
		}

		// The port's handler serves lv2's requests from the other PPE thread (lv1_send_event_locally), which RPCS3's
		// lv2 never makes: nothing raises it
		auto entry = std::make_shared<plug_entry>();
		entry->in_exception = true;
		entry->handler = [cpu]()
		{
			lv2_lv1.error("The event port of PPE thread %u between lv2's PPE threads was raised", cpu);
		};

		u32 plug = 0;

		if (const s64 status = connect(cpu, port, std::move(entry), plug))
		{
			fmt::throw_exception("lv2: connecting the event port of PPE thread %u failed (0x%x)", cpu, status);
		}
	}

	// lv2 4.93 0x8728: the lowest plug of the thread not taken (0x7ab4), connected with lv1_connect_irq_plug_ext
	s64 lv2_lv1_interrupt_core::connect(u32 cpu, u64 outlet, std::shared_ptr<plug_entry> entry, u32& plug)
	{
		auto& c = cpus[cpu];

		plug = umax;

		for (u32 i = 0; i < 4 && plug == umax; i++)
		{
			if (~c.taken[i])
			{
				const u32 bit = std::countl_zero(~c.taken[i]);
				c.taken[i] |= u64{1} << (63 - bit);
				plug = i * 64 + bit;
			}
		}

		if (plug == umax)
		{
			return -1;
		}

		if (const u64 status = hcall(hv_connect_irq_plug_ext, {c.ppe_id, c.thread_id, plug, outlet, 0}))
		{
			c.taken[plug / 64] &= ~(u64{1} << (63 - plug % 64));
			return static_cast<s64>(status);
		}

		entry->outlet = outlet;
		c.plugs[plug] = entry;

		if (!entry->in_exception)
		{
			c.threads[plug] = std::make_unique<named_thread<interrupt_thread_context>>(fmt::format("lv2 interrupt %u.%u", cpu, plug), interrupt_thread_context{cpu, plug, entry});
		}

		update_mask(c);
		return 0;
	}

	void lv2_lv1_interrupt_core::boot()
	{
		std::lock_guard lock(mutex);

		// lv2 keeps the per-CPU blocks in its kernel memory, which it takes from lv1_allocate_memory (0x2653c0,
		// 0x26541c). RPCS3's lv2 keeps its other kernel data in host memory: this region holds the two bitmaps.
		u64 lpar = 0;

		if (const u64 status = hcall(hv_allocate_memory, {0x10000, 16, 0, 0}, &lpar))
		{
			fmt::throw_exception("lv1_allocate_memory() for lv2's kernel data failed (0x%x)", status);
		}

		kernel_lpar = lpar;
		kernel_used = 128;

		boot_cpu(0, lpar);
		boot_cpu(1, lpar + 64);
		booted = true;

		lv2_lv1.success("Interrupts on lv1: logical PU 0x%x, state bitmaps at 0x%x", cpus[0].ppe_id, lpar);
	}

	lv2_lv1_interrupt_core::~lv2_lv1_interrupt_core()
	{
		// The threads stop before the core goes
		for (auto& c : cpus)
		{
			c.external.reset();

			for (auto& thread : c.threads)
			{
				thread.reset();
			}
		}
	}

	// lv2 4.93's External exception (0x8b68..0x8e54): the plugs both raised and unmasked, lowest first; a plug with an
	// interrupt thread goes in service and its thread is woken (0x7de24), a plug served in the exception is handled
	// and ended at once (lv1_end_of_interrupt_ext, 0x8d9c); then the mask without the plugs in service.
	void external_context::operator()()
	{
		auto& line = lv1_gameos_external_line(cpu);

		while (thread_ctrl::state() != thread_state::aborting)
		{
			if (!line)
			{
				thread_ctrl::wait_on(line, 0);
				continue;
			}

			auto& core = g_fxo->get<lv2_lv1_interrupt_core>();
			std::unique_lock lock(core.mutex);
			auto& c = core.cpus[cpu];

			bool served = false;

			for (u32 i = 0; i < 4; i++)
			{
				const u64 pending = bitmap_word(c, i) & bitmap_word(c, 4 + i);

				for (u64 bits = pending; bits; bits &= bits - 1)
				{
					const u32 plug = i * 64 + 63 - std::countr_zero(bits);
					const auto& entry = c.plugs[plug];

					if (!entry)
					{
						continue;
					}

					served = true;

					if (entry->in_exception)
					{
						entry->handler();

						if (const u64 status = hcall(hv_end_of_interrupt_ext, {c.ppe_id, c.thread_id, plug}))
						{
							fmt::throw_exception("lv1_end_of_interrupt_ext(0x%x, %u, %u) failed (0x%x)", c.ppe_id, c.thread_id, plug, status);
						}

						continue;
					}

					c.in_service[i] |= u64{1} << (63 - plug % 64);
					entry->signals++;
					entry->signals.notify_one();
				}
			}

			core.update_mask(c);
			lock.unlock();

			if (!served)
			{
				// The condition stands for plugs lv2 has no handler for: nothing to do until it changes
				lv2_lv1.error("PPE thread %u: External interrupt with no plug to serve", cpu);
				thread_ctrl::wait_on(line, 1);
			}
		}
	}

	// A kernel interrupt thread (lv2 4.93 0x13d2c's loop): the handler, then 0x8098: lv1_end_of_interrupt_ext, the
	// plug out of service and the mask again
	void interrupt_thread_context::operator()()
	{
		while (thread_ctrl::state() != thread_state::aborting)
		{
			if (!entry->signals.try_dec(0))
			{
				thread_ctrl::wait_on(entry->signals, 0);
				continue;
			}

			entry->handler();

			auto& core = g_fxo->get<lv2_lv1_interrupt_core>();
			std::lock_guard lock(core.mutex);
			auto& c = core.cpus[cpu];

			if (const u64 status = hcall(hv_end_of_interrupt_ext, {c.ppe_id, c.thread_id, plug}))
			{
				fmt::throw_exception("lv1_end_of_interrupt_ext(0x%x, %u, %u) failed (0x%x)", c.ppe_id, c.thread_id, plug, status);
			}

			c.in_service[plug / 64] &= ~(u64{1} << (63 - plug % 64));
			core.update_mask(c);
		}
	}
}

s64 lv2_lv1_connect_interrupt_thread(u64 outlet, std::string name, std::function<void()> handler, u32& plug)
{
	auto& core = g_fxo->get<lv2_lv1_interrupt_core>();
	std::lock_guard lock(core.mutex);
	ensure(core.booted);

	auto entry = std::make_shared<plug_entry>();
	entry->handler = std::move(handler);

	// The plug is one of the PPE thread the attaching kernel thread runs on (0x8728 with no thread given takes the
	// current CPU's block, SPRG0). APPROXIMATION (lv1.md, "Approximations"): RPCS3's lv2 does not place its kernel
	// threads on a PPE thread; the plugs are PPE thread 0's.
	const s64 status = core.connect(0, outlet, std::move(entry), plug);

	if (status == 0)
	{
		lv2_lv1.notice("%s: outlet 0x%x on plug %u", name, outlet, plug);
	}

	return status;
}

s64 lv2_lv1_disconnect_interrupt_thread(u32 plug)
{
	auto& core = g_fxo->get<lv2_lv1_interrupt_core>();
	std::unique_lock lock(core.mutex);
	auto& c = core.cpus[0];

	ensure(plug < 256 && c.plugs[plug] && !c.plugs[plug]->in_exception);

	// The thread stops first; it takes the core's lock to end an interrupt
	auto thread = std::move(c.threads[plug]);
	lock.unlock();
	thread.reset();
	lock.lock();

	const u64 status = hcall(hv_disconnect_irq_plug_ext, {c.ppe_id, c.thread_id, plug});

	if (status == 0)
	{
		c.plugs[plug].reset();
		c.taken[plug / 64] &= ~(u64{1} << (63 - plug % 64));
		c.in_service[plug / 64] &= ~(u64{1} << (63 - plug % 64));
		core.update_mask(c);
	}

	return static_cast<s64>(status);
}

namespace
{
	constexpr u64 kernel_region_size = 0x10000;

	// Memory of lv2's kernel for buffers lv1 reads or writes: lv2 takes it from its heap, whose pages are partition
	// memory lv1_allocate_memory gave (0x64824, then 0x7014c for the logical partition address). Here it comes
	// from the region the interrupt core took at boot, never given back.
	u64 kernel_alloc(u64 size)
	{
		auto& core = g_fxo->get<lv2_lv1_interrupt_core>();
		std::lock_guard lock(core.mutex);

		const u64 offset = utils::align<u64>(core.kernel_used, 128);

		if (offset + size > kernel_region_size)
		{
			fmt::throw_exception("lv2: the 0x%x bytes of kernel memory taken from lv1 are used up", kernel_region_size);
		}

		core.kernel_used = offset + size;
		return core.kernel_lpar + offset;
	}

	template <typename T = u8>
	T* kernel_ptr(u64 lpar)
	{
		return vm::get_super_ptr<T>(ensure(lv1_memory_address(lpar)).value());
	}

	// lv2's kernel pages for io buffers. lv2 4.93 takes them from its page allocator (0x60394), whose memory is the
	// partition's, and maps them into the process (0x60530). APPROXIMATION (lv1.md, "The GameOS on lv1"): RPCS3's
	// processes have no partition address for their own memory, so the pages come from regions of at least 1 MB
	// taken from lv1_allocate_memory with 64 KB pages, given out 64 KB at a time and kept for later buffers when they
	// come back; the process sees them where lv1 put them (vm::main) instead of at an address lv2 maps them to.
	struct lv2_io_page_pool
	{
		struct region
		{
			u64 lpar = 0;
			u64 size = 0;
			std::map<u64, u64> free; // offset -> size
		};

		std::mutex mutex;
		std::vector<region> regions;
	};

	// lv2 4.93's lv1 interrupt object of type 2 (0x96320 -> 0x963f4): an event receive port the device's interrupt
	// is connected to (lv1_construct_event_receive_port, lv1_connect_interrupt_event_receive_port with irq 0), then
	// a kernel interrupt thread on it (0x9655c)
	u32 attach_storage_interrupt(u64 bus, u64 dev, std::string name, std::function<void()> handler)
	{
		u64 port = 0;

		if (const u64 status = hcall(hv_construct_event_receive_port, {}, &port))
		{
			fmt::throw_exception("%s: lv1_construct_event_receive_port() failed (0x%x)", name, status);
		}

		if (const u64 status = hcall(hv_connect_interrupt_event_receive_port, {bus, dev, port, 0}))
		{
			fmt::throw_exception("%s: lv1_connect_interrupt_event_receive_port(%u, %d, 0x%x, 0) failed (0x%x)", name, bus, static_cast<s64>(dev), port, status);
		}

		u32 plug = 0;

		if (const s64 status = lv2_lv1_connect_interrupt_thread(port, name, std::move(handler), plug))
		{
			fmt::throw_exception("%s: attaching the interrupt thread failed (0x%x)", name, status);
		}

		return plug;
	}

	// What lv2 reads from the repository about a storage device (iosys::storage::lv1_device_info, 264 bytes: the
	// bus and device the event named at +0 and +8, then what 0xa8950 reads)
	struct lv1_device_info
	{
		u64 bus = 0;
		u64 dev = 0;
		u64 type = 0; // +16
		u64 port = 0; // +24
		u64 meddling = 0; // +32
		u64 hosttype = 0; // +40
		u64 blk_size = 0; // +48
		u64 n_blocks = 0; // +56
		u64 n_regs = 0; // +64
		std::array<u64, 8> region_start{}; // +72
		std::array<u64, 8> region_size{}; // +136
		std::array<u64, 8> region_crypto{}; // +200
	};

	// A node of the platform management partition's repository (lpar 1), as lv2 reads it (0x95a50 -> 0x922c4):
	// "bus" with the bus id, "dev" with the device's index, then a name with an index and a fourth key
	std::optional<u64> read_storage_node(u64 bus, u64 index, std::string_view name, u64 name_index = 0, std::string_view field = {})
	{
		const auto key = [](std::string_view text)
		{
			u64 value = 0;

			for (usz i = 0; i < 8; i++)
			{
				value = value << 8 | (i < text.size() ? static_cast<u8>(text[i]) : 0);
			}

			return value;
		};

		const auto r = lv1_gameos_hypercall(hv_read_repository_node, {1, (key("bus") >> 32) + bus, key("dev") + index, key(name) + name_index, field.empty() ? 0 : key(field)});

		if (r[0])
		{
			return std::nullopt;
		}

		return r[1];
	}

	// lv2 4.93 0xa8950(bus, 10, info): the device's index on the bus, the first of 10 whose dev<i>.id is the device the
	// event named (any device for -2, 0x95f9c), then its nodes (a node that cannot be read leaves its field 0) and the
	// first eight of its regions. Without the device, 0x80010006.
	s32 read_device_info(lv1_device_info& info)
	{
		u64 index = umax;

		for (u64 i = 0; i < 10; i++)
		{
			if (const auto id = read_storage_node(info.bus, i, "id"); id && (*id == info.dev || info.dev == u64{umax} - 1))
			{
				index = i;
				break;
			}
		}

		if (index == umax)
		{
			return static_cast<s32>(0x80010006);
		}

		const auto get = [&](std::string_view name, u64 name_index = 0, std::string_view field = {})
		{
			return read_storage_node(info.bus, index, name, name_index, field).value_or(0);
		};

		info.blk_size = get("blk_size");
		info.type = get("type");
		info.port = get("port");
		info.meddling = get("meddling");
		info.n_blocks = get("n_blocks");
		info.n_regs = get("n_regs");
		info.hosttype = get("hosttype");

		for (u64 k = 0; k < info.n_regs; k++)
		{
			const u64 size = get("region", k, "size");
			const u64 start = get("region", k, "start");
			const u64 crypto = get("region", k, "crypto");

			if (k < 8)
			{
				info.region_start[k] = start;
				info.region_size[k] = size;
				info.region_crypto[k] = crypto;
			}
		}

		return 0;
	}

	// iosys::storage::lv1_wrapper (3520 bytes; vtable 0x355f90): one storage device as lv2 holds it open on lv1
	struct lv1_wrapper
	{
		// A request sent to the device, kept until its tag comes back (the list at +3312; type at +56)
		struct request
		{
			u32 type = 0;
			u64 cmd_lpar = 0; // the command block at +128 of the request object
			u64 data_lpar = 0; // its data at +112

			// Type 0 (0xacf40): the handle whose async command it is and the command's tag, from the manager's
			// request at +64
			std::shared_ptr<lv2_storage_medium_port> handle;
			u64 user_tag = 0;

			// What 0xab2d0 sent, as the addresses lv2 has them (+72 the command block, +80 its size, +88 the data,
			// +96 its size)
			u64 cmd_addr = 0;
			u64 cmd_size = 0;
			u64 data_addr = 0;
			u64 data_size = 0;
		};

		// Pages given to the device for its DMA (0xaa3fc, vtable +48): a table at +3408 under the lock at +3488, by
		// the pages' address, of the I/O address lv1 gave them, their size and their page size (0xa967c)
		struct io_mapping
		{
			u64 dma = 0;
			u64 size = 0;
			u64 page_size = 0;
		};

		std::mutex io_mutex; // +3488
		std::map<u64, io_mapping> io_mappings;

		lv1_device_info info;
		std::mutex mutex; // +3392
		std::map<u64, request> outstanding;
		std::vector<request> pool; // request objects given back (+192)
		bool poll_pending = false; // +3512
		u32 medium_state = 0; // +3516
		u32 profile = 0xffff; // +3508, the medium's profile as command 0x11 last gave it
		u8 flag_3513 = 1; // +3513 (cleared when the capacity is read; its reader, 0xab948, not followed)
		u32 plug = umax;

		// +136: the medium polling interval in microseconds that sys_storage_set_medium_polling_interval gave the
		// device (request 7, 0x284ef0). lv2's poller (*0x479b10, 0x27a6c8) polls the wrappers registered with it at
		// the smallest of their intervals (0x279d18); a wrapper registers when region 0's record has +56 set
		// (0x286d44), which no device of the model has (the BD drive's meddling is 1), so nothing reads it.
		atomic_t<u32> poll_interval = 0;

		// The device's worker (+192, 0x28484c: at most one manager request under way, +84) and the requests its
		// scheduler holds (0x282be4: a fifo_disk_scheduler, or a 408-byte elevator when region 0's record has +60
		// set). A manager request that carries no sectors (+232 0: the commands of the handles, the polling
		// interval) goes on the scheduler's own list (+48, 0x27ab40), which the worker takes first and in the order
		// it came (0x27aacc); the elevator only holds reads and writes, which no request of the model is. An entry is
		// the request's dispatch (0x284cd0) and the handle it is for.
		struct scheduled_request
		{
			std::function<void()> dispatch;
			const lv2_storage_medium_port* handle = nullptr;
		};

		std::mutex worker_mutex; // +88 of the worker
		std::deque<scheduled_request> scheduled;
		u32 under_way = 0; // +80 of the worker

		// Registration with the storage manager (0x286a94): the manager's object for the device (+64), its kind (+72)
		// and the device id the manager gave it
		bool registered = false;
		u64 kind = 0;
		u64 device_id = 0;

		// One record of 64 bytes per region at +160, each under its lock (+8), as 0xa8e1c fills them when the device is
		// opened (from the repository's info: +40 its type, +48 blk_size, the regions' start, size and crypto):
		// +16 size, +24 start, +32 block size, +36 a class by type (0: 4, 14 and 0xfe: 3, 0xff: 2, 5: 9), +40 and +44
		// 0, +48 1024, +52 (types 0, 14, 0xfe), +53 and +55 (type 5), +56 (type 5 with meddling bit 0 clear), +60
		// (types 0 and 5), +61 (every type but 5), +62 1, +63 the region's crypto != 0, +54 and +57..+59 0. Another type
		// stops lv2 there (0xa8fec). The medium's changes write region 0's record (the device's): +16 sectors, +32
		// block size, +40 profile, +61 identified.
		struct region_record
		{
			u64 sectors = 0; // +16
			u64 start = 0; // +24
			u32 block_size = 0; // +32
			u32 cls = 0; // +36
			u32 profile = 0; // +40
			u8 b52 = 0, b53 = 0, b54 = 0, b55 = 0, b56 = 0, b57 = 0, b58 = 0, b59 = 0, b60 = 0;
			u8 identified = 0; // +61
			u8 b62 = 0, b63 = 0;
		};

		std::array<region_record, 8> records{};
		region_record& device = records[0];

		// The wrapper's constructor (0xa9a3c..0xa9a68): +3504, +3505, +3512 and +3516 0, +3508 0xffff, +3513 1
		explicit lv1_wrapper(const lv1_device_info& i) : info(i)
		{
			fill_records();
		}

		lv1_wrapper(const lv1_wrapper&) = delete;
		lv1_wrapper& operator=(const lv1_wrapper&) = delete;

		void fill_records();

		void interrupt_handler();
		void poll_medium();
		void read_capacity();
		void query_profile();
		void medium_changed(u32 state);
		void notify(u32 event, u64 data);
		request take_request();
		void send_device_command(u64 cmd, u64 cmdbuf, u64 cmdbuf_size, u64 databuf, u64 databuf_size, request r);
		void send_async_command(u32 cmd, u64 in, u32 inlen, u64 out, u32 outlen, std::shared_ptr<lv2_storage_medium_port> handle, u64 tag);
		s32 give_io_pages(u64 addr, u64 size, u64 page_size);
		s32 take_back_io_pages(u64 addr);
		void schedule(std::function<void()> dispatch, const lv2_storage_medium_port* handle);
		void start_scheduled();
		void request_ended();
		bool has_scheduled(const lv2_storage_medium_port* handle);
	};

	// The listener and the devices it opened (iosys::storage::lv1_device_event_listener)
	void storage_manager_register(lv1_wrapper& w, u64 kind);

	struct lv2_lv1_storage
	{
		std::mutex mutex; // +64
		u64 buffer = 0; // the 512-byte event buffer (+48)
		std::map<u64, bool> requests; // tag -> a read (true) or the notify write (+80)
		std::vector<std::unique_ptr<lv1_wrapper>> devices;

		void start();
		void interrupt_handler();
		void read_event();
		void initialize_lv1_device(const lv1_device_info& info);
	};

	// A request object (0x64824 from the wrapper's pool, +192): the command block and the data lv1 is pointed at
	// lv2 4.93 0xa8e1c (called by the open, 0xaa60c): the region records from the repository's info
	void lv1_wrapper::fill_records()
	{
		for (u64 i = 0; i < info.n_regs && i < records.size(); i++)
		{
			auto& r = records[i];
			r = {};
			r.sectors = info.region_size[i];
			r.start = info.region_start[i];
			r.block_size = static_cast<u32>(info.blk_size);
			r.b62 = 1;
			r.b63 = info.region_crypto[i] != 0;

			switch (info.hosttype)
			{
			case 0:
				r.cls = 4, r.b52 = 1, r.b60 = 1, r.identified = 1;
				break;
			case 14:
			case 254:
				r.cls = 3, r.b52 = 1, r.identified = 1;
				break;
			case 255:
				r.cls = 2, r.identified = 1;
				break;
			case 5:
				r.cls = 9, r.b53 = 1, r.b55 = 1, r.b56 = !(info.meddling & 1), r.b60 = 1;
				break;
			default:
				fmt::throw_exception("lv2 storage: device %u of type 0x%x, which lv2 does not take (0xa8fec)", info.dev, info.hosttype);
			}
		}

		if (info.n_regs > records.size())
		{
			fmt::throw_exception("lv2 storage: device %u has %u regions; lv2 reads eight (0xa8950)", info.dev, info.n_regs);
		}
	}

	lv1_wrapper::request lv1_wrapper::take_request()
	{
		std::lock_guard lock(mutex);

		if (!pool.empty())
		{
			request r = pool.back();
			pool.pop_back();
			return r;
		}

		return {0, kernel_alloc(64), kernel_alloc(16)};
	}

	// lv2 4.93 0xab2d0: lv1_storage_send_device_command under the wrapper's lock (+3392), and the request goes on the
	// outstanding list under the tag lv1 gave (0xa9270)
	void lv1_wrapper::send_device_command(u64 cmd, u64 cmdbuf, u64 cmdbuf_size, u64 databuf, u64 databuf_size, request r)
	{
		std::lock_guard lock(mutex);

		r.cmd_addr = cmdbuf;
		r.cmd_size = cmdbuf_size;
		r.data_addr = databuf;
		r.data_size = databuf_size;

		const auto out = lv1_gameos_hypercall(hv_storage_send_device_command, {info.dev, cmd, cmdbuf, cmdbuf_size, databuf, databuf_size});
		const u64 tag = out[1];

		if (out[0])
		{
			// 0xab614, not followed
			fmt::throw_exception("lv2: lv1_storage_send_device_command(%u, 0x%x) failed (0x%x); what lv2 does then (0xab614) has not been followed", info.dev, cmd, out[0]);
		}

		outstanding.emplace(tag, r);
	}

	// lv2 4.93 0xacf40 (vtable +0x78), which the storage manager's request of type 4 reaches (0x277f80 -> 0x281634):
	// a request object of type 0 with the manager's request as its context (+64); command 1 whose packet starts
	// with operation code 0x55 (MODE SELECT(10)) sets +3513 to 1; then 0xab2d0 sends it. lv1 is given the real
	// addresses of the command block and the data.
	// The manager's request reaches it through the device's scheduler (lv1_wrapper::schedule).
	void lv1_wrapper::send_async_command(u32 cmd, u64 in, u32 inlen, u64 out, u32 outlen, std::shared_ptr<lv2_storage_medium_port> handle, u64 tag)
	{
		request r = take_request();
		r.type = 0;
		r.handle = std::move(handle);
		r.user_tag = tag;

		if (cmd == 1 && *kernel_ptr(in) == 0x55)
		{
			flag_3513 = 1;
		}

		send_device_command(cmd, in, inlen, out, outlen, std::move(r));
	}

	// lv2 4.93 0x2806dc -> 0x27af50 (the scheduler's method +32): the request put on the scheduler, under its lock
	// (+24), then the device's worker started on the caller's thread (0x284be8)
	void lv1_wrapper::schedule(std::function<void()> dispatch, const lv2_storage_medium_port* handle)
	{
		{
			std::lock_guard lock(worker_mutex);
			scheduled.push_back({std::move(dispatch), handle});
		}

		start_scheduled();
	}

	// lv2 4.93 0x284be8: unless a request is under way already (+80 at +84), the scheduler's next one (0x27adb0) is
	// put on the worker's list (+104) and dispatched by its type (0x284cd0)
	void lv1_wrapper::start_scheduled()
	{
		std::unique_lock lock(worker_mutex);

		if (under_way >= 1 || scheduled.empty())
		{
			return;
		}

		scheduled_request next = std::move(scheduled.front());
		scheduled.pop_front();
		under_way++;
		lock.unlock();

		next.dispatch();
	}

	// lv2 4.93 0x284f3c: a request ended. The worker has one fewer under way and, with none left, starts the next one
	// (0x284be8) before the ended one is reported (0x28418c), which its caller does after this.
	void lv1_wrapper::request_ended()
	{
		{
			std::lock_guard lock(worker_mutex);
			under_way--;
		}

		start_scheduled();
	}

	bool lv1_wrapper::has_scheduled(const lv2_storage_medium_port* handle)
	{
		std::lock_guard lock(worker_mutex);
		return std::any_of(scheduled.begin(), scheduled.end(), [&](const scheduled_request& r) { return r.handle == handle; });
	}

	// lv2 4.93 0xaa3fc (vtable +48): pages of lv2's kernel memory given to the device for its DMA. The page size is
	// that of the kernel's mapping of the pages (0xa8d78), which for an io buffer is the one its flags select
	// (0x92474). Pages already given are CELL_EEXIST (0xa8110). lv1 reserves I/O addresses for them (0x95808:
	// lv1_allocate_device_dma_region with flags 0, CELL_EABORT when it fails) and maps each page there (0x7d4fc:
	// lv1_map_device_dma_region with the flags 0xe000000000000000, Linux's CBE_IOPTE_PP_W | PP_R | M). The table
	// takes the pages last (0xa967c, CELL_EKRESOURCE when it cannot).
	s32 lv1_wrapper::give_io_pages(u64 addr, u64 size, u64 page_size)
	{
		std::lock_guard lock(io_mutex);

		if (io_mappings.contains(addr))
		{
			return CELL_EEXIST;
		}

		// 0x95794: the page size as lv1 takes it; another one stops lv2 (0x95800)
		u64 shift = 0;

		switch (page_size)
		{
		case 0x1000: shift = 12; break;
		case 0x10000: shift = 16; break;
		case 0x100000: shift = 20; break;
		case 0x1000000: shift = 24; break;
		default: fmt::throw_exception("lv2: DMA pages of 0x%x bytes; lv2 stops there (0x95800)", page_size);
		}

		u64 dma = 0;

		if (hcall(hv_allocate_device_dma_region, {info.bus, info.dev, size, shift, 0}, &dma))
		{
			return CELL_EABORT;
		}

		// 0x7d4fc: a size or a page size that is not a multiple of 4 KB is CELL_EALIGN; then one mapping per page,
		// each page's partition address from its kernel address (0x7014c), which the model's pages have as theirs
		if ((size | page_size) & 0xfff)
		{
			return CELL_EALIGN;
		}

		for (u64 offset = 0; offset < size; offset += page_size)
		{
			const u64 status = hcall(hv_map_device_dma_region, {info.bus, info.dev, addr + offset, dma + offset, page_size, 0xe000000000000000});

			if (status)
			{
				// BUSY: the pages mapped so far are unmapped and the call is CELL_EBUSY (0x7d6cc..0x7d748); the region
				// stays reserved. RESOURCE_SHORTAGE (0x7d7b0) and anything else (lv2 stops) have not been followed.
				if (status != static_cast<u64>(static_cast<s64>(LV1_BUSY)))
				{
					fmt::throw_exception("lv2: lv1_map_device_dma_region(%u, %u, 0x%x, 0x%x) failed (0x%x); not followed (0x7d6c4)", info.bus, info.dev, addr + offset, dma + offset, status);
				}

				for (u64 done = 0; done < offset; done += page_size)
				{
					if (hcall(hv_unmap_device_dma_region, {info.bus, info.dev, dma + done, page_size}))
					{
						fmt::throw_exception("lv2: lv1_unmap_device_dma_region failed; lv2 stops there (0x7d7a0)");
					}
				}

				return CELL_EBUSY;
			}
		}

		io_mappings.emplace(addr, io_mapping{dma, size, page_size});
		lv2_lv1.notice("Storage device %u: 0x%x bytes of pages at 0x%x mapped for its DMA at I/O address 0x%x", info.dev, size, addr, dma);
		return 0;
	}

	// lv2 4.93 0xaa170 (vtable +56): pages given with give_io_pages taken back. CELL_ESRCH when they were not given
	// (0xa8110); CELL_EBUSY when a command under way (the list at +3312, under the lock at +3392) has its command block
	// or its data starting before the pages and reaching them (0xaa2fc..0xaa35c). The mappings go (0x7d430:
	// lv1_unmap_device_dma_region per page), then the I/O addresses (lv1_free_device_dma_region, tried once more after
	// 0x13bd4(5) when it fails, 0xaa3a8) and the table's entry (0xa9444).
	s32 lv1_wrapper::take_back_io_pages(u64 addr)
	{
		std::lock_guard lock(io_mutex);

		const auto found = io_mappings.find(addr);

		if (found == io_mappings.end())
		{
			return CELL_ESRCH;
		}

		{
			std::lock_guard requests_lock(mutex);

			for (const auto& [tag, r] : outstanding)
			{
				if ((addr >= r.cmd_addr && r.cmd_addr + r.cmd_size > addr) || (r.data_addr && addr >= r.data_addr && r.data_addr + r.data_size > addr))
				{
					return CELL_EBUSY;
				}
			}
		}

		const io_mapping m = found->second;

		for (u64 offset = 0; offset < m.size; offset += m.page_size)
		{
			if (const u64 status = hcall(hv_unmap_device_dma_region, {info.bus, info.dev, m.dma + offset, m.page_size}))
			{
				fmt::throw_exception("lv2: lv1_unmap_device_dma_region(%u, %u, 0x%x) failed (0x%x); lv2 stops there (0x7d4f4)", info.bus, info.dev, m.dma + offset, status);
			}
		}

		if (hcall(hv_free_device_dma_region, {info.bus, info.dev, m.dma}))
		{
			hcall(hv_free_device_dma_region, {info.bus, info.dev, m.dma});
		}

		io_mappings.erase(found);
		lv2_lv1.notice("Storage device %u: pages at 0x%x taken back from its DMA (I/O address 0x%x)", info.dev, addr, m.dma);
		return 0;
	}

	// lv2 4.93 0xabf10: the medium poll of a BD drive, request type 3. The command block (+128, 64 bytes) holds a
	// GET EVENT STATUS NOTIFICATION packet for the media class (0x4a, polled, class 0x10, 12 bytes) with Linux's
	// lv1_atapi_cmnd_block fields after it (length 10, no blocks, PIO in); lv1's command 0x1a does not read it. The
	// data (+112) gets the event code, medium present and tray open words.
	void lv1_wrapper::poll_medium()
	{
		request r = take_request();
		r.type = 3;

		u8* const block = kernel_ptr(r.cmd_lpar);
		std::memset(block, 0, 64);
		block[0] = 0x4a;
		block[1] = 1;
		block[4] = 0x10;
		block[8] = 12;
		write_to_ptr_unsafe<be_t<u32>>(block, 0x20, 10);
		write_to_ptr_unsafe<be_t<u32>>(block, 0x24, 0);
		write_to_ptr_unsafe<be_t<u32>>(block, 0x28, 1);
		write_to_ptr_unsafe<be_t<u32>>(block, 0x2c, 0);
		write_to_ptr_unsafe<be_t<u32>>(block, 0x30, 1);

		send_device_command(0x1a, r.cmd_lpar, 64, r.data_lpar, 12, r);
	}

	// lv2 4.93 0xab700: READ CAPACITY (lv1's command 0x10, 8 bytes into the data at +112), request type 8
	void lv1_wrapper::read_capacity()
	{
		request r = take_request();
		r.type = 8;
		send_device_command(0x10, 0, 0, r.data_lpar, 8, r);
	}

	// lv2 4.93 0xab9c0: the medium's profile (lv1's command 0x11, a word into the data at +112, which lv2 fills with
	// 0xdeadbeef first), request type 4
	void lv1_wrapper::query_profile()
	{
		request r = take_request();
		r.type = 4;
		*kernel_ptr<be_t<u32>>(r.data_lpar) = 0xdeadbeef;
		send_device_command(0x11, 0, 0, r.data_lpar, 4, r);
	}

	void storage_manager_event(lv1_wrapper& w, u32 event, u32 data);
	void storage_async_done(const std::shared_ptr<lv2_storage_medium_port>& p, u64 tag, u64 status);

	// lv2 4.93 0x284814: an event of the device for lv2's storage manager (0x282010), dropped while the wrapper is not
	// registered with it (+64 is 0). The events the medium's changes give: 7 a medium arrived, 9 its capacity was
	// read, 3 it was identified (the data its profile), 8 no medium after one arrived, 4 an identified medium went away.
	void lv1_wrapper::notify(u32 event, u64 data)
	{
		if (!registered)
		{
			lv2_lv1.notice("Storage device %u: event %u (data 0x%x) dropped, the device is not registered with the storage manager", info.dev, event, data);
			return;
		}

		storage_manager_event(*this, event, static_cast<u32>(data));
	}

	// lv2 4.93 0xa9be4: the medium state (+3516) changes: 0 none, 1 a medium found, 2 its capacity read, 3 its
	// profile known. What lv2 does depends on the state left and the state entered:
	// - 0 -> 1: event 7; 0 -> 2: event 7, then as 2 -> 3;
	// - 1 -> 0: the profile (+3508 and the device's +40) 0xffff, the device's +61 0, event 8;
	// - 1 -> 3: the device's +61 = 1, event 3 with the device's profile (+40);
	// - 2 -> 3: the same;
	// - 2 -> 0 and 3 -> 0: the profile 0xffff, the device's +61 0, events 4 and 8;
	// any other change is only kept.
	void lv1_wrapper::medium_changed(u32 state)
	{
		const u32 old = std::exchange(medium_state, state);

		if (old != state)
		{
			lv2_lv1.notice("Storage device %u: medium state %u -> %u", info.dev, old, state);
		}

		const auto identified = [&]()
		{
			device.identified = 1;
			notify(3, device.profile);
		};

		const auto gone = [&](bool was_identified)
		{
			profile = 0xffff;
			device.profile = 0xffff;
			device.identified = 0;

			if (was_identified)
			{
				notify(4, 0);
			}

			notify(8, 0);
		};

		switch (old)
		{
		case 0:
			if (state == 1 || state == 2)
			{
				notify(7, 0);
			}

			if (state == 2)
			{
				identified();
			}
			break;
		case 1:
			if (state == 0)
			{
				gone(false);
			}

			if (state == 3)
			{
				identified();
			}
			break;
		case 2:
			if (state == 0)
			{
				gone(true);
			}

			if (state == 3)
			{
				identified();
			}
			break;
		case 3:
			if (state == 0)
			{
				gone(true);
			}
			break;
		default:
			break;
		}
	}

	// lv2 4.93 0xac484: each status lv1 has for the device, until lv1_storage_get_async_status has none. A tag the
	// wrapper sent ends that request by its type (0xac578 table); tag -1 is a device event, which a device whose
	// meddling bit 0 is set answers with its method +96 (0xac0cc: a medium poll when none is pending).
	void lv1_wrapper::interrupt_handler()
	{
		while (true)
		{
			std::unique_lock lock(mutex);
			const auto out = lv1_gameos_hypercall(hv_storage_get_async_status, {info.dev});

			if (out[0])
			{
				return;
			}

			const u64 tag = out[1];
			const u64 status = out[2];
			const auto found = outstanding.find(tag);

			if (found == outstanding.end())
			{
				lock.unlock();

				if (tag == umax && info.meddling & 1 && !std::exchange(poll_pending, true))
				{
					poll_medium();
				}

				continue;
			}

			request r = found->second;
			outstanding.erase(found);
			lock.unlock();

			switch (r.type)
			{
			case 0:
			{
				// 0xac860: an async command of a handle ends with lv1's status (0x284f3c): the worker starts its
				// next request, then the handle is told
				request_ended();
				storage_async_done(r.handle, r.user_tag, status);
				r.handle.reset();
				break;
			}
			case 3:
			{
				// 0xac7d0: the poll's answer
				const auto* words = kernel_ptr<const be_t<u32>>(r.data_lpar);

				if (status != 0)
				{
					fmt::throw_exception("Storage device %u: the medium poll ended with status 0x%x; lv2's answer (0xaca78) has not been followed", info.dev, status);
				}

				if (words[2])
				{
					fmt::throw_exception("Storage device %u: the tray is open; lv2's answer (0xaccb4) has not been followed", info.dev);
				}

				if (medium_state != 2 && medium_state != 3)
				{
					medium_changed(1);
				}

				if (!words[1])
				{
					// 0xac7c8: no medium, the poll is over
					poll_pending = false;
					break;
				}

				read_capacity();
				break;
			}
			case 8:
			{
				// 0xac87c: READ CAPACITY's answer
				const auto* words = kernel_ptr<const be_t<u32>>(r.data_lpar);

				// 0xac8c4: a medium whose capacity the drive does not give (NOT READY, 30/00, or 31/00) is taken
				// as one sector of 2048 bytes and no profile, then identified like any other
				const auto unreadable = [&]()
				{
					device.profile = 0;
					device.sectors = 1;
					device.block_size = 2048;
					medium_changed(2);
					flag_3513 = 0;
					query_profile();
				};

				if (status == 0)
				{
					// 0xacc70: the block length, then the last block's address
					device.block_size = words[1];

					if (!words[0])
					{
						fmt::throw_exception("Storage device %u: READ CAPACITY gave last block 0; lv2's answer (0xabb18) has not been followed", info.dev);
					}

					// 0xacd30
					device.sectors = u64{words[0]} + 1;
					medium_changed(2);
					notify(9, 0);
					flag_3513 = 0;
					query_profile();
				}
				else if (status == 0x02023000 || status == 0x02033100)
				{
					unreadable();
				}
				else if (status == 0x02062800 || status == 0x02062802 || status == 0x02020401)
				{
					// 0xacc3c: the medium changed or the drive is becoming ready: READ CAPACITY again when the
					// device's meddling bit 0 is set, otherwise the poll is over
					if (info.meddling & 1)
					{
						read_capacity();
					}
					else
					{
						poll_pending = false;
					}
				}
				else
				{
					// 0xacb88
					poll_pending = false;
				}

				break;
			}
			case 4:
			{
				// 0xac740: the profile's answer
				const auto* words = kernel_ptr<const be_t<u32>>(r.data_lpar);

				if (status == 0)
				{
					if (words[0] != profile)
					{
						profile = words[0];
						device.profile = profile;
						device.identified = profile != 0xffff;
						medium_changed(3);
					}
				}
				else if (status == 0x02033100)
				{
					// 0xacccc
					profile = 0;
					device.profile = 0;
					device.sectors = 1;
					device.block_size = 2048;
					medium_changed(3);
				}
				else if (status == 0x02023a00)
				{
					// 0xacab8: no medium
					medium_changed(0);
				}

				poll_pending = false;
				break;
			}
			default:
			{
				fmt::throw_exception("Storage device %u: the end of a request of type %u (status 0x%x, lv2 0xac578 table) has not been followed", info.dev, r.type, status);
			}
			}

			// The request object goes back to the pool (0xac63c)
			std::lock_guard pool_lock(mutex);
			pool.push_back(r);
		}
	}

	// lv2 4.93 0xae344: a read of the storage system object for its next event, into the event buffer
	void lv2_lv1_storage::read_event()
	{
		const auto out = lv1_gameos_hypercall(hv_storage_read, {umax, 0, 0, 1, 0, buffer});

		if (out[0])
		{
			fmt::throw_exception("lv2: lv1_storage_read() of the storage system failed (0x%x)", out[0]);
		}

		requests.emplace(out[1], true);
	}

	// lv2 4.93 0xada04: a wrapper for the device, opened on lv1 (0xac0ec), its kind for lv2's storage manager by type
	// (14 -> 1, 254 -> 4, 255 -> 3, 0 and 5 by port: 0..3 -> 0x0100000000000000 + port, 16 -> + 3), then registration
	// with the storage manager (0x286a94)
	void lv2_lv1_storage::initialize_lv1_device(const lv1_device_info& info)
	{
		auto wrapper = std::make_unique<lv1_wrapper>(info);
		lv1_wrapper& w = *wrapper;

		// 0xac0ec: lv1_open_device with flag bit 63, the opener that receives the device's events
		if (const u64 status = hcall(hv_open_device, {info.bus, info.dev, u64{1} << 63}))
		{
			lv2_lv1.error("Storage device %u: lv1_open_device() failed (0x%x)", info.dev, status);
			return;
		}

		// The interrupt thread "_storage_lv1_<dev>_<type>", priority -300, 8 KB of stack
		w.plug = attach_storage_interrupt(info.bus, info.dev, fmt::format("_storage_lv1_%1x_%02x", info.dev, info.type), [&w]()
		{
			w.interrupt_handler();
		});

		// A BD drive's medium is polled at once (0xac238)
		if (info.type == 5)
		{
			w.poll_medium();
		}

		u64 kind = 0;

		switch (info.type)
		{
		case 14: kind = 1; break;
		case 254: kind = 4; break;
		case 255: kind = 3; break;
		case 0:
		case 5:
		{
			if (info.port > 3 && info.port != 16)
			{
				fmt::throw_exception("Storage device %u: port %u; lv2 fails the device (0xadbac), which has not been followed", info.dev, info.port);
			}

			kind = (u64{0x100} << 48) + std::min<u64>(info.port, 3);
			break;
		}
		default: fmt::throw_exception("Storage device %u: type 0x%x; lv2 fails the device (0xadb98), which has not been followed", info.dev, info.type);
		}

		devices.push_back(std::move(wrapper));
		storage_manager_register(w, kind);
	}

	// lv2 4.93 0xae49c: each status lv1 has for the storage system object; a read that ended with status 0 is an
	// event, whose device lv2 reads from the repository and initializes when it has regions. With no request left,
	// a new read.
	void lv2_lv1_storage::interrupt_handler()
	{
		std::unique_lock lock(mutex);

		while (true)
		{
			const auto out = lv1_gameos_hypercall(hv_storage_get_async_status, {umax});

			if (out[0])
			{
				break;
			}

			const u64 tag = out[1];

			if (out[2] != 0)
			{
				continue;
			}

			const auto found = requests.find(tag);

			if (found == requests.end())
			{
				continue;
			}

			const bool read = found->second;
			requests.erase(found);

			if (!read)
			{
				continue;
			}

			// The event: type, bus, device, device type, port (Linux's struct ps3_notification_device_event)
			const auto* event = kernel_ptr<const be_t<u64>>(buffer);
			lv1_device_info info;
			info.bus = event[1];
			info.dev = event[2];

			if (const s32 error = read_device_info(info))
			{
				lv2_lv1.error("Storage event for device %u of bus %u: not in the repository (0x%x)", info.dev, info.bus, error);
				continue;
			}

			if (info.n_regs)
			{
				initialize_lv1_device(info);
			}
		}

		if (requests.empty())
		{
			read_event();
		}
	}

	// lv2 4.93 0xae0c0, iosys::storage::lv1_device_event_listener::initialize: the storage system object (bus 4,
	// device -1) opened, its interrupt on the thread "_storage_lv1_event_ist", and the notify command with event mask
	// 2, the region probe events (Linux's notify_device_ready/notify_region_probe), sent as a write
	void lv2_lv1_storage::start()
	{
		if (const u64 status = hcall(hv_open_device, {4, umax, 0}))
		{
			fmt::throw_exception("lv2: lv1_open_device(4, -1, 0) failed (0x%x)", status);
		}

		buffer = kernel_alloc(512);

		attach_storage_interrupt(4, umax, "_storage_lv1_event_ist", [this]()
		{
			interrupt_handler();
		});

		std::lock_guard lock(mutex);

		auto* command = kernel_ptr<be_t<u64>>(buffer);
		std::memset(command, 0, 512);
		command[0] = 0;
		command[1] = 2;

		const auto out = lv1_gameos_hypercall(hv_storage_write, {umax, 0, 0, 1, 0, buffer});

		if (out[0])
		{
			fmt::throw_exception("lv2: the notify command to the storage system failed (0x%x)", out[0]);
		}

		requests.emplace(out[1], false);
	}
}

// What a sys_storage handle, or the storage manager's own object (*0x479b08), holds for medium events (lv2 4.93,
// the handle of 0x27bb78, 280 bytes): the kernel event port at +160 (0x13078, made by the first
// sys_storage_configure_medium_event), the last event while there is no port (+257 kept, +260 event, +264 data,
// +272 device), +256 set by event 9; and the device record the handle opened (0x279510), whose id (+160 of the
// record) is the third word of each event and whose region (+168) selects which events of the device reach it.
struct lv2_storage_medium_port
{
	std::mutex mutex;
	bool made = false;
	u32 id = 0;
	shared_ptr<lv2_event_queue> queue;
	bool kept = false;
	u32 kept_event = 0;
	u32 kept_data = 0;
	u64 kept_device = 0;
	bool ready = false;
	u64 device_id = 0;
	u32 region = 0;

	// The async configurations (0x27efcc, 64 bytes each, at the end of the list at +40): the io buffer (+56) and the
	// queue its kernel port (+48) is connected to; and the tags of the async commands under way with the io buffer
	// of the configuration each one ends on (+72, 0x27d218)
	struct async_config
	{
		u32 io_buf = 0;
		u32 port_id = 0;
		shared_ptr<lv2_event_queue> queue;
	};

	std::vector<async_config> async_configs;
	std::map<u64, u32> async_tags;
};

namespace
{
	// lv2 4.93's storage manager (iosys::storage): the device ids (*0x479b18), the devices the lv1 wrappers
	// registered (0x286a94) and the handles opened on them
	struct lv2_storage_manager
	{
		std::mutex mutex;

		// The ids the manager gives at its start (0x287438..0x2876ec), kind -> device id: the ATA ports, the flash,
		// the encdec and the NOR-side devices. The USB and card reader kinds (0x0300000002010000.., ids 0x0103..0a
		// to 0x0103..0d), which the start adds after reading sys.hw.config, are not needed by the devices lv1 has.
		const std::map<u64, u64> fixed_ids
		{
			{0x0100000000000000, 0x0101000000000006},
			{0x0100000000000001, 0x0101000000000008},
			{0x0100000000000002, 0x0101000000000007},
			{0x0100000000000003, 0x0101000000000009},
			{0x0100000000000010, 0x0101000000000010},
			{1, 0x0100000000000001},
			{2, 0x0100000000000002},
			{3, 0x0100000000000003},
			{4, 0x0100000000000004},
		};

		struct device
		{
			lv1_wrapper* wrapper = nullptr;
			u32 regions = 0;
			u32 profile = 0; // +392 of the manager's object for the device: the profile event 3 last gave
			std::vector<std::shared_ptr<lv2_storage_medium_port>> handles;
		};

		std::map<u64, device> devices; // by device id
		std::vector<u64> order; // the device ids in the order they registered (lv2 puts each at the head of +32)
		u32 region_count = 0; // +4: the regions of every device registered (+0 is the number of devices)
		lv2_storage_medium_port own; // *0x479b08
		bool own_listening = false; // +248 of the own object: the config service listener 0x99060 added
		u32 next_port = 1;
	};

	// lv2 4.93's config service (sm_config_service, *0x406880 by 0x974c4): services registered by id with a data word
	// and a level (0x98494; record built by 0x9df48: +0 id, +8 data, +16 level), and listeners on an id with a level
	// and a pair of callbacks (0x99060; client of 1168 bytes built by 0x9c3e0: +0 id, +16 level, +24 callback for a
	// service registered, +32 for one unregistered). A listener matches a service of its id whose level is at least
	// its own (0x9ddc0); adding a listener replays every service already registered (0x98e84 -> 0x9788c), and
	// registering a service reaches every listener that matches. The callbacks get the service's id and data
	// (0x9bf10, from the event of 0x9bd68: +24 id, +32 data).
	// A kernel listener's callback runs on the thread "_cfg_cb_exec" (0x9e9c4: priority -100, 8 KB of stack, made
	// with the object at the first use, 0x9eb80): 0x9ce58 -> 0x9f5e4 puts the event in a table of 32 and sends its
	// index on the thread's port 1, retrying while the queue is full (17 times, 1 ms apart); the thread takes the
	// events in order and calls each callback (0x9ff1c, source 1 -> 0x9fbd0). The caller does not wait for it.
	// This is the same lv2 object sys_config.cpp's lv2_config stands for on the user side
	// (syscalls 516..525, 0xa0008..): the two are kept apart, so a sys_config listener does not see the services
	// registered here. Ids with bit 63 (user services) and the object comparison of 0x9de40 are not modelled.
	struct lv2_config_service_kernel
	{
		struct service
		{
			u64 id;
			u64 data;
			u64 level;
		};

		struct listener
		{
			u64 id;
			u64 level;
			std::function<void(u64 id, u64 data)> registered;
			std::function<void(u64 id, u64 data)> unregistered;
		};

		std::mutex mutex;
		std::vector<service> services;
		std::vector<listener> listeners;

		struct cb_exec_context
		{
			lv2_config_service_kernel* service;

			void operator()()
			{
				service->execute();
			}
		};

		std::mutex pending_mutex;
		std::deque<std::function<void()>> pending; // the table of 0x9f5e4 (+40), in the order the events were sent
		atomic_t<u32> pending_count{0};
		std::unique_ptr<named_thread<cb_exec_context>> thread;

		lv2_config_service_kernel() = default;
		lv2_config_service_kernel(const lv2_config_service_kernel&) = delete;
		lv2_config_service_kernel& operator=(const lv2_config_service_kernel&) = delete;

		~lv2_config_service_kernel()
		{
			thread.reset();
		}

		// 0x9f5e4: the callback for the thread
		void post(std::function<void()> call)
		{
			{
				std::lock_guard lock(pending_mutex);

				if (!thread)
				{
					thread = std::make_unique<named_thread<cb_exec_context>>("_cfg_cb_exec", cb_exec_context{this});
				}

				if (pending.size() >= 32)
				{
					fmt::throw_exception("lv2: the config service's table of 32 callbacks is full; what lv2 does then (0x9f7a4) has not been followed");
				}

				pending.push_back(std::move(call));
			}

			pending_count++;
			pending_count.notify_one();
		}

		// 0x9ff1c: the callbacks, one at a time
		void execute()
		{
			while (thread_ctrl::state() != thread_state::aborting)
			{
				if (!pending_count)
				{
					thread_ctrl::wait_on(pending_count, 0);
					continue;
				}

				std::function<void()> call;
				{
					std::lock_guard lock(pending_mutex);
					call = std::move(pending.front());
					pending.pop_front();
				}

				call();
				pending_count--;
			}
		}

		static bool matches(const service& s, const listener& l)
		{
			return s.id == l.id && s.level >= l.level;
		}

		void register_service(u64 id, u64 data, u64 level)
		{
			std::vector<std::function<void(u64, u64)>> calls;
			{
				std::lock_guard lock(mutex);
				const service s{id, data, level};
				services.push_back(s);

				for (const auto& l : listeners)
				{
					if (matches(s, l))
					{
						calls.push_back(l.registered);
					}
				}
			}

			for (auto& call : calls)
			{
				post([call = std::move(call), id, data]() { call(id, data); });
			}
		}

		void add_listener(listener l)
		{
			std::vector<service> replay;
			{
				std::lock_guard lock(mutex);

				for (const auto& s : services)
				{
					if (matches(s, l))
					{
						replay.push_back(s);
					}
				}

				listeners.push_back(l);
			}

			for (const auto& s : replay)
			{
				post([call = l.registered, id = s.id, data = s.data]() { call(id, data); });
			}
		}
	};

	// lv2 4.93 0x27de44: an event for a handle, sent on its port as (event, data, device) from a port named 0
	// (0x13078 with name 0, so the event's source is 0); with no port yet, the last one is kept. Event 9 only sets
	// +256.
	void medium_port_event(lv2_storage_medium_port& p, u32 event, u32 data, u64 device)
	{
		std::lock_guard lock(p.mutex);

		if (event == 9)
		{
			p.ready = true;
			return;
		}

		if (event == 6)
		{
			fmt::throw_exception("lv2 storage: event 6 for a handle (0x27def8 -> 0x27da28) has not been followed");
		}

		if (event < 2 || (event > 8 && event != 257 && event != 258))
		{
			fmt::throw_exception("lv2 storage: event %u for a handle, which lv2 reports as unknown (0x27ded8)", event);
		}

		if (!p.made)
		{
			p.kept = true;
			p.kept_event = event;
			p.kept_data = data;
			p.kept_device = device;
			return;
		}

		if (!p.queue)
		{
			lv2_lv1.warning("lv2 storage: event %u for device 0x%x lost, port %u is not connected", event, device, p.id);
			return;
		}

		lv2_lv1.notice("lv2 storage: event %u (data 0x%x) for device 0x%x sent on port %u", event, data, device, p.id);
		p.queue->send(0, event, data, device);
	}

	// lv2 4.93 0x284f3c -> 0x28418c: the manager's request of an async command ends with lv1's status (+208, with bit
	// 63 set when it is not 0; +216 0); the request, marked async by bit 63 of its tag (0x281634), goes to the
	// handle's callback (0x27fc20 -> 0x27f9e0 -> 0x27de44, event 6). There 0x27da28 finds the configuration the tag
	// was given to, under the handle's lock (+152; none: nothing is sent), 0x27db94 drops the tag, and the end goes on
	// the configuration's port as (tag, status, 0).
	void storage_async_done(const std::shared_ptr<lv2_storage_medium_port>& p, u64 tag, u64 status)
	{
		const u64 result = status ? status | u64{1} << 63 : 0;
		shared_ptr<lv2_event_queue> queue;
		u32 port_id = 0;
		{
			std::lock_guard lock(p->mutex);

			const auto found = p->async_tags.find(tag);

			if (found == p->async_tags.end())
			{
				lv2_lv1.warning("lv2 storage: async command 0x%x ended (status 0x%x) with no configuration; nothing sent", tag, status);
				return;
			}

			const u32 io_buf = found->second;
			p->async_tags.erase(found);

			for (const auto& c : p->async_configs)
			{
				if (c.io_buf == io_buf)
				{
					queue = c.queue;
					port_id = c.port_id;
					break;
				}
			}
		}

		if (!queue)
		{
			lv2_lv1.warning("lv2 storage: async command 0x%x ended (status 0x%x) after its configuration went; nothing sent", tag, status);
			return;
		}

		lv2_lv1.notice("lv2 storage: async command 0x%x of device 0x%x ended (status 0x%x), sent on port %u", tag, p->device_id, result, port_id);
		queue->send(0, tag, result, 0);
	}

	// lv2 4.93 0x286a94 (device id 0x286358 -> 0x286118): the device's id is the one the manager's start gave its
	// kind, otherwise 0x0100000000000000 | the kind's top byte << 48 | the next number (not followed: every kind
	// lv1's devices have is in the table). The manager's object for the device (400 bytes, 0x281da8) holds the
	// wrapper. The device's arrival goes two ways: 0x286264 gives event 257 for each region to the listeners at
	// *(0x479b20)+144, which only 0x278bbc called with id 0 adds and nothing in lv2 4.93 calls it so (its two callers,
	// 0x27d69c and 0x2be930, pass a device's id); then, unless region 0's record has +56 set (0xa8e1c: a BD whose
	// meddling has bit 0 clear), 0x281c88 registers each region with the config service as service 1, data the
	// device id | the region << 32, level 1 (0x98494).
	void storage_manager_register(lv1_wrapper& w, u64 kind)
	{
		auto& m = g_fxo->get<lv2_storage_manager>();
		u32 regions = 0;
		{
			std::lock_guard lock(m.mutex);

			const auto fixed = m.fixed_ids.find(kind);

			if (fixed == m.fixed_ids.end())
			{
				fmt::throw_exception("lv2 storage: kind 0x%x has no fixed id; its numbering (0x286118) has not been followed", kind);
			}

			auto& d = m.devices[fixed->second];
			d.wrapper = &w;
			d.regions = static_cast<u32>(w.info.n_regs);
			regions = d.regions;

			// 0x286c08..0x286c74: at the head of the list at +32, +0 counts it and +4 adds its regions
			m.order.push_back(fixed->second);
			m.region_count += regions;

			w.kind = kind;
			w.device_id = fixed->second;
			w.registered = true;
		}

		lv2_lv1.notice("Storage device %u: type 0x%x, port %u, %u regions, kind 0x%x, registered as device 0x%x", w.info.dev, w.info.type, w.info.port, w.info.n_regs, kind, w.device_id);

		// Region 0's record, +56 (vtable +64, 0xab860)
		if (w.records[0].b56)
		{
			return;
		}

		for (u32 i = 0; i < regions; i++)
		{
			g_fxo->get<lv2_config_service_kernel>().register_service(1, w.device_id | u64{i} << 32, 1);
		}
	}

	// lv2 4.93's storage daemon (*0x479b10, built by 0x27a10c): the thread "_storage_daemon" (8 KB of stack, 0x27a7d0)
	// waiting on its event queue (+56, 10 events deep, 0x279f58) for the events sent on its port (+64, name 0). The
	// wait has a timeout only while wrappers are registered with it for medium polling (+52, see
	// lv1_wrapper::poll_interval), which no device of the model is, so it waits for events alone. Events 3, 4, 7, 8
	// and 9 of a device (0x282010) are run in order: the device found by its id, then 0x282070.
	struct lv2_storage_daemon
	{
		struct daemon_context
		{
			lv2_storage_daemon* daemon;

			void operator()()
			{
				daemon->run();
			}
		};

		std::mutex mutex;
		std::deque<std::function<void()>> events;
		atomic_t<u32> count{0};
		std::unique_ptr<named_thread<daemon_context>> thread;

		lv2_storage_daemon() = default;
		lv2_storage_daemon(const lv2_storage_daemon&) = delete;
		lv2_storage_daemon& operator=(const lv2_storage_daemon&) = delete;

		~lv2_storage_daemon()
		{
			thread.reset();
		}

		void post(std::function<void()> event)
		{
			{
				std::lock_guard lock(mutex);

				if (!thread)
				{
					thread = std::make_unique<named_thread<daemon_context>>("_storage_daemon", daemon_context{this});
				}

				if (events.size() >= 10)
				{
					fmt::throw_exception("lv2 storage: the daemon's queue of 10 events is full; what the sender does then (0x282010) has not been followed");
				}

				events.push_back(std::move(event));
			}

			count++;
			count.notify_one();
		}

		void run()
		{
			while (thread_ctrl::state() != thread_state::aborting)
			{
				if (!count)
				{
					thread_ctrl::wait_on(count, 0);
					continue;
				}

				std::function<void()> event;
				{
					std::lock_guard lock(mutex);
					event = std::move(events.front());
					events.pop_front();
				}

				count--;
				event();
			}
		}
	};

	void storage_manager_event_run(lv1_wrapper& w, u32 event, u32 data);

	// lv2 4.93 0x282010: an event of a registered device, the wrapper's flag 0 with it. Events 3, 4, 7, 8 and 9 go to
	// the storage daemon; any other is run at once (0x281eb0).
	void storage_manager_event(lv1_wrapper& w, u32 event, u32 data)
	{
		if (event == 3 || event == 4 || event == 7 || event == 8 || event == 9)
		{
			g_fxo->get<lv2_storage_daemon>().post([&w, event, data]() { storage_manager_event_run(w, event, data); });
			return;
		}

		storage_manager_event_run(w, event, data);
	}

	// lv2 4.93 0x282070 -> 0x281eb0: the event to the handles opened on the device's region 0, event 3 also kept as
	// the device's profile (+392). Event 4's own work in 0x282070 (0x282198, per slot) has not been followed.
	void storage_manager_event_run(lv1_wrapper& w, u32 event, u32 data)
	{
		if (event == 4)
		{
			fmt::throw_exception("lv2 storage: event 4 of device 0x%x (0x282198) has not been followed", w.device_id);
		}

		auto& m = g_fxo->get<lv2_storage_manager>();
		std::vector<std::shared_ptr<lv2_storage_medium_port>> handles;
		{
			std::lock_guard lock(m.mutex);
			auto& d = m.devices.at(w.device_id);

			if (event == 3)
			{
				d.profile = data;
			}

			for (const auto& h : d.handles)
			{
				if (h->region == 0)
				{
					handles.push_back(h);
				}
			}
		}

		lv2_lv1.notice("lv2 storage: device 0x%x, event %u (data 0x%x) to %u handles", w.device_id, event, data, handles.size());

		for (const auto& h : handles)
		{
			medium_port_event(*h, event, data, h->device_id);
		}
	}
}

namespace
{
	// lv2 4.93 0x279b00: the device by its id without the region (bits 32..39), then the region's record from the
	// wrapper (vtable +64, 0xab860); null (-5) if either is missing
	lv1_wrapper* storage_find_region(lv2_storage_manager& m, u64 device_id)
	{
		const u64 base = device_id & ~(u64{0xff} << 32);
		const u32 region = static_cast<u32>(device_id >> 32) & 0xff;
		const auto found = m.devices.find(base);

		if (found == m.devices.end() || region >= found->second.regions)
		{
			return nullptr;
		}

		lv1_wrapper& w = *found->second.wrapper;

		// 0xab860: a device with +55 (or +54) that is identified while +3513 is still set first reads its capacity
		// and waits for it (0xab700, a type 8 request with a waiter), which has not been followed
		const auto& d = w.records[0];

		if ((d.b55 || d.b54) && d.identified && w.flag_3513)
		{
			fmt::throw_exception("lv2 storage: device 0x%x is identified before its capacity was read; the read 0xab860 makes then (0xab700) has not been followed", base);
		}

		return &w;
	}
}

u32 lv2_storage_open(u64 device_id, std::shared_ptr<lv2_storage_medium_port>& port)
{
	auto& m = g_fxo->get<lv2_storage_manager>();
	std::unique_lock lock(m.mutex);

	// 0x27d5f4: the device and its region (0x279b00), CELL_ENOENT without them (0x27d660); then the session
	// (0x279510 -> 0x2824ac), which a region the device has always gets: a session of 464 bytes on the device's list
	lv1_wrapper* const w_ptr = storage_find_region(m, device_id);

	if (!w_ptr)
	{
		return CELL_ENOENT;
	}

	const u32 region = static_cast<u32>(device_id >> 32) & 0xff;
	const auto found = m.devices.find(device_id & ~(u64{0xff} << 32));

	auto p = std::make_shared<lv2_storage_medium_port>();
	p->device_id = device_id;
	p->region = region;
	found->second.handles.push_back(p);

	lv1_wrapper& w = *w_ptr;
	lock.unlock();

	// 0x278d58 -> 0x2789ac: the handle's callback for class 0 (0x27de40) installed, then the device's state replayed
	// to it: event 7 when the wrapper says a medium is there (method +104, 0xa809c: +3504, which lv1 wrappers keep at
	// 0), and event 3 with the profile when the device is identified (0x27fa9c, the device object's +61 and +40)
	if (w.device.identified)
	{
		medium_port_event(*p, 3, w.device.profile, device_id);
	}

	port = std::move(p);
	return 0;
}

namespace
{
	// lv2 4.93 0x2799bc (give) and 0x279888 (take back): the device by its id without the region (bits 32..39), -5
	// without it, then its wrapper's method +48 or +56
	s32 storage_give_io_pages(u64 device_id, u64 addr, u64 size, u64 page_size)
	{
		auto& m = g_fxo->get<lv2_storage_manager>();
		lv1_wrapper* w = nullptr;
		{
			std::lock_guard lock(m.mutex);

			if (const auto found = m.devices.find(device_id & ~(u64{0xff} << 32)); found != m.devices.end())
			{
				w = found->second.wrapper;
			}
		}

		return w ? w->give_io_pages(addr, size, page_size) : -5;
	}

	s32 storage_take_back_io_pages(u64 device_id, u64 addr)
	{
		auto& m = g_fxo->get<lv2_storage_manager>();
		lv1_wrapper* w = nullptr;
		{
			std::lock_guard lock(m.mutex);

			if (const auto found = m.devices.find(device_id & ~(u64{0xff} << 32)); found != m.devices.end())
			{
				w = found->second.wrapper;
			}
		}

		return w ? w->take_back_io_pages(addr) : -5;
	}
}

void lv2_storage_close(const std::shared_ptr<lv2_storage_medium_port>& port)
{
	// The handle's teardown (0x27f734 -> 0x27f504), after sys_storage_close took its id (0x27bd88). The config service
	// listener of +248 is only added for an object without a session (0x27f85c), which a handle of the model does not
	// have, so there is none to remove (0x98950).
	auto& m = g_fxo->get<lv2_storage_manager>();
	lv2_storage_medium_port& p = *port;

	// The device's session of the handle (+16) is closed (0x279300): the device no longer calls the handle back
	{
		std::lock_guard lock(m.mutex);

		if (const auto found = m.devices.find(p.device_id & ~(u64{0xff} << 32)); found != m.devices.end() && found->second.wrapper && found->second.wrapper->has_scheduled(&p))
		{
			fmt::throw_exception("lv2 storage: handle of device 0x%x closed with requests on its device's scheduler; what lv2 does with them has not been followed", p.device_id);
		}

		for (auto& [id, d] : m.devices)
		{
			std::erase(d.handles, port);
		}
	}

	std::lock_guard lock(p.mutex);

	// Each async configuration (the list at +40): its port disconnected and destroyed (0x13484, 0x134e0), then its io
	// buffer, if it still exists (0x12410, type 68), no longer held (0x92380) and taken back from the device
	// (0x279888, see lv2_storage_async_configure)
	for (const auto& c : p.async_configs)
	{
		if (const auto io = idm::get_unlocked<lv2_io_buf>(c.io_buf))
		{
			u64 lpar = 0;
			{
				std::lock_guard io_lock(io->mutex);
				io->in_use = false;
				lpar = io->lpar;
			}

			storage_take_back_io_pages(p.device_id, lpar);
		}

		lv2_lv1.notice("lv2 storage: async configuration of io buffer 0x%x for device 0x%x taken down with its handle (port %u)", c.io_buf, p.device_id, c.port_id);
	}

	p.async_configs.clear();
	p.async_tags.clear();

	// The medium event port (+160) disconnected and destroyed (0x13484, 0x134e0); the handle's lock (+152) goes with
	// the object (0x135d4)
	p.queue.reset();
	p.made = false;
	p.kept = false;
}

void lv2_storage_set_medium_polling_interval(lv2_storage_medium_port& p, u32 interval)
{
	// 0x279048 with request 6: the device found by the handle's session (0x277eb4), which a handle has from its open
	// to its close; then 0x2817e8 with code 85 puts request 7 (+200 the interval) on the device's scheduler and waits
	// for it (0x2852e8). Its dispatch keeps the interval at the wrapper's +136 and ends the request with 0 (0x284ef0
	// -> 0x284f3c).
	auto& m = g_fxo->get<lv2_storage_manager>();
	lv1_wrapper* w = nullptr;
	{
		std::lock_guard lock(m.mutex);

		if (const auto found = m.devices.find(p.device_id & ~(u64{0xff} << 32)); found != m.devices.end())
		{
			w = found->second.wrapper;
		}
	}

	if (!w)
	{
		fmt::throw_exception("lv2 storage: polling interval for device 0x%x, which has no session", p.device_id);
	}

	std::promise<void> done;

	w->schedule([w, interval, &done]()
	{
		w->poll_interval = interval;
		lv2_lv1.notice("lv2 storage: device 0x%x polls its medium every %u us", w->device_id, interval);
		w->request_ended();
		done.set_value();
	}, &p);

	done.get_future().wait();
}

u32 lv2_storage_configure_medium_event(lv2_storage_medium_port* port, u32 equeue_id, u32& port_id)
{
	auto& m = g_fxo->get<lv2_storage_manager>();
	lv2_storage_medium_port& p = port ? *port : m.own;

	// 0x27f76c: the port made once (0x13078, name 0). APPROXIMATION (lv1.md, "The GameOS on lv1"): what the call returns
	// for it is the low word of the kernel port object's address, which the model does not have; it gives a number
	// of its own.
	{
		std::lock_guard lock(m.mutex);
		std::lock_guard port_lock(p.mutex);

		if (!p.made)
		{
			p.made = true;
			p.id = m.next_port++;
		}
	}

	// The event queue by id (0x12410, object type 141)
	const auto queue = idm::get_unlocked<lv2_obj, lv2_event_queue>(equeue_id);

	if (!queue)
	{
		return CELL_ESRCH;
	}

	{
		std::lock_guard port_lock(p.mutex);

		// Connected (0x13558); a port already connected keeps its queue (the error is taken as success, 0x27f8bc)
		if (!p.queue)
		{
			p.queue = queue;
		}

		port_id = p.id;
	}

	// The manager's own object, the first time (+16 0 and +248 0; the listener is kept at +248): 0x99060 adds a
	// listener on config service 1 at level 1, whose callbacks (.opd pair 0x365e38) give the own object event 257
	// (0x27dff0) for a service registered and 258 (0x27dfd4) for one unregistered, with data 0 and the service's data
	// (device id | region << 32) as the device. The services registered before it are replayed to it.
	bool listen = false;

	if (!port)
	{
		std::lock_guard lock(m.mutex);
		listen = !std::exchange(m.own_listening, true);
	}

	if (listen)
	{
		g_fxo->get<lv2_config_service_kernel>().add_listener(
		{
			.id = 1,
			.level = 1,
			.registered = [&own = m.own](u64, u64 data) { medium_port_event(own, 257, 0, data); },
			.unregistered = [&own = m.own](u64, u64 data) { medium_port_event(own, 258, 0, data); },
		});
	}

	// Then a kept event is sent
	std::lock_guard port_lock(p.mutex);

	if (std::exchange(p.kept, false))
	{
		lv2_lv1.notice("lv2 storage: kept event %u (data 0x%x) for device 0x%x sent on port %u", p.kept_event, p.kept_data, p.kept_device, p.id);
		p.queue->send(0, p.kept_event, p.kept_data, p.kept_device);
	}

	return 0;
}

s32 lv2_storage_error(s32 error)
{
	// 0x27cfe8: the table at 0x27d028, by error + 24
	static constexpr u32 table[24] =
	{
		0x80010009, 0x80010002, 0, 0x8001000a, 0x80010014, 0x80010013, 0x80010002, 0x80010011,
		0x80010010, 0x80010001, 0x80010006, 0x8001002b, 0x8001000c, 0x8001000b, 0x8001000a, 0x80010009,
		0x80010009, 0x80010002, 0x80010002, 0x80010002, 0x80010004, 0x80010003, 0x80010002, 0x8001002f,
	};

	if ((static_cast<u32>(error) & 0xffff0000) == 0x80010000 || error < -24 || error > -1 || !table[error + 24])
	{
		return error;
	}

	return static_cast<s32>(table[error + 24]);
}

s32 lv2_storage_get_device_info(u64 device_id, lv2_storage_region_info& info)
{
	auto& m = g_fxo->get<lv2_storage_manager>();
	std::unique_lock lock(m.mutex);

	// 0x279b00
	lv1_wrapper* const w_ptr = storage_find_region(m, device_id);

	if (!w_ptr)
	{
		return -5;
	}

	lv1_wrapper& w = *w_ptr;
	const u32 region = static_cast<u32>(device_id >> 32) & 0xff;
	lock.unlock();

	// 0x278204 copies the record under its lock: +16 sectors, +32 block size, then the flags +52, +53, +53, +59,
	// +57, +58, 0, +60
	std::lock_guard wrapper_lock(w.mutex);
	const auto& r = w.records[region];
	info.sectors = r.sectors;
	info.block_size = r.block_size;
	const u8 flags[8] = {r.b52, r.b53, r.b53, r.b59, r.b57, r.b58, 0, r.b60};
	std::memcpy(info.flags, flags, sizeof(flags));
	return 0;
}

void lv2_storage_get_device_config(u32& storages, u32& devices)
{
	auto& m = g_fxo->get<lv2_storage_manager>();
	std::lock_guard lock(m.mutex);

	storages = static_cast<u32>(m.order.size());
	devices = m.region_count;
}

s32 lv2_storage_report_devices(u32 storages, u32 start, u32 count, std::vector<u64>& ids)
{
	auto& m = g_fxo->get<lv2_storage_manager>();
	std::lock_guard lock(m.mutex);

	if (storages != m.order.size())
	{
		return -5;
	}

	if (count == 0 || u64{start} + count > m.region_count)
	{
		return -2;
	}

	// The list from its head (the last device registered), each device's regions in order, the first start skipped
	u32 skip = start;

	for (auto it = m.order.rbegin(); it != m.order.rend() && ids.size() < count; ++it)
	{
		for (u32 i = 0; i < m.devices.at(*it).regions && ids.size() < count; i++)
		{
			if (skip)
			{
				skip--;
				continue;
			}

			ids.push_back(*it | u64{i} << 32);
		}
	}

	return 0;
}

lv2_io_pages lv2_lv1_take_io_pages(u64 size, u64 page_size)
{
	if (page_size > 0x10000)
	{
		fmt::throw_exception("lv2: io buffer pages of 0x%x bytes have not been followed", page_size);
	}

	auto& pool = g_fxo->get<lv2_io_page_pool>();
	std::lock_guard lock(pool.mutex);

	size = utils::align<u64>(size, 0x10000);

	const auto take = [&](lv2_io_page_pool::region& r) -> lv2_io_pages
	{
		for (auto it = r.free.begin(); it != r.free.end(); ++it)
		{
			if (it->second >= size)
			{
				const u64 offset = it->first;
				const u64 left = it->second - size;
				r.free.erase(it);

				if (left)
				{
					r.free.emplace(offset + size, left);
				}

				return {r.lpar + offset, ensure(lv1_memory_address(r.lpar + offset)).value()};
			}
		}

		return {};
	};

	for (auto& r : pool.regions)
	{
		if (const auto pages = take(r); pages.lpar)
		{
			return pages;
		}
	}

	const u64 region_size = std::max<u64>(size, 0x100000);
	u64 lpar = 0;

	if (const u64 status = hcall(hv_allocate_memory, {region_size, 16, 0, 0}, &lpar))
	{
		lv2_lv1.error("lv1_allocate_memory(0x%x) for io buffer pages failed (0x%x)", region_size, status);
		return {};
	}

	auto& r = pool.regions.emplace_back();
	r.lpar = lpar;
	r.size = region_size;
	r.free.emplace(0, region_size);
	return take(r);
}

void lv2_lv1_give_back_io_pages(const lv2_io_pages& pages, u64 size)
{
	auto& pool = g_fxo->get<lv2_io_page_pool>();
	std::lock_guard lock(pool.mutex);

	size = utils::align<u64>(size, 0x10000);

	for (auto& r : pool.regions)
	{
		if (pages.lpar < r.lpar || pages.lpar - r.lpar >= r.size)
		{
			continue;
		}

		u64 offset = pages.lpar - r.lpar;

		// Joined with the free extents on either side
		if (const auto next = r.free.find(offset + size); next != r.free.end())
		{
			size += next->second;
			r.free.erase(next);
		}

		if (auto prev = r.free.lower_bound(offset); prev != r.free.begin() && (--prev)->first + prev->second == offset)
		{
			offset = prev->first;
			size += prev->second;
			r.free.erase(prev);
		}

		r.free.emplace(offset, size);
		return;
	}

	fmt::throw_exception("lv2: io buffer pages at 0x%x are not the pool's", pages.lpar);
}

u32 lv2_storage_async_configure(lv2_storage_medium_port& p, u32 io_buf, u32 equeue_id, bool configure, u32& out)
{
	auto& m = g_fxo->get<lv2_storage_manager>();

	if (!configure)
	{
		// 0x27f0c4: the configuration of the io buffer (+56), under the handle's lock (+152), CELL_ENOENT without
		// one. Its port is disconnected and destroyed (0x13484, 0x134e0); the io buffer, if it still exists, is no
		// longer held (0x92380) and its pages are taken back from the device (0x279888, whose result is not looked
		// at); the configuration leaves the list.
		std::lock_guard lock(p.mutex);

		const auto found = std::find_if(p.async_configs.begin(), p.async_configs.end(), [&](const auto& c) { return c.io_buf == io_buf; });

		if (found == p.async_configs.end())
		{
			return CELL_ENOENT;
		}

		if (const auto io = idm::get_unlocked<lv2_io_buf>(io_buf))
		{
			u64 lpar = 0;
			{
				std::lock_guard io_lock(io->mutex);
				io->in_use = false;
				lpar = io->lpar;
			}

			storage_take_back_io_pages(p.device_id, lpar);
		}

		lv2_lv1.notice("lv2 storage: async configuration of io buffer 0x%x for device 0x%x taken down (port %u)", io_buf, p.device_id, found->port_id);
		p.async_configs.erase(found);
		return 0;
	}

	// 0x27f028: the io buffer (object type 68); 0x9233c refuses one whose pages were not set up (+8, 0x8001000f,
	// which sys_io_buffer_create never leaves in the model), marks it held (+128) and gives the pages' address (+136)
	// and size (the count +16 times the stride +144)
	const auto io = idm::get_unlocked<lv2_io_buf>(io_buf);

	if (!io)
	{
		return CELL_ESRCH;
	}

	u64 pages = 0, size = 0, page_size = 0;
	{
		std::lock_guard io_lock(io->mutex);
		io->in_use = true;
		pages = io->lpar;
		size = io->block_count * io->stride;
		page_size = io->page_size;
	}

	// 0x2799bc gives the pages to the device of the handle (+8), CELL_EKRESOURCE when it fails for any reason. From
	// here a failure takes them back (0x279888) but leaves the io buffer held.
	if (storage_give_io_pages(p.device_id, pages, size, page_size))
	{
		return CELL_EKRESOURCE;
	}

	// The port (0x13078, name 0), then the event queue (object type 141) it is connected to (0x13558). APPROXIMATION
	// (lv1.md, "The GameOS on lv1"): what the call returns is the low word of the kernel port object's address, which
	// the model does not have; it gives a number of its own.
	const auto queue = idm::get_unlocked<lv2_obj, lv2_event_queue>(equeue_id);

	if (!queue)
	{
		storage_take_back_io_pages(p.device_id, pages);
		return CELL_ESRCH;
	}

	u32 port_id = 0;
	{
		std::lock_guard lock(m.mutex);
		port_id = m.next_port++;
	}

	// The configuration (64 bytes) at the end of the handle's list (+40), under its lock
	{
		std::lock_guard lock(p.mutex);
		p.async_configs.push_back({io_buf, port_id, queue});
	}

	lv2_lv1.notice("lv2 storage: async configuration of io buffer 0x%x for device 0x%x on port %u", io_buf, p.device_id, port_id);
	out = port_id;
	return 0;
}

u32 lv2_storage_async_send_device_command(const std::shared_ptr<lv2_storage_medium_port>& port, u32 cmd, u32 in, u64 inlen, u32 out, u64 outlen, u64 tag)
{
	auto& m = g_fxo->get<lv2_storage_manager>();
	lv2_storage_medium_port& p = *port;

	// 0x27e230: the first configuration (+40) whose io buffer has a used block at the address; the search ends
	// with none when a configuration's io buffer no longer exists. CELL_ENOENT without one, CELL_ENOMEM when the
	// block has fewer bytes left than asked; in first, then out.
	const auto find = [&](u32 addr, u64& real, u64& avail) -> std::optional<u32>
	{
		std::vector<u32> bufs;
		{
			std::lock_guard lock(p.mutex);

			for (const auto& c : p.async_configs)
			{
				bufs.push_back(c.io_buf);
			}
		}

		for (const u32 id : bufs)
		{
			const auto io = idm::get_unlocked<lv2_io_buf>(id);

			if (!io)
			{
				return std::nullopt;
			}

			if (io->find_used(addr, real, avail))
			{
				return id;
			}
		}

		return std::nullopt;
	};

	u64 in_real = 0, in_avail = 0, out_real = 0, out_avail = 0;

	if (!find(in, in_real, in_avail))
	{
		return CELL_ENOENT;
	}

	if (in_avail < inlen)
	{
		return CELL_ENOMEM;
	}

	const auto out_config = find(out, out_real, out_avail);

	if (!out_config)
	{
		return CELL_ENOENT;
	}

	if (out_avail < outlen)
	{
		return CELL_ENOMEM;
	}

	// 0x27d218: the tag kept with out's configuration, under the handle's lock (+152); a tag already there (or a full
	// table) is CELL_EBUSY
	{
		std::lock_guard lock(p.mutex);

		if (!p.async_tags.emplace(tag, *out_config).second)
		{
			return CELL_EBUSY;
		}
	}

	// 0x277f80: the device record of the handle (0x277eb4, -5 without one, after which the tag is dropped and the
	// error goes through 0x27cfe8)
	lv1_wrapper* w = nullptr;
	{
		std::lock_guard lock(m.mutex);

		if (const auto found = m.devices.find(p.device_id & ~(u64{0xff} << 32)); found != m.devices.end())
		{
			w = found->second.wrapper;
		}
	}

	if (!w)
	{
		std::lock_guard lock(p.mutex);
		p.async_tags.erase(tag);
		return static_cast<u32>(lv2_storage_error(-5));
	}

	lv2_lv1.notice("lv2 storage: async command 0x%x of device 0x%x (tag 0x%x, in 0x%x bytes at 0x%x, out 0x%x bytes at 0x%x)", cmd, p.device_id, tag, inlen, in_real, outlen, out_real);
	// 0x281634: a request of type 4 for the device's scheduler (0x2806dc)
	w->schedule([w, cmd, in_real, inlen, out_real, outlen, port, tag]()
	{
		w->send_async_command(cmd, in_real, static_cast<u32>(inlen), out_real, static_cast<u32>(outlen), port, tag);
	}, port.get());

	return 0;
}

namespace
{
	// lv2 4.93's virtual UART port (built for a port number by 0x169b0, the number at +0): the interrupt mask it set
	// (+400), the sizes lv1 gave (+392 its receive buffer, +384 the peer's), and whether a receive or a transmit
	// interrupt came since a reader or a writer started waiting (+136 and +140, their waiters at +328 and +272)
	struct lv2_vuart_port
	{
		u64 port = 0;
		std::mutex mask_mutex; // 0x16198 / 0x15f64
		std::mutex write_mutex; // 0x16154 / 0x15eb0
		u64 interrupt_mask = 0;
		u64 rx_buffer_size = 0;
		u64 peer_rx_buffer_size = 0;
		atomic_t<u32> rx_ready{0};
		atomic_t<u32> tx_ready{0};

		u64 get_param(u64 param)
		{
			u64 value = 0;

			if (const u64 status = hcall(hv_get_virtual_uart_param, {port, param}, &value))
			{
				fmt::throw_exception("lv2: lv1_get_virtual_uart_param(%u, %u) failed (0x%x)", port, param, status);
			}

			return value;
		}

		// lv1_set_virtual_uart_param(port, 2, mask) with the mask's three bits; lv2 stops on a failure other than
		// NO_ENTRY (0x16b08, 0x17364, 0x17610), which the model's lv1 does not give for a port it has
		void store_mask(u64 mask)
		{
			interrupt_mask = mask & 7;

			if (const u64 status = hcall(hv_set_virtual_uart_param, {port, 2, interrupt_mask}))
			{
				fmt::throw_exception("lv2: lv1_set_virtual_uart_param(%u, 2, 0x%x) failed (0x%x)", port, interrupt_mask, status);
			}
		}

		// 0x16a88: bits added to the mask
		void enable(u64 bits)
		{
			std::lock_guard lock(mask_mutex);
			store_mask(interrupt_mask | (bits & 7));
		}

		// 0x172e4: the mask kept to the bits given
		void keep(u64 bits)
		{
			std::lock_guard lock(mask_mutex);
			store_mask(interrupt_mask & bits);
		}

		// 0x17708: the sizes from lv1 (parameters 3 and 5), then the transmit trigger at the peer's size - 1, the
		// receive trigger at the port's size - 1 (an interrupt for any byte received, Linux's rx trigger "size - n")
		// and the mask cleared (0x17644 -> 0x17598). lv2's caller tries ten times, 100 ms apart, while lv1 answers
		// NO_ENTRY (0x2641ec..0x264220), which the model's lv1 does not for a port it has.
		void initialize()
		{
			rx_buffer_size = get_param(3);
			peer_rx_buffer_size = get_param(5);

			for (const auto& [param, value] : {std::pair<u64, u64>{0, peer_rx_buffer_size - 1}, {1, rx_buffer_size - 1}})
			{
				if (const u64 status = hcall(hv_set_virtual_uart_param, {port, param, value}))
				{
					fmt::throw_exception("lv2: lv1_set_virtual_uart_param(%u, %u, 0x%x) failed (0x%x)", port, param, value, status);
				}
			}

			std::lock_guard lock(mask_mutex);
			store_mask(0);
		}

		// The port's interrupt (0x174b8): the status (parameter 7); a status of 8 alone keeps the mask as it is
		// (0x17578); then, of the bits the mask lets through, transmit (0x17398: unless the peer's buffer is full,
		// parameter 6 against its size, the transmit bit leaves the mask and the writers are woken), receive
		// (0x17434: the receive bit leaves the mask and the readers are woken; the port's callback at +472 is not set
		// for the system manager) and bit 4, which stops lv2 (0x17590)
		void interrupt()
		{
			u64 status = get_param(7);

			if (status == 8)
			{
				keep(7);
			}

			status &= interrupt_mask;

			if (status & 1 && get_param(6) != peer_rx_buffer_size)
			{
				keep(~u64{1});
				tx_ready = 1;
				tx_ready.notify_all();
			}

			if (status & 2)
			{
				keep(~u64{2});
				rx_ready = 1;
				rx_ready.notify_all();
			}

			if (status & 4)
			{
				fmt::throw_exception("lv2: virtual UART port %u: interrupt status 0x%x", port, status);
			}
		}

		// 0x16b3c ("_receive"): what lv1 holds, up to size bytes; with nothing there the receive bit joins the mask
		// and the reader waits for the interrupt, then reads again. Returns 0 when the emulation stops.
		u64 read_chunk(u64 lpar, u64 size)
		{
			while (thread_ctrl::state() != thread_state::aborting)
			{
				u64 count = 0;

				if (const u64 status = hcall(hv_read_virtual_uart, {port, lpar, size}, &count))
				{
					fmt::throw_exception("lv2: lv1_read_virtual_uart(%u, 0x%x, 0x%x) failed (0x%x)", port, lpar, size, status);
				}

				if (count)
				{
					return count;
				}

				rx_ready = 0;

				while (!rx_ready && thread_ctrl::state() != thread_state::aborting)
				{
					enable(2);
					thread_ctrl::wait_on(rx_ready, 0);
				}
			}

			return 0;
		}

		// 0x16f90: as much as lv1 takes, waiting for the transmit interrupt while it takes nothing
		u64 write_chunk(u64 lpar, u64 size)
		{
			while (true)
			{
				u64 count = 0;

				if (const u64 status = hcall(hv_write_virtual_uart, {port, lpar, size}, &count))
				{
					fmt::throw_exception("lv2: lv1_write_virtual_uart(%u, 0x%x, 0x%x) failed (0x%x)", port, lpar, size, status);
				}

				if (count)
				{
					return count;
				}

				tx_ready = 0;

				while (!tx_ready)
				{
					enable(1);
					thread_ctrl::wait_on(tx_ready, 0);
				}
			}
		}

		// 0x16cc8 and 0x17090: the buffer page by page (lv2 turns each 4 KB page of its kernel address into a logical
		// partition address, 0x1631c), until all of it is read or written
		bool transfer(u64 lpar, u64 size, bool write)
		{
			std::unique_lock lock(write_mutex, std::defer_lock);

			if (write)
			{
				lock.lock();
			}

			for (u64 done = 0; done < size;)
			{
				const u64 chunk = std::min(size - done, 0x1000 - (lpar + done) % 0x1000);
				const u64 count = write ? write_chunk(lpar + done, chunk) : read_chunk(lpar + done, chunk);

				if (!count)
				{
					return false;
				}

				done += count;
			}

			return true;
		}
	};

	// lv2 4.93's virtual UART interrupt (its object at 0x37dc40, set up at boot by 0x17c8c -> 0x17ad0): a 32-byte bitmap
	// in kernel memory (+40) given to lv1_configure_virtual_uart_irq, the outlet it returns (+8) on a plug of the PPE
	// thread (0x8728) with the kernel interrupt thread "_uart_interrupt_handler", and up to four ports that take it
	// (+72, 16 bytes each, their number at +136; 0x17908 refuses a fifth with 0x80010001)
	struct lv2_vuart_interrupt
	{
		u64 bitmap = 0;
		u64 outlet = 0;
		u32 plug = 0;
		shared_mutex mutex;
		std::vector<lv2_vuart_port*> ports;

		void initialize()
		{
			bitmap = kernel_alloc(32);
			std::memset(kernel_ptr(bitmap), 0, 32);

			if (const u64 status = hcall(hv_configure_virtual_uart_irq, {bitmap}, &outlet))
			{
				fmt::throw_exception("lv2: lv1_configure_virtual_uart_irq(0x%x) failed (0x%x)", bitmap, status);
			}

			if (const s64 status = lv2_lv1_connect_interrupt_thread(outlet, "_uart_interrupt_handler", [this]() { handle(); }, plug))
			{
				fmt::throw_exception("lv2: attaching _uart_interrupt_handler failed (0x%x)", status);
			}
		}

		void add(lv2_vuart_port& port)
		{
			std::lock_guard lock(mutex);
			ensure(ports.size() < 4);
			ports.push_back(&port);
		}

		// 0x179e0: each port whose bit is set (port n at bit 63 - n % 64 of doubleword n / 64) takes the interrupt
		void handle()
		{
			reader_lock lock(mutex);

			for (lv2_vuart_port* port : ports)
			{
				const u64 word = kernel_ptr<be_t<u64>>(bitmap + port->port / 64 * 8)[0];

				if (word & (u64{1} << 63 >> (port->port % 64)))
				{
					port->interrupt();
				}
			}
		}
	};

	// lv2 4.93's system manager (its object at 0x474c38, built by 0x264378 and started by 0x2641c4 during the boot,
	// 0x26550c): virtual UART port 2 at +8, whose peer is lparmgr (lv1 process 1), and the thread "_sysm_proxy" that
	// reads its messages (0x264b68). The messages are Linux's struct ps3_sys_manager_header (16 bytes: version 1, header
	// size 16, payload size, service id, request tag) and the payload.
	//
	// Not modelled: service 8 with the attributes 0x1f that lv2's boot sends later (0x26559c -> 0x263e60), after which
	// lparmgr would send the partition its events (services 4, 20 and the others of 0x264c70, not followed); and the
	// check at 0x2642d8 (0x22a338), after which lv2 sets the next operation 0x200 and sends it at once.
	struct lv2_sysmgr
	{
		struct proxy_context
		{
			lv2_sysmgr* sysmgr;

			void operator()()
			{
				sysmgr->proxy();
			}
		};

		lv2_vuart_port port{.port = 2};
		lv2_vuart_interrupt irq;
		u64 rx_buffer = 0;
		u64 tx_buffer = 0;
		std::mutex tx_mutex;

		// The next operation (+2061) and the operating system (+2060) lv2 asks for, and the word it sends with them
		// (+2052, 0 from 0x2643bc)
		atomic_t<u8> next_op{0};
		atomic_t<u8> next_os{0};

		// The kernel's shutdown has started (0x475621)
		atomic_t<bool> shutting_down{false};

		// What lparmgr answered (0x261a94, 0x261ac0): the boot parameters of service 11 (A at +2032, B at +2033, D at
		// +2040, C at +2048) and the inter-lpar parameter of service 10 (+488, its size at +2024, at most 0x600
		// bytes), and the events their arrival sets (+2320: 1 and 2), which stay set
		std::mutex param_mutex;
		std::condition_variable param_cv;
		u64 events = 0;
		u8 boot_a = 0;
		u8 boot_b = 0;
		u32 boot_c = 0;
		u64 boot_d = 0;
		std::vector<u8> inter_lpar_parameter;

		void set_events(u64 bits)
		{
			std::lock_guard lock(param_mutex);
			events |= bits;
			param_cv.notify_all();
		}

		// 0x261b24: waits up to 10 seconds (the callers' 0x989680 microseconds) for the events; 0x8001000b when they
		// do not come
		bool wait_events(u64 bits, std::unique_lock<std::mutex>& lock)
		{
			return param_cv.wait_for(lock, std::chrono::seconds(10), [&]() { return (events & bits) != 0; });
		}

		std::unique_ptr<named_thread<proxy_context>> thread;

		lv2_sysmgr() = default;

		~lv2_sysmgr()
		{
			thread.reset();
		}

		void start()
		{
			// 0x17c8c, earlier in the boot than the system manager
			irq.initialize();

			// A message's header and at most 0x608 bytes of payload (0x264bec), and the largest message lv2 sends
			// (service 10 with 0x600 bytes, 0x264798)
			rx_buffer = kernel_alloc(0x618);
			tx_buffer = kernel_alloc(0x618);

			port.initialize();
			irq.add(port);
			thread = std::make_unique<named_thread<proxy_context>>("_sysm_proxy", proxy_context{this});

			// 0x265518..0x265530: service 9 (0x2646d8: {1, operation}, 8 bytes) asking lparmgr for the boot
			// parameters (operation 2) and then the inter-lpar parameter (operation 1)
			for (const u8 op : {2, 1})
			{
				u8 request[8]{1, op};
				send(9, request);
			}
		}

		// 0x261e84: a message written whole to the port
		void send(u16 service, std::span<const u8> payload, std::span<const u8> data = {})
		{
			std::lock_guard lock(tx_mutex);
			const std::span<u8> out(kernel_ptr(tx_buffer), 0x618);
			const u32 size = static_cast<u32>(payload.size() + data.size());
			ensure(16 + size <= 0x618);

			std::memset(out.data(), 0, 16);
			out[0] = 1;
			out[1] = 16;
			write_to_ptr<be_t<u32>>(out, 4, size);
			write_to_ptr<be_t<u16>>(out, 8, service);
			std::memcpy(out.data() + 16, payload.data(), payload.size());

			if (!data.empty())
			{
				std::memcpy(out.data() + 16 + payload.size(), data.data(), data.size());
			}

			lv2_lv1.notice("System manager: service %u to lparmgr, 0x%x bytes", service, size);
			ensure(port.transfer(tx_buffer, 16 + size, true));
		}

		// 0x264b68: a header (its header size has to be 16, 0x264be0, else 0x2618a0, which has not been followed), then
		// the payload (one above 0x608 bytes is read and dropped, 0x264d5c), dispatched on the service id
		void proxy()
		{
			while (thread_ctrl::state() != thread_state::aborting)
			{
				if (!port.transfer(rx_buffer, 16, false))
				{
					return;
				}

				const std::span<const u8> in(kernel_ptr(rx_buffer), 0x618);
				const u32 size = read_from_ptr<be_t<u32>>(in, 4);
				const u16 service = read_from_ptr<be_t<u16>>(in, 8);

				if (in[1] != 16 || size > 0x608)
				{
					fmt::throw_exception("lv2: system manager message with header size %u and payload 0x%x (0x2618a0, 0x16f0c) has not been followed", in[1], size);
				}

				if (size && !port.transfer(rx_buffer + 16, size, false))
				{
					return;
				}

				const std::vector<u8> payload(in.begin() + 16, in.begin() + 16 + size);
				lv2_lv1.notice("System manager: service %u from lparmgr, 0x%x bytes", service, size);

				// Services 3 to 61 go through the table at 0x264c70; the others are dropped
				switch (service)
				{
				case 3: command(payload); break;
				case 10:
				{
					// 0x261ac0: the halfword at +2 is the size, at most 0x600, of the parameter at +8
					const usz length = payload.size() < 4 ? 0 : std::min<usz>(read_from_ptr<be_t<u16>>(payload, 2), 0x600);

					if (payload.size() < 8 + length)
					{
						fmt::throw_exception("lv2: an inter-lpar parameter of 0x%x bytes in 0x%x: what lv2 copies past the message has not been determined", length, payload.size());
					}

					{
						std::lock_guard lock(param_mutex);
						inter_lpar_parameter.assign(payload.begin() + 8, payload.begin() + 8 + length);
					}

					set_events(2);
					break;
				}
				case 11:
				{
					if (payload.size() < 16)
					{
						fmt::throw_exception("lv2: boot parameters of 0x%x bytes: what lv2 reads past the message has not been determined", payload.size());
					}

					{
						std::lock_guard lock(param_mutex);
						boot_a = payload[1];
						boot_b = payload[2];
						boot_c = read_from_ptr<be_t<u32>>(payload, 4);
						boot_d = read_from_ptr<be_t<u64>>(payload, 8);
					}

					set_events(1);
					break;
				}
				case 4:
				case 20:
				case 14: case 16: case 18: case 22: case 26: case 28: case 30: case 32: case 34: case 36: case 38: case 40:
				case 44: case 46: case 48: case 50: case 52: case 54: case 56: case 58: case 60:
					fmt::throw_exception("lv2: system manager service %u from lparmgr (0x264c70) has not been followed", service);
				default: break;
				}
			}
		}

		// Service 3, a command (0x264b4c): type 1 (byte 1) is the shutdown (0x2649cc), other types are logged. lv2 waits
		// for its boot to have gone far enough (the event 4 of 0x2619e4 and the flag at 0x475620, both set at the end of
		// the boot, 0x2655b0), starts the kernel's shutdown once (0x475621) and then answers (0x263d94): the next
		// operation (service 5, 0x263d20) and the response (service 2).
		// Not modelled: the kernel's shutdown itself (0x8a688, 0x8a59c, 0x267a80, the 0x363b30 callbacks, 0x2706ac).
		void command(const std::vector<u8>& payload)
		{
			if (payload.size() < 2 || payload[1] != 1)
			{
				lv2_lv1.error("System manager: command of type %u", payload.size() < 2 ? 0 : payload[1]);
				return;
			}

			lv2_lv1.success("System manager: shutdown command from lparmgr");

			if (!shutting_down.exchange(true))
			{
				lv2_lv1.notice("System manager: the kernel's shutdown is not modelled");
			}

			// {2, operation, operating system, 0, word}, 16 bytes
			u8 next[16]{2, next_op.load(), next_os.load()};
			send(5, next);

			// {1, 0, 0, 0, type 0}, 16 bytes; lv2 leaves the bytes it does not set as its stack held them
			u8 response[16]{1};
			send(2, response);
		}
	};
}

u32 lv2_sm_shutdown(u16 op, std::span<const u8> parameter)
{
	auto& sm = g_fxo->get<lv2_sysmgr>();

	// 0x264798: service 10 with {0, type 1, length (16 bits), 0} and the parameter, at most 0x600 bytes
	if (!parameter.empty())
	{
		ensure(parameter.size() <= 0x600);
		u8 header[8]{0, 1};
		write_to_ptr<be_t<u16>>(header, 2, static_cast<u16>(parameter.size()));
		sm.send(10, header, parameter);
	}

	// 0x261648 and 0x261640: the operation's high and low bytes, then service 1 with {1, 1} (0x263e98)
	sm.next_op = static_cast<u8>(op >> 8);
	sm.next_os = static_cast<u8>(op);

	u8 request[16]{1, 1};
	sm.send(1, request);
	return 0;
}

void lv2_sm_get_params(u8& a, u8& b, u32& c, u64& d)
{
	auto& sm = g_fxo->get<lv2_sysmgr>();
	std::unique_lock lock(sm.param_mutex);

	// 0x261cec, 0x261ca0, 0x261c54, 0x261c00: each waits for lparmgr's answer and panics without it (0x26d5c8)
	if (!sm.wait_events(1, lock))
	{
		fmt::throw_exception("lv2: lparmgr did not give the boot parameters (the panic of 0x261d30)");
	}

	a = sm.boot_a;
	b = sm.boot_b;
	c = sm.boot_c;
	d = sm.boot_d;
}

s32 lv2_sm_get_inter_lpar_parameter(std::vector<u8>& out, u64 size)
{
	auto& sm = g_fxo->get<lv2_sysmgr>();
	std::unique_lock lock(sm.param_mutex);

	// 0x261d38: the wait (0x8001000b when lparmgr does not answer), then a parameter larger than the caller's buffer
	// is 0x80010002; otherwise lv2 copies it, and keeps it for the next call
	if (!sm.wait_events(2, lock))
	{
		return static_cast<s32>(0x8001000b);
	}

	if (sm.inter_lpar_parameter.size() > size)
	{
		return static_cast<s32>(0x80010002);
	}

	out = sm.inter_lpar_parameter;
	return 0;
}

u64 lv2_sm_read_hw_config(u64& config)
{
	// The node's keys as lv2 4.93 keeps them (0x2d6680): "sys" as a first key, "hw", "config" and 0
	const auto key = [](std::string_view text)
	{
		u64 value = 0;

		for (usz i = 0; i < 8; i++)
		{
			value = value << 8 | (i < text.size() ? static_cast<u8>(text[i]) : 0);
		}

		return value;
	};

	const auto r = lv1_gameos_hypercall(hv_read_repository_node, {1, key("sys") >> 32, key("hw"), key("config"), 0});
	config = r[1];
	return r[0];
}

void lv2_lv1_boot()
{
	g_fxo->get<lv2_lv1_interrupt_core>().boot();

	// lv2's storage driver starts on the interrupt core
	g_fxo->get<lv2_lv1_storage>().start();

	// The virtual UART interrupt and the system manager (0x17c8c, 0x264468)
	g_fxo->get<lv2_sysmgr>().start();
}
