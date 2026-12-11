#pragma once

#include "../CPU/CPUThread.h"
#include "../CPU/Hypervisor.h"
#include "../Memory/vm_ptr.h"
#include "Utilities/lockless.h"
#include "Utilities/BitField.h"

#include "util/logs.hpp"
#include "util/v128.hpp"

#include <unordered_map>

LOG_CHANNEL(ppu_log, "PPU");

enum class ppu_cmd : u32
{
	null,

	opcode, // Execute PPU instruction from arg
	set_gpr, // Set gpr[arg] (+1 cmd)
	set_args, // Set general-purpose args (+arg cmd)
	lle_call, // Load addr and rtoc at *arg or *gpr[arg] and execute
	hle_call, // Execute function by index (arg)
	ptr_call, // Execute function by pointer
	opd_call, // Execute function by provided rtoc and address (unlike lle_call, does not read memory)
	cia_call, // Execute from current CIA, mo GPR modification applied
	entry_call, // Load addr and rtoc from entry_func
	initialize, // ppu_initialize()
	sleep,
	reset_stack, // resets stack address
};

enum class ppu_join_status : u32
{
	joinable = 0,
	detached = 1,
	zombie = 2,
	exited = 3,
	max = 4, // Values above it indicate PPU id of joining thread
};

enum ppu_thread_status : u32
{
	PPU_THREAD_STATUS_IDLE,
	PPU_THREAD_STATUS_RUNNABLE,
	PPU_THREAD_STATUS_ONPROC,
	PPU_THREAD_STATUS_SLEEP,
	PPU_THREAD_STATUS_STOP,
	PPU_THREAD_STATUS_ZOMBIE,
	PPU_THREAD_STATUS_DELETED,
	PPU_THREAD_STATUS_UNKNOWN,
};

// Formatting helper
enum class ppu_syscall_code : u64
{
};

enum : u32
{
	ppu_stack_start_offset = 0x70,
};

// ppu function descriptor
struct ppu_func_opd_t
{
	be_t<u32> addr;
	be_t<u32> rtoc;
};

// ppu_thread constructor argument
struct ppu_thread_params
{
	vm::addr_t stack_addr;
	u32 stack_size;
	u32 tls_addr;
	ppu_func_opd_t entry;
	u64 arg0;
	u64 arg1;
};

struct cmd64
{
	u64 m_data = 0;

	constexpr cmd64() noexcept = default;

	struct pair_t
	{
		u32 arg1;
		u32 arg2;
	};

	template <typename T, typename T2 = std::common_type_t<T>>
	cmd64(const T& value)
		: m_data(std::bit_cast<u64, T2>(value))
	{
	}

	template <typename T1, typename T2>
	cmd64(const T1& arg1, const T2& arg2)
		: cmd64(pair_t{std::bit_cast<u32>(arg1), std::bit_cast<u32>(arg2)})
	{
	}

	explicit operator bool() const
	{
		return m_data != 0;
	}

	template <typename T>
	T as() const
	{
		return std::bit_cast<T>(m_data);
	}

	template <typename T>
	T arg1() const
	{
		return std::bit_cast<T>(std::bit_cast<pair_t>(m_data).arg1);
	}

	template <typename T>
	T arg2() const
	{
		return std::bit_cast<T>(std::bit_cast<pair_t>(m_data).arg2);
	}
};

enum class ppu_debugger_mode : u32
{
	_default,
	is_decimal,

	max_mode,
};

// Machine State Register bits (PowerPC Operating Environment Architecture Book III v2.02 2.2.3, and VEC
// from the Vector/SIMD Multimedia Extension PEM 2.4.1), as masks of the 64-bit register
namespace ppu_msr
{
	constexpr u64 sf = 1ull << 63; // 64-bit mode
	constexpr u64 hv = 1ull << 60; // Hypervisor state
	constexpr u64 vec = 1ull << 25; // Vector unit available
	constexpr u64 ee = 1ull << 15; // External and Decrementer interrupts enabled
	constexpr u64 pr = 1ull << 14; // Problem state
	constexpr u64 fp = 1ull << 13; // Floating-point available
	constexpr u64 me = 1ull << 12; // Machine check enable
	constexpr u64 fe0 = 1ull << 11; // Floating-point exception mode 0
	constexpr u64 se = 1ull << 10; // Single-step trace
	constexpr u64 be = 1ull << 9; // Branch trace
	constexpr u64 fe1 = 1ull << 8; // Floating-point exception mode 1
	constexpr u64 ir = 1ull << 5; // Instruction relocation
	constexpr u64 dr = 1ull << 4; // Data relocation
	constexpr u64 pmm = 1ull << 2; // Performance monitor mark
	constexpr u64 ri = 1ull << 1; // Recoverable interrupt
	constexpr u64 le = 1ull << 0; // Little-endian mode

	// Bits 33:36 and 42:47 of SRR1, which an interrupt fills with its own cause information instead of
	// copying the MSR (Book III v2.02 5.4); zero for External, Decrementer and System Call interrupts
	constexpr u64 srr1_cause_bits = (0xfull << (63 - 36)) | (0x3full << (63 - 47));
}

// Supervisor state of a PPE hardware thread (PowerPC Operating Environment Architecture Book III v2.02,
// Cell Broadband Engine Registers v1.5). Only a thread running an lv1 guest operating system has it:
// such a guest (ps2_emu.self) executes in supervisor state and takes its own interrupts, while threads
// of GameOS processes run in problem state and never see any of this.
struct ppu_supervisor_state
{
	u64 msr = 0; // Machine State Register
	u64 srr0 = 0; // Machine Status Save/Restore Register 0
	u64 srr1 = 0; // Machine Status Save/Restore Register 1
	u64 sprg[3]{}; // SPRG0-SPRG2, the software-use SPRs the guest image touches
	u64 dsisr = 0; // Data Storage Interrupt Status Register
	u64 dar = 0; // Data Address Register

	// PPE hardware thread number, reported through CTRL[CT]
	u32 hw_thread = 0;

	// The Decrementer counts down at the timebase frequency (Book III 6.3), so it is kept as the value
	// written by the last mtspr DEC and the timebase at that moment. lv1_load_guest_os sets the value the
	// thread enters the partition with, the one lv1 computes from its deadline for the thread.
	u32 dec_value = 0x7fffffff;
	u64 dec_timebase = 0;

	// The host's time stamp counter at or before which DEC cannot have gone negative, so that the interpreter can
	// look at the Decrementer before every instruction without reading the timebase (ppu_supervisor_check_interrupts
	// sets it; 0 makes the next instruction look)
	u64 dec_tsc_deadline = 0;

	// External interrupt condition raised by lv1 (virtual interrupt plugs), taken at 0x500 while MSR[EE]=1
	atomic_t<u32> external_pending{0};

	// The Segment Lookaside Buffer (Book III v2.02 4.4.3, 64 entries on the PPE): each entry as slbmte wrote
	// it, the ESID data without the index and the VSID data
	struct slb_entry
	{
		u64 esid_data = 0;
		u64 vsid_data = 0;
	};

	std::array<slb_entry, 64> slb{};

	// Translations already made, effective page (4 KB) to emulator address, kept until the SLB or the
	// hash table changes (the TLB and ERATs of the model)
	std::unordered_map<u64, u32> translations;
	u64 translations_generation = 0;

	// A direct-mapped cache in front of that map, the model's own: effective page + 1 (0: empty) and the
	// emulator page with bit 0 set if stores may use it. It holds only memory pages, never device windows.
	static constexpr u32 tlb_size = 256;
	std::array<u64, tlb_size> tlb_tag{};
	std::array<u32, tlb_size> tlb_page{};

	// Times the translations were dropped (the SLB or the hash table changed)
	u64 flushes = 0;

	void flush_translations()
	{
		translations.clear();
		tlb_tag.fill(0);
		flushes++;
	}

	// Device registers are not memory: a load from a device window reads the registers into a scratch page
	// before the instruction, and a store is handed to the device from that page once the instruction is done
	u32 mmio_scratch = 0;

	struct mmio_store
	{
		u64 lpar_addr;
		u32 addr;
		u32 size;
	};

	std::vector<mmio_store> mmio_stores;

	// The address of the guest's diagnostic print routine (lv1_guest_print), 0 if it has none
	u32 print_addr = 0;

	u32 read_dec(u64 timebase) const
	{
		return dec_value - static_cast<u32>(timebase - dec_timebase);
	}

	void write_dec(u32 value, u64 timebase)
	{
		dec_value = value;
		dec_timebase = timebase;
		dec_tsc_deadline = 0;
	}

	// A Decrementer exception exists while bit 0 of DEC is set (Book III 6.3)
	bool dec_exception(u64 timebase) const
	{
		return static_cast<s32>(read_dec(timebase)) < 0;
	}
};

class ppu_thread;

// A storage interrupt the address translation of a supervisor thread raises (Book III v2.02 5.5.3 to 5.5.6):
// the vector, and DAR and DSISR for the data ones, SRR1's cause bits for the instruction ones
struct ppu_storage_interrupt
{
	u32 vector;
	u64 dar = 0;
	u64 dsisr = 0;
	u64 srr1_cause = 0;
};

// The emulator address of an effective address a supervisor thread accesses for data, or of the
// instruction it fetches. Throws ppu_storage_interrupt when the translation fails. Defined at the end of this
// header; ppu_supervisor_translate_slow is the whole translation (PPUThread.cpp).
u32 ppu_supervisor_translate(ppu_thread& ppu, u64 ea, u32 size, bool store, bool fetch = false);
u32 ppu_supervisor_translate_slow(ppu_thread& ppu, u64 ea, u32 size, bool store, bool fetch);

// Bumped by lv1 whenever the hash table may translate differently (lv1.cpp)
extern atomic_t<u64> g_lv1_htab_generation;

// Take an External (0x500), Decrementer (0x900) or System Call (0xc00) interrupt on a supervisor thread,
// resuming at return_addr afterwards
void ppu_supervisor_interrupt(ppu_thread& ppu, u32 vector, u64 return_addr);

// Take the pending External or Decrementer interrupt if MSR[EE] allows it. next_addr is the address of
// the instruction that would execute next. Returns true if an interrupt was taken.
bool ppu_supervisor_check_interrupts(ppu_thread& ppu, u64 next_addr);

class ppu_thread : public cpu_thread
{
public:
	static const u32 id_base = 0x01000000; // TODO (used to determine thread type)
	static const u32 id_step = 1;
	static const u32 id_count = 100;
	static constexpr std::pair<u32, u32> id_invl_range = {12, 12};

	virtual void dump_regs(std::string&, std::any& custom_data) const override;
	virtual std::string dump_callstack() const override;
	virtual std::vector<std::pair<u32, u32>> dump_callstack_list() const override;
	virtual void dump_misc(std::string& ret, std::any& custom_data) const override;
	virtual void dump_all(std::string&) const override;
	virtual void cpu_task() override final;
	virtual void cpu_sleep() override;
	virtual void cpu_on_stop() override;
	virtual void cpu_wait(bs_t<cpu_flag> old) override;
	virtual ~ppu_thread() override;

	SAVESTATE_INIT_POS(3);

	ppu_thread(const ppu_thread_params&, std::string_view name, u32 prio, int detached = 0);
	ppu_thread(utils::serial& ar);
	ppu_thread(const ppu_thread&) = delete;
	ppu_thread& operator=(const ppu_thread&) = delete;
	bool savable() const;
	void serialize_common(utils::serial& ar);
	void save(utils::serial& ar);

	using cpu_thread::operator=;

	u64 gpr[32] = {}; // General-Purpose Registers
	f64 fpr[32] = {}; // Floating Point Registers
	v128 vr[32] = {}; // Vector Registers

	union alignas(16) cr_bits
	{
		u8 bits[32];
		u32 fields[8];

		u8& operator [](usz i)
		{
			return bits[i];
		}

		// Pack CR bits
		u32 pack() const
		{
			u32 result{};

			for (u32 bit : bits)
			{
				result <<= 1;
				result |= bit;
			}

			return result;
		}

		// Unpack CR bits
		void unpack(u32 value)
		{
			for (u8& b : bits)
			{
				b = !!(value & (1u << 31));
				value <<= 1;
			}
		}
	};

	cr_bits cr{}; // Condition Registers (unpacked)

	// Floating-Point Status and Control Register (unpacked)
	union
	{
		struct
		{
			// TODO
			bool _start[16];
			bool fl; // FPCC.FL
			bool fg; // FPCC.FG
			bool fe; // FPCC.FE
			bool fu; // FPCC.FU
			bool _end[12];
		};

		u32 fields[8];
		cr_bits bits;
	}
	fpscr{};

	u64 lr{}; // Link Register
	u64 ctr{}; // Counter Register
	u32 vrsave{0xffffffff}; // VR Save Register
	u32 cia{}; // Current Instruction Address

	// Fixed-Point Exception Register (abstract representation)
	struct
	{
		ENABLE_BITWISE_SERIALIZATION;

		bool so{}; // Summary Overflow
		bool ov{}; // Overflow
		bool ca{}; // Carry
		u8 cnt{};  // 0..6
	}
	xer;

	/*
		Non-Java. A mode control bit that determines whether vector floating-point operations will be performed
		in a Java-IEEE-C9X-compliant mode or a possibly faster non-Java/non-IEEE mode.
		0	The Java-IEEE-C9X-compliant mode is selected. Denormalized values are handled as specified
			by Java, IEEE, and C9X standard.
		1	The non-Java/non-IEEE-compliant mode is selected. If an element in a source vector register
			contains a denormalized value, the value '0' is used instead. If an instruction causes an underflow
			exception, the corresponding element in the target vr is cleared to '0'. In both cases, the '0'
			has the same sign as the denormalized or underflowing value.
	*/
	bool nj = true;

	// Sticky saturation bit
	v128 sat{};

	// Optimization: precomputed java-mode mask for handling denormals
	u32 jm_mask = 0x7f80'0000;

	u32 raddr{0}; // Reservation addr
	u64 rtime{0};
	alignas(64) std::byte rdata[128]{}; // Reservation data
	bool use_full_rdata{};
	u32 res_cached{0}; // Reservation "cached" addresss
	u32 res_notify{0};
	u64 res_notify_time{0};
	u32 res_notify_postpone_streak{0};

	union ppu_prio_t
	{
		u64 all;
		bf_t<s64, 0, 13> prio; // Thread priority (0..3071) (firs 12-bits)
		bf_t<s64, 13, 50> order; // Thread enqueue order (last 52-bits)
		bf_t<u64, 63, 1> preserve_bit; // Preserve value for savestates
	};

	atomic_t<ppu_prio_t> prio{};

	bool is_lower_priority_than(ppu_thread& other) const
	{
		return prio.load().prio < other.prio.load().prio;
	}

	bool is_lower_priority_than(s32 _prio) const
	{
		return prio.load().prio < _prio;
	}

	const u32 stack_size; // Stack size
	const u32 stack_addr; // Stack address

	atomic_t<ppu_join_status> joiner; // Joining thread or status
	u32 hw_sleep_time = 0; // Very specific delay for hardware threads switching, see lv2_obj::awake_unlocked for more details
	u64 event_wakeup_time = 0;

	lf_fifo<atomic_t<cmd64>, 127> cmd_queue; // Command queue for asynchronous operations.

	void cmd_push(cmd64);
	void cmd_list(std::initializer_list<cmd64>);
	void cmd_pop(u32 = 0);
	cmd64 cmd_wait(); // Empty command means caller must return, like true from cpu_thread::check_status().
	cmd64 cmd_get(u32 index) { return cmd_queue[cmd_queue.peek() + index].load(); }
	atomic_t<u32> cmd_notify = 0;

	atomic_t<u32> start_gate_caller = 0; // Caller of sys_ppu_thread_start waiting for this thread to reach its entry command, cleared by this thread

	alignas(64) const ppu_func_opd_t entry_func;
	u64 start_time{0}; // Sleep start timepoint
	u64 end_time{umax}; // Sleep end timepoint
	s32 cancel_sleep{0}; // Flag to cancel the next lv2_obj::sleep call (when equals 2)
	u64 syscall_args[8]{0}; // Last syscall arguments stored
	const char* current_function{}; // Current function name for diagnosis, optimized for speed.
	const char* last_function{}; // Sticky copy of current_function, is not cleared on function return
	const char* current_module{}; // Current module name, for savestates.

	const bool is_interrupt_thread; // True for interrupts-handler threads

	// Thread name
	atomic_ptr<std::string> ppu_tname;

	// Hypervisor context data
	rpcs3::hypervisor_context_t hv_ctx; // HV context for gate enter exit. Keep at a low struct offset.

	// Supervisor state, allocated only for threads of an lv1 guest operating system
	std::unique_ptr<ppu_supervisor_state> supervisor;

	u64 last_ftsc = 0;
	u64 last_ftime = 0;
	u32 last_faddr = 0;
	u64 last_fail = 0;
	u64 last_succ = 0;
	u64 exec_bytes = 0; // Amount of "bytes" executed (4 for each instruction)

	u32 dbg_step_pc = 0;
	atomic_t<ppu_debugger_mode> debugger_mode{};

	struct call_history_t
	{
		std::vector<u32> data;
		u64 index = 0;
		u64 last_r1 = umax;
		u64 last_r2 = umax;
	} call_history;

	static constexpr u32 call_history_max_size = 4096;

	struct syscall_history_t
	{
		struct entry_t
		{
			u64 cia;
			const char* func_name;
			u64 error;
			std::array<u64, 4> args;
		};

		std::vector<entry_t> data;
		u64 index = 0;
		u32 count_debug_arguments;
	} syscall_history;

	static constexpr u32 syscall_history_max_size = 2048;

	struct hle_func_call_with_toc_info_t
	{
		u32 cia;
		u64 saved_lr;
		u64 saved_r2;
	};

	std::vector<hle_func_call_with_toc_info_t> hle_func_calls_with_toc_info;

	// For named_thread ctor
	const struct thread_name_t
	{
		const ppu_thread* _this;

		operator std::string() const;
	} thread_name{ this };

	// For savestates
	bool stop_flag_removal_protection = false; // If set, Emulator::Run won't remove stop flag
	bool loaded_from_savestate = false; // Indicates the thread had just started straight from savestate load
	std::shared_ptr<utils::serial> optional_savestate_state;
	bool interrupt_thread_executing = false;

	ppu_thread* next_cpu{}; // LV2 sleep queues' node link
	ppu_thread* next_ppu{}; // LV2 PPU running queue's node link
	bool ack_suspend = false;

	be_t<u64>* get_stack_arg(s32 i, u64 align = alignof(u64));
	void exec_task();
	void fast_call(u32 addr, u64 rtoc, bool is_thread_entry = false);

	static std::pair<vm::addr_t, u32> stack_push(u32 size, u32 align_v);
	static void stack_pop_verbose(u32 addr, u32 size) noexcept;
};

static_assert(ppu_join_status::max <= ppu_join_status{ppu_thread::id_base});

template <typename T>
struct ppu_gpr_cast_impl
{
	static_assert(!sizeof(T), "Invalid type for ppu_gpr_cast<>");
};

template <typename T>
	requires std::is_integral_v<T> || std::is_enum_v<T>
struct ppu_gpr_cast_impl<T>
{
	static_assert(sizeof(T) <= 8, "Too big integral type for ppu_gpr_cast<>()");
	static_assert(std::is_same_v<std::decay_t<T>, bool> == false, "bool type is deprecated in ppu_gpr_cast<>(), use b8 instead");

	static inline u64 to(const T& value)
	{
		return static_cast<u64>(value);
	}

	static inline T from(const u64 reg)
	{
		return static_cast<T>(reg);
	}
};

template <>
struct ppu_gpr_cast_impl<b8>
{
	static inline u64 to(const b8& value)
	{
		return value;
	}

	static inline b8 from(const u64 reg)
	{
		return static_cast<u32>(reg) != 0;
	}
};

template <typename T, typename AT>
struct ppu_gpr_cast_impl<vm::_ptr_base<T, AT>>
{
	static inline u64 to(const vm::_ptr_base<T, AT>& value)
	{
		return ppu_gpr_cast_impl<AT>::to(value.addr());
	}

	static inline vm::_ptr_base<T, AT> from(const u64 reg)
	{
		return vm::cast(ppu_gpr_cast_impl<AT>::from(reg));
	}
};

template <>
struct ppu_gpr_cast_impl<vm::null_t>
{
	static inline u64 to(const vm::null_t& /*value*/)
	{
		return 0;
	}

	static inline vm::null_t from(const u64 /*reg*/)
	{
		return vm::null;
	}
};

template<typename To = u64, typename From>
inline To ppu_gpr_cast(const From& value)
{
	return ppu_gpr_cast_impl<To>::from(ppu_gpr_cast_impl<From>::to(value));
}

// A supervisor thread's translation, answered here when the model's direct-mapped cache holds the page (64-bit
// mode, relocation on, the hash table unchanged since the cache was filled): the interpreter asks for one on
// every instruction and access
inline u32 ppu_supervisor_translate(ppu_thread& ppu, u64 ea, u32 size, bool store, bool fetch)
{
	const auto& sv = *ppu.supervisor;

	if ((sv.msr & ppu_msr::sf) && (sv.msr & (fetch ? ppu_msr::ir : ppu_msr::dr)) && sv.translations_generation == g_lv1_htab_generation.load())
	{
		const u64 tlb_index = (ea >> 12) % ppu_supervisor_state::tlb_size;
		const u32 page = sv.tlb_page[tlb_index];

		if (sv.tlb_tag[tlb_index] == (ea >> 12) + 1 && (ea & 0xfff) + size <= 0x1000 && (!store || page & 1) && (!fetch || page & 2))
		{
			return (page & ~0xfffu) | static_cast<u32>(ea & 0xfff);
		}
	}

	return ppu_supervisor_translate_slow(ppu, ea, size, store, fetch);
}
