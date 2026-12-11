#include "stdafx.h"
#include "lv1.h"
#include "lv1_usb.h"
#include "lv1_bdvd.h"
#include "lv1_disk.h"
#include "lv1_flash.h"
#include "lv1_gpu.h"
#include "ps2_bridge.h"
#include "ps2_chip_interface.h"

#include "Emu/IdManager.h"
#include "Emu/System.h"
#include "Emu/VFS.h"
#include "Emu/Memory/vm.h"
#include "Emu/Cell/PPUThread.h"
#include "Emu/Cell/SPUThread.h"
#include "Emu/Cell/lv2/sys_process.h"
#include "Emu/NP/np_handler.h"
#include "Emu/system_config.h"
#include "Emu/Cell/timers.hpp"
#include "Emu/Cell/lv2/sys_time.h"
#include "Emu/RSX/RSXThread.h"
#include "Emu/Cell/Modules/cellVideoOut.h"
#include "Emu/Audio/AudioBackend.h"
#include "Emu/emu_callbacks.h"
#include "Crypto/key_vault.h"
#include "Utilities/mutex.h"
#include "Utilities/StrUtil.h"
#include "util/asm.hpp"

#include <condition_variable>
#include <deque>
#include <functional>
#include <map>
#include <optional>
#include <span>
#include <set>
#include <tuple>

LOG_CHANNEL(lv1);

// Bumped whenever the hash table SDR1 points to may translate differently (an entry written, another table
// selected), so that the PPE threads drop the translations they cached
atomic_t<u64> g_lv1_htab_generation{0};

namespace
{

	// The LAID of the PS2 partition, the one lv1 itself names for the disk (0x25b77c) and default.spp lists
	constexpr u64 ps2_partition_laid = 0x1020000003000001;

	// The LAID of the GameOS partition (lv1_disk.cpp)
	constexpr u64 gameos_partition_laid = 0x1070000002000001;

	// The south bridge revision register lv1 reads at boot (0x24000087000, 0x22c66c): a CECHA01's COK-001 board
	// has the SPIDER DX 3.1 (CXD2973GB), revision 0x031, whose word is 0x01000302 (psdevwiki South_Bridge,
	// "Revisions"; the table's word for the SX 1.2 is the one the public 3.41 repository dump has as bus1.id).
	// Its chip type (bits 24..29) is 1.
	constexpr u64 sb_revision = 0x01000302;

	// The ioids of I/O address space 0 in use when the guest starts: lv1 reserves 0 and 1 when it creates the
	// space (0x2d91e4..0x2d92b0), and every south bridge device it creates takes the lowest free one (0x22de08)
	// except device 6 and the type 0x10 device (0x22ddf4, 0x22ddf8, made by 0x3a9718). With chip type 1 lv1
	// creates devices 0 to 7, 0xa, 0xd (type 0x10), 9 and 0xb (0x3a9914..0x3a9d54, 0x3a9dc0..0x3a9e44): ten
	// ioids. (With chip type 3 or 4 it creates 0 to 4, 7, 0xc and 9, and 6 as well for type 3.)
	// The PS2 chip (EE+GS) on the south bridge's PCI bus, the one device lv1's scan finds there on a CECHA01
	// (0x2331ec scans devices 0 to 15, functions 0 to 3; a console without the chip, the public 3.41 dump, has
	// no device on bus2). Its PCI id is what ps2_emu looks for (ps2_emu.elf 0x1d404: 0x820e104d). lv1 hides only
	// the ids of its known table (0x35cc08: 104d:81ff, 104d:8183, 8086:1076), so the chip is bus2's device 0
	// (the id is the index, 0x23296c).
	// DERIVED WITH PUBLIC FACTS: its position on the bus. On the COK-001 the bridge chip's (CXD9208GP) IDSEL is
	// wired to AD17 and it has no INTx pin (psdevwiki CXD9208GP, pinout). lv1 scans devices 0 to 15, the sixteen
	// lines AD16..AD31 of the PCI-to-PCI bridge numbering (device n on AD[16 + n]), so AD17 is device 1, outside
	// the devices 5 to 8 of lv1's routing table (0x22f904..0x22f968). The position only goes back to lv1, in
	// lv1_pci_config_read/write.
	constexpr u64 ps2_chip_pci_bus = 0; // the scanned bus (0x2329c0: the host's bus number, 0 at 0x231ac0)
	constexpr u64 ps2_chip_pci_dev = 1;
	constexpr u64 ps2_chip_pci_fun = 0;
	constexpr u64 ps2_chip_pci_id = 0x820e104d;

	// APPROXIMATION (lv1.md "Approximations"): the chip's first base address register is a memory one of at
	// most 1 MB. lv1 records any memory BAR below 1 MB as 1 MB (0x232d18) and gives the first device of the bus
	// the start of the PCI memory window (0x233064 from the cursor 0x60000000, the south bridge device 6 region
	// 2 at 0x3a9db0, since lv1's default configuration has no sys.lv1.large_pciex, lv1 0x1d0d30). ps2_emu maps
	// the first memory window it finds and uses 4 KB of it (0x1d4ec..0x1d528).
	constexpr u64 ps2_chip_bar0 = 0x60000000;
	constexpr u64 ps2_chip_bar0_size = 0x100000;

	// The devices lv1's storage system object registers on the model's console, by slot (see the repository's
	// bus 4): the type 0xff device (class 0x35e518: type 0x2747d8, port 0x2532c8 = 0), the flash (0x35e6e8: its
	// type +8520, 0xe without a vflash; port 0), the BD drive (0x35e370: type 5, port the ATA port times two
	// plus the device, 0x271884 = 0) and the disk (0x35e1c8: type 0, port 0x26dbb4 = 2)
	std::vector<std::array<u64, 4>> initial_storage_device_table()
	{
		return {{4, 0, 0xff, 0}, {4, 1, 0xe, 0}, {4, 2, 5, 0}, {4, 3, 0, 2}};
	}

	std::set<u64> initial_ioids()
	{
		const u64 chip_type = (sb_revision >> 24) & 0x3f;
		ensure(chip_type == 1);

		std::set<u64> ioids;

		for (u64 id = 0; id < 2 + 10; id++)
		{
			ioids.emplace(id);
		}

		return ioids;
	}

	// lv1 virtual interrupts (lv1 4.93): an interrupt source is an outlet, a partition object shared by event
	// receive ports and I/O interrupt outlets (0x2df60c, 0x2df6b8). An outlet is a latch: raising it sets it
	// and raising it again before its end of interrupt changes nothing (0x2df808). Each PPE thread has 256 plugs
	// with a status and a mask bitmap indexed by plug (plug n is bit 63 - n % 64 of dword n / 64, 0x2c65b8); the
	// status bit of a plug is set while its connected outlet is raised.
	struct lv1_outlet
	{
		u32 hw_thread = umax; // PPE thread whose plug the outlet is connected to (umax: none)
		u32 plug = 0;
		bool raised = false;
		bool event_port = false; // made by construct_event_receive_port rather than construct_io_irq_outlet
	};

	struct lv1_thread_interrupts
	{
		std::array<u64, 4> status{}; // plugs whose connected outlet is raised
		std::array<u64, 4> mask{}; // plugs enabled by lv1_set_interrupt_mask
		std::map<u32, u64> plug_outlets; // the outlet connected to each plug

		// The 64 bytes of partition memory lv1_configure_irq_state_bitmap gave for the thread, as an emulator
		// address, 0 while lv1 keeps the status and mask itself. lv1 keeps a pointer to the status block and one to
		// the mask block in the thread's context (+1728, +1736): its own (+1744, +1776), or the bitmap's +0 and
		// +32 (0x2c4120). A plug's status goes to both lv1's copy (+1696) and the block (0x2c6620..0x2c6634), and
		// the mask is read from the block, where the partition writes it.
		u32 bitmap = 0;

		u64 enabled(u32 word) const
		{
			return bitmap ? +*vm::get_super_ptr<be_t<u64>>(bitmap + 32 + word * 8) : mask[word];
		}
	};

	// A virtual address space: a hashed page table of 128-byte PTE groups, eight 16-byte entries each (Book
	// III v2.02 4.4.2), and the large page sizes it was constructed with. lv1 4.93 keeps the same things in
	// its VAS object (0x2d1fdc: log2 of the table size at +0x74, page sizes at +0x60, their number at +0x70).
	struct lv1_vas
	{
		u32 htab_log2 = 0;
		u32 page_size_count = 0;
		u64 page_sizes = 0;
		std::vector<u64> htab; // two doublewords per entry
	};

	// The External interrupt condition of each PPE thread while the partition is the GameOS (lv1_gameos_external_line)
	atomic_t<u32> g_gameos_external_line[2]{};

	// lparmgr (lv1 process 1) and its data live as long as lv1 does, from the console's power-on to its power-off,
	// while the partitions it boots come and go. The emulator makes lv1_state for each partition it runs, so what
	// lparmgr keeps is here, outside it; it is dropped at power-off (lv1_power_off).
	struct lv1_lparmgr
	{
		// The next operation the partition chose with system manager service 5 (0xc0000578), and the operating
		// system it names
		u8 next_op = 0;
		u8 next_os = 0;

		// The kind of partition lparmgr boots next (0xc0000570, set with the next operation 0x82 at 0x8001c080:
		// 1 the GameOS, 2 the PlayStation 2 partition, 3 for operating system 4, 5 otherwise)
		std::optional<u64> next_kind;

		// lparmgr sent the partition its shutdown command and waits for the response (0xc000d19f, 0x8001aee0)
		bool command_sent = false;

		// The inter-lpar parameter lparmgr holds for the partition started next (system manager service 10,
		// 0x8001b6c0, at most 0x600 bytes; given once by service 9 operation 1)
		std::vector<u8> inter_lpar_parameter;

		// What lparmgr keeps of the partition it destroyed last (0x800206dc, 0xc000d35d and 0xc000d35e): the operating
		// system of its record (+24) and the reason of a failed boot (0xc000d1f5, 0x8001c4e0, 0 otherwise); both 0
		// until a partition is destroyed. Service 9 operation 2 gives them to the partition booted next.
		u8 last_os = 0;
		u8 last_failure = 0;

		// sys.boot.gos as lparmgr rewrote it with service 5 (0x8001c004 -> 0x80032ad4), the operating system the
		// console boots after a power cycle; nothing of the model reads it
		std::optional<u8> boot_gos;
	};

	std::mutex g_lparmgr_mutex;
	lv1_lparmgr g_lparmgr;

	struct lv1_state
	{
		shared_mutex mutex;

		// The partition lv1 runs: its LAID (the authority lv1's access checks go by, 0x31ce8c) and the size of
		// its memory from logical partition address 0, which the model keeps at the same emulator addresses.
		// lv1_load_guest_os makes the PlayStation 2 partition, lv1_boot_gameos the GameOS one.
		u64 laid = 0;
		u64 region0_size = 0;

		// The partition's logical PU: the id lv1_get_logical_ppe_id gives and the calls that name a thread take
		u64 ppe_id = umax;

		std::map<u64, lv1_outlet> outlets;

		// The outlet each I/O interrupt of the south bridge is connected to, by interrupt id
		std::map<u64, u64> io_irq_outlets;

		lv1_thread_interrupts irq[2]{};
		u32 ppu_ids[2]{};

		std::map<u64, lv1_vas> vases;

		// The address space whose hash table SDR1 holds. SDR1 is not duplicated for multithreading (Cell BE
		// Registers v1.5 Table 12-1), so both PPE threads translate through the same one.
		u64 selected_vas = 0;

		// Devices the partition has opened, by bus id and device id
		std::set<std::pair<u64, u64>> open_devices;

		// Device register windows mapped with lv1_map_device_mmio_region, by logical partition address
		struct io_region
		{
			u64 size;
			u32 page_shift;
			u64 bus_id;
			u64 dev_id;
			u64 bus_addr;
		};

		std::map<u64, io_region> io_regions;

		// What lv1's RSX driver put into the partition (lv1_gpu_open, lv1_gpu_device_map), by logical partition
		// address
		enum class gpu_region_kind
		{
			registers, // a window of the RSX registers, at rsx_offset from their base
			local_memory, // the RSX local memory but its last 2 MB
			driver_host, // resource 0xb of the driver's table, host memory
			driver_local_top, // resource 0xa, in the last 2 MB of local memory
		};

		struct gpu_region
		{
			u64 size;
			gpu_region_kind kind;
			u64 gpu_dev_id; // lv1_gpu_device_map id, umax for the regions of lv1_gpu_open
			u64 rsx_offset;
			u32 vm_addr = 0; // the emulator address of the region's memory, 0 while it has none (lv1_gpu.cpp)
		};

		std::map<u64, gpu_region> gpu_regions;

		// The logical SPEs of the partition (lv1_construct_logical_spe), by id: the 512 KB window of the SPE's
		// local store and registers, the shadow registers, and the outlets of the SPE's three interrupt classes
		struct logical_spe
		{
			u64 vas_id;
			u64 lpar_addr;
			u64 shadow_lpar_addr;
			std::array<u64, 3> outlets;
			u64 resource_id = umax; // the SPE resource lv1_enable_logical_spe bound, umax while none is

			// The interrupt masks lv1_set_spe_interrupt_mask set, by class. What lv1 starts them at (+0x70 of the
			// class objects 0x2ff9e4 builds) has not been determined; nothing reads them yet.
			std::array<u64, 3> interrupt_masks{};

			// The physical SPE lv1_enable_logical_spe bound: an SPU of the emulator run as a raw SPU, whose local
			// store the emulator keeps in its SPU area (vm::spu)
			shared_ptr<named_thread<spu_thread>> spu;

			// SPU_LSLR as the partition wrote it (privilege 2 area, 0x4058)
			std::optional<u64> lslr;

			// The MFC's segment lookaside buffer, 8 entries (Cell BE Handbook v1.1 4.3.3), loaded through the
			// privilege 2 area: SLB_Index_W, SLB_ESID_RW and SLB_VSID_RW. The ESID holds the V bit (0x8000000)
			// as slbmte's RB does and the VSID the fields of the PPE's SLB entries. What lv1 leaves in it has not
			// been determined; the model starts it invalid, and ps2_emu loads every entry it uses (0x1ce5c).
			struct slb_entry
			{
				u64 esid = 0;
				u64 vsid = 0;
			};

			std::array<slb_entry, 8> slb{};
			u64 slb_index = 0;

			// MFC_CNTL's suspend request (privilege 2, 0x3000, bit 0)
			bool mfc_suspend = false;
		};

		std::map<u64, logical_spe> logical_spes;

		// The same windows by logical partition address, for the page checks
		struct spe_region
		{
			u64 size;
			u64 spe_id;
		};

		std::map<u64, spe_region> spe_regions;

		// Memory lv1_allocate_memory gave the partition after its memory from address 0, by logical partition
		// address: its size and where the emulator keeps it
		struct memory_region
		{
			u64 size;
			u32 addr;
		};

		std::map<u64, memory_region> memory_regions;

		// lv1_configure_virtual_uart_irq: the outlet of the partition's virtual UART interrupt (umax until it
		// is configured) and the logical partition address of the 256-bit bitmap of the ports that interrupt
		u64 vuart_irq_outlet = umax;
		u64 vuart_irq_bitmap = 0;

		// The partition's virtual UART ports, by port number (lv1 keeps them at +0x98 of the partition's
		// virtual UART object, 0x2f3574). Port 2 is the system manager's: lparmgr (lv1 process 1) builds it
		// for the partition with a receive buffer of 0x800 bytes (PMI 0x10084 construct_virtual_uart from
		// 0x8001b1c4, lv1 0x29a238 -> 0x2f2540) and serves it itself ("lpar_event", 0x8001b218..0x8001b25c).
		// Port 10 is the service port: after loading any guest the Secure LPAR Loader (lv1 process 6) sets up its
		// dispatcher (0x80000af4 -> 0x80000e34), whose vuart_pme::connect builds the partition's port with a
		// receive buffer of 0x1000 bytes (0x800081e8) and reads it. Which other ports the partition has has not
		// been determined.
		struct vuart_port
		{
			u64 rx_buffer_size;

			// The triggers and the interrupt mask, 0 when lv1 builds the port (0x2f1844, +0x88..+0x98 at
			// 0x2f18d4..0x2f18dc)
			u64 tx_trigger = 0;
			u64 rx_trigger = 0;
			u64 interrupt_mask = 0;

			// The bytes the peer wrote and the partition has not read yet (+0x78 of the port counts them)
			std::deque<u8> rx;

			// The size of the peer's receive buffer (+0x48 -> +0x70, get_virtual_uart_param 5), when known. The
			// peers read what arrives, so their buffer holds no bytes (parameter 6).
			std::optional<u64> peer_rx_buffer_size;
		};

		// Port 0 is lparmgr's AV settings manager ("avset", constructed with port 0 at 0x80007654 and built with a
		// receive buffer of 0x800 for PS3_LPAR and the PS2 partitions at 0x800073b8 -> 0x80007210), port 2 its
		// system manager, port 10 the Secure LPAR Loader's dispatcher.
		// APPROXIMATION (lv1.md, "Approximations"): lparmgr's own end of port 2 is the file
		// /proc/partitions/N/vuart/2 it opens after constructing the port (0x8001b218, lv1's vuart_file.cc); how
		// lv1 builds that end and its receive buffer has not been followed. Its size is taken to be the 0x800 bytes
		// lparmgr gives the partition's end.
		std::map<u64, vuart_port> vuart_ports{{0, {0x800}}, {2, {.rx_buffer_size = 0x800, .peer_rx_buffer_size = 0x800}}, {10, {0x1000}}};

		// lparmgr's side of port 0: the bytes of an AV settings packet not complete yet
		std::vector<u8> avset_pending;

		// lparmgr's side of port 2: the bytes of a system manager message not complete yet, and the event
		// attributes the partition asked for (service 8)
		std::vector<u8> sysmgr_pending;
		std::optional<u32> sysmgr_attributes;

		// The Secure LPAR Loader's side of port 10: the bytes of a dispatcher request not complete yet
		std::vector<u8> dispatcher_pending;


		// lv1's copy of the virtual UART interrupt bitmap (+0x38 of its virtual UART object) and how many ports
		// have their bit set (+0x898)
		std::array<u64, 4> vuart_irq_bits{};
		u32 vuart_irq_count = 0;

		// The USB host controllers of the south bridge (bus 1, devices 1 and 2), by device id
		std::map<u64, lv1_usb_controller> usb_controllers;
		u64 gpu_local_memory_lpar = 0;
		u64 gpu_driver_host_lpar = 0;
		u64 gpu_driver_local_top_lpar = 0;
		u64 gpu_fifo_lpar = 0;

		// lv1_gpu_context_allocate: whether the partition has a context (only a first one is followed), and the
		// emulator's RSX context behind it
		bool gpu_context_allocated = false;
		u32 gpu_context_id = 0;

		// What the partition stored to the RSX registers it mapped (lv1_gpu_device_map), by register offset
		std::map<u64, u32> gpu_registers;

		// The video input's field parity the partition last read (bit 31 of 0x200294), and the one it had read when
		// it last stored the capture's destination (0x200218): the field that destination is for
		u32 video_in_read_parity = 0;
		u32 video_in_dest_parity = 0;

		// lv1_gpu_memory_allocate: the 16 memory objects (handle = slot ^ 0x5a5a5a5a) and the local memory
		// bitmap in units of 1 MB
		std::array<bool, 16> gpu_memory_slots{};
		std::vector<bool> gpu_local_units;

		// The first memory object's size and its tile slots (the fourth argument of lv1_gpu_memory_allocate, the
		// bits at +64 of the object, 0x21236c)
		u64 gpu_memory_size = 0;
		u64 gpu_memory_tiles = 0;

		// lv1_gpu_attribute 1: a value per head (+44 of the display object, 0x223b7c), and 3: the display
		// object's byte at +82 (0x223770)
		std::array<u32, 2> gpu_head_attribute{};
		u8 gpu_display_flag = 0;

		// Device DMA regions from lv1_allocate_device_dma_region, by bus id, device id and I/O address, and the
		// partition memory lv1_map_device_dma_region put behind them
		struct dma_mapping
		{
			u64 lpar_addr;
			u64 size;
			u64 flags;
		};

		struct dma_region
		{
			u64 size;
			u32 page_shift;
			u64 flags;
			std::map<u64, dma_mapping> mappings; // by I/O address
		};

		std::map<std::tuple<u64, u64, u64>, dma_region> dma_regions;

		// The ids of the partition's objects: lv1 4.93 hands out the lowest free one (0x2ca258), shared by the
		// event receive ports, I/O interrupt outlets, address spaces, logical PUs, logical SPEs and performance
		// monitors of the partition (the only constructors that call 0x2cc64c). Before the guest starts, lparmgr
		// (lv1 process 1) constructs the partition's logical PU (PMI 0x10005 at 0x8001ca78), which takes id 0
		// (0x2e7754 -> 0x2e0df8). Nothing else lparmgr or the Secure LPAR Loader asks of lv1 creates an object
		// there: the other object constructors are reached only from hypercalls and from process calls that
		// build the object in the caller's own partition (0x2e24e8 and 0x300a28 take the current one).
		std::set<u64> object_ids{0};

		// The partition's logical address allocator (0x2cec78), built with its counter at 1 (0x2cef10). lparmgr
		// allocates the memory at address 0 with flag 8, which does not draw on the counter (0x2cee3c); the
		// Secure LPAR Loader (lv1 process 6) then reads the guest image into a buffer it allocates in the
		// partition with flags 2 (0x80001600) and releases once the image is loaded (0x80001508), so the counter
		// is at 2 when the guest starts. The addresses the allocator holds, the memory at 0 included, are kept
		// to reproduce its retry on an address still in use (0x2ce7c4 answers 4, 0x2cede4).
		u64 lpar_counter = 2;
		std::set<u64> lpar_addresses{0};

		// The I/O spaces lv1_allocate_device_dma_region draws on, by the I/O base of the south bridge device type
		// they belong to. lv1 keeps, per device type, a list of regions (0x22ac9c), each one or more 256 MB I/O
		// segments it claims for the partition (0x22a6ac), and hands out blocks from them.
		struct io_space_region
		{
			u32 page_shift;
			u64 base;
			u64 size;
			std::map<u64, u64> blocks; // size by offset
		};

		struct io_space
		{
			std::vector<io_space_region> regions; // in creation order
		};

		std::map<u64, io_space> sb_io_spaces;

		// The claimed segments (256 MB each, numbered by I/O address >> 28) of I/O address space 0, the only
		// one lv1 creates (0x2d945c). When the guest starts: 8 to 0xd, which a boot initializer reserves
		// (0x213adc, listed at 0x3c21a8), and 0 and 1, the two lowest free ones, which the UX kernel's "cp0"
		// takes for itself (0x375ee8 -> 0x377b30 -> 0x2aa6bc -> 0x300608 -> 0x2da55c, 4 KB each) on a console
		// without a Communication Processor: the retail consoles, where the probe for the Sony 0x104d:0x81ff
		// chip on the south bridge's ebus fails (0x20ae04, 0x20afc0, 0x301e60). lv1's own RSX initialisation
		// reserves segment 3 only for an RSX revision above 2 (0x3a1dd4..0x3a27f0 -> 0x3a5a14 -> 0x3a76d4),
		// which is the post of the 28 nm RSX with GDDR5 memory ("post/post_rsx28.cc", gddr5*_RSX28); the
		// other revisions run post_rsx.cc's script, which reserves nothing. The CECHA01 has the 90 nm RSX
		// (CXD2971 family, GDDR3; psdevwiki), so segment 3 is free.
		std::set<u64> io_segments{0, 1, 8, 9, 10, 11, 12, 13};

		// The segments lv1_allocate_io_segment gave the partition, by I/O address
		struct io_segment
		{
			u64 size;
			u32 page_shift;
		};

		std::map<u64, io_segment> guest_io_segments;

		// lv1_put_iopte: the logical partition page behind each I/O page the partition put, and the ioid of the
		// entry (bits 53..63 of lv1's entry, which lv1_release_ioid looks for)
		struct iopte_entry
		{
			u64 lpar_addr;
			u64 ioid;
		};

		std::map<u64, iopte_entry> iopte;

		// Values the partition wrote to the PS2 chip's configuration space, by offset
		std::map<u64, u64> ps2_chip_config_writes;

		// Where the Gigabit Ethernet device writes its interrupt status (lv1_net_set_interrupt_status_indicator)
		std::optional<u64> net_status_indicator;

		// The event receive port the Gigabit Ethernet device's interrupt sends to
		// (lv1_connect_interrupt_event_receive_port)
		std::optional<u64> net_event_port;

		// The Gigabit Ethernet device's interrupt mask (lv1_net_set_interrupt_mask), 0 until the partition sets it
		u64 net_interrupt_mask = 0;

		// The event receive port each storage device's interrupt sends to, by device id
		std::map<u64, u64> storage_event_ports;

		// A storage device's requests by tag: lv1 keeps 16 per device (the bitmap at +0xa78, 0x25397c) with the
		// status the command ended with (+0xa98) once it is done (+0xaa8)
		struct storage_request
		{
			bool done = false;
			u64 status = 0;
		};

		std::map<u64, std::array<std::optional<storage_request>, 16>> storage_requests;

		// The flags each storage device was opened with (+0x9f8/+0xa38 for the two openers, 0x2545a4): bit 63 asks
		// for the device's events, the bits lv1 posts to the opener (+0xa28/+0xa68, 0x25481c) and
		// lv1_storage_get_async_status hands over as tag -1. Device -1 is the storage system object.
		std::map<u64, u64> storage_open_flags;
		std::map<u64, u64> storage_events;

		// The storage system object (bus 4, device -1; lv1 0x368388, vtable 0x35dd30): its table of the devices
		// registered (+3592, 32 bytes each: bus, device, type, port; the count at +3784) and how many of them have had
		// their regions probed (+3792). Each device registers in slot order at lv1's boot (0x252c50 -> 0x2597d8 with
		// the type and port of its class's methods +296 and +312) and its region probe follows at once (0x252dcc
		// -> 0x259750 -> 0x258f14).
		std::vector<std::array<u64, 4>> storage_device_table = initial_storage_device_table();
		u64 storage_devices_probed = storage_device_table.size();

		// The partition's notification session on it (made by its open, 0x259048 -> 0x2c1b88): the event mask the
		// notify command set (+48), the next table entries to report as device ready (+56) and as region probed
		// (+64), and a read waiting for an event (+72, its tag at +80)
		struct storage_notification
		{
			u64 mask = 0;
			u64 ready_next = 0;
			u64 probed_next = 0;

			struct waiting_read
			{
				u64 tag;
				u32 buffer;
			};

			std::optional<waiting_read> waiting;
		};

		std::optional<storage_notification> storage_session;

		// The BD drive behind storage device 2, and the lock of its commands (taken without lv1's or after it)
		lv1_bdvd bdvd;
		std::mutex bdvd_mutex;

		// The request each storage device (1 the flash, 2 the BD drive, 3 the disk) is running: lv1 starts it on
		// the device within the call and the device ends it with an interrupt (lv1_storage_thread). run does the
		// transfer and gives the request's status; storage_started counts the requests started on a device.
		struct storage_command
		{
			u64 tag = 0;
			std::function<u64()> run;
		};

		std::array<std::optional<storage_command>, 4> storage_running;
		std::array<std::deque<storage_command>, 4> storage_queued;
		std::array<atomic_t<u32>, 4> storage_started{};

		// Whether the partition has opened the RSX (lv1_gpu_open): lv1 keeps the id of the partition that owns
		// the device at 0x35b4c4, 0xff while nobody does
		bool gpu_opened = false;

		// The ioids of I/O address space 0 in use (lv1_allocate_ioid), and the ones the partition holds (the
		// owner at +48 of an ioid's object, which lv1_put_iopte checks)
		std::set<u64> ioids = initial_ioids();
		std::set<u64> guest_ioids;
	};

	// lv1 returns its status as a 32-bit value in the low word of r3, zero-extended (lv1 4.93 0xc44..0xc50,
	// 0x1088..0x108c). When it refuses an argument, bit n - 1 of the high word names the nth one (for
	// example 0x1ffffffef from construct_virtual_address_space, 0x2ec7a4..0x2ec7b0).
	u64 lv1_status(lv1_result result, u32 refused_arguments = 0)
	{
		return u64{refused_arguments} << 32 | static_cast<u32>(result);
	}

	// Repository node keys, built as lv1 builds them (lv1 4.93 0x2384a0) and Linux reads them (arch/powerpc/
	// platforms/ps3/repository.c): the first key is the name in the low 32 bits plus an index, the others the
	// name padded to 64 bits plus an index
	using repo_keys = std::array<u64, 4>;

	u64 repo_name(std::string_view name)
	{
		u64 value = 0;

		for (usz i = 0; i < 8; i++)
		{
			value = value << 8 | (i < name.size() ? static_cast<u8>(name[i]) : 0);
		}

		return value;
	}

	u64 repo_first(std::string_view name, u64 index)
	{
		return (repo_name(name) >> 32) + index;
	}

	u64 repo_key(std::string_view name, u64 index = 0)
	{
		return repo_name(name) + index;
	}

	// The keys as text for the log, "bus1.dev2.type"
	std::string repo_path(const repo_keys& keys)
	{
		std::string path;

		for (u32 k = 0; k < 4 && keys[k]; k++)
		{
			const u32 bytes = k ? 8 : 4;
			std::string name;
			u32 i = 0;

			for (; i < bytes; i++)
			{
				const u8 c = static_cast<u8>(keys[k] >> ((bytes - 1 - i) * 8));

				if (!(c >= 'a' && c <= 'z') && !(c >= 'A' && c <= 'Z') && !(c >= '0' && c <= '9') && c != '_')
				{
					break;
				}

				name += static_cast<char>(c);
			}

			const u64 index = i < bytes ? keys[k] & (~0ull >> (64 - (bytes - i) * 8)) : 0;
			fmt::append(path, "%s%s", k ? "." : "", name);

			if (index)
			{
				fmt::append(path, "%u", index);
			}
		}

		return path;
	}

	enum class repo_lookup
	{
		found,
		absent, // lv1 is known not to create the node
		unknown, // the node is not modelled
	};

	// A storage device as lv1 4.93 registers it on bus 4 (0x252c50) and probes its regions (0x25b16c)
	struct storage_registration
	{
		u64 type; // the class's method +296
		u64 blk_size; // +3464
		u64 n_blocks; // +3472
		u64 port; // method +312
		u64 meddling; // method +248
		std::vector<lv1_storage_region> regions; // the regions a partition may see, in their probe order
	};

	// The loader parameter sys.hw.config: the console's hardware configuration word, which lv1 reads by name from the
	// loader's parameters (0x2bacb4, e.g. for the BD drive's meddling at 0x2718bc) and which the platform management
	// partition's repository holds as sys.hw.config (read by lv2 4.93's syscall 393, 0xbc48). The value is the
	// console's own, given to lv1 by the loader. The bits the firmware is seen to test:
	// - 0x0000000000000010, the BD drive: the VSH opens device 0x101000000000006 only with it (vsh.elf 0x436c14);
	// - 0x0000000000000100, PlayStation 2 hardware with the Emotion Engine and the Graphics Synthesizer, and
	//   0x2000000000000000, the Graphics Synthesizer alone: explore_plugin takes a PlayStation 2 disc as playable
	//   with either (0xdd9a8 tests byte 6 bit 0, then byte 0 bit 0x20) and as unsupported otherwise (reason 9 at
	//   +0x2c4, "This model of the PS3 system is not compatible with PlayStation 2 format software");
	// - 0x1000000000000000: set, the BD drive's meddling is 0 (0x2718f0).
	// DERIVED WITH PUBLIC FACTS: the CECHA01's word has not been read from a console. psdevwiki (PS2 Compatibility)
	// gives the word of a backwards compatible console as 0x20000000fffffeff (the Graphics Synthesizer bit, the
	// Emotion Engine one clear: a CECHC or CECHE) and the CECHA as the model with both chips, so the model has the
	// drive and the Emotion Engine bits; every other bit is 0, its meaning not followed.
	constexpr u64 lv1_sys_hw_config = 0x0000000000000110;

	// The storage devices of the model in their slots (initial_storage_device_table), as their classes register them
	storage_registration storage_device_registration(u64 slot)
	{
		switch (slot)
		{
		case 0:
		{
			// The type 0xff device (encdec_device, vtable 0x35e518, made at 0x27496c): type 0xff (0x2747d8), 2048-byte
			// sectors and 0x7fffffff of them, port and meddling 0 (0x2532c8, 0x253364). It has no region table
			// (method +336 false), so its one region is region 0 (0x25aed0).
			return {0xff, 2048, 0x7fffffff, 0, 0, {{0, 0x7fffffff, false}}};
		}
		case 1:
		{
			// The flash (vtable 0x35e6e8): its type (+8520, 0x2799c4), 512-byte sectors, port and meddling 0 (the
			// generic 0x2532c8 and 0x253364), and the regions of its table (lv1_flash.h)
			return {0xe, 512, lv1_flash_sectors, 0, 0, {lv1_flash_regions.begin(), lv1_flash_regions.end()}};
		}
		case 2:
		{
			// The BD drive (vtable 0x35e370): type 5 (0x27187c), 2048-byte sectors and 0x7fffffff of them, port
			// 0x271884 (its ATA port * 2 + drive: the master of port 0) and region 0 only (method +336 false).
			// meddling (0x2718bc) is 1 unless bit 60 of the loader parameter sys.hw.config is set; 1 is also what the
			// public 3.41 GameOS dump of a retail console shows (psdevwiki, Repository Node - 3.41 GameOS, bus 4
			// device 2).
			return {5, 2048, 0x7fffffff, 0, (lv1_sys_hw_config >> 60 & 1) ^ 1, {{0, 0x7fffffff, false}}};
		}
		case 3:
		{
			// The disk (vtable 0x35e1c8): type 0 (0x26d9d0), 512-byte sectors, port 0x26dbb4 (port * 2 + drive: the
			// master of port 1, lv1_disk.cpp) and the regions of its table (lv1_disk.h)
			return {0, 512, lv1_disk_sectors(), 2, 0, lv1_disk_visible_regions()};
		}
		default: fmt::throw_exception("lv1: no storage device in slot %u", slot);
		}
	}

	// bus4's devices. At boot lv1 makes a node for each of 7 slots that has none (0x2520a0..0x252398): id the
	// slot, type 0x20, interrupt 0 = {2, 0}, and blk_size, n_blocks, port, meddling, hosttype, region0 to region7
	// (id, start, size, crypto) and n_regs as {0, 0xdeadbeef}. A device that registers (0x252f08) writes its node
	// with its slot as id and its type (0x23830c), interrupt 0 = {2, 0} (0x2387f8), blk_size, n_blocks, port,
	// meddling and hosttype (the class's method +304: its type for every class here, 0x253294), and num_dev; the
	// region probe writes region<K> for the K-th region a partition may see (+80 set, and its first access entry's
	// rights -1 or bit 3 clear) with id K, its start, size and crypto, then n_regs (0x25b16c).
	repo_lookup storage_repository_read(const repo_keys& keys, u64& v1, u64& v2)
	{
		constexpr u64 slots = 7;
		constexpr u64 placeholder = 0xdeadbeef;

		const u64 dev0 = repo_key("dev");

		if (keys[0] != repo_first("bus", 4) || keys[1] < dev0 || keys[1] >= dev0 + slots)
		{
			return repo_lookup::unknown;
		}

		const u64 slot = keys[1] - dev0;
		const bool registered = slot < initial_storage_device_table().size();
		const auto found = [&](u64 value1, u64 value2)
		{
			v1 = value1;
			v2 = value2;
			return repo_lookup::found;
		};

		if (keys[3] == 0)
		{
			if (keys[2] == repo_key("intr", 0))
			{
				return found(2, 0);
			}

			if (keys[2] == repo_key("id"))
			{
				return found(slot, 0);
			}

			if (!registered)
			{
				if (keys[2] == repo_key("type"))
				{
					return found(0x20, 0);
				}

				for (std::string_view name : {"blk_size", "n_blocks", "port", "meddling", "hosttype", "n_regs"})
				{
					if (keys[2] == repo_key(name))
					{
						return found(0, placeholder);
					}
				}

				return repo_lookup::unknown;
			}

			const storage_registration device = storage_device_registration(slot);

			if (keys[2] == repo_key("type") || keys[2] == repo_key("hosttype")) return found(device.type, 0);
			if (keys[2] == repo_key("blk_size")) return found(device.blk_size, 0);
			if (keys[2] == repo_key("n_blocks")) return found(device.n_blocks, 0);
			if (keys[2] == repo_key("port")) return found(device.port, 0);
			if (keys[2] == repo_key("meddling")) return found(device.meddling, 0);
			if (keys[2] == repo_key("n_regs")) return found(device.regions.size(), 0);

			return repo_lookup::unknown;
		}

		const u64 region0 = repo_key("region");

		if (keys[2] < region0 || keys[2] >= region0 + 8)
		{
			return repo_lookup::unknown;
		}

		const u64 k = keys[2] - region0;
		const bool fields[]{keys[3] == repo_key("id"), keys[3] == repo_key("start"), keys[3] == repo_key("size"), keys[3] == repo_key("crypto")};

		if (!fields[0] && !fields[1] && !fields[2] && !fields[3])
		{
			return repo_lookup::unknown;
		}

		if (!registered)
		{
			return found(0, placeholder);
		}

		const storage_registration device = storage_device_registration(slot);

		if (k >= device.regions.size())
		{
			return found(0, placeholder);
		}

		const lv1_storage_region& r = device.regions[k];
		return found(fields[0] ? k : fields[1] ? r.start : fields[2] ? r.size : u64{r.crypto}, 0);
	}

	// The nodes of the repository of the platform management partition (lpar 1) that this model knows, each
	// from the constants of the lv1 4.93 code that creates it at boot (0x23906c)
	repo_lookup pme_repository_read(const repo_keys& keys, u64& v1, u64& v2)
	{
		if (const repo_lookup storage = storage_repository_read(keys, v1, v2); storage != repo_lookup::unknown)
		{
			return storage;
		}

		static const std::map<repo_keys, std::array<u64, 2>> s_nodes = []
		{
			std::map<repo_keys, std::array<u64, 2>> n;

			const u64 id = repo_key("id");
			const u64 type = repo_key("type");
			const u64 num_dev = repo_key("num_dev");
			const auto bus = [](u64 i) { return repo_first("bus", i); };
			const auto dev = [](u64 i) { return repo_key("dev", i); };
			const auto intr = [](u64 i) { return repo_key("intr", i); };
			const auto reg = [](u64 i) { return repo_key("reg", i); };

			// bus0: 0x237e8c(0, 0, 0, 3, 1) makes id, type and num_dev, 0x23830c(0, 0, 0, 0) its one device
			n[{bus(0), id, 0, 0}] = {0, 0};
			n[{bus(0), type, 0, 0}] = {3, 0};
			n[{bus(0), num_dev, 0, 0}] = {1, 0};
			n[{bus(0), dev(0), id, 0}] = {0, 0};
			n[{bus(0), dev(0), type, 0}] = {0, 0};

			// bus1, the south bridge (0x238e20), with the chip's two USB controllers (0x23d0f8), both of which the
			// guest uses
			n[{bus(1), type, 0, 0}] = {4, 0};
			n[{bus(1), num_dev, 0, 0}] = {4, 0};

			// dev0, type 3 (Gigabit Ethernet, PS3_DEV_TYPE_SB_GELIC in Linux ps3.h)
			n[{bus(1), dev(0), id, 0}] = {0, 0};
			n[{bus(1), dev(0), type, 0}] = {3, 0};
			n[{bus(1), dev(0), intr(0), 0}] = {2, 0};

			// bus1.id: the bus id, and the south bridge's revision word (0x22b760, [sb + 0x18], see sb_revision).
			// ps2_emu.elf never uses it: its bus scan stores it where
			// the next read's second value overwrites it (0x1da70, 0x1daa4), and its id readers return the first
			// value only (0x1dd14, 0x1dd90).
			n[{bus(1), id, 0, 0}] = {1, sb_revision};

			// dev1 and dev2, type 4 (USB, PS3_DEV_TYPE_SB_USB), each with two interrupts and two register windows:
			// regions 1 and 2 of the south bridge's devices 3 and 4 (0x22b838 at 0x238ed4 and 0x238fac), which its
			// driver defines with these constants for every chip revision (0x3a9a60..0x3a9af0)
			n[{bus(1), dev(1), id, 0}] = {1, 0};
			n[{bus(1), dev(1), type, 0}] = {4, 0};
			n[{bus(1), dev(1), intr(0), 0}] = {3, 0x10};
			n[{bus(1), dev(1), intr(1), 0}] = {4, 0xa};
			n[{bus(1), dev(1), reg(0), type}] = {3, 0};
			n[{bus(1), dev(1), reg(0), repo_key("data")}] = {0x3010000, 0x10000};
			n[{bus(1), dev(1), reg(1), type}] = {4, 0};
			n[{bus(1), dev(1), reg(1), repo_key("data")}] = {0x3810000, 0x10000};

			n[{bus(1), dev(2), id, 0}] = {2, 0};
			n[{bus(1), dev(2), type, 0}] = {4, 0};
			n[{bus(1), dev(2), intr(0), 0}] = {3, 0x11};
			n[{bus(1), dev(2), intr(1), 0}] = {4, 0xb};
			n[{bus(1), dev(2), reg(0), type}] = {3, 0};
			n[{bus(1), dev(2), reg(0), repo_key("data")}] = {0x3020000, 0x10000};
			n[{bus(1), dev(2), reg(1), type}] = {4, 0};
			n[{bus(1), dev(2), reg(1), repo_key("data")}] = {0x3820000, 0x10000};

			// dev3, type 6 (GPIO, 0x238cc0)
			n[{bus(1), dev(3), id, 0}] = {3, 0};
			n[{bus(1), dev(3), type, 0}] = {6, 0};

			// bus2 and bus3, the devices two PCI host objects enumerated (0x232aa4 and 0x235074, 0x2390ac..0x2390f8):
			// 0x238964 makes the bus with its index as id and types 1 and 2 (0x238b7c -> 0x237e8c)
			n[{bus(2), id, 0, 0}] = {2, 0};
			n[{bus(2), type, 0, 0}] = {1, 0};
			n[{bus(3), id, 0, 0}] = {3, 0};
			n[{bus(3), type, 0, 0}] = {2, 0};

			// bus2's one device, the PS2 chip (see ps2_chip_pci_dev): id and type (the bus type, 0x238a38),
			// pci_bus/dev/fun (0x238a50) and a node per BAR, type 1 for memory (0x238b0c..0x238b5c)
			n[{bus(2), num_dev, 0, 0}] = {1, 0};
			n[{bus(2), dev(0), id, 0}] = {0, 0};
			n[{bus(2), dev(0), type, 0}] = {1, 0};
			n[{bus(2), dev(0), repo_key("pci_bus"), 0}] = {ps2_chip_pci_bus, 0};
			n[{bus(2), dev(0), repo_key("pci_dev"), 0}] = {ps2_chip_pci_dev, 0};
			n[{bus(2), dev(0), repo_key("pci_fun"), 0}] = {ps2_chip_pci_fun, 0};
			n[{bus(2), dev(0), reg(0), type}] = {1, 0};
			n[{bus(2), dev(0), reg(0), repo_key("data")}] = {ps2_chip_bar0, ps2_chip_bar0_size};

			// bus4, the storage devices (0x2524a4, 0x252670: id 4, type 5 and num_dev the devices registered). Each
			// device takes the next slot of a counter that starts at -1 (0x252808) when it is created, and its
			// slot is its id; it gets its node index when it registers (0x252c50), which the model takes in slot
			// order, as the public 3.41 dump shows. Creation order (0x2528dc): slot 0 the type 0xff device
			// (0x287a54), slot 1 the flash (0x288214: type 0xe, or 0xfe with a vflash), then the ATA devices as
			// the two ports are probed (0x252924: port 0, then port 1; the ATAPI one type 5, the disk type 0), and
			// the vflash device last only with one (0x25deb0). Each has interrupt 0 = {2, 0} (0x25254c).
			// APPROXIMATION (lv1.md, "Approximations"): the CECHA01 has NAND flash, so no vflash (the loader
			// parameter sys.flash.ext that makes one, 0x252870, is the NOR models'), and its BD drive and disk are
			// on ATA ports 0 and 1 as on the console of the public dump (BD port 0, disk port 2 = port 1 master).
			// ss.param.product.mode: the console's product (factory) mode flag, which lparmgr also reads
			// (0x8001ead8). The value is the console's own (the system controller's EEPROM); lv1's code does not
			// name the node, so its creator has not been followed. DERIVED WITH PUBLIC FACTS: 0xff, "not in product
			// mode", which the public 3.41 dump of a retail console shows.
			// ps2_emu only tests it against 0xff (0x1e0bc; a failed read counts as 0xff), for its "pata" factory
			// mode (0x43030).
			n[{repo_first("ss", 0), repo_key("param"), repo_key("product"), repo_key("mode")}] = {0xff, 0};

			// sys.hw.config: the loader parameter of the same name (lv1_sys_hw_config). lv1's code that makes the node
			// has not been followed; its reader, lv2's syscall 393, uses the first value only.
			n[{repo_first("sys", 0), repo_key("hw"), repo_key("config"), 0}] = {lv1_sys_hw_config, 0};

			// be0.0.clock: the frequency the timebase counts at. lparmgr reads these keys and logs the first value
			// as "sysmgr : tb_frequency" (0x8001f01c..0x8001f050), and ps2_emu, given the XMB's clock in its boot
			// parameters, keeps time as the timebase divided by it (0xf860, 0x1dfec; 80 MHz is taken as 79.8 MHz,
			// 0x1e024..0x1e060). Whatever lv1 stores, it is the rate of the partition's timebase, which in this model
			// is lv1_timebase_freq. lv1's code that makes the node has not been followed, and neither reader uses
			// the second value.
			n[{repo_first("be", 0), 0, repo_key("clock"), 0}] = {lv1_timebase_freq, 0};

			n[{bus(4), id, 0, 0}] = {4, 0};
			n[{bus(4), type, 0, 0}] = {5, 0};
			n[{bus(4), num_dev, 0, 0}] = {initial_storage_device_table().size(), 0};

			// The devices' nodes: storage_repository_read

			return n;
		}();

		// Nodes lv1 creates with values that depend on the hardware, whose CECHA01 values have not been
		// determined: the GPIO interrupt depends on the hardware configuration (sys.hw.config and a south bridge
		// sub-object, 0x238cc0)
		static const std::set<repo_keys> s_undetermined = []
		{
			return std::set<repo_keys>
			{
				{repo_first("bus", 1), repo_key("dev", 3), repo_key("intr", 0), 0},
			};
		}();

		if (const auto found = s_nodes.find(keys); found != s_nodes.end())
		{
			v1 = found->second[0];
			v2 = found->second[1];
			return repo_lookup::found;
		}

		if (s_undetermined.contains(keys))
		{
			return repo_lookup::unknown;
		}

		const u64 bus0 = repo_first("bus", 0);

		// lv1 makes bus0 to bus4 only (0x23906c), and every other node of bus0 and bus1 is above
		if (keys[0] >= bus0 + 5 && keys[0] <= bus0 + 0xff)
		{
			return repo_lookup::absent;
		}

		if (keys[0] == bus0 || keys[0] == bus0 + 1)
		{
			return repo_lookup::absent;
		}

		return repo_lookup::unknown;
	}

	// The id of a new object of the partition: the event port, outlet or address space id lv1 returns is the
	// object's id (lv1 4.93 0x2e2628), the lowest free one (0x2ca258 takes the first group with a free id and
	// the lowest set bit of its bitmap).
	u64 allocate_object_id(lv1_state& lv1s)
	{
		u64 id = 0;

		while (lv1s.object_ids.contains(id))
		{
			id++;
		}

		lv1s.object_ids.emplace(id);
		return id;
	}

	// A logical partition address range from the partition's allocator (lv1 4.93 0x2cec78). It hands out
	// (class << 42) | (n << class), class being the log2 of the size rounded up (12 for up to 4 KB) and n the
	// low 42 - class bits of a counter it increments on every attempt; an address still in use makes it try the
	// next one, at most 1 << (42 - class) times (0x2ced84..0x2cedec). psdevwiki's allocate_memory example, a
	// 4 KB region at 0x30000001f000, has this form.
	u64 lpar_allocate(lv1_state& lv1s, std::string_view call, u64 size)
	{
		// Above 1 << 42 bytes lv1 fails with an internal code (0x2cecd0) whose status for the caller has not
		// been determined
		if (size > 1ull << 42)
		{
			fmt::throw_exception("%s: 0x%x bytes is more than the allocator hands out", call, size);
		}

		const u32 size_class = size <= 0xfff ? 12 : 64 - std::countl_zero(size - 1);
		const u64 slots = 1ull << (42 - size_class);

		for (u64 attempt = 0; attempt < slots; attempt++)
		{
			const u64 n = lv1s.lpar_counter++;
			const u64 address = u64{size_class} << 42 | (n & (slots - 1)) << size_class;

			if (lv1s.lpar_addresses.emplace(address).second)
			{
				return address;
			}
		}

		// Every address of the class in use: another internal code (0x2cee08)
		fmt::throw_exception("%s: no free logical partition address for 0x%x bytes", call, size);
	}

	// The DMA address of a new block of a south bridge device type's I/O space (lv1 4.93 0x22d3a4). The USB
	// controllers are the south bridge devices 3 and 4 of types 8 and 9 (0x3a9a4c, 0x3a9aa0); the PCI bus
	// behind device 6, of type 0 (0x3a9d58), draws on device 6's space (0x2347dc -> 0x232148 -> 0x23066c ->
	// 0x226990). The partition's id is neither 0, which lv1 reserves when it creates the id table (0x3af6a4),
	// nor 1, the system partition's (0x3b0158), so lv1 takes the partition path (0x22cf74, [lpar+0x50] being
	// the id lv1 prints after "LPAR#" at 0x2e6074) with the type's window of 1 GB at io_base | 0x40000000,
	// io_base being type << 32 by the table at 0x22d244 (type 8: 4, type 9: 5, type 0: 0; 0x22d280, 0x22d32c,
	// 0x22d344, 0x22a1f0). The south bridge set the device's I/O base to io_base when it created it (0x3a9878,
	// 0x3a986c, 0x22db70), and the device sees an I/O address as 0x80000000 plus its offset from that base
	// (0x22d6a0).
	u64 sb_dma_allocate(lv1_state& lv1s, u64 io_base, u64 multiplier, u64 size, u32 page_shift)
	{
		const u64 first_segment = (io_base | 0x40000000) >> 28;
		const u64 end_segment = first_segment + 4;
		const u64 page_size = 1ull << page_shift;

		auto& space = lv1s.sb_io_spaces[io_base];

		// A block takes the size rounded up to a power of two (0x22d404..0x22d42c, more than 4 GB was refused
		// by the caller) and is aligned to it or to the page if larger
		const u64 block_size = std::bit_ceil(size);
		const u64 align = std::max(block_size, page_size);
		const auto align_up = [&](u64 address) { return (address + align - 1) & ~(align - 1); };

		u64 address = umax;

		// First fit in the regions of the page size, in creation order (0x22ad3c..0x22ae44). lv1 starts after
		// the region's first block, so the space before it stays unused, and only an empty region is given
		// from its start (0x22afdc).
		for (auto& region : space.regions)
		{
			if (region.page_shift != page_shift)
			{
				continue;
			}

			if (region.blocks.empty())
			{
				if (region.size >= block_size)
				{
					address = region.base;
					region.blocks.emplace(0, block_size);
					break;
				}

				continue;
			}

			auto block = region.blocks.begin();
			u64 candidate = align_up(region.base + block->first + block->second);
			bool found = false;

			for (++block; candidate - region.base <= region.size && block != region.blocks.end(); ++block)
			{
				const u64 start = region.base + block->first;

				if (start >= candidate && start - candidate >= block_size)
				{
					found = true;
					break;
				}

				candidate = align_up(start + block->second);
			}

			if (candidate - region.base > region.size)
			{
				continue;
			}

			if (found || region.size - (candidate - region.base) >= block_size)
			{
				address = candidate;
				region.blocks.emplace(candidate - region.base, block_size);
				break;
			}
		}

		if (address == umax)
		{
			// A new region (0x22b0b8): lv1 sizes it (0x22a424) and claims its segments one by one, each the
			// lowest free one of the window (0x2d9680..0x2d9648), requiring them to be consecutive (0x22a7c8)
			u64 count = 1;
			u64 segment_size = 1ull << 28;

			if (block_size > (1ull << 28) - 1)
			{
				count = (block_size + (1ull << 28) - 1) >> 28;
			}
			else
			{
				// The window's multiplier: 0x80 for most types, 0 for type 2, whose region is the block alone
				// (0x22a490..0x22a4c4)
				segment_size = multiplier ? std::min(std::max(page_size, block_size) * multiplier, 1ull << 28) : std::max(page_size, block_size);
			}

			u64 segment = first_segment;

			while (lv1s.io_segments.contains(segment))
			{
				segment++;
			}

			// Running out of segments, or finding them apart, makes lv1 release what it claimed and fail with
			// codes whose status for the caller has not been determined (0x2d9bd4, 0x22a814)
			for (u64 i = 0; i < count; i++)
			{
				if (segment + i >= end_segment || lv1s.io_segments.contains(segment + i))
				{
					fmt::throw_exception("lv1_allocate_device_dma_region(): no free I/O segment for 0x%x bytes", size);
				}
			}

			for (u64 i = 0; i < count; i++)
			{
				lv1s.io_segments.emplace(segment + i);
			}

			address = segment << 28;
			space.regions.push_back({page_shift, address, count * segment_size, {{0, block_size}}});
		}

		// The address has to be within 2 GB above the device's I/O base (0x22d6d8..0x22d710), which every
		// segment of the window is
		ensure(address - io_base < 0x80000000);
		return 0x80000000 + (address - io_base);
	}

	// Whether a page lies in memory the partition owns: its memory from address 0, or a device register window
	// it mapped
	bool lpar_page_owned(const lv1_state& lv1s, u64 address, u64 size)
	{
		if (address + size <= lv1s.region0_size)
		{
			return true;
		}

		const auto within = [&](const auto& regions)
		{
			const auto next = regions.upper_bound(address);

			if (next == regions.begin())
			{
				return false;
			}

			const auto& [base, region] = *std::prev(next);
			return address >= base && address + size <= base + region.size;
		};

		return within(lv1s.io_regions) || within(lv1s.gpu_regions) || within(lv1s.spe_regions) || within(lv1s.memory_regions);
	}

	// The interrupt state of a virtual UART port (lv1 4.93 0x2f0cc4, and inline at 0x2f21b0..0x2f2210): 8 while
	// the peer is connected, 1 (transmit) while the bytes waiting in the peer's buffer are at most the
	// transmit trigger, 2 (receive) while the free space of the port's own buffer is at most the receive
	// trigger. The peers of the partition's ports (lparmgr for port 2, the Secure LPAR Loader's dispatcher for
	// port 10) read what arrives, so their buffer is empty and the transmit bit is set whatever the trigger.
	u64 vuart_status(const lv1_state::vuart_port& vp)
	{
		u64 status = 8 | 1;

		if (vp.rx_buffer_size - vp.rx.size() <= vp.rx_trigger)
		{
			status |= 2;
		}

		return status;
	}

	void raise_outlet(lv1_state& lv1s, lv1_outlet& outlet);
	std::optional<u32> partition_memory(const lv1_state& lv1s, u64 lpar_addr, u64 size);

	// What lv1 does when a port's state changes (0x2f21f0..0x2f2394): the port's bit in the bitmap follows
	// whether its status meets its interrupt mask. Port n is bit 63 - n % 64 of doubleword n / 64; lv1 keeps
	// its own copy (+0x38 of the partition's virtual UART object) and stores the doubleword where +0x30 points,
	// counts the ports whose bit is set (+0x898), and raises the outlet (+0x10) when the count goes from 0 to 1.
	// It does so whether the interrupt is configured or not: without it +0x30 points into lv1's own object (+0x58,
	// 0x2f1c48) and there is no outlet to raise (0x2f2394).
	void vuart_update_interrupt(lv1_state& lv1s, u64 port)
	{
		const auto& vp = lv1s.vuart_ports.at(port);

		const bool on = (vuart_status(vp) & vp.interrupt_mask) != 0;
		u64& word = lv1s.vuart_irq_bits[port / 64];
		const u64 bit = 1ull << (63 - port % 64);

		if (on == ((word & bit) != 0))
		{
			return;
		}

		word = on ? word | bit : word & ~bit;

		if (lv1s.vuart_irq_outlet != umax)
		{
			vm::write64(ensure(partition_memory(lv1s, lv1s.vuart_irq_bitmap + port / 64 * 8, 8)).value(), word);
		}

		if (!on)
		{
			lv1s.vuart_irq_count--;
			return;
		}

		if (++lv1s.vuart_irq_count == 1 && lv1s.vuart_irq_outlet != umax)
		{
			raise_outlet(lv1s, lv1s.outlets.at(lv1s.vuart_irq_outlet));
		}
	}

	// A message from lparmgr to the partition on port 2 (0x8001a784): the header lparmgr builds (0x80019d38:
	// version 1, header size 0x10, payload size, service, request tag), the payload and, for some services,
	// more bytes counted in the payload size and written after it. lparmgr waits while the port's buffer is
	// full; the model's messages fit.
	void sysmgr_send(lv1_state& lv1s, u16 service, u32 tag, std::span<const u8> payload, std::span<const u8> extra = {})
	{
		auto& vp = lv1s.vuart_ports.at(2);

		if (16 + payload.size() + extra.size() > vp.rx_buffer_size - vp.rx.size())
		{
			fmt::throw_exception("System manager: a message of 0x%x bytes does not fit port 2's buffer", 16 + payload.size() + extra.size());
		}

		u8 header[16]{1, 0x10};
		write_to_ptr<be_t<u32>>(header, 4, static_cast<u32>(payload.size() + extra.size()));
		write_to_ptr<be_t<u16>>(header, 8, service);
		write_to_ptr<be_t<u32>>(header, 12, tag);

		vp.rx.insert(vp.rx.end(), std::begin(header), std::end(header));
		vp.rx.insert(vp.rx.end(), payload.begin(), payload.end());
		vp.rx.insert(vp.rx.end(), extra.begin(), extra.end());

		lv1.notice("System manager: to the partition, service %u, 0x%x bytes", service, payload.size() + extra.size());
		vuart_update_interrupt(lv1s, 2);
	}

	// A request the partition sent on virtual UART port 10 to the Secure LPAR Loader's dispatcher (lv1 process 6,
	// "dispatcher_mgr::vuart_received"). The layout is what ps2_emu builds at 0x206b0 and reads back at 0x4fa50:
	// - +0x00 a request number, +0x04 the service (0x5000), +0x08 the request size, +0x0c the response size, both
	//   counting from +0x10;
	// - +0x10 the SS packet: packet id (u64), function id (u64), return value (u32) at +0x20, the subject (two
	//   u64, the second the partition's authority id) at +0x28, then the packet's data from +0x38.
	// The dispatcher maps the packet id to an SS id (its table at 0x306a0 of the SLL) and hands the packet to the
	// server that has it; the reply is the packet with the return value and the output data filled in, sent back on
	// the same port.
	//
	// Only packet 0x5005 is answered: SS id 0x51, served by lv1 process 4 (0x8001e724 -> 0x80020638, logging "HW:
	// ps2 disc auth"). That server checks that the drive's GET CONFIGURATION profile is 0xFF60 or 0xFF61 and then
	// authenticates the PlayStation 2 disc with the drive ("HW: auth_sv").
	// PROOF OF CONCEPT: the authentication is not modelled. The reply returns 0 with no
	// output data (+0x38, the flags of the 8-byte values at +0x48, +0x58 and +0x68, left 0). ps2_emu then takes
	// the authentication as not done (0x4fc10: the result is 1 when the flags are 0) but goes on, as both of its
	// callers ignore the result (0x24b78, 0x25438). A host optical drive reads a PlayStation 2 disc without it.
	void dispatcher_receive(lv1_state& lv1s, std::span<const u8> request)
	{
		const u32 service = read_from_ptr<be_t<u32>>(request, 4);
		const u64 packet_id = read_from_ptr<be_t<u64>>(request, 0x10);
		const u64 function_id = read_from_ptr<be_t<u64>>(request, 0x18);
		const u32 response_size = read_from_ptr<be_t<u32>>(request, 0xc);

		if (packet_id != 0x5005 || request.size() < 0x38)
		{
			fmt::throw_exception("Dispatcher: packet 0x%x of service 0x%x (function 0x%x, 0x%x bytes) is not implemented", packet_id, service, function_id, request.size());
		}

		lv1.warning("Dispatcher: PlayStation 2 disc authentication (packet 0x5005) answered without authenticating");

		std::vector<u8> reply(0x10 + std::max<usz>(response_size, 0x28));
		std::memcpy(reply.data(), request.data(), std::min(reply.size(), usz{0x38}));
		write_to_ptr<be_t<u32>>(reply, 0x20, 0);

		auto& vp = lv1s.vuart_ports.at(10);

		if (reply.size() > vp.rx_buffer_size - vp.rx.size())
		{
			fmt::throw_exception("Dispatcher: a reply of 0x%x bytes does not fit port 10's buffer", reply.size());
		}

		vp.rx.insert(vp.rx.end(), reply.begin(), reply.end());
		vuart_update_interrupt(lv1s, 10);
	}

	// lparmgr shuts the partition down (0x8001d3e0: " lparmgr : shutdown %s partition... ", the process call 0x80032c5c
	// that stops it) and its state machine destroys it (0x8001d45c) and boots the partition of the next kind
	// (0xc0000570). Kind 2 is the PlayStation 2 partition, whose class lparmgr picks by the hardware configuration
	// (0x8001d0c0..0x8001d190): SCE_CELLOS_SYSTEM_MGR_PS2 (PS2_LPAR) when sys.hw.config has bit 8 and not bit 61
	// (0x8001e9d0, a console with the PS2 chips); default.spp names its image /local_sys0/ps2emu/ps2_emu.self, the
	// flash FAT the GameOS mounts as /dev_flash. Kind 1 is the GameOS (0x8001e464), whose kernel is RPCS3's lv2: the
	// emulator boots it as it boots the GameOS at power-on, with the system software's shell, /dev_flash/vsh/module/
	// vsh.self, the program lv2 starts. The other kinds have not been followed.
	//
	// The partition is the emulator's guest: its memory, its threads and the objects of its kernel. The emulator
	// destroys it and boots the next in the same run (Emulator::SwapPartition), while lv1 and lparmgr (g_lparmgr)
	// go on.
	void shutdown_partition()
	{
		const bool ps2_chips = !(lv1_sys_hw_config >> 61 & 1) && (lv1_sys_hw_config >> 8 & 1);
		const std::optional<u64> next_kind = g_lparmgr.next_kind;
		std::string image;

		if (next_kind == 1)
		{
			image = vfs::get("/dev_flash/vsh/module/vsh.self");
		}
		else if (next_kind == 2 && ps2_chips)
		{
			image = vfs::get("/dev_flash/ps2emu/ps2_emu.self");
		}
		else
		{
			fmt::throw_exception("lparmgr: booting partition kind %s after the shutdown has not been followed",
				next_kind ? fmt::format("%u", *next_kind) : std::string("(none set)"));
		}

		lv1.success("lparmgr: the partition is shut down; booting partition kind %u with %s (inter-lpar parameter of 0x%x bytes)",
			*next_kind, image, g_lparmgr.inter_lpar_parameter.size());

		Emu.CallFromMainThread([image]()
		{
			Emu.SwapPartition(image);
		});
	}

	// A system manager message the partition sent on virtual UART port 2, as lparmgr handles it (lv1 process
	// 1, 0x8001b014): the header is Linux's struct ps3_sys_manager_header (drivers/ps3/ps3-sys-manager.c),
	// and the service is the low byte of its service id (header byte 9), which indexes lparmgr's table of
	// handlers at 0x8003e020 (above 0x3d the handler of service 6).
	void sysmgr_receive(lv1_state& lv1s, std::span<const u8> header, std::span<const u8> payload)
	{
		const u8 service = header[9];
		lv1.notice("System manager: from the partition, service %u, 0x%x bytes", service, payload.size());

		switch (service)
		{
		case 5:
		{
			// Set the next operation (0x8001beac, Linux's ps3_sys_manager_send_next_op): payload byte 1 is the
			// operation (0x82 rebooting the partition, 1 and 2 the system's shutdown and reboot, 17 and 18 the
			// shutdown variants of 0x8001bef4) and byte 2 the operating system to start next. lparmgr checks the
			// partition's privileges (its record's +456) and keeps the choice for the shutdown request that
			// follows. No answer.
			if (payload.size() < 3)
			{
				break;
			}

			const u8 op = payload[1];
			const u8 os = payload[2];
			std::lock_guard lock(g_lparmgr_mutex);
			g_lparmgr.next_op = op;
			g_lparmgr.next_os = os;

			// The partition's record: its operating system at +24 and its privileges at +456. The GameOS's class
			// (0x8001e464) has operating system 1 and sets 0x03fbf7ee; PS2_LPAR's (0x8001e364 -> 0x8001e2a8) has
			// operating system 2 and sets 0x0201226c; the base class (0x8001e02c) starts both at 0.
			const bool gameos = lv1s.laid == gameos_partition_laid;

			if (!gameos && lv1s.laid != ps2_partition_laid)
			{
				fmt::throw_exception("System manager: the next operation from partition LAID 0x%x, whose record has not been followed", lv1s.laid);
			}

			const u8 own_os = gameos ? 1 : 2;
			const u64 privileges = gameos ? 0x03fbf7ee : 0x0201226c;

			if (op != 0x82)
			{
				// The system's shutdown and reboot (1, 2) and their variants (17, 18), 0x8001bf20: with privilege 2
				// lparmgr keeps the operation (0xc0000578) and, for a payload byte 0 of 1, ORs the word at +4 into
				// 0xc00006b0; without it, it logs "can't do sysop %d (no privilege)" and goes to 0x80020d78. What
				// the shutdown does with these operations has not been followed.
				fmt::throw_exception("System manager: the next operation 0x%x (operating system %u, privilege %s) has not been followed", op, os, privileges & 2 ? "held" : "not held");
			}

			// Operation 0x82 (0x8001bf88): operating system 4 with privilege 0x400000 goes to 0x8001bfcc, and a
			// partition of operating system 4 to its own checks, neither followed. Otherwise the partition needs
			// privilege 4 to name operating system 1 and 8 to name 2 (0x8001c110 -> 0x8001bfdc, 0x8001bfe8); without
			// it, or for another operating system, lparmgr logs "can't boot gos, id=%d (no privilege)" and goes to
			// 0x80020d78, which has not been followed.
			const u64 needed = os == 1 ? 4 : os == 2 ? 8 : 0;

			if (os == 4 || !(privileges & needed))
			{
				fmt::throw_exception("System manager: the next operation 0x82 for operating system %u (0x8001bfcc, 0x8001c0c8) has not been followed", os);
			}

			// An operating system other than the partition's own is written to the flash parameter sys.boot.gos as
			// os - 1 (0x8001c004 -> 0x80032ad4; "rewrite %d failed" otherwise)
			if (os != own_os)
			{
				g_lparmgr.boot_gos = static_cast<u8>(os - 1);
				lv1.notice("lparmgr: sys.boot.gos is rewritten to %u", os - 1);
			}

			// 0x8001c080: the next operation 0x82 (0xc0000578) and the kind of partition to boot (0xc0000570)
			g_lparmgr.next_kind = os == 2 ? 2 : os == 4 ? 3 : os == 1 ? 1 : 5;
			lv1.notice("System manager: next operation 0x82, partition kind %u (operating system %u)", *g_lparmgr.next_kind, os);
			return;
		}
		case 10:
		{
			// The inter-lpar parameter for the partition started next (0x8001b6c0): byte 1 is its type and the
			// halfword at +2 its length. For types 0 and 1 lparmgr copies that many bytes (at most 0x600, "inter lpar
			// parameter size over") from +8 into its buffer, replacing what it held (0x800348f8, 0x80020adc); type 3
			// goes to 0x80020b88 for a partition whose record has bit 0x01000000 of +456, which has not been
			// followed; other types are dropped. No answer. ps2_emu sends it when it quits (0x1f03c, 0x5a8 bytes):
			// type 1, length 0x5a0, its exit code at +8, then 128 and 256 bytes of its state (0x500d68 +540 and
			// +280), a word and 1024 bytes (+668, +672) and 16 more (+2384).
			if (payload.size() < 4)
			{
				break;
			}

			const u8 type = payload[1];
			const u32 length = std::min<u32>(read_from_ptr<be_t<u16>>(payload, 2), 0x600);

			if (type == 3)
			{
				fmt::throw_exception("System manager: an inter-lpar parameter of type 3 (0x80020b88) is not implemented");
			}

			if (type > 1)
			{
				return;
			}

			if (payload.size() < 8 + length)
			{
				fmt::throw_exception("System manager: an inter-lpar parameter of 0x%x bytes in a packet of 0x%x: what lparmgr copies past the packet has not been determined", length, payload.size());
			}

			{
				std::lock_guard lock(g_lparmgr_mutex);
				g_lparmgr.inter_lpar_parameter.assign(payload.begin() + 8, payload.begin() + 8 + length);
			}

			std::string text;

			for (usz i = 12; i < std::min<usz>(payload.size(), 12 + 128 + 256); i++)
			{
				text += payload[i] >= 0x20 && payload[i] < 0x7f ? static_cast<char>(payload[i]) : payload[i] ? '.' : ' ';
			}

			lv1.warning("System manager: the partition leaves a parameter of 0x%x bytes for the next one: code %u, text \"%s\"",
				payload.size(), payload.size() > 8 ? payload[8] : 0, fmt::trim(text));
			return;
		}
		case 1:
		{
			// A request (0x8001afc0, Linux's ps3_sys_manager_send_request_shutdown): with byte 1 at 1 and byte 2 at 0,
			// lparmgr shuts the partition down (0x8001da40 -> 0x8001d790); other requests go to 0x8001af6c, which has
			// not been followed. 0x8001d790 takes the request only from a running partition (state 2 at +16, "shutdown
			// %s rejected (invalid lpar state %d)" otherwise), which the model's partition is. It logs "start
			// shutdown partition", tells its thermal and AV settings managers (0x800194d0, not modelled), and sends
			// the partition the shutdown command: service 3 with {1, 1} (0x8001aea0), after which it waits for the
			// response (0xc000d19f set at 0x8001aee0).
			if (payload.size() < 3 || payload[1] != 1 || payload[2] != 0)
			{
				break;
			}

			{
				std::lock_guard lock(g_lparmgr_mutex);
				lv1.notice("System manager: start shutdown partition (next operation 0x%x, operating system %u)", g_lparmgr.next_op, g_lparmgr.next_os);
				g_lparmgr.command_sent = true;
			}

			u8 command[16]{1, 1};
			sysmgr_send(lv1s, 3, 0, command);

			// The partition takes itself down and then answers with the response (service 2). ps2_emu stops its
			// pads, its storage, AV and Ethernet devices, closes them, gives back the RSX's context, memory, devices
			// and itself, and destroys its SPEs (0x20c10 and the functions it calls) before it answers.

			return;
		}
		case 2:
		{
			// A response (0x8001a724): byte 4 is its type; a type other than 0 is logged ("receive unknown response")
			// and dropped. A response while lparmgr waits for one after its command (0xc000d19f) ends the wait and
			// shuts the partition down (0x8001d3e0).
			if (payload.size() < 5)
			{
				break;
			}

			if (payload[4] != 0)
			{
				lv1.error("System manager: a response of unknown type %u", payload[4]);
				return;
			}

			std::lock_guard lock(g_lparmgr_mutex);

			if (!std::exchange(g_lparmgr.command_sent, false))
			{
				return;
			}

			// 0x8001d690: the destruction keeps the partition's operating system and the boot failure reason
			g_lparmgr.last_os = lv1s.laid == gameos_partition_laid ? 1 : 2;
			g_lparmgr.last_failure = 0;
			shutdown_partition();
			return;
		}
		case 8:
		{
			// Set attributes (0x8001a6b4): the attribute word at offset 4 of the payload unmasks, for the four
			// event kinds of the table at 0x8003a4ac, their events for the partition (0x80021848). Events queued
			// while they were masked would be sent then; none of lparmgr's event sources (the system
			// controller's buttons and thermal alerts) fires during the boot. No answer.
			// (a shorter payload leaves lparmgr reading what its buffer held before, not modelled)
			if (payload.size() < 8)
			{
				break;
			}

			lv1s.sysmgr_attributes = read_from_ptr<be_t<u32>>(payload, 4);
			return;
		}
		case 9:
		{
			// 0x8001c144: the operation is payload byte 1
			if (payload.size() < 2)
			{
				break;
			}

			const u32 tag = read_from_ptr<be_t<u32>>(header, 12);
			const u8 op = payload[1];

			if (op == 2)
			{
				// Operation 2 answers with service 11 and 16 bytes (0x8001c188..0x8001c1e4, built at 0x80019db4):
				// {2, A, B, 0, C (32 bits), D (64 bits)}. A and B are the operating system of the partition lparmgr
				// destroyed last and the reason of a failed boot (0xc000d35d, 0xc000d35e, stored by 0x800206dc from
				// the destruction at 0x8001d690; the boot of the next kind does not touch them, 0x8001903c), 0 after
				// the power-on. C is the system controller's wake source (0xc000d2d8, 0x800220b8). D is +0x60 of
				// lparmgr's object for the partition (0x8001da40): the base class leaves it at 0 (0x8001e02c), and for
				// "PS3_LPAR" lparmgr fills it with the boot parameter of the system controller's EEPROM (item 98, 8
				// bytes, 0x800196e8) unless that reads -1, or from its thermal manager (0x800245cc), so it is 0 for
				// the PS2 partition. ps2_emu keeps only byte 15, as a product code if it is 0x83 to 0x8e
				// (0x1f7a0..0x1f7b0).
				//
				// APPROXIMATION: the wake source and the GameOS's boot parameter are values of the system controller
				// that have not been determined; the model gives the values RPCS3's lv2 returned from sys_sm_get_params
				// before it asked lparmgr, wake source 0x200 and boot parameter 7.
				u8 reply[16]{op};
				{
					std::lock_guard lock(g_lparmgr_mutex);
					reply[1] = g_lparmgr.last_os;
					reply[2] = g_lparmgr.last_failure;
				}

				write_to_ptr<be_t<u32>>(reply, 4, 0x200);
				write_to_ptr<be_t<u64>>(reply, 8, lv1s.laid == gameos_partition_laid ? 7 : 0);
				sysmgr_send(lv1s, 11, tag, reply);
				return;
			}

			if (op != 1)
			{
				break;
			}

			// Operation 1 sends the inter-lpar parameter back as service 10: {1, 0, size (16 bits), 0} and then
			// the parameter's bytes, the size counting down as lparmgr writes them, so the parameter is given
			// once (0x8001c1ec..0x8001c288)
			std::vector<u8> parameter;
			{
				std::lock_guard lock(g_lparmgr_mutex);
				parameter = std::exchange(g_lparmgr.inter_lpar_parameter, {});
			}

			u8 reply[8]{op, 0};
			write_to_ptr<be_t<u16>>(reply, 2, static_cast<u16>(parameter.size()));
			sysmgr_send(lv1s, 10, tag, reply, parameter);
			return;
		}
		default: break;
		}

		std::string hex;

		for (u8 byte : payload)
		{
			fmt::append(hex, "%02x", byte);
		}

		fmt::throw_exception("System manager: service %u from the partition is not implemented (payload %s)", service, hex);
	}

	// The bus and device checks lv1's device calls share: a bus id above 4 is an illegal first argument (each
	// call checks it first, e.g. lv1 4.93 0x305ac8), one of the buses 1 to 4 has to be named and the device has
	// to be on it (NO_ENTRY for the first and second arguments, 0x2363e0). Only the south bridge's four devices
	// are modelled. Returns 0 when the device may be used, or the status to answer.
	u64 check_sb_device(const lv1_state& lv1s, std::string_view call, u64 bus_id, u64 dev_id, bool must_be_open)
	{
		if (bus_id > 4)
		{
			return lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 1);
		}

		if (bus_id == 0)
		{
			return lv1_status(LV1_NO_ENTRY, 1);
		}

		// bus2 finds the device by id in the PCI host's list (0x236568 -> 0x232b5c), which has the PS2 chip only
		if (bus_id == 2)
		{
			if (dev_id != 0)
			{
				return lv1_status(LV1_NO_ENTRY, 2);
			}
		}
		else if (bus_id == 4)
		{
			// The storage devices by slot (0x236594 -> 0x2365e0): slots 0 to 6, of which the model's console
			// fills 0 to 3 (see the repository); -1 names the storage system itself, the object lv1's boot builds
			// at 0x2512a4 and keeps at 0x368388 (constructor 0x2527d0 -> 0x259280)
			if (dev_id != umax && dev_id > 3)
			{
				return lv1_status(LV1_NO_ENTRY, 2);
			}
		}
		else if (bus_id != 1)
		{
			fmt::throw_exception("%s(%u, %u): the devices of this bus are not modelled", call, bus_id, dev_id);
		}
		else if (dev_id > 3)
		{
			return lv1_status(LV1_NO_ENTRY, 2);
		}

		// The device's own check (0x2364b8) has not been followed; using a device the partition has not opened
		// stops here
		if (must_be_open && !lv1s.open_devices.contains({bus_id, dev_id}))
		{
			fmt::throw_exception("%s(%u, %u): device not open", call, bus_id, dev_id);
		}

		return 0;
	}

	// The rate of the vertical blank of a video id, as lparmgr's AV manager sets the head's timing for it
	// (0x8000d8ec -> 0x8002622c -> 0x800005e4 -> 0x80025c9c). 0x80025c9c refuses ids 2, 4 and those above 41
	// (0x80025d10, 0x80025d3c) and turns the others into an index of its mode table with the jump table at
	// 0x80025d3c; 0x8000045c copies the index's entry of that table (0x80039148, 24 bytes each), which starts with
	// the mode's field rate as a float: 59.94, 50, 60, 23.97, 24 or 47.95 Hz. RPCS3 counts the vertical blank as
	// an integer rate, slowed by 1000/1001 for the NTSC rates (vblank_ntsc), which gives each of these exactly.
	struct vblank_refresh
	{
		u32 rate;
		bool ntsc;
	};

	std::optional<vblank_refresh> video_mode_refresh(u32 vid)
	{
		// 0x80025d3c's cases (0x80025de0..0x80025ea8), by video id from 1; 0 for the ids sent to 0x80026040
		static constexpr u8 mode_index[41] =
		{
			2, 0, 4, 0, 5, 6, 8, 9, 10, 11, 12, 13, 16, 17, 18, 1, 4, 7, 14, 15,
			19, 20, 21, 22, 23, 24, 20, 21, 23, 24, 10, 11, 8, 9, 12, 13, 12, 13, 25, 26,
			27,
		};

		// The first word of each entry of 0x80039148, from index 1
		static constexpr vblank_refresh mode_rate[27] =
		{
			{60, true}, {60, true}, {50, false}, {50, false}, {60, true}, {50, false}, {60, false}, {60, true}, {50, false},
			{60, true}, {50, false}, {60, true}, {50, false}, {24, true}, {24, false}, {60, false}, {60, false}, {60, false},
			{60, false}, {60, true}, {50, false}, {48, true}, {24, true}, {24, false}, {60, true}, {60, true}, {50, false},
		};

		if (vid == 0 || vid > std::size(mode_index) || !mode_index[vid - 1])
		{
			return std::nullopt;
		}

		return mode_rate[mode_index[vid - 1] - 1];
	}

	// What the AV output sends the display, from the partition's AVB_PARAM packet (cid 0x04000001; Linux's
	// ps3av_pkt_avb_param): after the header four counts, of video mode packets (ps3av_pkt_video_mode, cid
	// 0x01000002: the head at +8, the width at +22, the height at +26), audio mode packets, AV video packets
	// (ps3av_pkt_av_video_cs, cid 0x00010001: the aspect at +19, 0 = 16:9, 1 = 4:3) and AV audio packets, each
	// packet {u16 version, u16 size of what follows the first 4 bytes, u32 cid, ...}. The display shows the head's
	// picture of that width and height over the whole screen, at the aspect the output signals (the WSS or
	// HDMI AVI InfoFrame aspect), so RPCS3's presentation is given that size and aspect. The video mode
	// packet's video id (Linux's PS3AV_CMD_VIDEO_VID_*, the u32 at +16) also sets the head's timing, and so the
	// rate of the vertical blank, at which the RSX flips (see video_mode_refresh).
	void avb_param_to_display(std::span<const u8> packet)
	{
		if (packet.size() < 16)
		{
			return;
		}

		const u32 counts = read_from_ptr<be_t<u16>>(packet, 8) + read_from_ptr<be_t<u16>>(packet, 10) + read_from_ptr<be_t<u16>>(packet, 12) + read_from_ptr<be_t<u16>>(packet, 14);
		auto& conf = g_fxo->get<rsx::avconf>();

		usz pos = 16;
		for (u32 i = 0; i < counts && pos + 8 <= packet.size(); i++)
		{
			const usz size = 4 + read_from_ptr<be_t<u16>>(packet, pos + 2);
			const u32 cid = read_from_ptr<be_t<u32>>(packet, pos + 4);

			if (pos + size > packet.size())
			{
				break;
			}

			if (cid == 0x01000002 && size >= 28)
			{
				const u32 vid = read_from_ptr<be_t<u32>>(packet, pos + 16);
				const u16 width = read_from_ptr<be_t<u16>>(packet, pos + 22);
				const u16 height = read_from_ptr<be_t<u16>>(packet, pos + 26);

				if (width && height)
				{
					conf.resolution_x = width;
					conf.resolution_y = height;
				}

				if (const auto refresh = video_mode_refresh(vid))
				{
					g_cfg.video.vblank_rate.set(refresh->rate);
					g_cfg.video.vblank_ntsc.set(refresh->ntsc);
					lv1.notice("AV settings: video id %u, the vertical blank at %u%s Hz", vid, refresh->rate, refresh->ntsc ? "*1000/1001" : "");
				}
				else
				{
					fmt::throw_exception("AV settings: video id %u, which lparmgr refuses (0x80025d10)", vid);
				}
			}
			else if (cid == 0x00010001 && size >= 20)
			{
				conf.aspect = packet[pos + 19] == 1 ? CELL_VIDEO_OUT_ASPECT_4_3 : CELL_VIDEO_OUT_ASPECT_16_9;
			}

			pos += size;
		}

		lv1.notice("AV settings: the display shows %ux%u at %s", conf.resolution_x, conf.resolution_y, conf.aspect == CELL_VIDEO_OUT_ASPECT_4_3 ? "4:3" : "16:9");
	}

	// An answer of lparmgr's AV settings manager on port 0 (0x80008c4c, 0x80007cf4): Linux's ps3av_reply_hdr, the
	// version 0x205, the size of what follows it, the command id with bit 31 set, the status, then the data
	void avset_send(lv1_state& lv1s, u32 cid, u32 status, std::span<const u8> data = {})
	{
		auto& vp = lv1s.vuart_ports.at(0);

		if (12 + data.size() > vp.rx_buffer_size - vp.rx.size())
		{
			fmt::throw_exception("AV settings: an answer of 0x%x bytes does not fit port 0's buffer", 12 + data.size());
		}

		u8 header[12]{};
		write_to_ptr<be_t<u16>>(header, 0, 0x205);
		write_to_ptr<be_t<u16>>(header, 2, static_cast<u16>(8 + data.size()));
		write_to_ptr<be_t<u32>>(header, 4, cid | 0x80000000);
		write_to_ptr<be_t<u32>>(header, 8, status);

		vp.rx.insert(vp.rx.end(), std::begin(header), std::end(header));
		vp.rx.insert(vp.rx.end(), data.begin(), data.end());

		lv1.notice("AV settings: to the partition, cid 0x%x, status 0x%x, 0x%x bytes", cid, status, data.size());
		vuart_update_interrupt(lv1s, 0);
	}

	// A packet the partition sent to lparmgr's AV settings manager (lv1 process 1, receive loop 0x8000883c):
	// Linux's PS3AV protocol, {u16 version, u16 size of what follows, u32 cid, ...}. A version other than
	// 0x205 is answered with status 3 (0x800088c8), for the low 16 bits of the cid as the other errors are. The
	// cid names a command object (0x8000d460; a cid it does not know is dropped, 0x80008b18), whose methods
	// the executor calls (0x80007bb4): the packet size it takes (+0x18, status 0xa when it differs), whether it
	// is allowed (+0x28, status 0xc when not), then the command (+0x10), which queues its own answer.
	void avset_receive(lv1_state& lv1s, std::span<const u8> packet)
	{
		const u16 version = read_from_ptr<be_t<u16>>(packet, 0);
		const u32 cid = read_from_ptr<be_t<u32>>(packet, 4);
		lv1.notice("AV settings: from the partition, cid 0x%x, 0x%x bytes", cid, packet.size());

		if (version != 0x205)
		{
			avset_send(lv1s, cid & 0xffff, 3);
			return;
		}

		// The command objects (avcmds.py): the packet size they take (+0x18) and whether they are allowed (+0x28).
		// 0x80005ef8 always allows; 0x8000ce74 and 0x8000ce80 return the byte at 0xc000cecc, which 0x800073b8
		// sets for PS3_LPAR and the PS2 partitions.
		struct command
		{
			u32 size;
			bool allowed;
		};

		command cmd{};

		switch (cid)
		{
		case 0x00000001: cmd = {12, true}; break; // vtable 0x8003db68: 0x80013f64, 0x80005ef8
		case 0x00000004: cmd = {12, true}; break; // vtable 0x8003dd60: 0x8001621c, 0x80005ef8
		case 0x01000001: cmd = {8, true}; break; // vtable 0x8003d028: 0x80008dbc, 0x80005ef8
		case 0x01000004: cmd = {20, true}; break; // vtable 0x8003d0b8: 0x80008dd8, 0x80005ef8
		case 0x01000009: cmd = {8, true}; break; // vtable 0x8003d190: 0x80008df0, 0x8000ce80
		case 0x0100000a: cmd = {8, true}; break; // vtable 0x8003d1d8: 0x80008df8, 0x8000ce74
		case 0x02000001: cmd = {8, true}; break; // vtable 0x8003d2b0: 0x80008e08, 0x80005ef8
		case 0x02000002: cmd = {68, true}; break; // vtable 0x8003d2f8: 0x80008e10, 0x80005ef8
		case 0x02000003: cmd = {0, true}; break; // vtable 0x8003d340: 0x80005eec (any size), 0x80005ef8
		case 0x02000004: cmd = {12, true}; break; // vtable 0x8003d388: 0x80008e18, 0x80005ef8
		case 0x02000005: cmd = {12, true}; break; // vtable 0x8003d3d0: 0x80008e20, 0x80005ef8
		case 0x02000007: cmd = {28, true}; break; // vtable 0x8003d460: 0x80008e30, 0x80005ef8
		default:
		{
			// PROOF OF CONCEPT: the other commands ps2_emu sends (Linux's PS3AV ids: 0x10002 AV_VIDEO_MUTE, 0x20002
			// AV_AUDIO_MUTE, 0x20003 AV_ACP_CTRL, 0x4000001 AVB_PARAM) run in two phases: the first sends a request
			// to the AV hardware (0x800171c8 builds a 48-byte packet of type 12 for 0x10002, 0x8001352c for 0x20003)
			// and the command stays pending; the second answers from the hardware's reply. 0x10002 answers status 0
			// when byte 16 of the reply is 0x8c and 2 otherwise (0x80017344), 0x20003 0 when the halfword at +18 is
			// 0 and 4 otherwise (0x8001367c). The AV hardware's protocol is not modelled: these are answered as done
			// without data.
			lv1.warning("AV settings: command 0x%x (%s) is answered as done without being run", cid, fmt::buf_to_hexstring(packet.data(), packet.size()));
			cmd = {0, true};

			if (cid == 0x04000001)
			{
				avb_param_to_display(packet);
			}
			break;
		}
		}

		// A size of 0 takes any (0x80007c24)
		if (cmd.size && packet.size() != cmd.size)
		{
			avset_send(lv1s, cid & 0xffff, 0xa);
			return;
		}

		if (!cmd.allowed)
		{
			avset_send(lv1s, cid & 0xffff, 0xc);
			return;
		}

		// Each command answers status 0xd when the answer buffer has 11 bytes or less left, which the model's never
		// has; their other statuses follow.
		switch (cid)
		{
		case 0x00000001:
		{
			// 0x80014030: ORs the word at +8 into 0xc000d050 and keeps the version; status 0, without data unless bit
			// 31 of that word is set, when 4 bytes follow from 0x8001e9d0 (not followed)
			if (read_from_ptr<be_t<u32>>(packet, 8) & 0x80000000)
			{
				fmt::throw_exception("AV settings: command 0x1 with bit 31 of its word set (0x8001e9d0) is not implemented");
			}

			avset_send(lv1s, cid, 0);
			return;
		}
		case 0x00000004:
		{
			// AV_GET_MONITOR_INFO (0x80016b24), the port the halfword at +8: a port above 1 but 0x10 is status 4.
			// For HDMI ports 0 and 1 lparmgr asks the AV hardware for the port's monitor (0x800163d0, a 48-byte
			// packet of type 13) and answers from its reply: status 2 without data unless byte 16 of the reply is
			// 0x8d (0x80015340), else the 204 bytes of Linux's ps3av_info_monitor that 0x8001652c builds. It clears
			// them (0x8001548c), puts the port in byte 0, and when the reply's monitor byte (+18; bit 7 a DVI
			// monitor, the others a monitor present) has its low 7 bits clear it sets monitor type 0 (byte 11) and
			// stops there (0x800165b0): no monitor, no resolutions. The model has no HDMI monitor: the emulator's
			// display is its own window. APPROXIMATION: that the AV hardware answers a read of an empty HDMI port
			// with 0x8d (a completed read) and a monitor byte of 0 has not been determined; lparmgr's branch for
			// that byte is the answer it has for no monitor. ps2_emu asks for port 0 while it sets its audio up
			// (0x48b4c) and reads the 60 Hz and 50 Hz resolution bits (+28, +36).
			// For port 0x10 (AV MULTI) lparmgr builds the answer itself (0x80016224), not followed.
			const u16 port = read_from_ptr<be_t<u16>>(packet, 8);

			if (port == 0x10)
			{
				fmt::throw_exception("AV settings: GET_MONITOR_INFO of port 0x10 (0x80016224) is not implemented");
			}

			if (port > 1)
			{
				avset_send(lv1s, cid, 4);
				return;
			}

			u8 info[204]{};
			info[0] = static_cast<u8>(port);
			avset_send(lv1s, cid, 0, info);
			return;
		}
		case 0x01000001:
		case 0x02000001:
		{
			// 0x8000b508 and 0x8000bce4: tell an lparmgr object (0x01000001: its AV manager, 0x8002642c with 0xd on
			// [0xc000d4c8]; 0x02000001: 0x80005a38 on [0xc000d518]) and answer status 0 without data. What those
			// objects do with it has not been followed.
			avset_send(lv1s, cid, 0);
			return;
		}
		case 0x01000004:
		{
			// 0x8000cc70 on the AV manager [0xc000d4c8], the head the word at +8: the format checks of 0x80025b38 and
			// 0x800260ec (status 14 when either fails), then the head's registers are set. Both check with 0x800258c0:
			// the head at most 1, the halfword at +18 at most 1 and the word at +12 at most 16; the checks of the
			// halfword at +16 and the word at +12 being 0 or 7 are skipped for a partition whose type byte (+584) is
			// not 0, which 0x800073b8 sets to 2 for PS2_LPAR. 0x800260ec then has 0x800259cc check the head's mode
			// (+208), which has to be 0 for such a partition: it is 0 from 0x8002634c until command 0x01000006 sets
			// it (0x8002622c), and ps2_emu does not send that command.
			const u32 head = read_from_ptr<be_t<u32>>(packet, 8);
			const u32 format = read_from_ptr<be_t<u32>>(packet, 12);
			const u16 half = read_from_ptr<be_t<u16>>(packet, 18);
			avset_send(lv1s, cid, head > 1 || format > 16 || half > 1 ? 14 : 0);
			return;
		}
		case 0x01000009:
		case 0x0100000a:
		{
			// 0x8000bbcc and 0x8000bc58: call 0x800010dc or 0x8000111c on the AV manager and answer status 0 whatever
			// they return
			avset_send(lv1s, cid, 0);
			return;
		}
		case 0x02000002:
		{
			// 0x8000c988 -> 0x80004b60 on [0xc000d518] with the parameters from +8: an output (byte 8) other than 0,
			// 1, 0x10, 0x20 and 0x21, or a sampling frequency index (the word at +20) other than 2 to 7 (0x80004c70
			// table), fails and the answer is status 17; otherwise 0x80004918 sets the audio block for that output and
			// succeeds (status 0)
			const u8 output = packet[8];
			const u32 fs = read_from_ptr<be_t<u32>>(packet, 20);
			const bool output_ok = output == 0 || output == 1 || output == 0x10 || output == 0x20 || output == 0x21;

			// The packet is Linux's ps3av_pkt_audio_mode (PS3AV_CID_AUDIO_MODE): the channels at +16 (0 for two), the
			// sampling frequency at +20 (3 for 48 kHz), the sample size at +24 (1 for 16 bits), the format at +28 (1
			// for PCM) and the source at +32 (0 the serial outputs). ps2_emu sends two channels of 16-bit PCM at 48
			// kHz from the serial outputs to each port (0x00, 0x10, 0x20), what lv1_audio_out plays; any other
			// setting has not been followed.
			if (output_ok && fs - 2 <= 5)
			{
				const u32 channels = read_from_ptr<be_t<u32>>(packet, 16);
				const u32 bits = read_from_ptr<be_t<u32>>(packet, 24);
				const u32 format = read_from_ptr<be_t<u32>>(packet, 28);
				const u32 source = read_from_ptr<be_t<u32>>(packet, 32);

				if (channels != 0 || fs != 3 || bits != 1 || format != 1 || source != 0)
				{
					fmt::throw_exception("AV settings: audio mode of port 0x%x with channels %u, frequency %u, sample size %u, format %u, source %u has not been followed", output, channels, fs, bits, format, source);
				}
			}

			avset_send(lv1s, cid, output_ok && fs - 2 <= 5 ? 0 : 17);
			return;
		}
		case 0x02000003:
		{
			// 0x8000c8d0: hands the parameters (from +8) to 0x80004f60 on [0xc000d518], which sets the audio
			// outputs from the first byte (0, 1, 0x10, 0x11, 0x20, 0x21) and byte 4 and always succeeds (status
			// 0x11 would be its failure); status 0 without data
			avset_send(lv1s, cid, 0);
			return;
		}
		case 0x02000004:
		case 0x02000005:
		case 0x02000007:
		{
			// 0x8000c818, 0x8000c760 and 0x8000c5f0: 0x800056e0, 0x800059f0 and 0x80004ea8 on [0xc000d518] set the
			// audio block and always succeed; status 0 without data (17 would be their failure)
			avset_send(lv1s, cid, 0);
			return;
		}
		default:
		{
			avset_send(lv1s, cid, 0);
			return;
		}
		}
	}

	// The device checks of the storage request calls (0x251be0, 0x251d70): a storage device by slot (0x251bf0,
	// NO_ENTRY without an argument when the slot is empty; -1 the storage system itself) that the partition holds
	// open (the device's method +0x30, WRONG_STATE otherwise)
	u64 check_storage_request(const lv1_state& lv1s, std::string_view, u64 dev_id)
	{
		if (dev_id != umax && dev_id > 3)
		{
			return lv1_status(LV1_NO_ENTRY);
		}

		if (!lv1s.open_devices.contains({4, dev_id}))
		{
			return lv1_status(LV1_WRONG_STATE);
		}

		return 0;
	}

	// Bits of the first doubleword of a hashed page table entry (Book III v2.02 4.4.2.1)
	constexpr u64 hpte_v_valid = 1ull << 0;
	constexpr u64 hpte_v_large = 1ull << 2;

	// The address space an lv1 call names: 0 is the one selected for the PPE (lv1 4.93 0x2d1c90), which is how
	// Linux uses it (PS3_LPAR_VAS_ID_CURRENT, arch/powerpc/platforms/ps3/htab.c). nullptr if the id names none.
	lv1_vas* find_vas(lv1_state& lv1s, u64 vas_id)
	{
		if (!vas_id)
		{
			if (!lv1s.selected_vas)
			{
				fmt::throw_exception("lv1: the hash table of the partition's initial address space has not been investigated");
			}

			vas_id = lv1s.selected_vas;
		}

		const auto found = lv1s.vases.find(vas_id);
		return found == lv1s.vases.end() ? nullptr : &found->second;
	}

	u32 plug_word(u64 plug)
	{
		return static_cast<u32>(plug / 64);
	}

	u64 plug_bit(u64 plug)
	{
		return 1ull << (63 - plug % 64);
	}

	named_thread<ppu_thread>* get_hw_thread(lv1_state& lv1s, u32 hw_thread)
	{
		return idm::check_unlocked<named_thread<ppu_thread>>(lv1s.ppu_ids[hw_thread]);
	}

	// The external interrupt condition of a thread exists while one of its plugs is raised and enabled
	void update_external_line(lv1_state& lv1s, u32 hw_thread)
	{
		const auto& irq = lv1s.irq[hw_thread];

		bool pending = false;

		for (u32 i = 0; i < 4; i++)
		{
			pending |= (irq.status[i] & irq.enabled(i)) != 0;
		}

		// The GameOS kernel's thread: RPCS3's lv2 takes the interrupt where it waits on the line
		if (lv1s.laid == gameos_partition_laid)
		{
			auto& line = g_gameos_external_line[hw_thread];

			if (line.exchange(pending) != static_cast<u32>(pending) && pending)
			{
				line.notify_all();
			}

			return;
		}

		if (auto ppu = get_hw_thread(lv1s, hw_thread))
		{
			if (ppu->supervisor->external_pending.exchange(pending) != static_cast<u32>(pending) && pending)
			{
				ppu->supervisor->external_pending.notify_one();

				// The thread may be in the compiled island (ppu_compile_supervisor_island), which looks at its state at
				// each function's entry and not at the External condition: the notification flag sends it back to the
				// interpreter, which clears the flag and takes the interrupt between two instructions, as the
				// processor does
				ppu->state += cpu_flag::notify;
			}
		}
	}

	// The logical PU and thread a call names (lv1 4.93 0x2e9f5c..0x2e9f74, 0x2ea05c..0x2ea070 and the same in each
	// such call): the partition's logical PU (an object of class 0x3030000000000001 in state 1, NO_ENTRY for the
	// first argument otherwise) and one of its threads (0x2bf2fc gives two, NO_ENTRY for the second argument).
	// Returns 0 when both name something.
	u64 check_ppe_thread(const lv1_state& lv1s, u64 ppe_id, u64 thread_id)
	{
		if (ppe_id != lv1s.ppe_id)
		{
			return lv1_status(LV1_NO_ENTRY, 1);
		}

		if (thread_id >= 2)
		{
			return lv1_status(LV1_NO_ENTRY, 2);
		}

		return 0;
	}

	// Set or clear the status bit of a plug (lv1 4.93 0x2c65b8, 0x2c3794)
	void set_plug_status(lv1_state& lv1s, u32 hw_thread, u32 plug, bool raised)
	{
		auto& irq = lv1s.irq[hw_thread];
		auto& status = irq.status[plug_word(plug)];
		status = raised ? status | plug_bit(plug) : status & ~plug_bit(plug);

		if (irq.bitmap)
		{
			*vm::get_super_ptr<be_t<u64>>(irq.bitmap + plug_word(plug) * 8) = status;
		}

		update_external_line(lv1s, hw_thread);
	}

	// Raise an outlet (lv1 4.93 0x2df808): an outlet raised already stays as it is, and one that is not
	// connected yet makes its plug pending when it gets connected (0x2dfa94)
	void raise_outlet(lv1_state& lv1s, lv1_outlet& outlet)
	{
		if (outlet.raised)
		{
			return;
		}

		outlet.raised = true;

		if (outlet.hw_thread != umax)
		{
			set_plug_status(lv1s, outlet.hw_thread, outlet.plug, true);
		}
	}

	// Raise the event receive port of a storage device whose request is done. ps2_emu never enables the plug of
	// that port (it sets the bit in its mask bank at 0x225a0 after the one lv1_set_interrupt_mask of boot,
	// 0x3d50), so its dispatcher (0x3490) finds a done request at the thread's next interrupt: on the console as
	// in the model, the transfers of the Bluetooth module ps2_emu polls ("[BT-SCHED]") interrupt all the time.
	void raise_storage_port(lv1_state& lv1s, u64 dev_id)
	{
		const auto port = lv1s.storage_event_ports.find(dev_id);

		if (port == lv1s.storage_event_ports.end())
		{
			return;
		}

		raise_outlet(lv1s, lv1s.outlets.at(port->second));
	}

	// The emulator address of size bytes of the partition's memory from a logical partition address, all of them in
	// one region: its memory from address 0, or a region lv1_allocate_memory gave
	std::optional<u32> partition_memory(const lv1_state& lv1s, u64 lpar_addr, u64 size)
	{
		if (lpar_addr + size <= lv1s.region0_size)
		{
			return static_cast<u32>(lpar_addr);
		}

		const auto region = lv1s.memory_regions.upper_bound(lpar_addr);

		if (region == lv1s.memory_regions.begin())
		{
			return std::nullopt;
		}

		const auto& [base, memory] = *std::prev(region);

		if (lpar_addr - base >= memory.size || size > memory.size - (lpar_addr - base))
		{
			return std::nullopt;
		}

		return memory.addr + static_cast<u32>(lpar_addr - base);
	}

	// Hand the storage system object's next event to a read of the partition's session (0x2592e4 from 0x259464, and
	// 0x2597d8 / 0x258f14 when a device registers or is probed): with mask bit 0, the next device registered as
	// event 0 (device ready); with bit 1, the next device probed as event 1 (region probe). The 512-byte buffer
	// gets the type, then the entry's bus, device, type and port, each a doubleword (Linux's struct
	// ps3_notification_device_event, arch/powerpc/platforms/ps3/device-init.c), and the read is done with
	// status 0. Returns false while there is nothing to report.
	bool storage_session_deliver(lv1_state& lv1s, u64 tag, u32 buffer)
	{
		auto& session = *lv1s.storage_session;
		u64 type = 0;
		u64 entry = 0;

		if (session.mask & 1 && session.ready_next < lv1s.storage_device_table.size())
		{
			type = 0;
			entry = session.ready_next++;
		}
		else if (session.mask & 2 && session.probed_next < lv1s.storage_devices_probed)
		{
			type = 1;
			entry = session.probed_next++;
		}
		else if (session.mask & 4)
		{
			// Bit 2 (0x2595ec..) reports from another list of the object, which has not been followed
			fmt::throw_exception("lv1 storage system: events of mask bit 2 are not implemented");
		}
		else
		{
			return false;
		}

		const auto& device = lv1s.storage_device_table[entry];
		auto* event = vm::get_super_ptr<be_t<u64>>(buffer);
		event[0] = type;

		for (u32 i = 0; i < 4; i++)
		{
			event[1 + i] = device[i];
		}

		lv1.notice("lv1 storage system: event %u for device %d (type 0x%x, port %u), tag %u", type, static_cast<s64>(device[1]), device[2], device[3], tag);
		lv1s.storage_requests[umax][tag] = lv1_state::storage_request{true, 0};
		raise_storage_port(lv1s, umax);
		return true;
	}

	// lv1_storage_read and lv1_storage_write on the storage system object: its read (vtable +256, 0x2592e4) waits
	// for the session's next event, its write (+264, 0x25a664) takes the notify command. Both take one sector at
	// sector 0 with flags 0, ILLEGAL otherwise, and do not look at the region; the buffer is 512 bytes of the
	// partition's memory mapped with 0x254484 (WRONG_STATE for an address that is not memory, 0x25459c). The
	// request takes a tag of the object's 16 (BUSY without one, 0x25397c). Returns the call's status; the tag goes
	// to tag_out.
	u64 storage_system_request(lv1_state& lv1s, bool write, u64 start_sector, u64 sector_count, u64 flags, u64 buffer, u64& tag_out)
	{
		if (start_sector != 0 || sector_count != 1 || flags != 0)
		{
			return lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
		}

		// A read looks the partition's session up first (NO_ENTRY without one, 0x259394), a write after it has
		// read the buffer (INTERNAL, 0x25a7b0)
		if (!write && !lv1s.storage_session)
		{
			return lv1_status(LV1_NO_ENTRY);
		}

		if (!partition_memory(lv1s, buffer, 1))
		{
			return lv1_status(LV1_WRONG_STATE);
		}

		const auto data = partition_memory(lv1s, buffer, 512);

		if (!data)
		{
			fmt::throw_exception("lv1 storage system: a buffer at 0x%x that is not 512 bytes of one memory region is not implemented", buffer);
		}

		if (write)
		{
			// The notify command: an operation code that has to be 0 (ILLEGAL otherwise, 0x25a710) and the event
			// mask, which the session takes (0x25a8d0). lv1's own partition (id 1) gets mask 5 whatever it asks.
			const auto* command = vm::get_super_ptr<const be_t<u64>>(*data);

			if (command[0] != 0)
			{
				return lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
			}

			if (!lv1s.storage_session)
			{
				return lv1_status(LV1_INTERNAL_ERROR);
			}

			lv1s.storage_session->mask = command[1];
			lv1.notice("lv1 storage system: notify command, event mask 0x%x", command[1]);
		}

		auto& requests = lv1s.storage_requests[umax];
		const auto free_tag = std::find_if(requests.begin(), requests.end(), [](const auto& r) { return !r.has_value(); });

		if (free_tag == requests.end())
		{
			return lv1_status(LV1_BUSY);
		}

		const u64 tag = free_tag - requests.begin();
		*free_tag = lv1_state::storage_request{false, 0};
		tag_out = tag;

		if (write)
		{
			// The command is done at once (0x25a838)
			*free_tag = lv1_state::storage_request{true, 0};
			raise_storage_port(lv1s, umax);
			return LV1_SUCCESS;
		}

		// One read waits at a time (+72); a second one while it does has not been followed
		if (lv1s.storage_session->waiting)
		{
			fmt::throw_exception("lv1 storage system: a second read while one waits is not implemented");
		}

		if (!storage_session_deliver(lv1s, tag, *data))
		{
			auto& waiting = lv1s.storage_session->waiting.emplace();
			waiting.tag = tag;
			waiting.buffer = *data;
		}

		return LV1_SUCCESS;
	}

	// A storage device: the request the call started runs here, without lv1's lock (a read of the disc can take
	// tens of milliseconds, and ps2_emu's SPEs need the lock for their DMA translations), and its end is the
	// device's interrupt: the request is done with its status and the device's event receive port is raised.
	template <u64 DevId>
	struct lv1_storage_thread
	{
		void operator()()
		{
			auto& lv1s = g_fxo->get<lv1_state>();
			u32 done = 0;

			while (thread_ctrl::state() != thread_state::aborting)
			{
				if (lv1s.storage_started[DevId] == done)
				{
					thread_ctrl::wait_on(lv1s.storage_started[DevId], done);
					continue;
				}

				std::function<u64()> run;
				u64 tag;
				{
					std::lock_guard lock(lv1s.mutex);
					run = lv1s.storage_running[DevId]->run;
					tag = lv1s.storage_running[DevId]->tag;
				}

				const u64 status = run();

				std::lock_guard lock(lv1s.mutex);
				lv1s.storage_requests[DevId][tag] = lv1_state::storage_request{true, status};
				lv1s.storage_running[DevId].reset();
				done++;

				raise_storage_port(lv1s, DevId);
				lv1.trace("Storage device %u: tag %u done, status 0x%x", DevId, tag, status);

				// Then the queue's next request starts (the BD drive's 0x271ef0 after 0x25642c: the head slot freed, the
				// next slot that waits becomes the head and runs)
				if (!lv1s.storage_queued[DevId].empty())
				{
					lv1s.storage_running[DevId] = std::move(lv1s.storage_queued[DevId].front());
					lv1s.storage_queued[DevId].pop_front();
					lv1s.storage_started[DevId]++;
					lv1.trace("Storage device %u: tag %u starts after waiting", DevId, lv1s.storage_running[DevId]->tag);
				}
			}
		}

		static constexpr auto thread_name = DevId == 1 ? "lv1 Flash"sv : DevId == 2 ? "lv1 BD Drive"sv : "lv1 Disk"sv;
	};

	// Start a request on a storage device. lv1's device classes keep a ring of 16 entries of 88 bytes (+8 the
	// state: 1 free, 0 waiting, 2 running, 4 the head held while the drive is not ready, 3 cancelled) and start a
	// request at once when the entry the ring's head names is free (and, for the ATA and ATAPI devices, the drive is
	// ready): the flash 0x28010c (entries at +0x1970, head +0x1ef8, started by 0x27b62c), the disk's ATA device
	// 0x26e7b0 (+0x1860, head +0x1de8), the BD drive's ATAPI device 0x272be4 for commands and 0x27394c for reads
	// (+0x1880, head +0x1e08, started by 0x27212c and 0x260978). Otherwise the request waits in the first free entry
	// from the head. When the running request ends, its completion (the BD drive's 0x27305c: 0x25642c, then
	// 0x271ef0; the disk's 0x2713d8 onward) frees the head and starts the next entry that waits, which becomes the
	// head. A drive that is not ready holds the head and retries on a timer (0x26ea14, 0x272f18); the model's drives
	// are always ready. The ring has as many entries as lv1 has tags for the device (16), so it cannot be full.
	void storage_start(lv1_state& lv1s, u64 dev_id, u64 tag, std::function<u64()> run)
	{
		if (lv1s.storage_running.at(dev_id))
		{
			lv1s.storage_queued.at(dev_id).push_back(lv1_state::storage_command{tag, std::move(run)});
			lv1s.storage_requests[dev_id][tag] = lv1_state::storage_request{false, 0};
			return;
		}

		switch (dev_id)
		{
		case 1: g_fxo->need<named_thread<lv1_storage_thread<1>>>(); break;
		case 2: g_fxo->need<named_thread<lv1_storage_thread<2>>>(); break;
		case 3: g_fxo->need<named_thread<lv1_storage_thread<3>>>(); break;
		default: fmt::throw_exception("lv1 storage: requests to device %u have not been followed", dev_id);
		}

		lv1s.storage_running[dev_id] = lv1_state::storage_command{tag, std::move(run)};
		lv1s.storage_requests[dev_id][tag] = lv1_state::storage_request{false, 0};

		lv1s.storage_started[dev_id]++;
		lv1s.storage_started[dev_id].notify_one();
	}

	// Start a packet on the BD drive (storage device 2)
	void bdvd_start(lv1_state& lv1s, u64 tag, std::span<const u8, 12> packet, u32 data, u32 size, bool to_memory)
	{
		std::array<u8, 12> copy;
		std::copy(packet.begin(), packet.end(), copy.begin());

		storage_start(lv1s, 2, tag, [&lv1s, copy, data, size, to_memory]()
		{
			std::lock_guard drive_lock(lv1s.bdvd_mutex);
			return lv1_bdvd_packet(lv1s.bdvd, copy, size ? vm::_ptr<u8>(data) : nullptr, size, to_memory);
		});
	}
}

namespace
{
	// The memory behind a bus address a south bridge device masters: its DMA regions and the partition
	// memory lv1_map_device_dma_region put behind them. Only the memory from address 0 is followed.
	u8* sb_dma_ptr(lv1_state& lv1s, u64 bus_id, u64 dev_id, u32 bus_addr, u32 size)
	{
		auto region = lv1s.dma_regions.upper_bound({bus_id, dev_id, bus_addr});

		if (region == lv1s.dma_regions.begin())
		{
			return nullptr;
		}

		region--;
		const auto& [key, dr] = *region;

		if (std::get<0>(key) != bus_id || std::get<1>(key) != dev_id || bus_addr - std::get<2>(key) >= dr.size)
		{
			return nullptr;
		}

		auto mapping = dr.mappings.upper_bound(bus_addr);

		if (mapping == dr.mappings.begin())
		{
			return nullptr;
		}

		mapping--;

		if (bus_addr + u64{size} > mapping->first + mapping->second.size)
		{
			return nullptr;
		}

		const u64 lpar = mapping->second.lpar_addr + (bus_addr - mapping->first);

		if (lpar + size > lv1s.region0_size)
		{
			fmt::throw_exception("Device DMA to logical partition address 0x%llx outside the memory from address 0 is not implemented", lpar);
		}

		// A device writes the memory whatever protection the emulator put on its pages
		return vm::get_super_ptr<u8>(static_cast<u32>(lpar));
	}

	// Raise the south bridge interrupt with the given id through the outlet the partition constructed for it
	void raise_sb_interrupt(lv1_state& lv1s, u64 interrupt_id)
	{
		if (const auto outlet = lv1s.io_irq_outlets.find(interrupt_id); outlet != lv1s.io_irq_outlets.end())
		{
			raise_outlet(lv1s, lv1s.outlets.at(outlet->second));
			return;
		}

		fmt::throw_exception("South bridge interrupt 0x%x without an outlet is not implemented", interrupt_id);
	}

	// The south bridge's USB controllers, set up when the partition first touches one: the OHCI interrupt of
	// device n is bus1.devn.intr0's (0x10, 0x11) and the EHCI one bus1.devn.intr1's (0xa, 0xb)
	lv1_usb_controller& usb_controller(lv1_state& lv1s, u64 dev_id)
	{
		auto [it, fresh] = lv1s.usb_controllers.try_emplace(dev_id);

		if (fresh)
		{
			auto& usb = it->second;
			const u64 ohci_interrupt = dev_id == 1 ? 0x10 : 0x11;
			const u64 ehci_interrupt = dev_id == 1 ? 0xa : 0xb;

			usb.id = static_cast<u32>(dev_id);
			usb.dma = [&lv1s, dev_id](u32 bus_addr, u32 size) { return sb_dma_ptr(lv1s, 1, dev_id, bus_addr, size); };
			usb.interrupt = [&lv1s, ohci_interrupt]() { raise_sb_interrupt(lv1s, ohci_interrupt); };
			usb.ehci_interrupt = [&lv1s, ehci_interrupt]() { raise_sb_interrupt(lv1s, ehci_interrupt); };

			// The pads: controller 1 is the one ps2_emu runs the OHCI of (its EHCI is never started, so every
			// device on its ports is the OHCI's), which carries the front ports. On the CECHA01 they hang off the
			// internal GL852 hub (psdevwiki GL852), on root port 1: ps2_emu keeps the device on each root port
			// (0x31378, called per port from 0x37120) and takes the one on port 1 for the internal hub, which it
			// keeps from the IOP (0x31d60 -> 0x3202c). It gives a device on that hub to the IOP's USB port 1 or
			// 2 by the parity of its hub port (0x32094: odd ports to the first). Its pad driver gives a pad the
			// first free of its eight places as the pad is set up (0x14228..0x14248), so the pads take the
			// players in the order the hub's ports are scanned. A DualShock 3 on hub port 1 plays the emulator's
			// first pad and one on hub port 2 its second, each plugged in while the host's pad of that player is
			// connected. PROOF OF CONCEPT (lv1_usb_hub.cpp): which hub ports the front ports are wired to is not
			// known.
			if (dev_id == 1)
			{
				lv1_usb_attach(usb, 1, lv1_usb_make_gl852_hub({lv1_usb_make_dualshock3(0), lv1_usb_make_dualshock3(1), nullptr, nullptr}));
			}

			// The internal Bluetooth module: on a root port of controller 2, whose EHCI ps2_emu runs and whose
			// devices there it takes for its Bluetooth controller (0x3afdc). APPROXIMATION: which of the two
			// ports it is on is not known; ps2_emu looks at both.
			if (dev_id == 2)
			{
				lv1_usb_attach(usb, 0, lv1_usb_make_bluetooth_module());
			}
		}

		return it->second;
	}

	// Whether the source of an event receive port still asks for it after an end of interrupt. lv1's end of interrupt
	// (0x2dfc5c) clears the latch and the plug's status, then calls each listener the port keeps (+104, 0x2dfd88..
	// 0x2dfddc). A storage device connected to the port (0x255254) adds one (0x2555c0) whose call (0x253304 -> the
	// device's method +392, 0x253850, the same for every storage class and the storage system object) raises the
	// port again when one of the device's 16 requests is done (+2728) and is the partition's (+2688) and not one of
	// lv1's own (+2729 clear): a status the partition has not taken with get_async_status yet.
	bool event_port_still_asked(lv1_state& lv1s, u64 port)
	{
		for (const auto& [dev_id, storage_port] : lv1s.storage_event_ports)
		{
			if (storage_port == port)
			{
				const auto& requests = lv1s.storage_requests[dev_id];
				return std::any_of(requests.begin(), requests.end(), [](const auto& r) { return r && r->done; });
			}
		}

		// The other event receive ports: their listeners have not been followed, and none is taken to ask again
		return false;
	}

	// Whether the source of an outlet still asks for it after an end of interrupt (see lv1_end_of_interrupt)
	bool outlet_still_asked(lv1_state& lv1s, u64 outlet)
	{
		if (outlet == lv1s.vuart_irq_outlet)
		{
			return lv1s.vuart_irq_count > 0;
		}

		// An SPE's class outlet: its interrupt source (vtable 0x362998, made with the logical SPE at 0x2fb8d8)
		// listens for the end of interrupt (0x2ffabc, its slot +16, which 0x2dfdc4 calls): it clears its flag
		// (+104) and raises the outlet again when the class's INT_Stat of the physical SPE (priv1 0x140 + class *
		// 8) has a bit of the mask set_spe_interrupt_mask keeps (+112, also written to INT_Mask, 0x2ffba4) set.
		// Without a physical SPE it does not.
		for (const auto& [id, spe] : lv1s.logical_spes)
		{
			for (u32 cls = 0; cls < 3; cls++)
			{
				if (spe.outlets[cls] == outlet)
				{
					return spe.spu && (spe.spu->int_ctrl[cls].stat & spe.spu->int_ctrl[cls].mask) != 0;
				}
			}
		}

		for (const auto& [interrupt_id, io_outlet] : lv1s.io_irq_outlets)
		{
			if (io_outlet != outlet)
			{
				continue;
			}

			// The USB controllers' OHCI (0x10, 0x11) and EHCI (0xa, 0xb) interrupts
			const u64 dev_id = interrupt_id == 0x10 || interrupt_id == 0xa ? 1 : interrupt_id == 0x11 || interrupt_id == 0xb ? 2 : 0;

			if (!dev_id)
			{
				break;
			}

			const auto usb = lv1s.usb_controllers.find(dev_id);

			if (usb == lv1s.usb_controllers.end())
			{
				return false;
			}

			return interrupt_id >= 0x10 ? lv1_usb_ohci_interrupt_level(usb->second) : lv1_usb_ehci_interrupt_level(usb->second);
		}

		fmt::throw_exception("lv1_end_of_interrupt(): what the source of outlet 0x%x does has not been modelled", outlet);
	}

	// The controllers' frames run on a thread of their own, every millisecond while one is operational
	struct lv1_usb_thread
	{
		atomic_t<u32> active = 0;

		void operator()()
		{
			while (thread_ctrl::state() != thread_state::aborting)
			{
				thread_ctrl::wait_for(active ? 1000 : 100000);

				if (!active || Emu.IsPausedOrReady())
				{
					continue;
				}

				auto& lv1s = g_fxo->get<lv1_state>();
				std::lock_guard lock(lv1s.mutex);

				for (auto& [dev_id, usb] : lv1s.usb_controllers)
				{
					lv1_usb_ohci_run(usb, lv1_timebase());
					lv1_usb_ehci_run(usb, lv1_timebase());
				}
			}
		}

		static constexpr auto thread_name = "lv1 USB"sv;
	};
}

u64 lv1_htab_generation()
{
	return g_lv1_htab_generation;
}

static std::optional<lv1_translation> htab_lookup(const lv1_state& lv1s, u64 vas_id, u64 vsid, u64 offset, bool large, u32 lp);

std::optional<lv1_translation> lv1_htab_lookup(u64 vsid, u64 offset, bool large, u32 lp)
{
	auto& lv1s = g_fxo->get<lv1_state>();
	reader_lock lock(lv1s.mutex);

	// The table SDR1 holds: the selected address space's
	return htab_lookup(lv1s, lv1s.selected_vas, vsid, offset, large, lp);
}

// The translation of a virtual address through the hash table of an address space of the partition
static std::optional<lv1_translation> htab_lookup(const lv1_state& lv1s, u64 vas_id, u64 vsid, u64 offset, bool large, u32 lp)
{
	// The partition's initial address space is not followed
	const auto found = lv1s.vases.find(vas_id);

	if (found == lv1s.vases.end())
	{
		fmt::throw_exception("lv1_htab_lookup(): the partition's initial address space has not been investigated");
	}

	const lv1_vas& vas = found->second;

	// A large page segment names the page size by its SLB LP field, which indexes the sizes the address space
	// was constructed with as the number of ones in an entry's page number does (0x2d38d8)
	u32 page_shift = 12;

	if (large)
	{
		if (lp >= vas.page_size_count)
		{
			fmt::throw_exception("lv1_htab_lookup(): SLB LP %u names no page size of the address space", lp);
		}

		page_shift = static_cast<u32>((vas.page_sizes >> (56 - lp * 8)) & 0xff);
	}

	// Book III v2.02 4.5.2: the primary hash is the low 39 bits of the VSID XOR the page index within the
	// 256 MB segment, the secondary hash its complement; each selects a group of eight entries. An entry
	// matches when it is valid, its H bit names the hash used, its L bit the segment's, and its abbreviated
	// virtual page number (bits 0:56 of the virtual address, VSID || offset) agrees above the page size.
	const u64 groups = vas.htab.size() / 16;
	const u64 page_index = offset >> page_shift;
	const u64 hash = (vsid & 0x7fffffffff) ^ page_index;
	const u64 avpn_mask = page_shift > 23 ? ~((1ull << (page_shift - 23)) - 1) : ~0ull;
	const u64 avpn = ((vsid << 5) | (offset >> 23)) & avpn_mask;

	for (u64 h = 0; h < 2; h++)
	{
		const u64 group = (h ? ~hash : hash) & (groups - 1);

		for (u64 i = 0; i < 8; i++)
		{
			const u64 v = vas.htab[(group * 8 + i) * 2];
			const u64 r = vas.htab[(group * 8 + i) * 2 + 1];

			if (!(v & hpte_v_valid) || ((v >> 1) & 1) != h || ((v & hpte_v_large) != 0) != large || ((v >> 7) & avpn_mask) != avpn)
			{
				continue;
			}

			u64 base = r & 0x3ffffffffffff000;

			if (large)
			{
				// The ones from bit 12 on name the page size and are not part of the address (0x2d38d8..0x2d3938)
				if (std::countr_one(r >> 12) != lp)
				{
					continue;
				}

				base &= ~((1ull << page_shift) - 1);
			}

			return lv1_translation{base | (offset & ((1ull << page_shift) - 1)), page_shift, r};
		}
	}

	return std::nullopt;
}

namespace
{
	// The RSX audio block's output, as far as ps2_emu uses it: what its FIFO takes is played by the emulator's
	// audio backend.
	//
	// Known of the block: its registers as Linux's snd_ps3 driver programs them (sound/ppc/snd_ps3_reg.h), at
	// those offsets from RSX register 0x80100, where the window lv1_gpu_device_map gives for the block begins
	// (ps2_emu's 0x50080200 is the block's PS3_AUDIO_CONFIG, 0x200). DMA channel n (0 to 9) at 0x210 + 0x20 * n
	// has KICK (bit 0 REQUEST, bits 16..20 the EVENT that makes the request active, 0 ALWAYS), SOURCE (start
	// address in bits 7..31, target in bits 0..1, 2 system memory), DEST (the same, target 1 the audio FIFO) and
	// DMASIZE (the blocks of 128 bytes less one). The FIFO addresses: 0x1000 + 0x100 * n the left data of serial
	// output n (PS3_AUDIO_AO_3W_LDATA), 0x2000 + 0x400 * n the data of S/PDIF output n (PS3_AUDIO_AO_SPD_DATA).
	// ps2_emu's SPU2 program, on the SPE that mixes the PlayStation 2's sound, sends serial output 0 (DEST
	// 0x1001) 4096 bytes at a time from the I/O segment the partition allocated at 0x20000000, whose pages
	// lv1_put_iopte put behind that SPE's local store (spu2_rsx.cc, ps2_emu.elf 0x40834), and S/PDIF output 0
	// (DEST 0x2001 to 0x2301) 256 bytes once at the start; all with EVENT ALWAYS.
	//
	// PROOF OF CONCEPT: the block itself is not modelled. What the model takes from watching the program's
	// requests, not from the block:
	// - the samples are 16-bit big-endian at 48 kHz, 8 channels in blocks of 64 frames (64 samples of each
	//   channel in turn, of which ps2_emu fills the first two, front left and front right), so a request of
	//   4096 bytes holds 256 frames;
	// - the requests that read the ring of four buffers at the start of the segment carry the sound, and those
	//   that read I/O address 0x20004200 are what the program sends while its mixer has nothing ready: they are
	//   played as silence;
	// - only serial output 0 is played; a request to an S/PDIF output is over at once;
	// - a request's bit in KICK is kept until its samples would have left the FIFO at that rate;
	// - the program learns that the FIFO took a buffer from its signal notification 2 (lv1_audio_thread).
	struct lv1_audio_out
	{
		static constexpr u32 sample_rate = 48000;
		static constexpr u32 channels = 8;
		static constexpr u32 block_frames = 64;
		static constexpr u32 silent_source = 0x20004200;

		// A request of 4096 bytes: the frames the FIFO takes at a time, and how long it plays them (5333.33 us)
		static constexpr u32 request_frames = 256;

		// The host's audio device keeps a clock of its own, which drifts from the emulator's: the queue the device
		// plays from grows or shrinks by a few frames a second. Outside these bounds (in frames) a frame of each
		// buffer queued is dropped or played twice; within them the queue only moves with the backend's reads.
		static constexpr u32 queue_low_frames = 1024;
		static constexpr u32 queue_high_frames = 4096;

		std::shared_ptr<AudioBackend> backend;
		bool backend_failed = false;
		std::mutex mutex;
		std::deque<s16> samples; // interleaved left and right, for the backend
		std::array<u64, 32> done_at{}; // per channel, when its request is over (0: none pending)
		u32 spu_id = 0; // the SPE that makes the requests
		u32 pending_signals = 0; // buffers sent that the FIFO has not taken yet
		u64 take_origin = 0; // the time of the FIFO's first take since it last ran dry, and the takes since then
		u64 takes = 0;

		lv1_audio_out() = default;
		lv1_audio_out(const lv1_audio_out&) = delete;
		lv1_audio_out& operator=(const lv1_audio_out&) = delete;

		// The backend calls back from a thread of its own until it is closed
		~lv1_audio_out()
		{
			if (backend)
			{
				backend->Close();
			}
		}

		// The backend's callback: the samples queued, silence once they run out
		u32 write(u32 bytes, void* buffer)
		{
			std::lock_guard lock(mutex);
			s16* const out = static_cast<s16*>(buffer);

			for (u32 i = 0; i < bytes / 2; i++)
			{
				if (samples.empty())
				{
					out[i] = 0;
					continue;
				}

				out[i] = samples.front();
				samples.pop_front();
			}

			return bytes;
		}

		// Open the emulator's audio backend for 16-bit stereo at 48 kHz, once. Serial output 0's data size is the
		// block's AO_3WCTRL(0) (0x6200) ASODB, bits 8..9 (Linux snd_ps3_reg.h: 0 for 16 bits), which ps2_emu leaves
		// at 0; another size has not been followed.
		void open(u32 control)
		{
			if (backend || backend_failed)
			{
				return;
			}

			if ((control >> 8) & 3)
			{
				fmt::throw_exception("Audio: serial output 0 with data size %u (AO_3WCTRL 0x%08x) has not been followed", (control >> 8) & 3, control);
			}

			backend = g_emu_callbacks.get_audio();

			if (!backend || !backend->Open(g_cfg.audio.audio_device.to_string(), AudioFreq::FREQ_48K, AudioSampleSize::S16, AudioChannelCnt::STEREO, audio_channel_layout::stereo))
			{
				lv1.error("Audio: the emulator's audio backend could not be opened; the PlayStation 2's sound is not played");
				backend.reset();
				backend_failed = true;
				return;
			}

			backend->SetWriteCallback([this](u32 bytes, void* buffer) { return write(bytes, buffer); });
			backend->Play();
			lv1.notice("Audio: playing through %s", backend->GetName());
		}
	};

	// Tells ps2_emu's SPU2 program that the FIFO took a buffer: its signal notification 2, which its main loop
	// (local store 0x140) hands to 0xbc20. Bit 8 marks the buffer sent before as free (state 3 -> 0 at +0x1010 of
	// its record; only a free buffer is filled and sent again, 0xad50..0xad64) and bit 0 has it send the next one
	// (0xbcf8: one call of 0xacb0); bit 4 has it send two.
	// On the console an RSX unit at 0x8a000 stores to it: ps2_emu maps the SPE's page with signal notification 2
	// at I/O address 0x30000000 (0x4088c..0x408c0) and programs that unit's entries (0x8a200 + 0x10 * i: the I/O
	// address, a value 0x1, 0x10, 0x100, ...) and the table that routes event sources to them (0x8a030..); the
	// signal is in OR mode. See lv1.md, "RSX registers, audio and video".
	// PROOF OF CONCEPT: which hardware event each source is has no public description, so the unit is not
	// modelled. The model signals 0x101 (the entries of sources 4..7 and 16, 0x100 and 0x1) for every buffer
	// taken, and the FIFO takes one every request_frames of real time, as it plays them, from when a buffer is
	// waiting. The queue the host plays from does not pace it: the host's audio device reads in pieces of its own
	// size, and when the signals followed those reads the program was told of two buffers taken a millisecond
	// apart and sent the next one before its mixer had filled it: the movie of Gran Turismo 4's opening lost 1 to
	// 5 ms of its sound to silence about three times a second.
	struct lv1_audio_thread
	{
		void operator()()
		{
			u64 last = get_system_time();
			u64 unplayed_us = 0;

			while (thread_ctrl::state() != thread_state::aborting)
			{
				thread_ctrl::wait_for(1000);

				const u64 now = get_system_time();
				const u64 elapsed = now - std::exchange(last, now);

				if (Emu.IsPausedOrReady())
				{
					continue;
				}

				auto& out = g_fxo->get<lv1_audio_out>();
				u32 spu_id = 0;

				{
					std::lock_guard lock(out.mutex);

					// Without a backend nothing plays the samples: they leave the queue as time passes
					if (!out.backend)
					{
						unplayed_us += elapsed;
						const u64 frames = unplayed_us * lv1_audio_out::sample_rate / 1'000'000;
						unplayed_us -= frames * 1'000'000 / lv1_audio_out::sample_rate;
						const usz played = std::min<usz>(out.samples.size(), frames * 2);
						out.samples.erase(out.samples.begin(), out.samples.begin() + played);
					}

					if (!out.pending_signals)
					{
						continue;
					}

					// The time of the next take. A FIFO that ran dry, or a thread held up for more than a few
					// requests (the emulator paused), starts again from now.
					const auto take_time = [&]()
					{
						return out.take_origin + out.takes * lv1_audio_out::request_frames * 1'000'000 / lv1_audio_out::sample_rate;
					};

					if (!out.take_origin || now > take_time() + 50'000)
					{
						out.take_origin = now;
						out.takes = 0;
					}

					if (now < take_time())
					{
						continue;
					}

					out.takes++;
					out.pending_signals--;
					spu_id = out.spu_id;
				}

				if (const auto spu = idm::get_unlocked<named_thread<spu_thread>>(spu_id))
				{
					spu->push_snr(1, 0x101);
				}
			}
		}

		static constexpr auto thread_name = "lv1 Audio"sv;
	};

	// The bytes at an I/O address, through the pages lv1_put_iopte put: a logical SPE's local store (ps2_emu's
	// SPU2 SPE mixes into its own) or ordinary partition memory. Returns false where nothing is behind it.
	bool lv1_io_read(lv1_state& lv1s, u32 ioif, u8* out, u32 size)
	{
		for (u32 done = 0; done < size;)
		{
			const u32 addr = ioif + done;
			const u32 chunk = std::min<u32>(size - done, 0x1000 - (addr & 0xfff));
			const auto page = lv1s.iopte.find(addr & ~0xfffu);

			if (page == lv1s.iopte.end())
			{
				return false;
			}

			const u64 lpar = page->second.lpar_addr + (addr & 0xfff);
			const auto spe_region = lv1s.spe_regions.upper_bound(lpar);

			if (spe_region != lv1s.spe_regions.begin() && lpar - std::prev(spe_region)->first < SPU_LS_SIZE)
			{
				const auto spe = lv1s.logical_spes.find(std::prev(spe_region)->second.spe_id);

				if (spe == lv1s.logical_spes.end() || !spe->second.spu)
				{
					return false;
				}

				std::memcpy(out + done, spe->second.spu->ls + (lpar - std::prev(spe_region)->first), chunk);
			}
			else if (const auto memory = lv1_memory_address(lpar))
			{
				std::memcpy(out + done, vm::get_super_ptr<u8>(*memory), chunk);
			}
			else
			{
				return false;
			}

			done += chunk;
		}

		return true;
	}

	// The RSX register where the audio block's register space begins (see lv1_audio_out), and its DMA channels
	constexpr u64 audio_block = 0x80100;
	constexpr u64 audio_dmac = audio_block + 0x210;
	constexpr u32 audio_channels = 10;

	// Channel n's KICK register, if reg is one
	std::optional<u32> audio_kick_channel(u64 reg)
	{
		if (reg >= audio_dmac && reg < audio_dmac + 0x20 * audio_channels && (reg - audio_dmac) % 0x20 == 0)
		{
			return static_cast<u32>((reg - audio_dmac) / 0x20);
		}

		return std::nullopt;
	}

	// A request of the audio block's DMA channel n: a request bit stored in its KICK register. The caller holds
	// lv1's lock.
	void lv1_audio_kick(lv1_state& lv1s, u32 n)
	{
		const auto reg = [&](u64 r) -> u32
		{
			const auto found = lv1s.gpu_registers.find(r);
			return found != lv1s.gpu_registers.end() ? found->second : 0;
		};

		const u64 base = audio_dmac + n * 0x20;
		const u32 kick = reg(base);
		const u32 source = reg(base + 4) & ~0x7fu;
		const u32 dest = reg(base + 8);
		const u32 bytes = ((reg(base + 12) & 0x7f) + 1) * 128;

		// A request that waits for an event, and a source or destination of another target, are not followed.
		// ps2_emu's sources have target 3, which Linux does not name (it uses 2, system memory); taken as an I/O
		// address (lv1_io_read), where ps2_emu put its buffers (an inference from the addresses it uses).
		if (kick & (0x1f << 16) || (reg(base + 4) & 3) != 3 || (dest & 3) != 1)
		{
			fmt::throw_exception("Audio DMA channel %u: KICK 0x%x, SOURCE 0x%x, DEST 0x%x is not implemented", n, kick, reg(base + 4), dest);
		}

		g_fxo->need<lv1_audio_out>();
		auto& out = g_fxo->get<lv1_audio_out>();
		const u64 now = get_system_time();

		// Only serial output 0's left data (0x1000) is played; a request to an S/PDIF output is over at once
		if ((dest & ~0x7fu) != 0x1000)
		{
			if ((dest & ~0x7fu) - 0x2000 >= 0x800)
			{
				fmt::throw_exception("Audio DMA channel %u: destination 0x%x is not implemented", n, dest);
			}

			std::lock_guard lock(out.mutex);
			out.done_at[n] = now;
			return;
		}

		// The source is an I/O address of the segment the partition allocated. The program's silent buffer, and a
		// source that is not memory, play as silence.
		const u32 frames = bytes / (lv1_audio_out::channels * 2);
		std::vector<u8> pcm(bytes);
		const bool sound = source != lv1_audio_out::silent_source && lv1_io_read(lv1s, source, pcm.data(), bytes);

		out.open(lv1s.gpu_registers[audio_block + 0x6200]);

		std::lock_guard lock(out.mutex);

		if (const auto spu = cpu_thread::get_current<spu_thread>())
		{
			out.spu_id = spu->id;
		}

		// The SPE is told of every buffer taken (lv1_audio_thread), at most eight behind
		out.pending_signals = std::min<u32>(out.pending_signals + 1, 8);
		out.done_at[n] = now + u64{frames} * 1'000'000 / lv1_audio_out::sample_rate;

		// The thread that paces the SPU2 program
		g_fxo->need<named_thread<lv1_audio_thread>>();

		// More than a second waiting to be played: the host is not keeping up, and the buffer is dropped
		if (out.samples.size() > lv1_audio_out::sample_rate * 2)
		{
			return;
		}

		const auto sample = [&](u32 index) -> s16
		{
			return sound ? static_cast<s16>(pcm[index * 2] << 8 | pcm[index * 2 + 1]) : s16{0};
		};

		// The front pair of each block of 64 frames of 8 channels
		constexpr u32 block_samples = lv1_audio_out::block_frames * lv1_audio_out::channels;

		// The host's device drifts from the emulator's clock (queue_low_frames): a frame dropped or played twice
		const usz queued_frames = out.samples.size() / 2;

		for (u32 block = 0; block < frames / lv1_audio_out::block_frames; block++)
		{
			for (u32 i = 0; i < lv1_audio_out::block_frames; i++)
			{
				out.samples.push_back(sample(block * block_samples + i));
				out.samples.push_back(sample(block * block_samples + lv1_audio_out::block_frames + i));
			}
		}

		if (out.backend && frames >= lv1_audio_out::block_frames)
		{
			if (queued_frames > lv1_audio_out::queue_high_frames)
			{
				out.samples.pop_back();
				out.samples.pop_back();
			}
			else if (queued_frames < lv1_audio_out::queue_low_frames)
			{
				const s16 l = out.samples[out.samples.size() - 2];
				const s16 r = out.samples.back();
				out.samples.push_back(l);
				out.samples.push_back(r);
			}
		}
	}

	// What a load of channel n's KICK register sees: the request bit stays while the request is not over
	u32 lv1_audio_kick_value(u32 n, u32 stored)
	{
		const auto out = g_fxo->try_get<lv1_audio_out>();

		if (!out)
		{
			return stored & ~1u;
		}

		std::lock_guard lock(out->mutex);

		if (out->done_at[n] && get_system_time() >= out->done_at[n])
		{
			out->done_at[n] = 0;
		}

		return out->done_at[n] ? stored : stored & ~1u;
	}

	// The RSX registers the partition reaches through the windows of lv1_gpu_device_map.
	// PROOF OF CONCEPT: they are not the emulator's RSX's, which is modelled above that level. A register reads
	// what the partition last stored to it (0 before that), except the status registers below. ps2_emu uses the
	// audio block's (0x80000), the video input's (0x200000, where the GS's picture comes into the RSX) and the
	// display's (0x600000).
	// A field of the GS's signal as the core hands it over (lv1_video_in_field)
	struct video_in_gs_field
	{
		std::vector<u32> pixels;
		u32 width = 0;
		u32 lines = 0;
		u32 x0 = 0;
		u32 y0 = 0;
		u32 background = 0;
		u32 parity = 0;

		// The signal's timing (video_in_timings)
		u32 timing = 0;

		// When it came, in the host's microseconds
		u64 arrival = 0;
	};

	// The signal's timing for each of the formats ps2_emu takes in. ps2_emu tells the formats apart by the lines of a
	// field and the scan it reads in 0x200290 (0x783bc: 262 and 0xc NTSC-480I, its mode 0; 313 and 0xc PAL-576I, mode
	// 1; 262 and 0x8 NTSC-240P, mode 22; 313 and 0x8 PAL-288P, mode 23; 525 NTSC-480P, mode 2; 563 NTSC-1080I, mode 4)
	// and sets the video input up for each from a table of its own (0x767f8, jump table 0x76848, stored at +40..+104
	// of its video input state, 0x72b3ac; the capture window it gives the video input, lv1_video_in_field, comes
	// from it). The line rates are the standards' (CEA-861 for 480p and 1080i, ITU-R BT.601 for 480i and 576i); the
	// 240p and 288p signals are the interlaced ones with a whole number of lines a field (262 and 312), as the GS
	// makes them.
	// APPROXIMATION: 720p and VESA signals, which ps2_emu does not take in (a signal of other lines leaves its capture
	// as it was), are given an NTSC interlaced timing. For PAL-288P ps2_emu's table stores no texels; NTSC-240P's
	// are taken.
	struct video_in_timing
	{
		// Lines a second (num / den), half-lines of a field, the lines and scan 0x200290 gives
		u64 num, den;
		u32 half_lines;
		u32 reg_lines;
		bool interlaced;

		// The lines of a field; the texels of a captured line (+92 of ps2_emu's state)
		u32 lines;
		u32 texels;
	};

	enum : u32
	{
		video_in_ntsc_480i,
		video_in_pal_576i,
		video_in_ntsc_480p,
		video_in_ntsc_1080i,
		video_in_ntsc_240p,
		video_in_pal_288p,
	};

	constexpr video_in_timing video_in_timings[]
	{
		{4'500'000, 286, 525, 262, true, 240, 2880},     // NTSC-480I
		{15'625, 1, 625, 313, true, 288, 2880},          // PAL-576I
		{9'000'000, 286, 1050, 525, false, 480, 720},    // NTSC-480P
		{33'750'000, 1001, 1125, 563, true, 540, 1920},  // NTSC-1080I
		{4'500'000, 286, 524, 262, false, 240, 720},     // NTSC-240P
		{15'625, 1, 624, 313, false, 288, 720},          // PAL-288P
	};

	// The timing of the GS's signal by its mode (PS2_CHIP_VIDEO_*) and SMODE2's INT
	u32 video_in_timing_of(u32 standard, u32 interlaced)
	{
		switch (standard)
		{
		case PS2_CHIP_VIDEO_NTSC: return interlaced ? video_in_ntsc_480i : video_in_ntsc_240p;
		case PS2_CHIP_VIDEO_PAL: return interlaced ? video_in_pal_576i : video_in_pal_288p;
		case PS2_CHIP_VIDEO_480P: return video_in_ntsc_480p;
		case PS2_CHIP_VIDEO_1080I: return video_in_ntsc_1080i;
		default: return video_in_ntsc_480i;
		}
	}

	// n fields of a timing, in microseconds
	u64 video_in_fields_us(u32 timing, u64 n)
	{
		const auto& t = video_in_timings[timing];
		return static_cast<u64>(u128{n} * t.half_lines * t.den * 1'000'000 / (t.num * 2));
	}

	// The video input's signal, with the timing of the GS's (video_in_timings); NTSC interlaced before the GS puts
	// out one: 15734 lines a second, 262 lines and 1001/60000 s a field.
	// The GS makes the signal, so its fields are the GS's, one after the other in the order the core hands them
	// over, each with its parity, and its clock is the GS's: a field begins every 1001/60000 s, on a grid of the
	// host's time (`grid`, `slot`) at the rate of the display's vertical blank (the vblank thread's, 1001/60000 s,
	// lv1_load_guest_os), so that their phase stays as it began, as between two crystals of the same frequency. The
	// core's fields come irregularly in the host's time (its EE is held to the host's clock a slice at a time, and
	// runs behind it in slow stretches): the grid starts at least a field's time after the first one came, so that
	// the ones that come late within that time still begin on their slot, and a field that comes later than its
	// slot begins on the next one (the field before it lasts a field longer). Before the core puts out fields, the
	// signal runs on the host's clock alone (lines 0..261 of field n follow each other; the field's parity is n & 1).
	//
	// APPROXIMATION: the phase. On the console the GS's and the display's clocks are separate crystals and their
	// phase is whatever it is when the PS2 mode starts (ps2_emu locks the display to the signal, ExtSync, only for
	// 240p signals, 0x78aa4..0x78df8). ps2_emu reads the signal's parity a few milliseconds after each of its flips,
	// which follow the display's vertical blank (0x78f94..0x7907c), and a field goes to the destination it pointed
	// when the field ends (lv1_video_in_thread). On the console those reads come at the same place of each field; here
	// they wander by milliseconds with the host's scheduling, and a read that crosses a field's end puts a field into
	// both destinations, or none. The model takes the phase where the reads are furthest from a field's end: fields
	// begin half a field after a vertical blank.
	struct lv1_video_in
	{
		std::mutex mutex;

		// Fields come, not begun yet
		std::deque<video_in_gs_field> pending;

		// The last field of each parity that began
		// (shared with the capture, which reads one without holding the mutex)
		std::shared_ptr<const video_in_gs_field> shown[2];

		// The field the signal is in: a count, when it began, its parity
		u64 field = 0;
		u64 start = 0;
		u32 parity = 0;
		bool locked = false;

		// The fields' grid: slot n begins at grid + n fields of the signal's timing; the slot of the field the signal
		// is in
		u64 grid = 0;
		u64 slot = 0;
		u32 timing = video_in_ntsc_480i;
	};

	// When slot n of the grid begins
	u64 video_in_slot_time(const lv1_video_in& vin, u64 slot)
	{
		return vin.grid + video_in_fields_us(vin.timing, slot);
	}

	// Begins the fields that are due at time_us (vin.mutex held)
	void video_in_advance(lv1_video_in& vin, u64 time_us)
	{
		while (!vin.pending.empty())
		{
			auto& next = vin.pending.front();

			// A signal of another timing: the grid begins again
			if (vin.locked && next.timing != vin.timing)
			{
				vin.locked = false;
			}

			if (!vin.locked)
			{
				// Half a field after a vertical blank, at least a field after the field came (the display's vertical
				// blank runs at the rate of the video mode ps2_emu sets, avb_param_to_display).
				vin.timing = next.timing;
				const u64 earliest = next.arrival + video_in_fields_us(vin.timing, 1);
				const auto rsx = rsx::get_current_renderer();
				const u64 vblank = rsx ? rsx->display_ctrl().get_last_vblank_time() : 0;

				if (vblank)
				{
					const u64 half = vblank + 1'001'000 / 120;
					const u64 period = video_in_fields_us(vin.timing, 1);
					const u64 fields = earliest > half ? (earliest - half + period - 1) / period : 0;
					vin.grid = half + video_in_fields_us(vin.timing, fields);
				}
				else
				{
					vin.grid = earliest;
				}

				vin.slot = 0;
			}
			else
			{
				// The next slot, or the first that begins after the field came
				u64 slot = vin.slot + 1;

				if (next.arrival > video_in_slot_time(vin, slot))
				{
					const auto& t = video_in_timings[vin.timing];
					slot = static_cast<u64>((u128{next.arrival - vin.grid} * t.num * 2 + u64{t.half_lines} * t.den * 1'000'000 - 1) /
						(u64{t.half_lines} * t.den * 1'000'000));
				}

				if (time_us < video_in_slot_time(vin, slot))
				{
					break;
				}

				vin.slot = slot;
			}

			const u64 at = video_in_slot_time(vin, vin.slot);

			if (time_us < at)
			{
				break;
			}

			vin.field++;
			vin.start = at;
			vin.parity = next.parity;
			vin.locked = true;
			vin.shown[next.parity] = std::make_shared<const video_in_gs_field>(std::move(next));
			vin.pending.pop_front();
		}
	}

	struct video_in_position
	{
		u64 field;
		u32 line;
		u32 parity;

		// When line 0 of the field began, in the host's microseconds
		u64 start;

		// The signal's timing (video_in_timings)
		u32 timing;
	};

	video_in_position video_in_now(u64 time_us)
	{
		auto& vin = g_fxo->get<lv1_video_in>();
		std::lock_guard lock(vin.mutex);
		video_in_advance(vin, time_us);

		const auto& t = video_in_timings[vin.timing];

		// The GS's fields, unless the core has put out none for a tenth of a second
		if (vin.locked && time_us >= vin.start && time_us - vin.start < 100'000)
		{
			const u64 lines = static_cast<u64>(u128{time_us - vin.start} * t.num / (t.den * 1'000'000));
			return {vin.field | 1ull << 63, static_cast<u32>(std::min<u64>(lines, t.reg_lines - 1)), vin.parity, vin.start, vin.timing};
		}

		// The host's clock alone, with the timing of the GS's last field: on the console the GS's signal goes on when
		// the EE stops. Here the core puts out no field for a while when ps2_emu sets the display mode up for a new
		// format (about a second, PrepareSetDisplayMode to FinishSetDisplayMode), and ps2_emu reads the format
		// meanwhile: NTSC-480I there sent it back from 1080i to 480i, and on again, without end.
		const u64 half_lines = static_cast<u64>(u128{time_us} * t.num * 2 / (t.den * 1'000'000));
		const u64 field = half_lines / t.half_lines;
		const u32 parity = t.interlaced ? static_cast<u32>(field & 1) : 0;
		const u64 start = static_cast<u64>((u128{field} * t.half_lines * t.den * 1'000'000 + t.num * 2 - 1) / (t.num * 2));
		return {field, static_cast<u32>(half_lines % t.half_lines / 2), parity, start, vin.timing};
	}

	// When line `line` of the field at `pos` begins, in the host's microseconds
	u64 video_in_time(const video_in_position& pos, u32 line)
	{
		const auto& t = video_in_timings[pos.timing];
		return pos.start + static_cast<u64>((u128{line} * t.den * 1'000'000 + t.num - 1) / t.num);
	}

	void rsx_register_store(lv1_state& lv1s, u64 reg, u32 value)
	{
		// The video input's set-up, as ps2_emu changes it (ChangeVideoInFormat, 0x777e4)
		if (reg >= 0x200200 && reg < 0x200300 && reg != 0x200218 && lv1s.gpu_registers[reg] != value)
		{
			lv1.notice("Video input: 0x%x <- 0x%x", reg, value);
		}

		lv1s.gpu_registers[reg] = value;
		lv1.trace("RSX register 0x%x <- 0x%x", reg, value);

		if (reg == 0x200218)
		{
			lv1s.video_in_dest_parity = lv1s.video_in_read_parity;
		}

		// The audio block's DMA channels (see lv1_audio_out): a request bit stored in KICK starts the channel
		if (const auto channel = audio_kick_channel(reg); channel && value & 1)
		{
			lv1_audio_kick(lv1s, *channel);
		}
	}

	u32 rsx_register_load(lv1_state& lv1s, u64 reg)
	{
		const auto found = lv1s.gpu_registers.find(reg);
		u32 value = found != lv1s.gpu_registers.end() ? found->second : 0;

		// The audio block (ps2_emu.elf's spu2_rsx.cc): after enabling the serial outputs in PS3_AUDIO_AO_3WMCTRL
		// (0x6004, RSX 0x86104: ASOEN(n), bit 31 - n) it waits for them to run (ASORUN(n), bit 15 - n), then
		// enables S/PDIF output 0 (PS3_AUDIO_AO_SPDCTRL(0), 0x7200, RSX 0x87300: SPOEN, bit 31) and waits for it
		// to run (SPORUN, bit 27) (0x40f5c..0x41128); to stop, it waits for those bits to go away again
		// (0x40484..0x40588, with S/PDIF output 1, 0x87500, as well). Linux snd_ps3_reg.h names the bits.
		// PROOF OF CONCEPT: the outputs and their clocks are not modelled; an output runs as soon as it is enabled.
		if (reg == audio_block + 0x6004)
		{
			// The clocks ps2_emu sets (AO_MCTRL 0x23005000, AO_3WMCTRL 0xf0400100: both master clocks enabled, the
			// serial outputs' sampling rate divider 8) are the block's for the frequency of the audio mode packet
			// (48 kHz); what each clock's frequency is has not been determined.
			value = (value & ~0xf000u) | ((value >> 16) & 0xf000);
		}
		else if (reg == audio_block + 0x7200 || reg == audio_block + 0x7400)
		{
			value = (value & ~0x08000000u) | ((value >> 4) & 0x08000000);
		}
		else if (const auto channel = audio_kick_channel(reg))
		{
			value = lv1_audio_kick_value(*channel, value);
		}
		// The video input (where the GS's picture comes into the RSX). ps2_emu reads its status through device 6
		// at 0x50100000 in HDMIExtSyncProcess (0x78440..) and ExtSyncCheck (0x77cf0):
		// - 0x100: bit 12 sends it to measure the signal again and restart the capture (0x7852c), left clear;
		// - 0x204: bits 16..27 a measured width; above 640 with the interlaced mode, ps2_emu measures the signal
		//   again and restarts the capture every half second (0x785e4..0x786cc), so they are left as stored;
		// - 0x290: bits 16..27 the lines of a field and bits 28..31 its scan, 0xc interlaced and 8 progressive
		//   (0x783bc, 0x78480..0x78508, 0x78cf0; see video_in_timings);
		// - 0x294: bits 16..27 the line coming in now, above 32 outside the vertical blank (0x77d70).
		// PROOF OF CONCEPT: the block is not modelled. These are the values of the GS's signal, its fields and their
		// lines at the rate of its format (video_in_now). What the other bits mean has not been determined.
		else if (reg == 0x200290)
		{
			const auto& t = video_in_timings[video_in_now(get_system_time()).timing];
			value = (value & 0x0000ffffu) | (t.interlaced ? 0xcu : 0x8u) << 28 | t.reg_lines << 16;
		}
		else if (reg == 0x200294)
		{
			// Bits 16..27 the line and bit 31 the parity of the field the signal is in, which ps2_emu reads after
			// each of its flips (0x7886c) to point the capture at that field's destination (see
			// lv1_video_in_field)
			const auto now = video_in_now(get_system_time());
			lv1s.video_in_read_parity = now.parity;
			value = (value & ~0x8fff0000u) | now.line << 16 | lv1s.video_in_read_parity << 31;
		}

		lv1.trace("RSX register 0x%x -> 0x%x", reg, value);
		return value;
	}
}

void lv1_device_access(u64 lpar_addr, u8* data, u32 size, bool store)
{
	auto& lv1s = g_fxo->get<lv1_state>();
	std::unique_lock lock(lv1s.mutex);

	// A logical SPE's window: the problem state registers at 0x40000 and the privilege 2 ones at 0x60000
	// (lv1_construct_logical_spe). The local store is memory (lv1_memory_address) and the shadow registers
	// have not been followed.
	if (const auto spe_region = lv1s.spe_regions.upper_bound(lpar_addr); spe_region != lv1s.spe_regions.begin() && lpar_addr - std::prev(spe_region)->first < std::prev(spe_region)->second.size)
	{
		const auto& [base, region] = *std::prev(spe_region);
		auto& spe = lv1s.logical_spes.at(region.spe_id);
		const u64 spe_id = region.spe_id;
		const u64 offset = lpar_addr - base;

		if (base != spe.lpar_addr && offset == 0xf00 && size == 8 && !store)
		{
			// The shadow registers are lv1's memory, which it zeroes when it constructs the SPE (0x2fc250) and
			// updates as the SPE's state changes; the partition reads them. +0xf00 is the execution state, from
			// the state word of the SPE object (+0xb8) by 0x2f9738: its high word 1 (enabled) gives 3, 2 gives
			// 2 and 0 or 0x10 give 0. lv1_enable_logical_spe sets it to 1 << 32 | 2 (0x2fbe58..0x2fbe6c).
			write_to_ptr_unsafe<be_t<u64>>(data, spe.resource_id != umax ? 3 : 0);
			return;
		}

		if (base != spe.lpar_addr || offset < 0x40000 || !spe.spu)
		{
			fmt::throw_exception("Access to 0x%x of the %s of logical SPE %u (0x%x bytes, %s) is not implemented", offset, base != spe.lpar_addr ? "shadow registers" : "window", spe_id, size, store ? "store" : "load");
		}

		const auto spu = spe.spu;

		if (offset < 0x60000)
		{
			// The problem state registers, all 32 bits wide (Cell BE Handbook v1.1 Table 3-1), are the raw
			// SPU's. A store to a full SPU_In_Mbox makes the emulator retry the instruction, which the
			// supervisor path does not do.
			lock.unlock();
			const u32 reg = static_cast<u32>(offset - 0x40000);
			const u32 addr = spu->vm_offset() + RAW_SPU_PROB_OFFSET + reg;

			if (size != 4)
			{
				// A load of part of a register: ps2_emu reads the last byte of SPU_Mbox_Stat (0x214b8), where the
				// count of SPU_Out_Mbox is. Only registers whose load changes nothing are followed.
				const u32 whole = reg & ~3;

				if (store || (reg & 3) + size > 4 || (whole != SPU_MBox_Status_offs && whole != SPU_Status_offs))
				{
					fmt::throw_exception("Access to problem state register 0x%x of logical SPE %u with %u bytes (%s) is not implemented", reg, spe_id, size, store ? "store" : "load");
				}

				u32 value;

				if (!spu->read_reg(spu->vm_offset() + RAW_SPU_PROB_OFFSET + whole, value))
				{
					fmt::throw_exception("Load of problem state register 0x%x of logical SPE %u is not implemented", whole, spe_id);
				}

				const be_t<u32> bytes = value;
				std::memcpy(data, reinterpret_cast<const u8*>(&bytes) + (reg & 3), size);
				return;
			}

			if (store)
			{
				const u32 value = read_from_ptr_unsafe<be_t<u32>>(data, 0);
				lv1.trace("SPE %u problem state 0x%x <- 0x%x", spe_id, reg, value);

				if (reg == SPU_RunCntl_offs && value == SPU_RUNCNTL_STOP_REQUEST)
				{
					// A stop request, as RawSPUThread.cpp makes it, but with a bounded wait: once, ps2_emu's loader
					// (0x1cc74..0x1cd08, 128 run/stop pairs microseconds apart) left the raw SPU reported running
					// for good, a race in the emulator's SPU thread that has not been found. The wait reports the
					// SPU's state instead of hanging.
					std::lock_guard run_lock(spu->run_ctrl_mtx);
					spu->run_ctrl = value;

					// The SPE has been running since the run request: thousands of instructions on the console,
					// while the emulator's SPU thread may not even have woken up. ps2_emu's loader counts on that:
					// it clears each register with "ila $n, 0; bra ." (0x1cc74), which it stops 50 ns after the
					// status says running. The stop request waits until the thread is seen executing, so that it
					// does not overtake the run request (a thread asked to stop before it woke up would also
					// never report itself stopped).
					for (const u64 start = get_system_time(); spu->status_npc.load().status & SPU_STATUS_RUNNING && get_system_time() - start < 20'000;)
					{
						if (!(spu->state & (cpu_flag::stop + cpu_flag::wait)))
						{
							// Executing: let it get through a few instructions
							std::this_thread::yield();
							break;
						}

						std::this_thread::yield();
					}

					if (spu->status_npc.load().status & SPU_STATUS_RUNNING)
					{
						spu->state += cpu_flag::stop + cpu_flag::ret;
						const u64 start = get_system_time();

						while (spu->status_npc.load().status & SPU_STATUS_RUNNING)
						{
							if (get_system_time() - start > 5'000'000)
							{
								fmt::throw_exception("SPE %u did not stop: pc=0x%x state=%s status=0x%x npc=0x%x", spe_id, spu->pc, spu->state.load(), spu->status_npc.load().status, spu->status_npc.load().npc);
							}

							std::this_thread::yield();
						}
					}

					return;
				}

				if (!spu->write_reg(addr, value) || (cpu_thread::get_current() && cpu_thread::get_current()->state & cpu_flag::again))
				{
					fmt::throw_exception("Store of 0x%x to problem state register 0x%x of logical SPE %u is not implemented", value, reg, spe_id);
				}

			}
			else
			{
				u32 value;

				if (!spu->read_reg(addr, value))
				{
					fmt::throw_exception("Load of problem state register 0x%x of logical SPE %u is not implemented", reg, spe_id);
				}

				write_to_ptr_unsafe<be_t<u32>>(data, value);
			}

			return;
		}

		// The privilege 2 registers, 64 bits wide (Cell BE Handbook v1.1 Table 3-1)
		const u64 reg = offset - 0x60000;

		if (reg == 0x4078 && size == 4 && store)
		{
			// APPROXIMATION (lv1.md, "Approximations"): ps2_emu stores a word to the first half of SPU_Cfg
			// (0x3f400, 3 again after the loader's doubleword store of 3 at 0x1cc54). That half is bits 0:31,
			// reserved (the modes are bits 62:63, CBEA v1.01 16.4), and a privilege register whose high word is
			// reserved does not allow a write of the high word (Cell BE Registers v1.5, 1.2, Table 1-2): what the SPE
			// does with one is not defined. The model ignores it, as a write to reserved bits is (1.3).
			lv1.trace("SPE %u privilege 2 0x%x <- word 0x%x (ignored)", spe_id, reg, read_from_ptr_unsafe<be_t<u32>>(data, 0));
			return;
		}

		if (size != 8)
		{
			fmt::throw_exception("Access to privilege 2 register 0x%x of logical SPE %u with %u bytes is not implemented", reg, spe_id, size);
		}

		const u64 value = store ? static_cast<u64>(read_from_ptr_unsafe<be_t<u64>>(data, 0)) : 0;
		lv1.trace("SPE %u privilege 2 0x%x %s 0x%x", spe_id, reg, store ? "<-" : "load", value);

		switch (reg)
		{
		case 0x4000:
		{
			// SPU_Out_Intr_Mbox (CBEA v1.01 15.12): the SPU's outbound interrupt mailbox, which ps2_emu's "sif"
			// program writes for the PPE. Reading takes the value, which is in the low word; the data of a read of an
			// empty mailbox is undefined, and the model stops there (ps2_emu reads it when the SPE has written it, no
			// empty read in the in-game test). A read also sets the SPU outbound interrupt mailbox available event
			// (Me), which the emulator's SPU does not implement: an SPE that enables it stops (spu_thread::get_events).
			if (store)
			{
				fmt::throw_exception("Store to SPU_Out_Intr_Mbox of logical SPE %u", spe_id);
			}

			if (!spu->ch_out_intr_mbox.get_count())
			{
				fmt::throw_exception("SPU_Out_Intr_Mbox of logical SPE %u read while empty: what the SPE gives then has not been determined", spe_id);
			}

			write_to_ptr_unsafe<be_t<u64>>(data, spu->ch_out_intr_mbox.pop());
			return;
		}
		case 0x1108:
		case 0x1110:
		case 0x1118:
		{
			// SLB_Index_W selects the entry SLB_ESID_RW and SLB_VSID_RW write (Linux loads an entry by writing the
			// index, then the VSID, then the ESID with V set)
			if (!store)
			{
				fmt::throw_exception("Load of privilege 2 register 0x%x of logical SPE %u is not implemented", reg, spe_id);
			}

			if (reg == 0x1108)
			{
				if (value >= spe.slb.size())
				{
					fmt::throw_exception("SLB index %u of logical SPE %u is past its 8 entries", value, spe_id);
				}

				spe.slb_index = value;
			}
			else
			{
				(reg == 0x1110 ? spe.slb[spe.slb_index].esid : spe.slb[spe.slb_index].vsid) = value;

				// The SPEs' cached translations (spe_translate) follow the SLB too
				g_lv1_htab_generation++;
			}

			return;
		}
		case 0x3000:
		{
			// MFC_CNTL, as Linux names its fields (arch/powerpc/include/asm/spu.h, spu_priv2.mfc_control_RW): bit 0
			// asks the MFC to suspend its DMA queue (0 resumes it), bit 4 masks the suspension, bit 15 purges the queue and bit 32
			// restarts a command; bits 8:9 read 1 while the suspension is in
			// progress and 3 once it is complete; bit 14 reads 1 with the DMA queues empty; bit 40 is the SPU
			// decrementer's state, 1 while it runs. ps2_emu sets bit 0, stops the SPU (SPU_RunCntl 0) and waits for
			// bits 8:9 to read 3 before it destroys the SPE (0x1d23c). The emulator's MFC carries a command out when the
			// SPU issues it; only a command held behind a fence, a barrier or a list stall waits in its queue, which
			// moves on when the SPU runs again. So the queue is suspended as soon as it is asked, if it is empty: a
			// suspension with commands waiting has not been followed. The purge (bit 15) and restart (bit 32)
			// requests have not been followed either; the key protection state (bits 33:34) is not modelled and
			// reads 0.
			if (store)
			{
				// The status fields (bits 8:9, 14, 24:25, 33:35 and 40) are read only; ps2_emu writes back what it read
				// with bit 0 set. Of the request bits only the suspension has been followed.
				if (value & (1ull << 4 | 1ull << 15 | 1ull << 32))
				{
					fmt::throw_exception("MFC_CNTL 0x%x for logical SPE %u: only the suspend request has been followed", value, spe_id);
				}

				spe.mfc_suspend = value & 1;
				return;
			}

			const bool empty = spu->mfc_size == 0;

			if (spe.mfc_suspend && !empty)
			{
				fmt::throw_exception("MFC_CNTL of logical SPE %u: a suspension with %u commands in the DMA queue has not been followed", spe_id, spu->mfc_size);
			}

			write_to_ptr_unsafe<be_t<u64>>(data, (spe.mfc_suspend ? 1ull | 3ull << 8 : 0) | (empty ? 1ull << 14 : 0) | (spu->is_dec_frozen ? 0 : 1ull << 40));
			return;
		}
		case 0x4058:
		{
			// SPU_LSLR, the local store limit. The emulator's SPU always addresses the full 256 KB, so another
			// limit is not followed.
			if (store)
			{
				if (value != SPU_LS_SIZE - 1)
				{
					fmt::throw_exception("A local store limit of 0x%x for logical SPE %u is not implemented", value, spe_id);
				}

				spe.lslr = value;
				return;
			}

			if (!spe.lslr)
			{
				fmt::throw_exception("SPU_LSLR of logical SPE %u before the partition writes it has not been determined", spe_id);
			}

			write_to_ptr_unsafe<be_t<u64>>(data, *spe.lslr);
			return;
		}
		case 0x4078:
		{
			// SPU_Cfg: bits 0 and 1 (from the right) select the logical OR mode of signal notification 1 and 2
			if (store)
			{
				if (value & ~3ull)
				{
					fmt::throw_exception("SPU_Cfg 0x%x for logical SPE %u is not implemented", value, spe_id);
				}

				spu->snr_config = value;
				return;
			}

			write_to_ptr_unsafe<be_t<u64>>(data, spu->snr_config);
			return;
		}
		default: break;
		}

		fmt::throw_exception("Privilege 2 register 0x%x of logical SPE %u (%s 0x%x) is not implemented", reg, spe_id, store ? "store" : "load", value);
	}

	// A window of the RSX registers (lv1_gpu_device_map)
	if (const auto gpu_region = lv1s.gpu_regions.upper_bound(lpar_addr); gpu_region != lv1s.gpu_regions.begin() && lpar_addr - std::prev(gpu_region)->first < std::prev(gpu_region)->second.size &&
		std::prev(gpu_region)->second.kind == lv1_state::gpu_region_kind::registers && !std::prev(gpu_region)->second.vm_addr)
	{
		const u64 first_reg = std::prev(gpu_region)->second.rsx_offset + (lpar_addr - std::prev(gpu_region)->first);

		// An SPE's DMA reaches several registers at once (ps2_emu's SPU2 program reads the audio block's 16 bytes
		// at a time): each word is one register
		if (!size || size % 4 || first_reg & 3)
		{
			fmt::throw_exception("Access to RSX register 0x%x with 0x%x bytes (%s) is not implemented", first_reg, size, store ? "store" : "load");
		}

		for (u32 word = 0; word < size / 4; word++)
		{
			const u64 reg = first_reg + word * 4;
			u8* const bytes = data + word * 4;

			if (store)
			{
				rsx_register_store(lv1s, reg, read_from_ptr_unsafe<be_t<u32>>(bytes, 0));
			}
			else
			{
				write_to_ptr_unsafe<be_t<u32>>(bytes, 0, rsx_register_load(lv1s, reg));
			}
		}

		return;
	}

	const auto region = lv1s.io_regions.upper_bound(lpar_addr);

	if (region == lv1s.io_regions.begin() || lpar_addr - std::prev(region)->first >= std::prev(region)->second.size)
	{
		fmt::throw_exception("Device access at logical partition address 0x%llx (0x%x bytes, %s) outside the device windows the partition mapped is not implemented",
			lpar_addr, size, store ? "store" : "load");
	}

	const auto& [base, io] = *std::prev(region);
	const u64 bus_addr = io.bus_addr + (lpar_addr - base);

	const auto describe = [&]()
	{
		std::string value;

		if (store)
		{
			for (u32 i = 0; i < size; i++)
			{
				fmt::append(value, "%02x", data[i]);
			}
		}

		return fmt::format("bus %u device %u, bus address 0x%x, 0x%x bytes, %s%s", io.bus_id, io.dev_id, bus_addr, size, store ? "store " : "load", value);
	};

	// The USB host controllers: the OHCI registers at 0x3010000 + (device - 1) * 0x10000 and the EHCI ones
	// at 0x3810000 + (device - 1) * 0x10000 (the repository's reg nodes, lv1_map_device_mmio_region)
	if (io.bus_id == 1 && (io.dev_id == 1 || io.dev_id == 2))
	{
		auto& usb = usb_controller(lv1s, io.dev_id);
		const u64 ohci = 0x3010000 + (io.dev_id - 1) * 0x10000;

		if (bus_addr >= ohci && bus_addr < ohci + 0x1000)
		{
			lv1_usb_ohci_access(usb, static_cast<u32>(bus_addr - ohci), data, size, store);
			g_fxo->need<named_thread<lv1_usb_thread>>();
			g_fxo->get<named_thread<lv1_usb_thread>>().active = 1;
			return;
		}

		const u64 ehci = 0x3810000 + (io.dev_id - 1) * 0x10000;

		if (bus_addr >= ehci && bus_addr < ehci + 0x1000)
		{
			lv1_usb_ehci_access(usb, static_cast<u32>(bus_addr - ehci), data, size, store);
			g_fxo->need<named_thread<lv1_usb_thread>>();
			g_fxo->get<named_thread<lv1_usb_thread>>().active = 1;
			return;
		}
	}

	// The PS2 bridge (bus 2, device 0, BAR0 at 0x60000000). Its registers are Sony's and not public; ps2_emu's
	// driver is the only description (ps2_bridge.cpp). The bridge masters partition memory itself, so the
	// model's lock is not held while it runs.
	if (io.bus_id == 2 && io.dev_id == 0)
	{
		const u32 offset = static_cast<u32>(bus_addr - ps2_chip_bar0);
		lock.unlock();
		ps2_bridge_access(offset, data, size, store);
		return;
	}

	fmt::throw_exception("Device register not implemented: %s", describe());
}

static std::optional<u32> memory_address(const lv1_state& lv1s, u64 lpar_addr);

namespace
{
	// The emulator address the MFC of a logical SPE reaches at an effective address: the SPE's SLB and the hash
	// table of the address space the SPE was constructed with (the SPE's MFC translates for the partition like
	// its threads do, Cell BE Handbook v1.1 4.3). Whatever would make the MFC raise a class 1 interrupt (no
	// segment, no page, a protection violation) is not followed. An address in a device's register window is not
	// memory: with data, the local store side of a transfer, the access is made at once and the result is umax.
	u32 spe_translate(u64 spe_id, u64 ea, u32 size, bool store, u8* data)
	{
		auto& lv1s = g_fxo->get<lv1_state>();
		u32 result = 0;
		u64 device_lpar = umax;

		// A translation of memory within one page is kept per thread until the page table or an SLB changes
		// (g_lv1_htab_generation): ps2_emu's SPU2 SPE reads its sound memory hundreds of thousands of times a second,
		// and the walk below, under lv1's lock, made it mix at half speed
		struct cached_page
		{
			u64 key = umax; // spe id << 52 | effective page
			u32 addr = 0;
			bool store = false;
		};

		static thread_local std::array<cached_page, 64> s_cache{};
		static thread_local u64 s_generation = umax;

		const u64 generation = g_lv1_htab_generation;

		if (s_generation != generation)
		{
			s_cache.fill({});
			s_generation = generation;
		}

		const bool one_page = (ea & 0xfff) + std::max<u32>(size, 1) <= 0x1000;
		const u64 key = spe_id << 52 | (ea >> 12);
		auto& slot = s_cache[(ea >> 12) % s_cache.size()];

		if (one_page && slot.key == key && (slot.store || !store))
		{
			return slot.addr | static_cast<u32>(ea & 0xfff);
		}

		{
		reader_lock lock(lv1s.mutex);

		const auto& spe = lv1s.logical_spes.at(spe_id);

		for (u64 page = ea & ~0xfffull; page < ea + std::max<u32>(size, 1); page += 0x1000)
		{
			const auto entry = std::find_if(spe.slb.begin(), spe.slb.end(), [&](const auto& e)
			{
				return (e.esid & 0x8000000) && (e.esid >> 28) == (page >> 28);
			});

			if (entry == spe.slb.end())
			{
				fmt::throw_exception("SPE %u: an MFC access to 0x%llx outside the segments of its SLB is not implemented", spe_id, page);
			}

			const u64 vsid_data = entry->vsid;
			const auto translation = htab_lookup(lv1s, spe.vas_id, vsid_data >> 12, page & 0xfffffff, (vsid_data >> 8) & 1, (vsid_data >> 4) & 3);

			if (!translation)
			{
				fmt::throw_exception("SPE %u: an MFC access to 0x%llx the page table does not map is not implemented", spe_id, page);
			}

			// The key is Ks or Kp as the SPE's privilege state (MFC_SR1, lv1's) selects; only segments whose keys
			// agree are followed. The PP bits then allow as they do for the PPE (Book III 4.6).
			const bool ks = (vsid_data >> 11) & 1;
			const bool kp = (vsid_data >> 10) & 1;

			if (ks != kp)
			{
				fmt::throw_exception("SPE %u: an MFC access to 0x%llx in a segment with different Ks and Kp is not implemented", spe_id, page);
			}

			const u64 pp = translation->hpte_r & 3;

			if ((ks && pp == 0) || (store && (ks ? pp != 2 : pp == 3)))
			{
				fmt::throw_exception("SPE %u: an MFC %s of 0x%llx the page protection refuses is not implemented", spe_id, store ? "store" : "load", page);
			}

			const u64 lpar = translation->lpar_addr;
			u32 addr;

			if (lpar + 0x1000 <= lv1s.region0_size)
			{
				addr = static_cast<u32>(lpar);
			}
			else if (const auto memory = memory_address(lv1s, lpar))
			{
				addr = *memory;
			}
			else if (data && page == (ea & ~0xfffull) && (ea & 0xfff) + size <= 0x1000)
			{
				// A device's register window (the PS2 bridge's, which ps2_emu's "sif" SPU program drives)
				device_lpar = (lpar & ~0xfffull) | (ea & 0xfff);
				break;
			}
			else
			{
				fmt::throw_exception("SPE %u: an MFC access to 0x%llx (logical partition address 0x%llx) outside memory is not implemented", spe_id, page, lpar);
			}

			if (page == (ea & ~0xfffull))
			{
				result = addr | static_cast<u32>(ea & 0xfff);
			}
			else if (addr != (result & ~0xfffu) + (page - (ea & ~0xfffull)))
			{
				fmt::throw_exception("SPE %u: an MFC access across pages that do not follow each other (0x%llx, 0x%x bytes) is not implemented", spe_id, ea, size);
			}
		}
		}

		if (device_lpar != umax)
		{
			lv1_device_access(device_lpar, data, size, store);
			return umax;
		}

		// Memory only (a device's registers are reached each time); a load's entry is not used for stores
		if (one_page && generation == g_lv1_htab_generation)
		{
			slot = {key, result & ~0xfffu, store};
		}

		return result;
	}
}

// The console's power-off: lv1 ends, and lparmgr with it
void lv1_power_off()
{
	std::lock_guard lock(g_lparmgr_mutex);
	g_lparmgr = {};
}

void lv1_boot_gameos()
{
	// Called while the emulator loads, before the objects of the system are made: lv1 exists first
	g_fxo->need<lv1_state>();
	auto& lv1s = g_fxo->get<lv1_state>();
	std::lock_guard lock(lv1s.mutex);

	// The GameOS partition's LAID, one of the two lv1's storage open method lets a disk open for (0x2545a4, see
	// lv1_disk.cpp). Its memory from address 0 is the real mode region its kernel runs in (16 MB, bi.pu.1.rm_size);
	// RPCS3's lv2 keeps nothing there, so the model gives it none: the memory the kernel hands to lv1 is memory
	// lv1_allocate_memory gave, as lv2 4.93 allocates its own (0x2653c0, 0x26541c).
	lv1s.laid = gameos_partition_laid;
	lv1s.region0_size = 0;
	lv1s.ppe_id = allocate_object_id(lv1s);

	for (auto& line : g_gameos_external_line)
	{
		line.release(0);
	}
}

void lv1_set_ps2_partition()
{
	g_fxo->need<lv1_state>();
	auto& lv1s = g_fxo->get<lv1_state>();
	std::lock_guard lock(lv1s.mutex);
	lv1s.laid = ps2_partition_laid;
	lv1s.region0_size = lv1_guest_region0_size;
	lv1s.ppe_id = allocate_object_id(lv1s);
}

atomic_t<u32>& lv1_gameos_external_line(u32 hw_thread)
{
	return g_gameos_external_line[hw_thread];
}

bool lv1_guest_running()
{
	return g_fxo->get<lv1_state>().ppu_ids[0] != 0;
}

namespace
{
	// The BD drive tells lv1 of a change of its tray or medium through the callback its device registers with its
	// controller at setup (0x2719e8 -> 0x260524: the descriptor 0x337878, 0x27192c), which posts device event 1
	// (0x25481c): or'd into the events of each opener of the device that asked for them (flag bit 63, +2552; the
	// events at +2600), then the device's event receive port is raised (0x2df808). lv1_storage_get_async_status
	// hands the events over with tag -1.
	void bdvd_post_event(lv1_state& lv1s)
	{
		std::lock_guard lock(lv1s.mutex);

		if (!(lv1s.storage_open_flags[2] >> 63))
		{
			return;
		}

		lv1s.storage_events[2] |= 1;
		raise_storage_port(lv1s, 2);
	}
}

void lv1_bdvd_eject()
{
	auto& lv1s = g_fxo->get<lv1_state>();
	{
		std::lock_guard drive_lock(lv1s.bdvd_mutex);
		lv1_bdvd_open_tray(lv1s.bdvd);
	}
	bdvd_post_event(lv1s);
}

void lv1_bdvd_insert(const std::string& path)
{
	auto& lv1s = g_fxo->get<lv1_state>();
	{
		std::lock_guard drive_lock(lv1s.bdvd_mutex);
		lv1_bdvd_open_tray(lv1s.bdvd);
		lv1_bdvd_close_tray(lv1s.bdvd, path);
	}
	bdvd_post_event(lv1s);
}

std::optional<u32> lv1_memory_address(u64 lpar_addr)
{
	auto& lv1s = g_fxo->get<lv1_state>();
	reader_lock lock(lv1s.mutex);
	return memory_address(lv1s, lpar_addr);
}

namespace
{
	// The logical partition address behind a bus address the PS2 bridge masters (its DMA regions and the
	// partition memory lv1_map_device_dma_region put behind them)
	std::optional<u64> ps2_bridge_dma_lpar(const lv1_state& lv1s, u32 bus_addr, u32 size)
	{
		auto region = lv1s.dma_regions.upper_bound({2, 0, bus_addr});

		if (region == lv1s.dma_regions.begin())
		{
			return std::nullopt;
		}

		region--;
		const auto& [key, dr] = *region;

		if (std::get<0>(key) != 2 || std::get<1>(key) != 0 || bus_addr - std::get<2>(key) >= dr.size)
		{
			return std::nullopt;
		}

		auto mapping = dr.mappings.upper_bound(bus_addr);

		if (mapping == dr.mappings.begin())
		{
			return std::nullopt;
		}

		mapping--;

		if (bus_addr + u64{size} > mapping->first + mapping->second.size)
		{
			return std::nullopt;
		}

		return mapping->second.lpar_addr + (bus_addr - mapping->first);
	}
}

namespace rsx
{
	extern std::function<bool(u32 addr, bool is_writing)> g_access_violation_handler;
}

// The RSX's video input, where the GS's picture comes into the PlayStation 3's graphics chip. What ps2_emu does
// with it (HDMIExtSyncProcess 0x78440.., ExtSyncCheck 0x77cf0, the capture's setup 0x771a0 and 0x78798..): it
// gives the capture's destination in local memory in 0x200218 and the line pitch in bits 4..31 of 0x20021c (bit 0
// turns the capture on), 0x150a000 and 0x2d00 for an NTSC interlaced signal. For each format of the signal
// (video_in_timings) it sets the capture window up (0x7642c): 0x200280 the first video clock of a line (bits 0..12)
// and the first line of a field (bits 16..28), 0x200284 the video clocks of a line (bits 0..12) and its lines (bits
// 16..27). NTSC-480I: 476 and 18, 2880 clocks a line, 241 lines, 2880 texels a line; NTSC-480P: 244 and 36, 1440
// clocks, 480 lines, 720 texels. The window begins after the sync and the back porch of ps2_emu's timing table
// (0x767f8: 248 + 228 clocks, (6 + 30) / 2 lines for 480i). It takes what is captured as an A8R8G8B8 texture, one
// field, copies it with a first pass of its own and, for an interlaced signal, deinterlaces three fields into
// frames.
//
// PROOF OF CONCEPT: the block is not modelled; the signal's timing is that of the GS's format on the host's clock
// (video_in_now). The core hands over each field of the GS's signal as the PCRTC puts it out, a value for each video
// clock (VCK) of each line (ps2_chip_interface.h), and texel x of a captured line is video clock first + x * clocks /
// texels: for 480i one clock a texel (54 MHz, four times ITU-R BT.601's 13.5 MHz, as VideoModeDividers in PCSX2's
// GSState.cpp gives it: a picture of 640 pixels with MAGH 3 fills 2560 texels), for 480p two. Each line of the
// GS's field is one line of the captured field: nothing is scaled.
// APPROXIMATION: GS DISPLAY DX and DY count from the leading edges of the syncs, so that the window's first clock
// and line are DX and DY of the GS's signal.
//
// ps2_emu points the capture at one of two destinations by the parity of the field (+176 and +180 of its video
// input state, 0x150a000 and 0x20ea800 for NTSC): after each of its flips it reads bit 31 of 0x200294 (0x7886c)
// and stores the matching address in bits 4..31 of 0x200218 (0x78c3c, 0x7890c); its first pass samples the second
// destination as a texture (0x77910, 0x74238). The model captures into the destination ps2_emu stored last the
// lines of the parity ps2_emu had read when it stored it, so that each destination holds the field ps2_emu takes it
// for even when ps2_emu, slower here than on the console, leaves a field out. Taking the parity from the signal's
// clock instead wove the fields the wrong way round whenever ps2_emu fell a field behind: edges got comb lines and
// the picture jumped a line.

namespace
{
	// One field of the GS's signal into the capture buffer, on the video input's thread: the field of the parity
	// of the destination ps2_emu stored last (see above)
	void video_in_field()
	{
		auto& lv1s = g_fxo->get<lv1_state>();

		u32 dest = 0, line_pitch = 0, lines = 0, parity = 0, h_start = 0, v_start = 0, active = 0;

		{
			reader_lock lock(lv1s.mutex);

			const auto reg = [&](u64 r) -> u32
			{
				const auto found = lv1s.gpu_registers.find(r);
				return found != lv1s.gpu_registers.end() ? found->second : 0;
			};

			// The capture is off
			if (!(reg(0x20021c) & 1))
			{
				return;
			}

			dest = reg(0x200218);
			parity = lv1s.video_in_dest_parity & 1;
			line_pitch = reg(0x20021c) & ~0xfu;
			h_start = reg(0x200280) & 0x1fff;
			v_start = (reg(0x200280) >> 16) & 0x1fff;
			active = reg(0x200284) & 0x1fff;
			lines = (reg(0x200284) >> 16) & 0xfff;
		}

		const auto rsx = rsx::get_current_renderer();

		if (!rsx || !line_pitch || !lines || !active)
		{
			return;
		}

		// The destination the partition gave last: bits 4..31 of 0x200218 (bits 0..1 are a mode, ps2_emu 0x78918)
		const u32 buffer = dest & ~0xfu;

		// The last field of the parity that began; while the signal has put out none of that parity, the other one. The
		// mutex is not held while the field is made: ps2_emu's reads of the signal's registers wait on it
		std::shared_ptr<const video_in_gs_field> shown;
		{
			auto& vin = g_fxo->get<lv1_video_in>();
			std::lock_guard lock(vin.mutex);
			shown = vin.shown[parity] ? vin.shown[parity] : vin.shown[parity ^ 1];
		}

		static const video_in_gs_field s_none;
		const bool valid = !!shown;
		const auto& f = valid ? *shown : s_none;

		// The window: texel x of a line is video clock h_start + x * active / texels, from line v_start of the field,
		// no more lines than a field of the signal has. The lines are line_pitch apart and only their texels are
		// written: for NTSC-1080I the pitch is two lines (0x3c00), the two fields woven into one 1920x1080 buffer.
		const auto& t = video_in_timings[valid ? f.timing : video_in_ntsc_480i];
		const u32 texels = std::min(t.texels, line_pitch / 4);
		lines = std::min(lines, t.lines);

		const u64 size = u64{line_pitch} * (lines - 1) + u64{texels} * 4;

		if (buffer + size > rsx->local_mem_size)
		{
			return;
		}

		// The field is made aside, then copied in one go
		static thread_local std::vector<u32> s_field;
		s_field.resize(u64{texels} * lines);

		// The GS's pixels are R, G, B, A in memory order (the background 0x00BBGGRR); A8R8G8B8 in the RSX's memory
		// is A, R, G, B: as little-endian words, (rgba << 8) | 0xff
		const auto argb = [](u32 rgba) { return rgba << 8 | 0xff; };

		// The video clock of each texel of a line
		static thread_local std::vector<u32> s_clock;
		s_clock.resize(texels);

		for (u32 x = 0; x < texels; x++)
		{
			s_clock[x] = h_start + static_cast<u32>(u64{x} * active / texels);
		}

		{
			const u32 outside = valid ? argb(f.background) : 0xff;

			// The texels that show the GS's values, [first, last): the clocks rise with x
			const u32 first = static_cast<u32>(std::lower_bound(s_clock.begin(), s_clock.end(), f.x0) - s_clock.begin());
			const u32 last = static_cast<u32>(std::lower_bound(s_clock.begin(), s_clock.end(), f.x0 + f.width) - s_clock.begin());

			for (u32 y = 0; y < lines; y++)
			{
				u32* const dst = s_field.data() + u64{y} * texels;
				const u32 line = v_start + y;
				const bool in_lines = valid && line >= f.y0 && line - f.y0 < f.lines;

				if (!in_lines)
				{
					std::fill_n(dst, texels, outside);
					continue;
				}

				const u32* const src = f.pixels.data() + u64{line - f.y0} * f.width;

				std::fill_n(dst, first, outside);

				for (u32 x = first; x < last; x++)
				{
					dst[x] = argb(src[s_clock[x] - f.x0]);
				}

				std::fill_n(dst + last, texels - last, outside);
			}
		}

		// The RSX's caches of that memory learn of the stores as from a write fault on each page: the copy goes through
		// the memory's own mapping, so no fault reaches that handler. They are told before the copy and again after it,
		// since a cache filled while the copy was being made holds half of the old field.
		const u32 addr = rsx::constants::local_mem_base + buffer;

		const auto notify_rsx = [&]()
		{
			if (rsx::g_access_violation_handler)
			{
				for (u32 page = addr & ~0xfffu; page < addr + size; page += 0x1000)
				{
					rsx::g_access_violation_handler(page, true);
				}
			}
		};

		notify_rsx();
		for (u32 y = 0; y < lines; y++)
		{
			std::memcpy(vm::get_super_ptr<u8>(addr + y * line_pitch), s_field.data() + u64{y} * texels, u64{texels} * 4);
		}
		notify_rsx();
	}

	// The thread that captures the signal. The capture follows the signal's clock (video_in_now), the one ps2_emu
	// follows through the line and parity it reads: when a field ends, the GS's last field of the parity ps2_emu
	// read when it pointed the capture last (the field that ends, when it pointed it during that field) goes where
	// 0x200218 points. APPROXIMATION: the video input writes a field's lines as they come in; when within the field
	// it takes the destination has not been determined, and the model takes the one stored last when the field
	// ends (see lv1_video_in for the phase that keeps ps2_emu's stores away from that moment).
	struct lv1_video_in_thread
	{
		void operator()()
		{
			u64 last_field = umax;

			while (thread_ctrl::state() != thread_state::aborting)
			{
				// The middle of a field not captured yet
				const u64 now = get_system_time();
				const auto pos = video_in_now(now);

				if (pos.field == last_field)
				{
					// The next field's beginning is the GS's to give: look again within a millisecond, or at the
					// field's end on the signal's clock
					const u64 end = video_in_time(pos, video_in_timings[pos.timing].half_lines / 2);
					thread_ctrl::wait_for(std::clamp<u64>(end > now ? end - now : 0, 1, 1000));
					continue;
				}

				// A field ended (none before the first)
				if (last_field != umax)
				{
					video_in_field();
				}

				last_field = pos.field;
			}
		}

		static constexpr auto thread_name = "lv1 Video Input"sv;
	};
}

void lv1_video_in_field(const u32* pixels, u32 width, u32 lines, u32 pitch, u32 x0, u32 y0, u32 background, u32 field,
	u32 standard, u32 interlaced)
{
	video_in_gs_field f;

	if (!pixels)
	{
		width = lines = 0;
	}

	f.pixels.resize(usz{width} * lines);

	for (u32 y = 0; y < lines; y++)
	{
		std::memcpy(f.pixels.data() + usz{y} * width, reinterpret_cast<const u8*>(pixels) + usz{y} * pitch, usz{width} * 4);
	}

	f.width = width;
	f.lines = lines;
	f.x0 = x0;
	f.y0 = y0;
	f.background = background;
	f.timing = video_in_timing_of(standard, interlaced);
	f.parity = video_in_timings[f.timing].interlaced ? field & 1 : 0;
	f.arrival = get_system_time();

	auto& vin = g_fxo->get<lv1_video_in>();
	std::lock_guard lock(vin.mutex);

	if (vin.pending.empty() ? vin.timing != f.timing : vin.pending.back().timing != f.timing)
	{
		lv1.notice("Video input: the GS's signal is now of timing %u (mode %u, interlaced %u; %ux%u from %u,%u)", f.timing, standard,
			interlaced, width, lines, x0, y0);
	}

	const u64 now = get_system_time();
	vin.pending.push_back(std::move(f));
	video_in_advance(vin, now);

	// On the console the GS's signal is the field the GS puts out now; the queue only takes up the host's jitter.
	// The core and the grid run at the same rate, so fields that piled up (the EE catching up after a slow stretch
	// of the host) would stay queued for good, each one a field of delay between the game and the screen. A field
	// that has waited a whole field without beginning, with another behind it, is such a pile: the oldest two go, so
	// that the parities still alternate (the field shown lasts until the next one begins). Keeping up to two fields
	// waiting held one field back for good after a single slow stretch: Grand Theft Auto: San Andreas's fields then
	// began 31 ms after they came, and now 3 to 5 ms after.
	while (vin.pending.size() > 2 || (vin.pending.size() == 2 && now - vin.pending.front().arrival > video_in_fields_us(vin.timing, 1)))
	{
		vin.pending.pop_front();
		vin.pending.pop_front();
	}
}

u8* lv1_ps2_bridge_dma(u32 bus_addr, u32 size)
{
	auto& lv1s = g_fxo->get<lv1_state>();
	reader_lock lock(lv1s.mutex);

	const auto lpar = ps2_bridge_dma_lpar(lv1s, bus_addr, size);

	if (!lpar)
	{
		return nullptr;
	}

	// A device masters the memory whatever protection the emulator put on its pages
	if (*lpar + size <= lv1s.region0_size)
	{
		return vm::get_super_ptr<u8>(static_cast<u32>(*lpar));
	}

	if (const auto memory = memory_address(lv1s, *lpar))
	{
		return vm::get_super_ptr<u8>(*memory);
	}

	return nullptr;
}

bool lv1_ps2_bridge_dma_store_register(u32 bus_addr, u32 value)
{
	auto& lv1s = g_fxo->get<lv1_state>();
	shared_ptr<named_thread<spu_thread>> spu;
	u32 reg = 0;

	{
		reader_lock lock(lv1s.mutex);

		const auto lpar = ps2_bridge_dma_lpar(lv1s, bus_addr, 4);

		if (!lpar)
		{
			return false;
		}

		// The problem state registers of a logical SPE, at 0x40000 of its window
		const auto spe_region = lv1s.spe_regions.upper_bound(*lpar);

		if (spe_region == lv1s.spe_regions.begin())
		{
			return false;
		}

		const auto& [base, region] = *std::prev(spe_region);
		const auto& spe = lv1s.logical_spes.at(region.spe_id);
		const u64 offset = *lpar - base;

		if (base != spe.lpar_addr || offset < 0x40000 || offset >= 0x60000 || !spe.spu)
		{
			return false;
		}

		spu = spe.spu;
		reg = static_cast<u32>(offset - 0x40000);
	}

	return spu->write_reg(spu->vm_offset() + RAW_SPU_PROB_OFFSET + reg, value);
}

static std::optional<u32> memory_address(const lv1_state& lv1s, u64 lpar_addr)
{
	// Memory lv1_allocate_memory gave
	if (const auto region = lv1s.memory_regions.upper_bound(lpar_addr); region != lv1s.memory_regions.begin() && lpar_addr - std::prev(region)->first < std::prev(region)->second.size)
	{
		return std::prev(region)->second.addr + static_cast<u32>(lpar_addr - std::prev(region)->first);
	}

	// The RSX memory lv1's driver put into the partition: the local memory and a context's FIFO control,
	// driver information and reports, which are the emulator's RSX's
	if (const auto region = lv1s.gpu_regions.upper_bound(lpar_addr); region != lv1s.gpu_regions.begin() && lpar_addr - std::prev(region)->first < std::prev(region)->second.size && std::prev(region)->second.vm_addr)
	{
		return std::prev(region)->second.vm_addr + static_cast<u32>(lpar_addr - std::prev(region)->first);
	}

	// The local store of a logical SPE bound to a physical one, at the start of its window
	const auto spe_region = lv1s.spe_regions.upper_bound(lpar_addr);

	if (spe_region == lv1s.spe_regions.begin())
	{
		return std::nullopt;
	}

	const auto& [base, region] = *std::prev(spe_region);
	const auto& spe = lv1s.logical_spes.at(region.spe_id);

	if (base != spe.lpar_addr || lpar_addr - base >= SPU_LS_SIZE)
	{
		return std::nullopt;
	}

	if (!spe.spu)
	{
		fmt::throw_exception("Access to the local store of logical SPE %u before a physical SPE is bound to it is not implemented", region.spe_id);
	}

	return spe.spu->vm_offset() + static_cast<u32>(lpar_addr - base);
}

u64 lv1_timebase()
{
	// The emulator's timebase, counted again at the console's frequency
	const u64 timebase = get_timebased_time();
	const u64 freq = sys_time_get_timebase_frequency();
	return timebase / freq * lv1_timebase_freq + timebase % freq * lv1_timebase_freq / freq;
}

void lv1_register_guest_threads(u32 thread0_id, u32 thread1_id)
{
	auto& lv1s = g_fxo->get<lv1_state>();
	lv1s.ppu_ids[0] = thread0_id;
	lv1s.ppu_ids[1] = thread1_id;
}

bool lv1_is_guest_os(u64 program_authority_id, u32 program_type)
{
	// PAID_05 is the authority ID of every image in /dev_flash/ps2emu (Crypto/key_vault.h), and the SELF
	// header of ps2_emu.self from firmware 4.93 carries it together with program type 3, the LV2 key
	// class that the GameOS kernel itself belongs to. A GameOS process is program type 4 (APP) or 8
	// (NPDRM), so the pair names exactly the images lv1 boots as a partition's operating system.
	return static_cast<s64>(program_authority_id) == PAID_05 && program_type == KEY_LV2;
}

// The thread making a hypervisor call: its registers r3 onwards take the results, and it runs on a PPE hardware
// thread. A thread of the guest operating system that lv1_load_guest_os starts is a ppu_thread with a
// supervisor; a thread of the GameOS kernel (RPCS3's lv2, lv1_gameos_hypercall) has neither, and the PPE thread it
// runs on is not modelled.
struct lv1_caller
{
	ppu_thread* ppu; // the guest thread executing the sc, nullptr for the GameOS kernel
	u64* gpr; // its registers r0..r31
	u32 hw_thread; // the PPE hardware thread, umax when not modelled
};

namespace
{
	// A call that acts on the calling PPE thread itself (its plugs, its interrupt mask)
	void require_calling_thread(const lv1_caller& caller, std::string_view call)
	{
		if (caller.hw_thread == umax)
		{
			fmt::throw_exception("%s: the PPE thread of the GameOS kernel's caller is not modelled", call);
		}
	}

	// A call that waits as the guest's thread does, or hands it to the RSX's driver
	ppu_thread& caller_guest_thread(const lv1_caller& caller, std::string_view call)
	{
		if (!caller.ppu || !caller.ppu->supervisor)
		{
			fmt::throw_exception("%s from the GameOS kernel is not implemented", call);
		}

		return *caller.ppu;
	}

	cpu_thread& caller_cpu(const lv1_caller& caller, std::string_view call)
	{
		return caller_guest_thread(caller, call);
	}
}

// One hypervisor call: the arguments are in[3] to in[10] (r3 to r10 at the sc), the status goes to r3 and
// further results to r4 onwards, which are 0 when the call does not set them
static void lv1_call(lv1_caller& caller, u64 code, const std::array<u64, 11>& in)
{
	u64* const gpr = caller.gpr;
	const u32 hw_thread = caller.hw_thread;
	auto& lv1s = g_fxo->get<lv1_state>();


	switch (code)
	{
	case 1:
	{
		// lv1_write_htab_entry(vas_id, index, hpte_v, hpte_r) (lv1 4.93 0x2ed1c0, writer 0x2d368c): stores one entry
		// of an address space's hash table. The real page number in hpte_r is a logical partition address.
		const u64 vas_id = in[3];
		const u64 index = in[4];
		const u64 hpte_v = in[5];
		const u64 hpte_r = in[6];
		lv1.trace("lv1_write_htab_entry(vas_id=%u, index=0x%x, hpte_v=0x%016x, hpte_r=0x%016x)", vas_id, index, hpte_v, hpte_r);

		std::lock_guard lock(lv1s.mutex);
		const auto vas = find_vas(lv1s, vas_id);

		if (!vas)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		if (index >= vas->htab.size() / 2)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 2);
			return;
		}

		// Bits 0:1 and 52:53 of the second doubleword are reserved (0x2ed488..0x2ed494), and a large page may not
		// have bits 45:51 all set (0x2ed498..0x2ed4a4, 0x2ed634)
		if ((hpte_r & 0xc000000000000c00) || ((hpte_r & 0x7f000) == 0x7f000 && (hpte_v & hpte_v_large)))
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 8);
			return;
		}

		// The abbreviated virtual page number has to lie in the 65 bits of virtual address that the PPE
		// implements (0x2ed4a8..0x2ed4bc, with 65 from 0x2b9ce8)
		if (hpte_v >> 49)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 4);
			return;
		}

		u32 page_shift = 12;
		u64 address = hpte_r & 0x3ffffffffffff000;

		if (hpte_v & hpte_v_large)
		{
			// A large page names its size by the number of ones from bit 12 of the second doubleword on, which
			// indexes the page sizes the address space was constructed with; those bits are not part of the
			// address, which has to be aligned to the page (0x2d38d8..0x2d3938)
			const u32 ones = std::countr_one(hpte_r >> 12);

			if (ones >= vas->page_size_count)
			{
				gpr[3] = lv1_status(LV1_NO_ENTRY, 8);
				return;
			}

			page_shift = static_cast<u32>((vas->page_sizes >> (56 - ones * 8)) & 0xff);
			address -= (1ull << (12 + ones)) - 0x1000;

			if (address & ((1ull << page_shift) - 1))
			{
				gpr[3] = lv1_status(LV1_ALIGNMENT_ERROR, 8);
				return;
			}
		}

		// lv1 looks the page of a valid entry up in the partition's memory (0x2d368c -> 0x2d2510): by the
		// allocator slot of the address (its class, bits 42 to 47), then the offset has to be below the size of
		// the region there (0x2d25b0..0x2d25c4). A page outside, or an address the partition's allocator does
		// not hold (0x2ce74c), gives the error 0x997997d2b58e3c01, which write_htab_entry answers with
		// ACCESS_VIOLATION (0x2ed55c..0x2ed5fc). ps2_emu maps 64 KB of the driver info although lv1 gives
		// 0xc000 (0x457e4), so its last four pages are refused this way.
		if ((hpte_v & hpte_v_valid) && !lpar_page_owned(lv1s, address, 1ull << page_shift))
		{
			gpr[3] = lv1_status(LV1_ACCESS_VIOLATION);
			return;
		}

		vas->htab[index * 2] = hpte_v;
		vas->htab[index * 2 + 1] = hpte_r;
		g_lv1_htab_generation++;
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 2:
	{
		// lv1_construct_virtual_address_space(htab_size, number_of_sizes, page_sizes) -> vas_id, act_htab_size
		// (lv1 4.93 0x2ec554). htab_size is the log2 of the hash table size: above 20 it is refused and below
		// 18 it is raised to 18 (0x2ec644..0x2ec654), so the 0 that ps2_emu.elf passes (0x47a4) makes a 256 KB
		// table. There may be two page sizes at most (0x2b9ce0), each the log2 16, 20 or 24 in one byte,
		// starting from the most significant one (0x2b9cf8). The size is returned in bytes (0x2ec6b0..0x2ec6c8).
		const u64 htab_size = in[3];
		const u64 number_of_sizes = in[4];
		const u64 page_sizes = in[5];
		lv1.notice("lv1_construct_virtual_address_space(htab_size=%u, number_of_sizes=%u, page_sizes=0x%016x)", htab_size, number_of_sizes, page_sizes);

		if (htab_size > 20)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 1);
			return;
		}

		if (number_of_sizes > 2)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 2);
			return;
		}

		for (u64 i = 0; i < number_of_sizes; i++)
		{
			const u64 shift = (page_sizes >> (56 - i * 8)) & 0xff;

			if (shift != 16 && shift != 20 && shift != 24)
			{
				gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 4);
				return;
			}
		}

		// A new table holds no valid entry: Linux, which inserts its own entries the same way, never clears
		// the table it is given (arch/powerpc/platforms/ps3/htab.c clears it only in ps3_hpte_clear, for kexec)
		lv1_vas vas;
		vas.htab_log2 = std::max<u32>(static_cast<u32>(htab_size), 18);
		vas.page_size_count = static_cast<u32>(number_of_sizes);
		vas.page_sizes = page_sizes;
		vas.htab.resize((1ull << vas.htab_log2) / sizeof(u64));

		const u64 act_htab_size = 1ull << vas.htab_log2;

		std::lock_guard lock(lv1s.mutex);
		const u64 vas_id = allocate_object_id(lv1s);
		lv1s.vases.emplace(vas_id, std::move(vas));

		lv1.notice("lv1_construct_virtual_address_space() -> vas_id %u, htab_size 0x%x", vas_id, act_htab_size);
		gpr[3] = LV1_SUCCESS;
		gpr[4] = vas_id;
		gpr[5] = act_htab_size;
		return;
	}
	case 7:
	{
		// lv1_select_virtual_address_space(vas_id) (lv1 4.93 0x2eafe4): the address space's hash table becomes
		// the one SDR1 holds. 0 selects the partition's initial address space (0x2eb258); an id that names no
		// address space of the partition is LV1_NO_ENTRY for the first argument (0x2eb198).
		const u64 vas_id = in[3];
		lv1.notice("lv1_select_virtual_address_space(vas_id=%u)", vas_id);

		std::lock_guard lock(lv1s.mutex);

		if (vas_id && !lv1s.vases.contains(vas_id))
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		lv1s.selected_vas = vas_id;
		g_lv1_htab_generation++;
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 9:
	{
		// lv1_pause(mode) (lv1 4.93 0x2eb618, 0x2c68c4): the thread stays inactive until one of its plugs is
		// raised and unmasked; with mode 0 an expired Decrementer also ends the pause (0x2c6380), with mode 1 it
		// does not. Modes other than 0 and 1 are ILLEGAL for the first argument (0x2eb6b4). What becomes of the
		// Decrementer is lv1_hypercall's.
		const u64 mode = in[3];
		lv1.trace("lv1_pause(mode=0x%x)", mode);

		if (mode > 1)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 1);
			return;
		}

		ppu_thread& ppu = caller_guest_thread(caller, "lv1_pause");
		auto& sv = *ppu.supervisor;

		while (!ppu.is_stopped())
		{
			if (sv.external_pending)
			{
				break;
			}

			u64 timeout = umax;

			if (mode == 0)
			{
				const u64 timebase = lv1_timebase();

				if (sv.dec_exception(timebase))
				{
					break;
				}

				// Microseconds until DEC turns negative
				timeout = (u64{sv.read_dec(timebase)} + 1) * 1'000'000 / lv1_timebase_freq + 1;
			}

			thread_ctrl::wait_on(sv.external_pending, 0u, timeout);
		}

		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 18:
	{
		// lv1_construct_event_receive_port() -> outlet (lv1 4.93 0x2ef424, 0x2e24e8): an outlet of the partition
		// that lv1_send_event_locally() raises
		std::lock_guard lock(lv1s.mutex);

		const u64 outlet = allocate_object_id(lv1s);
		lv1s.outlets.emplace(outlet, lv1_outlet{.event_port = true});

		lv1.notice("lv1_construct_event_receive_port() -> outlet 0x%x", outlet);
		gpr[3] = LV1_SUCCESS;
		gpr[4] = outlet;
		return;
	}
	case 24:
	{
		// lv1_send_event_locally(outlet) (lv1 4.93 0x2ef530, 0x2e269c): raises an event receive port of the
		// partition; an id that names none, an I/O interrupt outlet included, is NO_ENTRY for the first argument
		const u64 outlet = in[3];
		lv1.trace("lv1_send_event_locally(outlet=0x%x)", outlet);

		std::lock_guard lock(lv1s.mutex);
		const auto found = lv1s.outlets.find(outlet);

		if (found == lv1s.outlets.end() || !found->second.event_port)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		raise_outlet(lv1s, found->second);
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 26:
	{
		// lv1_detect_pending_interrupts(0) -> the calling thread's plug status (lv1 4.93 0x2eac98, 0x2c3cc8): the
		// plugs whose connected outlet is raised, masked or not, changing nothing. Anything but 0 is ILLEGAL for
		// the first argument (0x2ead18).
		require_calling_thread(caller, "lv1_detect_pending_interrupts");
		if (in[3] != 0)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 1);
			return;
		}

		std::lock_guard lock(lv1s.mutex);
		const auto& irq = lv1s.irq[hw_thread];

		for (u32 i = 0; i < 4; i++)
		{
			gpr[4 + i] = irq.status[i];
		}

		lv1.trace("lv1_detect_pending_interrupts() -> 0x%016x 0x%016x 0x%016x 0x%016x", gpr[4], gpr[5], gpr[6], gpr[7]);
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 27:
	{
		// lv1_end_of_interrupt(plug) (lv1 4.93 0x2eab90, 0x2e59cc -> 0x2dfea8 -> 0x2dfc5c): lowers the outlet
		// connected to the plug of the calling thread and clears the plug's status. A plug above 255 is ILLEGAL,
		// a plug with no outlet NO_ENTRY and one whose outlet is not raised WRONG_STATE, all for the first
		// argument. lv1 then tells the outlet's listeners (0x2dfd88..0x2dfdc4), which raise it again while their
		// source still asks: the virtual UART's while a port's bit is set in its bitmap (0x2f118c, the count at
		// +0x898), a south bridge interrupt's while its device keeps the line up (the interrupt is level).
		require_calling_thread(caller, "lv1_end_of_interrupt");
		const u64 plug = in[3];
		lv1.trace("lv1_end_of_interrupt(plug=%u)", plug);

		if (plug > 255)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 1);
			return;
		}

		std::lock_guard lock(lv1s.mutex);
		const auto& plug_outlets = lv1s.irq[hw_thread].plug_outlets;
		const auto connected = plug_outlets.find(static_cast<u32>(plug));

		if (connected == plug_outlets.end())
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		auto& outlet = lv1s.outlets.at(connected->second);

		if (!outlet.raised)
		{
			gpr[3] = lv1_status(LV1_WRONG_STATE, 1);
			return;
		}

		outlet.raised = false;
		set_plug_status(lv1s, hw_thread, static_cast<u32>(plug), false);

		if (outlet.event_port ? event_port_still_asked(lv1s, connected->second) : outlet_still_asked(lv1s, connected->second))
		{
			raise_outlet(lv1s, outlet);
		}

		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 28:
	{
		// lv1_connect_irq_plug(plug, outlet) (lv1 4.93 0x2eaecc, 0x2e7018 -> 0x2df968): connects an outlet of the
		// partition to a plug of the calling PPE thread (its index from CTRL, 0x2e7268). A plug above 255 is
		// ILLEGAL for the first argument, an id that names no outlet NO_ENTRY for the second, an outlet connected
		// already DUPLICATE for the second and a plug in use DUPLICATE for the first. The plug takes the outlet's
		// state: pending if it is raised, clear otherwise (0x2dfa94).
		require_calling_thread(caller, "lv1_connect_irq_plug");
		const u64 plug = in[3];
		const u64 outlet = in[4];
		lv1.notice("lv1_connect_irq_plug(plug=%u, outlet=0x%x) on PPE thread %u", plug, outlet, hw_thread);

		if (plug > 255)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 1);
			return;
		}

		std::lock_guard lock(lv1s.mutex);
		const auto found = lv1s.outlets.find(outlet);

		if (found == lv1s.outlets.end())
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 2);
			return;
		}

		if (found->second.hw_thread != umax)
		{
			gpr[3] = lv1_status(LV1_DUPLICATE_ENTRY, 2);
			return;
		}

		auto& plug_outlets = lv1s.irq[hw_thread].plug_outlets;

		if (!plug_outlets.emplace(static_cast<u32>(plug), outlet).second)
		{
			gpr[3] = lv1_status(LV1_DUPLICATE_ENTRY, 1);
			return;
		}

		found->second.hw_thread = hw_thread;
		found->second.plug = static_cast<u32>(plug);
		set_plug_status(lv1s, hw_thread, static_cast<u32>(plug), found->second.raised);
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 69:
	{
		// lv1_get_logical_ppe_id() -> ppe_id (lv1 4.93 0x2e8f38): the id of the partition's logical PU (+72 of the
		// object the thread runs on)
		std::lock_guard lock(lv1s.mutex);
		gpr[3] = LV1_SUCCESS;
		gpr[4] = lv1s.ppe_id;
		return;
	}
	case 11:
	{
		// lv1_configure_irq_state_bitmap(ppe_id, thread_id, bitmap) (lv1 4.93 0x2ea35c): gives lv1 64 bytes of the
		// partition's memory to keep a thread's plug status (+0) and mask (+32) in, as Linux's struct ps3_bmp lays
		// them out (arch/powerpc/platforms/ps3/interrupt.c). After the logical PU and thread checks: an address not
		// aligned to 8 bytes is ILLEGAL (0x2ea648, 0x2ea978), one that is not the partition's memory NO_ENTRY
		// (0x2ce74c, 0x2ea964) and a block that does not lie in one memory region TYPE_MISMATCH (0x2ea688..0x2ea6bc,
		// 0x2ea950), all for the third argument. lv1 maps the page (0x2e60bc) and points the thread at the block,
		// copying the status there (0x2e0ba4 -> 0x2c4120).
		const u64 ppe_id = in[3];
		const u64 thread_id = in[4];
		const u64 bitmap = in[5];
		lv1.notice("lv1_configure_irq_state_bitmap(ppe_id=0x%x, thread_id=%u, bitmap=0x%x)", ppe_id, thread_id, bitmap);

		std::lock_guard lock(lv1s.mutex);

		if (const u64 status = check_ppe_thread(lv1s, ppe_id, thread_id))
		{
			gpr[3] = status;
			return;
		}

		// Address 0 takes the status and mask back into lv1 (0x2ea98c), which has not been followed
		if (!bitmap)
		{
			fmt::throw_exception("lv1_configure_irq_state_bitmap(): returning the bitmap to lv1 is not implemented");
		}

		if (bitmap & 7)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 4);
			return;
		}

		if (!partition_memory(lv1s, bitmap, 1))
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 4);
			return;
		}

		const auto block = partition_memory(lv1s, bitmap, 64);

		if (!block)
		{
			gpr[3] = lv1_status(LV1_TYPE_MISMATCH, 4);
			return;
		}

		auto& irq = lv1s.irq[thread_id];
		irq.bitmap = *block;

		for (u32 i = 0; i < 4; i++)
		{
			*vm::get_super_ptr<be_t<u64>>(irq.bitmap + i * 8) = irq.status[i];
		}

		update_external_line(lv1s, static_cast<u32>(thread_id));
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 12:
	{
		// lv1_connect_irq_plug_ext(ppe_id, thread_id, plug, outlet, 0) (lv1 4.93 0x2e9da8 -> 0x2e0b8c -> 0x2df968):
		// connect_irq_plug for a thread the call names. Every argument check answers NO_ENTRY: the logical PU and
		// thread, a plug above 255 (0x2ea074, third argument), a fifth argument other than 0 (0x2ea07c, fifth) and
		// an id that names no outlet of the partition (0x2ea18c..0x2ea1f8, fourth). Then 0x2df968's refusals: a
		// plug in use is WRONG_STATE for the third argument (0x96095a02, 0x2ea2d4), an outlet connected already
		// WRONG_STATE for the fourth (0x96095a04, 0x2ea2c0).
		const u64 ppe_id = in[3];
		const u64 thread_id = in[4];
		const u64 plug = in[5];
		const u64 outlet = in[6];
		lv1.notice("lv1_connect_irq_plug_ext(ppe_id=0x%x, thread_id=%u, plug=%u, outlet=0x%x, 0x%x)", ppe_id, thread_id, plug, outlet, in[7]);

		std::lock_guard lock(lv1s.mutex);

		if (const u64 status = check_ppe_thread(lv1s, ppe_id, thread_id))
		{
			gpr[3] = status;
			return;
		}

		if (plug > 255)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 4);
			return;
		}

		if (in[7] != 0)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 16);
			return;
		}

		const auto found = lv1s.outlets.find(outlet);

		if (found == lv1s.outlets.end())
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 8);
			return;
		}

		auto& plug_outlets = lv1s.irq[thread_id].plug_outlets;

		if (plug_outlets.contains(static_cast<u32>(plug)))
		{
			gpr[3] = lv1_status(LV1_WRONG_STATE, 4);
			return;
		}

		if (found->second.hw_thread != umax)
		{
			gpr[3] = lv1_status(LV1_WRONG_STATE, 8);
			return;
		}

		plug_outlets.emplace(static_cast<u32>(plug), outlet);
		found->second.hw_thread = static_cast<u32>(thread_id);
		found->second.plug = static_cast<u32>(plug);
		set_plug_status(lv1s, static_cast<u32>(thread_id), static_cast<u32>(plug), found->second.raised);
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 17:
	{
		// lv1_disconnect_irq_plug_ext(ppe_id, thread_id, plug) (lv1 4.93 0x2e9a74 -> 0x2e0b78 -> 0x2e07c0): takes the
		// outlet off a plug of the thread and clears the plug's status; the outlet keeps its state. After the
		// logical PU and thread checks, a plug above 255 is NO_ENTRY (0x2e9d28) and a plug with no outlet
		// WRONG_STATE (0x96095a04, 0x2e9d80), both for the third argument.
		const u64 ppe_id = in[3];
		const u64 thread_id = in[4];
		const u64 plug = in[5];
		lv1.notice("lv1_disconnect_irq_plug_ext(ppe_id=0x%x, thread_id=%u, plug=%u)", ppe_id, thread_id, plug);

		std::lock_guard lock(lv1s.mutex);

		if (const u64 status = check_ppe_thread(lv1s, ppe_id, thread_id))
		{
			gpr[3] = status;
			return;
		}

		if (plug > 255)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 4);
			return;
		}

		auto& plug_outlets = lv1s.irq[thread_id].plug_outlets;
		const auto connected = plug_outlets.find(static_cast<u32>(plug));

		if (connected == plug_outlets.end())
		{
			gpr[3] = lv1_status(LV1_WRONG_STATE, 4);
			return;
		}

		auto& outlet = lv1s.outlets.at(connected->second);
		outlet.hw_thread = umax;
		plug_outlets.erase(connected);
		set_plug_status(lv1s, static_cast<u32>(thread_id), static_cast<u32>(plug), false);
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 31:
	{
		// lv1_did_update_interrupt_mask(ppe_id, thread_id) (lv1 4.93 0x2e9354): the partition changed a thread's
		// mask in its state bitmap (lv2 4.93 0x7fec, 0x807c, 0x8e54 after writing the mask words). After the logical
		// PU and thread checks (NO_ENTRY for the first or second argument), the calling thread itself needs nothing
		// (0x2e9608..0x2e9628): lv1 reads the mask from the bitmap whenever it looks for an interrupt. For another
		// thread lv1 takes the thread's lock, looks again (0x2c6aec) and signals the hardware thread (0x2c30a4,
		// 0x2c2d24). The model's condition is computed, not latched, so both come to looking again.
		const u64 ppe_id = in[3];
		const u64 thread_id = in[4];
		lv1.trace("lv1_did_update_interrupt_mask(ppe_id=0x%x, thread_id=%u)", ppe_id, thread_id);

		std::lock_guard lock(lv1s.mutex);

		if (const u64 status = check_ppe_thread(lv1s, ppe_id, thread_id))
		{
			gpr[3] = status;
			return;
		}

		update_external_line(lv1s, static_cast<u32>(thread_id));
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 30:
	{
		// lv1_end_of_interrupt_ext(ppe_id, thread_id, plug) (lv1 4.93 0x2e9710 -> 0x2e0b64 -> 0x2dfea8):
		// end_of_interrupt for a thread the call names. After the logical PU and thread checks, a plug above 255 is
		// NO_ENTRY (0x2e99c4); a plug with no outlet and one whose outlet is not raised are both WRONG_STATE
		// (0x96095a03 and 0x96095a04, 0x2e9a2c), all for the third argument.
		const u64 ppe_id = in[3];
		const u64 thread_id = in[4];
		const u64 plug = in[5];
		lv1.trace("lv1_end_of_interrupt_ext(ppe_id=0x%x, thread_id=%u, plug=%u)", ppe_id, thread_id, plug);

		std::lock_guard lock(lv1s.mutex);

		if (const u64 status = check_ppe_thread(lv1s, ppe_id, thread_id))
		{
			gpr[3] = status;
			return;
		}

		if (plug > 255)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 4);
			return;
		}

		const auto& plug_outlets = lv1s.irq[thread_id].plug_outlets;
		const auto connected = plug_outlets.find(static_cast<u32>(plug));

		if (connected == plug_outlets.end() || !lv1s.outlets.at(connected->second).raised)
		{
			gpr[3] = lv1_status(LV1_WRONG_STATE, 4);
			return;
		}

		auto& outlet = lv1s.outlets.at(connected->second);
		outlet.raised = false;
		set_plug_status(lv1s, static_cast<u32>(thread_id), static_cast<u32>(plug), false);

		if (outlet.event_port ? event_port_still_asked(lv1s, connected->second) : outlet_still_asked(lv1s, connected->second))
		{
			raise_outlet(lv1s, outlet);
		}

		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 0:
	{
		// lv1_allocate_memory(size, page_shift, arg3, flags) -> lpar_addr, 1 (lv1 4.93 0x2df470 -> 0x2dee58): memory
		// for the partition. A size above 1 << 62 is ILLEGAL for the first argument, a page shift outside 12 to 61
		// for the second, a size that is not a multiple of the page ILLEGAL for the first; a third argument above 1
		// is NO_ENTRY for it and flags above 0xf ILLEGAL for the fourth. lv1 then takes the pages one by one from
		// the physical memory pool (0x2c14bc) and gives the region a logical partition address from the
		// partition's allocator (0x2dea14); the second result is always 1 (0x2df280).
		const u64 size = in[3];
		const u64 page_shift = in[4];
		const u64 arg3 = in[5];
		const u64 flags = in[6];
		lv1.notice("lv1_allocate_memory(size=0x%x, page_shift=%u, 0x%x, flags=0x%x)", size, page_shift, arg3, flags);

		if (size > 0x3fffffffffffffff)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 1);
			return;
		}

		if (page_shift - 12 > 0x31)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 2);
			return;
		}

		if (size & ((1ull << page_shift) - 1))
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 1);
			return;
		}

		if (arg3 > 1)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 4);
			return;
		}

		if (flags > 0xf)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 8);
			return;
		}

		// What the third argument and the flags select (flag 8 places the region at address 0 for lparmgr's
		// first allocation) has not been followed for other values than 0
		if (arg3 != 0 || flags != 0 || !size)
		{
			fmt::throw_exception("lv1_allocate_memory(0x%x, %u, 0x%x, 0x%x) is not implemented", size, page_shift, arg3, flags);
		}

		// lv1 keeps no limit per partition here (0x2dee58 checks only the arguments): the pages come one by one
		// from the memory pool of the partition's node (0x2df204, the partition's byte at +152 being clear), a
		// buddy allocator that tries to reclaim pages once before it fails (0x2c14bc).
		// APPROXIMATION (lv1.md, "Approximations"): whether that pool has the pages left depends on everything lv1,
		// its processes and the partition took since the boot, which has not been followed; the allocation
		// succeeds. ps2_emu's memory card cache (0x10fcc, 17 MB) is this memory.
		if (caller.ppu)
		{
			caller.ppu->state += cpu_flag::wait;
		}

		std::unique_lock lock(lv1s.mutex);

		const u32 addr = vm::alloc(static_cast<u32>(size), vm::main, 0x10000);

		if (!addr || size > u32{umax})
		{
			fmt::throw_exception("lv1_allocate_memory(): the emulator has no room for 0x%x bytes", size);
		}

		const u64 lpar_addr = lpar_allocate(lv1s, "lv1_allocate_memory()", size);
		lv1s.memory_regions.emplace(lpar_addr, lv1_state::memory_region{size, addr});
		lock.unlock();
		if (caller.ppu)
		{
			caller.ppu->check_state();
		}


		lv1.notice("lv1_allocate_memory() -> lpar_addr 0x%x", lpar_addr);
		gpr[3] = LV1_SUCCESS;
		gpr[4] = lpar_addr;
		gpr[5] = 1;
		return;
	}
	case 57:
	{
		// lv1_construct_logical_spe(pshift1, pshift2, pshift3, pshift4, pshift5, vas_id, spe_type) -> priv2_addr,
		// problem_addr, local_store_addr, unused, shadow_addr, spe_id (lv1 4.93 0x31ab6c -> 0x31a34c)
		const u64 vas_id = in[8];
		const u64 spe_type = in[9];
		lv1.notice("lv1_construct_logical_spe(pshift=0x%x, 0x%x, 0x%x, 0x%x, 0x%x, vas_id=%u, spe_type=%u)", in[3], in[4], in[5], in[6], in[7], vas_id, spe_type);

		// Each page shift has to be from 12 to 61 (0x31a35c..0x31a3e0) and, past that, one above 48 is
		// RESOURCE_SHORTAGE without naming it (0x31a3e4..0x31a458)
		for (u32 i = 0; i < 5; i++)
		{
			if (in[3 + i] - 12 > 0x31)
			{
				gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 1u << i);
				return;
			}
		}

		for (u32 i = 0; i < 5; i++)
		{
			if (in[3 + i] > 0x30)
			{
				gpr[3] = lv1_status(LV1_RESOURCE_SHORTAGE);
				return;
			}
		}

		std::lock_guard lock(lv1s.mutex);

		// The address space has to be an object of the partition of that type (0x31a46c..0x31a584), whose state
		// word at +0x90 0x2d29e8 then reads under the object's lock; the address spaces lv1_construct_virtual_
		// address_space makes pass it. The partition's initial address space is not such an object (id 0 is the
		// logical PU's).
		if (!lv1s.vases.contains(vas_id))
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 0x20);
			return;
		}

		// Type 0 is built by 0x2fb734, type 1 by 0x31588c and type 2 by 0x3186cc; any other is an illegal
		// seventh argument (0x31a684..0x31a6b4). Only type 0, which ps2_emu.elf asks for, is followed.
		if (spe_type > 2)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 0x40);
			return;
		}

		if (spe_type != 0)
		{
			fmt::throw_exception("lv1_construct_logical_spe(): SPE type %u is not implemented", spe_type);
		}

		// 0x2fb734: the SPE object takes its id first (0x2fb7d8 -> 0x2fa614 -> 0x2cc64c), then lv1 allocates
		// the SPE's window, 512 KB with 4 KB pages (0x2fecdc, the physical SPE is not bound yet), and the shadow
		// registers, 1 << pshift5 bytes with pages of that size (0x2ff4ec). pshift1 to pshift4 are only checked.
		// The three outlets of the SPE's interrupt classes follow (0x2fb8b8..0x2fb948: 0x2ff934 -> 0x2df60c ->
		// 0x2cc64c), and both windows are entered in the partition's memory (0x2fba58, 0x2fba8c).
		const u64 spe_id = allocate_object_id(lv1s);
		const u64 lpar_addr = lpar_allocate(lv1s, "lv1_construct_logical_spe()", 0x80000);
		const u64 shadow_size = 1ull << in[7];
		const u64 shadow_lpar_addr = lpar_allocate(lv1s, "lv1_construct_logical_spe()", shadow_size);

		lv1_state::logical_spe spe{vas_id, lpar_addr, shadow_lpar_addr, {}};

		for (u64& outlet : spe.outlets)
		{
			outlet = allocate_object_id(lv1s);
			lv1s.outlets.emplace(outlet, lv1_outlet{});
		}

		lv1s.logical_spes.emplace(spe_id, spe);
		lv1s.spe_regions.emplace(lpar_addr, lv1_state::spe_region{0x80000, spe_id});
		lv1s.spe_regions.emplace(shadow_lpar_addr, lv1_state::spe_region{shadow_size, spe_id});

		// The local store is at the start of the window, the problem state registers at 0x40000 and the
		// privilege 2 ones at 0x60000 (0x2fbab0..0x2fbadc), as in the SPE's own register space (Cell BE
		// Handbook v1.1 Table 3-1). The fourth output is cleared (0x31a68c).
		lv1.notice("lv1_construct_logical_spe() -> spe_id %u, local store 0x%x, shadow 0x%x, outlets 0x%x, 0x%x, 0x%x", spe_id, lpar_addr, shadow_lpar_addr, spe.outlets[0], spe.outlets[1], spe.outlets[2]);
		gpr[3] = LV1_SUCCESS;
		gpr[4] = lpar_addr + 0x60000;
		gpr[5] = lpar_addr + 0x40000;
		gpr[6] = lpar_addr;
		gpr[7] = 0;
		gpr[8] = shadow_lpar_addr;
		gpr[9] = spe_id;
		return;
	}
	case 207:
	{
		// lv1_enable_logical_spe(spe_id, resource_id) (lv1 4.93 0x2fd394): binds a physical SPE to the logical
		// SPE and starts it. The id has to name a logical SPE of the partition (0x2fd420..0x2fd544), NO_ENTRY
		// for the first argument otherwise.
		const u64 spe_id = in[3];
		const u64 resource_id = in[4];
		lv1.notice("lv1_enable_logical_spe(spe_id=%u, resource_id=%u)", spe_id, resource_id);

		if (caller.ppu)
		{
			caller.ppu->state += cpu_flag::wait;
		}

		std::unique_lock lock(lv1s.mutex);

		const auto found = lv1s.logical_spes.find(spe_id);

		if (found == lv1s.logical_spes.end())
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		// 0x2fbda8: an SPE already enabled (state 1 << 32 | 2 or | 3 at +0xb8) is WRONG_STATE for the first
		// argument
		if (found->second.resource_id != umax)
		{
			gpr[3] = lv1_status(LV1_WRONG_STATE, 1);
			return;
		}

		// The resources are the SPE manager's list (0x3174e8, the manager at 0x373ef0): lv1 fills it at boot
		// with the usable SPEs (0x3b057c) in the ring order 0, 2, 4, 6, 7, 5, 3, 1 (0x329af8) starting after
		// the first system SPE, so the system SPE comes last, with type 2 and the others with type 1
		// (0x3b02f0..0x3b03e8). Usable and system SPEs come from the loader parameter be.0.spu.faultbm and
		// sys.cellos.spu.configure (0x3b05d0..0x3b0730). DERIVED WITH PUBLIC FACTS: the Cell of every PS3
		// has 7 of its 8 SPEs enabled, one of which is kept by the system (psdevwiki "SPE"), and lv1 does have
		// a system SPE, which the isolated SPU modules ps2_emu uses (sv_iso_for_ps2emu) run on, so there are
		// 7 resources and the last one is the system SPE. Resources 0 to 5 do not depend on which physical SPE
		// is disabled.
		constexpr u64 spe_resources = 7;

		if (resource_id >= spe_resources)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 2);
			return;
		}

		if (resource_id == spe_resources - 1)
		{
			// The system SPE needs a privilege of the partition (0x3176e0 -> 0x31d7d8) and is claimed from lv1's
			// own use (0x3173d4); not followed
			fmt::throw_exception("lv1_enable_logical_spe(): the system SPE is not implemented");
		}

		// A resource another logical SPE holds is BUSY for the second argument (0x3175f4..0x3175fc)
		for (const auto& [id, spe] : lv1s.logical_spes)
		{
			if (spe.resource_id == resource_id)
			{
				gpr[3] = lv1_status(LV1_BUSY, 2);
				return;
			}
		}

		// The physical SPE is an SPU of the emulator run as a raw SPU, the raw SPU of the resource's number
		if (resource_id >= std::size(spu_thread::g_raw_spu_id))
		{
			fmt::throw_exception("lv1_enable_logical_spe(): resource %u is past the emulator's raw SPUs", resource_id);
		}

		const u32 index = static_cast<u32>(resource_id);
		const auto spu = idm::make_ptr<named_thread<spu_thread>>(nullptr, index, fmt::format("SPE %u", spe_id), index);
		ensure(vm::get(vm::spu)->falloc(spu->vm_offset(), SPU_LS_SIZE, &spu->shm, vm::block_size_64k));
		spu->map_ls(*spu->shm, spu->ls);
		spu_thread::g_raw_spu_ctr++;
		spu_thread::g_raw_spu_id[index] = idm::last_id();

		// The interrupt masks set so far go to the SPE (0x2ffba4), and its pending interrupts raise the class
		// outlets
		for (u32 cls = 0; cls < 3; cls++)
		{
			spu->int_ctrl[cls].mask = found->second.interrupt_masks[cls];
			spu->int_ctrl[cls].lv1_raise = [spe_id, cls]()
			{
				auto& lv1s = g_fxo->get<lv1_state>();
				std::lock_guard lock(lv1s.mutex);
				raise_outlet(lv1s, lv1s.outlets.at(lv1s.logical_spes.at(spe_id).outlets[cls]));
			};
		}

		spu->lv1_translate = [spe_id](u64 ea, u32 size, bool store, u8* data)
		{
			return spe_translate(spe_id, ea, size, store, data);
		};

		found->second.resource_id = resource_id;
		found->second.spu = spu;
		lock.unlock();

		if (caller.ppu)
		{
			caller.ppu->check_state();
		}

		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 61:
	{
		// lv1_set_spe_interrupt_mask(spe_id, class, mask) (lv1 4.93 0x2fe570 -> 0x2fe340): a class above 2 is an
		// illegal second argument (0x2fe36c) and an id that names no logical SPE of the partition NO_ENTRY for
		// the first (0x2fe498). The mask keeps the bits the class has (0x2fa23c, the table at 0x329a98: class
		// 0 all but bits 3 and 32, the others all) and goes to the class object, which writes it to the SPE's
		// INT_Mask register if a physical SPE is bound and never fails (0x2ffba4).
		const u64 spe_id = in[3];
		const u64 int_class = in[4];
		const u64 mask = in[5];
		lv1.notice("lv1_set_spe_interrupt_mask(spe_id=%u, class=%u, mask=0x%x)", spe_id, int_class, mask);

		if (int_class > 2)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 2);
			return;
		}

		std::lock_guard lock(lv1s.mutex);

		const auto found = lv1s.logical_spes.find(spe_id);

		if (found == lv1s.logical_spes.end())
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		found->second.interrupt_masks[int_class] = mask & (int_class == 0 ? 0xfffffffefffffff7 : umax);

		if (found->second.spu)
		{
			found->second.spu->int_ctrl[int_class].mask = found->second.interrupt_masks[int_class];
		}

		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 66:
	case 67:
	{
		// lv1_clear_spe_interrupt_status(spe_id, class, status, dsisr) (66, lv1 4.93 0x2fe208 -> 0x2fdfc8 -> the SPE
		// object's 0x2fa2b0) and lv1_get_spe_interrupt_status(spe_id, class) -> status (67, 0x2feba4 -> 0x2fe974 ->
		// 0x2fa45c); ps2_emu.elf's interrupt handlers get with 67 and clear what they got with 66 (0x1c4b0,
		// 0x1c518). A class above 2 is ILLEGAL (second argument), an SPE the partition does not hold NO_ENTRY
		// (first). Without a physical SPE the status is 0 and a clear does nothing. Otherwise lv1 reads, or clears,
		// the class's INT_Stat through a mask of its own (0x329a98): class 0 hides bits 3 and 32 from the
		// partition. A clear of class 1 with bit 1 also stores the fourth argument, masked with 0x4e400000, as
		// the SPE's MFC DSISR (0x2fa328), which belongs to the translation faults the model does not have.
		const u64 spe_id = in[3];
		const u64 int_class = in[4];
		lv1.trace("lv1_%s_spe_interrupt_status(spe_id=%u, class=%u, 0x%x, 0x%x)", code == 67 ? "get" : "clear", spe_id, int_class, in[5], in[6]);

		if (int_class > 2)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 2);
			return;
		}

		std::lock_guard lock(lv1s.mutex);

		const auto found = lv1s.logical_spes.find(spe_id);

		if (found == lv1s.logical_spes.end())
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		static constexpr u64 class_masks[3]{0xfffffffefffffff7, umax, umax};

		gpr[3] = LV1_SUCCESS;

		if (code == 67)
		{
			gpr[4] = found->second.spu ? found->second.spu->int_ctrl[int_class].stat & class_masks[int_class] : 0;
			return;
		}

		if (!found->second.spu)
		{
			return;
		}

		if (int_class == 1 && in[5] & 2)
		{
			fmt::throw_exception("lv1_clear_spe_interrupt_status(): a class 1 segment fault of logical SPE %u (MFC DSISR 0x%x) is not implemented", spe_id, in[6]);
		}

		found->second.spu->int_ctrl[int_class].clear(in[5] & class_masks[int_class]);
		return;
	}
	case 15:
	{
		// lv1_put_iopte(ioas_id, ioif_addr, lpar_addr, io_id, flags) (lv1 4.93 0x2d8328 -> 0x2d7e9c, registered at
		// boot): an entry of the I/O page table, so that a device reaches a page of the partition at an address of
		// one of its I/O segments. ps2_emu puts the buffer its SPU2 SPE mixes into (in that SPE's local store)
		// behind the segment the RSX audio block reads, with flags 0xc000000000000800 (spu2_rsx.cc, 0x40834). In
		// lv1's order:
		// - the I/O address space: lv1 has one, 0 (its count at 0x373d70 is 1), NO_ENTRY otherwise (first
		//   argument); the address within the space, 1 << 35 bytes (0x2d945c), ILLEGAL otherwise (second); the
		//   ioid at most 2047, ILLEGAL otherwise (fourth); flag bits 12 to 58 ILLEGAL (fifth);
		// - the ioid the partition's, ACCESS_VIOLATION otherwise (fourth), with three exceptions (0x2d8040..0x2d80a8):
		//   ioid 1, ioid 0 when the loader parameter sys.pci.share is set (0x2d93dc), and any ioid for a partition
		//   with the byte at +152 of its object set. That byte is clear for the PS2 partition: lv1's only stores to
		//   it are the partition's constructor (0x2ccb1c, 0) and the creation of lv1's own system partition at boot
		//   (0x3b0188, 1). Whether sys.pci.share is set has not been determined: ioid 0 stops;
		// - the segment (the address >> 28) the partition's, NO_ENTRY otherwise (second);
		// - then 0x2d6248: the partition address aligned to the segment's page and the offset within the
		//   segment's size, ILLEGAL otherwise (second). With neither of the two top flag bits (the page
		//   protection) set the entry is taken out; otherwise the partition address has to lie in one of the
		//   partition's regions (0x2ce74c, NO_ENTRY otherwise, second) and the entry is written.
		// Failures of lv1's own allocations along the way are not modelled.
		const u64 ioas_id = in[3];
		const u64 ioif_addr = in[4];
		const u64 lpar_addr = in[5];
		const u64 io_id = in[6];
		const u64 flags = in[7];
		lv1.trace("lv1_put_iopte(ioas_id=%u, ioif_addr=0x%x, lpar_addr=0x%x, io_id=%u, flags=0x%x)", ioas_id, ioif_addr, lpar_addr, io_id, flags);

		if (ioas_id != 0)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		if (ioif_addr >> 35)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 2);
			return;
		}

		if (io_id > 2047)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 8);
			return;
		}

		if (flags & 0x07fffffffffff000)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 16);
			return;
		}

		std::lock_guard lock(lv1s.mutex);

		if (io_id != 1 && !lv1s.guest_ioids.contains(io_id))
		{
			if (io_id == 0)
			{
				fmt::throw_exception("lv1_put_iopte(): ioid 0, which lv1 lets through when sys.pci.share is set (not determined)");
			}

			gpr[3] = lv1_status(LV1_ACCESS_VIOLATION, 8);
			return;
		}

		const auto segment = lv1s.guest_io_segments.find(ioif_addr & ~0xfffffffull);

		if (segment == lv1s.guest_io_segments.end())
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 2);
			return;
		}

		const u64 page = 1ull << segment->second.page_shift;

		if (lpar_addr & (page - 1) || (ioif_addr & 0xfffffff) >= segment->second.size)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 2);
			return;
		}

		// The entry, kept by 4 KB pages for the audio block's DMA (lv1_io_read)
		const u64 ioif_page = ioif_addr & ~(page - 1);

		if (!(flags >> 62))
		{
			for (u64 i = 0; i < page; i += 0x1000)
			{
				lv1s.iopte.erase(ioif_page + i);
			}

			gpr[3] = LV1_SUCCESS;
			return;
		}

		if (!lpar_page_owned(lv1s, lpar_addr, 1))
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 2);
			return;
		}

		for (u64 i = 0; i < page; i += 0x1000)
		{
			lv1s.iopte[ioif_page + i] = {lpar_addr + i, io_id};
		}

		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 188:
	case 190:
	{
		// lv1_net_stop_tx_dma(bus_id, dev_id, 0) (lv1 4.93 0x307030) and lv1_net_stop_rx_dma(bus_id, dev_id, 0)
		// (0x3085c8), which ps2_emu makes while it takes itself down: a bus above 4 is ILLEGAL for the first
		// argument, a bus other than 1 NO_ENTRY for it, a device other than 0 NO_ENTRY for the second, and the
		// device has to be in state 2 (opened, WRONG_STATE without an argument, 0x307114, 0x3086ac). Then the
		// transmit side (0x24386c) forgets the chain it was given (+40 of its descriptor) and the receive side
		// (0x24265c) clears the enable bits of the DMA registers; both answer 0. The model's device starts no DMA
		// (187 and 189 are not followed), so there is nothing to stop.
		const u64 bus_id = in[3];
		const u64 dev_id = in[4];
		lv1.notice("lv1_net_stop_%s_dma(bus_id=%u, dev_id=%u, 0x%x)", code == 188 ? "tx" : "rx", bus_id, dev_id, in[5]);

		if (bus_id > 4)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 1);
			return;
		}

		if (bus_id != 1)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		if (dev_id != 0)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 2);
			return;
		}

		std::lock_guard lock(lv1s.mutex);
		gpr[3] = lv1s.open_devices.contains({1, 0}) ? LV1_SUCCESS : lv1_status(LV1_WRONG_STATE);
		return;
	}
	case 185:
	case 186:
	case 187:
	case 189:
	case 195:
	case 196:
	{
		// The Gigabit Ethernet device's multicast addresses (185, 186), transmit DMA (187) and receive DMA (189),
		// Linux's lv1_net_* calls, and two more of that family Linux does not name (195, 196); lv1 4.93
		// 0x307238, 0x3076dc, 0x307498, 0x3087cc, 0x307b48, 0x30793c. The device's traffic is not modelled.
		// ps2_emu does not make these calls with the link down (the model's cable is unplugged,
		// lv1_net_control 2).
		fmt::throw_exception("lv1 net call %u(0x%x, 0x%x, 0x%x, 0x%x, 0x%x): not implemented", code, in[3], in[4], in[5], in[6], in[7]);
	}
	case 117:
	{
		// lv1_release_io_segment(ioas_id, ioif_addr) (lv1 4.93 0x2d8ff4 -> 0x2d890c, registered at boot): gives
		// back a segment of lv1_allocate_io_segment. In lv1's order: the space 0, NO_ENTRY otherwise (first
		// argument, 0x2d8f38); the address below 1 << 35, ILLEGAL otherwise (second, 0x2d8f4c); the address the
		// start of a segment of the space, NO_ENTRY otherwise (second, 0x2d8974..0x2d8a48); the segment the
		// partition's, ACCESS_VIOLATION otherwise (second, 0x2d8a64). lv1 then flushes the segment's entries of
		// the I/O page table (0x2d5d78), takes the segment out of the segment table (0x2d8b04) and frees its
		// number (0x2d8c84..0x2d8d6c, 0x2ca4cc), which lv1_allocate_io_segment hands out again.
		// The segment's byte at +432, set while a release of it is under way (0x2d5de4, NO_ENTRY for a second
		// one), and the failures of lv1's own lookups are not modelled: the model's release happens at once.
		const u64 ioas_id = in[3];
		const u64 ioif_addr = in[4];
		lv1.notice("lv1_release_io_segment(ioas_id=%u, ioif_addr=0x%x)", ioas_id, ioif_addr);

		if (ioas_id != 0)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		if (ioif_addr >> 35)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 2);
			return;
		}

		std::lock_guard lock(lv1s.mutex);

		if (ioif_addr & 0xfffffff || !lv1s.io_segments.contains(ioif_addr >> 28))
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 2);
			return;
		}

		const auto segment = lv1s.guest_io_segments.find(ioif_addr);

		if (segment == lv1s.guest_io_segments.end())
		{
			// lv1's own segments and the device windows' (see allocate_device_dma_region): whose they are in
			// lv1 has not been followed
			fmt::throw_exception("lv1_release_io_segment(): segment 0x%x is not one the partition allocated; its owner in lv1 has not been determined", ioif_addr);
		}

		lv1s.iopte.erase(lv1s.iopte.lower_bound(ioif_addr), lv1s.iopte.lower_bound(ioif_addr + (1ull << 28)));
		lv1s.guest_io_segments.erase(segment);
		lv1s.io_segments.erase(ioif_addr >> 28);

		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 119:
	{
		// lv1_release_ioid(ioas_id, ioid) (lv1 4.93 0x2d88d4 -> 0x2d8370, registered at boot): gives back an
		// ioid of lv1_allocate_ioid. ps2_emu does when it shuts the RSX down (0x45ae4). In lv1's order: the space
		// 0, NO_ENTRY otherwise (first argument, 0x2d8854); the ioid at most 2047, NO_ENTRY otherwise (second,
		// 0x2d83b0); ioid 1, and ioid 0 while the loader parameter sys.pci.share is set (0x373d60), BUSY (second,
		// 0x2d8400..0x2d841c, 0x2d8704); the ioid one the partition holds (the owner at +48 of its object),
		// NO_ENTRY otherwise (second, 0x2d8420..0x2d843c). lv1 then takes the ioid out of the space's table
		// (0x2d859c..0x2d8660), clears every entry of the I/O page table that carries it, in every segment of
		// the space (0x2d6dbc, the ioid being bits 53..63 of an entry), and frees the object, whose destructor
		// frees the number (0x2da8e4 -> 0x2ca4cc), which lv1_allocate_ioid hands out again.
		// The object's byte at +88, set while a release of it is under way (0x2d8580..0x2d8598, NO_ENTRY for a
		// second one), and the failure of lv1's own allocation (0x2d7790, RESOURCE_SHORTAGE) are not modelled:
		// the model's release happens at once.
		const u64 ioas_id = in[3];
		const u64 ioid = in[4];
		lv1.notice("lv1_release_ioid(ioas_id=%u, ioid=%u)", ioas_id, ioid);

		if (ioas_id != 0)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		if (ioid > 2047)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 2);
			return;
		}

		if (ioid == 1)
		{
			gpr[3] = lv1_status(LV1_BUSY, 2);
			return;
		}

		if (ioid == 0)
		{
			// BUSY while sys.pci.share is set, otherwise the checks of ioid 0's object
			fmt::throw_exception("lv1_release_ioid(): ioid 0 depends on the loader parameter sys.pci.share, which has not been determined");
		}

		std::lock_guard lock(lv1s.mutex);

		// The ioids of lv1's south bridge devices belong to the partition that was current when lv1 made the
		// devices, before the guest's (0x22de08 -> 0x2d7d54 -> 0x2d7978, the owner from [r13 - 26600])
		if (!lv1s.guest_ioids.contains(ioid))
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 2);
			return;
		}

		std::erase_if(lv1s.iopte, [&](const auto& entry) { return entry.second.ioid == ioid; });

		lv1s.guest_ioids.erase(ioid);
		lv1s.ioids.erase(ioid);

		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 202:
	{
		// lv1_deconfigure_virtual_uart_irq() (lv1 4.93 0x2f2f64 -> 0x2f1acc): WRONG_STATE, naming no argument,
		// without an outlet (0x2f1b34..0x2f1b40, 0x2f3094). Otherwise lv1 takes the outlet's listeners off it,
		// takes the outlet out of the partition's table (0x2f1ba0..0x2f1c44), points its bitmap stores back at
		// its own object (0x2f1c48) and lets the outlet go (0x2f1c6c). The last reference gone, the outlet's
		// destructor (vtable 0x347f10, 0x2e0568 -> 0x2e01fc) disconnects it from its plug and clears the plug's
		// status (0x2c3794). lv1's copy of the bitmap and its count stay.
		lv1.notice("lv1_deconfigure_virtual_uart_irq()");

		std::lock_guard lock(lv1s.mutex);

		if (lv1s.vuart_irq_outlet == umax)
		{
			gpr[3] = lv1_status(LV1_WRONG_STATE);
			return;
		}

		const auto& outlet = lv1s.outlets.at(lv1s.vuart_irq_outlet);

		if (outlet.hw_thread != umax)
		{
			lv1s.irq[outlet.hw_thread].plug_outlets.erase(outlet.plug);
			set_plug_status(lv1s, outlet.hw_thread, outlet.plug, false);
		}

		lv1s.outlets.erase(lv1s.vuart_irq_outlet);
		lv1s.vuart_irq_outlet = umax;
		lv1s.vuart_irq_bitmap = 0;

		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 54:
	{
		// lv1_destruct_logical_spe(spe_id) (lv1 4.93 0x2fd878): the id has to name an object of the partition of the
		// logical SPE type (0x2fd684: the object table, type 0x3000000000000000 at +48), NO_ENTRY for the first
		// argument otherwise. Then the object's destruction (0x2f999c with 0x2fb018): the SPE's bindings let go (the
		// list at +88, each through its own method), its class's destructor (+40 of its vtable) releases the physical
		// SPE, its windows and the outlets of its interrupt classes. ps2_emu destroys its SPEs while it takes itself
		// down, after it stopped them (SPU_RunCntl 0) and suspended their MFCs (MFC_CNTL).
		const u64 spe_id = in[3];
		lv1.notice("lv1_destruct_logical_spe(spe_id=%u)", spe_id);

		if (caller.ppu)
		{
			caller.ppu->state += cpu_flag::wait;
		}

		std::unique_lock lock(lv1s.mutex);
		const auto found = lv1s.logical_spes.find(spe_id);

		if (found == lv1s.logical_spes.end())
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		const auto spu = std::exchange(found->second.spu, {});

		for (const u64 outlet : found->second.outlets)
		{
			lv1s.outlets.erase(outlet);
			lv1s.object_ids.erase(outlet);
		}

		lv1s.spe_regions.erase(found->second.lpar_addr);
		lv1s.spe_regions.erase(found->second.shadow_lpar_addr);
		lv1s.lpar_addresses.erase(found->second.lpar_addr);
		lv1s.lpar_addresses.erase(found->second.shadow_lpar_addr);
		lv1s.logical_spes.erase(found);
		lv1s.object_ids.erase(spe_id);
		lock.unlock();

		// The physical SPE is the emulator's raw SPU that lv1_enable_logical_spe started: it stops here and runs no
		// more. The emulator frees its local store and its id with the partition (the run's Kill): freed here, as
		// RPCS3's lv2 frees a raw SPU, the teardown of the partition that follows fails.
		if (spu)
		{
			*spu = thread_state::aborting;
			(*spu)();
		}

		if (caller.ppu)
		{
			caller.ppu->check_state();
		}

		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 171:
	{
		// lv1_close_device(bus_id, dev_id) (lv1 4.93 0x306eec -> 0x2373b0): a bus above 4 is an illegal first
		// argument; the bus and the device are found as for the other device calls (0x2363e0, 0x236594: NO_ENTRY).
		// On bus 1, device 0 (the Gigabit Ethernet) first has its traffic stopped (0x23e240) and devices 1 and 2 (the
		// USB controllers, 0x23d0f8) the I/O windows the partition's DMA regions programmed cleared (0x23d830 ->
		// 0x23d3a8); then the device's own close method runs (+32 of its vtable). For the south bridge's devices
		// (0x2294d4, vtables 0x35c5d8 and 0x35c878) and the storage devices (0x253fa0, vtable 0x35d9b8) it is the
		// same: a device the partition does not hold is WRONG_STATE (0x229580; 0x25477c through +48), the
		// partition's outstanding requests are cancelled (storage, +232 -> 0x256130) and its holder entry removed
		// (+240 -> 0x256750), and the partition's DMA and MMIO regions on the device are released (0x226a58,
		// 0x2260dc, which walk the device's lists).
		const u64 bus_id = in[3];
		const u64 dev_id = in[4];
		lv1.notice("lv1_close_device(bus_id=%u, dev_id=%u)", bus_id, dev_id);

		std::lock_guard lock(lv1s.mutex);

		if (const u64 status = check_sb_device(lv1s, "lv1_close_device", bus_id, dev_id, false))
		{
			gpr[3] = status;
			return;
		}

		if (!lv1s.open_devices.contains({bus_id, dev_id}))
		{
			gpr[3] = lv1_status(LV1_WRONG_STATE);
			return;
		}

		if (bus_id == 4)
		{
			// The model's storage requests run one at a time per device and are not cancelled midway; a close with
			// one running or queued has not been followed
			if (dev_id < lv1s.storage_running.size() && (lv1s.storage_running[dev_id] || !lv1s.storage_queued[dev_id].empty()))
			{
				fmt::throw_exception("lv1_close_device(): storage device %u closed with a request in progress (0x256130) has not been followed", dev_id);
			}

			lv1s.storage_requests.erase(dev_id);
			lv1s.storage_open_flags.erase(dev_id);
			lv1s.storage_events.erase(dev_id);

			if (dev_id == umax)
			{
				lv1s.storage_session.reset();
			}
		}

		std::erase_if(lv1s.dma_regions, [&](const auto& region)
		{
			return std::get<0>(region.first) == bus_id && std::get<1>(region.first) == dev_id;
		});

		std::erase_if(lv1s.io_regions, [&](const auto& region)
		{
			if (region.second.bus_id != bus_id || region.second.dev_id != dev_id)
			{
				return false;
			}

			lv1s.lpar_addresses.erase(region.first);
			return true;
		});

		lv1s.open_devices.erase({bus_id, dev_id});
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 173:
	{
		// lv1_unmap_device_mmio_region(bus_id, dev_id, lpar_addr) (lv1 4.93 0x306c10 -> 0x237168): a bus above 4 is
		// an illegal first argument; the bus and the device as for the other device calls (0x2363e0, 0x236594); the
		// Gigabit Ethernet device, which has no MMIO regions, an illegal third (0x237238); then the device's regions
		// (0x228ac4: its eight slots, 0x225b14) are searched for one the partition mapped at lpar_addr, NO_ENTRY
		// when there is none, and that one is taken out of the partition (0x22996c).
		const u64 bus_id = in[3];
		const u64 dev_id = in[4];
		const u64 lpar_addr = in[5];
		lv1.notice("lv1_unmap_device_mmio_region(bus_id=%u, dev_id=%u, lpar_addr=0x%x)", bus_id, dev_id, lpar_addr);

		if (bus_id > 4)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 1);
			return;
		}

		std::lock_guard lock(lv1s.mutex);

		if (const u64 status = check_sb_device(lv1s, "lv1_unmap_device_mmio_region", bus_id, dev_id, false))
		{
			gpr[3] = status;
			return;
		}

		if (bus_id == 1 && dev_id == 0)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 4);
			return;
		}

		const auto region = lv1s.io_regions.find(lpar_addr);

		if (region == lv1s.io_regions.end() || region->second.bus_id != bus_id || region->second.dev_id != dev_id)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY);
			return;
		}

		lv1s.io_regions.erase(region);
		lv1s.lpar_addresses.erase(lpar_addr);
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 211:
	{
		// lv1_gpu_close() (lv1 4.93 0x20d4b4 -> 0x20c374). With lv1's flag 0x363f08 clear (see lv1_gpu_device_map):
		// with sys.lv1.rsxenable at most 1, NO_ENTRY (as for lv1_gpu_open); with nobody owning the RSX (0x35b4c4 at
		// 0xff) success; owned by another partition, ILLEGAL; otherwise the device object is torn down with what
		// it put into the partition (0x20bbc0, 0x2c1574) and the RSX is free again.
		lv1.notice("lv1_gpu_close()");

		std::lock_guard lock(lv1s.mutex);

		if (lv1s.gpu_opened)
		{
			for (const auto& [addr, region] : lv1s.gpu_regions)
			{
				lv1s.lpar_addresses.erase(addr);
			}

			lv1s.gpu_regions.clear();
			lv1s.gpu_local_units.clear();
			lv1s.gpu_memory_slots = {};
			lv1s.gpu_context_allocated = false;
			lv1s.gpu_opened = false;
		}

		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 213:
	{
		// lv1_gpu_device_unmap(dev_id) (lv1 4.93 0x20d774). With lv1's flag 0x363f08 clear the ids are not
		// restricted: the calling partition's RSX device (ILLEGAL without one), then 0x20b3ec: an id above 15 is
		// ILLEGAL, device 1 goes to its own object (+256, 0x21f4bc), and for the others the mapping
		// kept for the id (+72 + id * 8) is taken out of the partition (0x2dd3d8), NO_ENTRY when there was none.
		const u64 gpu_dev_id = in[3];
		lv1.notice("lv1_gpu_device_unmap(dev_id=%u)", gpu_dev_id);

		std::lock_guard lock(lv1s.mutex);

		if (!lv1s.gpu_opened || gpu_dev_id > 15)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
			return;
		}

		// Device 1's own object (0x21f4bc) holds its mapping at +32: none is NO_ENTRY, otherwise it is taken out of
		// the partition (0x2dd3d8) as for the others. lv1_gpu_device_map does not map device 1 in the model, so the
		// search below finds none for it.
		for (auto it = lv1s.gpu_regions.begin(); it != lv1s.gpu_regions.end(); ++it)
		{
			if (it->second.gpu_dev_id == gpu_dev_id)
			{
				lv1s.lpar_addresses.erase(it->first);
				lv1s.gpu_regions.erase(it);
				gpr[3] = LV1_SUCCESS;
				return;
			}
		}

		gpr[3] = lv1_status(LV1_NO_ENTRY);
		return;
	}
	case 216:
	{
		// lv1_gpu_memory_free(memory_handle) (lv1 4.93 0x20f174). With lv1's flag 0x363f08 clear: the memory object
		// the handle names (0x211608), ILLEGAL without one; BUSY while one of the 16 contexts uses it (0x2134e4,
		// the context's +16); otherwise its blocks go back to the bitmaps and its tiles are cleared (0x2126b0).
		const u64 memory_handle = in[3];
		lv1.notice("lv1_gpu_memory_free(memory_handle=0x%x)", memory_handle);

		std::lock_guard lock(lv1s.mutex);

		if (!lv1s.gpu_opened || memory_handle != (0 ^ 0x5a5a5a5a) || !lv1s.gpu_memory_slots[0])
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
			return;
		}

		if (lv1s.gpu_context_allocated)
		{
			gpr[3] = lv1_status(LV1_BUSY);
			return;
		}

		std::fill(lv1s.gpu_local_units.begin(), lv1s.gpu_local_units.end(), false);
		lv1s.gpu_memory_slots[0] = false;
		lv1s.gpu_memory_size = 0;
		lv1s.gpu_memory_tiles = 0;
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 218:
	{
		// lv1_gpu_context_free(context_handle) (lv1 4.93 0x20fd78). With lv1's flag 0x363f08 clear: the context the
		// handle names among the device's three (0x212c70), ILLEGAL for the first argument otherwise; then the
		// context is torn down (0x215c80) and its slot emptied.
		const u64 context_handle = in[3];
		lv1.notice("lv1_gpu_context_free(context_handle=0x%x)", context_handle);

		std::lock_guard lock(lv1s.mutex);

		if (!lv1s.gpu_context_allocated || context_handle != (0 ^ 0x55555555))
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 1);
			return;
		}

		lv1s.gpu_context_allocated = false;
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 73:
	{
		// lv1_set_interrupt_mask(0, mask0, mask1, mask2, mask3) (lv1 4.93 0x2eaa28, 0x2c356c): the 256-bit mask of
		// the calling thread's plugs, a set bit enabling the plug (the exit test at 0xfc4 ands it with the
		// status); ps2_emu.elf passes one bank per thread (0x3a74, 0x4fd938 + 0x930). A first argument other than
		// 0 is ILLEGAL (0x2eaac8).
		require_calling_thread(caller, "lv1_set_interrupt_mask");
		if (in[3] != 0)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 1);
			return;
		}

		lv1.notice("lv1_set_interrupt_mask(0, 0x%016x, 0x%016x, 0x%016x, 0x%016x) on PPE thread %u", in[4], in[5], in[6], in[7], hw_thread);

		std::lock_guard lock(lv1s.mutex);
		auto& irq = lv1s.irq[hw_thread];

		// Through the thread's mask pointer (0x2c356c): the bitmap's when the partition gave one
		for (u32 i = 0; i < 4; i++)
		{
			if (irq.bitmap)
			{
				*vm::get_super_ptr<be_t<u64>>(irq.bitmap + 32 + i * 8) = in[4 + i];
			}
			else
			{
				irq.mask[i] = in[4 + i];
			}
		}

		update_external_line(lv1s, hw_thread);
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 78:
	{
		// lv1_get_spe_irq_outlet(spe_id, class) -> outlet (lv1 4.93 0x2fc968 -> 0x2fc738): the outlet lv1 made for
		// the class when it constructed the SPE (0x2fa588). A class above 2 is an illegal second argument
		// (0x2fc738) and an id that names no logical SPE of the partition NO_ENTRY for the first (0x2fc890).
		const u64 spe_id = in[3];
		const u64 int_class = in[4];

		if (int_class > 2)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 2);
			return;
		}

		std::lock_guard lock(lv1s.mutex);

		const auto found = lv1s.logical_spes.find(spe_id);

		if (found == lv1s.logical_spes.end())
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		lv1.notice("lv1_get_spe_irq_outlet(spe_id=%u, class=%u) -> outlet 0x%x", spe_id, int_class, found->second.outlets[int_class]);
		gpr[3] = LV1_SUCCESS;
		gpr[4] = found->second.outlets[int_class];
		return;
	}
	case 91:
	{
		// lv1_read_repository_node(lpar_id, n1, n2, n3, n4) -> v1, v2 (lv1 4.93 0x2e52c4, lookup 0x2e3d20): reads a
		// node of the given partition's repository. lpar 0 names none (0x2e5364), and a node that does not exist
		// is LV1_NO_ENTRY for the four keys (0x2e3e9c).
		const u64 lpar_id = in[3];
		const repo_keys keys{in[4], in[5], in[6], in[7]};

		if (!lpar_id)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		if (lpar_id != 1)
		{
			fmt::throw_exception("lv1_read_repository_node(): the repository of partition %u has not been investigated (%s)", lpar_id, repo_path(keys));
		}

		u64 v1 = 0, v2 = 0;

		switch (pme_repository_read(keys, v1, v2))
		{
		case repo_lookup::found:
		{
			lv1.notice("lv1_read_repository_node(1, %s) -> 0x%x, 0x%x", repo_path(keys), v1, v2);
			gpr[3] = LV1_SUCCESS;
			gpr[4] = v1;
			gpr[5] = v2;
			return;
		}
		case repo_lookup::absent:
		{
			lv1.notice("lv1_read_repository_node(1, %s) -> no entry", repo_path(keys));
			gpr[3] = lv1_status(LV1_NO_ENTRY, 0x1e);
			return;
		}
		case repo_lookup::unknown: break;
		}

		fmt::throw_exception("lv1_read_repository_node(1, %s): node not modelled (keys 0x%x 0x%x 0x%x 0x%x)", repo_path(keys), keys[0], keys[1], keys[2], keys[3]);
	}
	case 95:
	{
		// lv1_read_htab_entries(vas_id, index) (lv1 4.93 0x2ecaf8, reader 0x2d1720): the first doublewords of the
		// four entries from index on, and the low 16 bits of their second doublewords packed into a fifth result,
		// the first entry's in the most significant halfword (so, as Linux notes in htab.c, never the real page
		// number). The four entries have to lie in the table (0x2ecd88..0x2ecda4); index needs no alignment.
		const u64 vas_id = in[3];
		const u64 index = in[4];
		lv1.trace("lv1_read_htab_entries(vas_id=%u, index=0x%x)", vas_id, index);

		std::lock_guard lock(lv1s.mutex);
		const auto vas = find_vas(lv1s, vas_id);

		if (!vas)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		const u64 entries = vas->htab.size() / 2;

		if (entries < index + 4)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 2);
			return;
		}

		// For the largest indices index + 4 wraps, the comparison passes and lv1 reads past its table, which
		// cannot be reproduced
		if (index > entries - 4)
		{
			fmt::throw_exception("lv1_read_htab_entries(): index 0x%x makes lv1 read past its table", index);
		}

		u64 low_halfwords = 0;

		for (u32 i = 0; i < 4; i++)
		{
			gpr[4 + i] = vas->htab[(index + i) * 2];
			low_halfwords = low_halfwords << 16 | (vas->htab[(index + i) * 2 + 1] & 0xffff);
		}

		gpr[8] = low_halfwords;
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 105:
	{
		// Undocumented; 105 to 112, 124 to 126, 135, 136 and 231 are the debug card's calls (lv1 4.93 0x312714
		// for 105). The first of them to run reads the repository node sys.dbgcard.dgbe: when it does not
		// change the default of 6, as on a retail console, which has no such node (psdevwiki's 3.41 retail
		// repository), all of them return status 0 from then on and do nothing (0x312784..0x312808).
		// ps2_emu.elf calls 105 first of all at 0x3c24 with (1, 0, 0, 0x1000, 0x1000, 0, 0).
		lv1.notice("lv1_undocumented_function_105(0x%x, 0x%x, 0x%x, 0x%x, 0x%x, 0x%x, 0x%x)", in[3], in[4], in[5], in[6], in[7], in[8], in[9]);
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 107:
	{
		// Undocumented; a debug card call like 105 (lv1 4.93 0x312ee4), so on a retail console it returns 0
		// and does nothing. ps2_emu.elf 0x3c64..0x3c80 passes 1, a length and up to 32 bytes of text in r5-r8
		// (its build tag "ps2ver:..."), which is kept in the log here.
		const be_t<u64> words[4]{in[5], in[6], in[7], in[8]};
		const std::string_view text(reinterpret_cast<const char*>(words), std::min<u64>(in[4], sizeof(words)));
		lv1.notice("lv1_undocumented_function_107(0x%x, 0x%x): \"%s\"", in[3], in[4], text);
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 106:
	{
		// Undocumented; a debug card call like 105 (lv1 4.93 0x312fdc), so on a retail console it returns 0
		// and does nothing (0x313068..0x31307c). ps2_emu.elf calls it with 1 on its way out (0x3f80).
		lv1.notice("lv1_undocumented_function_106(0x%x)", in[3]);
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 109:
	{
		// Undocumented; a debug card call like 105 (lv1 4.93 0x31327c), so on a retail console it returns 0
		// and does nothing. ps2_emu.elf calls it after 107, at 0x3c88, with the argument 1.
		lv1.notice("lv1_undocumented_function_109(0x%x)", in[3]);
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 120:
	{
		// lv1_construct_io_irq_outlet(interrupt_id) -> outlet (lv1 4.93 0x2c0604): an outlet the south bridge
		// interrupt raises, connected to it in the interrupt controller (0x2c0394). Interrupt ids above 0x3f are
		// NO_ENTRY and an interrupt that already has an outlet is BUSY, both for the first argument
		// (0x2c092c, 0x2c0940). The ids come from the repository (bus1.devN.intrM, second value).
		const u64 interrupt_id = in[3];
		lv1.notice("lv1_construct_io_irq_outlet(interrupt_id=0x%x)", interrupt_id);

		if (interrupt_id > 0x3f)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		std::lock_guard lock(lv1s.mutex);

		if (lv1s.io_irq_outlets.contains(interrupt_id))
		{
			gpr[3] = lv1_status(LV1_BUSY, 1);
			return;
		}

		const u64 outlet = allocate_object_id(lv1s);
		lv1s.outlets.emplace(outlet, lv1_outlet{});
		lv1s.io_irq_outlets.emplace(interrupt_id, outlet);

		lv1.notice("lv1_construct_io_irq_outlet() -> outlet 0x%x", outlet);
		gpr[3] = LV1_SUCCESS;
		gpr[4] = outlet;
		return;
	}
	case 162:
	{
		// lv1_read_virtual_uart(port, lpar_addr, bytes) -> bytes_read (lv1 4.93 0x2f429c): the checks of
		// lv1_write_virtual_uart (NO_ENTRY for the port, NO_ENTRY and TYPE_MISMATCH for the buffer); lv1 copies
		// what the port's buffer holds, up to the size asked (0x2f44f4 -> 0x2f06c0), and the port's state
		// changes.
		const u64 port = in[3];
		const u64 addr = in[4];
		const u64 bytes = in[5];

		if (port > 0xff)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		std::lock_guard lock(lv1s.mutex);

		const auto found = lv1s.vuart_ports.find(port);

		if (found == lv1s.vuart_ports.end())
		{
			fmt::throw_exception("lv1_read_virtual_uart(): whether the partition has port %u has not been determined", port);
		}

		if (addr >= 1ull << 62 || !lpar_page_owned(lv1s, addr, 1))
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 2);
			return;
		}

		const auto buffer = partition_memory(lv1s, addr, bytes);

		if (!buffer)
		{
			gpr[3] = lv1_status(LV1_TYPE_MISMATCH, 2);
			return;
		}

		auto& rx = found->second.rx;
		const u64 count = std::min<u64>(bytes, rx.size());
		std::copy_n(rx.begin(), count, vm::_ptr<u8>(*buffer));
		rx.erase(rx.begin(), rx.begin() + count);

		vuart_update_interrupt(lv1s, port);
		gpr[3] = LV1_SUCCESS;
		gpr[4] = count;
		return;
	}
	case 163:
	{
		// lv1_write_virtual_uart(port, lpar_addr, bytes) -> bytes_written (lv1 4.93 0x2f2af4)
		const u64 port = in[3];
		const u64 addr = in[4];
		const u64 bytes = in[5];

		if (port > 0xff)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		std::lock_guard lock(lv1s.mutex);

		if (!lv1s.vuart_ports.contains(port))
		{
			fmt::throw_exception("lv1_write_virtual_uart(): whether the partition has port %u has not been determined", port);
		}

		// The buffer has to be in the partition's memory (NO_ENTRY for the second argument, 0x2f2c90) and in
		// one region of ordinary memory (TYPE_MISMATCH for the second, 0x2f2c9c..0x2f2cc0): its memory from
		// address 0 or a region lv1_allocate_memory gave
		if (addr >= 1ull << 62 || !lpar_page_owned(lv1s, addr, 1))
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 2);
			return;
		}

		const auto buffer = partition_memory(lv1s, addr, bytes);

		if (!buffer)
		{
			gpr[3] = lv1_status(LV1_TYPE_MISMATCH, 2);
			return;
		}

		// lv1 copies the bytes into the peer's receive buffer as far as they fit (0x2f2d40..0x2f2df0) and
		// returns how many it took. The peer of port 2 is lparmgr, whose loop reads the port as messages
		// arrive: first the 16-byte header, then the payload, at most 0x800 bytes of it (0x8001b014), so the
		// write takes all the bytes, one of the outcomes the real console can give (ps2_emu writes again what
		// was not taken, 0x1e3c8..0x1e3dc).
		if (port == 0)
		{
			// lparmgr reads the packets one after the other: the 4-byte header, then its size field's bytes
			// (0x8000887c..0x80008890)
			auto& pending = lv1s.avset_pending;
			const u8* data = vm::_ptr<const u8>(*buffer);
			pending.insert(pending.end(), data, data + bytes);

			while (pending.size() >= 4)
			{
				const u32 total = 4 + read_from_ptr<be_t<u16>>(pending, 2);

				if (pending.size() < total)
				{
					break;
				}

				avset_receive(lv1s, std::span<const u8>(pending.data(), total));
				pending.erase(pending.begin(), pending.begin() + total);
			}

			gpr[3] = LV1_SUCCESS;
			gpr[4] = bytes;
			return;
		}

		if (port == 10)
		{
			// The dispatcher reads a request as its header, then the request size it gives
			auto& pending = lv1s.dispatcher_pending;
			const u8* data = vm::_ptr<const u8>(*buffer);
			pending.insert(pending.end(), data, data + bytes);

			while (pending.size() >= 16)
			{
				const u32 total = 16 + std::min<u32>(read_from_ptr<be_t<u32>>(pending, 8), 0x1000);

				if (pending.size() < total)
				{
					break;
				}

				dispatcher_receive(lv1s, std::span<const u8>(pending.data(), total));
				pending.erase(pending.begin(), pending.begin() + total);
			}

			gpr[3] = LV1_SUCCESS;
			gpr[4] = bytes;
			return;
		}

		if (port != 2)
		{
			std::string text;

			for (u64 i = 0; i < std::min<u64>(bytes, 0x40); i++)
			{
				fmt::append(text, "%02x", vm::read8(static_cast<u32>(*buffer + i)));
			}

			fmt::throw_exception("lv1_write_virtual_uart(): the peer of port %u is not implemented (0x%x bytes: %s)", port, bytes, text);
		}

		auto& pending = lv1s.sysmgr_pending;
		const u8* data = vm::_ptr<const u8>(*buffer);
		pending.insert(pending.end(), data, data + bytes);

		while (pending.size() >= 16)
		{
			const u32 payload_size = std::min<u32>(read_from_ptr<be_t<u32>>(pending, 4), 0x800);

			if (pending.size() < 16 + payload_size)
			{
				break;
			}

			sysmgr_receive(lv1s, std::span<const u8>(pending.data(), 16), std::span<const u8>(pending.data() + 16, payload_size));
			pending.erase(pending.begin(), pending.begin() + 16 + payload_size);
		}

		gpr[3] = LV1_SUCCESS;
		gpr[4] = bytes;
		return;
	}
	case 164:
	{
		// lv1_set_virtual_uart_param(port, param, value) (lv1 4.93 0x2f4100 -> 0x2f3c0c): the port checks of
		// lv1_get_virtual_uart_param; only the transmit trigger (0, +0x88 of the port), the receive trigger (1,
		// +0x90) and the interrupt mask (2, +0x98) can be set, any other parameter is NO_ENTRY for the second
		// argument (0x2f3df8), and the mask has 3 bits, ILLEGAL for the third argument otherwise (0x2f3f40).
		// The port's listeners are told afterwards (0x2f3d70..0x2f3dc4), which is where its interrupt would be
		// raised; the partition has not made the port interrupt yet.
		const u64 port = in[3];
		const u64 param = in[4];
		const u64 value = in[5];
		lv1.notice("lv1_set_virtual_uart_param(port=%u, param=%u, value=0x%x)", port, param, value);

		if (port > 0xff)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		std::lock_guard lock(lv1s.mutex);

		const auto found = lv1s.vuart_ports.find(port);

		if (found == lv1s.vuart_ports.end())
		{
			fmt::throw_exception("lv1_set_virtual_uart_param(): whether the partition has port %u has not been determined", port);
		}

		switch (param)
		{
		case 0: found->second.tx_trigger = value; break;
		case 1: found->second.rx_trigger = value; break;
		case 2:
		{
			if (value > 7)
			{
				gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 4);
				return;
			}

			found->second.interrupt_mask = value;
			break;
		}
		default:
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 2);
			return;
		}
		}

		vuart_update_interrupt(lv1s, port);
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 165:
	{
		// lv1_get_virtual_uart_param(port, param) -> value (lv1 4.93 0x2f3a68 -> 0x2f34e0): a port above 255 or
		// one the partition does not have is NO_ENTRY for the first argument (0x2f34e0, 0x2f35bc) and a
		// parameter above 7 NO_ENTRY for the second (0x2f35c4). The parameters are, as Linux names them
		// (drivers/ps3/ps3-vuart.c): 0 transmit trigger (+0x88 of the port), 1 receive trigger (+0x90), 2
		// interrupt mask (+0x98), 3 receive buffer size (+0x70), 4 bytes received (+0x78), 5 and 6 the peer's
		// receive buffer size and bytes (+0x48 -> +0x70, +0x78), 7 interrupt status (0x2f0cc4).
		const u64 port = in[3];
		const u64 param = in[4];

		std::lock_guard lock(lv1s.mutex);

		if (port > 0xff)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		const auto found = lv1s.vuart_ports.find(port);

		if (found == lv1s.vuart_ports.end())
		{
			fmt::throw_exception("lv1_get_virtual_uart_param(): whether the partition has port %u has not been determined", port);
		}

		if (param > 7)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 2);
			return;
		}

		const auto& vp = found->second;
		const std::optional<u64> value =
			param == 0 ? std::optional<u64>{vp.tx_trigger} :
			param == 1 ? std::optional<u64>{vp.rx_trigger} :
			param == 2 ? std::optional<u64>{vp.interrupt_mask} :
			param == 3 ? std::optional<u64>{vp.rx_buffer_size} :
			param == 4 ? std::optional<u64>{vp.rx.size()} :
			param == 5 ? vp.peer_rx_buffer_size :
			param == 6 && vp.peer_rx_buffer_size ? std::optional<u64>{0} :
			param == 7 ? std::optional<u64>{vuart_status(vp)} : std::nullopt;

		if (!value)
		{
			fmt::throw_exception("lv1_get_virtual_uart_param(port=%u, param=%u) is not implemented", port, param);
		}

		lv1.notice("lv1_get_virtual_uart_param(port=%u, param=%u) -> 0x%x", port, param, *value);
		gpr[3] = LV1_SUCCESS;
		gpr[4] = *value;
		return;
	}
	case 166:
	{
		// lv1_configure_virtual_uart_irq(bitmap_lpar_addr) -> outlet (lv1 4.93 0x2f2810)
		const u64 bitmap = in[3];
		lv1.notice("lv1_configure_virtual_uart_irq(bitmap=0x%x)", bitmap);

		std::lock_guard lock(lv1s.mutex);

		// The bitmap has to be in the partition's memory (0x2f28a4, 0x2ce74c), NO_ENTRY for the first argument
		// otherwise, and in a region of ordinary memory (type 0x3292a4 at +0x48) with its 32 bytes inside
		// the region, TYPE_MISMATCH otherwise (0x2f2900..0x2f2924); the memory from address 0 is such a
		// region. The model takes the regions lv1_allocate_memory gives for such regions too (the GameOS's
		// kernel keeps the bitmap in one); the type lv1 gives them has not been checked.
		if (bitmap >= 1ull << 62 || !lpar_page_owned(lv1s, bitmap, 1))
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		const auto memory = partition_memory(lv1s, bitmap, 0x20);

		if (!memory)
		{
			gpr[3] = lv1_status(LV1_TYPE_MISMATCH, 1);
			return;
		}

		// The 32 bytes may not cross a page of the region (0x2f2928..0x2f2944, ILLEGAL for the first argument).
		// The page size of a region (+0xa0) has not been determined for every region, but a bitmap that stays
		// inside a 4 KB page stays inside a page of any size.
		if ((bitmap ^ (bitmap + 0x20)) >> 12)
		{
			fmt::throw_exception("lv1_configure_virtual_uart_irq(): a bitmap across a 4 KB boundary (0x%x) is not implemented", bitmap);
		}

		// Configuring it again is WRONG_STATE without naming an argument (0x2f1474, 0x2f2a90). The outlet is a
		// new object of the partition (0x2f14b0 -> 0x2df6b8).
		if (lv1s.vuart_irq_outlet != umax)
		{
			gpr[3] = lv1_status(LV1_WRONG_STATE);
			return;
		}

		const u64 outlet = allocate_object_id(lv1s);
		lv1s.outlets.emplace(outlet, lv1_outlet{});
		lv1s.vuart_irq_outlet = outlet;
		lv1s.vuart_irq_bitmap = bitmap;

		// lv1 copies its bitmap into the partition's and raises the new outlet if a port's bit is set already
		// (0x2f15fc..0x2f1620, 0x2f16f4..0x2f1708)
		for (u32 i = 0; i < 4; i++)
		{
			vm::write64(*memory + i * 8, lv1s.vuart_irq_bits[i]);
		}

		if (lv1s.vuart_irq_count > 0)
		{
			raise_outlet(lv1s, lv1s.outlets.at(outlet));
		}

		lv1.notice("lv1_configure_virtual_uart_irq() -> outlet 0x%x", outlet);
		gpr[3] = LV1_SUCCESS;
		gpr[4] = outlet;
		return;
	}
	case 170:
	{
		// lv1_open_device(bus_id, dev_id, flags) (lv1 4.93 0x305a38, 0x2375b0): a bus id above 4 is an illegal
		// first argument, and one of the buses 1 to 4 has to be named (NO_ENTRY otherwise); a device the bus does
		// not have is NO_ENTRY for the second argument. With flags 0 the device's own open method runs (0x23760c,
		// under a lock for the south bridge); flags 1 and 2 are special paths for the two USB controllers
		// (0x237758..0x2377f0).
		const u64 bus_id = in[3];
		const u64 dev_id = in[4];
		const u64 flags = in[5];
		lv1.notice("lv1_open_device(bus_id=%u, dev_id=%u, flags=0x%x)", bus_id, dev_id, flags);

		std::lock_guard lock(lv1s.mutex);

		if (const u64 status = check_sb_device(lv1s, "lv1_open_device", bus_id, dev_id, false))
		{
			gpr[3] = status;
			return;
		}

		if (bus_id == 4)
		{
			// A storage device's open method (0x2545a4): the partition's LAID (0x31ce8c) decides. Every device is
			// registered on the model's console ([dev + 0xda8] set), so only the type check applies: with no access
			// list for the device ([[dev + 0x90] + 0x930] = 0) a disk (type 0) opens only for the LAIDs
			// 0x1070000002000001 and 0x1070000001000001 (DENIED_BY_POLICY otherwise), other types for anyone.
			// Two partitions can hold a device (+0x9f0 and +0xa30, RESOURCE_SHORTAGE for a third), the same one
			// twice is BUSY; the flags are kept with the opener.
			// That word ([[dev + 0x90] + 0x930]) is the one at +0x28 of the region table lv1 reads from the device
			// (0x25bd50), 0 when the device has no table (lv1_disk.h).
			if (dev_id == 3 && !lv1_disk_table_word() && lv1s.laid != gameos_partition_laid && lv1s.laid != 0x1070000001000001)
			{
				gpr[3] = lv1_status(LV1_DENIED_BY_POLICY);
				return;
			}

			if (!lv1s.open_devices.emplace(bus_id, dev_id).second)
			{
				gpr[3] = lv1_status(LV1_BUSY);
				return;
			}

			lv1s.storage_open_flags[dev_id] = flags;
			lv1s.storage_events[dev_id] = 0;

			// The storage system object's open (0x259048) is that open followed by a notification session for the
			// partition, its mask 0 and its cursors at the table's start (0x2c1b88, 0x259204..0x259214)
			if (dev_id == umax)
			{
				lv1s.storage_session.emplace();
			}

			gpr[3] = LV1_SUCCESS;
			return;
		}

		// What a device's open method answers when the device is open already, or for other flags, has not
		// been determined
		if (flags != 0 || !lv1s.open_devices.emplace(bus_id, dev_id).second)
		{
			fmt::throw_exception("lv1_open_device(%u, %u, 0x%x): device already open or flags not investigated", bus_id, dev_id, flags);
		}

		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 172:
	{
		// lv1_map_device_mmio_region(bus_id, dev_id, bus_addr, size, page_size) -> lpar_addr (lv1 4.93 0x306d64,
		// 0x237254, 0x228bec): gives a register window of an open device a logical partition address
		const u64 bus_id = in[3];
		const u64 dev_id = in[4];
		const u64 bus_addr = in[5];
		const u64 size = in[6];
		const u64 page_size = in[7];
		lv1.notice("lv1_map_device_mmio_region(bus_id=%u, dev_id=%u, bus_addr=0x%x, size=0x%x, page_size=%u)", bus_id, dev_id, bus_addr, size, page_size);

		std::lock_guard lock(lv1s.mutex);

		if (const u64 status = check_sb_device(lv1s, "lv1_map_device_mmio_region", bus_id, dev_id, true))
		{
			gpr[3] = status;
			return;
		}

		// The south bridge's Ethernet device is refused (0x2372b8 -> 0x237394, bus 1 only)
		if (bus_id == 1 && dev_id == 0)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 4);
			return;
		}

		// bus_addr has to be the base of one of the device's register windows (0x228c70..0x228ca8), the ones the
		// repository lists, and size has to fit in it (0x228d04..0x228d14)
		u64 window_size = 0;

		for (u64 r = 0; r < 8 && !window_size; r++)
		{
			u64 base = 0, length = 0;

			if (pme_repository_read({repo_first("bus", bus_id), repo_key("dev", dev_id), repo_key("reg", r), repo_key("data")}, base, length) == repo_lookup::found && base == bus_addr)
			{
				window_size = length;
			}
		}

		if (!window_size)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 4);
			return;
		}

		if (!size || size > window_size)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 8);
			return;
		}

		// 4 KB, 64 KB, 1 MB or 16 MB pages (0x228d18..0x228d34)
		if (page_size != 12 && page_size != 16 && page_size != 20 && page_size != 24)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 0x10);
			return;
		}

		const u64 lpar_addr = lpar_allocate(lv1s, "lv1_map_device_mmio_region()", size);
		lv1s.io_regions.emplace(lpar_addr, lv1_state::io_region{size, static_cast<u32>(page_size), bus_id, dev_id, bus_addr});

		lv1.notice("lv1_map_device_mmio_region() -> lpar_addr 0x%x", lpar_addr);
		gpr[3] = LV1_SUCCESS;
		gpr[4] = lpar_addr;
		return;
	}
	case 174:
	{
		// lv1_allocate_device_dma_region(bus_id, dev_id, io_size, io_pagesize, flags) -> dma_addr (lv1 4.93 0x306a6c,
		// 0x236f88): reserves I/O addresses for a device's DMA. flags above 3 are an illegal fifth argument
		// (0x306b14); the USB controllers take all four, which select the window mode (0x23d3a8), the other
		// devices only 0 (UNSUPPORTED_PARAMETER_VALUE, 0x237010). The page size has to be 12, 16, 20 or 24 and the
		// size a non-zero multiple of the page (0x2267fc), and a USB controller has six DMA windows (0x23d54c).
		const u64 bus_id = in[3];
		const u64 dev_id = in[4];
		const u64 io_size = in[5];
		const u64 io_pagesize = in[6];
		const u64 flags = in[7];
		lv1.notice("lv1_allocate_device_dma_region(bus_id=%u, dev_id=%u, io_size=0x%x, io_pagesize=%u, flags=0x%x)", bus_id, dev_id, io_size, io_pagesize, flags);

		if (bus_id <= 4 && flags > 3)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 0x10);
			return;
		}

		std::lock_guard lock(lv1s.mutex);

		if (const u64 status = check_sb_device(lv1s, "lv1_allocate_device_dma_region", bus_id, dev_id, true))
		{
			gpr[3] = status;
			return;
		}

		const bool usb = bus_id == 1 && (dev_id == 1 || dev_id == 2);
		const bool pci = bus_id == 2;

		if (!usb && flags != 0)
		{
			gpr[3] = lv1_status(LV1_UNSUPPORTED_PARAMETER_VALUE, 0x10);
			return;
		}

		if (io_pagesize != 12 && io_pagesize != 16 && io_pagesize != 20 && io_pagesize != 24)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 8);
			return;
		}

		if (!io_size || io_size % (1ull << io_pagesize))
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 4);
			return;
		}

		// The device's regions, in I/O address order
		const auto first = lv1s.dma_regions.lower_bound({bus_id, dev_id, 0});
		const auto last = lv1s.dma_regions.lower_bound({bus_id, dev_id + 1, 0});

		// lv1 looks for a free window only after allocating, and releases the block again when all six are in
		// use (0x23d58c, RESOURCE_SHORTAGE); what the release leaves of the region has not been followed
		if (usb && std::distance(first, last) >= 6)
		{
			fmt::throw_exception("lv1_allocate_device_dma_region(): a seventh region of USB controller %u", dev_id);
		}

		// The PCI devices' regions take the sixteen slots of the bridge's I/O space object (0x2306c0..0x2306e8),
		// RESOURCE_SHORTAGE without an argument bit when all are in use
		if (pci && std::distance(lv1s.dma_regions.lower_bound({2, 0, 0}), lv1s.dma_regions.lower_bound({3, 0, 0})) >= 16)
		{
			gpr[3] = lv1_status(LV1_RESOURCE_SHORTAGE);
			return;
		}

		// Above 4 GB lv1 refuses the size (0x22d4d0) without an argument bit
		if (io_size > 1ull << 32)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
			return;
		}

		// lv1 takes the I/O address from the device's own I/O space, a virtual method of the device (0x2268a0,
		// 0x22d990); for a USB controller it then programs the address into one of its windows (0x23d3a8). A PCI
		// device's comes from the bridge (south bridge device 6, type 0), whose ioid it uses: lv1 gives device 6
		// ioid 0 when it creates it (0x22ddf8..0x22de70), so no ioid is drawn from the pool. The Gigabit Ethernet
		// device is south bridge device 0 (bus 1 device 0 maps to it, 0x235d98), of type 2 (0x3a992c): io base
		// 1 << 32 and regions the size of their block (0x22d2e0, 0x22d214).
		const bool net = bus_id == 1 && dev_id == 0;

		// A storage device's DMA goes through the south bridge's ATA controller of its port (0x258698: the
		// controller behind the port object, [[dev + 0x1638] + 0x578] + 0x10 for the ATAPI device): south bridge
		// devices 1 and 2, of types 0xa and 0xb (0x3a9974, 0x3a99e0), io base 2 << 32 and 3 << 32 (0x22d35c,
		// 0x22d374). The model's BD drive is on port 0 and its disk on port 1 (see the repository).
		//
		// PROOF OF CONCEPT: the flash (storage device 1), whose I/O space has not been followed, is given the
		// window of the south bridge device types 12 and 14 (io base 7 << 32 in the type table at 0x22d244).
		const bool storage = bus_id == 4 && (dev_id == 1 || dev_id == 2 || dev_id == 3);

		if (!usb && !pci && !net && !storage)
		{
			fmt::throw_exception("lv1_allocate_device_dma_region(): the I/O space of bus %u device %u has not been followed (0x%x bytes)", bus_id, dev_id, io_size);
		}

		const u64 io_base = usb ? (dev_id == 1 ? 4ull : 5ull) << 32 : net ? 1ull << 32 : storage ? (dev_id == 2 ? 2ull : dev_id == 3 ? 3ull : 7ull) << 32 : 0;
		const u64 dma_addr = sb_dma_allocate(lv1s, io_base, net ? 0 : 0x80, io_size, static_cast<u32>(io_pagesize));

		lv1s.dma_regions.emplace(std::tuple{bus_id, dev_id, dma_addr}, lv1_state::dma_region{io_size, static_cast<u32>(io_pagesize), flags, {}});

		lv1.notice("lv1_allocate_device_dma_region() -> dma_addr 0x%x", dma_addr);
		gpr[3] = LV1_SUCCESS;
		gpr[4] = dma_addr;
		return;
	}
	case 175:
	{
		// lv1_free_device_dma_region(bus_id, dev_id, dma_addr) (lv1 4.93 0x306918 -> 0x236e3c): a bus above 4 is an
		// illegal first argument (0x306a58); the device as for the other DMA calls (0x2363e0, 0x236594); then the
		// region whose I/O address is dma_addr (the device's method +200, 0x22622c), an illegal third argument when
		// none starts there (0x22635c). For the USB controllers (0x236f0c -> 0x23d0f8, 0x23d644) the same release
		// is followed by the clearing of the controller's I/O window that the region's allocation programmed
		// (0x23d6f8..0x23d794), which the model does not keep. A region that still has mappings has not been
		// followed.
		const u64 bus_id = in[3];
		const u64 dev_id = in[4];
		const u64 dma_addr = in[5];
		lv1.notice("lv1_free_device_dma_region(bus_id=%u, dev_id=%u, dma_addr=0x%x)", bus_id, dev_id, dma_addr);

		if (bus_id > 4)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 1);
			return;
		}

		std::lock_guard lock(lv1s.mutex);

		if (const u64 status = check_sb_device(lv1s, "lv1_free_device_dma_region", bus_id, dev_id, true))
		{
			gpr[3] = status;
			return;
		}

		const auto region = lv1s.dma_regions.find({bus_id, dev_id, dma_addr});

		if (region == lv1s.dma_regions.end())
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 4);
			return;
		}

		if (!region->second.mappings.empty())
		{
			fmt::throw_exception("lv1_free_device_dma_region(): a region with mappings left (0x%x) has not been followed", dma_addr);
		}

		lv1s.dma_regions.erase(region);
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 177:
	{
		// lv1_unmap_device_dma_region(bus_id, dev_id, dma_addr, size) (lv1 4.93 0x30660c -> 0x236c1c): a bus above
		// 4 is an illegal first argument (0x30675c); the device as for the other DMA calls (0x2363e0, 0x236594);
		// then the region's own unmap (0x226478), whose checks have not been followed: the model takes back
		// exactly what one lv1_map_device_dma_region mapped, and anything else stops here
		const u64 bus_id = in[3];
		const u64 dev_id = in[4];
		const u64 dma_addr = in[5];
		const u64 size = in[6];
		lv1.notice("lv1_unmap_device_dma_region(bus_id=%u, dev_id=%u, dma_addr=0x%x, size=0x%x)", bus_id, dev_id, dma_addr, size);

		if (bus_id > 4)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 1);
			return;
		}

		std::lock_guard lock(lv1s.mutex);

		if (const u64 status = check_sb_device(lv1s, "lv1_unmap_device_dma_region", bus_id, dev_id, true))
		{
			gpr[3] = status;
			return;
		}

		auto region = lv1s.dma_regions.upper_bound({bus_id, dev_id, dma_addr});

		if (region != lv1s.dma_regions.begin())
		{
			--region;
			const auto& key = region->first;

			if (std::get<0>(key) == bus_id && std::get<1>(key) == dev_id)
			{
				const auto mapping = region->second.mappings.find(dma_addr);

				if (mapping != region->second.mappings.end() && mapping->second.size == size)
				{
					region->second.mappings.erase(mapping);
					gpr[3] = LV1_SUCCESS;
					return;
				}
			}
		}

		fmt::throw_exception("lv1_unmap_device_dma_region(): an unmapping outside the modelled checks");
	}
	case 176:
	{
		// lv1_map_device_dma_region(bus_id, dev_id, lpar_addr, dma_addr, size, flags) (lv1 4.93 0x306770, 0x236d1c):
		// puts partition memory behind I/O addresses of a DMA region. flags may only have bits 0 to 4 and 52
		// set (0x306820..0x306840), the I/O page table entry bits (Linux cbe IOPTE_PP_W, PP_R, M, SO).
		const u64 bus_id = in[3];
		const u64 dev_id = in[4];
		const u64 lpar_addr = in[5];
		const u64 dma_addr = in[6];
		const u64 size = in[7];
		const u64 flags = in[8];
		lv1.notice("lv1_map_device_dma_region(bus_id=%u, dev_id=%u, lpar_addr=0x%x, dma_addr=0x%x, size=0x%x, flags=0x%x)", bus_id, dev_id, lpar_addr, dma_addr, size, flags);

		if (bus_id <= 4 && (flags & ~0xf800000000000800))
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 0x20);
			return;
		}

		std::lock_guard lock(lv1s.mutex);

		if (const u64 status = check_sb_device(lv1s, "lv1_map_device_dma_region", bus_id, dev_id, true))
		{
			gpr[3] = status;
			return;
		}

		// The checks of 0x236d1c have not been followed; a mapping outside one of the device's regions, not
		// aligned to its page, or of memory the partition does not own stops here
		auto region = lv1s.dma_regions.upper_bound({bus_id, dev_id, dma_addr});
		bool fits = region != lv1s.dma_regions.begin();

		if (fits)
		{
			--region;
			const auto& [key, r] = *region;
			const u64 base = std::get<2>(key);
			const u64 page_mask = (1ull << r.page_shift) - 1;
			fits = std::get<0>(key) == bus_id && std::get<1>(key) == dev_id && dma_addr >= base && size && dma_addr + size <= base + r.size &&
				!((dma_addr | lpar_addr | size) & page_mask) && lpar_page_owned(lv1s, lpar_addr, size);
		}

		if (!fits)
		{
			fmt::throw_exception("lv1_map_device_dma_region(): mapping outside the modelled checks");
		}

		region->second.mappings.emplace(dma_addr, lv1_state::dma_mapping{lpar_addr, size, flags});
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 191:
	{
		// lv1_net_set_interrupt_status_indicator(bus_id, dev_id, irq_status_lpar_addr, 0) (lv1 4.93 0x308204):
		// where the Gigabit Ethernet device writes its interrupt status. A bus above 4 is ILLEGAL and any bus but
		// 1 NO_ENTRY for the first argument, a device but 0 NO_ENTRY for the second (0x30829c..0x3082b0). The
		// device has to be in state 2 (0x3082f8), the state its per-partition object is created in when the
		// partition opens it (0x23e174 -> 0x23e1d0); WRONG_STATE without an argument otherwise. A non-zero
		// fourth argument is ILLEGAL for it (0x3083cc); the address has to be 8-byte aligned and in an ordinary
		// memory region of the partition with pages, ILLEGAL for the third otherwise (0x3083fc..0x308478).
		// Only one indicator may be set: DUPLICATE without an argument (0x308494).
		const u64 bus_id = in[3];
		const u64 dev_id = in[4];
		const u64 addr = in[5];
		lv1.notice("lv1_net_set_interrupt_status_indicator(bus_id=%u, dev_id=%u, addr=0x%x, 0x%x)", bus_id, dev_id, addr, in[6]);

		if (bus_id > 4)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 1);
			return;
		}

		if (bus_id != 1)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		if (dev_id != 0)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 2);
			return;
		}

		std::lock_guard lock(lv1s.mutex);

		if (!lv1s.open_devices.contains({1, 0}))
		{
			gpr[3] = lv1_status(LV1_WRONG_STATE);
			return;
		}

		if (in[6] != 0)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 8);
			return;
		}

		if (addr & 7 || !lpar_page_owned(lv1s, addr, 8))
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 4);
			return;
		}

		if (addr + 8 > lv1s.region0_size)
		{
			fmt::throw_exception("lv1_net_set_interrupt_status_indicator(): an indicator at 0x%x, outside the memory from address 0, is not implemented", addr);
		}

		if (lv1s.net_status_indicator)
		{
			gpr[3] = lv1_status(LV1_DUPLICATE_ENTRY);
			return;
		}

		lv1s.net_status_indicator = addr;
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 248:
	{
		// lv1_storage_send_device_command(dev_id, cmd, cmdbuf, cmdbuf_size, databuf, databuf_size) -> tag
		// (lv1 4.93 0x3094e4 -> 0x251be0)
		const u64 dev_id = in[3];
		const u64 cmd = in[4];
		const u64 cmdbuf = in[5];
		const u64 cmdbuf_size = in[6];
		const u64 databuf = in[7];
		const u64 databuf_size = in[8];
		lv1.trace("lv1_storage_send_device_command(dev_id=%u, cmd=%u, cmdbuf=0x%x, cmdbuf_size=0x%x, databuf=0x%x, databuf_size=0x%x)", dev_id, cmd, cmdbuf, cmdbuf_size, databuf, databuf_size);

		std::unique_lock lock(lv1s.mutex);

		if (const u64 status = check_storage_request(lv1s, "lv1_storage_send_device_command", dev_id))
		{
			gpr[3] = status;
			return;
		}

		// The device's command method (+0x110, 0x256cd4) takes a tag first (0x25397c): the lowest of the 16 that
		// is free, BUSY when none is
		auto& requests = lv1s.storage_requests[dev_id];
		const auto free_tag = std::find_if(requests.begin(), requests.end(), [](const auto& r) { return !r.has_value(); });

		if (free_tag == requests.end())
		{
			gpr[3] = lv1_status(LV1_BUSY);
			return;
		}

		const u64 tag = free_tag - requests.begin();

		// The data buffer, when there are both an address and a size (0x2539d0, 0x253aa4): an I/O address the
		// device's DMA regions map is taken as such (0x2284c8, not followed); otherwise it has to lie in a memory
		// region of the partition, from the address to the region's end (NO_ENTRY otherwise, 0x253b14..0x253b48)
		if (databuf && databuf_size)
		{
			const auto region = lv1s.dma_regions.upper_bound({4, dev_id, databuf});

			if (region != lv1s.dma_regions.begin() && std::get<0>(std::prev(region)->first) == 4 && std::get<1>(std::prev(region)->first) == dev_id &&
				databuf - std::get<2>(std::prev(region)->first) < std::prev(region)->second.size)
			{
				fmt::throw_exception("lv1_storage_send_device_command(): a data buffer at an I/O address (0x%x) is not implemented", databuf);
			}

			if (!partition_memory(lv1s, databuf, databuf_size))
			{
				fmt::throw_exception("lv1_storage_send_device_command(): a data buffer outside the partition's memory regions (0x%x, 0x%x bytes) is not implemented", databuf, databuf_size);
			}
		}

		const u32 data_addr = databuf && databuf_size ? *partition_memory(lv1s, databuf, databuf_size) : 0;

		if (dev_id != 2)
		{
			fmt::throw_exception("lv1_storage_send_device_command(): the commands of storage device %u have not been followed", dev_id);
		}

		// The ATAPI device (+0x180, 0x27302c -> 0x272be4): commands 1, 2, 0x10, 0x11, 0x13, 0x14, 0x19 to 0x1c,
		// 0x21, 0x24, 0x26, 0x27, 0x29 and 0x30 (the mask at 0x272c84), ILLEGAL without an argument otherwise; a
		// command block with a size has to be in the partition's memory (0x254484, ILLEGAL otherwise)
		if (cmd > 0x30 || !((0x102d21e1b0006ull >> cmd) & 1))
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
			return;
		}

		if (cmdbuf_size && !partition_memory(lv1s, cmdbuf, cmdbuf_size))
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
			return;
		}

		// Then lv1's access list (0x272f84 -> 0x31d7b0 -> 0x31d34c) for storage commands, keyed by command << 32
		// and, for command 1, the packet's operation code: the list is the SCE_CELLOS_SS_INIT_LV1_ACL entry of
		// default.spp, whose storage table allows every command (a key of 0) to the LAIDs 0x101..., 0x102...
		// and 0x104... (mask 0xf0...), the PS2 partition's (0x1020000003000001) among them, and lists single
		// commands for the Linux partition's. So the command is allowed.
		if (cmd == 0x10)
		{
			// Command 0x10 (0x2721b8 table -> 0x272740): a data buffer of at least 8 bytes, ILLEGAL otherwise
			// (0x272334), and no command block. lv1 clears the buffer's first 8 bytes and has the drive run an
			// ATAPI packet into them (0x2624bc -> 0x268718): operation code 0x25, READ CAPACITY, the other 11 bytes
			// 0, 8 bytes in. The answer is the drive's (MMC: the last block's address, then the block length, both
			// big-endian). ps2_emu sends it for the DVD media it detected (types 16..19, 0x24646..0x246e0) and takes
			// the first word, when it is not 0, as the disc's lead-out (0x24724..0x24734): the sectors it lets the
			// PlayStation 2 read (0x249c0).
			if (databuf_size < 8 || !databuf)
			{
				gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
				return;
			}

			u8* const capacity = vm::_ptr<u8>(data_addr);
			std::memset(capacity, 0, 8);

			static constexpr u8 read_capacity[12]{0x25};
			bdvd_start(lv1s, tag, read_capacity, data_addr, 8, true);

			lv1.notice("lv1_storage_send_device_command(): command 0x10 of the ATAPI device as READ CAPACITY (tag %u)", tag);
			gpr[3] = LV1_SUCCESS;
			gpr[4] = tag;
			return;
		}

		if (cmd == 0x11)
		{
			// Command 0x11 (0x2721b8 table -> 0x27276c): a data buffer of at least 4 bytes, ILLEGAL otherwise
			// (0x272334); a command block is not looked at. lv1 clears the buffer's first word (0x262484) and has
			// the drive run an ATAPI packet into 8 bytes of its own (0x26235c -> 0x2685fc): operation code 0x46, GET
			// CONFIGURATION, RT 0 from feature 0, 8 bytes, the feature header alone. When the packet succeeds, the
			// completion (0x25ee80) writes the header's current profile (bytes 6..7) as a big-endian word; on a
			// failure the word stays 0. The request ends with the packet's status. The VSH asks it before it takes
			// a medium as a PlayStation disc and refuses the medium when the word is 0 or -1 (vsh.elf 0x51f180).
			if (databuf_size < 4 || !databuf)
			{
				gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
				return;
			}

			*vm::_ptr<be_t<u32>>(data_addr) = 0;

			storage_start(lv1s, 2, tag, [&lv1s, data_addr]()
			{
				static constexpr std::array<u8, 12> packet{0x46, 0, 0, 0, 0, 0, 0, 0, 8};
				std::array<u8, 8> reply{};
				u64 status;
				{
					std::lock_guard drive_lock(lv1s.bdvd_mutex);
					status = lv1_bdvd_packet(lv1s.bdvd, packet, reply.data(), 8, true);
				}

				if (status == 0)
				{
					*vm::_ptr<be_t<u32>>(data_addr) = reply[6] << 8 | reply[7];
				}

				return status;
			});

			lv1.notice("lv1_storage_send_device_command(): command 0x11 of the ATAPI device as GET CONFIGURATION (tag %u)", tag);
			gpr[3] = LV1_SUCCESS;
			gpr[4] = tag;
			return;
		}

		if (cmd == 0x1a)
		{
			// Command 0x1a (0x2721b8 table -> 0x272990): a data buffer of at least 12 bytes, ILLEGAL otherwise
			// (0x272334); a command block is not looked at. lv1 clears the buffer's three words (0x25f984..0x25f98c)
			// and has the drive run an ATAPI packet into 8 bytes of its own (0x25f838 -> 0x2687a8): operation code
			// 0x4a, GET EVENT STATUS NOTIFICATION, polled (byte 1 = 1), the media class (byte 4 = 0x10), 8 bytes
			// (byte 8). When the packet succeeds, the completion (0x25ee30) writes the media event descriptor's
			// fields as words: the event code (byte 4 & 0xf), the medium present (byte 5 bit 1) and the tray open
			// (byte 5 bit 0); on a failure the words stay 0. The request ends with the packet's status (0x27305c ->
			// 0x25642c). lv2 sends it when it opens the BD drive (0xabf10).
			if (databuf_size < 12 || !databuf)
			{
				gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
				return;
			}

			std::memset(vm::_ptr<u8>(data_addr), 0, 12);

			storage_start(lv1s, 2, tag, [&lv1s, data_addr]()
			{
				static constexpr std::array<u8, 12> packet{0x4a, 1, 0, 0, 0x10, 0, 0, 0, 8};
				std::array<u8, 8> reply{};
				u64 status;
				{
					std::lock_guard drive_lock(lv1s.bdvd_mutex);
					status = lv1_bdvd_packet(lv1s.bdvd, packet, reply.data(), 8, true);
				}

				if (status == 0)
				{
					auto* words = vm::_ptr<be_t<u32>>(data_addr);
					words[0] = reply[4] & 0xf;
					words[1] = (reply[5] >> 1) & 1;
					words[2] = reply[5] & 1;
				}

				return status;
			});

			lv1.notice("lv1_storage_send_device_command(): command 0x1a of the ATAPI device as GET EVENT STATUS NOTIFICATION (tag %u)", tag);
			gpr[3] = LV1_SUCCESS;
			gpr[4] = tag;
			return;
		}

		if (cmd != 1)
		{
			fmt::throw_exception("lv1_storage_send_device_command(): command %u of the ATAPI device has not been followed", cmd);
		}

		// Command 1 sends a packet: the block is Linux's lv1_atapi_cmnd_block (drivers/scsi/ps3rom.c): the
		// packet (32 bytes), its length, the number of blocks and their size, the protocol (0 no data, 1 PIO in,
		// 2 PIO out, 3 DMA) and the direction (1 to the host). How lv1 reads it (0x27212c, the queue) has not
		// been followed past these fields.
		if (cmdbuf_size < 0x34)
		{
			fmt::throw_exception("lv1_storage_send_device_command(): an ATAPI command block of 0x%x bytes is not implemented", cmdbuf_size);
		}

		const u8* block = vm::_ptr<const u8>(*partition_memory(lv1s, cmdbuf, cmdbuf_size));
		const u32 packet_length = read_from_ptr_unsafe<be_t<u32>>(block, 0x20);
		const u32 blocks = read_from_ptr_unsafe<be_t<u32>>(block, 0x24);
		const u32 block_size = read_from_ptr_unsafe<be_t<u32>>(block, 0x28);
		const u32 proto = read_from_ptr_unsafe<be_t<u32>>(block, 0x2c);
		const u32 in_out = read_from_ptr_unsafe<be_t<u32>>(block, 0x30);
		const u64 transfer = u64{blocks} * block_size;

		// The direction of a PIO transfer is its protocol's; a DMA transfer (Linux's DMA_PROTO for READ_10 and
		// WRITE_10, ps2_emu's for the sectors of the disc) takes it from the direction field. Either way the data
		// is the buffer in partition memory.
		const bool pio_mismatch = (proto == 1 || proto == 2) && (proto == 1) != (in_out == 1);

		if (packet_length != 12 || proto > 3 || (proto == 0) != (transfer == 0) || pio_mismatch || transfer != (proto ? databuf_size : 0))
		{
			fmt::throw_exception("lv1_storage_send_device_command(): ATAPI block (packet length %u, %u blocks of 0x%x, protocol %u, direction %u) with 0x%x data bytes is not implemented",
				packet_length, blocks, block_size, proto, in_out, databuf_size);
		}

		// The command starts on the drive and the call returns; the drive's interrupt ends it (lv1_storage_thread)
		bdvd_start(lv1s, tag, std::span<const u8, 12>{block, 12}, data_addr, static_cast<u32>(transfer), proto == 1 || (proto == 3 && in_out == 1));

		lv1.trace("lv1_storage_send_device_command() -> tag %u", tag);
		gpr[3] = LV1_SUCCESS;
		gpr[4] = tag;
		return;
	}
	case 245:
	case 246:
	{
		// lv1_storage_read(dev_id, region_id, start_sector, sector_count, flags, buffer) -> tag (245) and
		// lv1_storage_write (246), Linux's names and arguments (drivers/block/ps3disk.c): sectors of a region of
		// the device, to or from partition memory at a logical partition address. ps2_emu reads the flash this
		// way (region 2, where it expects a FAT file system with the fonts of its menu, 0xfbe48) and the disk
		// (its UFS reader for the memory card images).
		//
		// PROOF OF CONCEPT: the flash's region 2 reads as dev_flash, a FAT16 volume made from the emulator's
		// /dev_flash (lv1_flash.h).
		const u64 dev_id = in[3];
		const u64 region_id = in[4];
		const u64 start_sector = in[5];
		const u64 sector_count = in[6];
		const u64 flags = in[7];
		const u64 buffer = in[8];
		lv1.trace("lv1_storage_%s(dev_id=%u, region=%u, sector=0x%x, count=0x%x, flags=0x%x, buffer=0x%x)", code == 245 ? "read" : "write", dev_id, region_id, start_sector, sector_count, flags, buffer);

		std::lock_guard lock(lv1s.mutex);

		if (const u64 status = check_storage_request(lv1s, "lv1_storage_read", dev_id))
		{
			gpr[3] = status;
			return;
		}

		if (dev_id == umax)
		{
			gpr[3] = storage_system_request(lv1s, code == 246, start_sector, sector_count, flags, buffer, gpr[4]);
			return;
		}

		// The device's region checks (lv1 4.93 0x308b88 -> 0x2514c8 -> device method +0x100, 0x254fb8): the region
		// by id among the device's (NO_ENTRY otherwise), the sectors within it (ILLEGAL), and the flags against
		// the bits a request may carry (ILLEGAL for any of 0xfffffffe00ffffd9). Bit 2 (ps2_emu's 0x4) and bit 1
		// are access rights the region's access list is checked for (0x25b5ac); the read path does nothing else
		// with them, and the data goes to the partition as the device delivers it. The tag comes after (+0x140).
		// The flash's regions are those lv1_flash.h serves; the disk's requests are checked in lv1_disk.cpp.
		u64 disk_sector = 0;

		if (dev_id == 3)
		{
			if (const lv1_result status = lv1_disk_request(lv1s.laid, region_id, start_sector, sector_count, flags, code == 246, disk_sector))
			{
				gpr[3] = lv1_status(status);
				return;
			}
		}
		else if (dev_id == 1)
		{
			const u64 sectors = lv1_flash_region_sectors(region_id);

			if (!sectors)
			{
				gpr[3] = lv1_status(LV1_NO_ENTRY);
				return;
			}

			if (start_sector >= sectors || sector_count > sectors - start_sector || (flags & 0xfffffffe00ffffd9ull))
			{
				gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
				return;
			}
		}

		auto& requests = lv1s.storage_requests[dev_id];
		const auto free_tag = std::find_if(requests.begin(), requests.end(), [](const auto& r) { return !r.has_value(); });

		if (free_tag == requests.end())
		{
			gpr[3] = lv1_status(LV1_BUSY);
			return;
		}

		if (dev_id != 1 && dev_id != 3)
		{
			fmt::throw_exception("lv1_storage_%s(): the regions of storage device %u have not been followed", code == 245 ? "read" : "write", dev_id);
		}

		// The buffer, for 512-byte sectors of the flash or the disk
		const u64 size = sector_count * 512;
		u8* data = nullptr;

		if (buffer + size <= lv1s.region0_size)
		{
			data = vm::_ptr<u8>(static_cast<u32>(buffer));
		}
		else if (const auto memory = memory_address(lv1s, buffer))
		{
			data = vm::_ptr<u8>(*memory);
		}
		else
		{
			fmt::throw_exception("lv1_storage_%s(): the buffer at logical partition address 0x%x is not memory", code == 245 ? "read" : "write", buffer);
		}

		// The request starts on the device and the call returns; the device's interrupt ends it (lv1_storage_thread)
		const u64 tag = free_tag - requests.begin();

		if (dev_id == 1 && code == 245)
		{
			// The flash: region 2 is dev_flash (lv1_flash.h)
			storage_start(lv1s, 1, tag, [=]()
			{
				lv1_flash_read(region_id, start_sector, sector_count, data);
				return u64{0};
			});
		}
		else if (dev_id == 1)
		{
			// A write to the flash: dev_flash is read-only in the model (lv1_flash.h)
			storage_start(lv1s, 1, tag, [=]()
			{
				lv1.warning("lv1_storage_write(): %u sectors to region %u of the flash dropped", sector_count, region_id);
				return u64{0};
			});
		}
		else if (code == 245)
		{
			storage_start(lv1s, 3, tag, [=]()
			{
				lv1_disk_read(disk_sector, sector_count, data);
				return u64{0};
			});
		}
		else
		{
			storage_start(lv1s, 3, tag, [=]()
			{
				lv1_disk_write(disk_sector, sector_count, data);
				return u64{0};
			});
		}

		gpr[3] = LV1_SUCCESS;
		gpr[4] = tag;
		return;
	}
	case 249:
	{
		// lv1_storage_get_async_status(dev_id) -> tag, status (lv1 4.93 0x3093ac -> 0x251e9c -> the device's
		// method +280, 0x255df8, the same for the disk, the BD drive and the flash): the device checks of
		// check_storage_request, then, of the 16 requests (+0xaa8, 48 bytes each), the lowest-numbered one of the
		// partition that is done, whose tag and status are returned and which is freed. Without one, the device
		// events left for the partition as an opener that asked for them with flag bit 63 (+0xa28/+0xa68, taken
		// atomically, 0x256054..0x25609c): tag -1 and the event bits as the status. Then NO_ENTRY (ps2_emu asks
		// again, 0xfbed8).
		const u64 dev_id = in[3];
		lv1.trace("lv1_storage_get_async_status(dev_id=%u)", dev_id);

		std::lock_guard lock(lv1s.mutex);

		if (const u64 status = check_storage_request(lv1s, "lv1_storage_get_async_status", dev_id))
		{
			gpr[3] = status;
			return;
		}

		auto& requests = lv1s.storage_requests[dev_id];
		const auto done = std::find_if(requests.begin(), requests.end(), [](const auto& r) { return r && r->done; });

		if (done == requests.end())
		{
			if (lv1s.storage_open_flags[dev_id] >> 63 && lv1s.storage_events[dev_id])
			{
				gpr[3] = LV1_SUCCESS;
				gpr[4] = umax;
				gpr[5] = std::exchange(lv1s.storage_events[dev_id], 0);
				return;
			}

			gpr[3] = lv1_status(LV1_NO_ENTRY);
			return;
		}

		gpr[3] = LV1_SUCCESS;
		gpr[4] = done - requests.begin();
		gpr[5] = (*done)->status;
		done->reset();
		return;
	}
	case 254:
	{
		// lv1_storage_check_async_status(dev_id, tag) -> status (lv1 4.93 0x30926c -> 0x251d70 -> 0x255ad8): the
		// device checks of lv1_storage_send_device_command, a tag above 15 ILLEGAL; a request of the partition
		// that is done gives its status and frees the tag, anything else is NO_ENTRY (0x255b90). The wait an
		// opener with flag bit 63 has for an event word (0x255d24, NO_MATCH) is not followed: ps2_emu opens
		// with flags 0.
		const u64 dev_id = in[3];
		const u64 tag = in[4];
		lv1.trace("lv1_storage_check_async_status(dev_id=%u, tag=%u)", dev_id, tag);

		std::lock_guard lock(lv1s.mutex);

		if (const u64 status = check_storage_request(lv1s, "lv1_storage_check_async_status", dev_id))
		{
			gpr[3] = status;
			return;
		}

		if (tag > 15)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
			return;
		}

		auto& request = lv1s.storage_requests[dev_id][tag];

		if (!request || !request->done)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY);
			return;
		}

		gpr[3] = LV1_SUCCESS;
		gpr[4] = request->status;
		request.reset();
		return;
	}
	case 193:
	{
		// lv1_net_set_interrupt_mask(bus_id, dev_id, mask, 0) (lv1 4.93 0x307fe0): the interrupt status bits of
		// the Gigabit Ethernet device that raise its interrupt. The bus and device checks of
		// lv1_net_set_interrupt_status_indicator (0x308070..0x308084, 0x308108, 0x3081b4), then the device has to
		// be in state 2 (opened, WRONG_STATE without an argument, 0x3080cc), and a non-zero fourth argument is
		// ILLEGAL for it (0x308198). The mask is stored in the device object (+0x20, 0x3081cc).
		const u64 bus_id = in[3];
		const u64 dev_id = in[4];
		const u64 mask = in[5];
		lv1.notice("lv1_net_set_interrupt_mask(bus_id=%u, dev_id=%u, mask=0x%x, 0x%x)", bus_id, dev_id, mask, in[6]);

		if (bus_id > 4)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 1);
			return;
		}

		if (bus_id != 1)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		if (dev_id != 0)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 2);
			return;
		}

		std::lock_guard lock(lv1s.mutex);

		if (!lv1s.open_devices.contains({1, 0}))
		{
			gpr[3] = lv1_status(LV1_WRONG_STATE);
			return;
		}

		if (in[6] != 0)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 8);
			return;
		}

		lv1s.net_interrupt_mask = mask;
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 197:
	{
		// lv1_connect_interrupt_event_receive_port(bus_id, dev_id, port, irq) (lv1 4.93 0x305cf0 -> 0x236924): a
		// device's interrupt sends events to an event receive port. Followed for the Gigabit Ethernet device
		// (bus 1, device 0, 0x236a0c): the fourth argument has to be 0 (NO_ENTRY for it, 0x236ab4), the device
		// in state 2 (opened, NO_ENTRY without an argument, 0x236a5c), the port an event receive port of the
		// partition (NO_ENTRY for the third, 0x245ffc..0x246128), and not connected already (BUSY for the
		// fourth, 0x245fa0 -> 0x236bcc).
		const u64 bus_id = in[3];
		const u64 dev_id = in[4];
		const u64 port = in[5];
		const u64 irq = in[6];
		lv1.notice("lv1_connect_interrupt_event_receive_port(bus_id=%u, dev_id=%u, port=0x%x, irq=%u)", bus_id, dev_id, port, irq);

		if (bus_id > 4)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 1);
			return;
		}

		std::lock_guard lock(lv1s.mutex);

		if (const u64 status = check_sb_device(lv1s, "lv1_connect_interrupt_event_receive_port", bus_id, dev_id, false))
		{
			gpr[3] = status;
			return;
		}

		if (bus_id == 4)
		{
			// A storage device (0x23698c -> 0x255254): irq 0 only (NO_ENTRY for the fourth argument); the port
			// has to be an event receive port of the partition and the partition one of the device's openers
			// (+0x9f0, +0xa30), NO_ENTRY for the third otherwise; a port connected already is BUSY for the fourth
			if (irq != 0)
			{
				gpr[3] = lv1_status(LV1_NO_ENTRY, 8);
				return;
			}

			const auto found = lv1s.outlets.find(port);

			if (found == lv1s.outlets.end() || !found->second.event_port || !lv1s.open_devices.contains({bus_id, dev_id}))
			{
				gpr[3] = lv1_status(LV1_NO_ENTRY, 4);
				return;
			}

			if (!lv1s.storage_event_ports.emplace(dev_id, port).second)
			{
				gpr[3] = lv1_status(LV1_BUSY, 8);
				return;
			}

			gpr[3] = LV1_SUCCESS;
			return;
		}

		if (bus_id != 1 || dev_id != 0)
		{
			fmt::throw_exception("lv1_connect_interrupt_event_receive_port(): device %u of bus %u is not implemented", dev_id, bus_id);
		}

		if (irq != 0)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 8);
			return;
		}

		if (!lv1s.open_devices.contains({1, 0}))
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY);
			return;
		}

		if (lv1s.net_event_port)
		{
			gpr[3] = lv1_status(LV1_BUSY, 8);
			return;
		}

		if (const auto found = lv1s.outlets.find(port); found == lv1s.outlets.end() || !found->second.event_port)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 4);
			return;
		}

		lv1s.net_event_port = port;
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 194:
	{
		// lv1_net_control(bus_id, dev_id, code, v1, v2, v3) -> v1, v2 (lv1 4.93 0x307d2c -> 0x245108 -> 0x244a84):
		// the bus and device checks of lv1_net_set_interrupt_status_indicator (0x307dd4..0x307e30), then codes 1
		// to 11 for a partition without the privilege at 0x309830 (ILLEGAL for the third argument otherwise,
		// 0x307f40), each handled by the device (0x244a84; an unknown one is ILLEGAL, 0x244b24).
		const u64 bus_id = in[3];
		const u64 dev_id = in[4];
		const u64 code = in[5];
		lv1.notice("lv1_net_control(bus_id=%u, dev_id=%u, code=%u, 0x%x, 0x%x, 0x%x)", bus_id, dev_id, code, in[6], in[7], in[8]);

		if (bus_id > 4)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 1);
			return;
		}

		if (bus_id != 1)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		if (dev_id != 0)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 2);
			return;
		}

		std::lock_guard lock(lv1s.mutex);

		if (!lv1s.open_devices.contains({1, 0}))
		{
			gpr[3] = lv1_status(LV1_WRONG_STATE);
			return;
		}

		if (code - 1 > 10)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 4);
			return;
		}

		switch (code)
		{
		case 1:
		{
			// The device's MAC address (+0x10 of its state, 0x244f9c), which lv1 has from the console. The
			// model's console is RPCS3's, whose MAC is the network handler's (derived from the configured PSID
			// or taken from the host's adapter, np_handler::discover_ether_address), in the low 48 bits.
			const auto nph = g_fxo->try_get<named_thread<np::np_handler>>();

			if (!nph)
			{
				fmt::throw_exception("lv1_net_control(1): the network handler that holds the console's MAC address is not running");
			}

			u64 mac = 0;

			for (u8 byte : nph->get_ether_addr())
			{
				mac = mac << 8 | byte;
			}

			gpr[3] = LV1_SUCCESS;
			gpr[4] = mac;
			gpr[5] = 0;
			return;
		}
		case 2:
		{
			// The Ethernet port status (0x244cac): v1 above 2 is ILLEGAL; bit 0 link up and bit 1 full duplex from
			// the PHY (its methods 0x38, 0x40), then the speed from its method 0x30 as bit 4, 5 or 6 for 10, 100
			// and 1000 Mb/s, an error of that method being the call's status. The model's cable is RPCS3's network
			// setting. With it disconnected the link is down: lv1 picks the PHY's class by the chip's id (0x3ac450:
			// 0x35d3d0, 0x35d240, or 0x35d310 for a switch); each one's link, duplex and speed start at 0
			// (0x241340, 0x23e7a0, 0x2401f8) and only a link coming up sets them, a link going down clears them
			// (0x241264, 0x23e790). The speed method then succeeds with speed 0 (0x24115c, 0x23e644, 0x23fef0),
			// which is no bit (0x244d64..0x244d7c): the call succeeds with no bit set.
			if (in[6] > 2)
			{
				gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
				return;
			}

			if (g_cfg.net.net_active != np_internet_status::disabled)
			{
				fmt::throw_exception("lv1_net_control(2): a link up (RPCS3's network enabled) is not implemented");
			}

			gpr[3] = LV1_SUCCESS;
			gpr[4] = 0;
			gpr[5] = 0;
			return;
		}
		case 4:
		{
			// The VLAN id of a traffic class (0x244dd8): NO_ENTRY without an argument when bit 0 of +0x20 of the
			// device is set, which it is not (the device is created and opened with 0 there, 0x23df80, 0x23e058);
			// then a table by v1 (0x244e14), ILLEGAL for the others. Index 5 depends on the byte at +0x1c, not
			// followed.
			const u64 index = in[6];
			const u64 vlan =
				index == 1 ? 0x124 : index == 2 ? 0x126 : index == 3 ? 0x127 : index == 4 ? 0x123 :
				index == 0x10 ? 0x120 : index == 0x11 ? 0x121 : index == 0x12 ? 0x122 : index == 0x13 ? 0x105 : index == 0x14 ? 0x100 : 0;

			if (index == 5)
			{
				fmt::throw_exception("lv1_net_control(4, 5): the device byte at +0x1c has not been followed");
			}

			if (!vlan)
			{
				gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
				return;
			}

			gpr[3] = LV1_SUCCESS;
			gpr[4] = vlan;
			gpr[5] = 0;
			return;
		}
		case 7:
		{
			// Parameters for the wireless module (0x244be4): CONDITION_NOT_SATISFIED when the device has no
			// wireless module (the byte at +0x18 of its state), v1 above 3 ILLEGAL, then 0x24fccc queues a command
			// with v1 and v2 for the module's firmware, BUSY unless the module's state (+0x20) is 1 (running).
			// ps2_emu sends it when its Bluetooth stack starts (0x102010, 0x1020a8, 0x1020ec: v1 1, v2 numbers
			// like 10005, 5625 and 11250, Bluetooth and wireless LAN sharing the 2.4 GHz band, it seems) and does
			// not look at the result.
			// APPROXIMATION: the model has no wireless module firmware. The CECHA01 has the module; its state
			// when the PS2 partition runs has not been followed, and the call answers as with the module not
			// running (BUSY), which changes nothing for ps2_emu.
			if (in[6] > 3)
			{
				gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
				return;
			}

			gpr[3] = lv1_status(LV1_BUSY);
			return;
		}
		default: break;
		}

		fmt::throw_exception("lv1_net_control(): code %u is not implemented", code);
	}
	case 210:
	{
		// lv1_gpu_open(arg) (lv1 4.93 0x20e908 -> 0x20c548). With sys.lv1.rsxenable at most 1 lv1 answers
		// NO_ENTRY (0x20c590); a retail console, whose games use the RSX, has it above 1. lv1 then refuses
		// with BUSY while a partition owns the device (0x20c5b8) and otherwise creates the device object for
		// the partition (0x20be10) and succeeds. sys.boot.gos above 3 would make it ILLEGAL (0x20e964); ==3
		// only sets a flag (0x20ec90) that later calls check.
		lv1.notice("lv1_gpu_open(arg=0x%x)", in[3]);

		// The thread of the RSX's video input (lv1_video_in_field)
		g_fxo->need<lv1_video_in>();
		g_fxo->need<named_thread<lv1_video_in_thread>>();

		std::lock_guard lock(lv1s.mutex);

		if (lv1s.gpu_opened)
		{
			gpr[3] = lv1_status(LV1_BUSY);
			return;
		}

		// The device object (0x20be10) creates lv1's RSX memory manager, which is global (0x363f10) and made
		// by the first lv1_gpu_open since lv1 started: the PS2 mode is booted from lv0 (the syscon byte behind
		// sys.boot.gos), so this partition is the first. The manager (0x2124a8 -> 0x211a90) maps into the
		// partition, in this order, the local memory but its last 2 MB with 1 MB pages (0x211b98), resource
		// 0xb (0xc000 bytes of host memory, 0x211be4) and resource 0xa (0x40000 bytes in the last 2 MB,
		// 0x211c08) of its static table (0x35ba60); then the FIFO (0x21ca70) maps 0x20000 bytes of the RSX
		// registers at 0xc00000 (0x21cc34). Each mapping takes an address from the partition's allocator
		// (0x2dd46c). The local memory is 256 MB on every PS3 (psdevwiki, RSX); lv1 reads it from the bus
		// object (vtable +0x60, 0x21252c).
		constexpr u64 local_memory_size = 256ull << 20;
		constexpr u64 local_reserved = 0x200000;

		const auto map = [&](u64 size, lv1_state::gpu_region_kind kind, u64 rsx_offset)
		{
			const u64 lpar_addr = lpar_allocate(lv1s, "lv1_gpu_open()", size);
			lv1s.gpu_regions.emplace(lpar_addr, lv1_state::gpu_region{size, kind, umax, rsx_offset});
			return lpar_addr;
		};

		lv1s.gpu_local_memory_lpar = map(local_memory_size - local_reserved, lv1_state::gpu_region_kind::local_memory, 0);
		lv1s.gpu_driver_host_lpar = map(0xc000, lv1_state::gpu_region_kind::driver_host, 0);
		lv1s.gpu_driver_local_top_lpar = map(0x40000, lv1_state::gpu_region_kind::driver_local_top, 0);
		lv1s.gpu_fifo_lpar = map(0x20000, lv1_state::gpu_region_kind::registers, 0xc00000);

		// The manager's local memory bitmap: base the partition address, units of 1 MB (0x211c1c..0x211c78)
		lv1s.gpu_local_units.assign((local_memory_size - local_reserved) >> 20, false);

		lv1s.gpu_opened = true;
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 217:
	{
		// lv1_gpu_context_allocate(memory_handle, flags) -> context_handle, lpar_dma_control, lpar_driver_info,
		// lpar_reports, reports_size (lv1 4.93 0x20f5bc -> 0x21519c -> 0x214eb8). The memory object has to
		// exist (0x211608, else ILLEGAL at 0x20f860); a device has three context slots (0x20f9e0, then
		// RESOURCE_SHORTAGE) and lv1 sixteen (0x2151e0). The outputs, for the first context of a fresh
		// driver, where every bitmap involved is empty:
		// - the handle is the global slot ^ 0x55555555 (0x214ec8);
		// - lpar_dma_control is the FIFO window of lv1_gpu_open plus the channel << 12 (0x213b7c -> 0x221210
		//   -> 0x21b5e4), the channel the first free of four (0x220ed4 on the bitmap made at 0x20be7c);
		// - lpar_driver_info is resource 0xb (host memory) plus the first free of its three 0x4000 blocks
		//   (0x2146f4, bitmap made at 0x211ea4, host to partition address at 0x2147a8..0x2147cc);
		// - lpar_reports is resource 0xa plus the first free of its four 0x10000 blocks, reports_size the
		//   block (0x2143e0, bitmap made at 0x211cac, 0x214478).
		// The context also takes the I/O segment 0x80000000 + channel << 28 among those a boot initializer
		// reserved for it (0x214dac with flag 1 = an already reserved segment, 0x2d9ba8), which leaves the
		// segment table as it is. The context's other resources (0x214040, 0x212f78, ...) are not visible to
		// the partition; a second context has not been followed.
		const u64 memory_handle = in[3];
		const u64 flags = in[4];
		lv1.notice("lv1_gpu_context_allocate(memory_handle=0x%x, flags=0x%x)", memory_handle, flags);

		std::unique_lock lock(lv1s.mutex);

		if (!lv1s.gpu_opened)
		{
			fmt::throw_exception("lv1_gpu_context_allocate(): the RSX has not been opened");
		}

		if (memory_handle != (0 ^ 0x5a5a5a5a) || !lv1s.gpu_memory_slots[0])
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
			return;
		}

		if (lv1s.gpu_context_allocated)
		{
			fmt::throw_exception("lv1_gpu_context_allocate(): a second context has not been followed");
		}

		// The flags select other paths of the context set-up (0x214ec0..0x214f6c)
		if (flags)
		{
			fmt::throw_exception("lv1_gpu_context_allocate(): flags 0x%x have not been followed", flags);
		}

		lv1s.gpu_context_allocated = true;

		const u64 channel = 0;
		const u64 context_handle = 0 ^ 0x55555555;
		const u64 dma_control = lv1s.gpu_fifo_lpar + (channel << 12);
		const u64 driver_info = lv1s.gpu_driver_host_lpar;
		const u64 reports = lv1s.gpu_driver_local_top_lpar;
		const u64 reports_size = 0x10000;

		// The context is the emulator's RSX's: its FIFO control, driver information and reports are the
		// memory behind those three addresses
		lock.unlock();
		lv1_gpu_context context{};

		if (!lv1_gpu_allocate_context(caller_cpu(caller, "lv1_gpu_allocate_context"), flags, context))
		{
			fmt::throw_exception("lv1_gpu_context_allocate(): the emulator's RSX did not give a context");
		}

		lock.lock();
		lv1s.gpu_context_id = context.id;
		lv1s.gpu_regions.at(lv1s.gpu_fifo_lpar).vm_addr = context.dma_control;
		lv1s.gpu_regions.at(lv1s.gpu_driver_host_lpar).vm_addr = context.driver_info;
		lv1s.gpu_regions.at(lv1s.gpu_driver_local_top_lpar).vm_addr = context.reports;
		lock.unlock();

		lv1.notice("lv1_gpu_context_allocate() -> handle 0x%x, dma_control 0x%x, driver_info 0x%x, reports 0x%x (0x%x)", context_handle, dma_control, driver_info, reports, reports_size);
		gpr[3] = LV1_SUCCESS;
		gpr[4] = context_handle;
		gpr[5] = dma_control;
		gpr[6] = driver_info;
		gpr[7] = reports;
		gpr[8] = reports_size;
		return;
	}
	case 214:
	{
		// lv1_gpu_memory_allocate(size, arg2, arg3, arg4, arg5) -> memory_handle, lpar_addr (lv1 4.93 0x20ec9c
		// -> 0x212178). A size of 0 means the local memory but 2 MB (0x20ef00). lv1 takes the first free of
		// its 16 memory objects (0x2121bc) and five resources from bitmaps, first fit (0x217538): the local
		// memory in units of 1 MB (the size has to be a whole number of them, 0x212250), and arg2 to arg5 in
		// their own units. The handle is the object's slot ^ 0x5a5a5a5a (0x21238c) and the address the local
		// memory's partition address plus the offset of the block (0x21237c, 0x20efac). Anything that fails
		// answers ILLEGAL (0x20f010). The four other bitmaps are only followed for a first allocation.
		const u64 size = in[3];
		lv1.notice("lv1_gpu_memory_allocate(size=0x%x, 0x%x, 0x%x, 0x%x, 0x%x)", size, in[4], in[5], in[6], in[7]);

		std::unique_lock lock(lv1s.mutex);

		if (!lv1s.gpu_opened)
		{
			fmt::throw_exception("lv1_gpu_memory_allocate(): the RSX has not been opened");
		}

		if (!size || size % (1ull << 20))
		{
			fmt::throw_exception("lv1_gpu_memory_allocate(): a size of 0x%x has not been followed", size);
		}

		if (std::find(lv1s.gpu_memory_slots.begin(), lv1s.gpu_memory_slots.end(), true) != lv1s.gpu_memory_slots.end())
		{
			fmt::throw_exception("lv1_gpu_memory_allocate(): a second allocation has not been followed");
		}

		const u64 units = size >> 20;
		auto& bitmap = lv1s.gpu_local_units;
		u64 first = umax;

		for (u64 i = 0; i + units <= bitmap.size(); i++)
		{
			if (std::all_of(bitmap.begin() + i, bitmap.begin() + i + units, [](bool used) { return !used; }))
			{
				first = i;
				break;
			}
		}

		if (first == umax)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
			return;
		}

		std::fill(bitmap.begin() + first, bitmap.begin() + first + units, true);
		lv1s.gpu_memory_slots[0] = true;
		lv1s.gpu_memory_size = size;
		lv1s.gpu_memory_tiles = in[6];

		const u64 handle = 0 ^ 0x5a5a5a5a;
		const u64 lpar_addr = lv1s.gpu_local_memory_lpar + (first << 20);

		// The block is the emulator's RSX's local memory
		lock.unlock();
		const u32 local_memory = lv1_gpu_allocate_local_memory(caller_cpu(caller, "lv1_gpu_allocate_local_memory"), static_cast<u32>(size));

		if (!local_memory)
		{
			fmt::throw_exception("lv1_gpu_memory_allocate(): the emulator's RSX did not give 0x%x bytes of local memory", size);
		}

		lock.lock();
		lv1s.gpu_regions.at(lv1s.gpu_local_memory_lpar).vm_addr = local_memory - static_cast<u32>(first << 20);
		lock.unlock();

		lv1.notice("lv1_gpu_memory_allocate() -> handle 0x%x, lpar_addr 0x%x", handle, lpar_addr);
		gpr[3] = LV1_SUCCESS;
		gpr[4] = handle;
		gpr[5] = lpar_addr;
		return;
	}
	case 212:
	{
		// lv1_gpu_device_map(dev_id) -> lpar_addr, lpar_size (lv1 4.93 0x20db58 -> 0x20b4b0). Only when lv1's
		// flag 0x363f08 is set (lv1_gpu_open sets it for sys.boot.gos == 3, 0x20ec90) does lv1 restrict the
		// ids (0x20db98: 1, 2, 5, and 9 and 11 with another flag; others answer success without mapping).
		// sys.boot.gos is a syscon value lv0 passes (lv0 0x80072d0 -> 0x8002810: block 0xff byte 0 & 3); it
		// cannot be 3 on a console that runs ps2_emu, which maps devices 6 and 7 into its address space
		// (0x45890..0x458b4) and reads the video input registers of device 6 there (0x50100200). A device
		// already mapped is a DUPLICATE (0x20b4f8). Each device is a window of the RSX registers (the bus
		// object's base, vtable +0x48) put into the partition with 4 KB pages (0x2dd46c -> 0x2dce84, whose
		// address comes from the partition's allocator, 0x2dbfb4 -> 0x2cec78).
		const u64 gpu_dev_id = in[3];
		lv1.notice("lv1_gpu_device_map(dev_id=%u)", gpu_dev_id);

		// Offset and size of the window of each device (0x20b590 table)
		static constexpr std::array<std::pair<u64, u64>, 8> windows
		{{
			{0, 0}, {0, 0}, {0x80100, 0x8000}, {0, 0}, {0, 0}, {0x8a000, 0x1000}, {0x200000, 0x1000}, {0x600000, 0x10000},
		}};

		if (gpu_dev_id >= windows.size() || !windows[gpu_dev_id].second)
		{
			fmt::throw_exception("lv1_gpu_device_map(): device %u has not been followed", gpu_dev_id);
		}

		std::lock_guard lock(lv1s.mutex);

		if (!lv1s.gpu_opened)
		{
			fmt::throw_exception("lv1_gpu_device_map(): the RSX has not been opened");
		}

		for (const auto& [addr, region] : lv1s.gpu_regions)
		{
			if (region.gpu_dev_id == gpu_dev_id)
			{
				gpr[3] = lv1_status(LV1_DUPLICATE_ENTRY);
				return;
			}
		}

		const auto [rsx_offset, size] = windows[gpu_dev_id];
		const u64 lpar_addr = lpar_allocate(lv1s, "lv1_gpu_device_map()", size);
		lv1s.gpu_regions.emplace(lpar_addr, lv1_state::gpu_region{size, lv1_state::gpu_region_kind::registers, gpu_dev_id, rsx_offset});

		lv1.notice("lv1_gpu_device_map() -> lpar_addr 0x%x, size 0x%x", lpar_addr, size);
		gpr[3] = LV1_SUCCESS;
		gpr[4] = lpar_addr;
		gpr[5] = size;
		return;
	}
	case 221:
	{
		// lv1_gpu_context_iomap(context_handle, io, lpar_addr, size, flags) (lv1 4.93 0x20d060, Linux's name and
		// arguments): partition memory becomes reachable by the RSX at an offset of the context's I/O space.
		// lv1's flag 0x363f08 (sys.boot.gos == 3, see lv1_gpu_device_map) is clear, so: the context the handle
		// names among the device's three (0x20d330..0x20d368), ILLEGAL otherwise; then the context's method
		// 0x213998: the size, the offset and the address whole numbers of the context's I/O page (+72, 1 MB for a
		// context made with flags 0, 0x214efc) and the end within its I/O space (+64, 256 MB, 0x214c80), ILLEGAL
		// otherwise; flags 0 taken as 0xe000000000000000; then each page put in the I/O page table for ioid 1, the
		// RSX's, at the context's I/O segment (+48: 0x80000000 + channel << 28, see lv1_gpu_context_allocate)
		// through lv1's put_iopte (0x2d7e9c), whose failure is ILLEGAL and leaves the pages before it mapped.
		// The RSX then reads and writes that memory: the emulator's RSX through its I/O map.
		const u64 context_handle = in[3];
		const u64 io = in[4];
		const u64 lpar_addr = in[5];
		const u64 size = in[6];
		const u64 flags = in[7] ? in[7] : 0xe000000000000000;
		lv1.notice("lv1_gpu_context_iomap(context=0x%x, io=0x%x, lpar_addr=0x%x, size=0x%x, flags=0x%x)", context_handle, io, lpar_addr, size, in[7]);

		constexpr u64 io_page = 0x100000;
		constexpr u64 io_space = 0x10000000;
		constexpr u64 io_segment = 0x80000000;

		std::unique_lock lock(lv1s.mutex);

		if (!lv1s.gpu_context_allocated || context_handle != (0 ^ 0x55555555))
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
			return;
		}

		if (size % io_page || io % io_page || lpar_addr % io_page || io + size > io_space)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
			return;
		}

		// put_iopte's checks of the address and the flags (see lv1_put_iopte)
		u64 mapped = 0;

		while (mapped < size && !(flags & 0x07fffffffffff000) && lpar_page_owned(lv1s, lpar_addr + mapped, io_page))
		{
			for (u64 i = 0; i < io_page; i += 0x1000)
			{
				lv1s.iopte[io_segment + io + mapped + i] = {lpar_addr + mapped + i, 1};
			}

			mapped += io_page;
		}

		const u32 context_id = lv1s.gpu_context_id;
		std::optional<u64> memory{0};

		if (mapped)
		{
			if (lpar_addr + mapped <= lv1s.region0_size)
			{
				memory = lpar_addr;
			}
			else if (const auto found = memory_address(lv1s, lpar_addr))
			{
				memory = *found;
			}
			else
			{
				memory.reset();
			}
		}

		lock.unlock();

		if (!memory)
		{
			fmt::throw_exception("lv1_gpu_context_iomap(): the RSX reading partition memory at 0x%x outside the memory from address 0 is not implemented", lpar_addr);
		}

		if (mapped && lv1_gpu_iomap(caller_cpu(caller, "lv1_gpu_iomap"), context_id, io, *memory, mapped, flags) != LV1_SUCCESS)
		{
			fmt::throw_exception("lv1_gpu_context_iomap(): the emulator's RSX did not map 0x%x bytes at I/O offset 0x%x", mapped, io);
		}

		gpr[3] = mapped == size ? LV1_SUCCESS : lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
		return;
	}
	case 222:
	{
		// The call Linux does not name and ps2_emu.elf calls "rsx_context_iounmap" (lv1 4.93 0x20ced4): with lv1's
		// flag 0x363f08 clear it takes the RSX driver's lock, leaves it and succeeds; it maps nothing back.
		lv1.notice("lv1 hypercall 222(0x%x, 0x%x, 0x%x)", in[3], in[4], in[5]);
		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 225:
	{
		// lv1_gpu_context_attribute(context_handle, operation, p1, p2, p3, p4) (lv1 4.93 0x210acc, Linux's name and
		// arguments): the context the handle names among the device's (0x210d9c..0x210dd0), ILLEGAL otherwise,
		// then the operation. The ones ps2_emu sends, each a hardware change of the RSX that the emulator's RSX
		// makes as it does for the GameOS's sys_rsx_context_attribute, which passes the same operations on:
		// - 0x1 (0x211544 -> 0x2152d0): the FIFO's get and put (p1, p2); always succeeds;
		// - 0x101 (0x2111d0 -> 0x223510): head p1's display sync, p2 1 to 4; ILLEGAL for a head above 1 or another p2;
		// - 0x104 (0x211120 -> 0x213cc4): display buffer p1 (p2: width << 32 | height, p3: pitch << 32 | offset);
		//   always succeeds;
		// - 0x300 (0x211278 -> 0x216260): tile p1 of the context's memory object (p2: bank and region,
		//   p3: pitch and format); ILLEGAL for a region outside the object (p2 bits 48..62 << 16 against its size)
		//   or a tile past the object's tile slots (the fourth argument of lv1_gpu_memory_allocate).
		// Other operations have not been followed and stop.
		const u64 context_handle = in[3];
		const u32 operation = static_cast<u32>(in[4]);
		const u64 p1 = in[5], p2 = in[6], p3 = in[7], p4 = in[8];
		lv1.trace("lv1_gpu_context_attribute(context=0x%x, operation=0x%x, 0x%x, 0x%x, 0x%x, 0x%x)", context_handle, operation, p1, p2, p3, p4);

		u32 context_id = 0;

		{
			reader_lock lock(lv1s.mutex);

			if (!lv1s.gpu_context_allocated || context_handle != (0 ^ 0x55555555))
			{
				gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
				return;
			}

			context_id = lv1s.gpu_context_id;

			switch (operation)
			{
			case 0x1:
			case 0x104:
				break;
			case 0x101:
			{
				if (static_cast<u32>(p1) > 1 || static_cast<u32>(p2) - 1 > 3)
				{
					gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
					return;
				}

				break;
			}
			case 0x300:
			{
				// 0x216260 with p2's high word (0x211288): a negative one, and a negative p3 high word, take paths that
				// have not been followed (0x216620, 0x216698); the compression field of p3 (bits 26..29 of its low
				// word) in 0x1d80 another (0x216628)
				const u32 bank = static_cast<u32>(p2 >> 32);
				const u32 format = static_cast<u32>(p3);

				if (static_cast<s32>(bank) < 0 || static_cast<s32>(p3 >> 32) < 0 || ((format >> 26 & 0xf) <= 12 && (0x1d80 >> (format >> 26 & 0xf) & 1)))
				{
					fmt::throw_exception("lv1_gpu_context_attribute(0x300, 0x%x, 0x%x, 0x%x): this tile set-up has not been followed", p1, p2, p3);
				}

				if (u64{(bank >> 16) & 0x7fff} << 16 >= lv1s.gpu_memory_size || static_cast<u32>(p1) >= lv1s.gpu_memory_tiles)
				{
					gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
					return;
				}

				break;
			}
			default:
				fmt::throw_exception("lv1_gpu_context_attribute(): operation 0x%x has not been followed", operation);
			}
		}

		if (lv1_gpu_context_attribute(caller_cpu(caller, "lv1_gpu_context_attribute"), context_id, operation, p1, p2, p3, p4) != LV1_SUCCESS)
		{
			fmt::throw_exception("lv1_gpu_context_attribute(): the emulator's RSX did not take operation 0x%x (0x%x, 0x%x, 0x%x)", operation, p1, p2, p3);
		}

		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 228:
	{
		// lv1_gpu_attribute(attribute, p1, p2) (lv1 4.93 0x21027c, Linux's name and arguments). With lv1's flag
		// 0x363f08 clear, by attribute (0x210500..):
		// - 1 (0x210538 -> 0x223b54): head p1's value p2 at +44 of the display object, ILLEGAL for a head or a value
		//   above 1; lv1 reads it when it sets the display sync;
		// - 3 (0x2109e4 -> 0x223750): the display object's byte at +82, and with 0 the display sync of both heads set
		//   again; always succeeds;
		// - 0x100 (0x210878 -> 0x2191dc, the method +120 of the device's object at +16): RSX register 0x88280 + 4 * p1
		//   takes p2, for p1 in the mask 0xc00001c1, NOT_IMPLEMENTED otherwise. ps2_emu sets 7 and 8 for the audio
		//   block's signal unit (see lv1_audio_out) and does not look at the result.
		//   A p2 whose low 11 bits are not 1 is ILLEGAL for a partition whose object has the byte at +153 set
		//   (0x219200), which only hypercall 136 sets (0x29ae4c -> 0x30504c, by partition id) after the
		//   constructor clears it (0x2ccb0c); ps2_emu does not make that call, so the byte is clear.
		// Other attributes have not been followed and stop.
		const u64 attribute = in[3], p1 = in[4], p2 = in[5];
		lv1.notice("lv1_gpu_attribute(0x%x, 0x%x, 0x%x, 0x%x, 0x%x)", attribute, p1, p2, in[6], in[7]);

		std::lock_guard lock(lv1s.mutex);

		if (!lv1s.gpu_opened)
		{
			fmt::throw_exception("lv1_gpu_attribute(): the RSX has not been opened");
		}

		switch (attribute)
		{
		case 1:
		{
			if (static_cast<u32>(p1) > 1 || static_cast<u32>(p2) > 1)
			{
				gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE);
				return;
			}

			lv1s.gpu_head_attribute[static_cast<u32>(p1)] = static_cast<u32>(p2);
			break;
		}
		case 3:
		{
			lv1s.gpu_display_flag = p1 != 0;
			break;
		}
		case 0x100:
		{
			if (p1 > 31 || !((0xc00001c1u >> p1) & 1))
			{
				gpr[3] = lv1_status(LV1_NOT_IMPLEMENTED);
				return;
			}

			rsx_register_store(lv1s, 0x88280 + 4 * p1, static_cast<u32>(p2));
			break;
		}
		default:
			fmt::throw_exception("lv1_gpu_attribute(0x%x, 0x%x, 0x%x) has not been followed", attribute, p1, p2);
		}

		gpr[3] = LV1_SUCCESS;
		return;
	}
	case 178:
	case 179:
	{
		// lv1_pci_config_read(bus_id, pci_bus, pci_dev, pci_fun, offset, size) -> value (lv1 4.93 0x3063cc ->
		// 0x2361c0) and lv1_pci_config_write(..., size, value) (0x306190 -> 0x235fa0). Bus above 4, pci_bus,
		// pci_dev or pci_fun above 0xff, an offset above 0xff (0xfff on bus 3) and a size other than 1, 2 or 4
		// are illegal arguments 1 to 6. Only buses 2 and 3 have configuration space: 1 and 4 are an
		// ACCESS_VIOLATION of the first argument, others no entry. A size 2 or 4 access has to be aligned
		// (argument 6). A write to 0x10..0x3f, the BARs, is an ACCESS_VIOLATION of the offset (0x23605c). A
		// function the PCI host does not list is NO_ENTRY (and -1 for a read). The access then goes to the chip.
		const bool write = code == 179;
		const u64 bus_id = in[3], pci_bus = in[4], pci_dev = in[5], pci_fun = in[6], offset = in[7], size = in[8];
		const u64 value = in[9];
		lv1.notice("lv1_pci_config_%s(bus_id=%u, %u:%u.%u, offset=0x%x, size=%u, value=0x%x)", write ? "write" : "read", bus_id, pci_bus, pci_dev, pci_fun, offset, size, value);

		if (bus_id > 4) { gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 1); return; }
		if (pci_bus > 0xff) { gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 2); return; }
		if (pci_dev > 0xff) { gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 4); return; }
		if (pci_fun > 0xff) { gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 8); return; }
		if (offset > (bus_id == 3 ? 0xfffu : 0xffu)) { gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 0x10); return; }
		if (size != 1 && size != 2 && size != 4) { gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 0x20); return; }

		if (bus_id == 1 || bus_id == 4)
		{
			gpr[3] = lv1_status(LV1_ACCESS_VIOLATION, 1);
			return;
		}

		if (bus_id != 2 && bus_id != 3)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		if (offset & (size - 1))
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 0x20);
			return;
		}

		if (write && offset >= 0x10 && offset <= 0x3f)
		{
			gpr[3] = lv1_status(LV1_ACCESS_VIOLATION, 0x10);
			return;
		}

		// Both buses take the same path (0x235074 or 0x232aa4 the host, then 0x231fcc its list of enumerated
		// functions by bus, device and function): bus3's host enumerated no device on a CECHA01 (the repository
		// lists none), so every function of it is unlisted
		if (bus_id == 3 || pci_bus != ps2_chip_pci_bus || pci_dev != ps2_chip_pci_dev || pci_fun != ps2_chip_pci_fun)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY);
			gpr[4] = write ? 0 : u64{umax};
			return;
		}

		std::lock_guard lock(lv1s.mutex);

		if (write)
		{
			// The chip's side of a write (the command register at 4, latency at 0xc) is not modelled beyond
			// keeping the value
			lv1s.ps2_chip_config_writes[offset] = value;
			gpr[3] = LV1_SUCCESS;
			return;
		}

		// The chip's configuration space: only the vendor and device id are known (ps2_emu's comparison)
		if (offset != 0 || size != 4)
		{
			fmt::throw_exception("lv1_pci_config_read(): offset 0x%x (%u bytes) of the PS2 chip is not known", offset, size);
		}

		gpr[3] = LV1_SUCCESS;
		gpr[4] = ps2_chip_pci_id;
		return;
	}
	case 116:
	{
		// lv1_allocate_io_segment(ioas_id, seg_size, io_pagesize) -> ioif_addr (lv1 4.93 0x2da1f0 -> 0x2d9d20,
		// runtime-registered). Space 0 is the only one (0x2d9d38). The size has to be below 1 << 35 (the
		// space's log2 size, 0x2d945c) and at most 256 MB (0x2d9e68), the page 12, 16, 20 or 24 (0x2d9e74,
		// 0x2b9db0). lv1 takes the lowest free segment of the space and gives it back if it is above 7
		// (0x2d9548..0x2d960c), which it reports as BUSY (0x2d9bd4, 0x2d9f08). The address is the segment
		// number << 28 (0x2da0fc).
		const u64 ioas_id = in[3];
		const u64 seg_size = in[4];
		const u64 io_pagesize = in[5];
		lv1.notice("lv1_allocate_io_segment(ioas_id=%u, seg_size=0x%x, io_pagesize=%u)", ioas_id, seg_size, io_pagesize);

		if (ioas_id != 0)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		if (seg_size >= 1ull << 35 || seg_size > 1ull << 28)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 2);
			return;
		}

		if (io_pagesize != 12 && io_pagesize != 16 && io_pagesize != 20 && io_pagesize != 24)
		{
			gpr[3] = lv1_status(LV1_ILLEGAL_PARAMETER_VALUE, 4);
			return;
		}

		// The segment object then sizes its I/O page table from the size and the page (0x2d9868), which has
		// only been followed for a whole number of pages
		if (!seg_size || seg_size % (1ull << io_pagesize))
		{
			fmt::throw_exception("lv1_allocate_io_segment(): a size of 0x%x with pages of 1 << %u has not been followed", seg_size, io_pagesize);
		}

		std::lock_guard lock(lv1s.mutex);

		u64 segment = 0;

		while (lv1s.io_segments.contains(segment))
		{
			segment++;
		}

		if (segment > 7)
		{
			gpr[3] = lv1_status(LV1_BUSY);
			return;
		}

		lv1s.io_segments.emplace(segment);
		lv1s.guest_io_segments.emplace(segment << 28, lv1_state::io_segment{seg_size, static_cast<u32>(io_pagesize)});

		lv1.notice("lv1_allocate_io_segment() -> ioif_addr 0x%x", segment << 28);
		gpr[3] = LV1_SUCCESS;
		gpr[4] = segment << 28;
		return;
	}
	case 118:
	{
		// lv1_allocate_ioid(ioas_id) -> ioid (lv1 4.93 0x2d7de8, runtime-registered): lv1 creates a single I/O
		// address space, 0 (0x2d945c), so any other id has no entry (0x2d7e18). The ioid is the lowest free one
		// of the space (0x2d7a14). The ioids already in use depend on the south bridge revision
		// (initial_ioids). ps2_emu only hands the ioid back to lv1_release_ioid when it shuts the
		// RSX down (0x45ae4).
		const u64 ioas_id = in[3];
		lv1.notice("lv1_allocate_ioid(ioas_id=%u)", ioas_id);

		if (ioas_id != 0)
		{
			gpr[3] = lv1_status(LV1_NO_ENTRY, 1);
			return;
		}

		std::lock_guard lock(lv1s.mutex);

		u64 ioid = 0;

		while (lv1s.ioids.contains(ioid))
		{
			ioid++;
		}

		lv1s.ioids.emplace(ioid);
		lv1s.guest_ioids.emplace(ioid);

		lv1.notice("lv1_allocate_ioid() -> ioid %u", ioid);
		gpr[3] = LV1_SUCCESS;
		gpr[4] = ioid;
		return;
	}
	default: break;
	}

	// A call that has not been investigated is not answered: any value made up here would be read by
	// the guest as the hypervisor's word.
	fmt::throw_exception("lv1 hypercall %u is not implemented (r3=0x%x, r4=0x%x, r5=0x%x, r6=0x%x, r7=0x%x, r8=0x%x, r9=0x%x, r10=0x%x, lr=0x%x)",
		code, in[3], in[4], in[5], in[6], in[7], in[8], in[9], in[10], caller.ppu ? caller.ppu->lr : 0);
}

std::array<u64, 8> lv1_gameos_hypercall(u64 code, std::initializer_list<u64> args)
{
	if (args.size() > 8)
	{
		fmt::throw_exception("lv1_gameos_hypercall(%u): %u arguments", code, args.size());
	}

	std::array<u64, 11> in{};
	std::copy(args.begin(), args.end(), in.begin() + 3);

	// Results the call does not set come back 0, as from lv1_hypercall
	u64 gpr[32]{};
	lv1_caller caller{nullptr, gpr, umax};
	lv1_call(caller, code, in);

	std::array<u64, 8> out;
	std::copy(gpr + 3, gpr + 11, out.begin());
	return out;
}

void lv1_hypercall(ppu_thread& ppu)
{
	// The hypervisor call ABI: the call number in r11, arguments from r3, status returned in r3 and further
	// results in r4 onwards (Linux arch/powerpc/include/asm/lv1call.h). lv1 4.93's vector clears the 128-byte
	// block of its per-thread data that holds r3 to r10 for the return (dcbz at 0xc08) and reloads them all
	// from it on the way out (0x1040..0x1068), so a result register a call does not set comes back 0. The calls
	// registered at boot are the exception: their trampoline copies r4 to r10 into that block from its own
	// stack frame (0x2c8b14), leaving there whatever the stack held in the ones the handler does not set. The
	// model gives 0 for those too; ps2_emu.elf only reads the results those calls set (lv1.md).
	const u64 code = ppu.gpr[11];
	const std::array<u64, 11> in{0, 0, 0, ppu.gpr[3], ppu.gpr[4], ppu.gpr[5], ppu.gpr[6], ppu.gpr[7], ppu.gpr[8], ppu.gpr[9], ppu.gpr[10]};

	for (u32 i = 4; i <= 10; i++)
	{
		ppu.gpr[i] = 0;
	}

	lv1_caller caller{&ppu, ppu.gpr, ppu.supervisor->hw_thread};
	lv1_call(caller, code, in);

	// The way out (0xfc0..0x107c): lv1 returns with hrfid to the SRR0 and MSR the sc saved, which it leaves in
	// r11 and r12, and with LR at 0x1028 from its own call to 0x1240. If a raised plug of the thread is
	// unmasked and the caller had MSR[EE] set, it enters the partition's External interrupt vector instead
	// (0x18e0), the way it delivers every virtual interrupt (ppu_supervisor_interrupt), and r11 and r12 hold
	// that vector and MSR; with MSR[EE] clear it leaves the interrupt for when the guest enables it (LPCR[MER]).
	// r0 (the TSRL lv1 saved), CTR, XER and CR fields 0, 1 and 5 to 7 are left as they were: lv1's own code
	// leaves values there that the guest does not use (lv1.md).
	auto& lv1s = g_fxo->get<lv1_state>();
	auto& sv = *ppu.supervisor;
	bool pending = false;

	// Every call runs its handler with MSR[EE] set (0x27a0 and mtmsrd around it, or the trampoline 0x2c89cc for
	// the calls registered at boot), so a Decrementer exception of the thread that exists meanwhile is taken
	// by lv1, which notes it and parks DEC at 0x7fffffff (0x2c632c..0x2c637c). On the way out it then writes 0 to
	// DEC for the guest to take it right after, from a call at 0x1050 that leaves LR at 0x1054 (0x1094).
	const u64 timebase = lv1_timebase();
	ppu.lr = 0x1028;

	if (sv.dec_exception(timebase))
	{
		sv.write_dec(0, timebase);
		ppu.lr = 0x1054;
	}

	{
		std::lock_guard lock(lv1s.mutex);
		const auto& irq = lv1s.irq[sv.hw_thread];

		for (u32 i = 0; i < 4; i++)
		{
			pending |= (irq.status[i] & irq.enabled(i)) != 0;
		}
	}

	const u64 return_addr = ppu.cia + 4;

	if (pending && (sv.msr & ppu_msr::ee))
	{
		ppu_supervisor_interrupt(ppu, 0x500, return_addr);
		ppu.gpr[11] = 0x500;
		ppu.gpr[12] = sv.msr;
		return;
	}

	ppu.gpr[11] = return_addr;
	ppu.gpr[12] = sv.msr & ~ppu_msr::srr1_cause_bits;
	ppu.cia = static_cast<u32>(return_addr);
}
