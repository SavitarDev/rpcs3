# lv1 guest operating system model

`ps2_emu.self`, the PlayStation 2 emulator of the CECHA01, is not a GameOS process. lv1 boots it as the
operating system of its own logical partition, in place of the GameOS kernel. This document is the reference
for the model of lv1 that lets RPCS3 do the same: what each hypervisor call (`sc 1`) of the guest's two PPE
threads answers, and where in lv1 that answer was read. `STATUS.md` says what runs; `PS2_CORE_INTEGRATION.md`
describes the PS2 bridge and the interface of the EE+GS core behind it.

## How to read this document

The sections follow the order in which ps2_emu meets each part of the hypervisor while it boots. A section's
title names the hypervisor calls it covers by number (`asm/lv1call.h` of Linux has the names). Addresses are
those of the decrypted 4.93 images; "Sources" below says how each image is obtained and how it is cited.

The model has three kinds of content, and the code marks each of them:

| Standing | In the code | In this document |
| --- | --- | --- |
| Followed: the answer was read from lv1, from ps2_emu or from a public source | a comment citing the address or the document | every section up to "Not determined yet" |
| Approximation: a value those sources do not fix for a CECHA01, kept as small as possible | `APPROXIMATION`, or `DERIVED WITH PUBLIC FACTS` | "Approximations" |
| Proof of concept: written to reach a game on screen, from ps2_emu's side of an interface and from what was observed | `PROOF OF CONCEPT` | "Proof of concept" |

What is none of the three is not answered: a call, a value or a register that has not been determined throws
("not implemented", "not determined") and the emulation stops there. "Not determined yet" lists those stops.

## Where the code is

Under `rpcs3/Emu/Cell/lv1/` unless a path is given:

| File | What it holds |
| --- | --- |
| `lv1_guest_os.cpp` | loading the guest's image and creating its threads the way lv1 does |
| `lv1.h`, `lv1.cpp` | the partition's state and the hypervisor calls: interrupts, address spaces, the repository, device mapping, logical SPEs, the virtual UART, storage, PCI, the RSX's registers, video input and audio block |
| `lv1_gpu.h`, `lv1_gpu.cpp` | the RSX calls served by the emulator's `sys_rsx` |
| `lv1_usb.h`, `lv1_usb.cpp` | the OHCI and EHCI host controllers |
| `lv1_usb_ds3.cpp`, `lv1_usb_bt.cpp`, `lv1_usb_hub.cpp` | the USB devices: a DualShock 3, the Bluetooth module and the internal hub |
| `lv1_bdvd.h`, `lv1_bdvd.cpp` | the BD drive: its own answers, a host optical drive, a folder, an image |
| `lv1_iso9660.h`, `lv1_iso9660.cpp` | the ISO 9660 volume a folder is served as; a disc image |
| `lv1_flash.h`, `lv1_flash.cpp` | the flash's layout, and its region 2 made from `/dev_flash` |
| `ps2_bridge.h`, `ps2_bridge.cpp` | the PS2 bridge and the loading of the EE+GS core |
| `ps2_chip_interface.h` | the interface an EE+GS core implements (MIT) |
| `rpcs3/Emu/Cell/PPUThread.cpp`, `PPUInterpreter.cpp`, `PPUTranslator.cpp` | the guest's supervisor state, its address translation and interrupts |
| `rpcs3/Emu/Cell/SPUThread.cpp`, `RawSPUThread.cpp` | logical SPEs on raw SPUs |
| `rpcs3/Emu/RSX/rsx_methods.cpp` | what ps2_emu's libgcm sends that GameOS titles do not |
| `rpcs3/Emu/Cell/lv2/lv2_lv1.cpp`, `lv2_lv1.h` | the GameOS (lv2 4.93) on lv1: its interrupt core, the storage event listener, one lv1 wrapper per storage device, the storage manager and the kernel side of the config service, under `sys_storage` |

## The EE+GS core

The PS2 bridge puts the Emotion Engine and the Graphics Synthesizer behind it into a separate library,
`ps2_chip.dll`, loaded from the emulator's folder when the bridge is first enabled. Any core that exports the
functions of `ps2_chip_interface.h` (MIT) with its interface version can be that library; the interface describes
the hardware at the bridge (the memory it reaches, its registers, its interrupts and the GS's video signal), not
any implementation. The library is not part of this repository and is not distributed with the emulator: a core
is built and released on its own, under its own licence. Without it the bridge has nothing behind it and the
PS2 mode does not start.

## Sources

Every followed answer is taken from one of these sources, cited in the code comments:

- **lv1 4.93** (`lv1 4.93 0x...`): `lv1.self` from the `CORE_OS_PACKAGE.pkg` of the official 4.93 update,
  decrypted locally with the keys RPCS3 already carries (`SCEPKG_ERK`/`SCEPKG_RIV` for the package, the
  LV1 SELF keys for `lv1.self`). The hypercall dispatcher at 0xc00 indexes a 256-entry table at 0x372d08.
  Most handlers are registered from a static list at 0x3c2340 (`{number, descriptor}`, the descriptor
  pointers being stored by static initializers); the rest are registered at boot through 0x2c8b90 (arrays
  at 0x361db8, 0x362060, 0x3621a0, 0x362258, 0x3623d0, 0x363890 and 0x363980).
- **lv1's processes** (`lparmgr 0x...`, `SLL 0x...`): lv1 carries seven process images in its data segment
  from 0x5f00e8 (file offset 0x1f00e8). Processes 1 to 6 are each preceded by a 0x3f0-byte block that starts
  with a copy of their ELF header and program headers; the image itself is the ELF that follows the block,
  and its addresses are the ones cited. Process 1 is the System Manager with lparmgr, process 6 the Secure
  LPAR Loader (SLL), which loads a partition's operating system image.
- **ps2_emu.elf** (`ps2_emu.elf 0x...`): how the guest calls and what it does with the results.
- The Linux PS3 platform code written by Sony (`arch/powerpc/platforms/ps3`, `asm/lv1call.h`), PowerPC
  Operating Environment Architecture Book III v2.02, Cell Broadband Engine Registers v1.5, and psdevwiki.

This is the rule for everything up to the section "Proof of concept", which lists where it was set
aside. Under it there are no tolerated divergences: a call, or a value, that has not been determined from these
sources stops the emulation with "not implemented" or "not determined" instead of being answered: a made-up value
would be read by the guest as the hypervisor's word. The list of what is still undetermined is at the end.

The partition's timebase counts at the console's 79.8 MHz (`lv1_timebase()`): the repository gives that
frequency as `be.0.tb_clk` (0x4c1a6c0, a fortieth of the 3.192 GHz of `be.0.nclk`) and Linux sets its
timebase from that node. GameOS processes keep RPCS3's own 80 MHz timebase, which this work does not touch.

## Status codes and registers

lv1 returns a 32-bit status in the low word of r3, zero-extended; when it refuses an argument, bit n - 1 of
the high word names the nth argument (`0x1ffffffef` is `LV1_ILLEGAL_PARAMETER_VALUE` for the first one).
Further results go in r4 onwards. `lv1_status()` builds that encoding.

The hypercall vector clears, with `dcbz` at 0xc08, the 128-byte block of its per-thread data from which it
reloads r3 to r10 on the way out (0x1040..0x1068), so every result register a call does not set is 0. It
returns with `hrfid` to the SRR0 and MSR the `sc` saved, which it leaves in r11 and r12, and with LR at
0x1028 from its own call to 0x1240. If a raised plug of the calling thread is unmasked and the caller had
MSR[EE] set, lv1 does not return but enters the External interrupt vector (0x18e0), with r11 and r12 holding
that vector and MSR.

Every call runs its handler with MSR[EE] set (0x27a0 and an `mtmsrd` around it, or the trampoline of the
calls registered at boot). A Decrementer exception of the thread that exists meanwhile is therefore taken by
lv1, which notes it and parks DEC at 0x7fffffff (0x2c632c..0x2c637c); on the way out it writes 0 to DEC, so the
guest takes the interrupt right after, from a call at 0x1050 that leaves LR at 0x1054 (0x1094).

Where the model does not reproduce lv1, and why the guest cannot tell:

- r0 (the TSRL lv1 saved), CTR, XER and CR fields 0, 1 and 5 to 7 keep what lv1's own code left there, which
  depends on the handler's path. The model leaves them as they were.
- The calls registered at boot (0, 6, 13, 15, 90 to 93, 105 to 112, 116 to 119, 122 to 126, 135, 136, 182,
  183, 231) go through a trampoline (0x2c89cc) that copies r4 to r10 into the return block from its own stack
  frame (0x2c8b14) without initialising them, so a result its handler does not set is whatever that stack
  held. The model gives 0.

Checked over ps2_emu.elf's 259 `sc 1` sites with a liveness walk that follows both sides of each branch and
the direct calls: after the calls registered at boot it reads r4 (and r5 after 0 and 91), only on success,
which are results the handlers set; lv1's r0, r11, r12, LR, CTR and XER are never read before being set. The
volatile CR fields reach only `mfcr` instructions in the prologues of 0x40b8, 0x1de84 and 0x1df14 and of the
functions the external interrupt handler calls through its table (0x3520..0x3728). Those save the whole CR
and put back fields 2 to 4 only (`mtcrf` masks 0x20, 0x10, 0x08), so the saved bits of fields 0, 1 and 5 to 7
are never used again.

## Virtual interrupt delivery

lv1 delivers a partition's External interrupts itself, on its way back to the partition after an interrupt
of its own (0x1870) or at the end of a hypervisor call (0x18e0): SRR0 and SRR1 as the hardware would set
them, and an MSR that keeps bits 0:47 of SRR1 with SF set, which keeps VEC and clears ME where the
architected interrupt does the opposite. The vector is 0x500 for every partition thread (0x2c3dc8). With
MSR[EE] clear it sets LPCR[MER] and the interrupt comes when the guest enables it.

## The partition

How lparmgr builds the `PS2_LPAR` partition (its `SCE_CELLOS_SYSTEM_MGR_PS2` class, 0x8001e364, chosen at
0x8001d0f8 when the hardware configuration word says the console has the PlayStation 2 chips) and how the
SLL loads `ps2_emu.self` into it, as far as lv1 is concerned:

1. `construct_logical_partition` (PMI 0x10009, 0x8001cd58).
2. `allocate_memory(lpar, 1 << 0x1a, 0x1a, 0, 8)` (PMI 0x10000, 0x8001cd94): the partition's memory, see
   below.
3. The SLL reads the image into a buffer it allocates in the partition (`allocate_memory(lpar, size rounded up
   to 1 MB, 20, 0, 2)`, 0x80001600), maps the partition's memory through `/proc/partitions/N/mem`, has an
   isolated SPU decrypt the image into it (`auth_lv2`, with an SPE constructed in its own partition), and
   releases the buffer (PMI 0x1000e, 0x80001508).
4. PMI 0x10034 for each of the bits 2, 3, 5, 6 and 7 of the class's mask 0x37 << 56 (0x8001ca40), then
   `construct_logical_pu` (PMI 0x10005, 0x8001ca78), repository nodes, PMI 0x1002e and
   `activate_logical_pu` (PMI 0x10007, 0x8001cc78).

- Memory: 64 MB at logical partition address 0. `default.spp` (decrypted with the key the firmware's own
  `spp_verifier.self` holds) gives the `PS2_LPAR` partition the log2 memory size 0x1a at entry +0x148, where
  `PS3_LPAR` has 0x18, the 16 MB of a retail console's `bi.pu.1.rm_size`; lparmgr's partition record keeps it
  at +0x128 (0x8001e16c, the record's name being at +8 where the entry's is at +0x18). Flag 8 makes lv1's
  allocator place the region at address 0 without drawing on its counter (0x2dea14 -> 0x2cec78, 0x2cee3c).
  ps2_emu.elf lays its regions out downwards from 0x4000000 (0x47f8). The loader commits all of it.
- Object ids: lv1 hands out the lowest free id of the partition (0x2ca258), shared by its event receive
  ports, I/O interrupt outlets, address spaces, logical PUs, logical SPEs and performance monitors, the only
  classes built on the partition object constructor 0x2cc64c. The logical PU of step 4 takes id 0 (0x2e7754
  -> 0x2e0df8 with the target partition). No other step creates an object there: the other constructors are
  reached only from hypercalls, and from process calls that build the object in the caller's own partition
  (the event port core 0x2e24e8 and the SPE path through 0x300a28 take the current one). So the guest's first
  object gets id 1.
- Logical addresses: the allocator (0x2cec78) is built with its counter at 1 (0x2cef10) and hands out
  `(class << 42) | (n << class)`, class the rounded-up log2 of the size (12 up to 4 KB) and n the low
  42 - class bits of the counter, which it increments on every attempt; an address still in use makes it try
  the next one (0x2ce7c4 answers 4). Step 3's buffer is the only allocation that draws on the counter before
  the guest starts (lparmgr and the SLL are the only processes that call PMI 0x10000, once each), so the
  guest starts with the counter at 2.
- Both PPE hardware threads start at the system reset vector with the reset MSR (SF only), and run in the
  PPU interpreter.
- Both threads enter with DEC 0. lv1 keeps a thread's Decrementer as an absolute timebase deadline in the
  thread's context (+1632 of the area r13 points 0x6f80 into): leaving the partition it saves the timebase
  plus DEC (0x2c6110..0x2c613c), entering it writes DEC from the deadline less the timebase, 0 for a deadline
  passed and 0x7fffffff for one further away (0x2c5f04..0x2c5f48). `construct_logical_pu` builds the contexts
  (0x2e0df8 -> 0x2e1048 -> 0x2c55c4 -> 0x2c3cf0) with the deadline and the held-back interrupt byte +1830
  cleared (0x2c3f44, 0x2c3fc8); only the contexts of lv1's own boot get the deadline 0x7fffffff (0x2c429c).
  So DEC goes negative at the timebase's next tick and a Decrementer exception exists from the start.

## Virtual interrupts: 9, 18, 24, 26, 27, 28, 73

An outlet is a partition object shared by event receive ports and I/O interrupt outlets (0x2df60c,
0x2df6b8). It is a latch: raising it sets it, and raising it again before its end of interrupt changes
nothing (0x2df808). Each PPE thread has 256 plugs, plug n being bit 63 - n % 64 of word n / 64, with a status
bitmap (set while the plug's outlet is raised) and a mask. The external interrupt exists while a plug's
status and mask bits are both set.

- `construct_event_receive_port` (18, 0x2e24e8): a new outlet, its id from the partition's allocator.
- `connect_irq_plug(plug, outlet)` (28, 0x2e7018, 0x2df968): a plug of the calling thread (CTRL gives the
  thread). Plug above 255 `ILLEGAL` (argument 1), no such outlet `NO_ENTRY` (2), outlet connected already
  `DUPLICATE_ENTRY` (2), plug in use `DUPLICATE_ENTRY` (1). The plug takes the outlet's state, so an outlet
  raised before being connected makes its plug pending at once.
- `send_event_locally(outlet)` (24, 0x2e269c): raises an event receive port; anything else is `NO_ENTRY` (1).
- `detect_pending_interrupts(0)` (26, 0x2c3cc8): the thread's status bitmap, unmasked, changing nothing.
- `end_of_interrupt(plug)` (27, 0x2dfea8, 0x2dfc5c): lowers the plug's outlet and clears its status. Plug
  above 255 `ILLEGAL`, no outlet `NO_ENTRY`, outlet not raised `WRONG_STATE`, all for argument 1. For an I/O
  interrupt outlet lv1 also re-arms the source, which nothing in the model raises yet.
- `set_interrupt_mask(0, m0..m3)` (73, 0x2c356c): the thread's mask; a first argument other than 0 is
  `ILLEGAL` (1).
- `pause(mode)` (9, 0x2c68c4): returns at once or when a plug is raised and unmasked; with mode 0 an expired
  Decrementer ends it too. Other modes are `ILLEGAL` (1).

## Virtual address spaces: 1, 2, 7, 95

- `construct_virtual_address_space` (0x2ec554): the log2 table size is refused above 20 and raised to 18
  below it, so ps2_emu's 0 gives a 256 KB table; at most two page sizes, each 16, 20 or 24; the size comes
  back in bytes.
- `select_virtual_address_space` (0x2eafe4): 0 is the partition's initial address space. SDR1 is shared by
  both PPE threads (Cell BE Registers Table 12-1), so the selection is per partition.
- `write_htab_entry` (0x2ed1c0, 0x2d368c) and `read_htab_entries` (0x2ecaf8, 0x2d1720): argument checks,
  the large-page encoding (the number of ones from bit 12 of the second doubleword indexes the address
  space's page sizes) and the packed low halfwords follow the handlers.

Address translation itself is described under "Address translation of the guest".

## Repository: 91

`read_repository_node` (0x2e52c4, 0x2e3d20) reads the repository of the partition it is given; the guest
reads the platform management partition's (lpar 1). Keys are built as lv1 builds them (0x2384a0): the first
is the name in the low 32 bits plus an index, the others the name padded to 64 bits plus an index. A missing
node is `LV1_NO_ENTRY` with the four keys marked (`0x1efffffffa`).

lv1 creates the buses at boot in 0x23906c: bus0 (type 3, one device of type 0), bus1 the south bridge (type
4, 0x238e20), bus2 (type 1) and bus3 (type 2) from objects that list what the hardware has (0x238964), and
bus4 the storage bus (0x2523b4). Modelled so far: the nodes of bus0 and bus1 whose values are constants of
those functions. The USB register windows (`bus1.dev1/dev2.reg.data`) are regions 1 and 2 of the south
bridge's devices 3 and 4, which its driver defines with constants for every chip revision (0x3a9a60..
0x3a9af0; the chip types 3 and 4 only add a region elsewhere, 0x3a9c4c). Reading a node the model does not
know stops with "not modelled"; nodes lv1 is known not to create (bus5 onwards, anything else under bus0 and
bus1) answer `LV1_NO_ENTRY`.

The second value of `bus1.id` is the south bridge's revision word, which lv1 reads from the chip
(0x22b760). The model answers an approximation (see "Approximations"). ps2_emu.elf cannot see it: its bus
scan stores that value where the next read overwrites it (0x1da70, then 0x1daa4) and its id readers return
the first value only (0x1dd14, 0x1dd90).

## South bridge devices: 120, 170, 172, 174, 176

- `open_device` (0x305a38, 0x2375b0) and the checks the device calls share (0x2363e0): bus id above 4 is an
  illegal first argument, buses 1 to 4 only, and the device has to exist on the bus.
- `map_device_mmio_region` (0x306d64, 0x237254, 0x228bec): `bus_addr` has to be the base of one of the
  device's register windows (the repository's `reg.data`), the size has to fit and the page be 12, 16, 20
  or 24. The logical partition address comes from the partition's allocator (0x2cec78), which hands out
  `(class << 42) | (n << class)` with class the rounded-up log2 of the size and n a counter; psdevwiki's
  `allocate_memory` example (a 4 KB region at 0x30000001f000) has exactly this form.
- The debug card calls (105 to 112, 124 to 126, 135, 136, 231; 0x312714 for 105, 0x312fdc for 106) return 0
  and do nothing on a retail console, which has no `sys.dbgcard.dgbe` repository node.
- `construct_io_irq_outlet` (0x2c0604): interrupt ids up to 0x3f, one outlet per interrupt.
- `allocate_device_dma_region` (0x306a6c, 0x236f88, 0x23d4c4) and `map_device_dma_region` (0x306770): the
  argument checks and the six DMA windows of a USB controller follow lv1. `free_device_dma_region` (0x306918 ->
  0x236e3c) and `unmap_device_dma_region` (0x30660c -> 0x236c1c): the bus and device checks follow lv1; a region
  is freed by its I/O address (ILLEGAL for the third argument otherwise) and an unmap takes back exactly one
  mapping. The region's own free (0x22622c) and unmap (0x226478) and a USB controller's window (0x23d0f8) are not
  followed; anything else stops.

### The USB controllers' DMA addresses

The address comes from the device's I/O space (0x2267fc -> method 0x226bc8 -> 0x22d990 -> 0x22d3a4):

- The USB controllers are south bridge devices 3 and 4 of types 8 and 9 (created at 0x3a9a5c and 0x3a9ab0,
  constructor 0x22dd88: index at +0x80, type at +0xa0, the south bridge at +0x88).
- The size is rounded up to a power of two (0x22d404), more than 4 GB is refused.
- `[lpar+0x50]` is the partition id (lv1 prints it after "LPAR#", 0x2e6074). The id table reserves 0 when it
  is created (0x3af6a4) and the system partition takes 1 (0x3b0158), so the PS2 partition's id is at least
  2 and lv1 takes the partition path (0x22cf74): a per-type allocator at `[south bridge+0x148+type*8]`,
  created on first use (0x22d280) with the window `(type 8: 4, type 9: 5) << 32 | 0x40000000`, 1 GB
  (0x22d32c, 0x22d344, 0x22a1f0; id 1 would take the window 0x20000000 below it).
- The allocator (0x22ac9c) keeps regions in creation order (the ordering method 0x22a124 always answers
  false) keyed by partition id and page size. It gives the first block of a region at its start; after
  that it only looks after the region's first block, first fit, aligned to the larger of the block and the
  page. With no room it creates a region (0x22a6ac): the size is `max(page, block) * 0x80`, at most 256 MB,
  or whole 256 MB segments above that (0x22a424), and each segment is the lowest free one of the window in
  I/O space 0's segment table (0x2da2c8 -> 0x2d9d20 -> 0x2d9868 -> 0x2d9510 with a range, 0x2ca01c).
  The segments claimed at boot (0x213b34, 0x80000000..0xdfffffff) and the other types' windows do not
  overlap the USB windows.
- The device sees an I/O address as `0x80000000 + (address - io base)` (0x22d6a0); the south bridge set
  the io base to `(4 or 5) << 32` when it created the device (0x3a9878, 0x3a986c, 0x22db70). A non-zero
  IOIFC `trxba` would move that base; the model takes zero (see "Approximations").
- The first USB0 region is therefore 64 MB at 0x4_40000000 and ps2_emu's first request (512 KB) gets
  0xc0000000, confirmed by the run.

What happens when all six windows are in use is not modelled: lv1 allocates first and releases the block
again (0x23d58c), and that release has not been followed, so the model stops.

### The PS2 chip's registers

The chip on bus 2 is the PS2 bridge. Its registers are followed in `ps2_bridge.cpp`; the map, and how each part of
it is known, is in `PS2_CORE_INTEGRATION.md`.

### The PS2 chip's DMA addresses (bus 2)

A PCI device (class vtable 0x35ce08, created by the bus scan at 0x232930) gets its DMA address from the
PCI host (0x3682d0, vtable 0x35cc28) through method 0x58 (0x2347dc): the host forwards to the south bridge
bridge object (0x3682c8, vtable 0x35ca28), whose method 0x60 (0x23066c) takes one of sixteen slots
(RESOURCE_SHORTAGE when all are used) and creates the block in south bridge device 6's I/O space
(0x226990 -> 0x22d3a4). Device 6 is of type 0 (0x3a9d58), so its window is `0x40000000`, 1 GB, with io
base 0 (the default of the type table at 0x22d244). The device's ioid is device 6's, which lv1 sets to 0
when it creates device 6 (0x22ddf8..0x22de70, the only device that does not draw one from the pool). Flags
other than 0 are UNSUPPORTED for a device outside bus 1 (0x237010).

## I/O address spaces: 15, 116, 117, 118, 119

- `allocate_ioid(ioas_id)` (0x2d7de8): lv1 creates one I/O address space, 0 (0x2d945c); any other id has no
  entry. The ioid is the lowest free one (0x2d7a14). The space reserves 0 and 1 (0x2d91e4..0x2d92b0) and
  each south bridge device lv1 creates takes the next (0x22de08), except device 6 and the type 0x10 one.
  Which devices lv1 creates depends on the chip type of the south bridge revision (0x3a9af4, 0x3a9b6c,
  0x3a9c20). A CECHA01's south bridge, the SPIDER DX 3.1 (word 0x01000302, psdevwiki South_Bridge), is chip
  type 1: devices 0 to 7, 0xa, 0xd (type 0x10), 9 and 0xb (0x3a9dc0..0x3a9e44, 0x3a9d58, 0x3a9b7c, 0x3a9d04),
  ten ioids, so the guest's first ioid is 12. (Types 3 and 4 create 0 to 4, 7, 0xc and 9, and 6 for type 3.)
  ps2_emu only gives the ioid back to `release_ioid` (119) when it shuts the RSX down (0x45ae4).
- `allocate_io_segment(ioas_id, size, page)` (0x2da1f0 -> 0x2d9d20): space 0 only; the size below 1 << 35
  and at most 256 MB, the page 12, 16, 20 or 24 (0x2b9db0). lv1 takes the lowest free segment of the space
  (0x2ca258) and gives it back as BUSY if it is above 7 (0x2d960c, 0x2d9bd4); the address is segment << 28.
  The same segment table holds the device windows' segments (the USB regions above).
- `put_iopte(ioas_id, ioif_addr, lpar_addr, ioid, flags)` (0x2d8328 -> 0x2d7e9c): an entry of the space's I/O
  page table. ps2_emu's `spu2_rsx_audio_init` puts 0x5a00 bytes of the partition behind the segment the RSX's
  audio block reads, 4 KB at a time, with flags 0xc000000000000800 (0x407d8..0x40834). In lv1's order:
  - the space 0, NO_ENTRY otherwise (first argument); the address below 1 << 35, ILLEGAL otherwise (second);
    the ioid at most 2047, ILLEGAL otherwise (fourth); flag bits 12 to 58 clear, ILLEGAL otherwise (fifth)
    (0x2d7ee8..0x2d7f34);
  - the ioid one the partition holds (the owner at +48 of the ioid's object), ACCESS_VIOLATION otherwise
    (fourth), with three exceptions (0x2d8040..0x2d80a8): ioid 1, ioid 0 while the loader parameter
    `sys.pci.share` is set (0x373d60, 0x2d93dc), and any ioid for a partition whose object has the byte at
    +152 set. That byte is clear for the PS2 partition: lv1 stores to it only in the partition's constructor
    (0x2ccb1c, 0) and when it makes its own system partition at boot (0x3b0188, 1). Whether `sys.pci.share`
    is set has not been determined, so ioid 0 stops; another ioid the partition does not hold is
    ACCESS_VIOLATION;
  - the segment (the address >> 28) one the partition allocated, NO_ENTRY otherwise (second)
    (0x2d80c0..0x2d8198);
  - then 0x2d6248: the partition address aligned to the segment's page and the offset below the segment's size,
    ILLEGAL otherwise (second). With the two top flag bits (the page protection) clear the entry is taken out;
    otherwise the partition address has to lie in the partition's memory (0x2d58b4 -> 0x2ce74c, NO_ENTRY
    otherwise, second) and the entry (the page's real address, the ioid and the flags) replaces the one there.

  Not modelled: the segment's byte at +432 (INTERNAL_ERROR while set, 0x2d6310) and the failures of lv1's own
  allocations on the way. The model keeps the entries by 4 KB pages, for the audio block's DMA.
- `release_io_segment(ioas_id, ioif_addr)` (0x2d8ff4 -> 0x2d890c): the space 0, NO_ENTRY otherwise (first
  argument); the address below 1 << 35, ILLEGAL otherwise (second); the address the start of a segment of the
  space, NO_ENTRY otherwise (second); the segment the partition's, ACCESS_VIOLATION otherwise (second). lv1 then
  flushes the segment's entries of the I/O page table (0x2d5d78), takes the segment out of the segment table
  (0x2d8b04) and frees its number (0x2ca4cc), which `allocate_io_segment` hands out again. A segment that is
  not one the partition allocated stops: whose lv1's own segments and the device windows' are has not been
  followed. The segment's byte at +432 (set while a release of it is under way, NO_ENTRY for a second one) is
  not modelled; the model's release happens at once.
- `release_ioid(ioas_id, ioid)` (0x2d88d4 -> 0x2d8370): the space 0, NO_ENTRY otherwise (first argument); the
  ioid at most 2047, NO_ENTRY otherwise (second); ioid 1, and ioid 0 while `sys.pci.share` is set, BUSY
  (second, 0x2d8704); the ioid one the partition holds, NO_ENTRY otherwise (second). The ioids of lv1's south
  bridge devices belong to the partition that was current when lv1 made them (0x22de08 -> 0x2d7d54 ->
  0x2d7978), not to the guest. lv1 then takes the ioid out of the space's table, clears every entry of the I/O
  page table that carries it, in every segment of the space (0x2d6dbc, the ioid being bits 53..63 of an
  entry), and frees the object, whose destructor frees the number (0x2da8e4 -> 0x2ca4cc). ioid 0 stops, since
  `sys.pci.share` has not been determined. ps2_emu releases its two segments and its ioid when it shuts the
  RSX down (0x45ab0..0x45b98).

Segments in use when the guest starts:

- 8 to 0xd: a boot initializer (0x213adc, in lv1's static initializer list at 0x3c2180) reserves
  0x80000000..0xdfffffff.
- 0 and 1: the UX kernel creates "cp0" (0x375ee8 -> 0x377b30). Its constructor asks whether a
  Communication Processor exists (0x301e60 -> 0x20afc0), probing for the Sony chip 0x104d:0x81ff on the
  south bridge's ebus (0x20ae04, only tried for chip types 3 and 4). A retail console has no such chip (it
  belongs to the reference tools), so for every chip type cp0 then allocates two 4 KB segments at the
  lowest free position (0x2aa6bc -> 0x300608 -> 0x2da55c) and maps memory into them (0x300570). The other
  constructor copy (0x37798c) is not referenced. The hypervisor console's segment (0x209460) is only taken
  with a debug card (`sys.dbgcard.dgbe` 2 or 4, 0x313600), which a retail console does not have.
- 3: only if lv1's RSX initialisation (static initializer 0x20c6ac -> 0x3a1d24) finds an RSX revision above
  2 in the RSX register at 0x28000000000 (bits 16..19, or 8..11 once 0x28000000004 reads 0x01000001;
  0x3a1dd4, 0x3a281c). It then runs 0x3a5a14, which reserves 0x30000000 (0x3a76d4 -> 0x2da250). That
  branch is the post of the 28 nm RSX with GDDR5 memory (its strings: "post/post_rsx28.cc",
  "gddr5WaitIdle_RSX28()"); every other revision runs post_rsx.cc's initialisation script, which reserves
  nothing. The CECHA01 has the 90 nm RSX (CXD2971 family) with GDDR3 (psdevwiki), so segment 3 is free.

So ps2_emu's two `allocate_io_segment` calls (128 MB, 4 KB pages) get 0x20000000 and 0x30000000.

## PCI: the south bridge's bus (bus2) and 178, 179

- lv1 builds `bus2` (id 2, type 1) and `bus3` (id 3, type 2) from two PCI host objects (0x2390ac..
  0x2390f8, 0x238964). bus2's host is the south bridge's PCI bus (0x23d024, the global 0x3682d0), with the
  memory window of south bridge device 6's region 2: 0x60000000, 512 MB (0x3a9db0), and an I/O window of
  64 KB at 0x1000 (0x231a50). lv1's own default configuration text (lv1 file offset 0x1d0d30, which also
  sets `sys.lv1.rsxenable = 3`) has no `sys.lv1.large_pciex`, which would move the window (0x22c8cc).
- The scan (0x2331ec, devices 0..15, functions 0..3 of the host's bus 0) hides the ids of lv1's known table
  (0x35cc08) and hands the others to 0x232b98: the device's id is its index (0x23296c), memory BARs are
  sized the usual way and recorded at least 1 MB (0x232d18), and placed from the window's cursor aligned to
  the largest (0x233064). Interrupt: on the root bus the host's routing table (0x22f478: devices 5..8);
  the `intr` node is {1, that number} (0x238bdc), or three nodes for devices the Communication Processor
  driver marks (0x2888c0, only with that driver's hardware).
- On a CECHA01 the scan finds the PS2 chip, 104D:820E (ps2_emu's comparison at 0x1d404), so bus2 has one
  device: id 0, type 1, pci_bus 0, pci_dev 1, `reg` type 1 with (0x60000000, 0x100000). The bridge chip's
  (CXD9208GP) IDSEL is wired to AD17 and it has no INTx pin (psdevwiki CXD9208GP); lv1's scan of devices 0 to
  15 is the PCI-to-PCI bridge numbering (device n on AD[16 + n]), so the chip is device 1, outside lv1's routing
  table (0x22f478 answers 0x34 for it; ps2_emu does not read the `intr` node, which stays unmodelled). See "Approximations" for its BAR size.
- `pci_config_read/write` (0x3063cc/0x306190 -> 0x2361c0/0x235fa0): argument checks (bus > 4, bus/dev/fun >
  0xff, offset > 0xff, or 0xfff on bus 3, size not 1/2/4: ILLEGAL of that argument); buses 1 and 4 are an
  ACCESS_VIOLATION, others but 2 and 3 NO_ENTRY; misaligned: ILLEGAL of the size; writes to 0x10..0x3f:
  ACCESS_VIOLATION of the offset; an unlisted function: NO_ENTRY (read value -1). Bus 3 takes the same path
  through its own host (0x235074), which has enumerated no function on a CECHA01. The chip's configuration
  space is only known at offset 0 (its id); ps2_emu writes 0x146 to the command register and 0 at 0xc.
- `open_device` on bus2 finds the device by id (0x236568 -> 0x232b5c; NO_ENTRY of the second argument
  otherwise) and `map_device_mmio_region` uses the same generic path as the south bridge's devices
  (0x228bec), refusing device 0 only on bus 1.

## RSX: 210, 212, 214, 217, 221, 222, 225, 228

lv1's RSX driver (NVIDIA's "cellos" driver inside lv1) is followed as far as the partition can see it.

- `gpu_open` (0x20e908 -> 0x20c548): NO_ENTRY if `sys.lv1.rsxenable` is at most 1 (a retail console, whose
  games use the RSX, has it above 1); BUSY while a partition owns the device (0x35b4c4, 0xff when free).
  The device object (0x20be10) creates lv1's RSX memory manager, which is global (0x363f10) and made by the
  first open since lv1 started; the PS2 mode is booted from lv0, so the PS2 partition is the first. The
  manager maps into the partition, in this order: the local memory but its last 2 MB (1 MB pages,
  0x211b98), resource 0xb (0xc000 bytes of host memory, 0x211be4) and resource 0xa (0x40000 bytes in the
  last 2 MB, 0x211c08) of its static resource table (0x35ba60, twelve entries of {id, type, offset, size});
  then the FIFO maps 0x20000 bytes of the RSX registers at 0xc00000 (0x21cc34). Each takes an address from
  the partition's allocator (0x2dd46c -> 0x2dce84 -> 0x2cec78, the page size plays no part). The local
  memory is 256 MB on every PS3; any size between 130 and 258 MB gives the same allocator class.
- `gpu_device_map(id)` (0x20db58 -> 0x20b4b0): windows of the RSX registers, 4 KB pages, addresses from the
  partition's allocator: 2 = 0x80100 (0x8000 bytes), 5 = 0x8a000 (0x1000), 6 = 0x200000 (0x1000),
  7 = 0x600000 (0x10000); a mapped device is a DUPLICATE. The ids are only restricted (1, 2, 5, and 9, 11
  with another flag; others succeed without mapping) when lv1's flag 0x363f08 is set, which `gpu_open` does
  for `sys.boot.gos` == 3. lv0 passes that value (lv0 0x80072d0 -> 0x8002810) from a syscon read (block
  0xff, byte 0, & 3; command 0x20 of service 0x14, 0x800c128). It is not public, but it cannot be 3 on a
  console that runs ps2_emu: ps2_emu maps devices 6 and 7 at 0x50100000 and 0x50200000 (0x45890..0x458b4)
  and reads the video input registers of device 6 there, which would fault with nothing mapped.
- `gpu_memory_allocate(size, a2, a3, a4, a5)` (0x20ec9c -> 0x212178): the first free of 16 memory objects,
  handle = slot ^ 0x5a5a5a5a; five resources from first-fit bitmaps (0x217538): the local memory in 1 MB
  units (bitmap based at the local memory's partition address, 0x211c78) and the four others. The address
  is the local memory's partition address plus the block's offset. Nothing in `gpu_open` allocates local
  memory (the only bitmap call it reaches is the bitmap constructor's), so the first block is at 0.
- `gpu_context_allocate(memory_handle, flags)` (0x20f5bc -> 0x21519c -> 0x214eb8): handle = global slot ^
  0x55555555; dma_control = FIFO window + channel << 12 (0x21b5e4; four channels, bitmap 0x20be7c);
  driver_info = resource 0xb + one of three 0x4000 blocks (0x2146f4, bitmap 0x211ea4); reports = resource
  0xa + one of four 0x10000 blocks, reports_size = 0x10000 (0x2143e0, bitmap 0x211cac). The context uses
  the I/O segment 0x80000000 + channel << 28 among those the boot initializer reserved (flag 1 at 0x214dac
  = an already reserved segment, 0x2d9ba8), so the segment table does not change. Only a first context
  with flags 0 is followed.
- ps2_emu maps 64 KB of each of those three regions (0x457c8..0x45814); the driver info has only 0xc000,
  and `write_htab_entry` answers the four pages beyond with ACCESS_VIOLATION, as lv1 does for any page past
  its region (0x2d2510: slot by the address's class, offset below the region size; error 0x997997d2b58e3c01
  -> 0xfffffffb at 0x2ed5fc).
- `gpu_context_iomap(handle, io, lpar, size, flags)` (221, 0x20d060 -> 0x213998): the context by handle
  (ILLEGAL); size, io and lpar whole numbers of the context's I/O page (+72: 1 MB with flags 0, 0x214efc) and
  io + size within its I/O space (+64: 256 MB, 0x214c80), ILLEGAL otherwise; flags 0 become
  0xe000000000000000; each page goes into the I/O page table for ioid 1 at the context's segment through
  `put_iopte` (0x2d7e9c), a failure ILLEGAL with the pages before it left mapped.
- 222 (0x20ced4, ps2_emu's "rsx_context_iounmap"): takes and leaves the driver's lock and succeeds.
- `gpu_context_attribute(handle, op, p1..p4)` (225, 0x210acc): the context by handle (ILLEGAL), then the
  operation. Followed are the ones ps2_emu sends: 0x1 the FIFO's get and put (0x2152d0, always succeeds),
  0x101 a head's display sync (0x223510: head above 1 or p2 outside 1..4 ILLEGAL), 0x104 a display buffer
  (0x213cc4, always succeeds), 0x300 a tile (0x216260: a region outside the memory object or a tile past
  its tile slots, the fourth argument of `gpu_memory_allocate`, ILLEGAL). Their hardware changes are made by
  the emulator's RSX (`lv1_gpu.cpp`); other operations stop.
- `gpu_attribute(attr, p1, p2)` (228, 0x21027c): 1 a head's value at +44 of the display object (head or
  value above 1 ILLEGAL, 0x223b54); 3 the display object's byte at +82, which with 0 sets both heads' sync
  again (0x223750, always succeeds); 0x100 RSX register 0x88280 + 4 * p1 = p2 for p1 in the mask 0xc00001c1,
  NOT_IMPLEMENTED otherwise (0x2191dc, the method +120 of the device's object at +16); a p2 whose low 11 bits
  are not 1 would be ILLEGAL for a partition with the byte at +153 of its object set, which only hypercall 136
  sets (0x29ae4c -> 0x30504c, a partition by id) after the constructor clears it (0x2ccb0c), and ps2_emu does
  not make that call. Other attributes stop.
- All four first look at lv1's flag 0x363f08 (`sys.boot.gos` == 3), which is clear (see `gpu_device_map`).

## Logical SPEs: 57, 207, 78, 61

- `construct_logical_spe(pshift1..5, vas_id, type)` (0x31ab6c -> 0x31a34c): each page shift from 12 to 61
  (ILLEGAL naming it), then any above 48 is RESOURCE_SHORTAGE without naming one; the address space has to be
  an object of the partition (NO_ENTRY for the sixth argument; the initial address space is not one); the
  type 0, 1 or 2 (ILLEGAL for the seventh). ps2_emu asks for type 0 (0x2fb734), the only one followed. The
  SPE object takes its id first (0x2fa614 -> 0x2cc64c), then the partition's allocator gives the SPE's
  512 KB window (0x2fecdc) and the shadow registers, 1 << pshift5 bytes (0x2ff4ec); pshift1 to 4 are only
  checked. The three interrupt classes get an outlet each, new objects of the partition after the SPE
  (0x2ff934 -> 0x2df60c). Results: priv2 = window + 0x60000, problem state = window + 0x40000, local
  store = window, 0, shadow, spe id. Both windows count as the partition's pages for `write_htab_entry`.
- `enable_logical_spe(spe_id, resource_id)` (0x2fd394 -> 0x2fbda8): NO_ENTRY for an unknown SPE,
  WRONG_STATE for one already enabled. The resource is an index into lv1's SPE manager (0x373ef0), which
  lv1 fills at boot with the usable SPEs in the ring order 0, 2, 4, 6, 7, 5, 3, 1 starting after the first
  system SPE, so the system SPE (type 2) is the last (0x3b057c, 0x3b02f0); a resource past the list is
  NO_ENTRY for the second argument, one another logical SPE holds BUSY (0x3174e8). Which SPEs are usable
  or system comes from `be.0.spu.faultbm` and `sys.cellos.spu.configure`. **Derived with public facts**:
  every PS3 has 7 of its 8 SPEs enabled and one kept by the system (psdevwiki), and lv1 has a system SPE
  (the isolated modules ps2_emu uses run on it, and a type 1 SPE needs it, 0x31a6c0), so there are 7
  resources and the last is the system one. Resources 0 to 5, the ones ps2_emu uses being 0 to 2, do not
  depend on which physical SPE is off. The system SPE's own path (a partition privilege, 0x3176e0) stops.
- `get_spe_irq_outlet(spe_id, class)` (0x2fc738): the class's outlet; class above 2 ILLEGAL (second),
  unknown SPE NO_ENTRY (first).
- `set_spe_interrupt_mask(spe_id, class, mask)` (0x2fe340): same checks; the mask keeps the class's bits
  (table 0x329a98: class 0 all but bits 3 and 32) and never fails (0x2ffba4). The masks lv1 starts with are
  not determined.
- `get_spe_interrupt_status(spe_id, class) -> status` (67, 0x2feba4 -> 0x2fe974 -> 0x2fa45c) and
  `clear_spe_interrupt_status(spe_id, class, status, dsisr)` (66, 0x2fe208 -> 0x2fdfc8 -> 0x2fa2b0): same
  checks; without a physical SPE the status is 0 and a clear does nothing; otherwise the class's INT_Stat read
  or cleared through the same table. A clear of class 1 with bit 1 also stores the fourth argument, masked
  with 0x4e400000, as the MFC DSISR (0x2fa328): it belongs to class 1 faults and stops.
- `destruct_logical_spe(spe_id)` (54, 0x2fd878 -> 0x2fd684): NO_ENTRY for an id that is not a logical SPE of
  the partition; then the object is destroyed (0x2f999c, 0x2fb018) with its physical SPE, windows and outlets.
  The model stops the raw SPU and forgets the SPE; the SPU's local store and id are freed with the partition,
  since freeing them in the call breaks the partition's teardown that follows.
- MFC_CNTL (privilege 2, 0x3000; Linux's `mfc_control_RW`): a store keeps bit 0, the suspend request (the status
  bits are read-only; the other request bits stop). A load gives the request with the suspend status (bits 8
  and 9) when set, bit 14 when the DMA queue is empty and bit 40 while the decrementer runs; a suspension with
  commands queued stops. ps2_emu suspends its SPEs' MFCs before destroying them.

### The SPE running (SPUThread.cpp, RawSPUThread.cpp)

- The physical SPE `enable_logical_spe` binds is an SPU of the emulator run as a raw SPU: the raw SPU of the
  resource's number (ps2_emu uses 0 to 2), its local store in the emulator's SPU area. The class masks set
  so far go to it (0x2ffba4), and an enabled interrupt that becomes pending raises the class's outlet
  (`spu_int_ctrl_t::lv1_raise`). Each class has an interrupt source (vtable 0x362998, made at 0x2fb8d8)
  that keeps the mask (+112) and listens for the outlet's end of interrupt (0x2ffabc): it raises the outlet
  again while the class's INT_Stat (priv1 0x140 + class * 8) has a bit of that mask set.
- SPU_Out_Intr_Mbox (privilege 2, 0x4000) is read when the SPE has written it; the data of an empty read is
  undefined (CBEA v1.01 15.12) and stops. The mailbox available event a read sets (Me) is not implemented by
  the emulator's SPU, which stops when an SPE enables it.
- The window: the local store is memory (a translation of the partition's to it is cached like the memory
  from address 0); the problem state registers (window + 0x40000) are the raw SPU's (`read_reg`,
  `write_reg`), 32 bits wide. ps2_emu's loader (0x1cc00) stops the SPU, sets SPU_LSLR and SPU_Cfg, runs
  128 two-instruction programs that clear one register each, clears the local store, copies the program and
  starts it at its entry.
- The privilege 2 registers (window + 0x60000) followed: SPU_LSLR (0x4058; only the full 256 KB, the only
  size the emulator's SPU has), SPU_Cfg (0x4078; the signal notification OR modes), and the MFC's SLB:
  SLB_Index_W (0x1108), SLB_ESID_RW (0x1110) and SLB_VSID_RW (0x1118), 8 entries (Cell BE Handbook v1.1
  4.3.3). ps2_emu loads one entry per segment of its table with Ks = Kp = 1 (0x1ce5c..0x1cec4). What lv1
  leaves in the SLB is not determined; the model starts it invalid.
- The shadow registers are lv1's memory (zeroed at construction, 0x2fc250). +0xf00 is the execution state,
  from the SPE object's state word by 0x2f9738 (high word 1 gives 3, 2 gives 2, 0 or 0x10 give 0);
  `enable_logical_spe` sets 1 << 32 | 2 (0x2fbe58), so it reads 3 once the SPE is enabled, which ps2_emu
  waits for before loading (0x1cde8). Other shadow fields stop.
- The MFC translates the partition's 64-bit effective addresses through the SPE's SLB and the hash table of
  the address space the SPE was constructed with (`spu_thread::lv1_translate`): every DMA
  (`do_dma_transfer`, list elements with the command's EAH, proxy commands) and the atomic commands. What
  would make the MFC raise a class 1 interrupt (no segment, no page, protection) stops, and so does a
  segment whose Ks and Kp differ (which one the MFC uses is lv1's MFC_SR1). With an lv1 guest the SPU LLVM
  recompiler keeps EAH and does not inline MFC commands or the PUTLLC16 pattern, which address memory by
  EAL directly.

## Virtual UART: 164, 165, 166, 202

- `configure_virtual_uart_irq(bitmap)` (0x2f2810): the 32-byte bitmap of interrupting ports has to be in the
  partition's memory (NO_ENTRY), in an ordinary memory region with its 32 bytes inside (TYPE_MISMATCH) and
  within one page (ILLEGAL). The memory from address 0 is such a region; the model takes the regions
  `allocate_memory` gives for such regions too (the GameOS keeps its bitmap in one), without having checked
  the type lv1 gives them. The page size of a region is not determined; a bitmap inside a 4 KB page is
  inside a page of any size, and one across a 4 KB boundary stops. A second call is
  WRONG_STATE (0x2f1474). The outlet is a new object of the partition (0x2f14b0 -> 0x2df6b8). lv1 copies its
  own bitmap into the partition's and raises the new outlet if a port's bit is set already (0x2f15fc..0x2f1620,
  0x2f16f4..0x2f1708).
- `deconfigure_virtual_uart_irq()` (0x2f2f64 -> 0x2f1acc): WRONG_STATE, naming no argument, without an
  outlet. Otherwise lv1 takes the outlet's listeners off it, takes it out of the partition's table, points
  its bitmap stores back at its own object (0x2f1c48) and lets the outlet go; its destructor (vtable 0x347f10,
  0x2e0568 -> 0x2e01fc) disconnects it from its plug and clears the plug's status (0x2c3794). lv1's copy of
  the bitmap and its count stay. ps2_emu calls it on its way out (0x1e6f4).
- The ports: lparmgr builds port 2, the system manager's, for the partition with a receive buffer of 0x800
  bytes (PMI 0x10084 from lparmgr 0x8001b1c4, lv1 0x29a238 -> 0x2f2540) and is its peer ("lpar_event").
  After loading any guest the Secure LPAR Loader sets up its dispatcher (0x80000af4 -> 0x80000e34), whose
  `vuart_pme::connect` builds port 10 with 0x1000 bytes (0x800081e8). Which other ports the partition has is
  not determined. lv1 builds a port with both triggers and the interrupt mask at 0 (0x2f18d4..0x2f18dc).
- Interrupt state (0x2f0cc4): 8 while the peer is connected, 1 while the peer's buffer holds at most the
  transmit trigger (the peers read what arrives, so always), 2 while the port's free space is at most the
  receive trigger. When a port's state changes lv1 sets or clears its bit in the partition's bitmap as the
  state meets the mask (port n = bit 63 - n % 64 of doubleword n / 64, lv1 stores the doubleword from its
  own copy), counts the ports set and raises the outlet when the count goes from 0 to 1 (0x2f21f0..0x2f2394).
  It does so whether the interrupt is configured or not: without it the stores go to lv1's own object and
  there is no outlet to raise.
- `read_virtual_uart(port, lpar_addr, bytes)` (0x2f429c): the checks of `write_virtual_uart`; copies what the
  port holds, up to the size asked.
- `get_virtual_uart_param(port, param)` (0x2f34e0) and `set_virtual_uart_param(port, param, value)`
  (0x2f3c0c): port above 255 or absent NO_ENTRY (first), parameter above 7 NO_ENTRY (second). The
  parameters (Linux's names): 0 transmit trigger, 1 receive trigger, 2 interrupt mask (3 bits, ILLEGAL for
  the third argument when setting), 3 receive buffer size, 4 bytes received, 5 and 6 the peer's buffer size
  and bytes, 7 interrupt status; only 0 to 2 can be set (NO_ENTRY for the second otherwise). lv1 builds a
  port with 0 to 2 at 0. Without a peer, 5 and 6 are 0 (0x2f37e4). The peer of port 2 is lparmgr's end, the
  file `/proc/partitions/N/vuart/2` it opens (0x8001b218); its buffer size is an approximation (see
  "Approximations") and it holds no bytes, since lparmgr reads what arrives. The peers of the other ports
  are not modelled, so reading 5 or 6 for them stops.
- `write_virtual_uart(port, lpar_addr, bytes)` (0x2f2af4): port checks as above; the buffer has to be in
  the partition's memory (NO_ENTRY, second) and in one ordinary region (TYPE_MISMATCH, second; the memory
  from address 0 or, as for the bitmap, a region `allocate_memory` gave); lv1 copies
  what fits into the peer's receive buffer and returns the count. lparmgr reads port 2 as messages arrive
  (16-byte header, then at most 0x800 bytes of payload, 0x8001b014), so the model takes every byte, one of
  the outcomes the console can give; ps2_emu writes again whatever is not taken.

### The system manager (lparmgr's side of port 2)

The messages carry Linux's `ps3_sys_manager_header`; lparmgr dispatches on the low byte of the service id
through its table at 0x8003e020 (services above 0x3d go to service 6's handler).

- Service 1, a request (0x8001afc0): with bytes 1 and 2 at 1 and 0, the shutdown of the partition
  (0x8001da40 -> 0x8001d790; other requests go to 0x8001af6c, which stops). lparmgr takes it from a running
  partition only (state 2 at +16), tells its thermal and AV settings managers (0x800194d0, not modelled) and
  sends the partition the **shutdown command**, service 3 with {1, 1} (0x8001aea0), then waits for the
  response (0xc000d19f). The partition takes itself down and then answers with the response (service 2).
  ps2_emu does it from its PS button menu ("Quit Game", "Reset Game", "Turn Off the System"): it sends service 5
  and, for the first and the last, service 10 with a parameter whose code is 2 (quit) or 1 (power off), then
  service 1; on the command it stops its pads, its storage, AV and Ethernet devices (`net_stop_tx_dma`,
  `net_stop_rx_dma`), closes them (`close_device`, `unmap_device_mmio_region`), gives back the RSX's
  devices, memory and context and the RSX itself (`gpu_device_unmap`, `gpu_memory_free`, `gpu_context_free`,
  `gpu_close`), stops its SPEs (SPU_RunCntl 0, MFC_CNTL's suspend request) and destroys them
  (`destruct_logical_spe`), 0x20c10 and the functions it calls; then it answers.
- Service 2, a response (0x8001a724): a type (byte 4) other than 0 is logged and dropped. While lparmgr waits
  after its command, the response shuts the partition down (0x8001d3e0, the process call 0x80032c5c) and the
  state machine destroys it (0x8001d45c) and boots the partition of the next kind (0xc0000570). Kind 2 is the
  PlayStation 2 partition, of class `SCE_CELLOS_SYSTEM_MGR_PS2` (`PS2_LPAR`) when `sys.hw.config` has bit 8
  and not bit 61 (0x8001e9d0, the PS2 chips; 0x8001d0c0..0x8001d190 pick the GX and software classes
  otherwise). The swap happens in the same run (`Emulator::SwapPartition`): the partition's memory, threads and
  kernel objects are destroyed and `ps2_emu.self` boots in the next one, while lv1 and lparmgr go on. lparmgr's
  state (next operation and kind, the shutdown command's wait, the inter-lpar parameter, `sys.boot.gos`) is
  lparmgr's own (`g_lparmgr`), kept from the console's power-on to its power-off (`lv1_power_off`, when the
  run stops for any other reason). Kind 1 boots the GameOS again (`/dev_flash/vsh/module/vsh.self` in the model,
  since RPCS3's lv2 stands for the kernel and vsh is its first process). Other kinds stop. The response records the
  partition's operating system (1 or 2) and a boot failure reason of 0 as service 11's A and B (0x8001d690 ->
  0x800206dc, which the destruction calls with the record's +24 and c000d1f5).
- Service 5, the next operation (0x8001beac): byte 1 the operation, byte 2 the operating system. Operations 1, 2,
  17 and 18 need privilege 2 (0x8001bf20, "can't do sysop" otherwise, next operation 50 and 0x80020d78); the
  PlayStation 2 partition's record (`PS2_LPAR`, 0x8001e364 -> 0x8001e2a8: operating system 2, privileges
  0x0201226c) does not have it, so ps2_emu asks for 0x82 even to power off. For 0x82 lparmgr
  checks the partition's privileges (+456 of its record; the GameOS class sets 0x03fbf7ee, 0x8001e4cc):
  operating system 1 needs 4 and 2 needs 8 (0x8001bfdc, 0x8001bfe8; without them, or for another one, "can't
  boot gos" and 0x80020d78, not followed), 4 with 0x400000 goes to 0x8001bfcc (not followed). An operating
  system other than the partition's own (+24, 1 for the GameOS) is written to the flash parameter
  `sys.boot.gos` as os - 1 (0x8001c004 -> 0x80032ad4); then the next operation 0x82 and the kind (os 2 -> 2,
  4 -> 3, 1 -> 1, else 5; 0x8001c080). No answer. ps2_emu's "Quit Game" and "Turn Off the System" ask for
  operating system 1, "Reset Game" for 2 (its own, so `sys.boot.gos` stays). Operations 1, 2, 17 and 18 are
  not modelled; neither partition asks for them.
- Service 8, set attributes (0x8001a6b4): the attribute word unmasks the partition's events of four kinds
  (0x80021848); events queued while masked would be sent then, and none of lparmgr's event sources (the
  system controller's buttons and thermal alerts) fires during the boot. No answer. ps2_emu sends 7.
- Service 9 (0x8001c144), op 1: the **inter-lpar parameter**, the data the GameOS left with lparmgr when it
  booted the PS2 mode (service 10 from the GameOS, at most 0x600 bytes, 0x8001b6c0); the answer is service
  10 with {1, 0, size (16 bits), 0} and the parameter's bytes, and lparmgr's size counts down as it writes
  them, so it is given once. The parameter is the first 0x4f0 bytes of vsh's PS2 boot parameters
  (`/dev_hdd0/tmp/game/ps2bootparam.dat`, psdevwiki PS2bootparam.dat: clock, product code, title id,
  language, time zone, network, video modes, the XMB's "PS/PS2 Upscaler" at 0x4cc and "Smoothing" at 0x4cd,
  ...), which vsh passes to `sys_sm_shutdown(0x8202, buffer, 0x4f0)` (vsh 0xd4e24). lv2 (4.93
  0x800000000000a928) sends it on service 10, sets the next operation from the call's operation (high byte
  0x82, rebooting the partition; low byte 2, the PS2 emulator) and asks lparmgr to shut the partition down
  (service 1). lparmgr turns the id into the partition kind (0x8001c080) and boots that kind's class, the
  `PS2_LPAR` one on a console with the PS2 chips, whose default.spp entry names the image
  `/local_sys0/ps2emu/ps2_emu.self` (`PS3_LPAR`'s is `/flh/os/lv2_kernel.self`; `/local_sys0` is the flash
  FAT the GameOS mounts as `/dev_flash`). Service 10 (0x8001b6c0) stores, for types 0 and 1, the length at +2
  (at most 0x600) from +8 of the packet; type 3 (0x80020b88) stops; other types are dropped. RPCS3's lv2 sends
  these messages through the model's lv1 (see "The GameOS on lv1"). ps2_emu only parses a parameter of exactly
  0x4f0 bytes (0x1f750); booted directly, without vsh, lparmgr has none and answers with size 0.
  The parameter's halfword at +8 is the console's product code (target id), which vsh takes from the PS code
  (`sys_ss_appliance_info_manager` 0x19004); ps2_emu turns 0x83 to 0x8e into the region of the PS2 BIOS
  (0x1fa34: 0x83 0, 0x84 1, 0x85 2, ...) and any other value, as on a direct boot, into 0. With a PAL BIOS
  (0x85) and vsh's HDMI setting, ps2_emu cancels the video input format change of the first 570 fields
  ("Cancel ChangeVideoInFormat", 0x777e4) and the model shows no BIOS logo (a PAL field); whether a console with a PAL BIOS and HDMI shows it has not
  been determined. The device type, IDPS
  and PS code carry the target id of the License Area setting (`sys_ss.cpp`), the region of the emulated
  console.
  The parameter also carries vsh's display settings: the halfwords at +0x118 and +0x11a and the bytes at +0x11c
  and +0x11d (0x1f888..0x1f8b0), which ps2_emu logs as "Vsh Setting HDMI:%d Res:%x RGB:%d" and
  "upScale:%d smoothing:%d". Res is a set of display modes vsh derives from its HDMI settings
  (`/setting/display/0/modeid` in the xRegistry). ps2_emu picks its output once, at boot (0x72a78, the display
  mode switch at 0x49328), and again only on the AV manager's monitor event 0x10000003 (0x49fcc -> 0x49c8c),
  not when the game changes its video format. With the upscaler off it starts from 480p and takes 576p
  (CELL_GCM_DISPLAY_576P, video id 6) when Res has bit 0x80 (0x72b14), so an NTSC game's 60 fields a second are
  then shown at 50. Seen with the emulator's dev_flash2: a modeid of 0x0ff87f7f (vsh's HDMI list offering 576p,
  greyed, with 720p, 1080i and 1080p) gave Res 0x3fff and 576p; after the XMB's Restore Default Settings and
  the initial setup's HDMI detection, modeid 0x0ff8707f gave Res 0x3f0f, the upscaler on and 1080p at
  59.94 Hz. How vsh maps modeid to Res and which of its settings made 576p mandatory has not been followed.
- Service 9, op 2: service 11 with {2, A, B, 0, C (32 bits), D (64 bits)} (0x8001c188). A and B are the
  operating system and boot failure reason the last partition's destruction left (0 at power-on). D is +0x60 of
  lparmgr's object for the partition, set only for the GameOS class (0x8001e464) and computed as a boot
  parameter only for "PS3_LPAR" (0x80019754), so 0 for the PS2 partition. ps2_emu keeps only byte 15, as a
  product code if it is 0x83 to 0x8e (0x1f7a0).
- Other operations of service 9 stop.

## Address translation of the guest (PPUThread.cpp, PPUInterpreter.cpp)

ps2_emu runs with translation on: thirteen 256 MB segments of its own table at 0x4ea930 ("work" at 0,
"user stack" 0x10000000, "sb mmio" 0x20000000, "sb work" 0x30000000, "spc area" 0x40000000, "rsx mmio"
0x50000000, "rsx gcmbar1" 0x60000000, "spu2 ram" 0x70000000, "pcm work" 0x80000000, "menu work"
0x90000000, and above 4 GB "iop ram" 0x100000000, "ps2 rom" 0x200000000, "memcard" 0x300000000), entered
into the SLB by its segment interrupt handlers (0x380, 0x480 -> 0x2ac0 -> 0x4a24, slbmte), and pages it
writes with `write_htab_entry`. The model is the architecture's (Book III v2.02 chapter 4):

- A supervisor thread runs one instruction at a time. Its data accesses, and its fetches with IR set, go
  through `ppu_supervisor_translate`: real mode addresses the memory from address 0 (the real mode limit
  lv1 sets is not determined); with relocation the SLB entry whose ESID matches (none: Data or Instruction
  Segment interrupt), then the selected address space's hash table (`lv1_htab_lookup`: primary and secondary
  hash, L and LP as `write_htab_entry` encodes them; no match: Data Storage interrupt with DSISR bit 1, or
  Instruction Storage with SRR1 bit 33), then the PP/key and N/G checks (protection: DSISR bit 4 / SRR1 bit
  36). A failed translation restarts the instruction at the interrupt vector with SRR0 at it.
- The translations are cached per effective page until the SLB changes (`slbmte`, `slbie`, `tlbie`,
  `tlbiel`, which the interpreter now executes) or lv1's hash table does.
- A page in the memory from address 0 is addressed where it lies. A page of a device window goes through a
  scratch page: a load asks lv1 for the registers before the instruction, a store hands them to lv1 after
  it (`lv1_device_access`). Code has to run where it was fetched from (EA equal to the address).
- Not modelled: the reference and change bits of the hash table entries.

## Gigabit Ethernet: 191, 193, 194, 197

The south bridge's dev0 (type 3), opened by ps2_emu. Every call checks the bus (above 4 ILLEGAL, other
than 1 NO_ENTRY, first argument) and device (other than 0 NO_ENTRY, second), then that the device is open.

- `net_set_interrupt_status_indicator(bus, dev, lpar_addr, 0)` (0x308204): WRONG_STATE unopened, a non-zero
  fourth argument ILLEGAL, the address 8-byte aligned in an ordinary memory region of the partition (ILLEGAL
  third), a second indicator DUPLICATE.
- `net_set_interrupt_mask(bus, dev, mask, 0)` (0x307fe0): WRONG_STATE unopened (state 2, 0x3080cc), a
  non-zero fourth argument ILLEGAL (0x308198); the mask goes to the device object (+0x20).
- `connect_interrupt_event_receive_port(bus, dev, port, irq)` (0x305cf0 -> 0x236924): irq 0 only (NO_ENTRY
  fourth), the device opened (NO_ENTRY), the port an event receive port of the partition (NO_ENTRY third),
  connected once (BUSY fourth).
- `net_control(bus, dev, code, v1, v2, v3)` (0x307d2c -> 0x244a84): codes 1 to 11. Code 1 is the MAC
  address, RPCS3's (`np_handler::get_ether_addr`). Code 2 is the port status (bit 0 link, bit 1 full duplex,
  bits 4 to 6 the speed); the model's cable is RPCS3's network setting, and only "disconnected" is followed:
  each PHY class lv1 can pick by the chip's id (0x3ac450: 0x35d3d0, 0x35d240, 0x35d310) starts with link,
  duplex and speed 0 and only a link coming up changes them, so the answer is success with no bit set. Code 4 is a traffic class's VLAN id (table in the code). Its DMA region uses the
  south bridge's I/O space as the USB controllers' do (type 2, 0xc0000000 for ps2_emu's first).

## Storage devices (bus 4): 170, 174, 197

lv1's storage subsystem (0x2527d0) creates its devices as it finds them; ps2_emu looks them up by type (its
scan 0x1d954 reads `bus{n}.type`, `num_dev` and `dev{n}.type`, then the bus and device `id`): the BD drive
(type 5, its CDVD, 0x224b0), the disk (type 0, "pata", 0x42ecc) and the flash (type 14, 0xfbc60).

- Repository (0x2524a4, 0x252670): `bus4` id 4, type 5, `num_dev` the devices registered. A device takes the
  next slot of a counter that starts at -1 (0x252808) when it is created; the slot is its `id`, the one the
  hypercalls take (0x236594: slots 0 to 6, -1 the storage system itself). Its node index is its registration
  order (0x252c50). Creation order (0x2528dc): slot 0 the type 0xff device (0x287a54), slot 1 the flash
  (0x288214: type 0xe, 0xfe with a vflash), then the ATA ports 0 and 1 (0x252924; the ATAPI device type 5,
  0x27187c, the disk type 0, 0x26d9d0), and a vflash device only with one (0x25deb0). Every device has
  `intr` 0 = {2, 0} (0x25254c). The public 3.41 repository dump (a NOR console: 0xff, 0xfe, BD, disk,
  vflash) matches this order. The model's console: 0xff, flash (0xe), BD (5), disk (0), in slot order (see
  "Approximations"). At boot lv1 writes a placeholder node for each of 7 slots (0x2520a0: id the slot, type
  0x20, `intr` 0 = {2, 0}, every other value {0, 0xdeadbeef}); a device that registers (0x252f08) writes its
  id, type, `blk_size`, `n_blocks`, `port` (method +312), `meddling` (+248) and `hosttype` (+304, the type for
  each class here), and the region probe (0x25b16c) writes `region<K>`.{`id`, `start`, `size`, `crypto`} for
  the K-th region a partition may see, then `n_regs`. The model's values: the type 0xff device 2048-byte
  sectors, 0x7fffffff of them, region 0 only; the flash lv1_flash.h's layout; the BD 2048-byte sectors,
  0x7fffffff, `meddling` 1, region 0 only; the disk its table's regions (`storage_repository_read`).
- `open_device(4, dev, flags)` (0x2545a4): the partition's LAID decides. A device not yet registered
  opens only for 0x1070000001000001; with no access list (`[[dev + 0x90] + 0x930]`) a disk opens only for
  0x1070000002000001 and 0x1070000001000001 (DENIED_BY_POLICY), other types for anyone. Two partitions can
  hold a device, a third is RESOURCE_SHORTAGE, the same one twice BUSY. That word is the one at +0x28 of the
  disk's region table (see "The disk" below), 0 for a disk without a table.
- `connect_interrupt_event_receive_port(4, dev, port, irq)` (0x23698c -> 0x255254): irq 0 (NO_ENTRY fourth),
  the port an event receive port of the partition and the partition an opener (NO_ENTRY third), once (BUSY
  fourth).
- `allocate_device_dma_region(4, dev, ...)`: through the south bridge's ATA controller of the device's port
  (0x258698; `[[dev + 0x1638] + 0x578] + 0x10` for the ATAPI device). The south bridge devices (0x3a9718, index:
  type): 0: 2 (Ethernet), 1: 0xa, 2: 0xb, 3: 8, 4: 9 (USB), 5: 4, 6: 0 (PCI), 7: 0xc, 9: 0xe, 0xa: 0xe,
  0xb: 7, 0xc: 0xe, 0xd: 0x10; the ATA controllers are 1 and 2, io base 2 << 32 and 3 << 32 (0x22d35c,
  0x22d374, the type table at 0x22d244: 2: 1, 4: 6, 7: 6, 8: 4, 9: 5, 10: 2, 11: 3, 12 and 14: 7, others 0).

### Storage commands: 248, 254 (lv1_bdvd.cpp)

- `storage_send_device_command(dev, cmd, cmdbuf, cmdbuf_size, databuf, databuf_size) -> tag` (0x3094e4 ->
  0x251be0): the device by slot (NO_ENTRY without an argument), held open by the partition (WRONG_STATE), then
  its method: a tag (16 per device, the lowest free, BUSY when none, 0x25397c); a data buffer with an address
  and a size has to be partition memory to the end of its region (an I/O address of the device's DMA regions
  is taken as such, not followed). The ATAPI device (0x272be4) takes commands 1, 2, 0x10, 0x11, 0x13, 0x14,
  0x19 to 0x1c, 0x21, 0x24, 0x26, 0x27, 0x29, 0x30 (ILLEGAL otherwise), checks lv1's access list for storage
  commands (0x31d34c) and puts the command in its queue (16 entries of 88 bytes at +0x1880). When the entry
  +0x1e08 names is free and the drive is ready, it starts the command on the drive at once (0x272d20..0x272e78)
  and the call returns with the command running; the drive's interrupt ends it. Otherwise the command waits in
  the queue for a timer (0x272eac..0x272f7c), which is not followed: the model stops when a command is sent
  while another runs.
- The access list is the `SCE_CELLOS_SS_INIT_LV1_ACL` entry of default.spp: 32-byte entries {LAID, LAID mask,
  key (command << 32 | ATAPI operation code, 0 = every command), permissions}; its storage table allows every
  command to the LAIDs 0x101..., 0x102... (the PS2 partition's) and 0x104..., and single commands to
  Linux's (0x108...).
- Command 1 sends a packet: Linux's `lv1_atapi_cmnd_block` (packet, length 12, blocks, block size, protocol
  0/1/2/3, direction). The BD drive model (`lv1_bdvd.cpp`) answers from the MMC command set; the status is 0
  or CHECK CONDITION with the sense key, ASC and ASCQ in its low 24 bits (Linux `decode_lv1_status`).
  Implemented: MODE SENSE(10) and MODE SELECT(10) of page 0x1a (Power Condition). Command 0x10 (0x272740,
  a data buffer of 8 bytes or more, no command block) has lv1 clear 8 bytes and run READ CAPACITY (packet
  0x25, 0x2624bc -> 0x268718) into them on the drive. Command 0x11 (0x27276c, a data buffer of 4 bytes or
  more, the command block not read) has lv1 clear the buffer's first word and run GET CONFIGURATION (packet
  0x46, RT 0 from feature 0, 8 bytes, 0x26235c -> 0x2685fc) into 8 bytes of its own; when it succeeds the
  completion (0x25ee80) writes the header's current profile (bytes 6..7) as a big-endian word. The VSH asks it
  before it takes a medium as a PlayStation disc (vsh.elf 0x51f180, refused when 0 or -1).
- For a disc the model holds (a folder or an image) the drive answers the commands the VSH classifies a medium
  with, adapted from SavitarDev/rpcs3 disc-stuff (sys_storage): GET CONFIGURATION with Sony's profile 0xff61
  and, asked alone (RT 1 or 2), vendor feature 0xff40 in the form the VSH accepts (vsh.elf 0x51f9ec..0x51fa28);
  REPORT KEY of key class 0xe0, format 3, byte 7 = 0, the drive's disc policy for a disc no service has
  authenticated (see the REPORT KEY entry below); READ
  TOC format 0, one data track and the lead-out, by address or MSF; READ DISC INFORMATION, a complete read-only
  disc; READ DISC STRUCTURE of BD media refused with ILLEGAL REQUEST, INCOMPATIBLE MEDIUM INSTALLED.
- Command 0x1a (0x272990, a data buffer of 12 bytes or more, the command block not read) is the medium poll lv2
  sends when it opens the drive: lv1 clears the buffer's three words and runs GET EVENT STATUS NOTIFICATION for
  the media class into 8 bytes of its own (0x25f838 -> 0x2687a8: 0x4a, polled, class 0x10, 8 bytes); when it
  succeeds the completion (0x25ee30) writes the event code (byte 4 & 0xf), medium present (byte 5 bit 1) and tray
  open (byte 5 bit 0) as big-endian words. The request ends with the packet's status.
- `storage_get_async_status(dev) -> tag, status` (0x3093ac -> 0x251e9c -> device method +280, 0x255df8, common
  to the disk, the BD drive and the flash): the device checks, then the partition's lowest-numbered done request
  of the 16 (+0xaa8, 48 bytes each), freed; without one a device event left for the partition as an opener
  (+0xa28/+0xa68, returned with tag -1), which the model's devices never post; then NO_ENTRY.
- The end of interrupt of a storage device's event receive port (0x2dfc5c) calls the listener the device put on
  the port when it was connected (0x2555c0 -> 0x253304 -> method +392, 0x253850): the port is raised again while
  one of the partition's requests is done and not yet taken with `storage_get_async_status`. A request that ends
  while its port is still latched (lv2's read of the next event, which lv1 answers at once) is reported that way.
- `storage_check_async_status(dev, tag) -> status` (0x30926c -> 0x255ad8): the same device checks, a tag above
  15 ILLEGAL; a request of the partition that is done gives its status and frees the tag, anything else is
  NO_ENTRY. ps2_emu's CDVD calls it from its interrupt handler (0x222cc) and waits for bit 0x4000 of its event
  flags (0x22254).
- The disc: `/dev_ps2disc/` of vfs.yml names the root of a host optical drive (`D:/`), a folder of a disc's
  files, or a disc image (`.iso`), named itself or as the only one in a folder with no SYSTEM.CNF (see "Proof of concept", "Storage").
- The tray: Emulation > Eject Disc opens it and Insert Disc closes it holding the image chosen (a disc in it is
  taken out first), while a guest operating system runs; START STOP UNIT with LoEj does the same from the guest.
  With the tray open there is no medium: commands answer NOT READY, MEDIUM NOT PRESENT - TRAY OPEN (3a/02;
  3a/01 for a closed tray with nothing in it). GET EVENT STATUS NOTIFICATION of the media class reports
  MediaRemoval once when the tray opens and NewMedia once when it closes, with the tray and medium bits (MMC-5
  6.6), and the first command after the tray closed other than INQUIRY, REQUEST SENSE, GET EVENT STATUS
  NOTIFICATION and the mode pages gets UNIT ATTENTION, NOT READY TO READY CHANGE (06/28/00). ps2_emu polls the
  media class every second while a game runs (0x24c94) and reads the tray bit (0x24cf4); GTA San Andreas shows
  its "disc tray is open" message and goes on when the disc is back. The drive tells lv1 of the change through
  the callback its device registers with its controller (0x2719e8 -> 0x260524, descriptor 0x337878, 0x27192c):
  device event 1 (0x25481c) for each opener that asked for events, then the device's event receive port is
  raised. lv2 on the GameOS polls the medium on it: a tray that is open ends the poll with no medium (0xaccb4),
  the storage manager's events 4 and 8 reach the handles, and the XMB takes the disc away; a disc put back is
  read again and started as on the console. The tray's contents stay across the boot of the executable the
  system software starts (ps2_emu for a PS2 disc), as the console's drive is the same; they are forgotten when
  emulation stops. Eject and Insert Disc act on lv1's drive on the XMB as in a guest.

### The disk (`lv1_disk.cpp`, `lv1_ufs2.cpp`)

The disk (storage device 3, type 0) holds what a console's holds where lv1 and ps2_emu look: a region table at
sector 0 and, in region 1, the GameOS's UFS2 file system, which is the emulator's `/dev_hdd0`. The volume is
made from that directory when the disk is probed: its metadata is built and kept in memory, its files' data is
read from and written to the host files, so what ps2_emu saves is what the XMB sees. Where inodes and blocks lie
is the volume's own placement, as on a console it is the GameOS's. A write that would change the file system's
structure (metadata, free blocks, a file's size) is not implemented and stops. On the console the sectors are
enciphered on the medium with keys of the console and lv1 deciphers them on the way; the model's are plain, as
lv1 hands them to a partition.

- **Regions.** When it probes the disk lv1 makes region 0, the whole device, with one access entry
  {0x1070000001000001, rights 3} (0x25aed0), then reads 4096 bytes at sector 0 (0x25b858): 64-bit big-endian
  words, +0x10 the magic 0x0face0ff, +0x18 0xdeadface, +0x20 a version (above 2 for this kind of table), +0x28
  a word that has to be 1 or 2 (otherwise no entry is taken; lv1 keeps the word with the device), and from
  +0x30 eight entries of 0x90 bytes: start sector, size in sectors (0: no region), eight access entries of LAID
  and rights. The layout is that of `struct disklabel` of the Linux PS3 patches. The model's table has one
  entry, region 1, with the GameOS's LAID (0x1070000002000001) and rights 3.
- **Region ids.** A request names a region by its position among the visible ones, in that order: those
  whose first access entry has rights -1 or bit 3 clear (0x25b14c). Flag bit 0, and bit 1 of a write, count
  all regions instead.
- **`storage_read`** (245, 0x2514c8 -> 0x254fb8): the access check, the region (NO_ENTRY), the bounds
  (ILLEGAL), then flags against 0xfffffffe00ffffd9 (ILLEGAL). **`storage_write`** (246, 0x2517b4 ->
  0x254cb4): the access check, flags against 0xfffffff800ffffc1 (ILLEGAL), the region, the bounds. The
  device's sector is the region's start plus the request's. Then the common request method (+0x140, 0x2572a0)
  takes a tag (0x25397c) and hands the request to the device class (+0x178): the disk's ATA device (0x26e7b0,
  queue at +0x1860, head +0x1de8) and the flash (0x28010c, queue at +0x1970, head +0x1ef8, started by 0x27b62c)
  start it at once when the head's entry is free (and the disk is ready), the call returning with the transfer
  running; the device's interrupt ends it. Otherwise it waits in the queue (the disk for a timer, 0x26ea14; the
  flash until the running request ends), which is not followed: the model stops when a request is sent to a
  device while one runs.
- **Access check** (0x25b5ac, for requests with flag bits 0 and 1 clear when the device has the check on):
  the region's access list is searched for the partition's LAID (0x25d59c) and its rights are tested against
  the flags with bit 0 (read) or bit 1 (write) set; no entry is DENIED_BY_POLICY, except that region 1 of the
  type 0 device at ATA place 2 (port 1, master; 0x26dbb4) is allowed to the LAID 0x1020000003000001, the PS2
  partition's (0x25b6f8..0x25b794).
- **ps2_emu** (0x42588..0x43e88) reads and writes region 1 with flags 0, 32 sectors a read, and runs its own
  UFS2 code on it: the superblock at sector 0x80, then the root directory; the memory card images are the
  files of `/savedata/vmc` (0x43dc8), and its boot parameters `/tmp/game/ps2bootparam.dat` (0x20368), which the
  XMB's `game_ext_plugin` writes before it starts the PS2 mode. Opening a disk without a table is
  DENIED_BY_POLICY.

## Memory: 0

- `allocate_memory(size, page_shift, arg3, flags) -> lpar_addr, 1` (0x2df470 -> 0x2dee58): size above 1 << 62
  or not a multiple of the page ILLEGAL (first), page shift outside 12 to 61 ILLEGAL (second), arg3 above 1
  NO_ENTRY (third), flags above 0xf ILLEGAL (fourth). lv1 takes the pages from its physical pool (0x2c14bc) and
  the address from the partition's allocator (0x2dea14); the second result is 1. Only arg3 = 0 and flags = 0
  are followed. The model backs the region with the emulator's main memory (`memory_regions`), reachable
  through the page table and the SPEs' DMA.

## The AV settings manager (vUART port 0)

lparmgr's "avset" (constructed with port 0 at 0x80007654, the port built for PS3_LPAR and the PS2 partitions
at 0x800073b8 -> 0x80007210 with a receive buffer of 0x800) serves Linux's PS3AV protocol: packets {u16
version 0x205, u16 size, u32 cid, ...} (receive loop 0x8000883c, command table 0x8000d460, answer 0x80007cf4).
The command executor (0x80007bb4) asks the command's class for the packet size (+0x18, 0 = any; status 0xa
when it differs), whether it is allowed (+0x28, status 0xc), then runs it (+0x10): code 0 answers at once,
code 1 queues the command (0x80007b04) and the answer comes when the AV manager runs it again internally
(its r7 = 0) after the System Controller (`/dev/sc0`) answers. A version other than 0x205 is status 3; an
unknown cid is dropped. Followed, with the class's size and permission (0x8000ce74 and 0x8000ce80 allow when
the byte at 0xc000cecc is set, which 0x800073b8 does for PS3_LPAR and the PS2 partitions); each answers status
0xd when its answer buffer has 11 bytes or less left, which the model's never has:

- 0x00000001 (0x80014030): keeps the version and ORs the word at +8 into 0xc000d050; status 0. With bit 31 of
  that word set it adds 4 bytes from 0x8001e9d0, not followed (stops).
- 0x01000001 and 0x02000001 (0x8000b508, 0x8000bce4): notify lparmgr objects; status 0.
- 0x01000004 (0x8000cc70): status 14 when the AV manager's format checks fail (0x80025b38, 0x800260ec, both
  through 0x800258c0 and 0x800259cc), else 0. For a partition whose type byte (+584 of the AV manager, 2 for
  PS2_LPAR, 0x800073b8) is not 0 they come down to: the head (word at +8) at most 1, the word at +12 at most
  16, the halfword at +18 at most 1, and the head's mode (+208) 0, which it is from 0x8002634c until command
  0x01000006 sets it (0x8002622c, not sent by ps2_emu).
- 0x01000009 and 0x0100000a (0x8000bbcc, 0x8000bc58): status 0 whatever the AV manager's call returns.
- 0x02000002 (0x8000c988 -> 0x80004b60): status 17 for an output (byte 8) other than 0, 1, 0x10, 0x20, 0x21 or
  a sampling frequency index (word at +20) outside 2..7, else 0 (0x80004918 sets the audio block).
- 0x02000003 (0x8000c8d0 -> 0x80004f60), 0x02000004 (0x8000c818 -> 0x800056e0), 0x02000005 (0x8000c760 ->
  0x800059f0), 0x02000007 (0x8000c5f0 -> 0x80004ea8): set the audio outputs or the audio block and always
  succeed; status 0.

What these commands write to the audio block and the display registers is not modelled (see "Proof of
concept", "RSX registers, audio and video"), except for what the display shows. That comes from AVB_PARAM
(0x04000001, Linux's `ps3av_pkt_avb_param`), which ps2_emu sends once for each port on every display mode
change (0x48168). Its video mode packet (0x01000002) gives the head's width and height, and its AV video packet
(0x00010001) gives the aspect the output signals (byte 19: 0 = 16:9, 1 = 4:3). The model passes both on to
RPCS3's presentation (`rsx::avconf`), so the head's whole picture fills a screen of that aspect, as a TV shows
the signal. ps2_emu sends 16:9 for the HD modes. For the SD modes it sends its "sq" setting (0x653748, printed
as "Setting Res:%x sq:%d"), which it picks at 0x72a78 from the resolution bits of the boot parameters (+136 of
its copy at 0x500d68). Each SD mode has a 4:3 bit and a 16:9 bit, for example bit 0 for 480i at 4:3 and bit 2
for 480i at 16:9. Booted directly, without the XMB's parameter, the bits are 1, so the SD modes are 4:3.
APPROXIMATION: RPCS3 shows all 720 samples of an SD line across the 4:3 or 16:9 screen; on a TV that width is
about 704 samples (BT.601), so the picture is about 2% narrower than on a TV.

The AV settings depend on state lparmgr keeps from the system's boot and the partitions it ran before
(the mute state object 0x800067c4, the AV version byte +0x210 from System Controller command 0x30 that sets
+0x212/+0x213 at 0x80006c7c), and the audio and video commands go to the System Controller. Next stop:
0x00020002 (`0205 0008 00020002 00000001`), queued: mute state (0x80016ce0, 0x80005f08), System Controller
packet 0x13 (0x80016ddc), status from its answer code (0x80016c98: 0x85 or 0x93 = 0, else 2).

## USB host controllers (lv1_usb.cpp)

ps2_emu drives the OHCI of controller 0 (interrupt 0x10) and the EHCI of controller 1 (interrupt 0xb)
itself; lv1 only maps their windows. The model follows OHCI 1.0a and EHCI 1.0 with big-endian registers
and descriptors (the Linux PS3 glue):

- OHCI: every operational register, frames every millisecond on the "lv1 USB" thread (frame number to the
  HCCA, periodic, control and bulk lists, the done queue and its write-back, interrupts through the
  controller's outlet). The root hub has 2 ports (ps2_emu handles HcRhPortStatus[0] and [1] only).
- EHCI: the capability and operational registers ps2_emu uses, micro-frames every 125 us, both schedules
  walked (QH, iTD, siTD, FSTN), the doorbell, frame list rollover, interrupts.
- Device DMA reaches the partition's memory through the DMA regions and mappings lv1 keeps
  (`lv1_map_device_dma_region`), from the thread's own view of the memory.
- Three devices are attached, all proofs of concept (see "Proof of concept"): the internal hub on controller 1
  with two DualShock 3 pads behind it, and the internal Bluetooth module on controller 2.

## Not determined yet (the emulation stops there)

- **DMA addresses of the other south bridge devices** (only the USB controllers' I/O space is followed).
- **The GPIO interrupt** (`bus1.dev3.intr`), which depends on the hardware configuration.
- **The threads' state when lv1 starts them** (`activate_logical_pu`, PMI 0x10007): the MSR and the
  registers. The Decrementer is followed (see "The partition").
- What PMI 0x10034 (0x3018fc -> 0x30aae8, an index up to 7 per partition) and 0x1002e give the partition.
- The end of interrupt of an I/O interrupt outlet, which re-arms its interrupt source.
- **The SPEs' other registers**: the privilege 2 registers but SPU_LSLR, SPU_Cfg and the SLB loads, the
  shadow registers but the execution state, and class 1 interrupts (MFC translation faults).
- **The devices on the USB ports**: the card reader and what is plugged in. The Bluetooth module, the internal
  hub and one pad are proofs of concept.
- **The Gigabit Ethernet device's traffic**: descriptors, DMA and interrupts, a link up, and the calls 185..190, 195
  and 196, which ps2_emu does not make with the link down.
- **The storage commands** other than the ones listed under "Storage commands", and the contents of the
  flash's other regions (see "Proof of concept", "Storage").
- **The disk** (see "The disk"): region tables of the other kinds (magic 0xdeadbeef or 0xc01dbeef, versions up
  to 2), lv1's second read when sector 0 has no table, whether the disk's access check is on (the byte the
  device is made with, 0x287f90), `sys.ac.misc` and the capability `ios.ata.region0.access`. A request the
  region's access list refuses stops, because the answer depends on them.
- **lparmgr's AV settings manager** (vUART port 0): the commands that wait for the AV hardware's answer
  (0x10002, 0x20002, 0x20003, 0x4000001 among those ps2_emu sends) are answered as done (see "Proof of
  concept"), and GET_MONITOR_INFO of port 0x10 (0x80016224) stops.
- The EHCI and OHCI interrupts, the virtual UART and the SPE outlets are re-armed on end of interrupt
  (listeners, 0x2dfd88); other I/O interrupt outlets stop there.
- The rest of the system manager services, and writes to port 10.
- `read_htab_entries` with the largest indices, for which lv1's bound check wraps and it reads past its
  table: it stops.
- `put_iopte` with ioid 0 the partition does not hold, which depends on `sys.pci.share` (see "I/O address
  spaces").

## Approximations

Values the model uses although lv1, ps2_emu and public sources do not determine them for a CECHA01. The
standing rule is that an undetermined value stops the emulation. Each entry here is an exception to it, made
because the boot uses the value and nothing fixes it: it is kept as small as possible, marked `APPROXIMATION`
in the code, and listed with what ps2_emu does with it, which is why it cannot change the boot. A value read
on a CECHA01 replaces any of them.

- **The chip's first BAR is a memory one of at most 1 MB** (`ps2_chip_bar0_size`). lv1 records a smaller
  memory BAR as 1 MB (0x232d18) and places the bus's first device at the start of the PCI window, so the
  window is 0x60000000 with 1 MB for any BAR up to 1 MB; ps2_emu maps the first memory window it finds
  and uses 4 KB of it (0x1d4ec..0x1d528).

- **System manager service 11's C and D**: C is the system controller's wake source (0xc000d2d8) and the
  GameOS's D a boot parameter lparmgr computes from system controller values (0x80019754); both are values
  of the hardware that have not been determined. The model sends C 0x200 and, to the GameOS, D 7, the values
  RPCS3's lv2 returned from `sys_sm_get_params` before it asked lparmgr; the PS2 partition's D is 0. A and B
  are determined: lparmgr stores them only through 0x800206dc, they start at 0, and a boot into the PS2
  partition (kind 2, 0x8001e2c0) sets them to 0 (0x80018f8c, 0x80018fc4 -> 0x800188d4) and boots by a path
  that leaves them (0x8001903c); a partition's destruction sets them (see service 2). ps2_emu reads only byte
  15 of the answer (0x1f770..0x1f7b0), so C cannot change its boot.
- **The Sony registers of the USB OHCI window** (0x800 to 0xfff): the model keeps what was written.
  ps2_emu's reset handshake at 0xff0 (bits 16 and 17 to read back set) and its writes to 0x804 and 0x80c
  are all it does with them.
- **USB controller constants that are not public**: OHCI HcRhDescriptorA's reset values but NDP (0; ps2_emu
  sets NPS and clears PSM), EHCI CAPLENGTH (0x10; ps2_emu finds the operational registers through it),
  HCSPARAMS but N_PORTS (no port power control, one companion owning both ports), HCCPARAMS (0: 32-bit,
  1024-entry frame list, no park). The port counts (2) are derived from ps2_emu's driver.

- **ps2_emu's word store to the first half of SPU_Cfg is ignored** (0x3f400). The register is
  64 bits wide, the modes are bits 62:63 and the first half is reserved (CBEA v1.01 16.4), and a privilege
  register whose high word is reserved does not allow a write of the high word (Cell BE Registers v1.5, 1.2,
  Table 1-2), so what the SPE does with one is not defined; the model treats it as a write to reserved bits,
  which has no effect (1.3). The value (3) is the one the loader already stored as a doubleword (0x1cc54).

- **The model's storage devices**: the CECHA01 has NAND flash, so no vflash (the loader
  parameter `sys.flash.ext` that makes one, 0x252870, is the NOR models'; psdevwiki: the vflash is on the
  disk of NOR consoles); its BD drive is on ATA port 0 and its disk on port 1, as on the console of the public
  3.41 dump (BD port 0, disk port 2 = port 1 master); the devices register in slot order, as there. So bus 4
  holds 0xff, flash, BD and disk with ids 0 to 3. ps2_emu finds them by type; the ids only come back in
  hypercalls.

- **The BD drive's Power Condition page starts with no timer**: the drive firmware's values have
  not been determined; ps2_emu only keeps them and then selects both timers off.
- **`ss.param.product.mode` is 0xff**: the console's EEPROM flag, "not in product mode" on a retail
  console as the public 3.41 dump shows; ps2_emu only compares it with 0xff (a failed read counts the same).
- **`sys.hw.config` is 0x110**: the console's hardware configuration word, a loader parameter lv1 also keeps as
  the repository node `sys.hw.config` (read by lv2's syscall 393, `sys_sm_get_hw_config`). Bits followed: 0x10
  the BD drive (the VSH opens it only with it, vsh.elf 0x436c14), 0x100 PlayStation 2 hardware with the Emotion
  Engine and 0x2000000000000000 the Graphics Synthesizer alone (explore_plugin 0xdd9a8 takes a PlayStation 2
  disc as playable with either and as unsupported, reason 9, otherwise), bit 60 the BD drive's `meddling`
  (0x2718bc). psdevwiki (PS2 Compatibility) gives a backwards compatible console's word as 0x20000000fffffeff, a
  Graphics Synthesizer only model, and the CECHA as the one with both chips: the model sets the drive and the
  Emotion Engine bits and leaves the others 0.
- **`allocate_memory` succeeds**: lv1 has no limit per partition there (0x2dee58 checks only the arguments).
  With the partition's byte at +152 clear it takes the pages one by one from the memory pool of the
  partition's node (0x2df204: 0x2cdc6c on +80, then 0x2cd870), a buddy allocator (0x2c14bc -> 0x2beaf4) that
  tries to reclaim pages once before it fails (0x2bf24c, 0x2c1378); whether the pool has the pages left
  depends on everything lv1, its processes and the partition took since the boot, which is not followed. In
  the PS2 mode the GameOS partition does not exist; ps2_emu's memory card cache (17 MB) is the first such
  allocation.

- **The buffer size of lparmgr's end of port 2** (`peer_rx_buffer_size`, 0x800). lparmgr builds the
  partition's end with 0x800 bytes and opens its own end as `/proc/partitions/N/vuart/2`; how lv1 builds that
  end (`vuart_file.cc`) is not followed. lv2 reads it (parameter 5) for its transmit trigger, the peer's size -
  1, and compares it with the peer's bytes (parameter 6, 0) when a transmit interrupt comes; the model's peer
  takes every byte at once, so the transmit side never waits whatever the size.

### Defaults the model starts from

Not values lv1 was seen to produce: what the model has where lv1's own path has not been followed.

- **IOIFC `trxba` is zero.** A hardware register of the south bridge that nothing in lv1 writes; lv1 prints
  a warning when it is not zero (0x22dc7c). It would move every USB DMA address.
- **Registers lv1 leaves undefined after a hypercall** (see "Status codes and registers"): the model gives
  0 for the unset results of runtime-registered calls (lv1 leaves stack residue) and does not reproduce
  r0, CTR, XER and the volatile CR fields. ps2_emu provably never reads them.

## Proof of concept

Everything above this section was written under the rule of "Sources": an answer comes from lv1, from ps2_emu or
from a public source, and what is not determined stops. To get from the start of ps2_emu's PS2 emulation to a
game on screen with sound, that rule was set aside for the items below. Each is marked `PROOF OF CONCEPT` or
`APPROXIMATION` where it is in the code. They say what the model does, what it rests on, and what is not known;
none of them should be read as a description of the console.

### Answered without being followed

- **PlayStation 2 disc authentication** (`dispatcher_receive`, vUART port 10, SS packet 0x5005 to the Secure
  LPAR Loader's dispatcher; served on the console by lv1 process 4, 0x8001e724 -> 0x80020638, which authenticates
  the disc with the drive). Answered with return value 0 and no output: the console's security
  components are outside what this model covers. ps2_emu ignores the result at both call sites (0x24b78, 0x25438).
- **AV settings** (vUART port 0): the commands that hand a request to the AV hardware and answer from its
  reply (0x10002 through 0x800171c8, 0x20003 through 0x8001352c, and 0x20002 and 0x4000001) are answered with
  status 0 and no data.
- **GET_MONITOR_INFO** (0x4, 0x80016b24) of HDMI port 0 or 1 is answered as lparmgr answers for a port with no
  monitor: status 0 and the 204 bytes of `ps3av_info_monitor` cleared but the port (0x8001548c), monitor type 0,
  which 0x8001652c gives when the monitor byte of the AV hardware's reply (+18) has its low 7 bits clear. The
  model has no HDMI monitor. APPROXIMATION: that the AV hardware answers a read of an empty port as completed
  (0x8d at +16, else lparmgr answers status 2 without data, 0x80015340) with that byte 0 has not been
  determined. ps2_emu asks for port 0 while it sets its audio up (0x48b4c) and reads the 60 Hz and 50 Hz
  resolution bits (+28, +36); before, the model answered without data and ps2_emu read whatever its buffer held.
- **Gigabit Ethernet** `net_control` code 7 (wireless coexistence, 0x244be4): BUSY, as with the wireless module
  not running.

### Interrupts

- A stop request to an SPE waits (at most 20 ms) until the emulator's SPU thread has been seen executing: on the
  console the SPE has run thousands of instructions by then, and ps2_emu's loader relies on it (0x1cc74).

### Storage

- **Flash** (`lv1_flash.cpp`): region 2 is a read-only FAT16 volume made from the emulator's `/dev_flash`, as
  large as the region. lv1 takes the regions from a table on the flash itself (0x25b858, magic 0x0face0ff);
  the model has the table's layout from public facts (`lv1_flash.h`), not the table, the regions' access lists
  or the contents of every other region. The BD drive's `meddling` follows bit 60 of `sys.hw.config` (1, as in the public dump). The region, bounds and flag checks of
  `lv1_storage_read` follow lv1 (0x308b88 -> 0x254fb8). Its DMA region uses I/O base 7 << 32, the south bridge
  device types 12 and 14 of the type table (0x22d244); the flash's own path was not followed.
- **BD drive** (`lv1_bdvd.cpp`): packets go to a host optical drive by SCSI pass-through (Windows), whose
  profile is reported as Sony's 0xff61/0xff60 when the disc's SYSTEM.CNF names BOOT2; a folder is served as a
  synthetic ISO 9660 volume whose file placement is the model's (`lv1_iso9660.cpp`). The drive's raw read 0xD1
  (2064-byte DVD data frames, ps2_emu 0x22b78) is put together from READ(10): ID 0x20 and the sector number plus
  0x30000, the IED, CPR_MAI and EDC left 0; a host drive's disc is taken to have one layer.
  For a disc the model holds: GET CONFIGURATION answers the feature header alone for RT 0 and 1 (the drive's
  feature list has not been determined; ps2_emu reads only the profile), the 0xff40 descriptor has the bytes the
  VSH reads and 0 elsewhere (DERIVED WITH PUBLIC FACTS), and READ DISC INFORMATION leaves the lead-in and
  lead-out addresses 0. A host drive (not Sony's) is not given feature 0xff40 or the REPORT KEY answer.
  REPORT KEY class 0xe0 format 3 is the drive's disc policy, in byte 7. The Storage Manager (lv1 process 4)
  reads it the same way (0x80025060) and checks it per service (0x8001e96c): 0 for a disc change (packet 0x5007
  service 0x43, 0x8001fd94), 2 for a PS3 disc insert (0x5007 service 0x53), 3 for a PS2 disc insert (0x5004
  service 0x52, 0x80020ac0). It moves from 0 only when the Storage Manager authenticates a disc through the
  drive's secure channel (sv_iso_spu_module, "HW: not ps3 disc, set policy" at 0x800200c0), so a disc just
  inserted answers 0. The VSH reads it when it classifies a medium (vsh.elf 0x507650 from 0x500ea4).
- **Disc image** (`lv1_iso9660.cpp`): the sectors of both layers in order. A second primary volume descriptor
  right after layer 0's volume (its size at byte 80 of the descriptor in sector 16) marks layer 1's start.
  READ DISC STRUCTURE format 0 reports a read-only disc with ECMA-267's values (0x01, 0x02, layers, density)
  and the layer's data area from 0x30000; ps2_emu takes the number of layers and the data area from it
  (0x24ef8..0x24f68) and passes 17 bytes on to the PS2 side. A layer 1 sector's frame has ID 0x21 and its number
  counted from 0x30000 again. The image does not record the track path: two layers are reported with parallel
  track paths (APPROXIMATION, as PCSX2 reports an image). Gran Turismo 4 (SCUS-97328, layer 1 from sector
  1 317 056) boots from an image and plays its demo race, reading layer 1.

### The GameOS on lv1 (`rpcs3/Emu/Cell/lv2/lv2_lv1.cpp`)

lv2 4.93 is read from the decrypted kernel; the addresses are lv2's. Its storage path, as modelled:

- A wrapper per lv1 storage device polls the medium and sends READ CAPACITY and command 0x11; its state changes
  give events 7, 9, 3 (profile) to the storage manager once the device is registered (0x286a94). The device ids are
  the ones the manager's start fixes per kind (0x287438). Registration also registers each region as config
  service 1, data device id | region << 32 (0x281c88), unless region 0's record has +56 set (a BD whose meddling
  has bit 0 clear).
- `sys_storage_configure_medium_event` (612) on fd 0 adds a config service listener on service 1 (0x99060). The
  services already registered are replayed to it, and each gives the manager's own port event 257 (0x27dff0) with
  the service's data as the device. The VSH answers by opening each region and configuring its handle's port; an
  open replays event 3 when the device is identified.
- `get_device_info` (609), `get_device_config` (610) and `report_devices` (611) read the manager: the region
  records each wrapper fills when the device opens (0xa8e1c, by the device's type), the number of devices and of
  their regions, and the region ids from the last device registered. Internal errors go through lv2's table
  (0x27cfe8).
- `async_configure` gives the io buffer's pages to the device (0x2799bc -> the wrapper's 0xaa3fc): lv1 reserves I/O
  addresses for them (`allocate_device_dma_region`, the page size of the io buffer) and maps each page there with
  the flags 0xe000000000000000; taking the configuration down, or closing the handle, takes them back (0xaa170:
  `unmap_device_dma_region` per page, `free_device_dma_region`), refused while a command under way uses them. The
  commands themselves still carry the pages' partition addresses (0xab2d0 -> 0x7014c).
- `sys_storage_close` (601, 0x27bd88) takes the id (CELL_ENOENT without it) and tears the handle down (0x27f504):
  its session on the device (0x279300), each async configuration's port and io buffer, and its medium event port.
- `sys_storage_set_medium_polling_interval` (613, 0x27c3e8 -> 0x27d444) refuses 1 to 499999 microseconds
  (CELL_EINVAL). fd 0 (the manager's own object, which has no session) takes the interval without anything else. A
  handle's device keeps it at its wrapper's +136 (request 7). lv2's poller (*0x479b10) polls the wrappers registered
  with it at the smallest of their intervals. It has none in the model: a wrapper registers only when region 0's
  record has +56 set (0x286d44), and the BD drive's meddling is 1. The VSH's polling service gives the BD drive
  500000.
- `sys_io_buffer_*` (624..627) follow lv2's io buffer (object type 68): blocks rounded up to the alignment, pages
  of the size the flags select, a free list taken in order and a used list. `async_configure` (605) holds an io
  buffer for a handle and makes a port on the event queue; `async_send_device_command` (619) finds the used
  blocks `in` and `out` lie in (0x27e230), keeps the tag with `out`'s configuration and sends the command to the
  wrapper as a request of type 0 (0xacf40), with the blocks' real addresses. When lv1 ends it, the handle's
  callback (event 6) sends (tag, status with bit 63 when not 0, 0) on that configuration's port.
- `sys_ss_disc_access_control` (876) is lv2's getter (0x20000) and setter (0x20001) of a kernel word that starts at
  0 (*0x474b40). The VSH reads it only for a PlayStation 2 disc's profile (0xff60 / 0xff61) with a drive policy
  of 2 or 3, and drops the medium when it is 0 (vsh.elf 0x501238 -> 0x501258 -> 0x501038); with it set it goes on
  to `cellSsDrvPs2DiscInsert` (864, packet 0x5004 service 0x52, which lv2 refuses with 23 while the word is 0,
  0x22779c; any other service clears it). No 4.93 binary sets it: vsh.elf exports the wrappers as library
  `sysPs2Disc` (set 0xa84fd3c3, get 0xbb7cd1ae) and nothing imports it or calls 876 with 0x20001 (all vsh
  modules, sys/internal, sys_init_osd, the PS1/PS2/PSP emulators, bdplayer). With the policy a disc just inserted
  has (0) the VSH does not take that path: it registers the disc without the authenticated flag, and the XMB
  shows it as a PlayStation 2 disc when `sys.hw.config` has PlayStation 2 support (syscall 393, explore_plugin
  0xdd9a8).
- The manager's requests to a device go through the device's scheduler (0x2806dc -> 0x27af50). The scheduler is
  a fifo_disk_scheduler, or a 408-byte elevator when region 0's record has +60 set (0x282be4). Its worker
  (0x28484c) has at most one request under way. Requests that carry no sectors (the handles' commands, the
  polling interval) go on the scheduler's own list (0x27ab40); the worker takes that list first, in order
  (0x27aacc). The worker starts on the caller's thread (0x284be8) unless a request is under way. When a request
  ends (0x284f3c), the next one starts before the ended one is reported. A handle closed with requests still on
  the scheduler stops the emulation (not followed).
- The config service's callbacks to kernel listeners run on its thread `_cfg_cb_exec` (0x9e9c4). 0x9f5e4 puts
  each one in a table of 32 and sends its index on the thread's port 1. The thread calls them in order
  (0x9ff1c); the caller that registered a service or added a listener does not wait for them.
- The storage daemon (*0x479b10, thread `_storage_daemon`, 0x27a7d0) runs a device's events 3, 4, 7, 8 and 9 in
  order, from its queue of 10 (0x282010); other events go to the handles at once. Its wait has a timeout only while
  wrappers are registered with it for medium polling, which no device of the model is. The kernel side of the config service is kept apart from `sys_config.cpp`'s
  `lv2_config` (the same lv2 object, 0x974c4), so a `sys_config` listener does not see the storage services.
  Event 4 of a device stops the emulation (not followed).
- lv2's checks of a caller's rights are not modelled. They are 0x3560 and 0x3b38: the process's capabilities hold
  a mask. 0x38d8 checks a per-syscall table for a process with a bit at word 3, 0x800000000. The capabilities
  are kept by process id at *0x3e2210 (0x507f4): its authority id, then two sets of four words. Process creation
  adds them (0x26b770, from the process's +816..+888). The SELF loader fills those fields with what the SPU's
  loader gives back (0x5004 -> 0x4bb8 -> 0x6d38); how they come from the SELF's headers has not been followed.
  The callers seen are the VSH and its plugins, which pass: `sys_sm_get_hw_config`, 876, and
  `sys_dbg_finalize_ppu_exception_handler` (945). The VSH waits for its exception handler thread, which only
  945's event stops, before it reboots.
- `sys_dbg_initialize_ppu_exception_handler` (944, 0x8e5cc) keeps the event queue at the process's +592. It
  connects two kernel ports to the queue, 0x8000111100000001 (+600) and 0x8000111100000002 (+608). It fails with
  CELL_LV2DBG_ERROR_DEHANDLERALREADYREGISTERED when they are already there.
  `sys_dbg_finalize_ppu_exception_handler` (945, 0x8e7f4 -> 0x920c0) takes the same queue
  (CELL_LV2DBG_ERROR_DEINVALIDHANDLER for another). Port 1 sends it (-1, 0, 0), and then both ports go. Port 2
  carries the exceptions of the process's threads (0x3d190); the emulator stops on a PPU thread's exception
  instead.
- APPROXIMATION: the port ids `sys_storage_configure_medium_event` and `async_configure` return are the low word of
  the kernel port object's address on the console; the model numbers its ports from 1. The io buffers' pages
  come from 1 MB regions taken from `lv1_allocate_memory` (64 KB pages) instead of lv2's page allocator (0x60394),
  and the process sees them where lv1 put them instead of where lv2 would map them (0x60530): RPCS3's processes
  have no partition address for their own memory.
- Not yet through the manager: `read`, `write`, `async_read`, `async_write`, `async_cancel` and the rest are still
  the emulator's own `sys_storage`.

lv1's storage devices queue requests as lv1 does: a ring of 16 entries per device whose head runs, the others
waiting in order and started when the running one ends (the BD drive's 0x272be4 / 0x27394c to queue, 0x27305c ->
0x271ef0 to start the next). A drive that is not ready (holding the head on a timer, 0x272f18) does not occur in
the model.

Its system manager, as modelled:

- At boot lv2 sets up the virtual UART interrupt (0x17c8c -> 0x17ad0: a 32-byte bitmap in kernel memory,
  `configure_virtual_uart_irq`, the outlet on a plug with the interrupt thread `_uart_interrupt_handler`) and
  port 2 (0x264468: parameters 3 and 5 read, the transmit trigger at the peer's size - 1, the receive trigger
  at the port's size - 1, the mask at 0), then the thread `_sysm_proxy` (0x264b68), which reads a 16-byte
  header and its payload and dispatches on the service. A read with nothing to take adds the receive bit to
  the mask and waits for the interrupt (0x16b3c); the interrupt (0x174b8) reads the status, takes the bit out of
  the mask and wakes the reader. Writes go the same way with the transmit bit (0x16f90).
- `sys_sm_shutdown` (379, 0xa928): a parameter above 0x600 bytes or an unknown operation is 0x80010002. For
  0x8201, 0x8202 and 0x8204 the parameter goes to lparmgr as service 10 (type 1, 0x264798), the operation's
  high and low bytes are kept, and service 1 {1, 1} asks for the shutdown (0x263e98). lparmgr's shutdown command
  (service 3, type 1, 0x2649cc) is answered with service 5 {2, operation, operating system, 0, 0} (0x263d20) and
  the response, service 2 with type 0 (0x263d94).
- After starting the thread lv2's boot asks lparmgr for service 9 ops 2 and 1 ({1, op}, 0x265518). Service 11's
  answer (0x261a94) keeps A (+2032), B (+2033), C (+2048) and D (+2040) and sets event 1; service 10's
  (0x261ac0) keeps the inter-lpar parameter (at most 0x600 bytes at +488, its size at +2024) and sets event 2.
  `sys_sm_get_params(a, b, c, d)` (380, 0xa798) waits for event 1 (10 seconds, then the kernel panics,
  0x261c00..0x261cec) and writes four 64-bit values; `sys_sm_get_inter_lpar_parameter(buffer, size)` (381,
  0xa650) waits for event 2 (0x261d38), is 0x80010002 for a parameter larger than the size, copies it and
  returns its size. vsh reads them at boot: after ps2_emu's "Turn Off the System" A is 2 and the parameter's
  code 1, and vsh powers off (`sys_sm_shutdown(0x100)`, which ends the run).
- Not modelled: `lv1_gpu_attribute(0x203)` at the start of `sys_sm_shutdown` (RPCS3's lv2 drives the RSX
  itself), the kernel's own shutdown before the answer (0x8a688, 0x8a59c, 0x267a80, the callbacks at 0x363b30),
  service 8 with 0x1f from lv2's boot and the check at 0x2642d8. The other services arriving at `_sysm_proxy`
  (4, 20 and the even ones from 14) stop.

### USB devices (`lv1_usb_ds3.cpp`, `lv1_usb_bt.cpp`, `lv1_usb_hub.cpp`)

- The **internal hub**, the CECHA01's GL852 (psdevwiki GL852), sits on root port 1 of controller 1, where
  ps2_emu looks for it: it keeps the device on each root port (0x31378, called per port from 0x37120), takes
  the one on port 1 for the internal hub and keeps it from the IOP (0x31d60 -> 0x3202c, "An internal hub is not
  recognized"), and gives a device behind it to the IOP's USB port 1 or 2 by the parity of its hub port
  (0x32094). The hub is a USB 2.0 hub class device with four ports, working at full speed under the OHCI and
  repeating transactions to the device on an enabled port. It reports itself self-powered: ps2_emu's power
  check (0x3e72c -> 0x33e5c) fails `sceUsbdSetConfiguration` with -20 for a 500 mA device behind a
  bus-powered hub. Its descriptors are made up but for Genesys Logic's vendor id, 05e3.
- Two **DualShock 3** pads (054c:0268) sit on ports 1 and 2 of the internal hub, each plugged in while the host's
  pad of its player (1 and 2) is connected: a hub port follows its device coming and going (C_PORT_CONNECTION).
  ps2_emu's pad driver gives a pad the first free of its eight places as it sets it up (0x14228..0x14248), so the
  pads take the players in the order the hub's ports come up, and it lights the pad's LED of that player. Which
  hub ports the front ports are wired to is not known. Its descriptors and input report are the public ones; feature report 0x01 is `01 04 00 0b 0c`
  and zeroes, 0xf2 carries a made-up Bluetooth address, GET_REPORT of output report 1 is answered with the
  input report. The status bytes are those of a wired pad, charging or charged as the host's pad reports its
  battery (hid-sony's `sixaxis_raw_event`), and the motion sensors (bytes 41..48, most significant byte first)
  are the host's pad's, at rest for a pad without them. The pad sends its input reports once feature report 0xf2
  has been read (hid-sony's `sixaxis_set_operational_usb`; 0xf4 `42 03` is the Bluetooth link's). A host's own
  DualShock 3 cannot answer the feature reports for the model: on Windows its driver gives its input report as
  feature report 0xf2. The output
  report (hid-sony's `sixaxis_output_report`) drives the host pad's motors as cellPad does (small 0 or 1, large 0
  to 255); a duration of 0xff runs a motor until the next report, the unit of the others is not public (logged),
  and the LEDs (ps2_emu lights LED 1 for player 1) stay RPCS3's own on the host's pad.
- The **Bluetooth module** (054c:0267, seven endpoints as ps2_emu's attach wants them, 0xff4f8) sits on root
  port 0 of controller 2 and is taken to be a high-speed device, because in the model ps2_emu only runs that
  controller's EHCI. Its HCI answers are a generic controller's, its address is made up, CSR BCCMD requests
  (0xfc00) succeed and echo, and there is no radio.
- Transactions complete at once, a port reset (root or hub port) is instantaneous, isochronous transfers stop the emulation, and
  an HCCA write while HcHCCA is not mapped is dropped.

### The PS2 bridge and the EE+GS core

`ps2_bridge.h` and `PS2_CORE_INTEGRATION.md` describe the register map and how each part of it is known. The
control register's ready bit is set as soon as the bridge is enabled. Registers 0x200..0x37f and 0x3c0..0x3cf
are handed to the core as the IOP registers they stand for. There is no common clock between the core and
ps2_emu's IOP.

### RSX registers, audio and video (`lv1.cpp`)

- The registers reached through `lv1_gpu_device_map` are plain storage, except the status bits below.
- **Audio block**: see `lv1_audio_out`. Its registers are Linux's snd_ps3 ones (`sound/ppc/snd_ps3_reg.h`)
  from RSX register 0x80100: DMA channels 0..9 at 0x210 + 0x20 * n (KICK, SOURCE, DEST, DMASIZE), the
  serial outputs' control at 0x6004 and the S/PDIF outputs' at 0x7200 and 0x7400. ps2_emu's requests all have
  EVENT ALWAYS (others stop), DEST target 1 (the FIFO) and a SOURCE target 3 that Linux does not name, read as
  an I/O address (an inference). The sample size and frequency are the console's: ps2_emu's audio mode packets (Linux's
  ps3av_pkt_audio_mode, PS3AV_CID_AUDIO_MODE) ask each port for two channels of 16-bit PCM at 48 kHz from
  the serial outputs, and serial output 0's AO_3WCTRL ASODB is 16 bits; other settings stop with "not
  followed". The clocks it sets (AO_MCTRL 0x23005000, AO_3WMCTRL 0xf0400100, divider 8) have no known
  frequencies. What is still the model's: the sample layout (8 channels, blocks of 64 frames, big-endian) and the silent buffer at I/O 0x20004200, read from what the SPU2 program sends;
  only serial output 0 is played, an S/PDIF request is over at once; a request's KICK bit is kept for the time
  its samples take; an output runs (ASORUN, SPORUN) as soon as it is enabled; the program is told of each
  buffer the FIFO takes with signal notification 2 = 0x101, one every 256 frames of real time from when a buffer
  is waiting. The host's queue does not pace the takes: when the signals followed the host device's reads, two
  came a millisecond apart and the program sent buffers its mixer had not filled yet (silences of 1 to 5 ms in
  Gran Turismo 4's opening). The drift of the host device's clock is taken up in its queue, a frame dropped or
  played twice outside 1024..4096 frames.
  How the console signals it, as far as followed: no PPE store reaches that register. ps2_emu maps the page of
  the SPU2 SPE's problem state that holds signal notification 2 (+0x1c000) at I/O address 0x30000000
  (`put_iopte`, ps2_emu.elf 0x4088c..0x408c0; SPU_Cfg has both signals in OR mode). It then programs an RSX
  unit at 0x8a000 (a window of its own in `gpu_device_map`; lv1 only clears 0x8a000..0x8a050 at reset,
  0x21ac68): entries at 0x8a200 + 0x10 * i of {0x3000000d (that I/O address and flags), a value, 0x100a0},
  entries 5 to 11 with the values 0x1, 0x10, 0x100, 0x1000, 0x10000, 0x100000, 0x1000000, and a table of
  bytes at 0x8a030.. (0x80 | entry) that routes sources 4..7 to entry 7, 8..11 to 10, 16 to 5, 20 to 6, 25,
  26 and 27 to 11, 9 and 8. The SPU2 program's handler takes 0x100 as a buffer freed and 0x1 as "send one",
  0x10 as "send two". **Not determined**: which hardware event each source is. Sources 4..7 match the four
  DMA channels (0..3) that carry the sound and 8..11 the four S/PDIF ones (4..7), an inference from the
  counts. `gpu_attribute(0x100, n, v)` stores v to RSX register 0x88280 + 4 * n for n in the mask 0xc00001c1
  (lv1 0x2108a8 -> 0x2191dc); ps2_emu's 0x302f00a (n = 7) and 0x303f00a (n = 8) have no public meaning.
- **Video input**: see `lv1_video_in_field`, `lv1_video_in`, `video_in_timings` and `rsx_register_load`. The
  signal has the timing of the GS's format (NTSC-480I, PAL-576I, NTSC-480P, NTSC-1080I, NTSC-240P, PAL-288P, the
  formats ps2_emu takes in, 0x783bc) and its fields are the GS's, in order and each with its parity, one every
  field's time on a fixed grid (a field that comes later than its slot begins on the next one; the grid begins
  again when the format changes; with more than one field waiting besides the newest, or one that has waited a
  whole field with another behind it, the oldest two are dropped, since the core and the grid run at the same rate
  and fields that piled up while the EE caught up after a slow stretch of the host would otherwise stay queued for
  good: six of them were 88 ms between the game and the screen, and a single one kept 31 ms where a field now
  waits 3 to 5 ms): the lines and scan of a field in 0x200290, by which ps2_emu tells the format
  (262/0xc, 313/0xc, 525, 563, 262/0x8, 313/0x8), the line and the field parity in 0x200294, and when a field ends
  the GS's last field of the parity captured. The capture window is ps2_emu's own (0x7642c, from its timing table
  0x767f8): 0x200280 the first video clock and line (476 and 18 for 480i, 244 and 36 for 480p, 235 and 20 for
  1080i, after the sync and the back porch), 0x200284 the video clocks and lines of the window; texel x of a line
  is video clock first + x * clocks / texels, the texels of a line being ps2_emu's (2880 for 480i, 720 for 480p,
  1920 for 1080i), the lines line_pitch apart (for 1080i two lines, the fields woven into one 1920x1080 buffer).
  APPROXIMATION: GS DISPLAY DX and DY count from the leading edges of the syncs. APPROXIMATION: while the core
  puts out no fields (ps2_emu holds it for about a second while it sets a new display mode up) the signal runs on
  the host's clock with the last format; reporting NTSC-480I there sent ps2_emu from 1080i back to 480i and on
  again without end. 720p and VESA signals, which ps2_emu does not take in, are given NTSC-480I's timing; for
  288p ps2_emu's table has no texels and 240p's are taken. 240p and 288p have not been tested; PAL-576I reaches Resident Evil 4's menus. ps2_emu points the capture at one of two destinations by the parity it reads (bit 31
  of 0x200294, 0x7886c; 0x78c3c, 0x7890c); the model writes into the destination ps2_emu stored last the lines of
  the parity it had read then, which keeps the weave right when ps2_emu, slower here than on the console, leaves
  a field out. ps2_emu's display loop waits for its flips (label 64, 0x78f94..0x7907c), which the RSX makes at
  the display's vertical blank, and reads the parity a few milliseconds later; it locks the display to the
  signal (HDMIExtSyncProcess, ExtSyncCheck 0x77cf0) only for 240p signals (0x78aa4..0x78df8), so for 480i the two
  clocks are separate crystals of the same frequency, and their phase is whatever it was when the mode started.
  The display's vertical blank follows the video id of the mode ps2_emu sets (AVB_PARAM's video mode packet,
  the u32 at +16): lparmgr refuses ids 2, 4 and those above 41 (0x80025c9c), turns the others into an index of
  its mode table with the jump table at 0x80025d3c, and each entry of that table (0x80039148, 24 bytes) starts
  with the mode's field rate as a float, 59.94, 50, 60, 23.97, 24 or 47.95 Hz. The model sets RPCS3's vblank
  rate to it (an integer rate, with the NTSC fixup for the 1000/1001 rates), and RPCS3's vblank thread takes a
  new rate from its last vertical blank. ps2_emu sends id 16 (480i) for an NTSC game and 3 (576i) for a PAL one (Resident Evil 4, PAL: 50 Hz).
  APPROXIMATION: before ps2_emu's first mode, the head is taken as running at NTSC's rate; on the console it runs
  in the mode the GameOS left, which depends on the system's settings.
  APPROXIMATION: the phase, which the model sets with the signal's fields beginning half a field after a vertical
  blank (here ps2_emu's reads wander by milliseconds with the host's scheduling, and a read that crosses a
  field's end captures a field twice or not at all; this phase keeps them furthest from it), and the moment a
  field takes its destination, taken as the field's end. With it, P3 captured 4 of 6040 fields twice or not at
  all, at a 45 ms stall of the host (5% before, with the display on the host's own frame limit). How the block
  itself times fields has not been determined.
- **RSX semaphores** (`rsx_methods.h`): the libgcm linked into ps2_emu binds both semaphore context DMAs
  (methods 0x60 and 0x1a4) to handle 0, which in lv1's driver is the context's NV1_NULL object (class 0x30,
  0x214088); its semaphore objects are 0x66606660 and 0x66616661 (0x2145a0..0x2145d8). What the RSX does with
  semaphore methods through a null context DMA has no public description; handle 0 is taken as the default
  semaphore objects. Subchannel 2, which ps2_emu binds to that same handle 0, is followed: NV1_NULL does nothing
  (envytools, PGRAPH overview), so its methods do nothing; another object bound there stops.

### The emulator's side (not console behaviour)

- The guest's printf stub (0x3bc4) is hooked to the log channel `ps2_emu`; it changes nothing the guest sees.
- `lv1_load_guest_os` forces the PPU interpreter and "MFC Commands Shuffling Limit" 1: the emulator's SPU takes
  the decrementer interrupts of ps2_emu's "timer" program only on that path. It also sets the frame limit to
  "PS3 Native" and the vblank to 60 Hz with the NTSC fixup (1001/60000 s), until ps2_emu sets its video mode:
  flips at the display's vertical blank, as the console's RSX makes them (see "Video input"). The vblank thread
  (`RSXDisplayEngine.cpp`) takes a rate set while it runs from its last vertical blank, not from its next
  second. The SPU changes in `SPUThread.cpp`
  (interrupts taken while stalled on SPU_RdInMbox, SPU_RdEventStat readable while an event is pending, stale
  barrier masks) follow the Cell BE documentation as far as it was read and are limited to lv1's logical SPEs.
- The LLVM "island" (`ppu_compile_supervisor_island`) compiles ps2_emu's IOP core (0x4aa78..0x4d16c of 4.93).
  Inside it storage protection is not checked. An External interrupt sends the thread back to the interpreter at
  the next function's entry (the notification flag, `update_external_line`), where it is taken between two
  instructions; the Decrementer is only looked at in the interpreter, before every instruction like the External
  condition (the host's time stamp counter against the point before which DEC cannot have gone negative, so that
  the timebase is read only then).
