# Putting your own EE + GS + RDRAM behind ps2_emu on RPCS3

This is for developers of PlayStation 2 emulators who want to use their core as the "silicon" of the first
PlayStation 3 model. It says what the console does, which part of the PS2 a core has to provide, the interface it
plugs into, what is known of the chip that sits between it and the PS3, and what is not. `STATUS.md` says how
far the whole thing runs today and `lv1.md` documents the hypervisor model.

Every statement here is marked by how it is known:

- **[RE]** read out of the firmware (`ps2_emu.elf` 4.93, `lv1.elf` 4.93), with the address where it is;
- **[OBS]** observed in the register traffic of a running PlayStation 2 boot, not read from code;
- **[INF]** inferred: it fits what was read and observed, and nothing else was tried or proved;
- **[MODEL]** a choice of this model, not a property of the console.

Nothing about the chip is public. Treat **[INF]** and **[MODEL]** as starting points, not as a specification.

## The idea

The CECHA01 (and the other launch models) runs PS2 software on real PS2 silicon: the Emotion Engine and the
Graphics Synthesizer in one chip (CXD2953AGB) with its RDRAM, behind a bridge chip (CXD9208GP, PCI id 104d:820e)
on the south bridge's PCI bus. Everything else a PS2 had is software: `ps2_emu.self`, which the firmware boots
as the operating system of its own lv1 partition.

| PS2 part | On the CECHA01 | On RPCS3 |
|---|---|---|
| EE (R5900, VU0/VU1, DMAC, IPU, timers, INTC, SIF's EE side), GS, 32 MB RDRAM | the EE+GS chip | **your core** |
| The bus between the EE and the IOP (SIF, the IOP's DMA channels 9 and 10, ICFG) | the bridge chip | bridge model + **your core** |
| IOP (R3000A, its RAM, the BIOS's IOP modules, CDVD, pads, memory cards, USB, network) | software in ps2_emu, on the PPE | ps2_emu, unchanged |
| SPU2 | ps2_emu code on an SPE | ps2_emu on an RPCS3 SPU |
| CDVD drive | the PS3's BD drive, through lv1 storage | `lv1_bdvd.cpp`: a host drive, a folder or an image |
| Video out | the GS's signal into the RSX's video input | `lv1_video_in_field` (a proof of concept) |
| Audio out | the RSX's audio block | `lv1.cpp` (a proof of concept) |

So a core needs **no IOP, no CDVD, no SPU2, no pads**. It needs the EE, the GS, the main memory, and the EE's
half of the SIF; and it has to behave, towards ps2_emu, as the bridge and the chip behind it do.

## What the core is given and what it must do

The boundary is `ps2_chip_interface.h` (MIT licensed, C). The host side is `ps2_bridge.cpp`.

```c
typedef struct ps2_chip_host
{
    void* opaque;
    uint8_t* iop_ram;        /* the IOP's 2 MB of RAM, in host memory */
    const uint8_t* rom;      /* the 4 MB boot ROM: the BIOS, as ps2_emu placed it */
    void (*iop_interrupt)(void* opaque, uint32_t i_stat_bits);
    void (*log)(void* opaque, int level, const char* message);
    void (*field)(void* opaque, const uint32_t* rgba, uint32_t width, uint32_t lines, uint32_t pitch, uint32_t x0,
        uint32_t y0, uint32_t background, uint32_t field, uint32_t standard, uint32_t interlaced);
    uint32_t ee_core;        /* 0 interpreter, 1 recompiler */
    uint32_t vu0_core;
    uint32_t vu1_core;
} ps2_chip_host;

uint32_t  ps2_chip_interface_version(void);            /* PS2_CHIP_INTERFACE_VERSION, 6 */
ps2_chip* ps2_chip_create(const ps2_chip_host* host);
void      ps2_chip_destroy(ps2_chip* chip);
void      ps2_chip_reset(ps2_chip* chip);
void      ps2_chip_iop_register_written(ps2_chip* chip, uint32_t iop_addr, uint32_t value);
uint32_t  ps2_chip_iop_register_read(ps2_chip* chip, uint32_t iop_addr);
```

`ps2_chip_run` and `ps2_chip_ee_pc` are declared too; the host calls neither today.

1. **Create.** Called once per boot, when ps2_emu enables the bridge. `iop_ram` and `rom` stay valid until
   `ps2_chip_destroy`. The core must be able to be created again in the same process after a destroy: RPCS3
   restarts emulation without restarting the process, and ps2_emu's own menu (the PS button) takes its
   partition down for Quit Game (back to the XMB) and Reset Game (ps2_emu boots again in the same run, and
   creates the core again when it enables the bridge).
2. **The BIOS.** The EE's boot ROM is `rom`: ps2_emu copies the BIOS it carries in its own image into the ROM
   window before it enables the bridge **[RE: ps2_emu logs "EMU_START" then stores the enable]**. Do not load a
   BIOS file. `rom` is 4 MB; map it where the EE has its ROM (0x1fc00000) and reset to 0xbfc00000.
3. **Reset.** `ps2_chip_reset` starts the EE. **[MODEL]** The reference core runs the EE on a thread of its
   own from here on; the host never drives it. The thread must stop in `ps2_chip_destroy`. A reset must also
   clear whatever state of the previous core outlives its destroy. **[OBS]** PCSX2's recompiler keeps the
   protection of each page of the EE's RAM in a static table, and `VMManager::Reset` clears it
   (`mmap_ResetBlockTracking`) before the caches. A core that left it out ran, after Reset Game or after Quit
   Game and a new start from the XMB, stale blocks of the first core's kernel: the kernel took SetupHeap
   (syscall 0x3d) for an undefined syscall and the screen stayed black.
4. **IOP memory.** The EE reaches the IOP's RAM through the SIF's DMA only (see below); write into `iop_ram`
   directly. ps2_emu's IOP executes from the same memory, so there is nothing to invalidate on the core's side.
5. **IOP registers.** ps2_emu's software IOP forwards its accesses to four register blocks to the bridge, and
   the bridge model forwards them to the core with the IOP's own addresses:

   | IOP address | What | The core must |
   |---|---|---|
   | 0x1f801080..0x1f8010ff | DMA controller 1 (channels 0..6, DPCR 0x10f0, DICR 0x10f4) | keep the registers **[OBS]** |
   | 0x1f801500..0x1f80157f | DMA controller 2: channel 9 = SIF0 (0x1520), channel 10 = SIF1 (0x1530), DPCR2 0x1570, DICR2 0x1574 | run SIF0/SIF1 when CHCR bit 24 is set, raise their flags in DICR2 **[OBS]** |
   | 0x1d000000..0x1d00007f | the SIF registers (MSCOM 0x00, SMCOM 0x10, MSFLG 0x20, SMFLG 0x30, control 0x40, BD6 0x60) | the IOP's view of the EE's 0x1000f200.. registers **[OBS]** |
   | 0x1f801450..0x1f80145f | ICFG | read with bit 31 set; a write with bit 1 set interrupts the EE (INTC SBUS) **[RE]**, below |

   Values are in host byte order (the bridge model converts the bus's little-endian words). Writes arrive on
   ps2_emu's threads, not on the core's: lock or queue.
6. **Interrupts to the IOP.** Call `iop_interrupt` with the bits of the IOP's I_STAT the EE side causes:
   `0x001` vertical blank start, `0x800` vertical blank end, `0x002` SBUS (the EE wrote the SIF's interrupt
   bit), `0x008` DMA (a SIF0 or SIF1 transfer of the IOP's side finished; set the channel's flag in DICR2
   first, ps2_emu reads and acknowledges it) **[RE: the notification words ps2_emu programs, 0x1d6d8..0x1d7cc]**.
   The call stores a word into an SPE's signal notification register and may block for a moment.
7. **The video signal.** Call `field` once per vertical blank with the field of the signal the PCRTC put out:
   one 32-bit value (R, G, B, A in memory order) for each video clock of each line, both read circuits merged
   (PMODE), each placed by its DISPLAY register (DX, DW and MAGH in video clocks, DY, DH and MAGV in lines,
   halved on an interlaced signal; a buffer in field mode holds the field's lines only). `x0` and `y0` place the
   values in the signal as DX and DY count; the rest of the field is `background` (BGCOLOR, 0x00BBGGRR).
   `field` is PCSX2's GSvsync field (0 the even lines, 1 the odd ones), alternating on every interlaced signal:
   PCSX2 holds CSR.FIELD at 0 when SMODE1's CMOD is 0 (1080i), and the reference core alternates the signal's
   field there itself. `standard` is the GS's format (`PS2_CHIP_VIDEO_*`, from PCSX2's GetVideoMode) and
   `interlaced` SMODE2's INT; the lv1 model takes the signal's timing from the two. Each circuit reads its buffer from
   DISPFB's DBX and DBY: games blend two circuits a line apart as a flicker filter (PCSX2's anti-blur, which
   undoes that, is off in the reference core). Nothing is scaled on either side.
   **[MODEL]**, see "Video" below.
8. **Speed.** **[MODEL]** Nothing synchronises the core with ps2_emu's IOP: there is no common clock. The
   reference core throttles the EE to 59.94 vertical blanks a second and otherwise runs flat out. See
   "Timing" for what that costs.

A core that implements those six functions and those callbacks is complete as far as RPCS3 is concerned. Name
the library `ps2_chip.dll` and put it next to the emulator (only Windows is written; `core_create` in
`ps2_bridge.cpp` is the place to add another loader).

## The bridge's registers (BAR0, 4 KB used)

ps2_emu's PPE code only stores to the bridge while it sets it up (0x1d6d8..0x1d7cc). After that every access
goes through an SPU program ("sif", image at 0x4ae9a8, running on a logical SPE): the PPE sends it an offset
(`offset | 0x80000000` and a value for a store) through the SPE's mailbox and the program does the DMA to the
bridge. **[RE]**

| Offset | Meaning | How known |
|---|---|---|
| 0x000 | control. The program stores byte 0 = 1 (enable) and waits for bit 1 of byte 0 | **[RE]** 0x2b8..0x324 of the program. What the bit waits for is unknown: the model sets it at once **[MODEL]** |
| 0x010 / 0x014 | bus address and mask of the IOP's RAM (0xc0000000 / 0x1fffff) | **[RE]** |
| 0x020 / 0x024 | bus address and mask of the boot ROM (0xc0400000 / 0x3fffff) | **[RE]** |
| 0x080..0x0bf | four entries of 16 bytes: {bus address, word, a word not understood, 0x80}. The address is the SPE's SPU_Sig_Notify_1 through a third DMA region; the words are 8, 2, 1 and 0x800 | **[RE]** the stores; that an entry fires when the EE side causes that I_STAT bit is **[INF]** from the words |
| 0x200..0x27f | the IOP's DMA controller 1, little-endian | **[OBS]** layout matches (DPCR at 0x270, DICR at 0x274) |
| 0x280..0x2ff | the IOP's DMA controller 2: SIF0 at 0x2a0, SIF1 at 0x2b0, DPCR2 0x2f0, DICR2 0x2f4 | **[OBS]** SIF traffic; ps2_emu toggles 0x2fc after a DMA interrupt, meaning unknown |
| 0x300..0x37f | the SIF registers, as the IOP has them at 0x1d000000 | **[OBS]** |
| 0x3c0..0x3cf | ICFG (IOP 0x1f801450) | **[RE]** ps2_emu registers the IOP range at 0x6718 with handlers that subtract 0x1f801090 |

That the bridge behaves, behind 0x200..0x37f, exactly as the IOP side of a PlayStation 2's SIF does is **[INF]**:
ps2_emu's IOP modules are the PS2's own, they drive those registers as on a PS2, and a core that answers as a
PS2's IOP hardware would is enough to boot games. Registers the model has not seen used stop the emulation.

### ICFG

**[RE]** The BIOS's XPARAM2 module tests `ICFG & 0x80000000` (its 0x348) and skips its whole job when the bit is
clear; that job ends in the SIF register OSDSYS waits for. So on this hardware bit 31 reads set. Writing bit 1
raises the EE's SBUS interrupt, as on a PS2. The reference core does both in its IOP register handlers; they
belong to the hardware between the IOP and the EE, whichever side of the interface you put them on.

## Bring-up, in the order ps2_emu does it

1. ps2_emu finds the PCI device through lv1's repository and `lv1_pci_config_read`, maps BAR0, allocates DMA
   regions on bus 2 and stores the windows and the notification table (offsets below 0x100).
2. It loads its SPU programs ("sif" on one SPE, "timer" on another, SPU2 on a third).
3. It copies the BIOS into the ROM window, logs `EMU_START` and enables the bridge: **create** and **reset**.
4. The EE runs the BIOS. The first traffic is the BIOS's SIF initialisation: the EE waits for the IOP to set a
   SIF register (`sceSifInitRpc` on the IOP side), which needs ICFG bit 31 and working SIF0/SIF1 DMA.
5. The IOP reboots with the BIOS's IOPRP image, loads OSDSYS, and then the disc's modules. From here a core
   that boots discs in a PS2 emulator has seen everything.

What goes wrong first, and where to look:

- **Nothing happens after reset.** The EE is not at 0xbfc00000 or `rom` is not mapped.
- **The EE spins on a SIF register.** ICFG bit 31, or SIF1 (EE to IOP) not completing: the IOP learns of a
  transfer from the DMA interrupt (`iop_interrupt(8)`) with DICR2's flag set.
- **The IOP spins after the EE answers.** SIF0 (IOP to EE): the IOP starts it by setting bit 24 of channel 9's
  CHCR; the core has to consume the chain at TADR from `iop_ram` and clear the bit.

## Timing

**[MODEL]** This is the weakest part of the whole arrangement and you will meet it.

On the console the EE runs at its own clock and ps2_emu's IOP runs natively on the PPE, fast. Here the IOP is
PPE code that RPCS3 interprets (or compiles, for its inner loop), with every hardware access a message to an
SPU thread, and the core's EE runs on a host thread of its own. What the reference core does about it, and
what a core of yours has to do too:

- **Register accesses in order.** The bridge calls `ps2_chip_iop_register_written` and `..._read` from
  RPCS3's threads. The reference core carries every access out in the order it was made: a read waits until
  the writes made before it have been applied, as a register of the hardware would show them. Answering reads
  at once while writes still waited in a queue made ps2_emu handle one end of a SIF0 transfer twice now and
  then and restart the channel from a stale TADR; the EE then received packets of zeroes and jumped to a bad
  address. The accesses are carried out on the EE thread, or, while the EE thread waits for the host's clock
  (between two of its event tests, the core's state not in use), at once on the thread that makes them; the
  EE thread goes on once they are done. Waking the EE thread for each access and waiting to be woken in turn
  cost a read about 40 microseconds; carried out at once it costs about 2.
- **The EE at the console's clock.** The EE thread compares its cycles (294.912 MHz) with the host's clock at
  every event test and waits while it is ahead by more than 250 microseconds. An EE that ran a frame's cycles
  in a burst and slept until the vertical blank would see every answer of the IOP a frame late, and a game that
  talks to the IOP thousands of times while it loads would barely move. An access of the IOP side ends the
  wait: the EE carries it out and goes on at once, so it answers the IOP as the console's EE would. **[OBS]**
  Without that answer Persona 3 FES's EE and IOP waited for each other about 17 seconds after the game started,
  on a black screen. With it, Grand Theft Auto: San Andreas still has its traffic (cars and pedestrians in the
  streets); the game times a streaming step with timer 2 and generates traffic only when the step takes less
  than 4 ms, so an EE that runs far ahead of the host while it answers would show up there first.
- **No work on the EE thread that the console does elsewhere.** Whatever the EE thread spends outside the EE
  (drawing, handing a picture over) is time in which it answers no register access and falls behind the host's
  clock, after which it runs its cycles faster than the console's to catch up. The reference core runs the GS on
  a thread of its own (the GIF's packets, the vertical blanks and the resets go to it in order, as PCSX2's MTGS
  does), VU1 on another (PCSX2's MTVU), and makes the field of the PCRTC's signal on a third; it keeps PCSX2's
  rasterizer threads, and RPCS3 converts the pictures for the RSX's video input on its own thread. With the GS
  and VU1 on the EE thread, Grand Theft Auto: San Andreas kept the EE 9 to 18 ms behind the host while walking
  through Los Santos (the GS's transfers alone took a quarter of the thread's time).
- **The GS's interrupts from VU1's packets.** With VU1 on its own thread the SIGNAL, FINISH and LABEL of the
  packets it hands to the GS reach the EE through the VU1 thread. PCSX2 takes them only when the EE next starts
  VU1 or VIF1; the reference core takes them at every event test. Grand Theft Auto: San Andreas drew no HUD
  (radar, health, weapon) otherwise.
- **The buffers shown, read at the vertical blank.** The GS thread reads the buffers the PCRTC shows when it
  reaches the vertical blank, before the next frame's commands: read later, on the thread that makes the field,
  they may already hold some of the next frame.
- **A start of SIF0 before the store returns.** ps2_emu's IOP refills the source of a SIF0 transfer as soon
  as its store to channel 9's CHCR (bit 24) is done: mcserv sends a memory card file in pieces of 0x2000 bytes
  from the same IOP buffer (0x86a00 in Grand Theft Auto: San Andreas). A core that queues that store and starts
  the transfer later sends the start of the next piece in place of this one's (some 0x3e0 bytes of every
  piece), and the game reports its save as damaged ("Load Failed"). The reference core carries out a store that
  starts SIF0 before `ps2_chip_iop_register_written` returns; a start of SIF1 (channel 10) is still queued.
- **PCSX2's event scheduling.** With no IOP event pending, `iopEventTest` has to schedule the next look at the
  IOP a short way ahead (PCSX2's `iopWaitCycles`, 384 IOP cycles): the EE's event test converts the distance
  to EE cycles in an `int`, and a far one overflows there into an event test every 48 EE cycles.
- **The IOP side has to answer fast enough.** Persona 3 FES asks sdrdrv (RPC 0x90f0) again as soon as it
  answers, and the EE, at the console's clock, sends its next command about 120 microseconds after the reply.
  If one SIF exchange (the IOP taking the command's interrupt, some 30 register accesses, each a message to
  the "sif" SPU program and back, then the reply) takes longer than that, the IOP's higher-priority RPC server
  thread is busy for good: the lower-priority threads the game waits for (libsd's tick, ADX streaming) never
  run, and the game never turns its display on (both read circuits of the PCRTC stay off; the screen stays on
  the last picture of the PS2 logo while the sound goes on). Two things on RPCS3's side make it fast enough:
  an External interrupt sends ps2_emu's compiled IOP core back to the interpreter at once (it used to wait for
  the core to leave its compiled code, some 200 microseconds), and the "sif" program's SPU thread polls its
  mailbox for some 15 microseconds before it sleeps (a wake-up from a sleep took some microseconds per
  access). The reference core needs no pause of its own between the IOP's reply and the EE's next command,
  which earlier versions had.
- How close the two clocks come to the console's has not been measured. The interface has
  `ps2_chip_run(cycles)` for a host that would drive the EE by cycles instead; nothing calls it.

## Video

**[MODEL]** On the console the GS's analogue output goes into the RSX's video input; ps2_emu captures fields
into RSX memory, deinterlaces them with its own shaders and scales the result. The model has no video input
block: `lv1_video_in_field` keeps the core's last field of each parity and writes it where ps2_emu told the
block to capture, in the window ps2_emu gives it for the signal's format (for 480i 2880 video clocks from clock
476 and 240 lines from line 18, a texel a clock; for 480p 1440 clocks as 720 texels; for 1080i 1920), without
scaling. That DX and DY count from the syncs' leading edges is an approximation. The signal's fields are the
core's, in the order `field` hands them over, one every field's time of the format on a fixed grid; its format,
line counter and parity, which ps2_emu polls, follow them. ps2_emu's display loop follows the display's vertical blank (the frame limit is
set to "PS3 Native" at 59.94 Hz), a clock of the same rate, and the signal is put half a field away from it, an
approximation (see lv1.md, "Video input"); the display's vertical blank follows the rate of the video mode
ps2_emu sets. The model queues the core's fields only to take up the host's jitter: with more than one waiting
besides the newest, or one that has waited a whole field with another behind it, the oldest two go (in pairs,
so that the parities still alternate), and a field waits 3 to 5 ms before it begins. A core that hands its fields over in bursts loses fields rather than adding delay
between the game and the screen. A core cannot fix any of this from its side; give the signal, the right
`field` and the format.

The mode ps2_emu outputs is not the core's either: it takes it once, at boot, from the display settings the XMB
passes (lv1.md, "The system manager"). When those settings allow a 50 Hz mode and the PS/PS2 upscaler is off,
ps2_emu outputs 576p at 50 Hz, and an NTSC game's 60 fields a second are shown at 50 whatever the core does.

## What is established and what is not

Established by reverse engineering or by the traffic: the device's identity and position in lv1's repository,
the DMA windows, the notification table's addresses and words, the offsets of the four IOP register blocks, the
ROM contents, ICFG's bit 31.

Not established: the control register beyond its two bits, the third word of a notification entry, every
register outside the ranges above, whether the bridge has state of its own behind 0x200..0x37f, how the chip's
reset and clocks are sequenced, and anything about the GS's path to the RSX.

## Licensing

RPCS3 is GPL-2.0-only. Several PS2 emulator cores are GPL-3.0-or-later (PCSX2), which cannot be distributed
combined with GPL-2.0-only code; others use permissive or GPL-2.0-compatible licenses. `ps2_chip_interface.h`
is MIT licensed so that a core can be built and licensed on its own, as a separate shared library. That keeps
local experiments simple; it does not by itself make distributing an incompatible combination acceptable.
Check your core's license before you distribute a build. No core is part of this repository.
