# Running ps2_emu.self on RPCS3: status

This branch runs `ps2_emu.self`, the PlayStation 2 emulator in the firmware of the first PlayStation 3 model
(CECHA01, firmware 4.93), the way the console runs it: not as a GameOS process but as the operating system of
its own logical partition, on top of a model of the hypervisor (lv1).

This file says what the branch is, how to try it, how far it runs and what is open. The other two documents:

- `lv1.md`: the hypervisor model, call by call, with the address in lv1 each answer was read from, and the
  lists of what is approximated and what is a proof of concept.
- `PS2_CORE_INTEGRATION.md`: the PS2 bridge and the interface of the EE+GS core behind it, for developers of
  PlayStation 2 emulators who want to plug their own core in.

## How it fits together

On the console `ps2_emu.self` does not emulate the Emotion Engine or the Graphics Synthesizer. The CECHA01
carries the PS2's EE+GS chip with its RDRAM behind a bridge on the south bridge's PCI bus, and ps2_emu drives
it. ps2_emu is everything around the chip.

| Part | On the CECHA01 | On this branch |
| --- | --- | --- |
| Hypervisor | lv1 | the lv1 model (`rpcs3/Emu/Cell/lv1/lv1.cpp`) |
| PS2 system software (IOP, SPU2, CDVD, pads, memory cards, video and audio output) | `ps2_emu.self` on the PPE and the SPEs | the same `ps2_emu.self`, unmodified, on RPCS3's PPU and SPU |
| EE, GS, RDRAM | the EE+GS chip behind the PS2 bridge | an emulator core in a shared library, loaded by the bridge model (`ps2_bridge.cpp`) |
| Disc | the BD drive | a host optical drive, a folder or a disc image (`lv1_bdvd.cpp`) |
| Video and audio | the RSX's video input and audio block | models of both in `lv1.cpp`, into RPCS3's renderer and audio backend |
| Pad | a DualShock 3 on USB or Bluetooth | a modelled DualShock 3 on a USB port, fed by RPCS3's pad handlers |

No EE+GS core is part of this repository. `rpcs3/Emu/Cell/lv1/ps2_chip_interface.h` (MIT) is the interface
one implements.

## Standing of the code

The model has two parts of very different standing, and everything below should be read with that in mind.

- **Followed.** The partition, interrupts, address spaces, the repository, device mapping, logical SPEs, the
  virtual UART and the storage, PCI and RSX calls up to the point ps2_emu starts its PS2 emulation. Each
  answer cites the lv1 handler it was read from. What could not be determined stops the emulation, or is
  listed in `lv1.md` under "Approximations" and marked `APPROXIMATION` in the code.
- **Proof of concept.** Everything needed after that point to see and hear a game: the bridge and the core
  behind it, the RSX's registers, video input and audio block, the flash, the USB devices, the drive's raw
  reads, and a number of hypervisor calls answered as done. These were written to get a result on screen,
  from ps2_emu's side of each interface and from what was observed, not from the hardware. They are marked
  `PROOF OF CONCEPT` in the code and listed in `lv1.md` under "Proof of concept". None of them should be
  taken as the console's behaviour.

The addresses cited are those of the 4.93 images. No other firmware version is handled.

## How to try it

1. Put the firmware's `ps2_emu.self` in `dev_flash/ps2emu/` (it is part of every firmware's `dev_flash`).
2. Put an EE+GS core next to the emulator as `ps2_chip.dll` (`PS2_CORE_INTEGRATION.md`). Without one the boot
   stops where ps2_emu enables the bridge.
3. Point `/dev_ps2disc/` (Virtual File System settings, or `vfs.yml`) at a PS2 disc: the root of a host optical
   drive holding the disc (`D:/`, Windows only), a folder holding the disc's files, or a disc image (an `.iso`
   file, both layers of a dual-layer DVD), named itself or as the only one in a folder with no SYSTEM.CNF.
4. Boot the firmware's `dev_flash/vsh/module/vsh.self`. The XMB shows the disc as "PlayStation®2 Format Disc";
   starting it shuts the GameOS partition down and boots ps2_emu's partition in the same run, as the console does,
   with the XMB's boot parameters (the memory cards chosen for the game, the language, the display settings).
   ps2_emu's own menu (the PS button) works: Quit Game goes back to the XMB, Reset Game boots ps2_emu again and
   Turn Off the System turns the console off. `dev_flash/ps2emu/ps2_emu.self` can also be booted directly, without
   those parameters. The "PS2 Emulator" tab of the settings chooses how the core runs and whether ps2_emu's IOP
   core is interpreted or compiled.

### The disk

ps2_emu keeps its memory cards as files on the PS3's disk (`/savedata/vmc/*.VM2` of the GameOS's UFS2 file
system, region 1) and reads and writes the disk itself, sector by sector. The model's region 1 is the
emulator's `/dev_hdd0`, so the cards are the `.VM2` files the XMB manages, and a save is in the file at once.
The card a game uses is chosen by the XMB (`/tmp/game/ps2bootparam.dat`, written when it starts the PS2 mode);
booted directly, ps2_emu has no boot parameters and the card is assigned in its own menu at every boot.

Log channels: `lv1` (the hypervisor calls), `ps2_emu` (the guest's own printf), `ps2_bridge`, `ps2_chip` (the
core's messages), `lv1_usb`, `lv1_ds3`, `lv1_bt`, `lv1_bdvd`, `lv1_iso9660`, `lv1_flash` and `lv1_disk`. Most of what the
model does is logged at trace level.

## What works

Tested with a PCSX2-based core (kept outside this repository) on Windows, with Persona 3 FES (NTSC) and Grand
Theft Auto: San Andreas (NTSC, v3.00):

- ps2_emu boots and starts its PS2 emulation, the BIOS runs, the disc is recognised, and the game runs at
  speed in the scenes tried (menus, the opening movie, the first hours' locations).
- Video through ps2_emu's own RSX pipeline, audio through RPCS3's audio backend, a DualShock 3 through RPCS3's
  pad handlers, the disc from a host drive, a folder or a disc image.
- ps2_emu's own notices (its fonts come from `dev_flash`).
- Memory cards (see "The disk"): ps2_emu lists the XMB's cards, the card is assigned to a slot, the game saves
  to it and loads the save back, and the XMB shows the saves.
- Full speed in the scenes measured (the dormitory, menus, the opening): the EE at 59.94 vertical blanks a
  second and the game at its 30 frames a second, with the sound continuous.
- Grand Theft Auto: San Andreas from the XMB to the game: the EE at 59.94 vertical blanks a second while walking
  through Los Santos, with cars and pedestrians in the first street; RPCS3 shows 60 frames a second when ps2_emu
  outputs a 60 Hz mode (see "Video"). A memory card assigned in the game's own menu loads its save.
- ps2_emu's PS-button menu: Quit Game, Reset Game and Turn Off the System. Reset Game, and starting the disc
  again from the XMB after Quit Game, boot the game again with ps2_chip 0.2.0 or later (earlier versions stopped
  on a black screen in the second boot).
- Eject and Insert Disc on the XMB: the GameOS hears of the change through the drive's
  device event, and what the drive holds stays across the boot of ps2_emu.

Nothing else has been tested.

## What does not

- **VU floats.** A recompiler that approximates the VUs' floats by clamping (PCSX2's microVU) needs a setting
  that differs from game to game (PCSX2 keeps one per game). Both VUs run on microVU by default. With microVU on
  VU0 Gran Turismo 4 loses letters of its text ("tart game"); "VU0 Core" set to the interpreter fixes it at some
  10% of the speed in its races (P3 none). The interpreter on VU1 is 5 to 6 times slower (GT4's races at 5 to 8
  fields a second, P3 at 30); a game whose VU1 work shows the approximation needs "VU1 Core" set to the
  interpreter.
- **Video.** NTSC-480I (Persona 3 FES, Gran Turismo 4), NTSC-480P and NTSC-1080I (Gran Turismo 4's Screen
  Settings) and PAL-576I (Resident Evil 4, PAL, to its menus) are followed and tested; NTSC-240P and PAL-288P are followed
  but untested. The display's
  vertical blank follows the rate of the video mode ps2_emu sets (50 Hz for PAL), from lparmgr's mode table. The screen takes the aspect ps2_emu signals on its AV output: 16:9 for 1080i,
  and 4:3 for 480i and 480p when booted directly, since the 16:9 variants come from the XMB's parameter. A game
  set to 16:9 in an SD mode is therefore shown squeezed, as on a console whose TV type is 4:3. The block's own timing of fields is not modelled (see "Open problems"). In the opening movie of a new game some pictures show wide horizontal stripes (for example
  at the "NEVER" title); whether that is the movie's own effect or the model's has not been determined.
- **The display mode.** ps2_emu takes its output mode once, at boot, from the display settings the XMB passes
  (`lv1.md`, "The system manager"). With the PS/PS2 upscaler off and a 50 Hz mode allowed by the XMB's HDMI
  settings it outputs 576p at 50 Hz, and an NTSC game is shown at 50 frames a second: an emulator dev_flash2 whose
  settings came that way did so until the XMB's Restore Default Settings and its initial setup, after which
  ps2_emu output 1080p at 59.94 Hz with the upscaler on.
- **Booted directly.** There is no inter-lpar parameter (the first 0x4f0 bytes of the XMB's
  `ps2bootparam.dat`), so ps2_emu uses its defaults: the enter button is circle, the language is its default,
  the memory cards are not assigned, and the PS2's clock reads zero, which saves record as 31/12/2069.
- Rumble and the pad's LEDs, the network, PAL, PlayStation 1 discs (`ps1_emu`), the other PS2 emulators of
  later models (`ps2_gxemu`, `ps2_netemu`), and anything but Windows for the host drive and for loading the
  core.

## Performance

The guest's PPE code runs on the PPU interpreter, one instruction at a time, with its address translation
cached per thread. ps2_emu's IOP core, by far the hottest part, can be compiled with LLVM as an "island" the
interpreter enters (the "IOP Core" setting, `ppu_compile_supervisor_island`). Its range is recognised by an
instruction of the 4.93 image.

The EE+GS core runs on a thread of its own and is held to the console's clock (see "Timing" in
`PS2_CORE_INTEGRATION.md`); the reference core runs the GS, VU1 and the PCRTC's field on threads of their own, and
the RSX's video input converts and stores each field of the GS's signal on a thread of its own too, so that the EE
does not wait for them. Grand Theft Auto: San Andreas generates its traffic only when the EE keeps to the host's
clock: with the GS and VU1 on the EE's thread it fell 9 to 18 ms behind while walking through Los Santos, and with
them on their own threads 0 to 3 ms.

Most of the host threads that show as busy are waiting in a loop, as their code does on the console: ps2_emu's
IOP thread between the slices of its core (its scheduler's count goes on at the same rate whether the scheduler
is interpreted or compiled), an SPE program's idle loop, the RSX waiting for a semaphore and PCSX2's rasterizer
threads. Between the game and the screen the GS's fields wait 3 to 5 ms in the video input before they begin
(`lv1.md`, "Video input"), and the screen shows a field some 29 ms after the core hands it over (the field's own
16.7 ms, then ps2_emu's next flip); the pad is read every 1 to 3 ms and reaches the EE within a vertical blank.
Grand Theft Auto: San Andreas then takes about 150 ms from the EE having a button to the GS putting out a frame
that shows it (Select's camera change), at its 30 frames a second; the model's own steps in between (the EE kept to
the host's clock, the GS's and the PCRTC's threads) take under 5 ms, and how long a console takes has not been
measured.

## Open problems

The complete lists are at the end of `lv1.md`. The ones that matter most for going on:

1. **The RSX's video input.** ps2_emu points the capture at a destination per field parity, which the model
   follows, and the GS's signal is captured as it is put out, a texel for each video clock and a line for each
   line, without scaling, its fields in the order and parity the GS puts them out; where the capture window lies
   in the signal is an approximation. ps2_emu's loop follows the display's vertical blank, a separate clock of
   the same frequency, and the phase between the two is an approximation chosen to keep the jitter of the host
   away from a field's end (P3: 4 of 6040 fields captured twice or not at all, at a host stall). The block's own timing (when a field is captured against the line counter ps2_emu reads) is not
   modelled.
2. **The IOP side's speed.** Each register access of ps2_emu's IOP is a round trip to an SPU program through
   RPCS3's threads, some 30 for each SIF exchange. A game that asks an IOP RPC server again as soon as it
   answers needs the exchange done before the EE's next command, or the IOP's other threads starve and the game
   never turns its display on ("Timing" in `PS2_CORE_INTEGRATION.md`). It is fast enough with Persona 3 FES
   now; a slower host may not be.
3. **The clock.** The EE is held to the host's clock and ps2_emu's IOP keeps its own time; how close that comes
   to the console's timing between the two has not been measured.
4. **lparmgr's services**, which are answered by hand. Running lv1's own lparmgr image would replace them.
5. **Re-verification.** The followed part was written against lv1 4.93 over several months and has not been
   re-checked address by address since the code was reorganised.
