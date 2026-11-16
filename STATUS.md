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
| Disc | the BD drive | a host optical drive or a folder (`lv1_bdvd.cpp`) |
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
   drive holding the disc (`D:/`, Windows only), or a folder holding the disc's files.
4. Boot `dev_flash/ps2emu/ps2_emu.self`. The "PS2 Emulator" tab of the settings chooses how the core runs and
   whether ps2_emu's IOP core is interpreted or compiled.

### The disk

ps2_emu keeps its memory cards as files on the PS3's disk (`/savedata/vmc/*.VM2` of the first region's UFS2
file system) and reads and writes the disk itself, sector by sector. "Disk Image" under "PS2 Emulator" in
`config.yml` names a host file with the disk's sectors as lv1 hands them to a partition (deciphered): the
region table at sector 0, then the regions. The model reads the region table the way lv1 does and passes the
sectors through; it does not make the image. Without one ps2_emu runs with no memory cards.

Log channels: `lv1` (the hypervisor calls), `ps2_emu` (the guest's own printf), `ps2_bridge`, `ps2_chip` (the
core's messages), `lv1_usb`, `lv1_ds3`, `lv1_bt`, `lv1_bdvd`, `lv1_iso9660`, `lv1_flash` and `lv1_disk`. Most of what the
model does is logged at trace level.

## What works

Tested with a PCSX2-based core (kept outside this repository) and one game, Persona 3 FES (NTSC), on Windows:

- ps2_emu boots and starts its PS2 emulation, the BIOS runs, the disc is recognised, and the game runs at
  speed in the scenes tried (menus, the opening movie, the first hours' locations).
- Video through ps2_emu's own RSX pipeline, audio through RPCS3's audio backend, a DualShock 3 through RPCS3's
  pad handlers, the disc from a host drive or from a folder.
- ps2_emu's own notices (its fonts come from `dev_flash`).

Nothing else has been tested.

## What does not

- **Memory cards in a game.** The disk is modelled (see "The disk") and ps2_emu mounts the file system of a
  test image, but choosing a card in ps2_emu's menu and saving have not been tested yet.
- **Video quality.** One field of the interlaced signal is shown, its lines doubled, so half of the vertical
  resolution. Movies show bands of the previous frame at scene changes. Only NTSC interlaced is followed.
- **The settings the XMB passes.** Booted directly there is no inter-lpar parameter, so ps2_emu uses its
  defaults (the enter button is circle, the language its default).
- **Intermittent failures**, not traced: a boot that stays on a black screen after the PS2 logo, and an EE
  jump to an invalid address a few seconds after it starts. Restarting gets past both.
- Rumble and the pad's LEDs, the network, PAL, PlayStation 1 discs (`ps1_emu`), the other PS2 emulators of
  later models (`ps2_gxemu`, `ps2_netemu`), and anything but Windows for the host drive and for loading the
  core.

## Performance

The guest's PPE code runs on the PPU interpreter, one instruction at a time, with its address translation
cached per thread. ps2_emu's IOP core, by far the hottest part, can be compiled with LLVM as an "island" the
interpreter enters (the "IOP Core" setting, `ppu_compile_supervisor_island`). Its range is recognised by an
instruction of the 4.93 image. Full-screen movies ran a few percent slow on the one machine it was measured
on.

## Open problems

The complete lists are at the end of `lv1.md`. The ones that matter most for going on:

1. **A way to make disk images.** The model takes an image of the disk and nothing in the emulator creates
   one or puts files in it.
2. **The RSX's video input.** How fields get from the capture to the buffer ps2_emu samples, and what tells
   ps2_emu a field's parity and timing. The second capture buffer's address is currently read from ps2_emu's
   own memory.
3. **A common clock** for the EE core and ps2_emu's IOP ("Timing" in `PS2_CORE_INTEGRATION.md`).
4. **The two intermittent failures** above.
5. **lparmgr's services**, which are answered by hand. Running lv1's own lparmgr image would replace them.
6. **Re-verification.** The followed part was written against lv1 4.93 over several months and has not been
   re-checked address by address since the code was reorganised.
