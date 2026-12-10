#pragma once

#include <functional>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "util/types.hpp"

// RPCS3's lv2 on lv1: the parts of lv2 4.93's kernel that work through lv1's hypervisor calls, for a GameOS boot
// (lv1_boot_gameos). Each crossing to lv1 is a hypervisor call (lv1_gameos_hypercall) and each interrupt comes from
// lv1 through the state bitmap and the External condition of a PPE thread (lv1_gameos_external_line).

// lv2's start on lv1, before the first process: the interrupt core of each PPE thread
void lv2_lv1_boot();

// Connect an outlet to a free plug of a PPE thread and run handler on a kernel interrupt thread each time the outlet
// raises it, as lv2 4.93's lv1 interrupt object attaches one (0x9655c -> 0x13e1c -> 0x8728): the plug is taken
// with lv1_connect_irq_plug_ext, masked while the thread runs, and the thread ends the interrupt with
// lv1_end_of_interrupt_ext. Returns lv1's status (0 on success) and the plug.
s64 lv2_lv1_connect_interrupt_thread(u64 outlet, std::string name, std::function<void()> handler, u32& plug);

// Undo lv2_lv1_connect_interrupt_thread: the thread stops and the plug is disconnected (lv2 4.93 0x915c)
s64 lv2_lv1_disconnect_interrupt_thread(u32 plug);

// lv2 4.93's storage manager (iosys::storage) as sys_storage reaches it: what a handle opened with sys_storage_open
// holds for its medium events (a kernel event port, the last event while no queue is connected), kept by the
// manager from the open to the close
struct lv2_storage_medium_port;

// sys_storage_open's part in the manager (0x27bb78 -> 0x27d5f4): the device's record for the handle and its medium
// callback, which replays the device's state to the handle. Returns 0 or the error (CELL_ENOENT: no such device).
u32 lv2_storage_open(u64 device_id, std::shared_ptr<lv2_storage_medium_port>& port);

// sys_storage_close's part (0x27f504): the handle's session on its device closed, its async configurations taken
// down and its medium event port disconnected
void lv2_storage_close(const std::shared_ptr<lv2_storage_medium_port>& port);

// sys_storage_set_medium_polling_interval's part for a handle (0x27d444 -> 0x279048, request 6): the interval kept
// by the handle's device
void lv2_storage_set_medium_polling_interval(lv2_storage_medium_port& port, u32 interval);

// sys_storage_configure_medium_event's part (0x27f76c): the port of the handle, or of the manager's own object for
// a null port (fd 0), made once and connected to the event queue; a kept event is sent. port_id is what the call
// returns. Returns 0 or the error.
u32 lv2_storage_configure_medium_event(lv2_storage_medium_port* port, u32 equeue_id, u32& port_id);

// What lv2 4.93's get_device_info gives for a device region (0x278204, from the region's record in the device's
// wrapper): the fields of sys_storage_get_device_info's output
struct lv2_storage_region_info
{
	u64 sectors = 0;
	u32 block_size = 0;
	u8 flags[8]{};
};

// The CELL error lv2 4.93 gives for an internal storage error (0x27cfe8): errors already in the 0x8001xxxx range,
// 0 and numbers below -24 or above -1 pass unchanged
s32 lv2_storage_error(s32 error);

// sys_storage_get_device_info's part (0x27b6a8 -> 0x279b00 -> 0x278204): the region the id names (bits 32..39),
// -5 if the device or the region does not exist
s32 lv2_storage_get_device_info(u64 device_id, lv2_storage_region_info& info);

// sys_storage_get_device_config's part (0x278f90): the number of devices registered and of their regions
void lv2_storage_get_device_config(u32& storages, u32& devices);

// sys_storage_report_devices's part (0x278d5c): the ids of count regions from start, the devices from the last
// registered; -5 if storages is not the number of devices, -2 if the range is empty or past the end
s32 lv2_storage_report_devices(u32 storages, u32 start, u32 count, std::vector<u64>& ids);

// The read sys_sm_get_hw_config makes (lv2 4.93 0xbc48 -> 0x922c4): the first value of the platform management
// partition's repository node sys.hw.config, through lv1_read_repository_node. Returns lv1's status (0 on success).
u64 lv2_sm_read_hw_config(u64& config);

// The boot parameters lparmgr gave the kernel (system manager service 11)
void lv2_sm_get_params(u8& a, u8& b, u32& c, u64& d);

// The inter-lpar parameter lparmgr gave the kernel (service 10), for a buffer of size bytes
s32 lv2_sm_get_inter_lpar_parameter(std::vector<u8>& out, u64 size);

// sys_sm_shutdown's messages to lparmgr for an operation that goes through it (lv2 4.93 0xa928 from 0xaa68): the
// parameter, if any, as the inter-lpar parameter (service 10, at most 0x600 bytes), the next operation kept for the
// shutdown command (the operation's high byte, and the operating system in its low byte), and the shutdown request
// (service 1). lparmgr answers with the shutdown command, which lv2's system manager thread serves. Returns 0.
u32 lv2_sm_shutdown(u16 op, std::span<const u8> parameter);

// Pages of lv2's kernel memory for an io buffer (sys_io_buffer_create, 0x928a0 -> 0x60394 and 0x60530): their
// logical partition address, which lv2 hands to lv1 in storage commands, and the address the process sees them at.
// lpar is 0 when there is no room.
struct lv2_io_pages
{
	u64 lpar = 0;
	u32 addr = 0;
};

lv2_io_pages lv2_lv1_take_io_pages(u64 size, u64 page_size);
void lv2_lv1_give_back_io_pages(const lv2_io_pages& pages, u64 size);

// sys_storage_async_configure's part (0x27efcc): with configure, the io buffer held for the handle's async commands
// and a kernel port made and connected to the event queue, out being what the call returns for it; without, the
// configuration of that io buffer taken down. Returns 0 or the CELL error.
u32 lv2_storage_async_configure(lv2_storage_medium_port& port, u32 io_buf, u32 equeue_id, bool configure, u32& out);

// sys_storage_async_send_device_command's part (0x27e790): the command sent to the handle's device through its lv1
// wrapper, in and out in used blocks of io buffers the handle configured; its end is sent on the port of out's
// configuration as (tag, status, 0). Returns 0 or the CELL error.
u32 lv2_storage_async_send_device_command(const std::shared_ptr<lv2_storage_medium_port>& port, u32 cmd, u32 in, u64 inlen, u32 out, u64 outlen, u64 tag);
