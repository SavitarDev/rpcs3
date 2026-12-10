#include "stdafx.h"
#include "Emu/System.h"

#include "Emu/Cell/ErrorCodes.h"
#include "Emu/Cell/PPUThread.h"
#include "Emu/Cell/lv2/sys_process.h"

#include "sys_sm.h"
#include "lv2_lv1.h"


LOG_CHANNEL(sys_sm);

error_code sys_sm_get_params(vm::ptr<u64> a, vm::ptr<u64> b, vm::ptr<u64> c, vm::ptr<u64> d)
{
	sys_sm.notice("sys_sm_get_params(a=*0x%x, b=*0x%x, c=*0x%x, d=*0x%x)", a, b, c, d);

	// lv2 4.93 0xa798. The check of the caller's rights (0x3560 with the mask at -32096 of the TOC, failing with
	// 0x80010003) is not modelled, as for sys_sm_get_hw_config. The four values lparmgr gave the kernel at its boot
	// (system manager service 11, see lv2_sm_get_params) are copied out as doublewords in the order a, b, d, c, each
	// copy failing with 0x8001000d (0xa898..0xa8f8): a and b the operating system of the partition lparmgr destroyed
	// last and the reason of a failed boot, c the system controller's wake source, d the boot parameter.
	u8 va = 0;
	u8 vb = 0;
	u32 vc = 0;
	u64 vd = 0;
	lv2_sm_get_params(va, vb, vc, vd);

	for (const auto& [ptr, value] : {std::pair{a, u64{va}}, std::pair{b, u64{vb}}, std::pair{d, vd}, std::pair{c, u64{vc}}})
	{
		if (!vm::check_addr(ptr.addr(), vm::page_writable, 8))
		{
			return CELL_EFAULT;
		}

		*ptr = value;
	}

	sys_sm.notice("sys_sm_get_params() -> a=%u, b=%u, c=0x%x, d=0x%x", va, vb, vc, vd);
	return CELL_OK;
}

error_code sys_sm_get_inter_lpar_parameter(vm::ptr<void> buffer, u64 size)
{
	sys_sm.notice("sys_sm_get_inter_lpar_parameter(buffer=*0x%x, size=0x%x)", buffer, size);

	// lv2 4.93 0xa650. The rights check (0x3560, 0x80010003) is not modelled, as above. lv2 allocates a kernel buffer
	// of size bytes (0x64824, 0x80010001 without one), takes the parameter lparmgr gave it (0x261d38, waiting up to 10
	// seconds: 0x8001000b; 0x80010002 for a parameter larger than size), copies it out (0xf86c, 0x8001000d) and
	// answers its size, 0 when there is none.
	std::vector<u8> parameter;

	if (const s32 status = lv2_sm_get_inter_lpar_parameter(parameter, size))
	{
		return not_an_error(status);
	}

	if (!parameter.empty())
	{
		if (!vm::check_addr(buffer.addr(), vm::page_writable, static_cast<u32>(parameter.size())))
		{
			return CELL_EFAULT;
		}

		std::memcpy(buffer.get_ptr(), parameter.data(), parameter.size());
	}

	sys_sm.notice("sys_sm_get_inter_lpar_parameter() -> 0x%x bytes", parameter.size());
	return not_an_error(static_cast<s32>(parameter.size()));
}

error_code sys_sm_get_hw_config(vm::ptr<u8> unknown, vm::ptr<u64> config)
{
	sys_sm.notice("sys_sm_get_hw_config(unknown=*0x%x, config=*0x%x)", unknown, config);

	// lv2 4.93 0xbc48. The check of the caller's rights (0x3560 with the mask at 0x2d6608, failing with
	// 0x80010003) is not modelled: the VSH and its plugins, the callers seen, pass it. The word is the first value
	// of the platform management partition's repository node sys.hw.config; a failed read is 0x80010001.
	u64 value = 0;

	if (lv2_sm_read_hw_config(value) != 0)
	{
		return CELL_EAGAIN;
	}

	// The byte is 0xff when the word is -1 and 0 otherwise (0xbe14..0xbe1c, 0xbe80); then the byte and the word go
	// to the caller, 0x8001000d if either copy fails (0xbe30..0xbe78)
	if (!vm::check_addr(unknown.addr(), vm::page_writable, 1) || !vm::check_addr(config.addr(), vm::page_writable, 8))
	{
		return CELL_EFAULT;
	}

	*unknown = value == umax ? 0xff : 0;
	*config = value;

	sys_sm.notice("sys_sm_get_hw_config() -> 0x%016x", value);
	return CELL_OK;
}

error_code sys_sm_get_ext_event2(vm::ptr<u64> a1, vm::ptr<u64> a2, vm::ptr<u64> a3, u64 a4)
{
	sys_sm.trace("sys_sm_get_ext_event2(a1=*0x%x, a2=*0x%x, a3=*0x%x, a4=*0x%x, a4=0x%xll", a1, a2, a3, a4, a4);

	if (a4 != 0 && a4 != 1)
	{
		return CELL_EINVAL;
	}

	// a1 == 7 - 'console too hot, restart'
	// a2 looks to be used if a1 is either 5 or 3?
	// a3 looks to be ignored in vsh

	if (a1) *a1 = 0; else return CELL_EFAULT;
	if (a2) *a2 = 0; else return CELL_EFAULT;
	if (a3) *a3 = 0; else return CELL_EFAULT;

	// eagain for no event
	return not_an_error(CELL_EAGAIN);
}

error_code sys_sm_shutdown(ppu_thread& ppu, u16 op, vm::ptr<void> param, u64 size)
{
	ppu.state += cpu_flag::wait;

	sys_sm.success("sys_sm_shutdown(op=0x%x, param=*0x%x, size=0x%x)", op, param, size);

	if (!g_ps3_process_info.has_root_perm())
	{
		return CELL_ENOSYS;
	}

	// lv2 4.93 0xa928, after its rights check (0x3560, 0x80010003): lv1_gpu_attribute(0x203, 0, 0, 0, 0), whose
	// result it does not look at (lv1 0x2106dc -> 0x22388c clears the low five bits of two of the RSX's registers,
	// 0x600600 and 0x602600 of its device). Not made here: RPCS3's lv2 drives the emulator's RSX itself, without
	// opening lv1's. Then a parameter above 0x600 bytes, or an operation other than 0x100, 0x200, 0x8201, 0x8202,
	// 0x8204, 0x1100 and 0x1200, is 0x80010002.
	if (size > 0x600)
	{
		return CELL_EINVAL;
	}

	switch (op)
	{
	case 0x100:
	case 0x1100:
	{
		sys_sm.success("Received shutdown request from application");
		_sys_process_exit(ppu, 0, 0, 0);
		break;
	}
	case 0x200:
	case 0x1200:
	{
		sys_sm.success("Received reboot request from application");
		lv2_exitspawn(ppu, Emu.argv, Emu.envp, Emu.data);
		break;
	}
	case 0x8201:
	case 0x8202:
	case 0x8204:
	{
		// Rebooting the partition into an operating system (the low byte: 1 the GameOS, 2 the PlayStation 2
		// emulator, 4): the parameter is copied into a kernel buffer (0x64824, 0x80010004 without memory; 0xfa88,
		// 0x8001000d when it cannot be read) and goes to lparmgr with the next operation and the shutdown request
		// (0x264798, 0x261648, 0x261640, 0x263e98). lv2 then calls 0x201a8(0) and returns 0; lparmgr's shutdown
		// command arrives on lv2's system manager thread.
		std::vector<u8> parameter(size);

		if (size && !vm::check_addr(param.addr(), vm::page_readable, static_cast<u32>(size)))
		{
			return CELL_EFAULT;
		}

		if (size)
		{
			std::memcpy(parameter.data(), param.get_ptr(), size);
		}

		lv2_sm_shutdown(op, parameter);
		return CELL_OK;
	}
	default: return CELL_EINVAL;
	}

	return CELL_OK;
}

error_code sys_sm_set_shop_mode(s32 mode)
{
	sys_sm.todo("sys_sm_set_shop_mode(mode=0x%x)", mode);

	return CELL_OK;
}

error_code sys_sm_control_led(u8 led, u8 action)
{
	sys_sm.todo("sys_sm_control_led(led=0x%x, action=0x%x)", led, action);

	return CELL_OK;
}

error_code sys_sm_ring_buzzer(u64 packet, u64 a1, u64 a2)
{
	sys_sm.todo("sys_sm_ring_buzzer(packet=0x%x, a1=0x%x, a2=0x%x)", packet, a1, a2);

	return CELL_OK;
}
