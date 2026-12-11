#include "stdafx.h"
#include "lv1_usb.h"
#include "lv1.h"

#include <cstring>
#include <optional>

LOG_CHANNEL(lv1_usb);

// The standard device requests (USB 2.0 9.4) every device answers the same way
lv1_usb_device::result lv1_usb_device::control(const std::array<u8, 8>& setup, std::vector<u8>& data)
{
	const u8 request_type = setup[0];
	const u8 request = setup[1];
	const u16 value = setup[2] | setup[3] << 8;
	const u16 length = setup[6] | setup[7] << 8;

	lv1_usb.trace("USB device %u: request %02x %02x value 0x%04x index 0x%04x length %u", address, request_type, request, value, setup[4] | setup[5] << 8, length);

	if ((request_type & 0x7f) != 0)
	{
		// Not a standard request to the device: GET_DESCRIPTOR to an interface asks for a class descriptor
		// (HID 7.1.1: the report descriptor)
		if (request_type == 0x81 && request == 6)
		{
			data = class_descriptor(value >> 8, value & 0xff);
			return data.empty() ? result::stall : result::ack;
		}

		return other_request(setup, data);
	}

	switch (request)
	{
	case 0: // GET_STATUS: no remote wakeup
		data = {static_cast<u8>(self_powered() ? 1 : 0), 0};
		return result::ack;
	case 1: // CLEAR_FEATURE
	case 3: // SET_FEATURE
		return result::ack;
	case 5: // SET_ADDRESS
		address = value & 0x7f;
		return result::ack;
	case 6: // GET_DESCRIPTOR
	{
		switch (value >> 8)
		{
		case 1: data = device_descriptor(); break;
		case 2: data = configuration_descriptor(); break;
		case 3: data = string_descriptor(value & 0xff); break;
		case 6: data = qualifier_descriptor(); break; // only a high-speed capable device has one (9.6.2)
		default: data.clear(); break;
		}

		return data.empty() ? result::stall : result::ack;
	}
	case 8: // GET_CONFIGURATION
		data = {configuration};
		return result::ack;
	case 9: // SET_CONFIGURATION
		configuration = value & 0xff;
		return result::ack;
	default:
		lv1_usb.error("USB device %u: standard request 0x%x is not implemented (value 0x%x, length %u)", address, request, value, length);
		return result::stall;
	}
}

std::vector<u8> lv1_usb_device::string_descriptor(u8 index) const
{
	// String 0: the languages, US English only
	return index == 0 ? std::vector<u8>{4, 3, 0x09, 0x04} : std::vector<u8>{};
}

std::vector<u8> lv1_usb_device::class_descriptor(u8, u8) const
{
	return {};
}

lv1_usb_device::result lv1_usb_device::other_request(const std::array<u8, 8>& setup, std::vector<u8>&)
{
	// SET_INTERFACE and the endpoint feature requests (9.4.10, 9.4.1, 9.4.9) to an interface or endpoint
	if ((setup[0] & 0x60) == 0 && (setup[1] == 11 || setup[1] == 1 || setup[1] == 3))
	{
		return result::ack;
	}

	lv1_usb.error("USB device %u: request %02x %02x is not implemented", address, setup[0], setup[1]);
	return result::stall;
}

namespace
{
	// HcControl (7.1.2)
	constexpr u32 control_ple = 1u << 2; // PeriodicListEnable
	constexpr u32 control_cle = 1u << 4; // ControlListEnable
	constexpr u32 control_ble = 1u << 5; // BulkListEnable
	constexpr u32 hcfs_operational = 2;
	constexpr u32 hcfs_suspend = 3;

	// HcCommandStatus (7.1.3)
	constexpr u32 command_hcr = 1u << 0; // HostControllerReset
	constexpr u32 command_clf = 1u << 1; // ControlListFilled
	constexpr u32 command_blf = 1u << 2; // BulkListFilled

	// HcInterruptStatus and HcInterruptEnable (7.1.4, 7.1.5)
	constexpr u32 interrupt_wdh = 1u << 1; // WritebackDoneHead
	constexpr u32 interrupt_sf = 1u << 2; // StartofFrame
	constexpr u32 interrupt_fno = 1u << 5; // FrameNumberOverflow
	constexpr u32 interrupt_rhsc = 1u << 6; // RootHubStatusChange
	constexpr u32 interrupt_mie = 1u << 31; // MasterInterruptEnable

	// HcRhPortStatus (7.4.4)
	constexpr u32 port_ccs = 1u << 0; // CurrentConnectStatus (write: ClearPortEnable)
	constexpr u32 port_pes = 1u << 1; // PortEnableStatus (write: SetPortEnable)
	constexpr u32 port_pss = 1u << 2; // PortSuspendStatus (write: SetPortSuspend)
	constexpr u32 port_prs = 1u << 4; // PortResetStatus (write: SetPortReset)
	constexpr u32 port_pps = 1u << 8; // PortPowerStatus (write: SetPortPower)
	constexpr u32 port_csc = 1u << 16; // ConnectStatusChange
	constexpr u32 port_pesc = 1u << 17; // PortEnableStatusChange
	constexpr u32 port_pssc = 1u << 18; // PortSuspendStatusChange
	constexpr u32 port_prsc = 1u << 20; // PortResetStatusChange
	constexpr u32 port_changes = 0x1f0000;

	// General TD condition codes (4.3.3)
	constexpr u32 cc_no_error = 0;
	constexpr u32 cc_stall = 4;
	constexpr u32 cc_device_not_responding = 5;
	constexpr u32 cc_data_underrun = 9;

	// A frame is 1 ms (7.3.1: FrameInterval 11999 bit times of 12 MHz)
	constexpr u64 frame_ticks = lv1_timebase_freq / 1000;

	u32 hcfs(const lv1_usb_controller& usb)
	{
		return (usb.ohci.control >> 6) & 3;
	}

	// The descriptors in the partition's memory are big-endian (the PS3 glue's OHCI_QUIRK_BE_DESC)
	u8* dma(lv1_usb_controller& usb, u32 bus_addr, u32 size)
	{
		u8* ptr = usb.dma(bus_addr, size);

		if (!ptr)
		{
			fmt::throw_exception("OHCI: no memory behind bus address 0x%x", bus_addr);
		}

		return ptr;
	}

	u32 read_dma32(lv1_usb_controller& usb, u32 bus_addr)
	{
		return read_from_ptr_unsafe<be_t<u32>>(dma(usb, bus_addr, 4), 0);
	}

	void write_dma32(lv1_usb_controller& usb, u32 bus_addr, u32 value)
	{
		write_to_ptr_unsafe<be_t<u32>>(dma(usb, bus_addr, 4), 0, value);
	}

	void write_dma16(lv1_usb_controller& usb, u32 bus_addr, u16 value)
	{
		write_to_ptr_unsafe<be_t<u16>>(dma(usb, bus_addr, 2), 0, value);
	}

	// The HCCA writes of a frame (the frame number, 4.4.1.1) while software has not set HcHCCA yet: ps2_emu puts
	// the controller in UsbOperational in its reset routine (0x29860) before it writes HcHCCA (0x3f190), so a
	// frame that starts in between writes to bus address 0x80. On the console the window is microseconds; on the
	// emulator the partition's thread can be held up for longer than a frame.
	// APPROXIMATION: what the bus does with a write the I/O translation does not map is not modelled; it is
	// dropped (and reported once).
	bool hcca_writable(lv1_usb_controller& usb, u32 bus_addr, u32 size)
	{
		if (usb.dma(bus_addr, size))
		{
			return true;
		}

		if (static bool s_reported = false; !s_reported)
		{
			s_reported = true;
			lv1_usb.warning("OHCI %u: frame with HcHCCA 0x%x, no memory at bus address 0x%x: the HCCA write is dropped", usb.id, usb.ohci.hcca, bus_addr);
		}

		return false;
	}

	// Set interrupt status bits; an enabled one raises the controller's interrupt while MIE is set (5.3)
	void set_status(lv1_usb_controller& usb, u32 bits)
	{
		const u32 fresh = bits & ~usb.ohci.interrupt_status;
		usb.ohci.interrupt_status |= bits;

		if ((fresh & usb.ohci.interrupt_enable) && (usb.ohci.interrupt_enable & interrupt_mie))
		{
			usb.interrupt();
		}
	}

	// A software reset (7.1.3 HCR): the operational registers go back to their reset values, the root hub's
	// are kept (7.4), and the controller is left in UsbSuspend
	void reset(lv1_usb_controller& usb)
	{
		const u32 rh_descriptor_a = usb.ohci.rh_descriptor_a;
		const u32 rh_descriptor_b = usb.ohci.rh_descriptor_b;
		u32 ports[2]{usb.ohci.rh_port_status[0], usb.ohci.rh_port_status[1]};
		usb.ohci = {};
		usb.ohci.control = hcfs_suspend << 6;
		usb.ohci.rh_descriptor_a = rh_descriptor_a;
		usb.ohci.rh_descriptor_b = rh_descriptor_b;
		std::memcpy(usb.ohci.rh_port_status, ports, sizeof(ports));
		usb.control_pipes.clear();
	}

	// A change bit of a root port was set: RootHubStatusChange (7.1.4)
	void port_changed(lv1_usb_controller& usb)
	{
		if ((usb.ohci.rh_port_status[0] | usb.ohci.rh_port_status[1]) & port_changes)
		{
			set_status(usb, interrupt_rhsc);
		}
	}

	// Retire a general TD (4.3.1.3.5): its condition code, the buffer pointer left (0 once all of it moved)
	// and the data toggle, then onto the done queue
	void retire_td(lv1_usb_controller& usb, u32 td, u32 condition, std::optional<u32> cbp = std::nullopt, std::optional<u32> toggle = std::nullopt)
	{
		u32 dword0 = (read_dma32(usb, td) & 0x03ffffff) | (condition << 28);

		if (toggle)
		{
			dword0 = (dword0 & ~(3u << 24)) | (2u | *toggle) << 24;
		}

		write_dma32(usb, td, dword0);

		if (cbp)
		{
			write_dma32(usb, td + 4, *cbp);
		}

		write_dma32(usb, td + 8, usb.ohci.done_head);
		usb.ohci.done_head = td;

		// The delay the TD asks for its interrupt, if shorter than the one pending (bits 21:23, 7 = none)
		usb.ohci.done_interrupt_delay = std::min<u32>(usb.ohci.done_interrupt_delay, (dword0 >> 21) & 7);
	}

	// Whether the OHCI has a root port: the EHCI's Port Owner bit gives it to the companion (EHCI 4.2)
	bool companion_owns(const lv1_usb_controller& usb, u32 port)
	{
		return (usb.ehci.portsc[port] & 0x2000) != 0;
	}

	// The device a transaction to a function address reaches: one on an enabled root port with that address, or
	// behind a hub there
	lv1_usb_device* find_device(lv1_usb_controller& usb, u8 address)
	{
		for (u32 i = 0; i < 2; i++)
		{
			if (usb.ports[i] && companion_owns(usb, i) && (usb.ohci.rh_port_status[i] & port_pes))
			{
				if (lv1_usb_device* found = usb.ports[i]->find(address))
				{
					return found;
				}
			}
		}

		return nullptr;
	}

	// A TD's buffer (4.3.1.2): CurrentBufferPointer to BufferEnd, which may cross into a second 4 KB page; the
	// part in the second page starts at BufferEnd's page
	struct td_buffer
	{
		u32 first = 0, first_size = 0, second = 0, second_size = 0;

		u32 size() const { return first_size + second_size; }

		td_buffer(u32 cbp, u32 be)
		{
			if (!cbp)
			{
				return;
			}

			if ((cbp & ~0xfffu) == (be & ~0xfffu))
			{
				first = cbp;
				first_size = be - cbp + 1;
			}
			else
			{
				first = cbp;
				first_size = 0x1000 - (cbp & 0xfff);
				second = be & ~0xfffu;
				second_size = (be & 0xfff) + 1;
			}
		}

		// The bus address of the byte at offset
		u32 at(u32 offset) const
		{
			return offset < first_size ? first + offset : second + (offset - first_size);
		}
	};

	void read_buffer(lv1_usb_controller& usb, const td_buffer& buffer, std::vector<u8>& out)
	{
		out.resize(buffer.size());

		if (buffer.first_size)
			std::memcpy(out.data(), dma(usb, buffer.first, buffer.first_size), buffer.first_size);

		if (buffer.second_size)
			std::memcpy(out.data() + buffer.first_size, dma(usb, buffer.second, buffer.second_size), buffer.second_size);
	}

	void write_buffer(lv1_usb_controller& usb, const td_buffer& buffer, const u8* data, u32 size)
	{
		const u32 first = std::min(size, buffer.first_size);

		if (first)
			std::memcpy(dma(usb, buffer.first, first), data, first);

		if (size > first)
			std::memcpy(dma(usb, buffer.second, size - first), data + first, size - first);
	}

	constexpr u32 pid_setup = 0, pid_out = 1, pid_in = 2;

	// One transaction with a device, whichever controller moves it: for SETUP and OUT, data holds what the host
	// sends; for IN, data receives what the device returns, at most in_max bytes. The bytes moved are data's.
	lv1_usb_device::result usb_transaction(std::map<u8, lv1_usb_controller::control_pipe>& pipes, lv1_usb_device& device, u8 address, u8 endpoint, u32 pid, std::vector<u8>& data, u32 in_max)
	{
		using result = lv1_usb_device::result;

		if (endpoint != 0)
		{
			if (pid == pid_out)
			{
				return device.transfer(endpoint, data, 0);
			}

			data.clear();
			const result r = device.transfer(endpoint | 0x80, data, in_max);
			data.resize(std::min<usz>(data.size(), in_max));
			return r;
		}

		// The control pipe (USB 2.0 8.5.3): SETUP, the data stage in the request's direction, then a
		// zero-length status stage the other way. A request from the host runs when its status stage comes,
		// with its data gathered (so that SET_ADDRESS takes effect after it, 9.4.6); one to the host runs at its
		// SETUP and its answer is handed out by the IN stages.
		auto& pipe = pipes[address];

		if (pid == pid_setup)
		{
			if (data.size() != 8)
			{
				fmt::throw_exception("USB: SETUP packet of %u bytes", data.size());
			}

			std::memcpy(pipe.setup.data(), data.data(), 8);
			lv1_usb.trace("USB: SETUP to address %u: %02x %02x value %04x index %04x length %u", address, data[0], data[1], data[2] | data[3] << 8, data[4] | data[5] << 8, data[6] | data[7] << 8);
			pipe.data.clear();
			pipe.position = 0;
			pipe.in = pipe.setup[0] & 0x80;
			pipe.done = false;

			if (pipe.in)
			{
				const result r = device.control(pipe.setup, pipe.data);
				pipe.data.resize(std::min<usz>(pipe.data.size(), pipe.setup[6] | pipe.setup[7] << 8));
				return r;
			}

			return result::ack;
		}

		const bool data_stage = (pid == pid_in) == pipe.in;

		if (data_stage)
		{
			if (pid == pid_in)
			{
				const u32 size = std::min<u32>(in_max, static_cast<u32>(pipe.data.size()) - pipe.position);
				data.assign(pipe.data.begin() + pipe.position, pipe.data.begin() + pipe.position + size);
				pipe.position += size;
			}
			else
			{
				pipe.data.insert(pipe.data.end(), data.begin(), data.end());
			}

			return result::ack;
		}

		// The status stage, zero length
		data.clear();

		if (!pipe.in && !pipe.done)
		{
			pipe.done = true;
			std::vector<u8> request_data = pipe.data;
			return device.control(pipe.setup, request_data);
		}

		return result::ack;
	}

	// One OHCI TD's transaction: its buffer in and out of the partition's memory
	lv1_usb_device::result td_transaction(lv1_usb_controller& usb, lv1_usb_device& device, u8 address, u8 endpoint, u32 pid, const td_buffer& buffer, u32& moved)
	{
		std::vector<u8> data;

		if (pid != pid_in)
		{
			read_buffer(usb, buffer, data);
		}

		const auto r = usb_transaction(usb.control_pipes, device, address, endpoint, pid, data, buffer.size());
		moved = static_cast<u32>(data.size());

		if (pid == pid_in && r == lv1_usb_device::result::ack)
		{
			write_buffer(usb, buffer, data.data(), moved);
		}

		return r;
	}

	// Service one endpoint descriptor (4.2, 6.4.3): its TDs are run against the device at the ED's function
	// address until the queue empties or the device has nothing to send (NAK, the TD stays for a later frame).
	// Without a device the TD ends with DeviceNotResponding, halting the endpoint.
	void service_ed(lv1_usb_controller& usb, u32 ed)
	{
		for (u32 count = 0; count < 64; count++)
		{
			const u32 dword0 = read_dma32(usb, ed);
			const u32 tail = read_dma32(usb, ed + 4) & ~0xfu;
			const u32 head = read_dma32(usb, ed + 8);

			// Skip, halted, or an empty queue
			if ((dword0 >> 14) & 1 || head & 1 || (head & ~0xfu) == tail)
			{
				return;
			}

			if ((dword0 >> 15) & 1)
			{
				fmt::throw_exception("OHCI: isochronous endpoint descriptor at 0x%x is not implemented", ed);
			}

			const u8 address = dword0 & 0x7f;
			const u8 endpoint = (dword0 >> 7) & 0xf;
			const u32 max_packet = std::max<u32>((dword0 >> 16) & 0x7ff, 1);
			const u32 td = head & ~0xfu;
			const u32 td0 = read_dma32(usb, td);
			const u32 next_td = read_dma32(usb, td + 8) & ~0xfu;
			lv1_usb_device* device = find_device(usb, address);

			if (!device)
			{
				lv1_usb.notice("OHCI %u: transfer to address %u endpoint %u (ED 0x%x, TD 0x%x): no device answers", usb.id, address, endpoint, ed, td);
				retire_td(usb, td, cc_device_not_responding);
				write_dma32(usb, ed + 8, next_td | (head & 2) | 1);
				return;
			}

			// The direction: the ED's when it gives one (1 OUT, 2 IN), the TD's otherwise (0 SETUP, 1 OUT, 2 IN)
			const u32 ed_direction = (dword0 >> 11) & 3;
			const u32 pid = ed_direction == 1 || ed_direction == 2 ? ed_direction : (td0 >> 19) & 3;
			const u32 cbp = read_dma32(usb, td + 4);
			const td_buffer buffer(cbp, read_dma32(usb, td + 12));

			u32 moved = 0;
			const auto r = td_transaction(usb, *device, address, endpoint, pid, buffer, moved);

			if (r == lv1_usb_device::result::nak)
			{
				return;
			}

			// The data toggle: the TD's own when its bit 1 is set, the ED's carry otherwise; every packet moved
			// toggles it, a SETUP always goes as DATA0 (and the next stage as DATA1)
			u32 toggle = (td0 >> 25) & 1 ? (td0 >> 24) & 1 : (head >> 1) & 1;
			const u32 packets = moved ? (moved + max_packet - 1) / max_packet : 1;
			toggle = pid == 0 ? 1 : toggle ^ (packets & 1);

			if (r == lv1_usb_device::result::stall)
			{
				lv1_usb.notice("OHCI %u: address %u endpoint %u stalls", usb.id, address, endpoint);
				retire_td(usb, td, cc_stall, cbp, toggle);
				write_dma32(usb, ed + 8, next_td | (toggle << 1) | 1);
				return;
			}

			// A short IN packet ends the TD; without bufferRounding (bit 18) it is DataUnderrun and halts the ED
			const bool short_packet = moved < buffer.size();
			const u32 condition = short_packet && !((td0 >> 18) & 1) ? cc_data_underrun : cc_no_error;

			lv1_usb.trace("OHCI %u: address %u endpoint %u TD 0x%x (dword0 0x%08x, %u of %u bytes, next 0x%x, tail 0x%x): condition %u", usb.id, address, endpoint, td, td0, moved, buffer.size(), next_td, tail, condition);

			retire_td(usb, td, condition, short_packet ? buffer.at(moved) : 0, toggle);
			write_dma32(usb, ed + 8, next_td | (toggle << 1) | (condition ? 1 : 0));

			// An interrupt or bulk endpoint gets one transaction per visit of its list
			if (condition || endpoint != 0)
			{
				return;
			}
		}
	}

	// Walk a list of endpoint descriptors
	void service_list(lv1_usb_controller& usb, u32 ed)
	{
		for (u32 count = 0; ed; count++)
		{
			if (count >= 0x10000)
			{
				fmt::throw_exception("OHCI: endpoint descriptor list without an end");
			}

			service_ed(usb, ed);
			ed = read_dma32(usb, ed + 12) & ~0xfu;
		}
	}

	// One frame (6.3, 6.4): the frame number goes to the HCCA, then the periodic list the interrupt table
	// names for it, then the control and bulk lists, and at its end the done queue is written back when its
	// delay has run out
	void frame(lv1_usb_controller& usb)
	{
		auto& o = usb.ohci;

		o.fm_number = (o.fm_number + 1) & 0xffff;
		o.frame_remaining_toggle = o.fm_interval >> 31;
		if (hcca_writable(usb, o.hcca + 0x80, 4))
		{
			write_dma16(usb, o.hcca + 0x80, static_cast<u16>(o.fm_number));
			write_dma16(usb, o.hcca + 0x82, 0);
		}

		u32 status = interrupt_sf;

		if ((o.fm_number & 0x7fff) == 0)
		{
			status |= interrupt_fno;
		}

		// An isochronous endpoint in the periodic list stops in service_ed, whether IsochronousEnable is set or not
		if (o.control & control_ple)
		{
			service_list(usb, read_dma32(usb, o.hcca + (o.fm_number & 31) * 4) & ~0xfu);
		}

		if ((o.control & control_cle) && (o.command_status & command_clf))
		{
			o.command_status &= ~command_clf;
			service_list(usb, o.control_head_ed);
		}

		if ((o.control & control_ble) && (o.command_status & command_blf))
		{
			o.command_status &= ~command_blf;
			service_list(usb, o.bulk_head_ed);
		}

		if (o.done_head && o.done_interrupt_delay != 7)
		{
			if (o.done_interrupt_delay)
			{
				o.done_interrupt_delay--;
			}
			else if (!(o.interrupt_status & interrupt_wdh))
			{
				// HccaDoneHead, with bit 0 set when other interrupts are pending too (4.4.2.2)
				const bool others = (o.interrupt_status | status) & o.interrupt_enable & ~interrupt_wdh & 0x7fffffff;
				write_dma32(usb, o.hcca + 0x84, o.done_head | (others ? 1 : 0));
				o.done_head = 0;
				o.done_interrupt_delay = 7;
				status |= interrupt_wdh;
			}
		}

		set_status(usb, status);
	}
}

namespace
{
	// EHCI PORTSC bits (2.3.9)
	constexpr u32 portsc_ccs = 1u << 0;
	constexpr u32 portsc_csc = 1u << 1;
	constexpr u32 portsc_pe = 1u << 2;
	constexpr u32 portsc_pr = 1u << 8;
	constexpr u32 portsc_line_j = 2u << 10; // Line Status J: a full-speed device idles with D+ high
	constexpr u32 portsc_po = 1u << 13;
	constexpr u32 usbsts_pcd = 1u << 2; // Port Change Detect

	void ehci_port_connect(lv1_usb_controller& usb, u32 port);

	// The OHCI side of a root port sees the device on it: a connection (or a disconnection) to report
	void ohci_port_connect(lv1_usb_controller& usb, u32 port, bool connected)
	{
		u32& status = usb.ohci.rh_port_status[port];

		if (connected)
		{
			status = (status & ~port_pes) | port_ccs | port_csc;
		}
		else if (status & port_ccs)
		{
			status = (status & ~(port_ccs | port_pes)) | port_csc;
		}

		port_changed(usb);
	}
}

void lv1_usb_attach(lv1_usb_controller& usb, u32 port, std::shared_ptr<lv1_usb_device> device)
{
	usb.ports.at(port) = std::move(device);

	if (companion_owns(usb, port))
	{
		ohci_port_connect(usb, port, true);
	}
	else
	{
		ehci_port_connect(usb, port);
	}
}

bool lv1_usb_ohci_interrupt_level(const lv1_usb_controller& usb)
{
	return (usb.ohci.interrupt_enable & interrupt_mie) && (usb.ohci.interrupt_status & usb.ohci.interrupt_enable & 0x7fffffff);
}

bool lv1_usb_ehci_interrupt_level(const lv1_usb_controller& usb)
{
	return (usb.ehci.usbsts & usb.ehci.usbintr & 0x3f) != 0;
}

void lv1_usb_ohci_run(lv1_usb_controller& usb, u64 timebase)
{
	if (hcfs(usb) != hcfs_operational)
	{
		usb.last_frame = timebase;
		return;
	}

	// The frames missed while nothing ran are not made up beyond a few
	u64 due = (timebase - usb.last_frame) / frame_ticks;

	if (due > 8)
	{
		usb.last_frame = timebase - frame_ticks * 8;
		due = 8;
	}

	for (; due; due--)
	{
		usb.last_frame += frame_ticks;
		frame(usb);
	}
}

void lv1_usb_ohci_access(lv1_usb_controller& usb, u32 offset, u8* data, u32 size, bool store)
{
	if (offset >= 0x800 && offset < 0x1000 && size == 4 && offset % 4 == 0)
	{
		if (store)
		{
			usb.sony[offset] = read_from_ptr_unsafe<be_t<u32>>(data, 0);
		}
		else
		{
			write_to_ptr_unsafe<be_t<u32>>(data, 0, usb.sony[offset]);
		}

		lv1_usb.trace("Sony 0x%x: %s 0x%x", offset, store ? "store" : "load", usb.sony[offset]);
		return;
	}

	// The operational registers are 32 bits wide and accessed whole
	if (size != 4 || offset % 4)
	{
		fmt::throw_exception("OHCI: 0x%x-byte %s at 0x%x is not implemented", size, store ? "store" : "load", offset);
	}

	auto& o = usb.ohci;
	const u64 now = lv1_timebase();
	lv1_usb_ohci_run(usb, now);

	const u32 value = store ? u32{read_from_ptr_unsafe<be_t<u32>>(data, 0)} : 0;
	u32 result = 0;

	switch (offset)
	{
	case 0x00:
	{
		// HcRevision (7.1.1): OHCI 1.0, no legacy support. Read only.
		result = 0x10;
		break;
	}
	case 0x04:
	{
		// HcControl (7.1.2). Entering UsbOperational starts the frames from now.
		if (store)
		{
			if (((value >> 6) & 3) == hcfs_operational && hcfs(usb) != hcfs_operational)
			{
				usb.last_frame = now;
			}

			const bool to_operational = ((value >> 6) & 3) == hcfs_operational && hcfs(usb) != hcfs_operational;

			if (((value >> 6) & 3) != hcfs(usb))
			{
				lv1_usb.notice("OHCI %u: functional state %u -> %u (HcControl 0x%x)", usb.id, hcfs(usb), (value >> 6) & 3, value);
			}

			o.control = value & 0x7ff;

			// A connection made while the controller was not running is reported once it runs
			if (to_operational)
			{
				port_changed(usb);
			}
		}

		result = o.control;
		break;
	}
	case 0x08:
	{
		// HcCommandStatus (7.1.3): writing 1 sets HCR, CLF, BLF and OCR; a reset is done at once
		if (store)
		{
			if (value & command_hcr)
			{
				reset(usb);
			}

			o.command_status |= value & 0xe;
		}

		result = o.command_status;
		break;
	}
	case 0x0c:
	{
		// HcInterruptStatus (7.1.4): writing 1 clears a bit
		if (store)
		{
			o.interrupt_status &= ~value;
		}

		result = o.interrupt_status;
		break;
	}
	case 0x10:
	case 0x14:
	{
		// HcInterruptEnable (7.1.5) sets and HcInterruptDisable (7.1.6) clears the bits written as 1; both
		// read as the enabled interrupts. An interrupt pending when it gets enabled is signalled.
		if (store)
		{
			const u32 before = o.interrupt_enable;
			o.interrupt_enable = offset == 0x10 ? before | value : before & ~value;

			if (offset == 0x10 && (o.interrupt_enable & interrupt_mie) && (o.interrupt_status & o.interrupt_enable & ~before & 0x7fffffff))
			{
				usb.interrupt();
			}
		}

		result = o.interrupt_enable;
		break;
	}
	case 0x18:
	{
		// HcHCCA (7.2.1): 256-byte aligned, the low 8 bits read as 0
		if (store)
		{
			o.hcca = value & ~0xffu;
		}

		result = o.hcca;
		break;
	}
	case 0x1c:
	{
		result = o.period_current_ed;
		break;
	}
	case 0x20:
	case 0x24:
	case 0x28:
	case 0x2c:
	{
		// HcControlHeadED, HcControlCurrentED, HcBulkHeadED, HcBulkCurrentED (7.2.3 to 7.2.6): 16-byte aligned
		u32& reg = offset == 0x20 ? o.control_head_ed : offset == 0x24 ? o.control_current_ed : offset == 0x28 ? o.bulk_head_ed : o.bulk_current_ed;

		if (store)
		{
			reg = value & ~0xfu;
		}

		result = reg;
		break;
	}
	case 0x30:
	{
		// HcDoneHead (7.2.7), read only
		result = o.done_head;
		break;
	}
	case 0x34:
	{
		// HcFmInterval (7.3.1): FrameInterval 0:13, FSLargestDataPacket 16:30, FrameIntervalToggle 31
		if (store)
		{
			o.fm_interval = value & 0xffff3fff;
		}

		result = o.fm_interval;
		break;
	}
	case 0x38:
	{
		// HcFmRemaining (7.3.2): the bit times left in the frame, counting down from FrameInterval
		const u64 elapsed = hcfs(usb) == hcfs_operational ? std::min<u64>(now - usb.last_frame, frame_ticks) : 0;
		const u32 interval = o.fm_interval & 0x3fff;
		result = static_cast<u32>(interval - elapsed * interval / frame_ticks) | (o.frame_remaining_toggle << 31);
		break;
	}
	case 0x3c:
	{
		// HcFmNumber (7.3.3), read only
		result = o.fm_number;
		break;
	}
	case 0x40:
	{
		// HcPeriodicStart (7.3.4)
		if (store)
		{
			o.periodic_start = value & 0x3fff;
		}

		result = o.periodic_start;
		break;
	}
	case 0x44:
	{
		// HcLSThreshold (7.3.5)
		if (store)
		{
			o.ls_threshold = value & 0xfff;
		}

		result = o.ls_threshold;
		break;
	}
	case 0x48:
	{
		// HcRhDescriptorA (7.4.1): PSM, NPS, OCPM, NOCP and POTPGT can be written, NDP and DT cannot
		constexpr u32 writable = 0xff001b00;

		if (store)
		{
			o.rh_descriptor_a = (o.rh_descriptor_a & ~writable) | (value & writable);
		}

		result = o.rh_descriptor_a;
		break;
	}
	case 0x4c:
	{
		// HcRhDescriptorB (7.4.2): DeviceRemovable and PortPowerControlMask, kept as written
		if (store)
		{
			o.rh_descriptor_b = value;
		}

		result = o.rh_descriptor_b;
		break;
	}
	case 0x50:
	{
		// HcRhStatus (7.4.3): no global power switching and no over-current (NPS is set), so it reads as 0;
		// the writes (SetGlobalPower, ClearGlobalPower, the remote wakeup enables) change nothing the model has
		result = 0;
		break;
	}
	case 0x54:
	case 0x58:
	{
		// HcRhPortStatus (7.4.4). The ports are always powered (NPS). Writing 1 to a status bit asks for an
		// action, to a change bit clears it; asking to enable or reset a port with nothing connected sets
		// ConnectStatusChange instead. A port reset is done at once: the device goes back to its Default state,
		// the port is enabled and PortResetStatusChange set.
		const u32 index = (offset - 0x54) / 4;
		u32& port = o.rh_port_status[index];

		if (store)
		{
			const u32 before = port;
			port &= ~(value & port_changes);

			if (value & port_ccs)
			{
				port &= ~port_pes;
			}

			if (value & (port_pes | port_prs))
			{
				if (!(port & port_ccs))
				{
					port |= port_csc;
				}
				else if (value & port_prs)
				{
					usb.ports[index]->reset();
					usb.control_pipes.clear();
					port = (port & ~(port_prs | port_pss)) | port_pes | port_prsc;
				}
				else
				{
					port |= port_pes;
				}
			}

			if (value & port_pss && port & port_ccs)
			{
				port |= port_pss;
			}

			if (value & (1u << 3) && port & port_pss)
			{
				port = (port & ~port_pss) | port_pssc;
			}

			if ((port & ~before) & port_changes)
			{
				port_changed(usb);
			}
		}

		result = port | port_pps;
		break;
	}
	default:
	{
		fmt::throw_exception("OHCI: register 0x%x (%s 0x%x) is not implemented", offset, store ? "store" : "load", value);
	}
	}

	lv1_usb.trace("OHCI 0x%x: %s 0x%x", offset, store ? "store" : "load", store ? value : result);

	if (!store)
	{
		write_to_ptr_unsafe<be_t<u32>>(data, 0, result);
	}
}

namespace
{
	// EHCI: the capability registers are CAPLENGTH bytes long and the operational ones follow (2.2).
	// APPROXIMATION (lv1.md, "Approximations"): the PS3's CAPLENGTH is not public. ps2_emu locates the
	// operational registers through it (0x3c448..0x3c474), so the value only sets the model's own layout;
	// 0x10, the length of the architected capability registers.
	constexpr u32 ehci_caplength = 0x10;

	// HCSPARAMS (2.2.3): N_PORTS 2 (see rh_descriptor_a). APPROXIMATION (lv1.md): the other fields are not
	// public; port power always on (PPC 0, as the OHCI side runs without power switching once ps2_emu sets
	// it), one companion controller owning both ports (N_CC 1, N_PCC 2), no port indicators, no debug port.
	constexpr u32 ehci_hcsparams = 2 | (2 << 8) | (1 << 12);

	constexpr u32 usbcmd_rs = 1u << 0; // Run/Stop
	constexpr u32 usbcmd_hcreset = 1u << 1; // Host Controller Reset
	constexpr u32 usbcmd_pse = 1u << 4; // Periodic Schedule Enable
	constexpr u32 usbcmd_ase = 1u << 5; // Asynchronous Schedule Enable
	constexpr u32 usbsts_hchalted = 1u << 12;
	constexpr u32 usbsts_pss = 1u << 14; // Periodic Schedule Status
	constexpr u32 usbsts_ass = 1u << 15; // Asynchronous Schedule Status

	// A micro-frame is 125 us (4.5)
	constexpr u64 microframe_ticks = lv1_timebase_freq / 8000;

	constexpr u32 usbcmd_iaad = 1u << 6; // Interrupt on Async Advance Doorbell
	constexpr u32 usbsts_flr = 1u << 3; // Frame List Rollover
	constexpr u32 usbsts_iaa = 1u << 5; // Interrupt on Async Advance

	// Set USBSTS interrupt bits; an enabled one raises the controller's interrupt (2.3.3)
	void ehci_set_status(lv1_usb_controller& usb, u32 bits)
	{
		const u32 fresh = bits & ~usb.ehci.usbsts;
		usb.ehci.usbsts |= bits;

		if (fresh & usb.ehci.usbintr)
		{
			usb.ehci_interrupt();
		}
	}

	// The EHCI sees a device on a port it owns: Current Connect Status with its change, the line state of an
	// idle full-speed device (a high-speed one too: it idles in J until the reset handshake), Port Change Detect
	void ehci_port_connect(lv1_usb_controller& usb, u32 port)
	{
		u32& status = usb.ehci.portsc[port];
		status = (status & ~(portsc_pe | (3u << 10))) | portsc_ccs | portsc_csc | portsc_line_j;
		ehci_set_status(usb, usbsts_pcd);
	}

	// The device a high-speed transaction reaches: one on an enabled root port the EHCI owns
	lv1_usb_device* ehci_find_device(lv1_usb_controller& usb, u8 address)
	{
		for (u32 i = 0; i < 2; i++)
		{
			if (usb.ports[i] && !(usb.ehci.portsc[i] & portsc_po) && (usb.ehci.portsc[i] & portsc_pe) && usb.ports[i]->address == address)
			{
				return usb.ports[i].get();
			}
		}

		return nullptr;
	}

	constexpr u32 usbsts_usbint = 1u << 0;
	constexpr u32 usbsts_usberrint = 1u << 1;

	// qTD token (3.5.3)
	constexpr u32 token_active = 1u << 7;
	constexpr u32 token_halted = 1u << 6;
	constexpr u32 token_xact_err = 1u << 3;
	constexpr u32 token_ioc = 1u << 15;

	// The bus address of byte offset of a qTD's buffer: five page pointers, the first with the starting offset
	// (3.5.4)
	u32 qtd_byte_address(const u32 (&pages)[5], u32 offset)
	{
		const u32 at = (pages[0] & 0xfff) + offset;
		return (pages[std::min<u32>(at >> 12, 4)] & ~0xfffu) + (at & 0xfff);
	}

	// A queue head (3.6, 4.10): its overlay holds the qTD being run; when that one is done (not Active) and the
	// queue is not halted, the next qTD (or the alternate one after a short packet) is fetched into it if it is
	// active. A transaction the device NAKs leaves the qTD active for a later micro-frame. The device's answer
	// fills or drains the whole qTD at once; the token, buffer offset and data toggle are written back to the qTD
	// and the overlay. Periodic queue heads run in the micro-frames their S-mask selects, one qTD at a time.
	void ehci_queue_head(lv1_usb_controller& usb, u32 qh, bool periodic)
	{
		const u32 characteristics = read_dma32(usb, qh + 4);
		const u32 capabilities = read_dma32(usb, qh + 8);

		if (periodic && !((capabilities >> (usb.ehci.frindex & 7)) & 1))
		{
			return;
		}

		const u8 address = characteristics & 0x7f;
		const u8 endpoint = (characteristics >> 8) & 0xf;
		const bool qtd_toggle = (characteristics >> 14) & 1; // DTC: the data toggle comes from each qTD

		lv1_usb.trace("EHCI %u: queue head 0x%x (address %u endpoint %u), token 0x%x, next 0x%x", usb.id, qh, address, endpoint, read_dma32(usb, qh + 24), read_dma32(usb, qh + 16));
		const u32 max_packet = std::max<u32>((characteristics >> 16) & 0x7ff, 1);

		for (u32 count = 0; count < 64; count++)
		{
			u32 token = read_dma32(usb, qh + 24);

			if (!(token & token_active))
			{
				if (token & token_halted)
				{
					return;
				}

				// Advance: after a short packet the alternate next qTD, if it has one, else the next
				const u32 alternate = read_dma32(usb, qh + 20);
				const bool short_packet = (token >> 16) & 0x7fff;
				const u32 next = short_packet && !(alternate & 1) ? alternate : read_dma32(usb, qh + 16);

				if (next & 1)
				{
					return;
				}

				const u32 qtd = next & ~0x1fu;
				const u32 qtd_token = read_dma32(usb, qtd + 8);

				if (!(qtd_token & token_active))
				{
					return;
				}

				// Fetch it into the overlay (4.10.2): the data toggle stays the queue head's unless DTC is set
				write_dma32(usb, qh + 12, qtd);

				for (u32 i = 0; i < 8; i++)
				{
					u32 word = read_dma32(usb, qtd + i * 4);

					if (i == 2 && !qtd_toggle)
					{
						word = (word & 0x7fffffff) | (token & 0x80000000);
					}

					write_dma32(usb, qh + 16 + i * 4, word);
				}

				token = read_dma32(usb, qh + 24);
			}

			const u32 qtd = read_dma32(usb, qh + 12) & ~0x1fu;
			lv1_usb_device* device = ehci_find_device(usb, address);

			if (!device)
			{
				// No device answers: the transaction errors use up Cerr and the queue halts (4.15.1.1)
				lv1_usb.notice("EHCI %u: transfer to address %u endpoint %u (queue head 0x%x): no device answers", usb.id, address, endpoint, qh);
				token = (token & ~(token_active | (3u << 10))) | token_halted | token_xact_err;
				write_dma32(usb, qh + 24, token);
				write_dma32(usb, qtd + 8, token);
				ehci_set_status(usb, usbsts_usberrint | usbsts_usbint);
				return;
			}

			// The PID: 0 OUT, 1 IN, 2 SETUP
			const u32 qtd_pid = (token >> 8) & 3;
			const u32 pid = qtd_pid == 2 ? pid_setup : qtd_pid == 1 ? pid_in : pid_out;
			const u32 total = (token >> 16) & 0x7fff;

			u32 pages[5];

			for (u32 i = 0; i < 5; i++)
				pages[i] = read_dma32(usb, qh + 28 + i * 4);

			std::vector<u8> data;

			if (pid != pid_in)
			{
				data.resize(total);

				for (u32 i = 0; i < total; i++)
					data[i] = *dma(usb, qtd_byte_address(pages, i), 1);
			}

			const auto r = usb_transaction(usb.ehci_control_pipes, *device, address, endpoint, pid, data, total);

			if (r == lv1_usb_device::result::nak)
			{
				return;
			}

			if (r == lv1_usb_device::result::stall)
			{
				lv1_usb.notice("EHCI %u: address %u endpoint %u stalls", usb.id, address, endpoint);
				token = (token & ~token_active) | token_halted;
				write_dma32(usb, qh + 24, token);
				write_dma32(usb, qtd + 8, token);
				ehci_set_status(usb, usbsts_usberrint | usbsts_usbint);
				return;
			}

			const u32 moved = std::min<u32>(static_cast<u32>(data.size()), total);

			if (pid == pid_in)
			{
				for (u32 i = 0; i < moved; i++)
					*dma(usb, qtd_byte_address(pages, i), 1) = data[i];
			}

			// Write back: bytes left, the buffer offset moved on, the toggle flipped per packet (a SETUP is
			// DATA0 and leaves DATA1 for the next stage), Active cleared
			const u32 packets = moved ? (moved + max_packet - 1) / max_packet : 1;
			u32 toggle = token >> 31;
			toggle = pid == pid_setup ? 1 : toggle ^ (packets & 1);
			token = (token & ~(token_active | (0x7fffu << 16) | 0x80000000u)) | ((total - moved) << 16) | (toggle << 31);

			const u32 end = (pages[0] & 0xfff) + moved;
			const u32 page0 = (pages[std::min<u32>(end >> 12, 4)] & ~0xfffu) | (end & 0xfff);
			token = (token & ~(7u << 12)) | (std::min<u32>(end >> 12, 4) << 12);

			write_dma32(usb, qh + 24, token);
			write_dma32(usb, qh + 28, page0);
			write_dma32(usb, qtd + 8, token);

			if (token & token_ioc)
			{
				ehci_set_status(usb, usbsts_usbint);
			}

			// Interrupt and bulk endpoints move one qTD per visit
			if (periodic || endpoint != 0)
			{
				return;
			}
		}
	}

	// Follow a chain of schedule elements by their link pointers (3.1): bit 0 is Terminate, bits 1:2 the type
	// (0 iTD, 1 QH, 2 siTD, 3 FSTN). The asynchronous list is circular and ends back at its start.
	void ehci_walk(lv1_usb_controller& usb, u32 link, bool asynchronous)
	{
		const u32 start = link & ~0x1fu;

		for (u32 count = 0; !(link & 1); count++)
		{
			if (count >= 0x1000)
			{
				fmt::throw_exception("EHCI: schedule without an end");
			}

			const u32 type = (link >> 1) & 3;
			const u32 element = link & ~0x1fu;

			switch (type)
			{
			case 0:
			{
				// iTD (3.3): eight transaction words, bit 31 Active
				for (u32 i = 1; i <= 8; i++)
				{
					if (read_dma32(usb, element + i * 4) >> 31)
					{
						fmt::throw_exception("EHCI: isochronous transfer (iTD 0x%x) is not implemented", element);
					}
				}

				break;
			}
			case 1:
			{
				ehci_queue_head(usb, element, !asynchronous);
				break;
			}
			case 2:
			{
				// siTD (3.4): the transfer state's bit 7 is Active
				if (read_dma32(usb, element + 12) & 0x80)
				{
					fmt::throw_exception("EHCI: split isochronous transfer (siTD 0x%x) is not implemented", element);
				}

				break;
			}
			default:
			{
				// FSTN (3.7): only its normal path link matters outside split transactions
				break;
			}
			}

			link = read_dma32(usb, element);

			if (asynchronous && (link & ~0x1fu) == start)
			{
				break;
			}
		}
	}

	// A micro-frame: FRINDEX counts on, the periodic schedule runs the frame list entry of the frame, the
	// asynchronous one its list, and a rung doorbell is answered (4.8.2)
	void ehci_microframe(lv1_usb_controller& usb)
	{
		auto& e = usb.ehci;
		const u32 before = e.frindex;
		e.frindex = (e.frindex + 1) & 0x3fff;

		u32 status = 0;

		// With the 1024-entry frame list the list rolls over when FRINDEX bit 13 toggles (2.3.2)
		if ((before ^ e.frindex) & 0x2000)
		{
			status |= usbsts_flr;
		}

		if (e.usbcmd & usbcmd_pse)
		{
			ehci_walk(usb, read_dma32(usb, e.periodiclistbase + ((e.frindex >> 3) & 0x3ff) * 4), false);
		}

		if (e.usbcmd & usbcmd_ase)
		{
			ehci_walk(usb, e.asynclistaddr | 2, true);
		}

		if (e.usbcmd & usbcmd_iaad)
		{
			e.usbcmd &= ~usbcmd_iaad;
			status |= usbsts_iaa;
		}

		if (status)
		{
			ehci_set_status(usb, status);
		}
	}
}

void lv1_usb_ehci_run(lv1_usb_controller& usb, u64 timebase)
{
	if (!(usb.ehci.usbcmd & usbcmd_rs))
	{
		usb.last_microframe = timebase;
		return;
	}

	// The micro-frames missed while nothing ran are not made up beyond a few
	u64 due = (timebase - usb.last_microframe) / microframe_ticks;

	if (due > 64)
	{
		usb.last_microframe = timebase - microframe_ticks * 64;
		due = 64;
	}

	for (; due; due--)
	{
		usb.last_microframe += microframe_ticks;
		ehci_microframe(usb);
	}
}

void lv1_usb_ehci_access(lv1_usb_controller& usb, u32 offset, u8* data, u32 size, bool store)
{
	if (size != 4 || offset % 4)
	{
		fmt::throw_exception("EHCI: 0x%x-byte %s at 0x%x is not implemented", size, store ? "store" : "load", offset);
	}

	auto& e = usb.ehci;
	const u64 now = lv1_timebase();
	lv1_usb_ehci_run(usb, now);

	const u32 value = store ? u32{read_from_ptr_unsafe<be_t<u32>>(data, 0)} : 0;
	u32 result = 0;

	if (offset < ehci_caplength)
	{
		if (store)
		{
			fmt::throw_exception("EHCI: store 0x%x to capability register 0x%x", value, offset);
		}

		switch (offset)
		{
		case 0x00: result = ehci_caplength | (0x100 << 16); break; // CAPLENGTH, HCIVERSION 1.0 (2.2.1, 2.2.2)
		case 0x04: result = ehci_hcsparams; break;

		// HCCPARAMS (2.2.4). APPROXIMATION (lv1.md): not public; the architected minimum, 32-bit addressing,
		// a frame list of 1024 entries, no asynchronous schedule park, no extended capabilities.
		case 0x08: result = 0; break;

		// HCSP-PORTROUTE (2.2.5) is only valid with Port Routing Rules set in HCSPARAMS, which is 0
		case 0x0c: result = 0; break;
		default: fmt::throw_exception("EHCI: capability register 0x%x is not implemented", offset);
		}
	}
	else
	{
		switch (offset - ehci_caplength)
		{
		case 0x00:
		{
			// USBCMD (2.3.1): a reset is done at once and clears itself (4.1); Run/Stop moves HCHalted, and the
			// schedule enables their status bits
			if (store)
			{
				if (value & usbcmd_hcreset)
				{
					e = {};
				}
				else
				{
					if ((value & usbcmd_rs) && !(e.usbcmd & usbcmd_rs))
					{
						usb.last_microframe = now;
					}

					if ((value ^ e.usbcmd) & usbcmd_rs)
					{
						lv1_usb.notice("EHCI %u: %s (USBCMD 0x%x, CONFIGFLAG %u)", usb.id, (value & usbcmd_rs) ? "run" : "stop", value, e.configflag);
					}

					e.usbcmd = value & 0x00ff0b7d;
					e.usbsts &= ~(usbsts_hchalted | usbsts_pss | usbsts_ass);
					e.usbsts |= (e.usbcmd & usbcmd_rs) ? 0 : usbsts_hchalted;
					e.usbsts |= (e.usbcmd & usbcmd_pse) ? usbsts_pss : 0;
					e.usbsts |= (e.usbcmd & usbcmd_ase) ? usbsts_ass : 0;
				}
			}

			result = e.usbcmd;
			break;
		}
		case 0x04:
		{
			// USBSTS (2.3.2): the interrupt bits 0:5 are cleared by writing 1
			if (store)
			{
				e.usbsts &= ~(value & 0x3f);
			}

			result = e.usbsts;
			break;
		}
		case 0x08:
		{
			// USBINTR (2.3.3). The interrupt is a level: enabling a status bit that is already set signals it.
			if (store)
			{
				const u32 before = e.usbintr;
				e.usbintr = value & 0x3f;

				if (e.usbsts & e.usbintr & ~before & 0x3f)
				{
					usb.ehci_interrupt();
				}
			}

			result = e.usbintr;
			break;
		}
		case 0x0c:
		{
			// FRINDEX (2.3.4)
			if (store)
			{
				e.frindex = value & 0x3fff;
			}

			result = e.frindex;
			break;
		}
		case 0x10:
		{
			// CTRLDSSEGMENT (2.3.5)
			if (store)
			{
				e.ctrldssegment = value;
			}

			result = e.ctrldssegment;
			break;
		}
		case 0x14:
		{
			// PERIODICLISTBASE (2.3.6), 4 KB aligned
			if (store)
			{
				e.periodiclistbase = value & ~0xfffu;
			}

			result = e.periodiclistbase;
			break;
		}
		case 0x18:
		{
			// ASYNCLISTADDR (2.3.7), 32-byte aligned
			if (store)
			{
				e.asynclistaddr = value & ~0x1fu;
			}

			result = e.asynclistaddr;
			break;
		}
		case 0x44:
		case 0x48:
		{
			// PORTSC (2.3.9). Port Power is 1 and read only with PPC 0. Writing 1 clears the change bits (CSC 1,
			// PEC 3, OCC 5). Port Reset (8) is held while software keeps it set; when it clears, a high-speed
			// device leaves the port enabled and a full-speed one leaves it disabled, for software to hand to the
			// companion controller (4.2.2). A reset of an empty port ends at once.
			const u32 index = (offset - ehci_caplength - 0x44) / 4;
			u32& port = e.portsc[index];

			if (store)
			{
				const u32 before = port;
				port &= ~(value & 0x2a);

				// Port Owner (13), the wake bits (20:22), the indicator and test control (14:19) and Suspend (7)
				// follow the write; Port Enabled can only be cleared
				constexpr u32 follows = portsc_po | 0x700000 | 0xfc000 | 0x80;
				port = (port & ~follows) | (value & follows);

				if (!(value & portsc_pe))
				{
					port &= ~portsc_pe;
				}

				if (value & portsc_pr)
				{
					port = (port | portsc_pr) & ~portsc_pe;
				}
				else if (before & portsc_pr)
				{
					port &= ~portsc_pr;

					if ((port & portsc_ccs) && usb.ports[index])
					{
						usb.ports[index]->reset();

						if (usb.ports[index]->high_speed())
						{
							port = (port | portsc_pe) & ~(3u << 10);
						}
					}
				}

				// Handing the port to the companion (or back): the side that gets it sees the device connect
				if ((before ^ port) & portsc_po && usb.ports[index])
				{
					lv1_usb.notice("EHCI %u: port %u handed to the %s", usb.id, index, (port & portsc_po) ? "companion OHCI" : "EHCI");

					if (port & portsc_po)
					{
						port &= ~portsc_pe;
						ohci_port_connect(usb, index, true);
					}
					else
					{
						ohci_port_connect(usb, index, false);
						ehci_port_connect(usb, index);
					}
				}
			}

			result = port | 0x1000;
			break;
		}
		case 0x40:
		{
			// CONFIGFLAG (2.3.8): 1 routes the ports to this controller, clearing their Port Owner bit
			if (store)
			{
				const u32 before = e.configflag;
				e.configflag = value & 1;

				for (u32 i = 0; i < 2; i++)
				{
					u32& port = e.portsc[i];
					port = e.configflag ? port & ~portsc_po : port | portsc_po;

					// The devices move to the side that now has the ports
					if (before != e.configflag && usb.ports[i])
					{
						if (e.configflag)
						{
							ohci_port_connect(usb, i, false);
							ehci_port_connect(usb, i);
						}
						else
						{
							port &= ~(portsc_ccs | portsc_pe);
							ohci_port_connect(usb, i, true);
						}
					}
				}
			}

			result = e.configflag;
			break;
		}
		default:
		{
			fmt::throw_exception("EHCI: register 0x%x (%s 0x%x) is not implemented", offset - ehci_caplength, store ? "store" : "load", value);
		}
		}
	}

	lv1_usb.trace("EHCI 0x%x: %s 0x%x", offset, store ? "store" : "load", store ? value : result);

	if (!store)
	{
		write_to_ptr_unsafe<be_t<u32>>(data, 0, result);
	}
}
