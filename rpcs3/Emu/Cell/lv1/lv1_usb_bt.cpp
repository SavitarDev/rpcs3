#include "stdafx.h"
#include "lv1_usb.h"

#include <deque>
#include <mutex>

LOG_CHANNEL(lv1_bt);

// The PlayStation 3's internal Bluetooth module, on a root port of the second USB controller (ps2_emu's EHCI
// driver takes the device it finds there for its Bluetooth stack, "BCHS was found on port %d", 0x3afdc). It is a
// USB Bluetooth controller as the Bluetooth Core Specification defines the USB transport (Volume 4, Part B): HCI
// commands in class requests to endpoint 0, HCI events on the interrupt IN endpoint, ACL data on the bulk ones.
//
// ps2_emu's pad driver waits for that stack to come up (its pad count at 0x4eaf28 leaves -1 once two of the
// controller's answers have arrived, 0x10255c and 0x102738 -> 0x448ec) before it finishes setting up a pad, even
// a wired one.
//
// The driver takes the module by its USB ids, 054c:0267 (its probe, 0xff480), and its attach (0xff4f8) wants the
// first endpoint of the configuration an interrupt IN one, the second a bulk OUT one, and seven endpoints in all,
// a pipe opened to each before it sets the configuration: the HCI event, ACL out and ACL in endpoints and the
// SCO ones of the two alternate settings of the isochronous interface, as the Bluetooth USB transport lays
// them out.
//
// PROOF OF CONCEPT: the rest of the module's identity is not known to the model: its HCI and LMP versions and
// manufacturer are a generic controller's, its Bluetooth device address is made up (every console has its own),
// and the sizes of its isochronous endpoints are the transport's usual ones. No radio: no device is ever found
// or connected.
namespace
{
	const std::vector<u8> s_device_descriptor
	{
		18, 1, 0x00, 0x02, // USB 2.0
		0xe0, 0x01, 0x01, 64, // Wireless Controller, RF, Bluetooth programming interface; endpoint 0 of 64 bytes
		0x4c, 0x05, 0x67, 0x02, // 054c:0267
		0x00, 0x01, // bcdDevice
		0, 0, 0, // no strings
		1,
	};

	// Interface 0: the HCI event, ACL in and ACL out endpoints; interface 1: the SCO isochronous endpoints, of
	// no bandwidth in its alternate setting 0 (Bluetooth Core Vol 4 Part B 2.1.1)
	// High speed (see high_speed): the bulk endpoints are 512 bytes, the interrupt one is polled every
	// 2^(4-1) micro-frames
	const std::vector<u8> s_configuration_descriptor
	{
		9, 2, 85, 0, 2, 1, 0, 0xe0, 50,
		9, 4, 0, 0, 3, 0xe0, 0x01, 0x01, 0,
		7, 5, 0x81, 3, 16, 0, 4, // HCI events: interrupt IN, 16 bytes, every millisecond
		7, 5, 0x02, 2, 0x00, 0x02, 0, // ACL data out: bulk
		7, 5, 0x82, 2, 0x00, 0x02, 0, // ACL data in: bulk
		9, 4, 1, 0, 2, 0xe0, 0x01, 0x01, 0,
		7, 5, 0x83, 1, 0, 0, 1, // SCO in: isochronous, no bandwidth in alternate setting 0
		7, 5, 0x03, 1, 0, 0, 1, // SCO out
		9, 4, 1, 1, 2, 0xe0, 0x01, 0x01, 0,
		7, 5, 0x83, 1, 9, 0, 1, // SCO in, alternate setting 1: one voice channel
		7, 5, 0x03, 1, 9, 0, 1, // SCO out
	};

	// PROOF OF CONCEPT: the made-up Bluetooth device address of the module (little-endian, as HCI sends it)
	constexpr u8 s_bd_addr[6]{0x01, 0x00, 0x00, 0xc1, 0x19, 0x00};

	struct bluetooth_module final : lv1_usb_device
	{
		std::mutex mutex;
		std::deque<std::vector<u8>> events; // HCI events waiting for the interrupt endpoint
		std::vector<u8> sending; // the event being sent, in 16-byte packets
		usz sent = 0;

		const std::vector<u8>& device_descriptor() const override { return s_device_descriptor; }
		const std::vector<u8>& configuration_descriptor() const override { return s_configuration_descriptor; }

		// High speed: ps2_emu reaches the module only through the EHCI of its controller. It never runs that
		// controller's OHCI, so a full-speed module handed to the companion (as the EHCI driver does, 0x39ac4)
		// would never be configured; the module is taken to be high-speed, which the driver's other path handles
		// ("High-Speed Device is inserted", 0x39b18).
		bool high_speed() const override { return true; }

		// The device qualifier (9.6.2): what the device would be at full speed
		std::vector<u8> qualifier_descriptor() const override
		{
			return {10, 6, 0x00, 0x02, 0xe0, 0x01, 0x01, 64, 1, 0};
		}

		void reset() override
		{
			lv1_usb_device::reset();
			std::lock_guard lock(mutex);
			events.clear();
			sending.clear();
			sent = 0;
		}

		// Command Complete (Vol 2 Part E 7.7.14): one more command may be sent, the opcode, then the
		// command's return parameters (status first)
		void command_complete(u16 opcode, std::vector<u8> parameters)
		{
			std::vector<u8> event{0x0e, static_cast<u8>(3 + parameters.size()), 1, static_cast<u8>(opcode), static_cast<u8>(opcode >> 8)};
			event.insert(event.end(), parameters.begin(), parameters.end());
			events.push_back(std::move(event));
		}

		void command(const std::vector<u8>& packet)
		{
			if (packet.size() < 3)
			{
				return;
			}

			const u16 opcode = packet[0] | packet[1] << 8;
			std::string bytes;

			for (usz i = 3; i < packet.size() && i < 24; i++)
				fmt::append(bytes, " %02x", packet[i]);

			lv1_bt.trace("Bluetooth: HCI command 0x%04x (OGF 0x%02x OCF 0x%03x), %u parameter bytes:%s", opcode, opcode >> 10, opcode & 0x3ff, packet[2], bytes);

			std::lock_guard lock(mutex);

			switch (opcode)
			{
			// The settings whose Command Complete carries the status alone (Vol 2 Part E 7.3, 7.2)
			case 0x080f: // Write Default Link Policy Settings
			case 0x0c01: // Set Event Mask
			case 0x0c03: // Reset
			case 0x0c05: // Set Event Filter
			case 0x0c0a: // Write PIN Type
			case 0x0c13: // Write Local Name
			case 0x0c16: // Write Connection Accept Timeout
			case 0x0c18: // Write Page Timeout
			case 0x0c1a: // Write Scan Enable
			case 0x0c1c: // Write Page Scan Activity
			case 0x0c1e: // Write Inquiry Scan Activity
			case 0x0c20: // Write Authentication Enable
			case 0x0c22: // Write Encryption Mode
			case 0x0c24: // Write Class of Device
			case 0x0c26: // Write Voice Setting
			case 0x0c2a: // Write Num Broadcast Retransmissions
			case 0x0c2c: // Write Hold Mode Activity
			case 0x0c2f: // Write Synchronous Flow Control Enable
			case 0x0c31: // Set Controller To Host Flow Control
			case 0x0c33: // Host Buffer Size
			case 0x0c3a: // Write Current IAC LAP
			case 0x0c3c: // Write Page Scan Period Mode
			case 0x0c3f: // Set AFH Host Channel Classification
			case 0x0c43: // Write Inquiry Scan Type
			case 0x0c45: // Write Inquiry Mode
			case 0x0c47: // Write Page Scan Type
			case 0x0c49: // Write AFH Channel Assessment Mode
			case 0x0c52: // Write Extended Inquiry Response
			case 0x0c56: // Write Simple Pairing Mode
				command_complete(opcode, {0});
				break;
			case 0x1001: // Read Local Version Information: HCI and LMP 2.0, manufacturer 0xffff (none given)
				command_complete(opcode, {0, 3, 0x00, 0x00, 3, 0xff, 0xff, 0x00, 0x00});
				break;
			case 0x1002: // Read Local Supported Commands
			{
				std::vector<u8> p(65, 0);
				command_complete(opcode, std::move(p));
				break;
			}
			case 0x1003: // Read Local Supported Features: none beyond the basic rate
				command_complete(opcode, {0, 0, 0, 0, 0, 0, 0, 0, 0});
				break;
			case 0x1005: // Read Buffer Size: ACL 310 bytes x 8, SCO 64 bytes x 8
				command_complete(opcode, {0, 0x36, 0x01, 64, 8, 0, 8, 0});
				break;
			case 0x1009: // Read BD_ADDR
				command_complete(opcode, {0, s_bd_addr[0], s_bd_addr[1], s_bd_addr[2], s_bd_addr[3], s_bd_addr[4], s_bd_addr[5]});
				break;
			case 0xfc00:
			{
				// A vendor command: on a CSR controller, a BCCMD request when the payload starts with 0xc2 (the
				// channel descriptor: last fragment, BCCMD channel), then 16-bit little-endian words: type (0
				// GETREQ, 2 SETREQ), length in words, sequence number, variable id, status, the value. The
				// controller answers with the same packet as GETRESP (1) with its status, in a vendor event 0xff
				// (as BlueZ's csr.c reads it).
				// PROOF OF CONCEPT: what each variable does in the module is not modelled: every request succeeds
				// and a GETREQ gets its own value back.
				if (packet.size() >= 3 + 11 && packet[3] == 0xc2)
				{
					std::vector<u8> payload(packet.begin() + 3, packet.end());
					payload[1] = 0x01;
					payload[2] = 0x00;
					payload[9] = 0x00; // status OK
					payload[10] = 0x00;

					std::vector<u8> event{0xff, static_cast<u8>(payload.size())};
					event.insert(event.end(), payload.begin(), payload.end());
					events.push_back(std::move(event));
					break;
				}

				lv1_bt.error("Bluetooth: vendor command with payload 0x%02x is not implemented", packet.size() > 3 ? packet[3] : 0);
				command_complete(opcode, {0x01});
				break;
			}
			default:
				lv1_bt.error("Bluetooth: HCI command 0x%04x is not implemented", opcode);
				command_complete(opcode, {0x01}); // Unknown HCI Command
				break;
			}
		}

		result other_request(const std::array<u8, 8>& setup, std::vector<u8>& data) override
		{
			// An HCI command: a class request to the device, bRequest 0 (Vol 4 Part B 2.2)
			if (setup[0] == 0x20 && setup[1] == 0)
			{
				command(data);
				return result::ack;
			}

			return lv1_usb_device::other_request(setup, data);
		}

		result transfer(u8 endpoint, std::vector<u8>& data, u32 max) override
		{
			if (endpoint == 0x81)
			{
				std::lock_guard lock(mutex);

				if (sending.empty())
				{
					if (events.empty())
					{
						return result::nak;
					}

					sending = std::move(events.front());
					events.pop_front();
					sent = 0;
				}

				// An event goes in packets of 16 bytes (the endpoint's size) until a short one ends it
				const usz size = std::min<usz>(sending.size() - sent, max);
				data.assign(sending.begin() + sent, sending.begin() + sent + size);
				sent += size;

				if (sent >= sending.size())
				{
					sending.clear();
				}

				return result::ack;
			}

			if (endpoint == 0x82)
			{
				return result::nak; // no ACL data: no connection
			}

			if (endpoint == 0x02)
			{
				lv1_bt.trace("Bluetooth: %u bytes of ACL data sent", data.size());
				return result::ack;
			}

			return result::stall;
		}
	};
}

std::shared_ptr<lv1_usb_device> lv1_usb_make_bluetooth_module()
{
	return std::make_shared<bluetooth_module>();
}
