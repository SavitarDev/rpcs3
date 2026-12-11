#include "stdafx.h"
#include "lv1_usb.h"

LOG_CHANNEL(lv1_usb);

// The CECHA01's internal USB hub, a Genesys Logic GL852 (IC3305) with four downstream ports, between the south
// bridge and the front USB ports (psdevwiki GL852, USB). ps2_emu's USB stack takes a device of class 9 for a hub
// ("--ATTACH HUB--", its class check at 0x31c74) and reports "An internal hub is not recognized" when the one it
// expects is missing (0x3202c). The hub follows the hub class of the Universal Serial Bus Specification 2.0
// (chapter 11). On the model's first controller ps2_emu runs the OHCI only, so the hub works at full speed and
// repeats every transaction to the device on an enabled downstream port as it is (11.1.2.1): the controller
// reaches that device by its address.
//
// ps2_emu takes the hub on root port 1 for the internal one (lv1.cpp, where it is plugged in).
//
// PROOF OF CONCEPT: the GL852's descriptors are not public. The vendor is Genesys Logic's, 05e3; the product id,
// the release number, the hub's characteristics (power switching and over-current protection per port), its
// power-on to power-good time and its current are made up, as is which downstream ports the front ports are.
namespace
{
	const std::vector<u8> s_device_descriptor
	{
		18, 1, 0x00, 0x02, // USB 2.0
		9, 0, 0, 64, // hub, full speed (protocol 0, 11.23.1); endpoint 0 of 64 bytes
		0xe3, 0x05, 0x08, 0x06, // 05e3:0608
		0x00, 0x01, // bcdDevice
		0, 0, 0, // no strings
		1,
	};

	// The hub works at high speed on an EHCI port: a single transaction translator (protocol 1). The model has no
	// split transactions: only the hub itself answers there.
	const std::vector<u8> s_qualifier_descriptor{10, 6, 0x00, 0x02, 9, 0, 1, 64, 1, 0};

	const std::vector<u8> s_configuration_descriptor
	{
		9, 2, 25, 0, 1, 1, 0, 0xe0, 50, // one interface, self-powered, remote wakeup, 100 mA
		9, 4, 0, 0, 1, 9, 0, 0, 0, // interface 0: one endpoint, hub class
		7, 5, 0x81, 3, 1, 0, 255, // the status change endpoint: interrupt IN, 1 byte (5 bits), every 255 ms
	};

	// The hub descriptor (11.23.2.1): four ports, power switching and over-current protection per port, 100 ms
	// from power-on to power-good, 100 mA for the controller, every port removable and power-controlled
	const std::vector<u8> s_hub_descriptor{9, 0x29, 4, 0x09, 0x00, 50, 100, 0x00, 0xff};

	// wPortStatus and wPortChange bits (11.24.2.7.1, 11.24.2.7.2) and the port features (Table 11-17)
	constexpr u16 port_connection = 1u << 0;
	constexpr u16 port_enable = 1u << 1;
	constexpr u16 port_suspend = 1u << 2;
	constexpr u16 port_reset = 1u << 4;
	constexpr u16 port_power = 1u << 8;

	enum : u16
	{
		feature_port_enable = 1,
		feature_port_suspend = 2,
		feature_port_reset = 4,
		feature_port_power = 8,
		feature_c_port_connection = 16,
		feature_c_port_reset = 20,
		feature_port_indicator = 22,
	};

	class gl852_hub final : public lv1_usb_device
	{
		struct port
		{
			std::shared_ptr<lv1_usb_device> device;
			u16 status = 0;
			u16 change = 0;
		};

		std::array<port, 4> m_ports{};

	public:
		explicit gl852_hub(std::array<std::shared_ptr<lv1_usb_device>, 4> devices)
		{
			for (usz i = 0; i < m_ports.size(); i++)
			{
				m_ports[i].device = std::move(devices[i]);
			}
		}

		// A reset of the hub takes the power off its ports (11.11: a port is Powered-off after the hub's
		// reset), and with it the devices on them
		void reset() override
		{
			lv1_usb_device::reset();

			for (port& p : m_ports)
			{
				p.status = 0;
				p.change = 0;

				if (p.device)
				{
					p.device->reset();
				}
			}
		}

		// The hub has its own power: the console's front ports give a DualShock 3 the 500 mA it asks for, which
		// ps2_emu refuses a device behind a bus-powered hub (its power check, 0x3e72c -> 0x33e5c, fails
		// sceUsbdSetConfiguration with -20)
		bool self_powered() const override { return true; }

		// The hub itself, or a device on an enabled downstream port that is not suspended
		lv1_usb_device* find(u8 addr) override
		{
			if (address == addr)
			{
				return this;
			}

			for (port& p : m_ports)
			{
				if (p.device && (p.status & port_enable) && !(p.status & port_suspend))
				{
					if (lv1_usb_device* found = p.device->find(addr))
					{
						return found;
					}
				}
			}

			return nullptr;
		}

		// A powered port follows its device being plugged in or pulled out (11.24.2.7.1.1): a device pulled out
		// leaves the port disabled, and either sets C_PORT_CONNECTION
		void update_connections()
		{
			for (port& p : m_ports)
			{
				if (!(p.status & port_power))
				{
					continue;
				}

				const bool present = p.device && p.device->present();

				if (present == !!(p.status & port_connection))
				{
					continue;
				}

				if (present)
				{
					p.status |= port_connection;
				}
				else
				{
					p.status &= ~(port_connection | port_enable | port_suspend);
					p.device->reset();
				}

				p.change |= port_connection;
			}
		}

		// The status change endpoint (11.12.4): bit n for a change on port n, bit 0 for the hub's own (none)
		result transfer(u8 endpoint, std::vector<u8>& data, u32) override
		{
			if (endpoint != 0x81)
			{
				return result::stall;
			}

			update_connections();

			u8 bitmap = 0;

			for (usz i = 0; i < m_ports.size(); i++)
			{
				if (m_ports[i].change)
				{
					bitmap |= static_cast<u8>(2u << i);
				}
			}

			if (!bitmap)
			{
				return result::nak;
			}

			data = {bitmap};
			return result::ack;
		}

	protected:
		const std::vector<u8>& device_descriptor() const override { return s_device_descriptor; }
		const std::vector<u8>& configuration_descriptor() const override { return s_configuration_descriptor; }
		std::vector<u8> qualifier_descriptor() const override { return s_qualifier_descriptor; }

		// The hub class requests (11.24.2)
		result other_request(const std::array<u8, 8>& setup, std::vector<u8>& data) override
		{
			const u8 request_type = setup[0];
			const u8 request = setup[1];
			const u16 value = setup[2] | setup[3] << 8;
			const u16 index = setup[4] | setup[5] << 8;
			const u16 length = setup[6] | setup[7] << 8;

			lv1_usb.trace("GL852 hub: request %02x %02x value 0x%04x index 0x%04x", request_type, request, value, index);

			// To the hub: GET_DESCRIPTOR of the hub descriptor, GET_STATUS (local power good, no over-current),
			// CLEAR_FEATURE and SET_FEATURE of its change bits
			if (request_type == 0xa0 && request == 6 && value >> 8 == 0x29)
			{
				data = s_hub_descriptor;
				data.resize(std::min<usz>(data.size(), length));
				return result::ack;
			}

			if (request_type == 0xa0 && request == 0)
			{
				data = {0, 0, 0, 0};
				return result::ack;
			}

			if (request_type == 0x20 && (request == 1 || request == 3))
			{
				return result::ack;
			}

			// The transaction translator's requests (CLEAR_TT_BUFFER, RESET_TT, STOP_TT): no split transactions
			// at full speed
			if (request_type == 0x23 && (request == 8 || request == 9 || request == 11))
			{
				return result::ack;
			}

			if ((request_type & 0x1f) != 3 || index < 1 || index > m_ports.size())
			{
				lv1_usb.error("GL852 hub: request %02x %02x (value 0x%x, index 0x%x) is not implemented", request_type, request, value, index);
				return result::stall;
			}

			port& p = m_ports[index - 1];

			// GET_STATUS of a port: wPortStatus, then wPortChange
			if (request_type == 0xa3 && request == 0)
			{
				data = {static_cast<u8>(p.status), static_cast<u8>(p.status >> 8), static_cast<u8>(p.change), static_cast<u8>(p.change >> 8)};
				return result::ack;
			}

			// SET_FEATURE of a port
			if (request_type == 0x23 && request == 3)
			{
				switch (value & 0xff)
				{
				case feature_port_power:
				{
					// A powered port shows the device plugged into it (11.24.2.7.1.1)
					if (!(p.status & port_power) && p.device && p.device->present())
					{
						p.status |= port_connection;
						p.change |= port_connection;
					}

					p.status |= port_power;
					break;
				}
				case feature_port_reset:
				{
					// The reset of a connected port ends with the port enabled and C_PORT_RESET set (11.24.2.7.1.5);
					// the model's reset takes no time
					if (p.status & port_connection)
					{
						// The device is the one plugged in: the port has a connection
						p.device->reset();
						p.status = (p.status & ~(port_reset | port_suspend)) | port_enable;
						p.change |= port_reset;
					}

					break;
				}
				case feature_port_suspend:
				{
					if (p.status & port_enable)
					{
						p.status |= port_suspend;
					}

					break;
				}
				case feature_port_indicator:
				default:
					break;
				}

				return result::ack;
			}

			// CLEAR_FEATURE of a port
			if (request_type == 0x23 && request == 1)
			{
				const u16 feature = value & 0xff;

				switch (feature)
				{
				case feature_port_enable:
					p.status &= ~(port_enable | port_suspend);
					break;
				case feature_port_suspend:
				{
					// A resume ends with C_PORT_SUSPEND set (11.24.2.7.2.3)
					if (p.status & port_suspend)
					{
						p.status &= ~port_suspend;
						p.change |= port_suspend;
					}

					break;
				}
				case feature_port_power:
				{
					p.status = 0;

					if (p.device)
					{
						p.device->reset();
					}

					break;
				}
				default:
				{
					// C_PORT_CONNECTION to C_PORT_RESET: the change bit of the same position
					if (feature >= feature_c_port_connection && feature <= feature_c_port_reset)
					{
						p.change &= ~(1u << (feature - feature_c_port_connection));
					}

					break;
				}
				}

				return result::ack;
			}

			lv1_usb.error("GL852 hub: port request %02x %02x (value 0x%x, port %u) is not implemented", request_type, request, value, index);
			return result::stall;
		}
	};
}

std::shared_ptr<lv1_usb_device> lv1_usb_make_gl852_hub(std::array<std::shared_ptr<lv1_usb_device>, 4> devices)
{
	return std::make_shared<gl852_hub>(std::move(devices));
}
