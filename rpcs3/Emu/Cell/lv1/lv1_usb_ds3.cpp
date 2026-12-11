#include "stdafx.h"
#include "lv1_usb.h"

#include "Emu/Io/pad_types.h"
#include "Input/pad_thread.h"

LOG_CHANNEL(lv1_ds3);

// The DualShock 3 wired to a USB port (Sony's "PLAYSTATION(R)3 Controller", 054c:0268): a full-speed HID device
// with an interrupt IN endpoint for its input report and an interrupt OUT one for its output report (LEDs,
// rumble). Its descriptors and reports are public: what the device reports over USB (as Linux's hid-sony and
// usbhid read it) and the feature reports the PS3 uses with it.
//
// ps2_emu's pad driver (its "usbpad", the state machine at 0x13b70) reads feature report 0x01 and takes bytes 3
// and 4 as the pad's kind (0x0b0c a DualShock 3, 0x0817 another), sends feature report 0xf8, reads 0xf2 and turns
// the input reports on with feature report 0xf4 (42 0c 00 00) before it polls the IN endpoint.
namespace
{
	const std::vector<u8> s_device_descriptor
	{
		18, 1, 0x00, 0x02, // USB 2.0
		0, 0, 0, 64, // class in the interfaces, endpoint 0 of 64 bytes
		0x4c, 0x05, 0x68, 0x02, // 054c:0268
		0x00, 0x01, // bcdDevice 1.00
		1, 2, 0, // manufacturer, product, no serial number
		1, // one configuration
	};

	// The HID report descriptor (148 bytes): input report 1 (buttons, sticks, pressures, motion), feature
	// reports 2, 0xee and 0xef, output report 1
	const std::vector<u8> s_report_descriptor
	{
		0x05, 0x01, 0x09, 0x04, 0xa1, 0x01, 0xa1, 0x02, 0x85, 0x01, 0x75, 0x08, 0x95, 0x01, 0x15, 0x00,
		0x26, 0xff, 0x00, 0x81, 0x03, 0x75, 0x01, 0x95, 0x13, 0x15, 0x00, 0x25, 0x01, 0x35, 0x00, 0x45,
		0x01, 0x05, 0x09, 0x19, 0x01, 0x29, 0x13, 0x81, 0x02, 0x75, 0x01, 0x95, 0x0d, 0x06, 0x00, 0xff,
		0x81, 0x03, 0x15, 0x00, 0x26, 0xff, 0x00, 0x05, 0x01, 0x09, 0x01, 0xa1, 0x00, 0x75, 0x08, 0x95,
		0x04, 0x35, 0x00, 0x46, 0xff, 0x00, 0x09, 0x30, 0x09, 0x31, 0x09, 0x32, 0x09, 0x35, 0x81, 0x02,
		0xc0, 0x05, 0x01, 0x95, 0x13, 0x09, 0x01, 0x81, 0x02, 0x95, 0x0c, 0x81, 0x01, 0x75, 0x10, 0x95,
		0x04, 0x26, 0xff, 0x03, 0x46, 0xff, 0x03, 0x09, 0x01, 0x81, 0x02, 0xc0, 0xa1, 0x02, 0x85, 0x02,
		0x75, 0x08, 0x95, 0x30, 0x09, 0x01, 0xb1, 0x02, 0xc0, 0xa1, 0x02, 0x85, 0xee, 0x75, 0x08, 0x95,
		0x30, 0x09, 0x01, 0xb1, 0x02, 0xc0, 0xa1, 0x02, 0x85, 0xef, 0x75, 0x08, 0x95, 0x30, 0x09, 0x01,
		0xb1, 0x02, 0xc0, 0xc0,
	};

	const std::vector<u8> s_configuration_descriptor
	{
		9, 2, 41, 0, 1, 1, 0, 0x80, 250, // one interface, bus powered, 500 mA
		9, 4, 0, 0, 2, 3, 0, 0, 0, // interface 0: HID, two endpoints
		9, 0x21, 0x11, 0x01, 0, 1, 0x22, static_cast<u8>(148), 0, // HID 1.11, one report descriptor of 148 bytes
		7, 5, 0x02, 3, 64, 0, 1, // endpoint 2 OUT, interrupt, 64 bytes, every frame
		7, 5, 0x81, 3, 64, 0, 1, // endpoint 1 IN, interrupt, 64 bytes, every frame
	};

	std::vector<u8> utf16_string(std::string_view text)
	{
		std::vector<u8> out{static_cast<u8>(2 + text.size() * 2), 3};

		for (char c : text)
		{
			out.push_back(static_cast<u8>(c));
			out.push_back(0);
		}

		return out;
	}

	struct dualshock3 final : lv1_usb_device
	{
		u32 player = 0;
		bool reporting = false; // feature report 0xf4 turned the input reports on

		// The pad is plugged in while the host's pad of its player is connected
		bool present() const override
		{
			std::lock_guard lock(pad::g_pad_mutex);
			const auto handler = pad::get_pad_thread(true);

			if (!handler)
			{
				return false;
			}

			const auto& pads = handler->GetPads();
			return player < pads.size() && pads[player] && pads[player]->is_connected();
		}

		explicit dualshock3(u32 player)
			: player(player)
		{
			ensure(s_report_descriptor.size() == 148);
		}

		void reset() override
		{
			lv1_usb_device::reset();
			reporting = false;
		}

		const std::vector<u8>& device_descriptor() const override { return s_device_descriptor; }
		const std::vector<u8>& configuration_descriptor() const override { return s_configuration_descriptor; }

		std::vector<u8> string_descriptor(u8 index) const override
		{
			switch (index)
			{
			case 1: return utf16_string("Sony");
			case 2: return utf16_string("PLAYSTATION(R)3 Controller");
			default: return lv1_usb_device::string_descriptor(index);
			}
		}

		std::vector<u8> class_descriptor(u8 type, u8) const override
		{
			return type == 0x22 ? s_report_descriptor : std::vector<u8>{};
		}

		// Output report 1 (Linux's hid-sony, sixaxis_output_report), from the report id: a padding byte, the
		// right (small) motor's duration and on/off byte, the left (large) motor's duration and force, 4 padding
		// bytes, the LED bitmap (bits 1 to 4, LED 1 to 4) and the LEDs' blink settings. The motors go to the host's
		// pad as RPCS3's own pad library gives them (cellPadSetActDirect: the small motor 0 or 1, the large one 0
		// to 255). A duration of 0xff runs the motor until the next report, which is what Linux sends; the unit of
		// the others is not public, and a report with one is logged. The LEDs show which player the pad is: the
		// host's pad keeps RPCS3's own player LED, as RPCS3 has no way to set another pattern on it.
		void output_report(const std::vector<u8>& data)
		{
			if (data.size() < 11 || data[0] != 0x01)
			{
				lv1_ds3.error("DualShock 3: an output report of %u bytes starting 0x%02x", data.size(), data.empty() ? 0 : data[0]);
				return;
			}

			const u8 small = data[3] ? 1 : 0;
			const u8 large = data[5];

			if ((small && data[2] != 0xff) || (large && data[4] != 0xff))
			{
				lv1_ds3.error("DualShock 3: rumble with the durations 0x%02x and 0x%02x, whose unit is not known; run until the next report", data[2], data[4]);
			}

			lv1_ds3.notice("DualShock 3: rumble small %u large %u, LEDs 0x%02x", small, large, data[10]);

			std::lock_guard lock(pad::g_pad_mutex);

			if (const auto handler = pad::get_pad_thread(true))
			{
				handler->SetRumble(player, large, small);
			}
		}

		// Input report 1, 49 bytes: buttons (2..4), sticks (6..9), the pressure of the digital buttons
		// (14..25: up, right, down, left, L2, R2, L1, R1, triangle, circle, cross, square), the power and
		// connection state (29..31) and the motion sensors (40..47, big-endian 10-bit values centred at 512)
		std::vector<u8> pad_report() const
		{
			std::vector<u8> r(49, 0);
			r[0] = 0x01;
			r[6] = r[7] = r[8] = r[9] = 0x80;

			// The pad's state: plugged in (29), charging on the cable, 0xee, or charged, 0xef (30; Linux's hid-sony,
			// sixaxis_raw_event), on USB (31). The motion sensors (41..48, most significant byte first): the
			// accelerometer's X, Y and Z and the gyro, 10-bit values that rest at 512, 399 (1 g, 113 a g), 512 and
			// 512, as the host's pad gives them to cellPad.
			r[29] = 0x02;
			r[30] = 0xee;
			r[31] = 0x10;

			const auto put_sensor = [&](u32 index, u16 value)
			{
				r[41 + index * 2] = static_cast<u8>(value >> 8);
				r[42 + index * 2] = static_cast<u8>(value);
			};

			put_sensor(0, DEFAULT_MOTION_X);
			put_sensor(1, DEFAULT_MOTION_Y);
			put_sensor(2, DEFAULT_MOTION_Z);
			put_sensor(3, DEFAULT_MOTION_G);

			std::lock_guard lock(pad::g_pad_mutex);
			const auto handler = pad::get_pad_thread(true);

			if (!handler)
			{
				return r;
			}

			const auto& pads = handler->GetPads();

			if (player >= pads.size() || !pads[player] || !pads[player]->is_connected())
			{
				return r;
			}

			const auto& pad = pads[player];
			u32 digital1 = 0, digital2 = 0;

			if (pad->m_battery_level >= 100)
			{
				r[30] = 0xef;
			}

			for (const auto& sensor : pad->m_sensors)
			{
				if (sensor.m_offset >= CELL_PAD_BTN_OFFSET_SENSOR_X && sensor.m_offset <= CELL_PAD_BTN_OFFSET_SENSOR_G)
				{
					put_sensor(sensor.m_offset - CELL_PAD_BTN_OFFSET_SENSOR_X, std::min<u16>(sensor.m_value, 1023));
				}
			}

			// The pressure byte of each digital button, from its value (RPCS3 gives 0..255)
			const auto pressure_index = [](u32 offset, u32 key) -> int
			{
				if (offset == CELL_PAD_BTN_OFFSET_DIGITAL1)
				{
					switch (key)
					{
					case CELL_PAD_CTRL_UP: return 14;
					case CELL_PAD_CTRL_RIGHT: return 15;
					case CELL_PAD_CTRL_DOWN: return 16;
					case CELL_PAD_CTRL_LEFT: return 17;
					default: return -1;
					}
				}

				switch (key)
				{
				case CELL_PAD_CTRL_L2: return 18;
				case CELL_PAD_CTRL_R2: return 19;
				case CELL_PAD_CTRL_L1: return 20;
				case CELL_PAD_CTRL_R1: return 21;
				case CELL_PAD_CTRL_TRIANGLE: return 22;
				case CELL_PAD_CTRL_CIRCLE: return 23;
				case CELL_PAD_CTRL_CROSS: return 24;
				case CELL_PAD_CTRL_SQUARE: return 25;
				default: return -1;
				}
			};

			for (const auto& button : pad->m_buttons)
			{
				if (button.m_offset != CELL_PAD_BTN_OFFSET_DIGITAL1 && button.m_offset != CELL_PAD_BTN_OFFSET_DIGITAL2)
				{
					continue;
				}

				if (button.m_pressed)
				{
					(button.m_offset == CELL_PAD_BTN_OFFSET_DIGITAL1 ? digital1 : digital2) |= button.m_outKeyCode;

					if (const int index = pressure_index(button.m_offset, button.m_outKeyCode); index >= 0)
					{
						r[index] = static_cast<u8>(std::min<u16>(button.m_value, 255));
					}
				}
			}

			for (const auto& stick : pad->m_sticks)
			{
				const u8 value = static_cast<u8>(std::min<u16>(stick.m_value, 255));

				switch (stick.m_offset)
				{
				case CELL_PAD_BTN_OFFSET_ANALOG_LEFT_X: r[6] = value; break;
				case CELL_PAD_BTN_OFFSET_ANALOG_LEFT_Y: r[7] = value; break;
				case CELL_PAD_BTN_OFFSET_ANALOG_RIGHT_X: r[8] = value; break;
				case CELL_PAD_BTN_OFFSET_ANALOG_RIGHT_Y: r[9] = value; break;
				default: break;
				}
			}

			// The bits of bytes 2 and 3 are the cellPad digital words' (select, L3, R3, start, up, right, down,
			// left; L2, R2, L1, R1, triangle, circle, cross, square), byte 4 bit 0 the PS button
			r[2] = digital1 & 0xff;
			r[3] = digital2 & 0xff;
			r[4] = (digital1 & CELL_PAD_CTRL_PS) ? 1 : 0;
			return r;
		}

		std::vector<u8> feature_report(u8 id, u16 length) const
		{
			std::vector<u8> r(length, 0);

			if (r.empty())
			{
				return r;
			}

			r[0] = id;

			switch (id)
			{
			case 0x01:
			{
				// PROOF OF CONCEPT: what a DualShock 3 answers starts 01 04 00 0b 0c (bytes 3..4: the kind ps2_emu
				// tests); the bytes after those are not known to the model and read as 0. A host's own DualShock 3
				// cannot be asked: on Windows its driver answers feature report 0xf2 with the input report.
				const u8 head[]{0x01, 0x04, 0x00, 0x0b, 0x0c};
				std::memcpy(r.data(), head, std::min<usz>(sizeof(head), r.size()));
				break;
			}
			case 0xf2:
			{
				// The pad's own Bluetooth device address at bytes 4..9, most significant byte first (f2 ff ff 00,
				// then the address; Linux's hid-sony, sony_check_add). PROOF OF CONCEPT: every pad has its own; the
				// model's is made up.
				const u8 head[]{0xf2, 0xff, 0xff, 0x00, 0x00, 0x19, 0xc1, 0x00, 0x00, static_cast<u8>(player + 1)};
				std::memcpy(r.data(), head, std::min<usz>(sizeof(head), r.size()));
				break;
			}
			case 0xf5:
			{
				// The address of the host the pad pairs with over Bluetooth (bytes 2..7): none set yet
				r[0] = 0x01;
				break;
			}
			default:
			{
				lv1_ds3.notice("DualShock 3: feature report 0x%02x read (%u bytes), answered with zeroes", id, length);
				break;
			}
			}

			return r;
		}

		// The HID class requests (HID 1.11 7.2): GET_REPORT, SET_REPORT, SET_IDLE
		result other_request(const std::array<u8, 8>& setup, std::vector<u8>& data) override
		{
			const u8 request_type = setup[0];
			const u8 request = setup[1];
			const u8 report_type = setup[3];
			const u8 report_id = setup[2];
			const u16 length = setup[6] | setup[7] << 8;

			if (request_type == 0xa1 && request == 0x01)
			{
				// After pairing, ps2_emu reads the pad with GET_REPORT of report 1 of type 2 (Output), 48 bytes.
				// PROOF OF CONCEPT: what a DualShock 3 answers to that is not known to the model; it answers with its
				// current input report, as for type 1 (the earlier proof of concept did the same and the buttons
				// reached the games).
				if (report_type == 1 || (report_type == 2 && report_id == 0x01))
				{
					data = pad_report();
					data.resize(std::min<usz>(data.size(), length));
				}
				else if (report_type == 3)
				{
					data = feature_report(report_id, length);

					// Reading feature report 0xf2 puts a wired pad in its operational mode, in which it sends its
					// input reports (Linux's hid-sony, sixaxis_set_operational_usb); feature report 0xf4 42 03 does
					// that over Bluetooth (sixaxis_set_operational_bt).
					if (report_id == 0xf2)
					{
						reporting = true;
					}
				}
				else
				{
					return result::stall;
				}

				lv1_ds3.trace("DualShock 3: GET_REPORT type %u id 0x%02x (%u bytes)", report_type, report_id, length);
				return result::ack;
			}

			if (request_type == 0x21 && request == 0x09)
			{
				std::string bytes;

				for (usz i = 0; i < data.size() && i < 16; i++)
					fmt::append(bytes, " %02x", data[i]);

				lv1_ds3.trace("DualShock 3: SET_REPORT type %u id 0x%02x:%s", report_type, report_id, bytes);

				// The data of ps2_emu's SET_REPORT leaves the report id out (0xf4 below)
				if (report_type == 2 && report_id == 0x01)
				{
					std::vector<u8> report{0x01};
					report.insert(report.end(), data.begin(), data.end());
					output_report(report);
				}

				// Feature report 0xf4 (42 0c 00 00 from ps2_emu) is the Bluetooth link's; on the cable the pad
				// reports once 0xf2 has been read (above)

				return result::ack;
			}

			if (request_type == 0x21 && request == 0x0a)
			{
				// SET_IDLE
				return result::ack;
			}

			return lv1_usb_device::other_request(setup, data);
		}

		result transfer(u8 endpoint, std::vector<u8>& data, u32 max) override
		{
			if (endpoint == 0x81)
			{
				if (!reporting)
				{
					return result::nak;
				}

				data = pad_report();
				data.resize(std::min<usz>(data.size(), max));

				return result::ack;
			}

			if (endpoint == 0x02)
			{
				output_report(data);
				return result::ack;
			}

			return result::stall;
		}
	};
}

std::shared_ptr<lv1_usb_device> lv1_usb_make_dualshock3(u32 player)
{
	return std::make_shared<dualshock3>(player);
}
