#pragma once

#include "util/types.hpp"

#include <array>
#include <functional>
#include <map>
#include <memory>
#include <vector>

// A USB device on a port of the model's buses (Universal Serial Bus Specification 2.0, chapter 9). The host
// controller models move the transactions; a device answers its standard requests here and its own ones in the
// derived class.
struct lv1_usb_device
{
	enum class result
	{
		ack,
		nak, // no data now (an interrupt endpoint with nothing to report)
		stall,
	};

	virtual ~lv1_usb_device() = default;

	// The address SET_ADDRESS gave it (0: the default address, 9.1.1.4) and the configuration chosen
	u8 address = 0;
	u8 configuration = 0;

	// A bus reset (7.1.7.5) puts the device in the Default state
	virtual void reset()
	{
		address = 0;
		configuration = 0;
	}

	// The device's speed on its port: full speed (12 Mb/s) unless it says otherwise
	virtual bool high_speed() const { return false; }

	// Whether the device has its own power (GET_STATUS, 9.4.5): bus-powered unless it says otherwise
	virtual bool self_powered() const { return false; }

	// Whether the device is plugged in now: one standing for a host device is there while the host's is
	virtual bool present() const { return true; }

	// The device a transaction to a function address reaches through this one: this device, or for a hub one
	// on its downstream ports
	virtual lv1_usb_device* find(u8 addr) { return address == addr ? this : nullptr; }

	// A control transfer to endpoint 0: setup is the 8-byte SETUP packet (9.3); data holds the data stage the
	// host sends (host to device) or receives what the device returns (device to host, at most wLength bytes)
	result control(const std::array<u8, 8>& setup, std::vector<u8>& data);

	// A transaction on another endpoint (bit 7 of endpoint: IN). For IN, data receives at most max bytes.
	virtual result transfer(u8 endpoint, std::vector<u8>& data, u32 max) = 0;

protected:
	// The device's descriptors: device (18 bytes), configuration (with its interfaces and endpoints), strings
	// by index (UTF-16LE text, index 0 the language list), and the class descriptors GET_DESCRIPTOR may ask for
	virtual const std::vector<u8>& device_descriptor() const = 0;
	virtual const std::vector<u8>& configuration_descriptor() const = 0;
	virtual std::vector<u8> string_descriptor(u8 index) const;
	virtual std::vector<u8> qualifier_descriptor() const { return {}; }
	virtual std::vector<u8> class_descriptor(u8 type, u8 index) const;

	// A request that is not a standard device request (9.4): class and vendor ones, and the standard ones to
	// an interface or an endpoint
	virtual result other_request(const std::array<u8, 8>& setup, std::vector<u8>& data);
};

// The USB host controllers of the PlayStation 3 south bridge, as the partition sees them through the
// register windows it maps with lv1_map_device_mmio_region: for each of the two controllers (bus 1,
// devices 1 and 2) an OHCI one and its EHCI companion (the Linux PS3 glue, drivers/usb/host/ohci-ps3.c and
// ehci-ps3.c, drives both as standard controllers with big-endian registers and descriptors).
struct lv1_usb_controller
{
	// The controller's device id on bus 1 (1 or 2)
	u32 id = 0;

	// APPROXIMATION (lv1.md, "Approximations"): the Sony registers at 0x800 to 0xfff of the OHCI window,
	// outside the OHCI ones. ps2_emu uses 0xff0 for a reset handshake (0x28a94: writes 1, 5, 0x40005, then
	// sets bits 16 to 18 and waits for bits 16 and 17 to read back set) and writes 3 to 0x80c and 0xb0000000
	// to 0x804 (0x28bb0..0x28bcc). What the hardware does with them is not public; the model keeps what was
	// written, by offset.
	std::map<u32, u32> sony;

	// OHCI 1.0a (Open Host Controller Interface Specification for USB, release 1.0a, chapter 7) operational
	// registers, with their values after a reset (7.1 to 7.3)
	struct ohci_registers
	{
		u32 control = 0; // HcControl, UsbReset
		u32 command_status = 0; // HcCommandStatus
		u32 interrupt_status = 0; // HcInterruptStatus
		u32 interrupt_enable = 0; // HcInterruptEnable / HcInterruptDisable
		u32 hcca = 0; // HcHCCA
		u32 period_current_ed = 0; // HcPeriodCurrentED
		u32 control_head_ed = 0; // HcControlHeadED
		u32 control_current_ed = 0; // HcControlCurrentED
		u32 bulk_head_ed = 0; // HcBulkHeadED
		u32 bulk_current_ed = 0; // HcBulkCurrentED
		u32 done_head = 0; // HcDoneHead
		u32 fm_interval = 0x2edf; // HcFmInterval, FrameInterval 11999
		u32 fm_number = 0; // HcFmNumber
		u32 frame_remaining_toggle = 0; // HcFmRemaining's FrameRemainingToggle
		u32 periodic_start = 0; // HcPeriodicStart
		u32 ls_threshold = 0x628; // HcLSThreshold
		u32 done_interrupt_delay = 7; // the frames left before the done queue is written back (7: none due)

		// HcRhDescriptorA (7.4.1). The number of downstream ports is 2: ps2_emu's driver handles
		// HcRhPortStatus[0] and [1] only (0x312c0, 0x31564..0x315dc) and prints PortSC0 and PortSC1 alone for
		// the EHCI companion (0x38564). APPROXIMATION (lv1.md, "Approximations"): the reset values of the other
		// fields (PSM, NPS, OCPM, NOCP, POTPGT) are not public; they start at 0, and ps2_emu sets NPS and
		// clears PSM (0x3823c..0x38264), so power switching and its delay play no part.
		u32 rh_descriptor_a = 2;
		u32 rh_descriptor_b = 0; // HcRhDescriptorB (7.4.2): no device non-removable, power per port mask 0
		u32 rh_port_status[2]{}; // HcRhPortStatus (7.4.4) status and change bits
	} ohci;

	// The devices on the root hub's two ports (null: nothing plugged in)
	std::array<std::shared_ptr<lv1_usb_device>, 2> ports{};

	// The control transfers in progress on the OHCI side, per function address: the SETUP packet and the data
	// stage gathered or still to send
	struct control_pipe
	{
		std::array<u8, 8> setup{};
		std::vector<u8> data;
		u32 position = 0;
		bool in = false;
		bool done = false;
	};

	std::map<u8, control_pipe> control_pipes;
	std::map<u8, control_pipe> ehci_control_pipes; // the same for the EHCI side

	// The timebase at which the controller ran its last frame
	u64 last_frame = 0;

	// EHCI 1.0 (Enhanced Host Controller Interface Specification for USB, revision 1.0, chapter 2) registers
	struct ehci_registers
	{
		u32 usbcmd = 0x80000; // USBCMD, Interrupt Threshold 8 micro-frames (2.3.1)
		u32 usbsts = 0x1000; // USBSTS, HCHalted (2.3.2)
		u32 usbintr = 0; // USBINTR
		u32 frindex = 0; // FRINDEX
		u32 ctrldssegment = 0; // CTRLDSSEGMENT
		u32 periodiclistbase = 0; // PERIODICLISTBASE
		u32 asynclistaddr = 0; // ASYNCLISTADDR
		u32 configflag = 0; // CONFIGFLAG
		u32 portsc[2]{0x2000, 0x2000}; // PORTSC, Port Owner (companion) set while CONFIGFLAG is 0 (2.3.9)
	} ehci;

	// The timebase at which the EHCI controller ran its last micro-frame
	u64 last_microframe = 0;

	// Reach the partition's memory behind a bus address the controller masters (null if nothing is mapped
	// there), and raise the OHCI and the EHCI interrupts
	std::function<u8*(u32 bus_addr, u32 size)> dma;
	std::function<void()> interrupt;
	std::function<void()> ehci_interrupt;
};

// Plug a device into a root port of a controller (at reset time: the port shows a connection)
void lv1_usb_attach(lv1_usb_controller& usb, u32 port, std::shared_ptr<lv1_usb_device> device);

// The emulated DualShock 3, wired over USB, playing the emulator's pad of the given player
std::shared_ptr<lv1_usb_device> lv1_usb_make_dualshock3(u32 player);

// The console's internal Bluetooth module (a USB HCI controller)
std::shared_ptr<lv1_usb_device> lv1_usb_make_bluetooth_module();

// The CECHA01's internal USB hub (a GL852) with the devices on its four downstream ports (null: nothing)
std::shared_ptr<lv1_usb_device> lv1_usb_make_gl852_hub(std::array<std::shared_ptr<lv1_usb_device>, 4> devices);

// A load or store of size bytes at offset offset of a controller's OHCI register window (the OHCI registers
// and the Sony ones after them). data holds the bytes in storage order.
void lv1_usb_ohci_access(lv1_usb_controller& usb, u32 offset, u8* data, u32 size, bool store);

// Run the frames an operational controller has due by the given timebase (at lv1_timebase_freq)
void lv1_usb_ohci_run(lv1_usb_controller& usb, u64 timebase);

// Whether the controller holds its OHCI interrupt line up: an enabled interrupt status bit while
// MasterInterruptEnable is set (OHCI 5.3)
bool lv1_usb_ohci_interrupt_level(const lv1_usb_controller& usb);

// Whether the controller holds its EHCI interrupt line up: an enabled USBSTS interrupt bit (EHCI 2.3.3)
bool lv1_usb_ehci_interrupt_level(const lv1_usb_controller& usb);

// A load or store at offset offset of a controller's EHCI register window
void lv1_usb_ehci_access(lv1_usb_controller& usb, u32 offset, u8* data, u32 size, bool store);

// Run the micro-frames a running EHCI controller has due by the given timebase
void lv1_usb_ehci_run(lv1_usb_controller& usb, u64 timebase);
