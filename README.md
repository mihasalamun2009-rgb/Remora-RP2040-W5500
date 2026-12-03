# Remora-RP2040-W5500

# install 

Download the latest firmware

https://github.com/scottalford75/Remora-RP2040-W5500/tree/main/firmware

Upload the remora-rp2040-2.0.0.uf2 file to your pico.

To configure the linuxcnc hal module and configs use the files here:

Hal Files (run halcompile on these)
https://github.com/scottalford75/Remora-RT1052-cpp/tree/main/LinuxCNC/components/Remora-eth

and the configs:
https://github.com/scottalford75/Remora-RP2040-W5500/tree/main/LinuxCNC/Configs/remora-rp2040


# Building

The build is pinned to Pico SDK 1.5.1 (see `pico_sdk_import.cmake`) and the Debug
build type, matching the released 1.0.1 / 2.0.0 firmware. Debug is the tested
configuration. An earlier SDK 2.3.1 / Release (`-O3`) build showed periodic packet
loss ("Ethernet ERROR: Resource temporarily unavailable"). One problem found in that
build: the cross-core flags in `thread/pruThread.h` were plain `bool`s and `-O3`
optimised their spin-waits away. They are now `std::atomic<bool>`, so the generated
code no longer depends on the optimisation level, but Release has not been re-tested
on hardware.

```
sudo apt install cmake gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib build-essential git python3
mkdir build && cd build
cmake .. -DPICO_SDK_FETCH_FROM_GIT=on -DCMAKE_BUILD_TYPE=Debug
make -j$(nproc)
```

The firmware is `build/remora.uf2`; a prebuilt copy with the Modbus VFD module is
`firmware/remora-rp2040-vfd.uf2`.

If you change the SDK version, delete the build directory first: the SDK path is
cached and an existing build keeps using the previously fetched SDK.

# Modbus VFD spindle

The `Modbus VFD` servo-thread module drives a spindle VFD over RS485 Modbus RTU
(function 06 write, 03 read, 8N1). It never blocks the servo thread: each 1 ms cycle
advances a small state machine (send, wait for the UART to finish, collect the reply
with a 50 ms timeout, check the CRC). The setpoint and run command are only written
when they change; otherwise the running frequency is polled.

## Tested setup

Tested on hardware with M3, M4, M5, S-words, rpm feedback and spindle at-speed.

- WIZnet W5500-EVB-Pico, LinuxCNC 2.9 with the remora-eth-3.0 HAL component
- MAX485 RS485 transceiver, connected through a level shifter (Pico 3.3 V, MAX485 5 V)
- HLTNC EV210 VFD, 9600 baud 8N1, Modbus address 1, max frequency 400 Hz

| Pico | Level shifter / MAX485 | Function |
|------|------------------------|----------|
| GP8  | DI | UART1 TX |
| GP9  | RO | UART1 RX |
| GP27 | DE and RE (tied together) | direction, high = transmit |

MAX485 A/B go to the VFD's RS485 A(+)/B(-) terminals. UART0 (GP0/GP1) stays the
debug console. Set the VFD to take its run command and frequency from RS485 with the
same baud rate and address (see the VFD manual).

## VFD registers

| Register | Access | Value |
|----------|--------|-------|
| 0x1000 | write (06) | frequency setpoint, 10000 = Max Freq: `abs(rpm) / 60 / MaxFreq * 10000` |
| 0x2000 | write (06) | command: 1 = forward, 2 = reverse, 6 = stop |
| 0x7000 | read (03)  | running frequency in 0.01 Hz: `rpm = value * 0.01 * 60` |

## Configuration

```
{
"Thread": "Servo",
"Type": "Modbus VFD",
	"Comment":	"Spindle",
	"TX Pin":	"GP8",
	"RX Pin":	"GP9",
	"DE Pin":	"GP27",
	"Baud":		9600,
	"Address":	1,
	"Max Freq":	400,
	"SP":		0,
	"PV":		0
}
```

All keys are optional and default to the values above. TX and RX must be UART1
pins (TX: GP4, GP8, GP20; RX: GP5, GP9, GP21); UART0 is the debug console.

- `setPoint[SP]`: commanded rpm, signed (+ forward, - reverse, 0 stop)
- `processVariable[PV]`: actual rpm, signed with the commanded direction
- `processVariable[PV+1]`: comms status, 1 = ok, 0 after 3 consecutive timeouts,
  CRC errors or exception replies. Setpoint and command are resent when the VFD
  answers again.

A complete example is `LinuxCNC/Configs/remora-rp2040/w5500-evb-pico-vfd-config.txt`.
If the Ethernet link to LinuxCNC is lost the firmware zeroes the setpoints, so the
VFD is sent a stop command.

## HAL

`LinuxCNC/Configs/remora-rp2040/remora-rp2040.hal` contains the spindle wiring:

- `spindle.0.speed-out` -> `remora.SP.0`, forced to 0 when `spindle.0.on` is false (`mux2`)
- `remora.PV.0` -> `spindle.0.speed-in`, divided by 60 (LinuxCNC expects rev/s there)
- `spindle.0.at-speed` = |actual| within 2 % or 30 rpm of |commanded| (`abs`, `near`)
  AND comms ok (`remora.PV.1 > 0.5`, `comp`)

`VARIABLES` in `configuration.h` stays 4, matching the remora-eth-3.0 component.

# Troubleshooting:

Ensure you can ping the remora ethernet, the ip shoud be 10.10.10.10

This command is useful to see the state of the port
`sudo ethtool eth0`

If you are using dupont wires the spi bus speed may be too high, you can change it here: https://github.com/scottalford75/Remora-RP2040-W5500/blob/main/port/ioLibrary_Driver/src/w5x00_spi.c#L141

`spi_init(SPI_PORT, 50000 * 1000);`








