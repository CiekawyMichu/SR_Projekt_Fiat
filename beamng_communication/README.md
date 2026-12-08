# Fiat 125p — BeamNG dashboard bridge

A small Python/Tkinter application. Reads BeamNG OutGauge UDP and sends the same classic CAN frames via a USB-CAN adapter, a plain serial connection, or both. The dashboard is a bench/simulator instrument cluster, not a road-vehicle control network.

## Quick start

Python 3.10+ with Tkinter. Windows Python from python.org normally includes Tkinter. On Linux, install your distribution's Tkinter package if missing.

```sh
python -m pip install -r requirements.txt
python main.py
```

The GUI and default frame preview also work without external dependencies. Serial needs pyserial, CAN needs python-can and the corresponding hardware driver, and loading custom DBC files needs cantools.

In BeamNG.drive, enable OutGauge in **Options > Other > Protocols** (location may differ by version). Set target IP `127.0.0.1`, port `4444` (or enter your existing configured port and stop/restart the listener). Choose 20 Hz or higher if configurable. The program listens on loopback only. Start driving. The optional OutGauge ID is accepted but ignored. If BeamNG runs on a different computer, change the bind address in `main.py` and configure the game to send to the receiving computer.

- **BeamNG live:** supported values come from the game; unavailable switches remain manually adjustable.
- **Manual test:** all six gauges and all individual non-derived lights are controllable. Left/right/hazards blink at 1.5 Hz. The common indicator is their OR. High/low/position lights are ORed for LightsOn.
- Both output connections are initially off; connect either or both. The preview works even without hardware. Output is nominally 20 Hz, including unchanged values. Live output pauses after 1 second without valid telemetry; the controller should implement an independent reception watchdog (e.g. 250 ms per expected CAN ID, or suitable for the chosen refresh rate) and choose its own safe gauge/lamp defaults. Closing the app or unplugging a link cannot guarantee a final OFF frame.
- The reset button clears all manual lamps and resets gauge inputs to 0 except fuel=50%, coolant=90 C, oil=90 C. It does not override live telemetry.

## Adapter settings

| Adapter/firmware | CAN driver | Channel example |
|---|---|---|
| Lawicel/SLCAN, CANable with SLCAN firmware | slcan | COM4 or /dev/ttyACM0; append @115200 if needed |
| Linux SocketCAN, e.g. candleLight | socketcan | can0 |
| PEAK PCAN-USB | pcan | PCAN_USBBUS1 |
| candleLight/gs_usb via userspace USB | gs_usb | 0 |
| In-process virtual bus (no hardware) | virtual | test |

Set the bus bitrate to match your microcontroller (default 500000 bit/s). For SocketCAN configure bitrate in the operating system first, e.g. `sudo ip link set can0 down`, `sudo ip link set can0 type can bitrate 500000`, `sudo ip link set can0 up`. The GUI bitrate field is ignored for SocketCAN and virtual. For gs_usb install `python -m pip install "python-can[gs-usb]"` and the necessary USB driver. Vendor-specific adapters may require a different backend and vendor driver. The backend field is editable. Serial defaults to COM3, 115200 baud, 8N1, ASCII; do not open the same COM port as both plain serial and SLCAN. Serial is for the controller's separate UART/USB CDC connection, not an SLCAN adapter. CAN requires matching bitrate, proper wiring, transceivers, bus termination (120 ohms at both ends), common reference, and an acknowledging node in normal CAN mode.

## Provisional message format

11-bit IDs, classic CAN, Intel/little-endian signals, no multiplexing, active-high lamp bits. No rolling counter or CRC beyond the CAN link's built-in CRC. Each frame sent nominally every 50 ms. Serial uses the exact same data as CAN, represented by ASCII lines `III#HEX\n` (three uppercase hex digits for ID, two per payload byte, LF delimiter). It is a custom format, not the SLCAN wire protocol. The microcontroller can decode the hex and feed the result into the same frame handler as its CAN peripheral. Validate ID, length and hex characters; ignore unknown IDs. If both outputs are connected to the same controller, it receives duplicate states; prefer one transport or deduplicate in firmware.

| ID (hex) | Decimal | DLC | Contents |
|---|---:|---:|---|
| 100 | 256 | 8 | Speed (uint16, 0.1 km/h), RPM (uint16, 1 rpm), Fuel (uint16, 0.1%), Throttle (uint16, 0.1%) |
| 101 | 257 | 4 | CoolantTemp, OilTemp (int16 each, 0.1 degC) |
| 102 | 258 | 4 | 25 lamp bits in a uint32, reserved bits 25–31 = 0 |

Example: 100 km/h, 3000 rpm, 50% fuel, 25% throttle; 90 C coolant, -10 C oil; left/common indicator, oil warning, choke on:

```
100#E803B80BF401FA00
101#84039CFF
102#45200000
```

Bit index (LSB=0 of byte 0) in frame 0x102:

| Bit | Signal | Live source |
|---:|---|---|
| 0 | LeftIndicator | OutGauge |
| 1 | RightIndicator | OutGauge |
| 2 | Indicator | Left OR Right |
| 3 | Hazards | Left AND Right (instantaneous flash, not hazard switch) |
| 4 | ParkingBrake | OutGauge |
| 5 | HighBeam | OutGauge |
| 6 | OilWarning | OutGauge |
| 7 | BatteryWarning | OutGauge |
| 8 | AC | Manual |
| 9 | SeatbeltWarning | Manual |
| 10 | LowBeam | Manual |
| 11 | FrontFog | Manual |
| 12 | RearFog | Manual |
| 13 | Choke | Manual (ssanie indicator, not throttle position) |
| 14 | PositionLights | Manual |
| 15 | LightsOn | LowBeam OR HighBeam OR PositionLights |
| 16 | LowFuel | Manual |
| 17 | BrakeFluidWarning | Manual |
| 18 | RearWindowHeater | Manual |
| 19 | CheckEngine | Manual |
| 20 | Reverse | OutGauge gear=0 |
| 21–24 | Spare1–Spare4 | Manual |

OutGauge supplies wheel/vehicle speed in m/s, engine speed in rpm, temperatures in C, and fuel/throttle normalized to 0–1. The bridge converts to physical values and clips them to the provisional DBC ranges; negative speed becomes magnitude. The lamp state uses the `showLights` mask, not `dashLights` (availability mask). The latter is displayed as a diagnostic if the car does not advertise a supported lamp. OutGauge does not report actual oil pressure (only the warning bit), A/C, seatbelt, low beams, fog lamps, choke, or a dedicated hazard switch. Both indicator signals are already blinking in live mode; no additional flashing is applied. Hazard inference is only true during simultaneous ON phases and cannot distinguish hazards from both indicators being on for another reason. Some vehicle implementations may not populate all documented signals. For real low beam/fog/hazard switch signals later, a custom BeamNG vehicle Lua UDP protocol can supplement OutGauge.

## Your DBC / CANdb++

Open `fiat125p.dbc` in CANdb++, edit message IDs, layouts, bit lengths, scales and ranges as needed, then save a new DBC. The GUI's **Load DBC** button reads the selected file with cantools, which encodes all its messages from the dashboard's physical state. Keep signal names exactly as supplied, or update `protocol.py` to implement a mapping. A subset of signals is allowed. Only ordinary standard-ID classic CAN frames of 1–8 bytes, nonmultiplexed, are supported. All messages are transmitted at the same nominal 20 Hz. If the DBC cannot represent the current value, the application displays an encoding error and pauses TX. Default DBC uses a built-in dependency-free encoder that matches the included layout; editing the DBC on disk alone does not alter the built-in encoder: explicitly Load DBC after every edit. Default DBC resets to the built-in layout. `python protocol.py` regenerates the original DBC, overwriting `fiat125p.dbc`, so save custom work under another filename.

## Tests

`python -m unittest -v` runs synthetic packet tests and expected byte tests. Optional cantools comparison runs when installed. The GUI was smoke-tested with synthetic UDP in a virtual X display, including manual mode and stale handling. The runtime used to create this project did not have pyserial/python-can/cantools and package installation was unavailable; physical hardware transmission and custom DBC loading/CANdb++ import were not verified. The adapter model and exact cluster variant were not supplied, so the CAN IDs, bit assignments, baud rates, lamp extras and ranges are provisional.

References: https://documentation.beamng.com/modding/protocols/ ; https://python-can.readthedocs.io/en/stable/interfaces.html
