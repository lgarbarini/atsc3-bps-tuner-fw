# atsc3-bps-tuner-fw

Firmware and hardware design files for BPSTuner, an RP2350A board that receives
the time broadcast by ATSC 3.0 (NextGen TV) stations and disciplines a 1 PPS
output to it.

A Si2141 tuner feeds an AD9283 ADC, which the RP2350 samples through PIO. The
firmware finds the A/321 bootstrap, decodes L1-Basic and L1-Detail from the
preamble, and steers a numerically controlled oscillator from the L1-Detail TAI
timestamps.

## Features

- Bootstrap detection and tracking on core 0, L1 decoding on core 1
- 8K, 16K and 32K preambles; L1 FEC modes 1 to 3; LDPC, BCH and CRC-32
- TAI time and Broadcast Stream ID (BSID)
- Hardware-timed 1 PPS output, with a PI loop and holdover
- External 1 PPS input for comparison against a reference (`AT+PPSDIFF`)
- AT command interface and log over USB
- Raw capture of data-PLP samples, with a host-side decoder
- Allan deviation and logging scripts

## Hardware

The firmware targets the BPSTuner "Fab2" board: RP2350A, Si2141, AD9283
(25 Msps), a shared 24 MHz TCXO and an optional APS6404L PSRAM. The KiCad 10
schematics, 4-layer PCB layout, Fab1/Fab2 Gerber archives, 3D STEP model, and
FreeCAD/STL enclosure are in [hardware/](hardware/).

| GPIO | Function |
|---|---|
| 0, 1 | I²C to the Si2141 (SDA, SCL) |
| 2, 3 | Si2141 GPIOs (inputs) |
| 4 | AD9283 PWRDWN (active high, driven low) |
| 5 | AD9283 ENCODE clock |
| 6–13 | AD9283 D0–D7 |
| 19 | PSRAM chip select (do not drive) |
| 24 | D3 LED, mirrors the PPS pulse |
| 25 | D2 LED, status |
| 26 | External 1 PPS input (J3) |
| 27 | J3 input buffer: low = 50 Ω, high = Hi-Z |
| 29 | 1 PPS output (J2) |

## Tuner firmware

The Si2141 needs a firmware patch that is **not included** here, because no
license to redistribute it was found. Supply your own copy as
`fw/dvb-tuner-si2141-a10-01.fw`. The build fails without it.

The version this was developed with is 1666 bytes and is available in
[OSMC's DVB firmware collection](https://github.com/osmc/dvb-firmware-osmc):

```sh
mkdir -p fw
curl -L -o fw/dvb-tuner-si2141-a10-01.fw \
  https://raw.githubusercontent.com/osmc/dvb-firmware-osmc/master/dvb-tuner-si2141-a10-01.fw
sha256sum fw/dvb-tuner-si2141-a10-01.fw
# 29cf0b0d20a3040f8e59b0ed548e9d3d54eda0b2d2869708f7bcee9d7cbf7e34
```

Other collections ship a different file under the same name, which has not been
tested.

## Build and flash

You need Rust, the Cortex-M33 target and an SWD debug probe.

```sh
git clone https://github.com/lgarbarini/atsc3-bps-tuner-fw
cd atsc3-bps-tuner-fw
rustup target add thumbv8m.main-none-eabihf
cargo install probe-rs-tools
./tools/flash_all.sh      # application and decoder tables
```

The LDPC and OFDM tables live in their own flash bank at `0x10100000`, so later
builds only need to rewrite the application:

```sh
./tools/flash_app.sh
cargo run --release --features bps-track,usb-cdc   # flash and show RTT logs
```

Without a probe, `./tools/flash_uf2.sh` writes a UF2 to a board in BOOTSEL mode
(needs `elf2uf2-rs` 2.2+ and `mtools`). This relies on the OTP step below.

| Cargo feature | Effect |
|---|---|
| `bps-track` | Tracking, L1 decode and 1 PPS |
| `usb-cdc` | USB serial port with AT commands |
| `psram-tables` | Copy tables to PSRAM and run LDPC from SRAM |
| `sysclk-300` | Overclock to 300 MHz, outside the RP2350 rating |

The flash scripts use `bps-track,usb-cdc` unless `FEATURES` is set.

### BOOTSEL with a 24 MHz crystal (permanent OTP write)

> **Warning:** `usb-bringup` writes one-time-programmable memory. It cannot be
> undone. Run it only on a board with a 24 MHz clock source.

The RP2350 bootloader assumes a 12 MHz crystal, so USB BOOTSEL does not
enumerate on this board until the OTP rows are set over SWD:

```sh
cargo run --release --bin usb-bringup
```

It logs the rows over RTT and waits 3 seconds before writing. Reset during the
countdown to cancel.

## Using it

The board appears as a USB serial port:

```sh
picocom /dev/ttyACM0 --baud 115200
```

| Command | Purpose |
|---|---|
| `ATI` | Version and serial number |
| `AT+TUNE=<ch>`, `AT+FREQ=<hz>`, `AT+CH?` | Tune by RF channel or frequency |
| `AT+TIME?`, `AT+BSID?`, `AT+STATUS?` | Time, station ID, receiver state |
| `AT+PS=<0-159>`, `AT+PS?` | Force or show the preamble structure |
| `AT+DELAY=<ns>` | Calibrate out path delay |
| `AT+PPSDIFF=<0/1>` | Report the external 1 PPS against the internal second |
| `AT+PPSHIZ=<0/1>` | External 1 PPS input impedance |
| `AT+PLP=<0/1>`, `AT+PLPCAP=<us>[,<words>]` | Log the PLP table, capture samples |
| `AT+FREERUN=<0/1>` | Stop steering, for oscillator measurements |
| `AT+LOG=<0-3>` | Log verbosity |
| `AT+STANDBY`, `AT+WAKE`, `AT+RST`, `AT+REBOOT`, `AT+DFU` | Power and reset |

The channel at boot is set by `DEFAULT_RF_CHANNEL` in `src/board.rs` (7).

## Host tools

- `tools/plp-host/`: capture (`plpcap.py`) and decode (`plpdec.py`) a data PLP.
  `airraw/` records wideband samples with an Airspy. Needs NumPy.
- `tools/ldpc-host`, `tools/fft-host`, `tools/l1d-parse-host`: run firmware DSP
  code on the host.

The repository's Cargo config targets the RP2350, so pass your host triple when
building any of the Rust tools, for example
`cargo build --release --target x86_64-unknown-linux-gnu`.
- `analysis/`: Allan deviation and clock plots from serial logs, run with
  [uv](https://docs.astral.sh/uv/). `log_pair.py` logs the receiver alongside a
  GPS receiver's NMEA output. Third-party reference curves are not included;
  pass your own with `--ref`.

## Limitations

- L1 FEC modes 4 to 7 (QAM) are not implemented.
- BPS data packets are decoded only on the host, not on the board.
- The fixed RF and ADC delay is not calibrated by default, so the 1 PPS has a
  constant offset from TAI until `AT+DELAY` is set.
- Timing accuracy depends on the station. Not every transmitter is locked to GPS.

## Related

[atsc3-bps-rs](https://github.com/lgarbarini/atsc3-bps-rs) is the SDR receiver
for desktop computers that preceded this firmware.

## Credits

- [gr-atsc3](https://github.com/drmpeg/gr-atsc3) by Ron Economos. Decoder
  tables and signal processing are derived from it.
- The Linux `si2157` driver, which the tuner initialization follows.
- [rp-hal](https://github.com/rp-rs/rp-hal), [defmt](https://github.com/knurling-rs/defmt)
  and [probe-rs](https://probe.rs).
- ATSC standards A/321 and A/322.
- Much of the DSP code was written with Anthropic's Claude.

## License

- Firmware and tools: GPL-3.0-or-later. See [LICENSE](LICENSE).
- Hardware and enclosure (`hardware/`): CERN-OHL-S v2. See
  [hardware/LICENSE](hardware/LICENSE).
- The Si2141 tuner firmware patch is not covered and is not distributed here.
