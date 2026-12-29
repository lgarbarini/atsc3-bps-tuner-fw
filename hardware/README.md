# BPSTuner Hardware

KiCad 10 schematics, 4-layer PCB layout, manufacturing Gerbers, and 3D-printed
enclosure files for BPSTuner.

## Contents

- `BPSTuner.kicad_pro`, `BPSTuner.kicad_pcb`, `BPSTuner.kicad_sch`,
  `MCU_RP2350.kicad_sch`, `rf.kicad_sch`, `adc.kicad_sch` — Fab2 (rev 0.2)
  KiCad 10 design sources (custom RP2350A, Si2141 tuner, AD9283 ADC, shared
  24 MHz TCXO + CDCV304 clock buffer, 16 MB QSPI flash, 8 MB QSPI PSRAM,
  5 V / 50 Ω 1 PPS output, and switchable 50 Ω / Hi-Z 1 PPS input).
- `TV.kicad_sym`, `TV.pretty/`, `sym-lib-table`, `fp-lib-table` — local
  project libraries for the Si2141 and edge-mount SMA footprint.
- `BPSTuner.step` — exported 3D STEP model of the Fab2 board.
- `Fab2/BPSTuner-Fab2.zip` — Gerber and drill archive for Fab2 (rev 0.2).
- `Fab1/BPSTuner-Fab1.zip` — Gerber and drill archive for the earlier
  Raspberry Pi Pico 2 prototype (rev 0.1), kept for reference.
- `Mech/` — FreeCAD enclosure source (`enclosure.FCStd`) and printable STL
  meshes (`enclosure-AssemblyBody.stl`, `enclosure-AssemblyBottom.stl`,
  `enclosure-AssemblyLid.stl`).

## Assembly & Library Notes

- **Common clock:** `Y1`, `C15`, and `C16` are DNP — the Si2141 `XTAL_I` input
  is driven from the shared 24 MHz TCXO (`Y3`) via the `CDCV304` clock buffer
  (`U9`).
- **Optional parts:** `J5` (barrel jack) is DNP for USB-C powered builds.
  `J4` (Wuerth 36503305 30×30 mm two-piece RF shield) is optional.
- **Tuner sourcing:** Turnkey PCB assemblers generally do not stock the
  Skyworks Si2141; plan to source it separately (e.g. DigiKey) and solder or
  reflow it after assembly.
- **KiCad libraries:** Uses KiCad 10 standard libraries plus the bundled local
  `TV` library. A handful of footprints (`RP2350:*`) originate from Raspberry
  Pi's official RP2350 KiCad reference design and are embedded directly in the
  schematic and PCB files so the project opens without extra setup.
- **First bring-up:** Because the RP2350 runs off a 24 MHz clock rather than
  12 MHz, flash the first firmware (and optional `usb-bringup` OTP config for
  USB BOOTSEL) over SWD — see the root [README](../README.md).

## License

The hardware and mechanical design files in this directory are licensed under
the **CERN Open Hardware Licence Version 2 - Strongly Reciprocal (CERN-OHL-S
v2)**. See [LICENSE](LICENSE).
