# HP 7901A / 13210A Hardware Disc Emulator (RP2350B)

A solid-state hardware disc drive emulator for **HP 2116C / 2100 minicomputers** equipped with DMA and the **HP 13210A Disc Drive Interface Kit**. Built around the **Raspberry Pi RP2350B** (48-GPIO variant - Waveshare CoreRP2350B) and a **100% JLCPCB Basic Parts** SMD interface board, it emulates a 2.45 MB **HP 7901A** removable cartridge disc drive using standard SIMH `.disc` images stored on a FAT32 MicroSD card.

## Repository Structure

```text
hp7901a-rp2350b-emulator/
├── README.md                                          # Project overview, pinouts & Git setup
├── .gitignore                                         # Build & KiCad backup ignore rules
├── hardware/
│   └── hp7901a_jlcpcb_basic.net                       # KiCad 8/9 S-expression netlist (100% JLCPCB Basic)
├── firmware/
│   ├── CMakeLists.txt                                 # Pico SDK (>= 2.0.0) build configuration
│   ├── hp7901a.pio                                    # RP2350B PIO0/PIO1/PIO2 state machines
│   ├── main.c                                         # Dual-core Cortex-M33 bus, DMA & cache loop
│   └── sd_storage.c                                   # Core 0 4-bit SDIO FatFs backend
├── images/
│   └── HP7901A.DSC                                    # 203-cylinder bootable bench test image (2.49 MB)
└── docs/
    ├── HP_7901A_13210A_RP2350B_Emulator_Summary.pdf   # Phase 1: Architecture & GPIO map
    ├── HP_7901A_Emulator_Phase2_BOM_and_Framing.pdf   # Phase 2: JLCPCB Basic BOM & NRZ bitstream spec
    ├── HP_7901A_Emulator_Phase3_Firmware_Summary.pdf  # Phase 3: PIO, DMA & dual-core firmware design
    ├── HP_7901A_Emulator_Phase4_Build_and_Boot.pdf    # Phase 4: Build guide, SDIO & 2116C boot loader
    └── HP_7901A_Emulator_Phase5_Test_and_LA_Guide.pdf # Phase 5: Test image anatomy & LA trigger setups
```
