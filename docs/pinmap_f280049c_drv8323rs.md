# Pin map: BOOSTXL-DRV8323RS on LAUNCHXL-F280049C (BoosterPack site 1)

Sources:
- BOOSTXL-DRV8323Rx EVM User's Guide, SLVUB01C, Table 2 (J3), Table 3 (J4),
  Figures 4 and 5
- LAUNCHXL-F280049C pin-map card, SWAU114C

## How the numbering lines up

The EVM numbers each 2×10 header 1–20. Figures 4 and 5 of SLVUB01C show that
odd pins form the outer column and even pins the inner column. Matching the
power, ground, SPI and reset pins on both boards confirms the alignment:

| EVM header | Odd pin *n* | Even pin *n* |
|---|---|---|
| J3 | LaunchPad **J1** pin (n+1)/2 | LaunchPad **J3** pin 20 + n/2 |
| J4 | LaunchPad **J4** pin 41 − (n+1)/2 | LaunchPad **J2** pin 21 − n/2 |

Checks: EVM J3.1 3.3 V ↔ J1.1 +3.3 V · J3.4 GND ↔ J3.22 GND · J3.13 SCLK ↔
J1.7 SPI CLK · J4.2 GND ↔ J2.20 GND · J4.12 SDI ↔ J2.15 SPI MOSI · J4.14 SDO ↔
J2.14 SPI MISO · J4.10 (RST) ↔ J2.16 RESET.

## EVM J3 ↔ LaunchPad J1 / J3

| EVM pin | DRV8323RS signal | LaunchPad pin | F280049C resource | Status |
|---|---|---|---|---|
| 1 | 3.3 V | J1.1 | +3.3 V | ok |
| 2 | (no function) | J3.21 | +5 V | ok |
| 3 | **VSENVM** (supply voltage) | J1.2 | **PGA1/3/5_GND, not an ADC** | ✗ rework, see below |
| 4 | GND | J3.22 | GND | ok |
| 5 | (no function) | J1.3 | GPIO13 | unused |
| 6 | VSENA (phase A voltage) | J3.23 | ADCINA5 | ok |
| 7 | (no function) | J1.4 | GPIO40 | unused |
| 8 | VSENB | J3.24 | ADCINB0 | ok |
| 9 | **ENABLE** | J1.5 | **NC on this LaunchPad** | ✗ rework, see below |
| 10 | VSENC | J3.25 | ADCINC2 | ok |
| 11 | POT (optional) | J1.6 | ADCINB3 | unused |
| 12 | ISENC (phase C current) | J3.26 | ADCINB1 | ok |
| 13 | SCLK | J1.7 | GPIO56 / SPIA CLK | ok |
| 14 | ISENB | J3.27 | ADCINB2 | ok |
| 15 | nFAULT | J1.8 | ADCINC4 (analog pin) | read via ADC, or rework |
| 16 | ISENA (phase A current) | J3.28 | ADCINC0 | ok |
| 17 | (no function) | J1.9 | GPIO37 | free; used for the ENABLE fix |
| 18 | IDRIVE (RH variant only) | J3.29 | ADCINA9 | used for the VSENVM fix |
| 19 | (no function) | J1.10 | GPIO35 | free |
| 20 | VDS (RH variant only) | J3.30 | ADCINA1 | unused |

## EVM J4 ↔ LaunchPad J4 / J2

| EVM pin | DRV8323RS signal | LaunchPad pin | F280049C resource | Status |
|---|---|---|---|---|
| 1 | INHA | J4.40 | GPIO10 / **EPWM6A** | ok |
| 2 | GND | J2.20 | GND | ok |
| 3 | INLA | J4.39 | GPIO11 / **EPWM6B** | ok |
| 4 | HALLA | J2.19 | GPIO57 | unused |
| 5 | INHB | J4.38 | GPIO8 / **EPWM5A** | ok |
| 6 | HALLB | J2.18 | NC | unused |
| 7 | INLB | J4.37 | GPIO9 / **EPWM5B** | ok |
| 8 | (no function) | J2.17 | NC | — |
| 9 | INHC | J4.36 | GPIO4 / **EPWM3A** | phase C, held off |
| 10 | (no function) | J2.16 | XRSn | — |
| 11 | INLC | J4.35 | GPIO5 / **EPWM3B** | phase C, held off |
| 12 | SDI | J2.15 | GPIO16 / SPIA SIMO | ok |
| 13 | MODE (RH variant only) | J4.34 | GPIO58 | unused |
| 14 | SDO | J2.14 | GPIO17 / SPIA SOMI | ok |
| 15 | LED (fault LED) | J4.33 | GPIO30 | optional |
| 16 | HALLC | J2.13 | GPIO39 | unused |
| 17 | EVM ID (8320/8323) | J4.32 | GPIO18 | optional |
| 18 | **nSCS** (SPI chip select) | J2.12 | GPIO23 (also LaunchPad LED4) | ok, chip select driven by firmware |
| 19 | EVM ID (H/S variant) | J4.31 | GPIO25 | optional |
| 20 | CAL | J2.11 | GPIO59 | drive low |

## Required rework

1. **VSENVM (DC input / DC-link voltage).** On the F280049C, LaunchPad J1.2
   is a PGA ground pin, so the supply-voltage sense never reaches an ADC.
   Isolate EVM J3 pin 3 from LaunchPad J1.2, isolate EVM J3 pin 18 (IDRIVE,
   unused on the RS variant) from LaunchPad J3.29, then wire **EVM J3 pin 3
   → LaunchPad J3.29 (ADCINA9)**. This matches the TI E2E community rework
   note.
2. **ENABLE.** LaunchPad J1.5 is not connected, so the gate driver can
   never be enabled. Wire **EVM J3 pin 9 → LaunchPad J1.9 (GPIO37)**. The
   EVM's pin at that position (J3 pin 17) has no function.
3. **nFAULT (optional rework).** It lands on ADCINC4, an analog pin.
   Without rework the firmware can sample it with the ADC (high = OK, low =
   fault). For an interrupt or trip-zone input, wire EVM J3 pin 15 →
   LaunchPad J1.10 (GPIO35) and isolate it from J1.8.

To isolate a pin, use a stacking header with that pin removed or bent out,
rather than cutting traces on either board.

## Firmware assignment (proposed)

| Function | Resource |
|---|---|
| Leg A PWM (buck and inverter) | EPWM6A/B (GPIO10/11) |
| Leg B PWM (inverter) | EPWM5A/B (GPIO8/9), synced to EPWM6 |
| Leg C | EPWM3A/B (GPIO4/5), held low |
| Gate enable | GPIO37 (after rework 2) |
| Fault | ADCINC4 sampled each cycle, or GPIO35 (after rework 3) |
| SPI to DRV8323RS | SPIA: GPIO56 CLK, GPIO16 SIMO, GPIO17 SOMI, GPIO23 chip select |
| CH1 inductor current | ISENA → ADCINC0 |
| CH2 input / DC-link voltage | VSENVM → ADCINA9 (after rework 1) |
| CH0 output voltage | external divider / diff. amp → a site-2 ADC pin, e.g. J7.63 ADCINA6 |
| Spare | ISENB ADCINB2, VSENA/B ADCINA5/ADCINB0 |

## Not in SLVUB01C: still to confirm

- **Shunt value:** the board photo shows shunts marked "R007" (7 mΩ). Confirm
  on the EVM schematic.
- **Current-amplifier gain:** set over SPI on the DRV8323RS (DRV8323
  datasheet). The firmware will set it explicitly rather than rely on the
  default.
- **VSENVM / VSENx divider ratio:** needs the EVM schematic or a
  measurement (apply a known supply voltage and read the ADC pin).
- **Supply range:** 6–54 V per SLVUB01C. Set `INV_VDC_OV_V` below 54 V.
