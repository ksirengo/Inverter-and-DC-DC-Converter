# launchpad-power-control

Power converter firmware for TI C2000 LaunchPads (C2000Ware DriverLib).
One code base. Board, power stage and control mode are chosen at build time:

| Board (`BOARD=`) | Hardware |
|---|---|
| `f28379d` (default) | LAUNCHXL-F28379D with your own power stage and sensing |
| `f280049c` | LAUNCHXL-F280049C + BOOSTXL-DRV8323RS (two of its three half bridges) |

| Build | Power stage | `MODE=open` (default) | `MODE=closed` |
|---|---|---|---|
| `APP=buck` (default) | Synchronous buck (one half bridge) | duty = Vref / Vin | Cascaded PI: output voltage → inductor current, Vin feed-forward |
| `APP=inverter` | Single-phase full bridge, LC filter | Unipolar SPWM, DC-link feed-forward | PR voltage loop + inner P current loop (active damping), C·dv/dt feed-forward |

The inverter can also run **three boards in parallel on one AC bus** with
conventional droop, s-droop (fixed k) or s-droop with online, SOC-scheduled k,
selected at run time. See [Parallel inverters with droop](#parallel-inverters-with-droop).

The control code is separated from the hardware layer, so the code that
runs on the MCU is also unit-tested and simulated in closed loop on a PC
for both boards and both modes (`make test`, also run by CI).

> **Safety.** This firmware drives power switches. Wrong sensor scaling or
> gains can destroy hardware or hurt people. Review `src/config.h` against
> your hardware, start with a current-limited bench supply, and read
> [Bring-up](#bring-up) first. Provided as is, without warranty (see LICENSE).

## How it works

```
 ePWM leg A (up-down, 20 kHz) ──SOCA @ counter zero──► ADC conversions
                                                          │ end of conversion
                                                          ▼
                                                ADCA INT1 → control_isr()   (every PWM period)
                                                  board_read()   counts → volts / amps, driver fault
                                                  app_step()     state machine + control law
                                                  board_apply()  duty → CMPA (shadow, loads at next zero)
                                                                 pwm_on → trip-zone release / force
```

* **Sampling** at the counter valley, the middle of the low-side on-time,
  away from switching edges. In continuous conduction this gives the
  average inductor current directly. It is also where the DRV8323's
  low-side shunt amplifiers are valid.
* **Timing:** new duties take effect at the next counter zero, i.e. one
  PWM period of delay. The simulation models this delay.
* **Gate enable** goes through the ePWM trip zone: a one-shot trip forces
  both outputs of every leg low. The firmware boots with the outputs
  tripped, and they are only released when the application is running.
* **State machine:** `IDLE → RUN` on `enable` once the input-voltage checks
  pass. Over-current, over-voltage, input UV/OV and a gate-driver fault
  latch `FAULT` and turn the switches off. Clearing `enable` returns to
  `IDLE` (the fault code stays visible until the next start).
* **Soft start:** the buck reference ramps from the present output voltage,
  so a pre-biased output is not discharged. The inverter amplitude ramps up
  from 0.

### Buck control

```
open loop :  duty = vref / vin
closed    :  vref ─ramp─►(+)─► PI_v ─iref─►(+)─► PI_i ─vL─► duty = (vout + vL) / vin
                         ▲−                ▲−
                        vout               iL
```
With the Vin feed-forward, the inner loop controls the inductor voltage, so
its gains depend only on L: `Kp_i = 2π·f_ci·L`. The outer loop sees about
1/(sC), so `Kp_v = 2π·f_cv·C`. Both are computed from `BUCK_L_H`,
`BUCK_C_F` and the bandwidths in `config.h`. The current PI's limits follow
the real duty range, so anti-windup acts at the true actuator limit.

Open loop has no damping: with no load the LC filter rings at each
reference step (the simulation checks it stays bounded). Use a resistive
load for open-loop tests.

### Inverter control

```
dA = 0.5 + m/2,  dB = 0.5 − m/2,  m = v_inv / Vdc        (unipolar, 2·fsw ripple)

open loop :  v_inv = vref
closed    :  iref  = PR(vref − vC) + C·dvref/dt,  limited to ±INV_I_REF_MAX_A
             v_inv = vC + Kp_i·(iref − iL)
```
The PR resonant term is discretized with Tustin, prewarped at the output
frequency. Its resonant gain `Kr` sets the steady-state loop gain at
50/60 Hz. In closed loop the current reference clamp also acts as a current
limit: in simulation an output short is held at the clamp level instead of
tripping.

## Parallel inverters with droop

### Bench

```
 board 1  bridge--1 mH--+--vC1--0.15 Ω--2.2 mH--+
                        10 µF                   |
 board 2  bridge--1 mH--+--vC2--0.20 Ω--2.7 mH--+-- PCC --+-- 10 Ω         (always)
                        10 µF                   |         +-- 6.8 Ω        (step 1)
 board 3  bridge--1 mH--+--vC3--0.25 Ω--3.3 mH--+         +-- 6.8 Ω        (step 2)
                        10 µF                             +-- 8.2 Ω + 47 mH (always)
```

* Three LAUNCHXL-F280049C + BOOSTXL-DRV8323RS boards. **Each board needs its
  own isolated (floating) 42 V supply.** With unipolar SPWM the common-mode
  voltage of each bridge switches at f_sw. If the boards shared a DC supply,
  paralleling their AC outputs would close a path for high-frequency
  common-mode current through the AC wiring, with only the filter inductor to
  limit it. Don't tie any DC-side 0 V to the AC side or to another board. The
  USB/XDS110 debug connections must not create that link either; use USB
  isolators or a laptop on battery.
* Each board keeps its own 1 mH / 10 µF filter and vC sensing on J7.63. The
  coupling inductors (2.2 / 2.7 / 3.3 mH, about 0.12–0.18 pu at 50 W) connect
  each capacitor to the common PCC. Their resistance (DCR + wiring) is
  0.15–0.25 Ω. They are deliberately unequal so the test shows that P sharing
  does not depend on line impedance, while Q sharing does.
* The loads are power resistors rated ≥ 50 W, switched by hand or by relay.
  The values give about 20 / 50 / 80 % of the 150 W fleet rating.
* **The P/Q meter needs vC and iL only.** The output current is estimated
  as i_o = i_L − C·dv_C/dt from the fundamental (SOGI). No extra sensor is needed.
  A ±20 % error in C shifts Q by about 0.2 var and leaves P unchanged.

### Build one image per board

```bash
make BOARD=f280049c APP=inverter MODE=closed UNIT=1 C2000WARE=... CG_TOOL_ROOT=...
make BOARD=f280049c APP=inverter MODE=closed UNIT=2 ...
make BOARD=f280049c APP=inverter MODE=closed UNIT=3 ...
```

`UNIT` selects the board's s-droop shape point s = 0.55 / 0.74 / 0.75 and its
emulated battery energy 35 / 52.5 / 70 Wh (`DROOP_S_TABLE`,
`DROOP_E_WH_TABLE` in `config.h`). Everything else is shared.

### Control

| `g_cmd.droop_mode` | P–f (all with Q–V droop E = E_n − nQ, 5 % at 25 var) |
|---|---|
| 0 | Off: fixed 50 Hz, the original firmware. **Never use it with boards in parallel.** |
| 1 | Conventional: f = f_n − mP, m = 0.2 Hz / 50 W |
| 2 | s-droop: f = f_n − m Pn p + k Pn p(p − s)(p − 1), fixed k = γ m / max(s, 1 − s), γ = 0.6 |
| 3 | s-droop, online k: k = γ(1 − ρ) m / max(s, 1 − s), γ = γ_max tanh((T_E − T_ref)/ΔT) tanh((s − p)/Δp), T_E = E [SOC − SOC_min]⁺ / Pn |

* Every PWM period, SOGIs on vC and iL give α/β signals. From these the board
  computes P = ½(v_α i_α + v_β i_β) and Q = ½(v_β i_α − v_α i_β), then
  low-pass filters them (τ = 30 ms). Q > 0 means inductive.
* At 1 kHz (`DROOP_DECIM`) the droop law updates the frequency of the phase
  accumulator and the amplitude target (`g_cmd.ref` is the no-load peak E_n).
  The PR resonance, the SOGIs and the C·dv/dt feed-forward are retuned to
  that frequency.
* **Synchronized start.** With droop on, `enable` checks the voltage the
  SOGI sees on vC. If it is above `DROOP_SYNC_MIN_FRAC` × E_n, another board
  is already holding the bus, so this board starts at the measured phase and
  amplitude instead of ramping from zero. In simulation that gives a 1.5 A
  start-up peak. Without it, starting board 2 drives 8.5 A and trips board 1
  on over-voltage.
* **Emulated battery.** SOC = SOC0 − ∫P dt / (η E) runs on every board. Load
  a value with `g_inv.soc_set = 0.5` (it resets itself to −1). To see SOC
  effects within minutes instead of hours, lower `g_droop_cfg.e_rated_wh`.
  Online k uses T_E = E (SOC − SOC_min) / Pn.
* Every `droop_cfg_t` field can be changed live in `g_droop_cfg` (s, γ, m, n,
  E, …). Invalid values make online k fall back to k = 0, which is
  conventional droop.

| Variable | Meaning |
|---|---|
| `g_cmd.droop_mode` | 0–3, as above. Can be changed while running. |
| `g_status.p_w`, `q_var` | Filtered output P [W], Q [var] (estimated i_o) |
| `g_status.f_hz`, `k`, `soc` | Frequency command, s-droop gain [Hz/W], emulated SOC |
| `g_droop_cfg` | This board's droop settings |
| `g_inv.synced` | 1 if the last start locked onto a live bus |

### Test procedure

1. Run each board on its own first (`MODE=closed`, `droop_mode = 0`) with
   10 Ω, following [Bring-up](#bring-up). Check `g_status.p_w` against
   V²/R (28.8 W at 24 V peak) and check that `q_var` is close to 0. This
   validates `ISENSE_SIGN` and the vC/iL scaling. P must be positive when the
   board delivers power.
2. With the board still alone, set `droop_mode = 1`. The frequency should
   settle at 50 − 0.004·P Hz and the amplitude at E_n − 0.048·Q V.
3. Wire all three boards to the PCC, with every board's `droop_mode` already
   set to the same value (1, 2 or 3) **before** enabling. Enable board 1
   (black start), then board 2, then board 3. Each later board must report
   `g_inv.synced = 1`.
4. Step the load (10 Ω → +6.8 Ω → +6.8 Ω). Log `g_status.p_w` / `f_hz` from
   each board and compare with the table below. Disable in reverse order.

### Expected results (three-board simulation of this firmware)

`test/sim_parallel.c` runs three instances of the real controller
(`inv_ctx_t`). Each has its own LC filter, coupling inductor and one-period
PWM delay, and all feed the shared load. The simulation is compared with the
Python EMT model (`sdroop_3ibr_python/single_phase_3inv_droop`,
`python run_comparison.py bench`):

| Stage (load) | Conventional P1/P2/P3 [W] | s-droop, fixed k | s-droop, online k | f [Hz] conv / fixed / online |
|---|---|---|---|---|
| 10 Ω + RL | 11.66 / 11.66 / 11.66 | 11.25 / 11.86 / 11.87 | 10.42 / 12.17 / 12.40 | 49.953 / 49.967 / 49.958 |
| + 6.8 Ω | 24.44 / 24.44 / 24.44 | 23.51 / 24.89 / 24.95 | 23.61 / 24.78 / 24.94 | 49.902 / 49.910 / 49.905 |
| + 6.8 Ω | 36.58 / 36.57 / 36.56 | 35.35 / 37.09 / 37.14 | 36.55 / 36.55 / 36.56 | 49.854 / 49.851 / 49.854 |

* The firmware and the Python model agree to within 0.26 W per board and
  1 mHz.
* The on-board P estimate is within 0.06 W of the true output power.
* Peak inductor current is ≤ 3.5 A, against the 8 A clamp and 10 A OCP.
* The s-droop effect is 1–3 % of Pn (0.5–1.8 W), so calibrate P (step 1)
  before comparing modes. To make the difference larger, raise
  `g_droop_cfg.gamma` or spread the s values further apart.

`python test/run_tests.py --plot` writes `test/out/parallel/parallel.png`.

### Not verified yet (hardware only)

* **ISR time.** The SOGIs, P/Q and droop law add roughly 100 floating-point
  operations per period, plus `tanf`/`tanhf` once per millisecond. Check that
  `g_overruns` stays 0.
* The TI compiler build. The host tests use clang/gcc, and
  `tools/check_firmware_syntax.sh` doesn't cover `app_inverter.c` or `droop.c`.
* The synchronized start assumes vC follows the bus through the coupling
  inductor while the bridge is off, i.e. |v_bus| < Vdc, so the body diodes
  stay off.

## Hardware: LAUNCHXL-F280049C + BOOSTXL-DRV8323RS

Full pin table, how the EVM headers line up with the LaunchPad, and sources:
[`docs/pinmap_f280049c_drv8323rs.md`](docs/pinmap_f280049c_drv8323rs.md).
Wiring diagram: [`docs/connection_map_f280049c_drv8323rs.pdf`](docs/connection_map_f280049c_drv8323rs.pdf).

Plug the EVM onto **BoosterPack site 1** (J1–J4) after the reworks below.

| Signal | LaunchPad | F280049C | Use |
|---|---|---|---|
| INHA / INLA | J4.40 / J4.39 | GPIO10 / 11, EPWM6A/B | Leg A (buck switch node = OUTA) |
| INHB / INLB | J4.38 / J4.37 | GPIO8 / 9, EPWM5A/B | Leg B (inverter only; load between OUTA and OUTB) |
| INHC / INLC | J4.36 / J4.35 | GPIO4 / 5 | Held low: phase C off |
| SCLK / SDI / SDO | J1.7 / J2.15 / J2.14 | SPI-A GPIO56 / 16 / 17 | DRV8323RS configuration |
| nSCS | J2.12 | GPIO23 | Chip select (also LED4, flickers) |
| CAL | J2.11 | GPIO59 | Current-amplifier offset calibration at start |
| ENABLE | **J1.9** (rework) | GPIO37 | Gate driver on |
| nFAULT | J1.8 | ADCINC4 | Sampled each cycle, low = fault |
| ISENA | J3.28 | ADCINC0 | CH1: inductor current (phase A shunt) |
| VSENVM | **J3.29** (rework) | ADCINA9 | CH2: Vin / DC link |
| your Vout / vC sensing | J7.63 (site 2) | ADCINA6 | CH0: buck output / inverter capacitor voltage |
| LED LD5 | – | GPIO34 | Blinks: 0.5 Hz idle, 2 Hz run, 5 Hz fault |

### Required rework

The EVM was laid out for other LaunchPads. On the F280049C two of its
signals land on the wrong pins:

1. **VSENVM:** EVM J3 pin 3 lands on LaunchPad J1.2, a PGA ground, not an
   ADC input. Isolate EVM J3.3 from J1.2 and EVM J3.18 from J3.29, then wire
   **EVM J3.3 → LaunchPad J3.29 (ADCINA9)**.
2. **ENABLE:** EVM J3 pin 9 lands on LaunchPad J1.5, which is not connected.
   Wire **EVM J3.9 → LaunchPad J1.9 (GPIO37)**.

Use a stacking header with the affected pins removed or bent out, rather
than cutting traces. Without rework 2 the driver never wakes up and the
firmware reports a driver fault (bit 0x10).

### What the firmware does with the DRV8323RS

At boot it raises ENABLE, writes 6x PWM mode, the current-amplifier gain
(`DRV_CSA_GAIN`) and bidirectional sensing (VREF/2 bias), clears faults and
reads the registers back. If the read-back does not match, the gate-driver
fault stays set and the converter will not start. Then it holds CAL high,
averages 2048 samples of ISENA for the zero-current offset, and only then
lets the application run (`board_read()` returns false until done).

In the background loop it reads the driver's fault registers into
`g_drv_fault1` / `g_drv_fault2` (the last non-zero values stay in
`g_drv_fault1_last` / `g_drv_fault2_last`) and clears latched driver faults
while the switches are off.

The EVM measures current with low-side shunts, so a reading is only valid
while the low-side FET conducts. The ADC samples at the counter valley, the
middle of that interval, and `DUTY_MAX` is 0.90 on this board so the
interval is never shorter than 5 µs.

The register bit fields and the SPI clock mode come from the DRV8323
datasheet, not from a test on hardware. Check `g_drv_config_ok` first. If
it is false, scope SCLK/SDI/SDO/nSCS; `SPI_PROT_POL0PHA1` in
`src/hal/drv8323.c` is the other mode to try.

### Values to confirm on your board

| `config.h` | Default | How to confirm |
|---|---|---|
| `DRV_SHUNT_OHM` | 0.007 | Shunts marked "R007"; check the EVM schematic |
| `DRV_CSA_GAIN` | 10 | Written over SPI; 5/10/20/40 V/V |
| `ISENSE_SIGN` | +1 | Open loop with a resistive load: `g_meas.i_l` must be positive when current flows out of OUTA into the load. If negative, set −1 |
| `SENSE_CH2_SCALE` | 20 (**placeholder**) | Apply a known supply, read the ADC pin voltage (or `g_meas.v_in`), set scale = Vsupply / Vpin |
| `SENSE_CH0_*` | buck 10, inverter 40 / 1.65 V | Your own divider or differential amplifier on J7.63 |

The board is rated 6–54 V. `config.h` caps every input over-voltage trip
at 54 V and uses a 42 V nominal DC link for the inverter on this board.

## Hardware: LAUNCHXL-F28379D (your own power stage)

| Signal | MCU pin | Use |
|---|---|---|
| EPWM1A / EPWM1B | GPIO0 / GPIO1 | Leg A high / low side, complementary with dead band |
| EPWM2A / EPWM2B | GPIO2 / GPIO3 | Leg B high / low side (inverter build only) |
| ADCINA2 | CH0 | Buck Vout / inverter capacitor voltage |
| ADCINA3 | CH1 | Inductor current |
| ADCINB2 | CH2 | Buck Vin / inverter DC link |
| GPIO31 | LED LD10 | Blinks: 0.5 Hz idle, 2 Hz run, 5 Hz fault |

Find the header pin for each signal in the LAUNCHXL-F28379D user's guide /
pin-out sheet. Add analog conditioning on the sense lines (dividers,
isolated amplifiers, RC anti-aliasing) to keep every ADC pin inside
0…VREFHI. The gate driver must hold its outputs off while its inputs are
low or floating (the MCU is in reset or unprogrammed). A wiring diagram
for a DRV8305EVM power stage is in
[`docs/connection_map_f28379d_drv8305.pdf`](docs/connection_map_f28379d_drv8305.pdf).

## Build

You need [Code Composer Studio](https://www.ti.com/tool/CCSTUDIO) (which
includes the C2000 compiler) and
[C2000Ware](https://www.ti.com/tool/C2000WARE) (also on GitHub as
[TexasInstruments/c2000ware-core-sdk](https://github.com/TexasInstruments/c2000ware-core-sdk)).

### Command line

```bash
make BOARD=f280049c APP=buck MODE=open C2000WARE=~/ti/C2000Ware_<version> CG_TOOL_ROOT=~/ti/ccs/tools/compiler/ti-cgt-c2000_<version>
```

```bash
make BOARD=f28379d APP=inverter MODE=closed MEM=ram C2000WARE=... CG_TOOL_ROOT=...
```

| Variable | Values | Default |
|---|---|---|
| `BOARD` | `f28379d`, `f280049c` | `f28379d` |
| `APP` | `buck`, `inverter` | `buck` |
| `MODE` | `open`, `closed` (both apps) | `open` |
| `MEM` | `flash`, `ram` | `flash` |

Output: `build/<board>_<app>_<mode>_<mem>/launchpad_power_<app>.out`.
`MEM=flash` runs standalone after reset. The ISR and control code are copied
to RAM at boot (`.TI.ramfunc`). `MEM=ram` is faster to iterate with under
the debugger.

### Code Composer Studio

1. *File → New → Project → C/C++ → Makefile Project with Existing Code*,
   select this folder, toolchain *none*.
2. In *Project → Properties → C/C++ Build*, set the build command to
   `make BOARD=f280049c APP=buck C2000WARE=... CG_TOOL_ROOT=${CG_TOOL_ROOT}`.
3. Create a target configuration for the LaunchPad's on-board probe:
   *XDS110 USB Debug Probe* + *TMS320F280049C*, or *XDS100v2* +
   *TMS320F28379D*.
4. Launch the target configuration, connect to the CPU (`C28xx_CPU1` on the
   F28379D), and load the `.out` file.

UniFlash can also program the flash build.

## Bring-up

1. **No power stage / no supply.** Flash the board. Check the PWM pins with
   a scope: with `g_cmd.enable = 0`, all outputs must stay low. Check the
   ADC readings in `g_meas` against known voltages; fix `SENSE_*` and
   `ADC_VREF_V` in `config.h` until they match.
   *DRV8323RS:* power the EVM from a current-limited supply (e.g. 12 V,
   0.2 A), no load. Check `g_drv_config_ok = 1`, `g_isense_offset_v` close
   to 1.65 V and `g_drv_fault1 = 0`. Calibrate `SENSE_CH2_SCALE` now.
2. **Dead band and polarity.** No load, low supply voltage, `enable = 1`.
   Scope the gate signals or the switch node; check complementary switching
   with `DEADBAND_NS` gaps.
3. **Low voltage, open loop** (`MODE=open`, the default), with a resistive
   load and a current-limited supply. Lower the protection thresholds. Check
   `ISENSE_SIGN` here.
4. **Closed loop** (`MODE=closed`), then nominal voltage and load steps.
   Watch `g_log_ref` and `g_log_meas` in CCS (*Tools → Graph → Single
   Time*, 400 samples, float).

**Debugger use:** the ePWM keeps running when the CPU halts
(`EPWM_EMULATION_FREE_RUN`). With the control loop stopped, the last duty
cycle stays applied. Don't halt or set breakpoints while the power stage is
energized. The Expressions window updates in real time without halting.

| Variable | Meaning |
|---|---|
| `g_cmd.enable` | 1 = run, 0 = stop / clear fault |
| `g_cmd.ref` | Buck output voltage [V], or inverter AC peak voltage [V] |
| `g_status.state` | 0 idle, 1 run, 2 fault |
| `g_status.fault` | Bits: 0x1 OCP, 0x2 OVP, 0x4 input UV, 0x8 input OV, 0x10 gate driver |
| `g_meas` | Latest Vout/vC, iL, Vin/Vdc, driver-fault flag |
| `g_overruns` | Number of times the ISR took longer than one PWM period |
| `g_log_div` | Log every Nth sample into `g_log_ref` / `g_log_meas` |
| `g_drv_*`, `g_isense_offset_v` | DRV8323RS only: see above |

## Configuration

Everything hardware-specific is in [`src/config.h`](src/config.h): PWM
frequency, dead band, duty limits, ADC reference and per-channel
scale/offset (per board), power-stage L and C, loop bandwidths and gains,
and protection thresholds. Set `BUCK_L_H` / `INV_L_H` to the inductance
**at operating current**. The simulated gain margins assume the real L and
C are within ±50 % of the configured values.

## Tests

```bash
make test
```

Without make (e.g. on Windows), use the same builds through Python. Any C
compiler works: `$CC`, cc, gcc or clang, or `pip install ziglang`:

```bash
python test/run_tests.py          # add --csv for waveforms, --plot for the parallel plot
```

Runs on any PC with gcc or clang (no TI tools). The simulation is built
four times: open and closed loop, for each board's configuration.

* **`test/test_ctrl.c`**: PI anti-windup, PR gain at f0 / 3·f0 and zero DC
  gain, ramp, phase accumulator, low-pass filter.
* **`test/sim.c`**: the real `app_buck.c` / `app_inverter.c` with an
  averaged LC plant (RK4), including the one-period PWM delay:
  * soft start, regulation, load and input steps
  * short circuit (OCP trip, or current limit in closed loop)
  * fault latching and restart, input under-voltage
  * gate-driver fault: trips, and no restart while it persists
  * robustness: L and C at 50 % and 150 % of design, at rated load and no
    load
* **`test/test_droop.c`**: SOGI, single-phase P/Q meter (including the
  capacitor-current correction and a C error), and the three droop laws
  against reference values from the Python model. Also checks that f(P)
  decreases monotonically for every board, law and SOC, and the fail-safe.
* **`test/sim_parallel.c`**: three boards in parallel, as in
  [Parallel inverters with droop](#parallel-inverters-with-droop), for each
  droop mode.

`make -C test csv` writes waveforms to `test/out/<build>/*.csv`.

`tools/check_firmware_syntax.sh <C2000Ware>` checks both hardware layers
against the real DriverLib headers using gcc (names, types, argument
counts). CI runs both. CI doesn't run the TI compiler, so build with CCS
before first use.

## Limitations / next steps

* **Protection is in software**, with up to one PWM period (50 µs) of
  latency. For real hardware, add a hardware trip: CMPSS comparators → ePWM
  X-BAR → trip zone. The DRV8323RS also has its own VDS and shunt
  overcurrent protection (OCP control register; left at its defaults).
* nFAULT is sampled by the ADC, once per PWM period. For a faster response,
  move it to GPIO35 (EVM J3.15 → LaunchPad J1.10) and route it to a trip
  zone through the input X-BAR.
* The simulation uses an averaged model: no switching ripple, dead-time
  distortion, ADC quantization or sensor noise. Expect to re-tune on
  hardware.
* The control law runs on the main CPU. The CLA is unused.

## Layout

```
src/
  config.h                         all build-time parameters
  main.c                           init, control ISR, debugger variables, data log
  hal/board.h                      hardware-layer interface
  hal/board_f28379d.c              F28379D: ePWM, ADC, GPIO, interrupts
  hal/board_f280049c_drv8323rs.c   F280049C + BOOSTXL-DRV8323RS
  hal/drv8323.c                    DRV8323RS SPI driver
  app/app_buck.c                   buck state machine, open loop / cascaded PI
  app/app_inverter.c               inverter state machine, SPWM / PR control, droop
  control/ctrl.c                   PI, PR, SOGI, ramp, phase accumulator, LPF (portable C)
  control/droop.c                  P/Q meter, conventional / s-droop / online-k laws
docs/                              pin map, connection diagrams
test/                              host unit tests and closed-loop simulation
tools/                             firmware syntax check against C2000Ware headers
```

## License

MIT, see [LICENSE](LICENSE). C2000Ware and DriverLib are TI's and are not
included here; they are used under TI's license.
