# Unified UPS subsystem

All UPS types share `libpower::system::ups::{infra, physical, service}` and the
`UPS` signal handle. The previous subtype module paths have been removed.

- [Cargo features](#cargo-features)
- [Offline single-phase controller](#offline-single-phase-controller)
- [Online single-phase controller](#online-single-phase-controller)
- [Three-phase inverter and online UPS](#three-phase-inverter-and-online-ups)
- [Shared LFP charging and BMS policy](#shared-lfp-charging-and-bms-policy)

## Cargo features

| Specification axis | Features |
| --- | --- |
| Topology | `ups-offline`, `ups-line-interactive`, `ups-online` |
| Input phase | `ups-input-1ph`, `ups-input-3ph` |
| Output phase | `ups-output-1ph`, `ups-output-3ph`, `ups-output-dc` |
| Grid mode | `ups-grid-supplied`, `ups-off-grid`, `ups-grid-interactive` |

Features expose the corresponding `Topology`, `InputPhase`, `OutputPhase`, and
`GridMode` variants. They are additive capabilities, so multiple variants and
`--all-features` can coexist. A `Specification` explicitly identifies a
combination; enabling a feature does not invent a controller for it.

Implemented profiles:

| Controller | Required capabilities | Convenience feature |
| --- | --- | --- |
| `Controller` | offline, 1Φ input/output, off-grid | `ups-offline-1ph-1ph-off-grid` |
| `OnlineController` | online, 1Φ input/output, grid-supplied | `ups-online-1ph-1ph-grid-supplied` |
| `ThreePhaseController` (offline profile) | offline, 3Φ input/output, off-grid | `ups-offline-3ph-3ph-off-grid` |
| `ThreePhaseController` (online profile) | online, 3Φ input/output, grid-supplied | `ups-online-3ph-3ph-grid-supplied` |

Each controller is compiled only when all four of its capabilities are enabled.
All implemented profiles can coexist. They share the LFP charging service, configuration validation,
and physical interfaces without a separate subtype directory tree. Their
`SPECIFICATION` constants (or `specification()` for the three-phase profiles) identify the implementations;
`Specification::has_controller()` returns false for unimplemented combinations.
Other combinations expose specification types and shared interfaces only.

See the [single-phase online flow](#online-single-phase-controller) and
[three-phase flows](#three-phase-inverter-and-online-ups)
for reference mappings and hardware boundaries.

The default convenience feature `ups-offline-1ph-1ph-off-grid` enables these four
capabilities. Disable defaults when building a different capability set:

```sh
# Existing implementation, selected explicitly
cargo test --no-default-features --features ups-offline-1ph-1ph-off-grid
# Shared interfaces only
cargo test --no-default-features
# Alternative specification types; no controller implementation yet
cargo check --no-default-features --features ups-online,ups-input-3ph,ups-output-dc,ups-grid-interactive
```

The implementation's runtime `OperatingMode` controls legacy transfer timing;
it does not select a different UPS topology or phase configuration. Off-grid
here means isolated inverter operation without grid export; mains bypass and
charging remain available.

## Offline single-phase controller

This profile is offline, 1Φ → 1Φ, off-grid.

`Controller` is the executable, allocation-free `no_std` supervisor. The older
`infra::state_machine::StateMachine` service runner is retained for compatibility;
it does not drive the new controller. Applications should use `Controller`.

```rust
use libpower::system::ups::{Controller, MockHardware};
let mut controller = Controller::new();
let mut hardware = MockHardware::default();
hardware.inputs.switch_on = true;
for _ in 0..3000 {
    controller.poll(&mut hardware);
}
```

One `tick` / `poll` represents 100 microseconds (10 kHz). Never pass elapsed
milliseconds as a tick count. `Inputs` holds the sampled/averaged ADC values and
captured phase information; defaults describe a healthy battery with no mains and
the front switch off. Battery, load, and charger services run once per 100 ticks;
the front switch is sampled four times per 100 ticks. Startup and retry modulation
advance on alternate 100-tick boundaries. Counters saturate unless deliberately
used as a periodic blink counter.

`mains_period_ticks` is the full-cycle capture register CTR_T (200 at 50 Hz).
`mains_present` is the capture adapter's result after the MZ_CROSS timeout, rather
than a raw zero-cross pin. `mains_phase`, `inverter_phase`, and
`inverter_positive_half` replace the hardware synchronization registers.
`mains_sag_armed` represents the capture layer's F_M_DEL flag. The caller must
advance these values using coherent samples; a permanently invalid phase blocks
a synchronized transfer. ADC values are deliberately not converted to engineering
units without the board's calibration.

| Reference routine | Portable behavior |
| --- | --- |
| AX / MNS / INV1 / PWM_LOAD | Source selection, periodic service slots, switch-off bypass |
| SW_ON_OFF | Sixteen disagreeing switch samples, inverter latch reset |
| MAINSU / MNSLU / MNSHU / RCVRYU_1 | Voltage and frequency cut/recovery qualification, phase gates |
| MAINS_OLP / MAIN_OL1P | Qualified output sag, UPS mode only |
| RLY_M2I | Four-call pre-transfer delay, relay operation, 30/35/75/100-call settling |
| RLY_I2M | Synchronization gate or 512-call inactive delay, PWM off, relays at 14, completion at 32 |
| SOFTSTART / MODULATE | Modulation ramp, regulation, 128-sample output-collapse short-circuit latch |
| BATTERY / BATT_H / BATT_RH | Warning, fast/slow low cut, high cut and hysteretic recovery |
| LOAD / DELAY_FLT / FAULT | Weighted overload timer, 32768-tick retry, second-trip latch |
| Charging (replaced) | LFP CC/CV governed by BMS ChargePolicy, termination and restart hysteresis |
| FUSE_BLOWN / SR_FBINV | Charger inhibition, output-qualified recovery, switch-enabled temporary backup |
| OVERTEMP_PROTECTION / temperatureDependentFan | Warning hysteresis, fan control, latched PWM shutdown |

Important source distinctions:

- `SHORT_CKT`, `V_NO_LD`, and the solar-priority `RCVRYU` return immediately.
  They are not enabled here. Short-circuit shutdown in `MODULATE` **is** active.
- `MAINS_ILP` returns before its input-sag body. Its reachable output-sag calls
  are modeled; the unreachable input-sag logic is not enabled.
- Low-battery shutdown does not set F_L_BAT1 in this build, so a recovered battery
  alone does not restart a low-battery shutdown. Cycle the front switch or recover
  mains. High-battery shutdown has its own automatic recovery.
- The original lead-acid charging profile is removed. LFP charging uses the BMS
  charge policy instead of the assembly charging stages.

This is a supervisory port, not an instruction/cycle emulator. ADC acquisition,
RMS accumulation, sine-wave generation, PLL/capture, serial protocols, EEPROM,
RTC, calibration screens, and display pagination are hardware/service boundaries.
`Outputs` selects a primary status message; a display adapter can paginate it.
`Charger::update` runs once per charging service slot. PWM regulation uses bounded integer arithmetic rather
than emulating register overflow. Temperature shutdown explicitly dominates all
PWM commands even during source transfers. These choices should be reviewed
before connecting physical power hardware.

Implement `Hardware::sample` and `Hardware::apply` for a target, or use
`MockHardware`. An adapter must disable PWM **before** changing relay positions,
then apply the selected PWM mode. Both inverter relay coils are represented by
one command because the reference always operates them together.

Run integration scenarios with `cargo test --test ups_controller --test ups_lfp --test ups_config`. Run Criterion with
`cargo bench --bench ups`; it measures a complete 100-tick service frame in
mains/inverter modes, LFP CV termination, outage transfer including soft start,
and short-circuit shutdown. Transition benchmarks clone a prepared controller outside the measured
routine so every sample exercises the actual transition.

### Offline single-phase configuration

All operating thresholds, transfer/fault delays, regulation gains/steps, and
charging lookup tables are in `params/offline_1ph_1ph_off_grid.toml`. This bundled
profile is the single source of defaults used by `Controller::new()` and
`Charger::default()`. Edit it to change the compiled-in defaults, or load a complete
custom TOML profile at initialization:

```rust
use libpower::system::ups::{Config, Controller, DEFAULT_CONFIG_TOML};
let config = Config::from_toml(DEFAULT_CONFIG_TOML).unwrap();
let mut controller = Controller::with_config(config);
```

`Config::from_toml` rejects unknown/missing fields, zero delays, invalid hysteresis,
unordered lookup thresholds, and inconsistent duty limits. Profiles are immutable
after validation. `Charger::with_config(&config)` uses the same charging settings;
controller transfers and charger resets preserve those settings.

Parsing uses allocation during initialization; `tick`, `poll`, charging updates,
and resets do not parse TOML or allocate. For repeated standalone lookup calls,
use `config.charging().mains_duty_limit(decivolts)`; the convenience free function
loads the default profile on each call.

The 100 us tick, 100-slot firmware schedule, and mock sensor
sample defaults remain code structure/test data. Profile counters retain their
service-specific units (main-loop ticks or scheduled service samples), and phase
ranges use an inclusive lower and exclusive upper bound. Original numeric values
in the source-map notes above describe the bundled profile.

## Online single-phase controller

Enable `ups-online-1ph-1ph-grid-supplied` (or its four constituent capabilities).
The original offline feature remains the default; use `--no-default-features`
for an online-only build. `OnlineController` and `OnlineConfig` are exported from
`libpower::system::ups`. The online controller lives beside the offline controller
in `infra`, reusing the shared `service::battery_charging::Charger`.

```rust
use libpower::system::ups::{OnlineController, OnlineMockHardware};
let mut controller = OnlineController::new();
let mut hardware = OnlineMockHardware::default();
hardware.inputs.power_button_pressed = true;
for _ in 0..10_000 { controller.poll(&mut hardware); }
hardware.inputs.power_button_pressed = false;
for _ in 0..7_000 { controller.poll(&mut hardware); }
assert!(hardware.outputs.inverter_enabled);
```

### Reference and flow

The reference is the assembly selected by the updated 3 kVA / 96 V project file:
`Online_UPS_1Phase_3K96V_22_Modified.s`.
Source SHA-256: `606f02a470c978919bbd5cc0381977cb82399060026a3832da638d7c7cde6e6f`.
Other ratings and older revisions in the supplied directory are not combined
with this profile.

A tick is one 100 us main-loop acknowledgement. Services retain the 100-slot
schedule: buttons at 63; high battery at 65; fan at 67; output overvoltage at 60;
output undervoltage at 61; load at 4; low battery at 2; modulation at 0; mains
checks at odd slots above 12. LFP charging is added at slot 6.

| Source routine | Implemented behavior |
| --- | --- |
| `readFSwitchPress` | 100-sample press + 20-sample release toggles output; scroll lock uses the same qualification; reset uses 1000 + 20 |
| `RLY_M2I` / `SOFTSTART` | 4-tick pre-start, 400-tick settling, modulation starts at 8 and rises by 30 on alternate frame boundaries to 501 |
| `MAINSU` / `mainsFailCheck` / `RCVRYU` | Missing/present qualification, low/high cut and recovery hysteresis; qualified mains enables the external front end |
| `PWM_LOAD` | Inverter remains the output source on both mains and battery; switching off or a shutdown clears inverter PWM |
| `MODULATE` | Regulation around 515–516, bounded drive, output-collapse short-circuit latch |
| `BATTERY` / `BAT_RCVR1` | Low warning/cut; automatic restart after battery reaches 654 for 512 ticks |
| `BATT_H` | Slow/fast high-battery latches at 766/783; no automatic recovery because `BATT_RH` is not called |
| `LOAD` | Weighted overload/temperature accumulation, first-trip shutdown latch |
| `frequencyFiterIn` / `frequencyFiterOut` | Their active output over/undervoltage checks are retained; frequency capture/filtering is supplied by the hardware layer |
| `temperatureDependentFan` | ADC rises with heat, qualified on/off hysteresis, fan on for the low sensor-fault reading |

`RLY_I2M`, `SW_ON_OFF`, `SHORT_CKT`, and `V_NO_LD` return immediately. There is
no automatic bypass or no-load shutdown in this profile. The active short-circuit
path is `MODULATE`. Named fault paths latch except low-battery recovery; no
unreachable generic retry flow is invented. Power-off or a reset clears latches.

### Hardware boundary and deliberate adaptations

`OnlineInputs` contains sampled ADC values, buttons, and calibrated LFP charging
measurements. Waveform feedback and output monitor ADC values are separate,
matching the reference's different channels. `OnlineOutputs` carries independent
inverter enable/modulation, rectifier enable, charger duty, fan and warning flags.
It never exposes a bypass command. Mains failure changes front-end commands and
the reported source without stopping or restarting inverter PWM.

The reference only drives the external charger card's inhibit line; its internal
rectifier/PFC regulation is not present in the assembly. `rectifier_enabled` is
a logical front-end request, not a port of an unavailable PFC loop. The hardware
adapter owns gate sequencing, PWM sine generation, ADC/RMS conversion, zero-cross
capture, external-card signaling, serial protocol and display pagination.
`OnlineMockHardware` records output snapshots for integration tests.

The previously requested LFP-only policy replaces any external lead-acid charging
assumption. `poll_with_policy` / `tick_with_policy` accept the BMS `ChargePolicy`.
Charge permission is enforced every tick, independently of inverter output.
Discharge denial inhibits battery operation; qualified mains can still supply
the inverter. It recovers through startup when discharge permission or mains
returns. This checks permission and validity of the discharge limit; measured
battery overcurrent enforcement remains the BMS's responsibility.

All settings are in `params/online_1ph_1ph_grid_supplied.toml`. ADC values are for
the reference sensing scale. LFP volts/amps are separate calibrated inputs; the
bundled 30-series charging limits are simulation defaults, not conversions of
those ADC values. Configuration parsing/validation runs only at initialization.

The supervisor uses consecutive mains qualification rather than preserving the
reference's mismatched reset counters. It inhibits an unqualified front end
immediately instead of reproducing the power-up inhibit delay. Counter increments
saturate, warning outputs are logical flags (not LCD/buzzer animation), and reset
returns all mock outputs to their disabled state. High-battery and thermal faults
also inhibit the front end/charger explicitly. These are deliberate supervisory
interlocks, not instruction-level MCU emulation.

### Verification

```sh
cargo test --no-default-features --features ups-online-1ph-1ph-grid-supplied --test ups_online
cargo bench --no-default-features --features ups-online-1ph-1ph-grid-supplied --bench ups_online
cargo test --all-targets --all-features
```

Tests cover cold start, mains loss/recovery without output interruption, switch-off,
battery recovery, fault latches, both output-voltage checks, overload, fan/thermal
behavior, buttons, BMS permissions and TOML validation. Criterion measures a
service frame, mains loss, and output-collapse shutdown using fresh prepared
controller state for every sample.

## Three-phase inverter and online UPS

`ThreePhaseController` implements both 3Φ → 3Φ profiles in the shared UPS module:

- `ups-offline-3ph-3ph-off-grid`: isolated inverter with mains bypass/charging.
- `ups-online-3ph-3ph-grid-supplied`: inverter supplies the output continuously;
  grid faults disconnect the rectifier input without a bypass transfer.

The default feature remains the single-phase offline profile. Capabilities are
additive; all four implemented profiles can be compiled together. Profile factories
are gated by topology, input, output and grid mode. Unsupported combinations do
not claim an executable controller.

```rust,ignore
use libpower::system::ups::{ThreePhaseConfig, ThreePhaseController, ThreePhaseMockHardware};
let config = ThreePhaseConfig::online();
let policy = *config.charging(); // Or a live BMS ChargePolicy implementation.
let mut controller = ThreePhaseController::new(config);
let mut hardware = ThreePhaseMockHardware::default();
controller.run_tick(&mut hardware, &policy);
```

Use `offline_from_toml` / `online_from_toml` for custom settings. Configuration is
validated once; ticks allocate nothing and do not parse TOML. Default TOML files
are `params/offline_3ph_3ph_off_grid.toml` and
`params/online_3ph_3ph_grid_supplied.toml`. Analog limits remain in the reference
register domain. Battery voltage, charge current and discharge current passed to
`ChargePolicy` are separate physical-unit measurements. The included 112S LFP
limits are example pack settings, not a calibration of the source's ADC registers.

### Reference selection and mapping

Both supplied trees contain multiple ratings and revisions. These profiles use
the paired **5 kVA / 360 V, Control V1.03** sources selected in their project files.
Source SHA-256 fingerprints:

- Inverter: `ecca2211e657c00c5b036d6e26ff9bac6a5abd65381dd308a2057b9dcdb5d1b7`
- Online UPS: `613ffa113fb89767d58eb943785db8f76d691e1964780e1f4bcb2975c187778c`

Other power ratings are not silently treated as equivalent: for example, even
these two matching ratings use different RMS current scaling (9600 vs 4800
maximum-current registers), ramp limits and mains recovery qualification.

| Active reference routines | Shared implementation |
| --- | --- |
| `START`, `RESET_DELAY`, `SYSTEM_COMMAND` | Initialization frames, on/off/reset, pending-start cancellation, fault acknowledgement |
| `CHANGEOVER_MAINS_TO_INVERTER` | Transfer point, 12500-loop wait, zero modulation, soft start |
| `CHANGEOVER_INVERTER_TO_MAINS` (inverter only) | PWM off at loop 50, bypass after loop 4000 |
| `PWM_LOAD`, `VOUT_REGULATION`, `SOFTSTART`, `MODULATE_H` | 120-slot scheduler, common ramp then independent R/Y/B regulation with saturated drive limits |
| `Define_Vin_Max/Min`, input fault/recovery routines | Worst-phase high/low/missing qualification with separate hysteresis counters |
| `Define_Vout_Max/Min`, output status | Worst-phase high/low/short trips with phase identification |
| `Define_Iout_Max`, overload routines | Warning, six cumulative duration tiers, recovery clears all tier counters |
| `INVERTER_NO_LOAD_SHUTDOWN` | Optional timed shutdown using sum of all three phase currents |
| `BAT_VOLTAGE_STATUS`, online `BAT_VOLTAGE_CONTROL` | Battery warnings/trips; online low-battery recovery restarts through transfer delay |
| `TEMPERATURE_STATUS` | Falling-ADC warning, recovery and delayed thermal shutdown |
| `CHARGER_DC_BUS`, `CHARGER_ON` | Weighted bus-high shutdown each loop, qualified restart at charger service slot |
| Three phase tables | R/Y/B phase indices at 0/40/80 of a 120-sample cycle |

One `tick` represents one reference main/PWM-loop iteration. Do not reuse the
single-phase controller's 100 µs tick assumption. A frame is 120 ticks; the adapter
must supply the physical timer cadence. Service slots are regulation 119/59,
output voltage 20, output current 19, mains 18 (also 118 online), battery 17,
commands 16, online battery recovery 15, temperature 14, charger 4, startup 0.
Counters in TOML count calls to their corresponding service, except transfer and
weighted DC-bus protection, which count loop iterations. `phase_samples` describes
phase relationships; it is not a hardware PWM duty value.

### Flow and deliberate adaptations

Initialization inhibits power commands for 1000 frames. Offline operation selects
qualified mains or starts a delayed inverter transfer when the grid is bad and
the switch is on. Mains recovery runs the reverse transfer. Online operation
starts the inverter independently of mains health, and grid faults/recovery only
change the rectifier/charger path. The online reference's unused reverse-transfer
routine is not made into an automatic bypass feature.

Output, current, battery and thermal trips stop all three inverter legs. They
remain latched until an off command or reset; online battery-low is the exception
and qualifies its own recovery. No-load shutdown is optional. A held reset is
edge-triggered, and switch release cancels a pending start. The hardware adapter
provides decoded commands, not UART packet bytes or keypad scanning.

At cold boot, the port requires qualified healthy mains before closing a source
contactor. A qualified grid fault opens bypass immediately; it does not retain a
known bad grid through the transfer point. Transfer to mains preserves inverter
drive until the configured break point and never overlaps bypass and inverter.
Counters saturate instead of wrapping, and phase flags identify the current
extreme rather than accumulating stale bits. These are explicit adaptations of
the firmware supervisor, not claims of instruction-cycle emulation.

Charging is the shared **LFP CC/CV** service with live BMS limits and permissions;
legacy full-charge/float timing is omitted. BMS charging vetoes take effect on the
same tick. Invalid discharge limits, excessive measured discharge current or a
BMS discharge veto stop/inhibit the inverter conservatively, including online
operation. The mock `hardware_trip` input provides an immediate independent stop.
The rectifier input and charge-enable outputs are separate: bus-high protection
blocks charging without inventing a bypass transfer.

ADC acquisition, RMS math, current-offset calibration, PWM register programming,
interrupts, GPIO polarity, serial framing, display and persistent event logs are
hardware/application adapter responsibilities. The mock passes sampled registers
and records logical output commands. No phase-sequence detector, grid export,
PLL or regenerative control is claimed by these profiles.

### Validation

`tests/ups_three_phase.rs` covers both profiles, all three faulting phases,
startup and transfer delays, phase regulation, grid loss/recovery and hysteresis,
output short/high/low, overload warning/trip/recovery, thermal and no-load trips,
battery recovery/latching, switch/reset, hardware/BMS vetoes, charging and bus-high
restart, and malformed configuration. It runs independently with either feature.
`benches/ups_three_phase.rs` measures running frames and cold startup for each
compiled profile; configuration parsing is outside timed controller work.

```sh
cargo test --no-default-features --features ups-offline-3ph-3ph-off-grid
cargo test --no-default-features --features ups-online-3ph-3ph-grid-supplied
cargo bench --all-features --bench ups_three_phase
```

## Shared LFP charging and BMS policy

Charging supports only `ConstantCurrent -> ConstantVoltage -> Complete`. Complete
means zero PWM, with no float or maintenance charge. A sustained voltage drop
below the policy voltage minus `restart_drop` starts another CC/CV cycle.
Termination requires voltage near the target and current below
`termination_current` for `termination_samples` consecutive service samples.
Thermal derating or a BMS current limit below the termination threshold cannot
qualify completion. Timeout stops charging in `TimedOut` until reset/inhibition.

`ChargeInput::battery_voltage` / `Inputs::battery_voltage` are calibrated pack
volts and `charge_current` is positive amperes. The separate `battery_adc` remains
for the assembly-derived inverter protection checks; the adapter supplies both.
There is no NC/HC selector or charging-current jumper table.

For the offline single-phase controller, use `Controller::tick_with_policy(inputs, &bms)` or
`poll_with_policy(&mut hardware, &bms)` for a live implementation of
`system::bms::service::charge_policy::ChargePolicy`. The charger consumes
`charge_allowed`, `max_charge_voltage`, and `max_charge_current`. Permission is
checked on every supervisor tick; reduced limits immediately clear the old duty.
Invalid limits/measurements inhibit charging. Discharge handling differs by controller: the offline single-phase profile leaves
it to the BMS; online single-phase and three-phase behavior is described in their
sections above. Discharge permission is never repurposed as charge permission.

The single-phase controllers' `tick` / `poll` methods use the static TOML `ChargingSettings` implementation of
`ChargePolicy`, which allows charging. The bundled single-phase limits are example 30-series
LFP simulation profiles; the three-phase defaults use 112 series cells. In all cases, a live BMS supplies the actual pack limits. Three-phase `tick` / `run_tick`
accept an explicit policy, which may be the TOML settings or a live BMS. All LFP
termination, restart, ramp, timeout and duty settings remain in TOML. Removed
lead-acid fields are rejected by the strict parser.
