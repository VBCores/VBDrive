# Temperature protection verification — 2026-10-15

The filenames below identify the original test runs. The raw logs and captures were not retained in this archive.

Implementation: OpenSpec `add-temperature-protection`, VBDrive and libvoltbro working trees.
Physical target selected by the user: VBDrive 03, ST-Link `066DFF544983555067233335`,
UID `0061004C 36305007 20363355`, Cyphal node 3, gear 10, VCP `/dev/cu.usbmodem11403`.
The official STLinkUpgrade check reported V2J45M31 up to date.

## Functional verification

- Fifteen host checks passed; commands and return codes are in `host-tests.json`.
- New app type 0x44AAAC05 reset old app settings to defaults; common identity/rates stayed readable. Old calibration was rejected and ON denied before fresh calibration.
- Configured gear=10, kt=0.75; ran all ten calibration stages to FINISH. Newly stored calibration type is 0x89ABCDF0.
- Serial and Cyphal threshold reads/writes/persistence, defaults, invalid final pair rejection at SAVE/APPLY and atomic CAN rejection passed.
- Artificial thresholds at measured temperature verified actual OFF/MOE=0, hysteresis after increasing max, CAUTION/status 1, ADVISORY/status 0, NOMINAL/status 0, and no automatic enable for deliberately OFF.
- A bounded POLY move with 0.3 A user limit was stopped by protection. Recovery enabled neutral voltage with the previous target cleared. IEEE negative zero was accepted as zero when inspecting the target.
- CONFIG coexisted with cooling; explicit OFF cancelled restoration. All cases are recorded in `protection-hil.json`.
- With the bridge OFF, isolated ADC snapshots exercised MCU hot/cold/invalid and NTC zero/full-scale endpoints. Injected values are software tests, not physical sensor heating. DMA was restored by MCU restart, avoiding resumption in the middle of an ADC scan.
- Injecting invalid stator input during replacement calibration returned `CALIBRATE ERROR: thermal protection`, no FINISH, is_on=0 and MOE=0. After restart, the previously saved calibration loaded successfully. See `sensor-hil.json`.

## Timing

EthernetCAN host `period_ns=0`; USB NCM `tx_timer_usecs=0` verified on the VM.
Each mode used ten seconds of nominal 1000 commands/s, simultaneous State, 0.3 A
user current limit, changing small targets, position PID 4/1/0.12 and velocity PI 0.5/1.
Sender/VM intervals are recorded separately from MCU handler/arrival profiling.
All modes retained approximately 40,000 FOC updates/s. No control/reference/integral
rate or mathematics was deliberately changed.

| Mode | Ordinary Release FOC Hz | Received State / 10 s | Lightweight accepted / sent | Rejected |
| --- | ---: | ---: | ---: | ---: |
| direct | 40001.00 | 10000 | 9855 / 10000 | 0 |
| filter | 39999.28 | 9999 | 9970 / 10000 | 0 |
| poly | 39999.36 | 8192 | 7958 / 10000 | 0 |
| ramp | 39997.82 | 9999 | 9961 / 10000 | 0 |

The ordinary image has no diagnostic counters or interval histograms. Lightweight
counters provide acceptance totals; detailed profiling adds measurable foreground
cost and is reported separately. These runs do not establish lossless 1 kHz
handling in every mode. Changing POLY goals remain a throughput limit. Host sender
pauses reached approximately 10–20 ms; delivered timing was not uniformly 1 ms.

| Profiled mode | Handler count | Mean handler gap ms | p98 upper bound ms | Max ms | Temperature service p98 upper bound ms | Temperature service max ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| direct | 8833 | 1.1322 | 1.3 | 61.474 | 1.4 | 2.373 |
| filter | 7109 | 1.4069 | 1.6 | 23.374 | 1.6 | 3.452 |
| poly | 5785 | 1.7291 | 1.9 | 13.126 | 1.9 | 3.024 |
| ramp | 7646 | 1.3083 | 1.4 | 16.175 | 1.5 | 2.199 |

Detailed profile results include actual MCU arrivals in `timing-ThermalProfile.json`;
long handler gaps cannot all be attributed to the MCU, since arrivals have long
gaps as well. The p98≤1.5 ms / max≤5 ms target is not universally qualified here.
The foreground temperature schedule is nominal, with measured stretches under
load; the largest measured service interval in these instrumented runs was
approximately 3.45 ms. Calibration waits checked at most every 10 ms in host tests,
and hardware injection confirmed abort and bridge shutdown.

A temporary counter reference build replaced just periodic thermal servicing with
ADC temperature conversion, retaining the same control code, config/calibration
layout and enable guards. This isolates tracker cost; it is not a previous release.
Its POLY result was 8243 accepted / 10000 and 8373 State / 10 s, against 7958 accepted
and 7975 State with full tracking in the lightweight counter run. These single
runs show finite foreground cost and an existing POLY planning bottleneck; they
are not evidence of an exact regression percentage. Ordinary Release itself
received 8192 POLY State / 10 s. Reference image use ended after this comparison.

## Build and memory

| Image | Flash bytes / 118784 | RAM bytes / 32768 |
| --- | ---: | ---: |
| Release | 115104 | 29640 |
| Debug | 116744 | 31080 |
| FOC+Cyphal profile | 118160 | 30936 |
| Counters | 115048 | 30064 |

Release profile/counter symbols were checked absent. No subscriptions were added.
Shared configuration-address tests cover 0, 0x40 and 0x3000 and preservation of
neighboring bytes; ordinary app/boot builds use address 0.

## Separate issue observed

A test sent `servo_cmd: 5 0.12232079580426217`. The unmodified newlib `strtof`
path requested heap memory (`__s2b` → `_Balloc` → `_calloc_r` → `_malloc_r` → `_sbrk`)
after allocation lock, and the firmware stopped in the heap guard with PRIMASK=1.
CFSR/HFSR were zero. MOE was cleared through SWD before diagnosis/restart.
The Serial numeric parser is unchanged by this feature. Repeating with a six-digit
decimal target worked. This separate parser/fatal-shutdown issue remains unresolved.

## Final state

See `final.json` and `03-final-release-flash.log` for verified ordinary Release,
new-type calibrated operation and final is_on=0/MOE=0. Temporary gains/generator
settings/current limits/thermal thresholds are removed. Gear=10 and kt=0.75 are
retained, with original default Servo settings and max_i=NaN. Thermal thresholds
are 363.15/333.15 K. No automatic config migration was implemented.

Final validation: OpenSpec reports 27/27 tasks complete; all eight specs/change items passed strict validation.
