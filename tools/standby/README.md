# TB710FU Modern Standby investigation

Experimental, opt-in diagnostics for one SM8650 bring-up configuration.
Nothing here is built into the OS image, installed by default, or used by
the bootloader. This work stops before enabling cluster idle or DRIPS.

## What was observed

The names V1 and V2 below identify local test builds, not upstream releases.
Both disabled the cluster and platform idle states in the ACPI hierarchy.
V1 allowed per-core power collapse on all six cores. V2 limited UID 1
(MPIDR 0x300) to WFI and retained per-core collapse on the other five.
These tables differ from the current upstream DSDT.

| Measurement | Observation | Interpretation |
| --- | --- | --- |
| V1, WPA CPU Idle, trace seconds [30, 130) | 4,512,361 actual state-2 entries on logical CPU 1, versus 29,323 on CPU 0 | Inspect the rate of entries as well as idle time. An entry does not identify the wake source. |
| V2, battery SleepStudy | 34,120 to 32,397 mWh over 3,935.33 s, about 1.58 W. Software low-power time was zero. | One session. There was no controlled A/B energy comparison. |
| V3 RPMh reader, separate sample pair | Across 673.99 s, counts and accumulated ticks stayed at zero for aosd, cxsd and ddr. | This includes awake time. A static counter can also mean that firmware does not maintain it. |
| GIC snapshots | UID 1 GICR_WAKER read 0x6 through the EFI exit callback and 0x2 in Windows. | These are point samples. No causal link to the platform drain has been established. |

The local V2 table also prevented cores from enabling deeper parent states.
Resolving the single-core symptom would still leave that constraint in place.
See the [upstream idle-state comments](../../bootloader/mu-silicium/overlay/Platforms/Lenovo/tb710fuPkg/AcpiTables/DSDT.dsl)
and [PEP bring-up notes](../../docs/pep-port-research.md).

## Offline review

Run these commands in this directory with Python 3. No Windows host or
kernel driver is needed for the synthetic tests.

```sh
python3 -m unittest -v test_decode
python3 decode_snapshots.py Before.bin After.bin
```

The second command requires the 816-byte V6-A captures. Omit After.bin
to inspect one capture. Never feed the older 128-byte V3 records to this
decoder. Missing records and invalid deltas are reported separately from
zero. Durations stay in firmware ticks.

## Scope of the experimental reader

The V6-A reader retains the three RPMh records and looks for the APSS
candidate in global SMEM item 631. It checks the partition bounds, reads
the record twice and rechecks the directory. APPS RSC DRV2 snapshots
cover the solver configuration and seven TCS banks. Only stable, enabled
sleep and wake slots expose address/data fields. The reader never follows
the addresses from those fields. No arbitrary address input is supported.

These reads occur before and after sleep, while Windows is awake. They
cannot determine which commands ran during sleep. A missing item, an
unsupported controller or an unmaintained counter needs separate treatment.
A useful follow-up would compare matched suspend/resume events, APSS and
RPMh deltas on the same boot before changing any power votes.

### Reproducing the lab build

The collector and driver deliberately require the local V2 DSDT (6,531 bytes,
SHA-256 5ca85c6644f7626cd1cf8c19f4f6b7c544d3180202e1727401bf58681fc2442b).
Expect a refusal on a stock or differently built image. Do not remove the
guard. No firmware, binaries, traces, WDK files or signing keys are included.

For an offline build on Linux or WSL, set WDK_ROOT to the existing SDK and
ARM64 WDK 10.0.26100.0 directory containing Include and Lib. Use Clang and
lld-link with ARM64 support, then run the following command.

```sh
python3 build_wsl.py
```

The output archive in out/ contains an unsigned driver. The optional
collector requires an elevated Windows PowerShell session on an already
test-configured lab tablet. It uses the existing local test certificate
to sign a temporary copy and starts a demand-only service for each sample.
It does not change boot or trust settings. Hardware reads can still cause
a system fault. Save work before testing. After extracting the archive,
run `./Collect-V6A.ps1` in PowerShell and follow its prompts. The service
is unloaded before manual sleep. Use `-SnapshotOnly` for one capture or
`-Cleanup` after an interrupted run. Inspect the resulting local report
for usernames, paths and system details before sharing.

The ARM64 driver was built with LLVM 21.1.8. The initial Windows collector
hit a PowerShell parser error before loading the driver. This revision moves
conditionals out of hashtables and adds an in-memory decoder check. The
revised collector, APSS access and RSC reads still need hardware validation.

## Layout references

- [Board memory map](../../bootloader/mu-silicium/overlay/Platforms/Lenovo/tb710fuPkg/Library/MemoryMapLib/MemoryMapLib.c) and [battery SMEM transport](../../drivers/tb710batt/tb710batt.c)
- [Board GPU RSC access](../../drivers/tb710gpu/src/hw.c) and [SM8650 device tree](https://github.com/torvalds/linux/blob/master/arch/arm64/boot/dts/qcom/sm8650.dtsi)
- Linux Qualcomm [SMEM](https://github.com/torvalds/linux/blob/master/drivers/soc/qcom/smem.c), [sleep statistics](https://github.com/torvalds/linux/blob/master/drivers/soc/qcom/qcom_stats.c) and [RPMh RSC](https://github.com/torvalds/linux/blob/master/drivers/soc/qcom/rpmh-rsc.c)

MIT licensed. Based on the V3 diagnostic, copyright (c) 2026 TB710FU V3 diagnostic contributors.
