# X99Z-V500 firmware profiles

All three defconfigs build the same platform initialization and the same EDK II
DEBUG payload. Select one defconfig with the normal coreboot build system.

| Defconfig under `configs/` | Entry before SPD | Commands |
| --- | --- | --- |
| `config.x99z_v500.native` | Automatic, no UART window | No diagnostic monitor |
| `config.x99z_v500.lab` | Wait at the early menu | Staged boot, DDR inspection, cached SPD, row tests and soft PPR |
| `config.x99z_v500.timed` | Wait up to one second for a UART request | Staged boot, cached SPD, training plans and trace monitor |

```sh
make KBUILD_DEFCONFIG=configs/config.x99z_v500.native defconfig
make
```

This changes the active configuration. Use separate `obj` and `DOTCONFIG`
paths when keeping multiple builds. A complete image also needs the qualified
descriptor, GbE and management engine regions.

## Integration boundaries

* The mainboard owns DIMM wiring, pre-SPD qualification, GPIO and the UART
  entry policy. The northbridge owns memory training, the address map, ECC,
  CBMEM and the transition to PostCAR.
* `X99Z_V500_EARLY_DIAG_MENU` selects `HASWELL_EP_DIAGNOSTICS`. The latter
  links the stage controller and training instrumentation into romstage.
  The menu runs from CAR so it can observe training before DRAM is usable.
  EDK II and the common CBFS and CBMEM libraries need no station protocol.
* `HASWELL_EP_SPPR_LAB` enables preview. Its independent children
  `HASWELL_EP_SPPR_DRY_RUN` and `HASWELL_EP_SPPR_NATIVE` select simulation
  and live soft repair respectively. The early menu permits `spd-cached`
  with either or both children disabled.
* `X99Z_V500_PAUSE_BEFORE_POSTCAR` requires direct menu entry. It steps
  through memory, ECC and CBMEM once, then waits for `continue`. It never
  initiates a row test or repair. A failed stage stays blocked.

For the timed build send `!DRS:diag` followed by LF during the window.
A valid trace or training plan instead requests the separate monitor after
the initialization attempt. The monitor provides the framed SPD service.
The early menu only reads the inventory already collected during this boot.
See [early diagnostics](v500-early-diagnostic.md) for phase requirements.

The native boot path targets CPUID 306F2 and trains both reads and writes
on dual-rank x4 DDR4 ECC RDIMMs and single-rank x8 non-ECC DDR4 UDIMMs.
The board uses slot 0 on CH1 and CH3. Higher UDIMM rates require an
explicit request in the lab menu and compatible CPU and SPD limits.
When the PCU accepts a different ratio, romstage resets the board once.
Wellsburg GEN_PMCON_2 bit 7 records the pending clock change across PLTRST#.
The next initialization recomputes the ratio from SPD and consumes the marker.
A second mismatch stops training. A matching ratio requires no reset.
In Lab the menu reopens before SPD. Issue the next command explicitly.
