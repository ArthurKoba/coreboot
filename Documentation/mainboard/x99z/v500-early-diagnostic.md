# X99Z-V500 early boot diagnostic menu

`CONFIG_X99Z_V500_EARLY_DIAG_MENU` is off by default. In the [timed build](v500-build-profiles.md), the
existing one-second **pre-memory** UART request window advertises
`EARLY DIAG READY: !DRS:diag followed by LF`. Send that complete token
followed by LF (CRLF is also accepted). With no token the normal boot
decision is unchanged. This choice is per boot: nothing is persisted in
CMOS or an EFI variable, and EFI cannot change a stage already executed.

For a timed bench test set `CONFIG_X99Z_V500_EARLY_DIAG_WINDOW_MS` from
1000 (default) to 10000 ms; a 5000 ms profile leaves time for an ordinary
UART transport without holding boot indefinitely. The opening line ends
in `window-ms=5000` for that profile. A complete token prints
`EARLY DIAG ENTRY: accepted source=uart` before the prompt. If no request
holds boot the firmware prints
`EARLY DIAG NORMAL: source=no-accepted-request next=SPD` and follows the
ordinary path. On `continue` or `exit` after the mandatory stages have
succeeded, `EARLY DIAG NORMAL: source=operator next=PostCAR` records the
handoff decision; the subsequent PostCAR banner still proves actual entry.
The direct-entry bench profile does not open this timed window.

For a focused transport investigation, enable the separate, default-off
`CONFIG_X99Z_V500_EARLY_DIAG_RX_TRACE` option. It adds exactly one
`EARLY DIAG RX result=... bytes=... lsr-errors=... prefix=.../5 diag-selector=...`
summary when the usual receive window ends. It counts previous reads
including discarded bytes and retains the union of observed receive error
bits, longest match of the fixed `!DRS:` prefix, and whether its `d`
selector was seen. It does not log byte values or lengthen the window.
`other-request` is a valid legacy debug or trace selection.
`uart-unavailable` or `timer-unavailable` bypasses capture; if UART is
unavailable the summary itself may not appear on that UART.

Report the summary from the same uninterrupted boot as `READY`, any
operator transmission and the first prompt. A positive `accepted`
separates parser acceptance from delivery of the later prompt. With
`timeout` and no observations, the firmware saw no receive bytes in its
window; an upstream TX acknowledgement alone is not proof of delivery.
A timeout with a completed prefix and `diag-selector=1` localizes the
remaining uncertainty to the suffix, line ending, receive errors or timing.

If the bench has reliable ordinary UART input but cannot deliver the
request within the one-second window, a separate build can explicitly
set `CONFIG_X99Z_V500_EARLY_DIAG_BOOT_TO_MENU=y` (default off). Keep the
RX trace option off for this different experiment. The firmware prints
`EARLY DIAG bench profile: entering before SPD` and waits in the same
restricted prompt without a timed entry token. A missing console does
not request the menu. This profile does not start a repair or skip
memory, ECC or CBMEM. It is not an ordinary boot configuration: an
operator must issue `step` or `continue` after the prompt appears.

The restricted `EARLY-DIAG>` prompt takes one plain command per line:

| Command | Effect |
|---|---|
| `help`, `status` | Show available commands and the last confirmed state. |
| `spd-cached CS` | Read a validated SPD from the current inventory for channel C, slot S. This also works without the sPPR simulator. |
| `memtest` | At `map-done` only, write and verify three 1 MiB windows before ECC and CBMEM. Reports failing CPU addresses and the combined XOR mask per 64-bit word. No channel, physical chip or row can be inferred from this mask alone. |
| `reset` | Warm reset through coreboot, also available after a failed stage. The next boot follows its configured entry policy. |
| `step` | Run one required stage: normal memory initialization including MAP_DONE, mandatory ECC clear, then CBMEM initialization. |
| `continue`, `exit` | Finish all remaining required stages and enter the normal PostCAR path. Does not repeat completed stages or exit into the unrestricted legacy LAB. |
| `trace`, `trace-on`, `trace-off` | Show or toggle the menu's before/after-stage messages. The messages bracket the shared platform stages. |
| `udr`, `mark-on`, `mark-off` | Read the user-defined byte of the configured COMA UART, or change just its diagnostic bit 0. No user-supplied address, mask or value. |
| `pcu`, `imc`, `ddr-plan`, `ddr-trace-on`, `ddr-trace-off` | Optional DDR inspection commands, gated by the existing DDR research option and the read-only helper's trained-map checks. |

`cbmem-ready` is reported only after `cbmem_online()` confirms return from
the hooks. A missing map, failed clear, failed CBMEM initialization, or
failed handoff is reported as blocked, not complete. After an attempted
stage fails, do not replay it; a new boot is required. A failed
diagnostic UDR restore is reported before leaving the menu. The operator
can retry that exit without repeating memory, ECC or CBMEM.

COMA is deliberately qualified at the board's normal 0x3f8 decode and
its existing bootblock Super I/O identity check. Nuvoton's UART UDR is
a temporary byte (standard UART scratch offset +7, documented as UDR
in Nuvoton's UART register map and §10.9). The firmware changes only
mask 0x01, reads back the result, and restores the original bit on
exit while preserving the other bits. The prompt does not expose
arbitrary port or MMIO access, UART mode changes, SPD writes or hard PPR.

## Row diagnostics in CAR

`Pcsrbbrrrrdd` is a read-only preview using the cached SPD inventory.
`sppr-dry` is a synthetic transaction. Both remain independent of live
commands. The separate default-off `HASWELL_EP_SPPR_NATIVE` option adds the
following destructive path for the trained single-controller DDR4 profiles.
Slot 0 on CH1 or CH3 can use a 1Rx8 non-ECC UDIMM or a 2Rx4 ECC RDIMM.
Row commands support 14 to 16 row bits and 10 column bits. The row limit
follows the decoded geometry. For example, a 15-bit row address must be
below 8000 hex.

1. From `memory-pending` use `row-mode` instead of `step`. The firmware
   trains DRAM and stops at `rows-ready`, before NORMAL, MRC_DONE and CBMEM.
   The global refresh enable stays set during row comparisons and while
   waiting for input. The ordinary boot path never enters this mode.
   The monitor reads serial MPR0 on page 2 and caches the result per rank.
   `status` repeats the report. Each bit in `valid` marks a device with a
   unique pattern match. Both nibbles of an x8 device must agree. The
   `soft` and `hard` masks report the support bits on those devices.
   The SPD preview alone cannot establish a live device's capabilities.
2. `row-test 30121c123` tests CH3, slot 0, rank 1, BG2, BA1, row C123.
   All fields are hexadecimal. This overwrites the selected row and
   the logical row with A0 toggled. It first checks an intentional mismatch,
   then compares ones and zeros on the target, neighbor and target again.
   `first`, `repeat`, `adjacent` and `after` are logical device masks.
   On 2Rx4, bits 16 and 17 cover ECC. On 1Rx8, bits 0 through 7 cover
   data. A clear neighbor alone cannot exclude every bus fault.
   `row-scan 300000100` tests an aligned block of 64 rows starting at
   row 0100 on CH3, rank 0, BG0, BA0. It stops on the first failure.
   If only the odd peer fails, the monitor tests that row directly and
   checks the original nibble mask before accepting a candidate.
   The report identifies the last target and counts completed checks.
3. Only for `status=candidate first=20000 repeat=20000 adjacent=00000 soft=1`
   on this example, `sppr 30121c12311` selects device 17 (hex 11).
   The command consumes the previous candidate and repeats the checks.
   Only a matching single-device result can enter MR4.A5. There is no
   MR4.A13 entry path. The soft operation uses the programmed MR4 baseline
   and applies registered-DIMM command encoding only to an RDIMM.
   The result `verified` requires two passing target tests and a clean
   neighbor after exit. It cannot prove the physical spare assignment.
   The monitor reserves the device's bank group until reset after a
   select attempt to avoid replacing an earlier temporary repair.
   `issued=unknown` means the select may have reached the device.
4. `step` performs NORMAL handoff and the CPU map test. `continue` finishes
   all remaining stages. An uncertain mode exit or failed restore requires
   reset. No diagnostic command executes from the tested DRAM.

A real `postcar starting` banner proves PostCAR entry; the preceding
`IMC leaving CAR for postcar` alone does not. Do not mix messages
from different starts or treat a missing line in a lossy UART stream
as proof of a stalled processor.

## DDR4 PPR and IOSAV in AAX99018

The following addresses refer to UncoreInitPeim in the X99Z-V500
AAX99018 PEI image. They describe the original firmware. The preview computes the
address and pattern words without issuing commands.

* `FFE4FBD3 -> FFE4F92D -> FFE4F0F5` dispatches the repair. Policy byte
  +4e2 disables dispatch at zero. One selects hard repair and requires
  `(SPD[9] & 0xc0) == 0x40`. Other enabled values select soft repair and
  require bit 5. The executor receives a separate Boolean hard flag.
  `FFE4F872` searches 20 records of 16 bytes at +4e4. After the enable,
  socket, controller and local channel bytes come slot, rank, auxiliary
  rank selector, little-endian device mask (4 bytes), packed bank and
  address (4 bytes, low 16 consumed).
* At checkpoint B7/37, the default path runs `FFE4ECE1` with selectors
  E00/D00, then A00/900 if clean. `FFE4EFCE` derives a missing device
  mask from folded data and ECC errors. The alternate path (+4e3)
  uses selector 2600 for setup and 2500 for the later comparison.
* At B7/38 the CA template selector is 3e. The executor saves the state
  of channel token 0C004704 bit 25, adjusts it if required, waits 50 us
  and dispatches the saved MR4 with A5 (soft) or A13 (hard) set.
  The four MR0 guards are CFF, 7FF, BFF and 3FF. LRDIMM has additional
  register-control operations.
* `FFE34F0D` stages the repair. `FFE31337` programs workload control,
  `FFE27938` maps the rank and `FFE30AFF` programs rank selection.
  `FFE34452 -> FFE31216` writes RAS channel-relative 23c, 468, 24c,
  478 with the bank nibble shifted left 24, row, 0f0003f8 and 7fff.
  These registers use a 4-byte channel stride. The 27c/280 pair uses
  an 8-byte stride and gets zero for repair, versus 1/0 in the comparison
  path (`FFE3500E`). Register 26c gets zero in both cases.
* `FFE32825 -> FFE3ED38 -> FFE6A262` loads a changed pattern into AUX
  slot zero. Selector 530 bits 8:6 choose one of eight identical beats.
  Words 550 and 554 hold the low and high data halves. Selected x4
  nibbles or x8 bytes go low. With ECC enabled, 524 receives the XOR of
  selected bits in the first data byte and the ECC byte. For x4, D0
  and D16 individually yield 0f there, and together yield zero.
* The call at `FFE4F4B1` reaches `FFE348DA -> FFE318EE/FFE31774`.
  Once per selected controller, OR 5 into RAS 200, wait for both bits
  to clear and check the requested ready bits at RAS 204. A sampled
  falling edge is not required. The per-channel FIFO transaction for
  raw ZQCL diagnostics has a different launch sequence.
  `FFE0A55D -> FFE050AD -> FFE4338B` gives four channels per controller
  for Haswell-EP with CAPID6 40000077 (bit 29 clear). CH3 therefore
  uses route zero, local channel 3 and ready bit 19.
* The programming delay is 1 us for soft repair or 2,000,000 us for
  hard repair. The executor repeats the CA template, waits 1 us, restores
  MR4 and performs the remaining rank and channel cleanup. At B7/39
  it runs the optional comparison and always repeats the baseline.
  The dispatcher consumes per-channel result masks. The executor's
  fixed return value cannot establish success.

For a qualified x4 target, `P30121c12311` selects CH3, slot 0, rank 1,
BG2, BA1, row c123 and decimal device 17. Expected preview values are
`23c=09000000 468=0000c123 24c=0f0003f8 478=00007fff` and
`550=ffffffff 554=ffffffff` with ECC XOR `524=f0`. The preview packs
BG above BA as a logical bank nibble. The PEI consumer reads an already
packed nibble. Physical mirroring, actual DQ routing and the number of ACT
commands on the bus cannot be inferred from these software words alone.
