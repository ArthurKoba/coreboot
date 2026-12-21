# X99Z-V500 early boot diagnostic menu

`CONFIG_X99Z_V500_EARLY_DIAG_MENU` is off by default. In a test build, the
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
| `step` | Run one required stage: normal memory initialization including MAP_DONE, mandatory ECC clear, then CBMEM initialization. |
| `continue`, `exit` | Finish all remaining required stages and enter the normal PostCAR path. Does not repeat completed stages or exit into the unrestricted legacy LAB. |
| `trace`, `trace-on`, `trace-off` | Show or toggle the menu's before/after-stage messages. Also report whether the finer CBMEM instrumentation was compiled in; the command does not change it. |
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
arbitrary port or MMIO access, UART mode changes, SPD programming, or
sPPR execution.

With the separately default-off sPPR preview option, `P` prints syntax
and `Pcsrbbrrrrdd` previews a plan after confirmed memory using cached
SPD. The existing preview receives no hardware transport; it cannot
issue a repair, write the DIMM, or continue boot. It returns to the
same prompt. `status` reports `sPPR=preview-only` separately from
`phase-window=map-done/pre-ecc`. The phase window opens only after
normal controller handoff (`NORMAL`, `MRC_DONE`) and the map CPU test,
while the next step is ECC and CBMEM is still offline. It closes as
soon as ECC has run. An open phase window is not hardware admission:
the transport must still qualify the exact DIMM, command/data routing,
refresh ownership and restoration before any explicit operation can be
supported. No execution command is accepted by this build.

An eventual execution command must return to the same early menu only
with a known controller and refresh state, without replaying memory
training. No continuation through ECC, CBMEM or PostCAR is permitted
if that state is unknown. Returning to the menu after an issued
sequence must not be reported as a verified remap.

A real `postcar starting` banner proves PostCAR entry; the preceding
`IMC leaving CAR for postcar` alone does not. Do not mix messages
from different starts or treat a missing line in a lossy UART stream
as proof of a stalled processor.
