# Bluetooth Audio Handoff Bring-Up

This document records the actual bring-up path for Bluetooth audio between the ESP32 Bluetooth sidecar and the ESP32-S3 main controller.

It exists for traceability. The final code now works well enough for real listening tests, but getting there required several distinct design changes, failed experiments, and hardware-validated corrections that should not be lost.

## Final release baseline
- the Bluetooth sidecar and main controller now pass real A2DP audio over the inter-board I2S link in a release-stable way
- the sidecar remains an I2S slave transmitter and the ESP32-S3 remains the only audio clock master
- negotiated Bluetooth sample rate is still reported over the UART control link and the controller retunes to match
- the UART control plane now also carries remembered-peer reconnect state, connected device name, AVRCP metadata, playback state, and track progress
- the sidecar uses the WROVER module's PSRAM for the large Bluetooth audio ring buffer
- the inter-board transport remains on the explicit working `24-bit in 32-bit slots` path
- the stable listening baseline now keeps:
  - the callback fast-path refactor on the BT module
  - the BT-ingress burst-aware deglitcher
  - Bluetooth modem sleep disabled on the sidecar
  - AVRCP play-status polling enabled
  - the controller BT spike suppressor disabled in the clean validation build
- current validated listening result is:
  - stereo is correct
  - the old overflow, stall, and stream-stop patterns are gone in normal playback
  - the earlier diagnostic-induced stutter is gone because the intrusive live probes were removed
  - the same-song validation runs on `2026-04-19` completed artifact-free even with the controller BT spike suppressor disabled
  - the remaining upstream residue is still believed to exist as rare short bursts near decoded A2DP PCM ingress, but it is now handled well enough by the BT-side cleanup path that it is no longer audible in the current release baseline

## Bughunt summary (`2026-04-16` to `2026-04-19`)
The concentrated Bluetooth audio bughunt ran for roughly four days after the pairing / AVRCP groundwork was already in place.

- `2026-04-16`
  - first practical audio handoff bring-up
  - PSRAM buffering enabled on the BT sidecar
  - early overflow, stall, and watchdog work
- `2026-04-17`
  - controller-side heartbeat hardening and suppressor-based listening baseline
  - stronger transport and seam diagnostics
- `2026-04-19`
  - downstream exoneration via direct-writer tone tests
  - callback/worker integrity checks
  - source A/B and ESP-IDF stack A/B
  - callback fast-path refactor
  - BT-ingress burst-aware deglitcher
  - release-baseline cleanup

The important conclusions from that investigation were:
- the downstream steady-state path is basically sound:
  - `BtAudioOutput`
  - inter-board I2S transport
  - controller RX/TX path
  - DAC/output side
- the older software-pumped bypass path was a misleading test artifact and was removed
- the callback-to-worker handoff on the BT module is clean and not the source of corruption
- intrusive live diagnostics near the A2DP callback can themselves create audible artifacts and should not be used in release builds
- the practical fix is not one single proven internal ESP-IDF function change; it is the combination of:
  - keeping the callback path very light
  - removing harmful experimental baggage from the live path
  - correcting rare ingress bursts immediately on the BT side before transport

## Reading the rest of this document
The detailed sections below preserve the real bring-up and investigation history, including several failed experiments. They are intentionally kept for traceability, but some sections describe intermediate baselines that are no longer the active release configuration.

## Traceable branch history
- `bt-module-uart-bringup`
  - first reliable inter-board UART transport
- `bt-module-control-plane`
  - sidecar mode-state simulation and controller UI integration
- `bt-module-pairing-connection-bringup`
  - real Classic BT pairing, connect, and disconnect behavior
- `bt-module-avrcp-metadata`
  - AVRCP metadata and transport controls
- `bt-module-avrcp-cleanup`
  - cleanup and documentation of the AVRCP slice
- `bt-module-audio-handoff`
  - first end-to-end I2S audio-handoff implementation
  - checkpoint commit: `20a33ca` `Checkpoint BT audio handoff bring-up`
- `bt-module-psram-buffering`
  - PSRAM-backed buffering and final audio-stability work
  - checkpoint commit: `2a9aae2` `Enable BT PSRAM buffering and stabilize audio handoff`

## Final topology choice
The chosen topology is:
- control path over UART
- audio path over I2S
- ESP32-S3 as the only audio clock master
- Bluetooth sidecar as an I2S slave transmitter

This choice survived the full bring-up process and is still the right architecture.

Reasons:
- it avoids long-run drift between two unrelated I2S masters
- it keeps the Pmod DAC path on the already-working controller clock domain
- it lets the main controller switch only its input data source, instead of re-architecting the whole output side around Bluetooth

## Current consolidated wiring to revalidate
- control UART:
  - `S3 GPIO17 -> BT GPIO18`
  - `BT GPIO19 -> S3 GPIO18`
  - `GND -> GND`
- shared audio clocks:
  - `S3 GPIO6 (BCLK) -> BT GPIO22`
  - `S3 GPIO5 (WS/LRCK) -> BT GPIO23`
  - `S3 GPIO4 (MCLK) -> Pmod I2S2 MCLK`
- Bluetooth audio return:
  - `BT GPIO21 -> S3 GPIO16`
- existing DAC / line-in path:
  - `S3 GPIO7 -> Pmod D/A SDIN`
  - `Pmod A/D SDOUT -> S3 GPIO15`

The sidecar does not need `MCLK` for this design because it is following `BCLK` and `WS` as an I2S slave.

## Detailed bring-up history

### 1. First control-plane success
Before audio was attempted, the Bluetooth sidecar already had:
- real Classic BT stack bring-up
- pairing
- connection state reporting
- AVRCP metadata
- transport commands

That mattered because it gave a stable baseline: when audio later failed, the UART link, pairing flow, and UI integration were already known-good.

### 2. First audio-handoff implementation
The first audio handoff added:
- `BtAudioOutput` on the sidecar
- controller-side sample-rate reporting and retune
- controller-side I2S input switching between wired line-in and Bluetooth data

At that stage the feature built, but hardware behavior was poor:
- no sound
- severe overflow
- watchdogs
- occasional bootloop

### 3. Startup stack problems on the BT sidecar
The earliest failures were not I2S-format issues at all.

Large audio buffers were initially placed in objects that lived on startup task stack paths. On the BT module this caused:
- bootlooping
- stack overflow
- watchdog behavior before audio ever had a chance to stabilize

Fix:
- move large audio storage off stack and onto heap-backed memory
- keep only small control state on stack

This was the first prerequisite for any real audio testing.

### 4. Throughput and writer-task stabilization
Once the sidecar stayed up, the next class of failures was raw throughput:
- ring buffer overflow
- writer task watchdogs
- no audible output or extremely broken output

The sidecar writer task then went through several stabilizers:
- larger ring buffer
- adjusted write chunk sizing
- more conservative overflow logging
- better write timeout behavior
- later, retention of partially written chunks instead of dropping them too eagerly

These were necessary, but they were not enough by themselves because the wire format was still wrong.

### 5. Sample-width and slot-format mismatches
This was the most time-consuming part of the audio bring-up.

Several different combinations were tried between the BT sidecar output and the S3 receive path:
- `24-bit audio in 32-bit slots`
- `16-bit in 16-bit slots`
- `16-bit data packed into 32-bit slots`
- multiple left/right slot-placement experiments

Observed failure modes included:
- no audio
- very choppy audio
- static/noise overlay
- left channel only
- right channel crackle or missing audio
- total silence after alignment changes

The decisive result was:
- the original ESP32 sidecar should not be left to implicit 16-bit-in-32-slot packing behavior
- instead, decoded A2DP `int16` PCM should be explicitly expanded into slot-aligned 32-bit words on the BT side
- the S3 should stay on the more known-good `24-bit in 32-bit slots` path on its RX/TX side

That explicit packing was the breakthrough that fixed the major left/right channel corruption.

### 6. S3-side transport cleanup
The S3 audio engine was also extended so Bluetooth could be treated as a first-class routed input instead of a hack layered on top of the line-in path.

Important controller-side changes:
- separate RX and TX wire-format handling in `AudioI2s`
- controller-side sample-rate restart based on the sidecar's negotiated A2DP rate
- retention of the existing DAC output path while only switching the active RX data source

This let the system keep the known-good DAC configuration while iterating only on the Bluetooth receive side.

### 7. BT-side clocking and timeout behavior
After stereo was working, the remaining failures looked less like format corruption and more like brief transmit stalls.

Several BT-side timing improvements were added:
- APLL-selected clock configuration where supported by the driver path
- a larger slave `bclk_div`
- more forgiving write timeout logic
- retry of consecutive timeouts before declaring a chunk lost
- preserving a partially written chunk instead of dropping its unwritten tail immediately

This is where stutter fell sharply.

One regression also taught an important lesson:
- a `vTaskDelay(1)` inserted after repeated timeouts seemed harmless
- but with `CONFIG_FREERTOS_HZ=100`, that was a full `10 ms` sleep
- that introduced an audible constant crackle layer

Fix:
- replace the forced tick delay with `taskYIELD()`

That kept retry fairness without injecting a 10 ms audio hole.

### 8. PSRAM investigation and enablement
At first, the BT project was not using the WROVER module's PSRAM at all.

Findings:
- the exact module is `ESP32-WROVER-IE-N8R8`
- the module physically contains `8 MB` flash and `8 MB` PSRAM
- the BT project initially had `CONFIG_SPIRAM` disabled
- ESP-IDF on classic ESP32 maps up to `4 MB` into virtual address space for normal allocator use

Changes made:
- add `esp_psram` as a BT-side component dependency
- enable PSRAM support in BT `sdkconfig`
- expose PSRAM through `CONFIG_SPIRAM_USE_CAPS_ALLOC`
- allocate the large Bluetooth ring buffer from `MALLOC_CAP_SPIRAM`
- keep the small write chunk and task stack in internal memory

First result:
- PSRAM initialized successfully
- `4 MB` became available to the heap allocator
- the sidecar was able to place the full `131072` byte Bluetooth ring buffer in PSRAM

This did not instantly solve all audio issues, but it removed the ring-buffer size ceiling imposed by internal DRAM and gave later timeout/tail-retention fixes room to work.

### 9. Final listening-level polish
The latest successful stabilization steps were:
- PSRAM-backed `128 KB` ring buffer on the sidecar
- retry of brief BT TX timeouts before declaring a stall
- `taskYIELD()` instead of `vTaskDelay(1)` after repeated timeouts
- keeping a pending chunk alive across brief stalls
- not treating partial-progress timeouts as hard drop conditions

The resulting listening behavior improved in this order:
- constant crackle removed
- major stutter removed
- overflow warnings became rare and very small
- finally, in the latest one-minute test, no `BtAudioOut ... overflow ...` lines appeared at all

### 10. Residual-pop localization and mitigation
Once the stream was stable enough for longer listening, the remaining issue changed character:
- instead of broad stutter or obvious buffer starvation, the artifact became a rare sharp pop
- the pop could survive phone-volume changes more than the music itself, but it still scaled with the TFT gain

That clue turned out to matter. It suggested the residual fault was being created after normal program-level attenuation but before the final output gain on the controller.

The later diagnostic pass added:
- BT-side frame-tail retention so partial callback tails were no longer silently truncated
- stricter full-frame alignment handling on both BT and controller write paths
- controller-side BT clip forensics with per-channel peak logging
- raw BT RX slot diagnostics on the S3 to inspect whether the received words looked like a persistent format slip or only brief transient corruption
- temporary stereo mirror/swap experiments to separate digital handoff issues from fixed right-channel analog faults

The important conclusions were:
- the remaining artifact still showed up in controller-side digital data before final gain
- it was not explained by recurring producer overflow, steady-state I2S stalls, or a persistent byte-slip
- a temporary `16-bit in 32-bit slots` inter-board simplification was tried and explicitly reverted because it collapsed normal stereo and did not solve the artifact
- the known-good inter-board format remains the explicit `24-bit in 32-bit slots` path

The current mitigation is conservative and controller-local:
- this is intentionally a band-aid mitigation, not a verified root-cause fix
- the main controller now watches the Bluetooth input for abrupt out-of-envelope transient spikes
- when a spike is caught, it substitutes the previous sample for that channel instead of letting the transient hit the final gain stage
- the controller logs aggregate suppressor counts every `5 s`

Latest observed behavior with that suppressor in place:
- BT clip events that used to line up with audible pops are largely gone in the current `0 dB` TFT listening baseline
- the suppressor still occasionally reports caught transients, which confirms the underlying spike class still exists
- the first conservative version made normal music much cleaner but still left fixed low-frequency tones more obviously pop-prone than normal listening
- the later smoothed-recovery version improved that further:
  - normal music has been clean for multi-minute runs with no audible artifacts in the latest listening pass
  - `528 Hz` and higher fixed tones are effectively clean in the latest testing
  - `20 Hz` still exposes the remaining edge case, but it is now reduced from frequent pop groups to only occasional isolated pops in the latest pass

### 11. Current root-cause status after the first clean baseline
Once the controller-side heartbeat timeout regression was fixed, the Bluetooth path became stable enough that the remaining artifact could be investigated without the old reconnect and overflow noise obscuring the results.

Important findings from this stage:
- the false heartbeat-timeout bug was a real separate defect on the controller
- it could force bogus `offline` transitions and unnecessary BT audio-path restarts during otherwise valid connect / stream transitions
- after that fix, the old long producer-overflow storms and false stream tear-down patterns disappeared from the current baseline
- that cleanup improved overall listening quality substantially, but it did not remove the remaining rare crackle / pop family by itself

The investigation tooling was also cleaned up at this stage:
- the old broad amplitude-based BT probes were removed because they were too noisy and no longer correlated reliably with what was actually heard
- stale BT-module-only test scaffolding such as the temporary local bypass path and stereo remap experiments was removed from the active codepath
- the BT module now keeps seam-focused diagnostics only:
  - decoded PCM seam capture at the A2DP callback boundary
  - packed transport seam capture just before BT-side I2S TX
- the controller now records BT seam events using controller-local arrival time rather than trying to correlate only against the sidecar's remote millisecond clock
- the controller also keeps one-shot RX suppress captures for cases where the BT suppressor fires without any recent BT seam-event match

What the current tests suggest:
- the remaining music-side glitches still correlate strongly with BT-side seam captures
- those matched events are visible in decoded PCM before the BT-side packing / transmit stage, which keeps the main root-cause suspicion upstream of inter-board transport packing
- some residual low-frequency stress-test crackles do not show a matching BT-side seam capture, which leaves open a second smaller artifact class at or after controller RX
- the cleanest recent split is now:
  - music glitches still correlate well with BT-side decoded-PCM seam captures
  - the tone-heavy `20 Hz` / `528 Hz` crackle family does not currently correlate reliably with those same BT-side seam captures

The present working model is therefore:
- main remaining music-pop family:
  - likely born in the Bluetooth decoded-PCM stream before BT-side transport packing
- smaller residual stress-tone family:
  - still not fully localized
  - now being tested with controller-local RX suppress captures when no BT seam event matches

That direct local-tone discriminator has now been run in two forms:
- first, an older software-pumped bypass generated tone data in `ClassicBtService` and fed it through the normal PCM queue path
- later, a cleaner direct-writer bypass generated transport words inside `BtAudioOutput` itself and fed them straight into the steady-state BT writer task

The result of that comparison matters:
- the older software-pumped bypass produced misleading bursty crackle and buzz of its own
- once the tone was generated directly in the BT writer, `20 Hz` became clean and `528 Hz` became essentially clean with only very subtle occasional residual crackle
- the controller suppressor was disabled during that direct-writer test, so the clean result cannot be explained away as suppressor masking
- after that result, the obsolete software-pumped bypass path was removed from the active codepath; the cleaner direct-writer tone tool is retained only as an off-by-default diagnostic

Interpretation:
- the downstream steady-state path is now largely exonerated:
  - `BtAudioOutput` steady-state writer
  - inter-board I2S transport
  - controller RX path
  - controller DAC/output side
- the old noisy software-pumped bypass should be remembered as a test artifact, not as evidence of a real downstream transport defect
- the most valuable remaining investigation time should now move back upstream, toward:
  - decoded PCM as delivered into `ClassicBtService::handlePcmData()`
  - callback-boundary or callback-midstream irregularity
  - ESP-IDF / classic-BT / A2DP decode behavior on the BT sidecar

The practical status remains unchanged:
- the controller suppressor is still only a band-aid mitigation
- it is useful because it makes the system listenable enough for controlled testing
- but it is not the final answer and should not be mistaken for root-cause removal

## Current behavior by test status

### Hardware-validated
- UART control transport
- pairing, remembered-peer reconnect, peer name, metadata, progress, and media-control flow
- negotiated sample-rate reporting
- Bluetooth audio routed from phone -> BT sidecar -> S3 -> DAC
- correct stereo output
- PSRAM initialization and use for the BT audio ring buffer

### Current residual issue
- normal music listening is now effectively clean in the current baseline
- the remaining audible edge case is low-frequency fixed-tone stress testing, especially around `20 Hz`, where rare isolated pops can still be provoked
- the present controller-side spike suppressor with smoothed recovery greatly reduces the artifact, but it should still be treated as a band-aid mitigation rather than a final root-cause removal
- deeper current investigation is focused on separating:
  - BT-side decoded-PCM seam events that already exist before transport packing
  - smaller controller-RX-side suppressor hits that currently show no recent BT seam-event match
- the BT-module local sine bypass has now been used to answer that downstream/upstream question more cleanly:
  - the older software-pumped bypass path was noisy and misleading
  - the newer direct-writer bypass path is clean enough to clear the lower steady-state transport/output chain
- the immediate next test path is therefore no longer another downstream bypass; it is an upstream decode/callback hunt centered on decoded PCM delivery into the BT sidecar audio path

## Why PSRAM helped
PSRAM was not a magic fix, but it removed an important constraint:
- internal DRAM on the sidecar was tight enough that larger ring-buffer experiments could fail outright
- once the ring buffer moved to PSRAM, the sidecar could absorb longer short-term producer/consumer mismatches
- that made the later TX-retry and pending-tail fixes much more effective

The correct PSRAM usage pattern here is:
- large non-DMA ring buffer in PSRAM
- timing-critical small buffers in internal RAM
- task stacks in internal RAM

That should remain the model unless future evidence shows otherwise.

## Traceability notes
If future work revisits this path, the most important lessons to retain are:
- keep the S3 as the only audio clock master
- keep the sidecar as an I2S slave transmitter
- use explicit BT-side packing into slot-aligned 32-bit words
- keep the inter-board transport on the validated explicit `24-bit in 32-bit slots` path unless a replacement is validated end-to-end
- keep the big sidecar ring buffer in PSRAM
- do not add tick-based sleeps into the BT writer retry path without first checking `CONFIG_FREERTOS_HZ`
- when investigating any new residual artifact, separate:
  - producer overflow
  - BT TX stall / timeout behavior
  - controller-side receive / DAC behavior
  - pre-gain transient spikes versus final analog clipping

## Recommended next documentation links
- [architecture.md](/C:/Dev/HIFI_Controller/docs/architecture.md)
- [protocol.md](/C:/Dev/HIFI_Controller/docs/bluetooth/protocol.md)
- [state-machine.md](/C:/Dev/HIFI_Controller/docs/bluetooth/state-machine.md)
- [wiring.md](/C:/Dev/HIFI_Controller/docs/bluetooth/wiring.md)
