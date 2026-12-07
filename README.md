# CAD Mouse MK2 — Giorgiofox fork

This is a fork of [sb-ocr/cad-mouse-mk2](https://github.com/sb-ocr/cad-mouse-mk2), the DIY 6DoF space mouse that uses three magnetic sensors and a 3D-printed spring. The fork keeps the original electronics and layout. It changes three things:

- **Firmware:** the board presents itself to the computer as a 3Dconnexion SpaceMouse Compact. The sensors are read at twice the resolution and about six times the rate, the motion processing was tuned against a real SpaceMouse, and drift and lost USB reports are corrected automatically.
- **Knob:** a new two-material version, a TPU grip over a PLA core.
- **Printing:** a version of every insert-bearing part that takes M3 screws directly, plus softer springs.

<p align="center">
  <img src="./images/fork_photo.jpg" width="420" alt="The finished CAD Mouse MK2 with the TPU knob">
</p>

| Assembled (render) | TPU knob | TPU knob, exploded |
|---|---|---|
| <img src="./images/fork_render_full.png" width="280"> | <img src="./images/fork_render_tpu_knob.png" width="280"> | <img src="./images/fork_render_tpu_knob_exploded.png" width="280"> |

---

## Contents

- [Firmware changes](#firmware-changes)
- [Flashing](#flashing)
- [TPU knob](#tpu-knob)
- [Version without heat-set inserts](#version-without-heat-set-inserts)
- [Softer springs](#softer-springs)
- [Print profile for TPU](#print-profile-for-tpu)
- [Original project](#original-project)

---

## Firmware changes

All tuning values live in [`firmware/include/Config.h`](firmware/include/Config.h), and every one of them is commented there.

### Recognised as a 3Dconnexion SpaceMouse Compact

[`platformio.ini`](platformio.ini) sets the USB identity to VID `0x256F` / PID `0xC635`, manufacturer "3Dconnexion", product "SpaceMouse Compact". The 3Dconnexion drivers (3DxWare) identify devices by VID/PID only. With these values the mouse works out of the box in every application that supports a SpaceMouse: the 3Dconnexion settings panel, the viewer and per-application button mapping. No custom driver or HID remapping is needed.

> Note: 3Dconnexion is a trademark of its owner. The ID is used only so that the official driver accepts this DIY device; the device is not affiliated with 3Dconnexion.

### Sensor readout: twice the resolution, about six times the rate

The original firmware asked the TLx493D-A2B6 sensors for their "extra short" range. That chip does not have it, so the library rejected the request without reporting an error, and the sensors ran at full range, which is their coarsest resolution. Reading the three sensors also took about 7 ms, because the library waited for each sensor to finish a low-power conversion cycle. Its initialisation also put the I²C bus back to 100 kHz. Three changes in [`SensorController.cpp`](firmware/src/controllers/SensorController.cpp) fix this:

- **Short range (x2).** This is the most sensitive range the A2B6 supports. The field at rest is about 35 mT, well inside it.
- **I²C at 1 MHz** (fast-mode plus), set again after the sensors are initialised.
- **Fast mode.** The sensors convert continuously, so a reading no longer waits for a new conversion.

The main loop now runs at about 750 readings per second instead of about 130. The low-pass filter averages six times as many samples, so the noise at rest is roughly a tenth of what it was. This is what makes a small dead zone and higher gains possible without drift.

### Motion processing

The original pipeline was: raw axes → gain → low-pass filter → hard dead zone. In this fork it is:

1. **Raw axes** (unchanged formulas from the three sensors).
2. **Tilt/roll cross-talk compensation.** The knob pivots above the magnets, so tilting it also slides the magnets sideways, which the sensors read as a translation. Tilting forward used to zoom the view, and rolling sideways used to pan it. The slide grows faster than the tilt towards the end of travel, so the coefficient grows with the tilt: `k(r) = K1 + K2·|r|`, with a separate pair for each direction (`K_TY_RX`, `K2_TY_RX`, `K_TX_RY`, `K2_TX_RY`). The values were fitted on recordings of pure tilts and rolls with the 0.6 mm spring and a weighted base. If you use another spring, record and refit them, because the slide depends on the spring.
3. **Gains** retuned against a real SpaceMouse:

   | Axis | Original | Fork |
   |---|---|---|
   | Pan left/right, zoom | 28 | 75 |
   | Pan up/down | 24 | 50 |
   | Tilt, roll | 18 | 8 |
   | Spin | 20 | 20 |

4. **Dominant-axis suppression.** What the compensation leaves of the cross-talk is removed by scaling a translation axis by (translation/rotation)² whenever its paired rotation is the stronger of the two (`CROSSTALK_DOMINANCE_POW`). Pure moves pass through unchanged. Moves that combine a translation with a rotation still work, because the weaker axis fades out smoothly instead of switching off.
5. **Spin cross-talk suppression.** Past roughly half of the spin travel, the spring also pulls the knob down and tilts it slightly, in both directions. Pan up/down, tilt and roll are therefore scaled down while a clear spin is in progress (`SPIN_FREE`, `K_TZ_RZ`, `K_RXY_RZ`, `SPIN_DOMINANCE_POW`). Real tilts and pushes never reach the spin threshold, so they are not affected.
6. **Re-zero when the knob is free.** The spring does not always return exactly to centre, and after a large move it creeps back over a few seconds. Without a correction, that offset shows up as drift. No hand is perfectly still, so the firmware watches the short-term jitter of every raw axis. When all six stay at the sensor noise level, the knob is not being touched, and whatever it reads becomes the new zero, however large the offset. A hand holding the knob, even very steadily, jitters at least three times more than the noise, so a deliberate move is never cancelled. In practice the zero is corrected about 2.5 s after you let go (`STILL_*`, `AUTOZERO_TAU_S`).

   An earlier version re-zeroed whenever all axes were below a threshold. That also happened during a move, each time the knob passed through the centre, so part of the move was cancelled and the view drifted afterwards. This version replaces it.
7. **Low-pass filter always running** (time constant 50 ms, timed in microseconds). The original code reset the filter inside the dead zone, so every axis jumped from 0 to the dead-zone value when you started to move. That caused visible stutter in slow moves.
8. **Continuous dead zone and response curve.** The output starts at 0 at the edge of a much smaller dead zone (3.5 instead of 16/20) and follows `out = L·((1−e)·u + e·u³)` up to full deflection. With `RESPONSE_EXPO = -0.4` the curve starts steep, so small movements respond immediately, and flattens towards the end of travel. This way the knob does not need to be pushed far, which matters when the base is light.

### USB reports

- **Repeated like a real SpaceMouse.** The original firmware sent the axes report only when a value changed. If a report was lost, for example the final return to zero, the host stayed on the last value it had received and the view kept moving. The report is now also repeated every 8 ms while the knob is deflected and every 100 ms at rest (`HID_REPEAT_*`), so the host recovers from a lost report.
- **One report per cycle, checked.** Axes and buttons used to be sent back to back. The second report found the endpoint still busy and was dropped, but the firmware marked it as sent, so a button press made while moving the knob could be lost. Now only one report is sent per cycle, buttons first. A report counts as sent only if the send succeeded.
- **Zero during calibration.** While the rest position is being measured, the host is told that the knob is at rest.

### LEDs

- **Calibration done:** a rainbow spins around the ring for two turns, with each LED a different hue. The ring then turns solid green. The animation is non-blocking.
- **Button feedback:** holding the left button turns the left half of the ring red, and holding the right button turns the right half blue. The ring returns to green on release. The LEDs are written only when a button changes state, so this costs nothing in the motion loop. If your board is mounted rotated, swap `LED_LEFT_MASK` and `LED_RIGHT_MASK`.

### Telemetry

With telemetry enabled, the serial output includes the six raw axes (`>rtx … >rrz`) before compensation and gain. This is how the cross-talk coefficients above were measured. It also reports the loop rate (`>hz`), the sensor read time in µs (`>tread`), the largest field component (`>bmax`), whether all sensors accepted short range and fast mode (`>sens`, 7 = all three) and whether the knob is currently detected as free (`>still`). Set `ENABLE_TELEMETRY = false` once you no longer need it.

### Other notes

- Holding both side buttons for 3 seconds still recalibrates the rest position, as in the original firmware. With the re-zero described above this should rarely be needed.
- The board can be reflashed without opening the case (see below), so tuning values can be changed at any time after final assembly.
- Sleep after 10 minutes without movement (was 2, `IDLE_SLEEP_TIMEOUT_MS`). Known issue, unchanged from the original: the sleep state only watches the buttons, so press a button to wake it.

---

## Flashing

[`tools/flash_macos.sh`](tools/flash_macos.sh) builds the firmware with PlatformIO and flashes it, with no need to press the BOOT button:

```bash
tools/flash_macos.sh
```

To flash a build you already have, for example a copy of a previous version kept as a fallback, pass the `.uf2` file and nothing is compiled:

```bash
tools/flash_macos.sh path/to/firmware.uf2
```

The script does four things:

1. Opens the board's serial port at 1200 baud and toggles DTR, which reboots the RP2040 into its UF2 bootloader.
2. Copies `firmware.uf2` onto the `RPI-RP2` drive.
3. Waits for the drive to disappear.
4. Checks that macOS sees the device again as a SpaceMouse Compact.

The same 1200-baud trick works on Linux and Windows. Only the drive and port paths in the script are macOS-specific.

---

## TPU knob

STLs in [`enclosure/stl/mods/tpu_knob/`](enclosure/stl/mods/tpu_knob), already oriented for printing (top face on the bed, no supports needed).

| Part | File | Material |
|---|---|---|
| Core | `knob_core_PLA.stl` | PLA |
| Grip cap | `knob_cap_TPU.stl` | TPU 95A |

**Shape and fit:**
- The outside is the original knob profile made 1 mm larger (Ø53.5). The overall height and the 2.25 mm clearance to the base are unchanged.
- The TPU cap wraps the sides and the top edge, like the rubber grip on a commercial space mouse. A flat PLA disc (Ø41.5) stays visible in the middle and sits flush with the cap.
- Four thin raised ribs on the cap give some grip without a sticky feel.

**How the cap stays in place:**
- It snaps over a 0.5 mm bead on the core.
- It is keyed against rotation by three ribs on the core that fit three slots in the cap (0.15 mm clearance per side).

**Assembly:**
1. Fit the heat-set inserts and the magnet holder to the core, as in the original design.
2. Slide the cap on from the top until it clicks into place.

---

## Version without heat-set inserts

STLs in [`enclosure/stl/mods/no_heat_set_inserts/`](enclosure/stl/mods/no_heat_set_inserts). The insert holes were filled and replaced with **Ø2.5 mm pilot holes**, so M3 screws cut their own thread in the plastic. Hole positions and the orientation of each part are the same as in the original STLs. All other parts are printed from the original files unchanged.

| Joint | Part with the pilot holes | Qty | Screw | Thread engagement |
|---|---|---|---|---|
| Bottom shell → top shell (corners) | `base_shell_top_M3.stl` | 4 | M3×16 | 4.1 mm |
| Base → stem (from below) | `stem_M3.stl` | 3 | **M3×20** (was 16) | 8.5 mm |
| Spring spacer + spring → stem (from above) | `stem_M3.stl` | 3 | M3×16 | 5.5 mm |
| Magnet holder + spring → knob core (from below) | `knob_core_PLA_M3.stl` | 3 | M3×14 | 6.6 mm |
| MCU cover → separator (from below) | `base_separator_M3.stl` | 2 | M3×14 | 3.9 mm |
| Separator → bottom shell (centre) | `base_shell_bottom_M3.stl` | 1 | **M3×8** (was 6) | 6.3 mm |

**Total:** 7 × M3×16, 3 × M3×20, 5 × M3×14, 1 × M3×8.

**Tips:**
- Print these parts with at least 4 perimeters, so that the screws bite into solid wall.
- Drive each screw by hand the first time: go all the way in, back it out, then screw it in again. PLA threads strip easily, so stop as soon as the parts are tight.
- If a hole strips, the Ø2.5 hole can still be opened up to Ø4.3 for a regular heat-set insert.

`knob_core_PLA_M3.stl` is the core of the TPU knob, with direct screw holes.

---

## Softer springs

STLs in [`enclosure/stl/mods/soft_springs/`](enclosure/stl/mods/soft_springs). These are the original 0.8 mm spring with thinner arms. The outline, holes and 4 mm height are unchanged.

| File | Arm width | In-plane stiffness (pan, zoom, spin) | Out-of-plane stiffness (pan up/down, tilt, roll) |
|---|---|---|---|
| `01_spring_0_8_mm_30_deg.stl` (original) | 0.8 mm | 1 | 1 |
| `03_spring_0_7_mm.stl` | 0.7 mm | ≈ 0.67 | ≈ 0.88 |
| `02_spring_0_6_mm.stl` | 0.6 mm | ≈ 0.42 | ≈ 0.75 |

In-plane stiffness scales with the cube of the arm width; out-of-plane stiffness scales with the width. The values are estimates, not measurements.

**Printing:**
- Print in PETG, like the original.
- Use the Arachne perimeter generator (the PrusaSlicer default), so each 0.6 mm arm becomes a single continuous line.
- Do not use a brim.

Adding weight to the bottom of the base does not change how stiff the spring feels. It does stop the base from sliding or lifting, which makes the knob feel noticeably more precise.

---

## Print profile for TPU

[`enclosure/print_profiles/Overture_TPU_95A_MK4S_HF0.4_bundle.ini`](enclosure/print_profiles/Overture_TPU_95A_MK4S_HF0.4_bundle.ini) is a PrusaSlicer config bundle (File → Import → Import Config Bundle) for Overture TPU 95A on a Prusa MK4S with a 0.4 high-flow nozzle. It was used to print the cap shown above. The settings are:

- 225/230 °C nozzle, 50 °C bed;
- 1 mm retraction;
- 2.5 mm³/s maximum volumetric speed;
- 3 perimeters, seam at the rear.

---

## Original project

Everything below is from the original README by [sb-ocr](https://github.com/sb-ocr).

Watch the build video ↓

[<img src="./images/CAD_Mouse_MK2_Thumbnail.jpg">](https://youtu.be/62xlzGs8LXA)

This is the second iteration of my DIY CAD Mouse, rebuilt to behave like a real 6DoF controller. There are still some motion processing issues, but it's much better than the previous version. It uses a custom PCB with three magnetic sensors, a 3D printed spring, and a redesigned enclosure that is smaller and easier to build.

  Build instructions → [Instructables](https://www.instructables.com/CAD-Mouse-MK2-a-6DoF-Space-Mouse-Using-Magnets)

<sub>⚠️ There have been several comments raising concerns about the longevity of the PETG spring. If it does not last as expected, a revision of the knob design will be needed.</sub>

## License

This fork is distributed under the same license as the original project, Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International. All modifications are © Giorgiofox and released under the same terms.

[![CC BY-NC-SA 4.0][cc-by-nc-sa-shield]][cc-by-nc-sa]

[![CC BY-NC-SA 4.0][cc-by-nc-sa-image]][cc-by-nc-sa]

[cc-by-nc-sa]: http://creativecommons.org/licenses/by-nc-sa/4.0/
[cc-by-nc-sa-image]: https://licensebuttons.net/l/by-nc-sa/4.0/88x31.png
[cc-by-nc-sa-shield]: https://img.shields.io/badge/License-CC%20BY--NC--SA%204.0-lightgrey.svg
