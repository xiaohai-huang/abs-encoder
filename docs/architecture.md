### **Core Architecture**

* **Type:** Battery-free, true absolute mechanical encoder.
* **Operating Principle:** Coprime gear tooth-position tracking (mechanical Vernier scale).

### **Mechanical Gear System**

* **Input Shaft (Sun Gear):** 13 teeth (Prime number).
* *Design Note:* Utilizes a positive profile shift to increase tooth root strength, prevent undercutting, and optimize assembly space. This gear is embedded with a magnet for individual position sensing.


* **Driven Gears:** 17, 19, and 23 teeth.
* *Design Note:* All tooth counts are prime and pairwise coprime. Each gear is embedded with a magnet for individual position sensing.



### **Sensor & Resolution Specifications**

* **Single-Turn Sensor:** MT6701 magnetic encoder.
* *Resolution:* 14-bit (16,384 steps per revolution, or $\approx 0.022^\circ$ per step).


* **Maximum Identifiable Turns:** 7,429 complete rotations.
* *Derivation:* The Least Common Multiple (LCM) of the driven gears ($17 \times 19 \times 23 = 7429$).


* **Multi-Turn Memory Allocation:** 13-bit data structure.
* *Capacity:* $2^{13} = 8192$ discrete values. This safely encapsulates the 7,429 mechanical states while providing an approximate 10% overflow safety margin.

### **Firmware Decoding** (`App/gear_decode.cpp`, config in `App/gear_config.h`)

*   **Encoder Map:** the `Sun` encoder reads the input shaft (14-bit fine angle); `Gear1`..`Gear3` read the 17/19/23-tooth driven gears (`EncoderRole` in `App/gear_config.h`).
*   **Per-Sample Decode:** a driven gear meshes with the sun, so it turns — and its MT6701 counts — in the opposite sense; the decoder negates that wheel's reading to put it in the sun's frame. The gear turns with the *continuous* input position, so its scaled tooth position is $13\,(N+\theta)$ tooth units, where $\theta$ is the within-turn angle the Sun encoder measures. Removing that share leaves the tooth position $13N$ (plus the constant magnet-mounting offset), which advances by exactly 13 teeth per input turn. At power-up/reset the **CRT** over the three rounded tooth numbers $q_i = \mathrm{round}(t_i \cdot \mathrm{position}_i - 13\,\theta_{\mathrm{sun}}) \bmod t_i$ gives the absolute $Y = 13N \bmod 7429$, and one modular multiply by $\mathrm{inv}(13 \bmod 7429)$ recovers $N$ in $0..7428$ (7,429 states). Once a fix exists, the decoder **tracks the continuous tooth position**: the candidate $N$ within `GearConfig::MaxTurnsDelta` whose predicted tooth positions match the measured ones (half-tooth tolerance) is accepted. That follows the shaft through tooth-slot rounding boundaries, where a small mechanical error (backlash, magnet seating) would otherwise flip a rounded tooth and jump the CRT by hundreds of turns. The Sun angle is part of the solve, not just the fine-angle output. No counters, no storage — the position is absolute at any instant. The magnets' angular mounting offsets need not be zero: constant offsets shift the reported position as a whole (turns and fine angle together), so the assembly defines an arbitrary zero. Mapping that to a mechanical zero needs one stored offset (host-side; the firmware keeps no calibration), and an offset within sensor noise of a tooth-slot boundary can make the rounded tooth flicker, so production should check the magnets' seating.
*   **Fault Detection is Temporal:** within one sample a misread gear is indistinguishable from a genuine neighbouring state (every residue triple is a valid code word — the tooth slot is the information unit). What a misread always produces is a tooth position that matches no candidate turn count within `GearConfig::MaxTurnsDelta` (one tooth of slip is a full tooth away, beyond the half-tooth tolerance), which no real shaft makes between samples. The tracker rejects such a sample: it is flagged invalid and tracking stays on the last accepted position (the register map carries the rejected CRT decode, flagged by the valid bit). The **first fix** after power-up/reset must come from a complete sample — all four reads successful — because a failed wheel still holds its previous (at boot, zero) angle, and accepting that incomplete decode would lock onto a bogus absolute position and reject every later correct sample; the firmware therefore skips decoding until the first complete sample arrives. Once a fix exists, an isolated held angle is safe: it is at most one sample old, the map flags the failed read, and the tracker still checks it.
*   **Limits:** the 13-bit field covers the 7,429 states with ~10% margin; past 7,429 turns the reading aliases (a mechanical end-stop is assumed). Sensor noise within half a tooth slot (~350–480 counts at 14-bit, in the Sun-de-rotated frame) cannot flip the decode.

### Notes

- Each gear's tooth position wraps around at a different, non-overlapping interval
- The driven tooth-position triple repeats every $7429/13 \approx 571.46$ input turns, because it tracks the continuous input position rather than only whole turns; the Sun's within-turn angle selects among the 13 repeats
- The four-sensor system therefore repeats only after exactly 7,429 turns — no sooner, no ambiguity