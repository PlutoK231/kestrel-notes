# Why our drones may cruise at 14 m/s and never be commanded above 15 m/s (D74)

**Manager, 1 Dec 2026, for the technical report.** The organisers allow speeds above 10 m/s if they are justified (their email to the owner, 1 Dec; the owner keeps the screenshot). This note is the justification: an assumed real drone, its physics, and two real survey drones for comparison. The simulator test that checks our simulated drone can actually do it is T12 Rev 2, Dev 3, item 3.

**Verdict:** **cap 15 m/s** (never commanded above it), **cruise 14 m/s** (the margin under the cap is the autopilot's measured overshoot, about 7 %). **Not 20 m/s:** at 20 m/s the assumed drone needs about 60 % more power than at hover, so a 20-minute battery would no longer last 20 minutes, and it would need 50–67 m to stop (at 4–3 m/s² of braking).

## 1. The assumed drone (estimates, a typical 2.5–3 kg survey quadcopter)

| Part | Mass |
|---|---|
| Frame, 500 mm carbon | 0.45 kg |
| 4 motors (3510 class, about 90 g each) | 0.36 kg |
| 4 ESCs | 0.10 kg |
| 4 propellers, 13 inch | 0.08 kg |
| Battery, 6S 8,000 mAh LiPo | 1.05 kg |
| Flight controller and GPS | 0.10 kg |
| Companion computer (Jetson Orin Nano class) | 0.18 kg |
| Mesh radio and antennas | 0.10 kg |
| 4K camera on a 2-axis gimbal | 0.25 kg |
| Wiring, mounts, landing gear | 0.18 kg |
| **Total** | **2.85 kg** (weight 28.0 N) |

- **Thrust:** about 2.0 kgf per motor and propeller at full throttle on 6S (typical for this class), so 8.0 kgf in total. Thrust-to-weight is **2.8**.
- **Drag:** a flat-plate area (drag coefficient × frontal area) of **0.08 m²** (body, gimbal and arms when tilted), with 0.06 and 0.10 m² as the optimistic and pessimistic cases. Air density is 1.225 kg/m³.

## 2. Top speed from the tilt

In level flight the thrust holds the weight up and its forward part balances the drag:

  T cos θ = m g  and  T sin θ = ½ ρ CdA V²,  so  **V = √(2 m g tan θ / (ρ CdA))**

| Tilt θ | V, CdA 0.06 | **V, CdA 0.08** | V, CdA 0.10 | Thrust used |
|---|---|---|---|---|
| 20° | 16.6 m/s | **14.4 m/s** | 12.9 m/s | 38 % of max |
| 25° | 18.8 m/s | **16.3 m/s** | 14.6 m/s | 39 % |
| 30° | 21.0 m/s | **18.2 m/s** | 16.2 m/s | 41 % |
| 35° | 23.1 m/s | **20.0 m/s** | 17.9 m/s | 43 % |

Worked example (CdA 0.08, 30°): V = √(2 × 28.0 N × 0.577 / (1.225 × 0.08)) = √(32.3 / 0.098) = √330 = **18.2 m/s**.

- **15 m/s needs about 21–23° of tilt.** That leaves headroom up to the usual 30° limit for gusts and for correcting the path. At 30° the drone can still reach about 18 m/s.
- **20 m/s needs about 35° continuously.** That is past the 30° most autopilots allow by default, and leaves no headroom.
- Thrust is never the limit: under half of full thrust in every case.

## 3. Battery: 15 m/s costs about the same power as hovering; 20 m/s does not

A crude model (estimate): the hover power is about 150 W per kg, so about 430 W. In forward flight the induced power falls (the rotor meets fresh air; Glauert's relation). The drag power rises as ½ ρ CdA V³ divided by a propeller efficiency of 0.7.

| Speed | Induced | Drag | Total | vs hover |
|---|---|---|---|---|
| 0 (hover) | 428 W | 0 | 428 W | 1.00 |
| 10 m/s | 235 W | 70 W | 305 W | 0.71 |
| **15 m/s** | 163 W | 236 W | **399 W** | **0.93** |
| 20 m/s | 123 W | 560 W | 683 W | **1.60** |

So **at 15 m/s the battery lasts about as long as when hovering**, and the organisers' T_MAX_BATTERY stays a fair limit. At 20 m/s the same battery would last about 1 / 1.6 = 62 % as long (about 12 minutes instead of 20), and T_MAX_BATTERY would no longer describe the drone. The model ignores the rotors' profile power and the climbs, so treat the figures as ±20 %. The direction is not in doubt.

## 4. Real drones that do this (facts, from the makers' spec pages)

| Drone | Max takeoff weight | Max speed | Tilt limit | Wind |
|---|---|---|---|---|
| DJI Mavic 3 Enterprise (a mapping drone) | 1.05 kg | **15 m/s in Normal mode**; 21 m/s in Sport | 30° Normal, 35° Sport | 12 m/s (takeoff/landing) |
| DJI Matrice 350 RTK (a 6–9 kg industrial drone) | 9.2 kg | **23 m/s** | 30° (25° in N mode with forward vision on) | 12 m/s |

Sources: [Mavic 3 Enterprise specs](https://enterprise.dji.com/mavic-3-enterprise/specs), [Matrice 350 RTK specs](https://enterprise.dji.com/matrice-350-rtk/specs).

A mapping drone's **normal** (not sport) mode is 15 m/s. Our cap is the same.

## 5. What else 15 m/s changes (and our checks)

- **Camera:** at 50 m height the 4K camera's footprint is about 155 m wide and 87 m long along the track. A marker stays fully in view for about (87 − 4.4) / 15 = **5.5 s**, so our 1-second whole-plate rule still holds. Blur at a 1/1000 s shutter is 1.5 cm, under one pixel (about 4 cm per pixel).
- **Stopping distance:** about v² / (2a). At 3 m/s² that is 16.7 m at 10 m/s, 37.5 m at 15 m/s and 66.7 m at 20 m/s. **This is the real cost.** The conductor's margin, the brake's look-ahead and the hold rules must be re-checked at 15 m/s. Two drones closing head-on close at 30 m/s.
- **Autopilot overshoot:** a 10.0 m/s target reached 10.73 m/s (7 %). Hence a 14 m/s cruise under the 15 m/s cap, as 9.5 was under 10.
- **The simulated drone must really fly it.** ArduPilot limits speeds with its own parameters (for example the waypoint speed, by default 10 m/s, and the tilt limit). Raising only those speed and tilt limits, recorded in our package, is allowed by D74. Their values and the measured tracking come from T12 Rev 2, Dev 3, item 3.
