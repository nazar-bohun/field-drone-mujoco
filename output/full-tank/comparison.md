# HydroDrone full-tank flight in two simulators

**The 3.000 kg concept flew for 29 min 36 s in both NVIDIA Isaac Sim and MuJoCo.** It took off, climbed to 6 m, flew 300 m to the sampling site, held station for 27 min 15 s, then returned and landed at home. The clock runs from measured liftoff to ground contact. This is a calm-air prediction with a 50 g sensor allocation and a full 20.6 g hydrogen tank. A hardware flight log is needed to establish real endurance. [Matched results](luxfer-comparison.json) · [Isaac telemetry](isaac-luxfer/result.json) · [MuJoCo telemetry](luxfer-0.2.2-mujoco.json)

[Watch the 33-second flight](media/isaac-luxfer-flight.mp4). The replay follows the recorded poses from takeoff through the 300 m survey and landing. Battery and fuel overlays interpolate the simulated telemetry. [Video source and checksums](media/isaac-luxfer-video.json)

![HydroDrone during the simulated environmental survey](media/isaac-luxfer-flight.jpg)

| Measurement | MuJoCo 3.3.7 on Mac | Isaac Sim 5.0 / PhysX on Viam |
|---|---:|---:|
| Time airborne | 29 min 36 s | 29 min 36 s |
| Qualified time at the site | 27 min 14.63 s | 27 min 14.63 s |
| Mean electrical draw near the 6 m flight altitude | 331.51 W | 331.51 W |
| Hydrogen used / remaining | 8.19 g / 12.41 g | 8.19 g / 12.41 g |
| Battery charge on landing | 15.25% | 15.25% |
| Measured return to pad, with reserve | Pass | Pass |

The aircraft must stay within 1 m of the sampling point at no more than 0.5 m/s for 15 consecutive seconds to earn an observation. Both engines reached that threshold 84.83 s after the simulation started. The mission verifies where the aircraft can observe and for how long. An environmental measurement or a camera-based detection would need its own modeled sensor and pass condition. [Mission inputs](luxfer-sampling-profile.json) · [Controller](../../tools/native_flight/sampling_flight.py)

## Why it came home with hydrogen left

The H3 Dynamics AEROCELL A300 supplies 300 W continuously. At 3 kg the motor data and electrical losses predict about 331.5 W in hover. The 22 Wh buffer battery covers that roughly 31.5 W gap. Isaac began its return with 18.7% battery and 12.75 g of hydrogen. The aircraft landed with a 15.25% charge and 12.41 g in the cylinder, including an assumed 0.84 g below the regulator cutoff. More hydrogen alone would leave the power shortfall in place. [Motor bench data](https://store.tmotor.com/product/mn4006-kv380-motor-antigravity-type.html) · [H3 specifications, p. 15](https://www.h3dynamics.com/_files/ugd/22c4f2_f4e582c7d92447379fa4e2a12e382fd9.pdf#page=15)

| Local MuJoCo check at the same takeoff mass | Airborne | What determined the return |
|---|---:|---|
| Hybrid, 10% less propulsion power at the same thrust | 70 min 03 s | Hydrogen reserve |
| Hybrid, nominal propulsion demand | 29 min 36 s | Buffer battery reserve |
| Hybrid, 10% more propulsion power | 14 min 23 s | Buffer battery reserve |
| Battery-only, 501.12 Wh pack, 10% planned battery floor | 68 min 18 s | Battery reserve |
| Same battery-only pack, 20% planned floor | 59 min 41 s | Battery reserve |

These are sensitivity runs with stated inputs. Their range shows how much depends on the electrical measurements. The battery-only case uses the same mission, 50 g payload, motors and 3 kg takeoff mass, including 159 g of ballast. Delivered pack energy at the converter’s minimum input voltage needs measurement. [Sensitivity results](luxfer-power-sensitivity.json) · [Battery control, component source and mass ledger](battery-control.md)

## Hardware fit

The H3 A300 weighs **720 g**, its specified regulator assembly weighs **305 g**, and the proposed Luxfer M10H 1 L cylinder stores **20.6 g** of hydrogen. Intelligent Energy’s cylinder guide lists 660 g dry for the M10H/F family. The budget uses a conservative **700 g** cylinder allocation. With the motors, buffer, electronics, frame, mounting allowances and 50 g sensor, the total is **2,958.6 g**, leaving **41.4 g** to reach the modeled takeoff mass. The original 300 g payload would bring the design to **3,208.6 g**. The cylinder’s current hydrogen-service specification and regulator pairing need supplier confirmation, and the installed assembly needs weighing. [Cylinder guide, p. 2](https://www.intelligent-energy.com/wp-content/uploads/2022/11/Cylinder-Guide-1.pdf#page=2) · [Component evidence](alternate-bom.md) · [Mass ledger](luxfer-mass-budget.json)

## What the 3D flight verifies

The two engines independently integrated gravity, rotor forces, attitude, translation and ground contact for **53,296 steps** at 30 Hz. Each ran the same controller, motor power approximation, stack limits and battery model. Isaac also passed a separate motors-off free-fall and asymmetric-thrust roll check. The recorded USD contains the aircraft positions and orientations sampled from PhysX. Its hardware camera shows the dimensional cylinder and fuel-cell envelopes. The tank and stack are visual geometry. The solver uses an idealized symmetric hull for contact and inertia. A measured center of gravity and mass distribution would test how the mounted components affect control. [Recorded flight](isaac-luxfer/flight.usda) · [Trajectory checks](isaac-luxfer/stage-audit.json) · [Labeled hardware view](media/luxfer-hardware-layout.jpg) · [Native force check](isaac-smoke/result.json)

The downloaded trajectory contains **8,884 poses**. During the observation phase, all 8,173 recorded poses stayed within 0.101 m of the target. The final pose and contact telemetry both place the aircraft on the home pad.

The repository’s original judge cases use scripted transfers and camera scoring. This full-tank experiment runs its own native integration on each engine. [Repeat the full mission](RUN.md)

## What to fix and measure next

1. **Measure hover power at 3.000 kg.** Log stack and buffer voltage/current, charge and elapsed time together. A measured total near 300 W or near 360 W leads to very different endurance. Weigh the complete aircraft with its payload and use the measured takeoff mass.
2. **Calibrate the energy model.** Measure delivered buffer Wh over the actual voltage window, net stack electrical output and hydrogen consumed across its operating range. Compare predictions with an independent hover and out-and-back log. The two simulators share these inputs, so agreement between them cannot quantify real flight error.
3. **Make the mission representative.** Add measured wind and drag, rotor reaction torque and usable sensor imagery. Separate the airborne minutes from time spent recording after landing. The seven-day recorder question needs a ground-power budget.
