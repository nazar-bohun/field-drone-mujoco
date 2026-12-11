# HydroDrone — Can a hydrogen fuel-cell drone get home?

An environmental monitoring drone has a sampling post 300 metres from home. A tailwind helps it reach the post and becomes a headwind on the way back. HydroDrone uses MuJoCo to decide whether to take off with the hydrogen on board. In Viam you can watch the flight, then change just the planner and see why staying on the pad can be the right call.

## Run it

1. Sign in to Viam and open **field-drone-mujoco** in **Hackathons → Sim Jam**. If the link says you need access, ask an event organizer to grant your account access to the machine. [Open the judge machine](https://app.viam.com/machine/52cbdd6f-a3e3-4afb-bc62-3d3ca74fb567)
2. Check that the machine says **Live**. In **CONTROL**, expand **scene-cam** and turn on the stream. The green pad is home and the blue pad marks the sampling site. Leave this view open.
3. In a second tab on the same machine, open **CONFIGURE → simjam-test → Test → DoCommand**. Paste `{"command":"reset"}` into the JSON box and execute it. Expect `{"reset":true}`. [Viam’s guide to test commands](https://docs.viam.com/build-modules/write-an-inline-module/#send-test-commands)
4. Replace the JSON with `{"command":"run"}` and execute it. Watch the drone return in the first tab. The response should show `passed: true`, a **GO** decision, and **2.0125 g** of hydrogen left. Use `{"command":"status"}` to read the last result again.

## Run the task

Paste one command at a time into **DoCommand**. Each run starts fresh. Hydrogen is total grams aboard, wind is in metres per second, and fault times are simulated seconds after launch. A HOLD passes when the drone stays on the pad and keeps its fuel. These nine results were verified offline through the Viam service with a fake world.

| DoCommand JSON | Result | Planner need (g) | H₂ left (g) | Observation |
| --- | --- | ---: | ---: | --- |
| `{"command":"run"}` | **PASS · GO** | 1.645 | 2.0125 | Samples at 18.5 °C with good quality. Tank pressure falls from 74.4 to 49.2 bar. |
| `{"command":"run","h2_g":1.0}` | **PASS · HOLD** | 1.645 | 1.0 | Stays on the pad with all its fuel. |
| `{"command":"run","h2_g":1.3,"wind":8,"planner":"naive"}` | **PASS · HOLD** | 1.497 | 1.3 | Even the calm-air estimate exceeds the fuel aboard. |
| `{"command":"run","h2_g":1.6,"wind":8,"planner":"naive"}` | **FAIL · GO** | 1.497 | 0.2097 | Fuel supply cuts off at 130.37 s. Lands on the battery with no usable hydrogen reserve. |
| `{"command":"run","h2_g":1.6,"wind":8}` | **PASS · HOLD** | 3.647 | 1.6 | The wind-aware planner holds in the same wind with the same fuel. |
| `{"command":"run","h2_g":1.6,"wind":8,"planner":"naive","seed":2}` | **FAIL · GO** | 1.497 | 0.2097 | Fuel supply cuts off at 133.48 s. Misses the pad and the reserve. |
| `{"command":"run","h2_g":4,"wind":8,"fc_fault_at_s":5}` | **FAIL · GO** | 3.647 | 3.9694 | Fuel cell shuts down outbound. Battery empties and the drone crashes short of home. |
| `{"command":"run","h2_g":4,"wind":8,"fc_fault_at_s":100}` | **PASS · GO** | 3.647 | 3.0038 | Fuel cell shuts down on the return leg. Battery completes the landing. |
| `{"command":"run","h2_g":3,"fc_fault_at_s":5}` | **FAIL · GO** | 1.645 | 2.9694 | Fuel cell shuts down in calm air. Battery empties and the drone crashes. |

## 3D SCENE

Open **3D SCENE** during a run to watch the drone on a map scaled 1:500 horizontally and 1:20 vertically. A faint blue line shows the planned route from the **H** on the home pad to the target ring on the sampling pad. Yellow dots trace the flight and reset on the next takeoff. Click the eye icon beside **scene-cam** to hide the camera frustum.

The X2 carries a fuel-cell pod and hydrogen tank. Its propellers spin in flight, and a shadow and altitude line show its height. The status light is amber in flight. On the ground, the airframe and light turn green for a pass or red for a failure reported by `simjam-test`. Around the pads are a field station, wind mast, trees and pines, rocks, grass patches and a gravel path. Reeds, ripples and a sampling buoy mark the water.

Drone airframe mesh: Skydio X2 from google-deepmind/mujoco_menagerie, Apache-2.0.

## How it works

The planner simulates the trip before takeoff. The wind-aware planner tries 1.3 times the forecast wind and adds a 15% fuel margin. The naive planner assumes calm air. Both add 0.30 g of usable landing reserve and the 0.210 g of gas trapped below the regulator cutoff. A GO flight then encounters the requested wind and seeded gusts, including crosswind. [Flight and planner](src/models/h2sim.py)

To collect a sample, the drone must stay within 1 metre of the post at 6 metres altitude for 15 consecutive seconds. A simulated temperature probe takes readings during the hover. The response reports their mean and standard deviation, mean position error, maximum tilt and sample quality. After each GO, the service reads back the prop position and compares it with the flight endpoint. A horizontal gap above 3 mm in the scene fails the check, even if the prop appears to be on the pad. [Viam service](src/models/simjam_test.py)

## Hydrogen model and sources

- **Stack calibration.** The IE-SOAR 800 W datasheet gives 8.8 hours at 400 W for a 9 L cylinder. The model uses 48 cells of 60 cm² at 60 °C. At 400 W net it predicts 0.703 V per cell, 13.48 A and 25.1 g/h. The modeled 9 L fill at 350 bar holds about 220 g, which gives 8.8 hours at that load using total fill. The judge mission carries a 0.5 L tank. [Intelligent Energy IE-SOAR 800 W datasheet, p. 2](https://www.intelligent-energy.com/wp-content/uploads/2024/02/IE-SOAR-800W-Gen2-DEC-2025.pdf#page=2)
- **Voltage and fuel flow.** The model uses a Nernst open-circuit voltage and a Larminie–Dicks polarization curve. Its activation and concentration-loss coefficients follow the low-temperature examples in chapter 3. The implementation lists the full parameter set. Faraday’s law gives fuel draw at 97% utilization. The model subtracts 20 W plus 3% of gross power for auxiliaries, applies 95% DC–DC efficiency and limits the flight stack to 800 W and 150 W/s. [Larminie and Dicks, *Fuel Cell Systems Explained*, 2nd ed., Wiley, 2003](https://doi.org/10.1002/9781118878330) · [Model parameters](src/models/h2power.py)
- **Tank and efficiency.** At 288.15 K a second-virial approximation gives a hydrogen density of 24.45 kg/m³ at 350 bar. The mission regulator cuts off at 5 bar. Efficiency uses hydrogen’s lower heating value of 119.96 kJ/g, giving 47.9% net at 400 W. [NIST Chemistry WebBook, thermophysical properties of hydrogen](https://webbook.nist.gov/cgi/fluid.cgi?Action=Page&ID=C1333740) · [Hydrogen lower heating value, Table 1](https://www.osti.gov/servlets/purl/2498424#page=9)
- **Rotor power.** Momentum theory converts thrust to shaft power. The model assumes a 5.125 kg quadrotor with four 22-inch rotors, a rotor figure of merit of 0.65, drive efficiency of 0.85 and a 14.4 Wh buffer battery (6S, 3.7 V/cell, 0.65 Ah). Flight outcomes and sample readings are simulation results. [J. Gordon Leishman, *Principles of Helicopter Aerodynamics*, 2nd ed., ch. 2](https://assets.cambridge.org/97805218/58601/frontmatter/9780521858601_frontmatter.pdf)

## Develop

From the `h2-drone` checkout, use Python 3.10 or newer. These commands install the dependencies, run the tests, and fly the default mission locally.

```sh
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt pytest
python -m pytest -q
python src/models/h2sim.py
```

Run `python src/models/h2power.py` for the 400 W stack and 9 L tank checks. To measure a flight against a different hover duration, use `python tools/flight_endurance.py --h2 3 --wind 0 --dwell 30`. The separate native MuJoCo and Isaac experiments under `tools/native_flight/` use the geometry and fixed efficiency supplied in their own profile.

To reproduce the two windy shutdown cases locally, keep the tank, wind, planner and gust seed fixed. The first command returns exit code 1 for the expected crash. The second returns 0 after the landing.

```sh
python src/models/h2sim.py --h2 4 --wind 8 --planner safe --seed 1 --fc-fault-at-s 5
python src/models/h2sim.py --h2 4 --wind 8 --planner safe --seed 1 --fc-fault-at-s 100
```

To run through Viam, create a separate personal test machine and install `viam-server` on the computer holding the checkout. In **CONFIGURE → JSON**, add the `modules`, `components` and `services` from the linked file. Copying the full JSON also requires access to the event’s shared `fragments` entry. Both team modules come from the Viam registry: `hackathons:h2-drone` (the `simjam-test` service) and `hackathons:scene-visuals` (the 3D SCENE view), version 0.1.0. On first start each module builds a Python 3.10+ virtual environment, which takes a minute. To run from a checkout instead, switch both modules to `local` with `executable_path` set to `run.sh` and `visuals/run.sh` in your checkout. Save and follow **Run it** on your machine. Its DoCommand field for the optional shutdown is `fc_fault_at_s`, in simulated seconds. [Machine configuration](machine-configs/mujoco.json)

In the 3D **SCENE** tab, the `scene-cam` frame points its optical axis (+Z) at the camera target. The roll angle `th` starts at 0° and may need adjustment so image-up aligns with world-up.
