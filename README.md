# HydroDrone — Can a hydrogen fuel-cell drone get home?

An environmental monitoring drone has a sampling post 300 metres from home. A tailwind helps it reach the post and becomes a headwind on the way back. HydroDrone uses MuJoCo to decide whether to take off with the hydrogen on board. In Viam you can watch the flight, then change just the planner and see why staying on the pad can be the right call.

## Run it

1. Sign in to Viam and open **field-drone-mujoco** in **Hackathons → Sim Jam**. If the link says you need access, ask an event organizer to grant your account access to the machine. [Open the judge machine](https://app.viam.com/machine/52cbdd6f-a3e3-4afb-bc62-3d3ca74fb567)
2. Check that the machine says **Live**. In **CONTROL**, expand **scene-cam** and turn on the stream. The green pad is home and the blue pad marks the sampling site. Leave this view open.
3. In a second tab on the same machine, open **CONFIGURE → simjam-test → Test → DoCommand**. Paste `{"command":"reset"}` into the JSON box and execute it. Expect `{"reset":true}`. [Viam’s guide to test commands](https://docs.viam.com/build-modules/write-an-inline-module/#send-test-commands)
4. Replace the JSON with `{"command":"run"}` and execute it. Watch the drone return in the first tab. The response should show `passed: true`, a **GO** decision, and **2.1152 g** of hydrogen left. Use `{"command":"status"}` to read the last result again.

## Run the task

Paste one command at a time into **DoCommand**. Each run starts fresh. Hydrogen is in grams and wind is in metres per second.

| Command | Expected live result |
| --- | --- |
| `{"command":"run"}` | **PASS · GO.** Starts with 3 g in calm air, samples and lands with 2.1152 g. |
| `{"command":"run","h2_g":1.0}` | **PASS · HOLD.** The planner needs 1.318 g, so the drone stays home. |
| `{"command":"run","h2_g":1.3,"wind":8,"planner":"naive"}` | **FAIL · GO.** Lands with 0.1685 g, below the 0.30 g reserve. |
| `{"command":"run","h2_g":1.3,"wind":8}` | **PASS · HOLD.** The wind-aware planner needs 3.272 g for the same conditions. |
| `{"command":"run","h2_g":1.3,"wind":8,"planner":"naive","seed":2}` | **FAIL · GO.** A different gust pattern empties the tank at 130.43 simulated seconds. The drone lands with a minimum battery charge of 46.5%. |
| `{"command":"run","h2_g":4,"wind":8,"fc_fault_at_s":5}` | **FAIL · GO.** The fuel cell dies 5 s into the flight. The battery runs flat in the headwind and the drone crashes short of the pad. |
| `{"command":"run","h2_g":4,"wind":8,"fc_fault_at_s":60}` | **PASS · GO.** The fuel cell dies while sampling. The battery has enough left to bring it home (35.7% minimum charge). |

## How it works

Before takeoff, the planner simulates a round trip. The default `safe` planner allows for stronger wind and adds a fuel margin. The `naive` planner assumes calm air. Both budget 0.30 g to keep after landing. During a GO flight, four simulated rotors lift and steer a 3 kg quadrotor. An 800 W hydrogen fuel cell supplies power and a 20 Wh battery covers shortfalls. The model calculates hydrogen consumption from fuel-cell current. [Flight and power model](src/models/h2sim.py)

## Honest limits

A sample means the modeled drone held position within 1 metre of the post, 6 metres above ground, for 15 consecutive seconds. No environmental sensor reading is taken. The Viam camera shows a scaled replay of the simulated flight. After a GO, the service separately reads the prop’s final horizontal position to check that it reached home. The fuel and wind models use assumptions that still need testing on hardware. [Viam service](src/models/simjam_test.py)

## Develop

From this local `h2-drone` checkout of the unpublished Hydrogen branch, use Python 3.10 or newer. These commands install the dependencies, run the tests, and fly the default mission locally.

```sh
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt pytest
python -m pytest -q
python src/models/h2sim.py
```

This checkout adds an optional fuel-cell shutdown, and the live judge machine runs it too. To compare the faults locally, hold the fuel, wind, planner and gust seed fixed and change only the shutdown time.

```sh
python src/models/h2sim.py --h2 4 --wind 8 --planner safe --seed 2 --fc-fault-at-s 6
python src/models/h2sim.py --h2 4 --wind 8 --planner safe --seed 2 --fc-fault-at-s 134
```

Both runs start with a GO decision and a planned requirement of 3.272 g. A shutdown at 6 simulated seconds, on the outbound leg, produces a **FAIL**. The battery empties and the drone crashes at 114.4 seconds, 216.95 metres from home, with 3.9623 g of unusable hydrogen. A shutdown at 134 seconds, on the return leg, produces a **PASS**. The drone lands 0.32 metres from the pad centre at 175.3 seconds with 2.6458 g remaining. Battery charge stays at or above 50.5%.

To run through Viam, create a separate personal test machine and install `viam-server` on the computer holding the checkout. In **CONFIGURE → JSON**, add the `modules`, `components` and `services` from the linked file. Copying the full JSON also requires access to the event’s shared `fragments` entry. Replace `/ABSOLUTE/PATH/TO/h2-drone/run.sh` with the full path to `run.sh` on your computer. Save and follow **Run it** on your machine. Its DoCommand field for the optional shutdown is `fc_fault_at_s`, in simulated seconds. [Machine configuration](machine-configs/mujoco.json)

In the 3D **SCENE** tab, the `scene-cam` frame points its optical axis (+Z) at the camera target. The roll angle `th` starts at 0° and may need adjustment so image-up aligns with world-up.
