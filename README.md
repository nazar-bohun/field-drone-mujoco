# HydroDrone · Viam Sim Jam

Can a drone leave its home pad, collect a reading at a stream and get back with 10 Wh in reserve? HydroDrone tests that decision with a scripted transfer, a simulator-measured landing position and a camera-visible gauge. The orange block represents the drone. The magenta gauge represents a fixed, synthetic 18.5 °C reading. The experiment measures mission decisions and visual detection. Aircraft flight dynamics and real hydrogen endurance require separate measurements.

## Full-tank flight dynamics

A separate 3 kg environmental survey experiment flies a 300 m route using native MuJoCo and Isaac Sim dynamics. It compares hydrogen and battery endurance, links the component assumptions, and includes the measured trajectory. [Flight results and hardware evidence](output/full-tank/comparison.md) · [Run the experiment](output/full-tank/RUN.md)

## Run the judged test

[Watch the 42-second replay of the scored Viam camera frames](artifacts/hydrodrone-demo.mp4). It shows the four acceptance cases and the low-angle lighting test on the local Mac.

1. Open **Hackathons → Sim Jam → field-drone-mujoco**. The machine must be **Live**. Open **CONTROL → scene-cam** to see the green home pad and blue sampling pad. [Judged MuJoCo machine](https://app.viam.com/machine/52cbdd6f-a3e3-4afb-bc62-3d3ca74fb567)
2. Open the generic service **simjam-test** and expand **DoCommand**. In the JSON box, execute `{"command":"reset"}`, then `{"command":"run"}`. If the control view has no service card, use **CONFIGURE → simjam-test → Test → DoCommand**.
3. Expect `passed: true`, one sample and 10 Wh remaining. The module reads the drone pose before and after capturing the gauge. Both positions must be within 5 cm of the sampling site. It independently verifies the final home pose and energy reserve. Execute `{"command":"status"}` to retrieve that same result.

**Verified on the event machine, December 11.** The Apple Silicon Mac ran Viam’s MuJoCo adapter 0.25.0 and the locally compiled team module from `051e5d1`. All 12 normal-light runs gave the expected verdicts, including the two intentional failure cases. All three low-angle GO runs collected a sample and returned with 10 Wh. The gauge produced 639 detected pixels in normal light and 342 under the shadow. The seven-day model returned 168 recording hours with 416 Wh at the site and 160 hours with 400 Wh. [Normal-light results](artifacts/results/named-mujoco/default/report.json) · [Shadow results](artifacts/results/named-mujoco/shadow/report.json) · [Seven-day results](artifacts/results/named-mujoco/default/week.json)

| Event camera at the sampling site | Same camera under low-angle light |
|---|---|
| ![Drone beside the gauge in normal light](artifacts/results/named-mujoco/default/go-1-site.jpg) | ![Drone beside the gauge under the shadow](artifacts/results/named-mujoco/shadow/go-1-site.jpg) |

After restoring normal light, the final `reset`, `run` and `status` check returned PASS, one sample and 10 Wh. The subsequent direct `scene-cam` capture showed the drone home and matched the scored home frame byte for byte. [Judge run](artifacts/results/named-mujoco/judge-ready.json) · [Home camera](artifacts/results/named-mujoco/judge-home.jpg)

To try another case, execute `{"command":"reset","case":"hidden"}` with the case name below, then execute `{"command":"run"}`. The energy model charges 10 Wh each for outbound transfer, the sampling attempt and return.

| Reset case | Starting budget | Expected decision | Samples | Final energy | Verdict |
|---|---:|---|---:|---:|---|
| `go` | 40 Wh | GO | 1 | 10 Wh | PASS |
| `hold` | 30 Wh | HOLD at home | 0 | 30 Wh | PASS |
| `forced` | 30 Wh | GO under injected fault | 1 | 0 Wh | FAIL, reserve depleted |
| `hidden` | 40 Wh | GO with gauge outside view | 0 | 10 Wh | FAIL, sample unverified |

## Reproduce on an Apple Silicon Mac

From a terminal with Python 3.11 or 3.12 and a desktop graphics session, run the following. The native harness renders the checked-in scene geometry and directional lights in MuJoCo and uses the same mission scorer as the Viam service.

```sh
git clone https://github.com/nazar-bohun/field-drone-mujoco.git
cd field-drone-mujoco
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt 'mujoco==3.3.7' 'Pillow==11.3.0'
python -m unittest discover -s tests
python tools/local_mujoco.py --out artifacts/results/my-local-run --repetitions 3
open artifacts/results/my-local-run/default-go-site.jpg
python -m src.energy
```

**Recorded result.** Native MuJoCo 3.3.7 on Apple Silicon produced all four expected verdicts in three repeats under each of two lighting conditions, 24 trials total. In a successful run, 639 gauge pixels passed the detector under the default light and 342 under the low light. Removing the shade post in a control render showed that its shadow darkened 94.8% of the selected gauge pixels by at least 12 intensity levels. These images and pose readings came from the local native harness. [Trial receipts](artifacts/results/local-mujoco/results.json) · [Default light](artifacts/results/local-mujoco/default-go-site.jpg) · [Shadow](artifacts/results/local-mujoco/shadow-go-site.jpg) · [Hidden gauge](artifacts/results/local-mujoco/default-hidden-site.jpg)

## Deploy to Viam and compare engines

| Machine | Simulator host | Default config | Shadow config |
|---|---|---|---|
| `field-drone-mujoco`, judged | Apple Silicon Mac running `viam-server` | [MuJoCo](machine-configs/mujoco.json) | [MuJoCo shadow](machine-configs/mujoco-shadow.json) |
| `field-drone-isaac`, comparison | Viam cloud GPU running Isaac Sim | [Isaac](machine-configs/isaac.json) | [Isaac shadow](machine-configs/isaac-shadow.json) |

Both cameras request the same 640 × 480 view. MuJoCo takes a 42° vertical field of view. Isaac takes the equivalent 54.21° horizontal field of view. This gives both configurations the same nominal focal length in pixels for the gauge comparison. [MuJoCo camera convention](https://github.com/viam-labs/viam-mujoco-sim/blob/f477cc94ea26881ae8beec8b088c07aaaa4a4bd6/docs/models/camera.md) · [Isaac camera calculation](https://github.com/viam-modules/viam-isaac-sim/blob/39e787dbe1edd7740ae4855c854d5359bb23eb71/src/isaac_module/sim_manager.py#L1488-L1494)

1. For a fresh deployment, create or select the intended machine in **Hackathons → Sim Jam**. For MuJoCo, follow its **Set up your machine** instructions on the Mac and wait for **Live**. For Isaac, select a separate machine and start the cloud simulation after saving its Isaac configuration. Cloud GPU time accrues while the simulation is running. [Viam simulation setup](https://docs.viam.com/simulate/set-up-a-simulation/)
2. In **CONFIGURE → JSON**, merge the selected file’s `modules`, `components` and `services` entries into the machine configuration. Preserve the event’s `keep-sim-running` fragment. Select the same published `hackathons:field-drone-mujoco` version on both machines and record each simulator module’s version. Save, then open `scene-cam` and verify the scene. Each service uses the named resources `sim-world` and `scene-cam`. [Module manifest](meta.json)
3. From this checkout, sign into the Viam CLI using `viam login`. Find the part using `viam machines part list --machine=<machine-id>` and set `PART_ID` to its ID. Set `SIM_VERSION` and `MODULE_VERSION` to the installed versions shown on its CONFIGURE tab. Collect three repeats per case in a new directory. The runner verifies each saved JPEG against the exact frame scored by the service.

```sh
python tools/viam_trials.py --engine mujoco --lighting default --part-id "$PART_ID" \
  --host 'Apple Silicon Mac' --engine-version "$SIM_VERSION" --module-version "$MODULE_VERSION" \
  --output artifacts/results/live/mujoco-default
```

4. Repeat on the Isaac machine with its part ID, simulator version, `--engine isaac`, `--host 'Viam cloud GPU'` and output `isaac-default` under the same parent directory. Apply each engine’s shadow config, then repeat with `--lighting shadow` and output directories `mujoco-shadow` and `isaac-shadow`. Restore the judged machine’s default configuration for the next reviewer.
5. Compare the live verdicts, landing errors, reserves, runtimes and lighting images. The local Mac and cloud GPU have different host costs and latencies.

```sh
python tools/compare.py --mujoco artifacts/results/live/mujoco-default \
  --isaac artifacts/results/live/isaac-default \
  --mujoco-shadow artifacts/results/live/mujoco-shadow \
  --isaac-shadow artifacts/results/live/isaac-shadow \
  --output artifacts/results/live/comparison.md
```

**Local integration rehearsal.** Before deployment, an isolated `viam-server` 1.19.0 loaded the compiled team module and Viam’s MuJoCo adapter at source revision `f477cc94`, running MuJoCo 4.0.0. All 15 gRPC trials returned their expected outcomes. The event-machine results above used the registry simulator and a local team executable. Publishing the team module to the Viam registry and running the hosted Isaac comparison are pending. [Local normal-light results](artifacts/results/loopback-mujoco/default/report.json) · [Local shadow results](artifacts/results/loopback-mujoco/shadow/report.json)

**Release owner.** Install the Viam CLI and run `viam login` with the account in the Hackathons organization. Register this module once using `viam module create --name field-drone-mujoco --public-namespace hackathons`. From the repository root run `viam module update`, then `viam module build start --version 0.0.1 --from-source --wait` for the first published version. Increment the version for subsequent releases. The manifest builds for Linux AMD64 and Apple Silicon. Install the same successful team release on both machines. If a service is unavailable, inspect machine LOGS for the simulator or mission module startup error. The trial runner reports camera and network errors separately from expected mission failures.

To inspect the machine with Codex, add Viam’s OAuth connection with `codex mcp add viam --url https://app.viam.com/mcp`. Sign in with your event account and use `codex mcp login viam` if prompted to authenticate separately. Ask Codex to find your selected part, show `scene-cam` with `GetImages` and inspect the latest `simjam-test` status. [Viam MCP](https://docs.viam.com/reference/mcp/) · [Codex MCP](https://learn.chatgpt.com/docs/extend/mcp?surface=cli)

## What hydrogen buys in this model

On either configured machine, execute `{"command":"week"}` in **simjam-test → DoCommand** to retrieve the modeled energy budgets, mass assumptions and recording hours. The previous mission result and its camera frames remain available. New default-light trial collections save the host reply and independent checks in `week.json` beside `report.json`. Earlier reports contain mission evidence only.

On the local Mac Viam server, all 12 checks passed, including the energy checkpoints and preservation of the previous GO run and its camera evidence. [Recorded service response](artifacts/results/loopback-mujoco/week.json)

The week starts at the field site. A 2 W recorder needs 336 Wh for 168 hours. A 60 Wh return leg and a 20 Wh post-return reserve bring the zero-sun requirement to **416 Wh at the site**. With 400 Wh, the controller records for **160 hours**, then returns. It checks both source power limits before spending another hour at the site.

The equal-mass example starts at takeoff. Both designs carry a 2 kg power system on the same assumed airframe with the same payload and solar hardware. The battery design carries 2 kg at 230 usable Wh/kg. The hybrid carries a 0.400 kg battery, 0.400 kg stack, 1.000 kg empty tank, 0.174 kg auxiliaries and 0.026 kg hydrogen. At 50% net stack efficiency and a hydrogen lower heating value of 33.33 kWh/kg, this supplies 433.29 Wh from fuel plus 92 Wh from the battery. Both pay 60 Wh outbound. With zero sun the battery design records **160 h** and the hybrid reaches the **168 h** observation limit. With a continuous 2 W of usable solar, both reach 168 h. Substituting measured masses, loads, net efficiency and hourly sunlight is the next engineering check. [Energy model](src/energy.py) · [Checks](tests/test_energy.py)

[Apache 2.0 license](LICENSE) · [Sim Jam submission requirements](https://github.com/viamrobotics/sim-jam)
