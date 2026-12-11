# Reproduce the 300 m endurance comparison

From the repository root, use Python 3.12 for the local MuJoCo run and OpenUSD inspection. The recorded profile uses calm air, a 3 kg launch mass, a 50 g sensor allocation, a full 20.6 g tank and a 30 Hz physics step. [Results](comparison.md) · [Mass and power assumptions](assumptions.md)

```sh
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt mujoco==3.3.7 usd-core==25.5.1 pytest
python -m pytest -q
python tools/native_flight/mujoco_flight.py --profile output/full-tank/luxfer-sampling-profile.json --dt 0.03333333333333333 --out /tmp/hydrodrone-mujoco.json
```

## Inspect the published Isaac run

Open `output/full-tank/isaac-luxfer/flight.usda` in an OpenUSD viewer and play the timeline. Select `/World/Camera` for the flight view or `/World/Aircraft/Visuals/HardwareCamera` to examine the modeled components. The inspector checks the trajectory checksum, pose samples, elapsed physics time and return to the pad. The public receipt identifies the deployment with a release-specific alias.

```sh
python output/full-tank/validate_stage.py output/full-tank/isaac-luxfer
python tools/native_flight/compare.py --mujoco /tmp/hydrodrone-mujoco.json --isaac-folder output/full-tank/isaac-luxfer --release output/full-tank/module-0.2.2.json --expected-part published-isaac-target --out /tmp/hydrodrone-comparison.json
```

## Run independently on Isaac Sim

The recorded worker used NVIDIA Isaac Sim 5.0 on Linux x86-64. In a terminal configured for an installed Isaac Sim Python runtime, set `ISAAC_PYTHON` to its Python launcher. The worker opens a standalone headless Kit session. Both simulators share the controller and energy model. Isaac integrates gravity, torque, translation and ground contact using PhysX.

```sh
"$ISAAC_PYTHON" tools/native_flight/isaac_backend.py --profile output/full-tank/luxfer-sampling-profile.json --dt 0.03333333333333333 --out /tmp/hydrodrone-isaac.json --usd /tmp/hydrodrone-flight.usda
```

For a Viam machine already configured with the bundled generic service, run `{"command":"run"}` on `native-flight` and check `{"command":"status"}` until complete. A matching completed run can be reused in the same service session. The collector uses the signed-in Viam CLI and requires all four target identifiers. It writes a private local receipt. Use a fresh output directory for each run.

```sh
python tools/native_flight/collect_isaac.py --organization "$VIAM_ORGANIZATION_ID" --location "$VIAM_LOCATION_ID" --machine "$VIAM_MACHINE_ID" --part "$VIAM_PART_ID" --profile output/full-tank/luxfer-sampling-profile.json --hz 30 --out /tmp/hydrodrone-isaac-repeat
python tools/native_flight/compare.py --mujoco /tmp/hydrodrone-mujoco.json --isaac-folder /tmp/hydrodrone-isaac-repeat --release output/full-tank/module-0.2.2.json --expected-part "$VIAM_PART_ID" --out /tmp/hydrodrone-repeat-comparison.json
```

To package the worker locally, run `python output/full-tank/package_module.py --out /tmp/hydrodrone-worker.tar.gz`. The packager checks all seven source hashes against the recorded 0.2.2 manifest and uses fixed archive metadata. The manifest's archive hash identifies the original deployment package. The rebuilt file has its own archive hash. [Recorded release manifest](module-0.2.2.json)
