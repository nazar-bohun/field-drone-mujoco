# Equal-mass battery control

The battery-only aircraft stayed airborne **68 min 18 s**, compared with **29 min 36 s** for the Luxfer/A300 hybrid. Both simulated aircraft took off at 3.000 kg with a 50 g sensor, flew 300 m in calm air, held station at 6 m and landed at home. The same 30 Hz native MuJoCo controller, four MN4006 motors, 14-inch rotor calibration and 24 V motor bus served both flights. Both batteries started at 90% state of charge. [Run data and exact inputs](battery-control.json)

| Power source and planned battery floor | Airborne | At the sample site | Lowest battery charge |
|---|---:|---:|---:|
| Luxfer hydrogen and 22.015 Wh buffer, 10% | 29 min 36 s | 27 min 15 s | 15.25% |
| 501.12 Wh battery, 10% | 68 min 18 s | 65 min 57 s | 10.66% |
| Same battery, 20% | 59 min 41 s | 57 min 20 s | 20.66% |

The hybrid returned to protect its buffer with 12.41 g of hydrogen still in the tank. The battery control used a 1,804 g NorteLabs 6S4P232, 1,037 g of retained aircraft, sensor and integration allowances, and 159 g of ballast. This preserves the modeled takeoff mass and body geometry. [Mass budget](luxfer-mass-budget.json) · [NorteLabs specifications](https://nortelabs.com/wp-content/uploads/2025/03/Datasheet-B-Range-6S-232-Ah.pdf#page=1)

The pack is rated for 50 A continuous at 0–35 °C. Peak simulated converter input demand was 438 W, equivalent to 24.3 A at the converters’ 18 V minimum. Flight time depends on how many watt-hours the pack actually delivers above 18 V under load. The 20% row illustrates the effect of an earlier return. Bench measurements of loaded voltage, delivered watt-hours, converter efficiency and assembled mass would test these estimates. [Pack temperature ratings](https://nortelabs.com/wp-content/uploads/2025/03/Datasheet-B-Range-6S-232-Ah.pdf#page=2) · [Vicor input and output ratings](https://www.vicorpower.com/documents/datasheets/DCM3623x36G26C2yzz_ds.pdf)
