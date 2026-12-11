# Assumptions behind the full-tank comparison

Both simulations use a 3.000 kg launch mass, sea-level air density of 1.225 kg/m³, calm conditions and a 6 m observation altitude. The 300 m mission counts the time the aircraft spends within 1 m of the site at low speed, then flies home and lands on its starting pad. Its energy policy carries enough fuel and battery for the modeled return and descent. Both tests track fuel mass throughout flight.

| Input at full takeoff mass | Catalogued 1 L cylinder case | Lightweight development cylinder case |
|---|---:|---:|
| Hydrogen tank | Luxfer M10H, M18 neck | MEYER HDRX-005-H2, M18 configuration |
| Full hydrogen mass | 20.6 g | 12.0 g |
| Assumed inaccessible residual | 0.84 g | 0.42 g |
| Additional hydrogen landing reserve | 0.30 g | 0.30 g |
| Payload used in mass budget | 50 g | 25 g |
| Motor and propeller | MN4006 KV380, 14 × 4.8 in | MN4110 KV300, 17 × 5.8 in |
| Electrical input per motor at 750 g static thrust | 69.59 W | 59.73 W |
| Estimated source-side hover power | 331.49 W | 287.71 W |
| Reference stack and buffer battery | 300 W net, 22.0 Wh | 300 W net, 22.0 Wh |

The 50 g sensor option totals 2,958.6 g with the more conservative cylinder weight of 700 g. We modeled the remaining 41.4 g as mass allowance. At the same assumptions a 300 g payload totals 3,208.6 g. The catalogued 660 g cylinder tare would lower that total to 3,168.6 g. Check the exact hydrogen-service variant and the complete installed aircraft on a scale. [Mass ledger](luxfer-mass-budget.json) · [Source comparison](alternate-bom.md) · [Cylinder guide](https://www.intelligent-energy.com/wp-content/uploads/2022/11/Cylinder-Guide-1.pdf)

The stack draw uses H3's published A300 consumption of 16.6 g/hour at 300 W, interpolated linearly with electrical output. The motor electrical figures interpolate the manufacturer's bench data around 750 g of thrust per motor. We matched each thrust-to-power model at that point, added 20 W for avionics and applied an assumed 90% DC conversion efficiency upstream of both loads. Climb, tilt, airflow around the mounted tank, manufacturing tolerances and motor interactions still require validation. [H3 A300 data, p. 15](https://www.h3dynamics.com/_files/ugd/22c4f2_f4e582c7d92447379fa4e2a12e382fd9.pdf#page=15) · [MN4006 measurements](https://store.tmotor.com/product/mn4006-kv380-motor-antigravity-type.html) · [MN4110 measurements, p. 3](https://cdn.robotshop.com/media/T/Tmo/RB-Tmo-212/pdf/ligpower_mn4110_kv300_high_efficient_uav_motor_w_3_datasheet.pdf#page=3)

The 7S, 850 mAh buffer begins at 90% charge. The planner protects a 10% battery floor plus a modeled return/landing allowance. The 280 W battery discharge cap, 15 W charge cap, 95% charge/discharge efficiencies, 150 W/s stack ramp and 10 bar absolute tank cutoff are modeling inputs. A supervised flight log, measured DC power and an installed fuel-flow curve would allow assigning an error band to the estimates. [Model profile](luxfer-sampling-profile.json)

The light tank is listed as in development. MEYER says qualification units are planned for Q2 2027. Component-scale modeling can compare this design today. Availability, assembly mass and flight qualification are separate hardware milestones. [Supplier status](https://meyer.cd/copv/hdrx-005-h2/)
