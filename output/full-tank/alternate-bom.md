# What commercially documented hardware fits the 3 kg study?

The H3 Dynamics A300, F2 cylinder, full charge and regulator weigh **2,527 g** together. A 300 g sensor would leave **173 g** for everything that flies. Even four 68 g motors weigh 272 g. A smaller historical Luxfer cylinder makes a plausible **2,894–2,934 g simulation case with a 25 g payload**. Its current availability for hydrogen service, regulator compatibility, and integrated aircraft mass remain open. [H3 Dynamics 2026 catalogue, pp. 15 and 27–28](https://www.h3dynamics.com/_files/ugd/22c4f2_f4e582c7d92447379fa4e2a12e382fd9.pdf#page=27) · [T-Motor MN4006](https://store.tmotor.com/product/mn4006-kv380-motor-antigravity-type.html)

## Storage and takeoff mass

| Component | Mass | Evidence |
|---|---:|---|
| AEROCELL A300 fuel-cell module | 720 g | 300 W continuous. H3 specifies a 7S hybrid battery above 100C. [H3 catalogue, p. 15](https://www.h3dynamics.com/_files/ugd/22c4f2_f4e582c7d92447379fa4e2a12e382fd9.pdf#page=15) |
| H3 F2 cylinder and full gas charge | 1,460 + 42 g | H3 publishes the complete F2, regulator and A300 product families. [H3 F-series](https://www.h3dynamics.com/_files/ugd/22c4f2_dddf57accbae4ecb85de87c27f936e7c.pdf) |
| Alternative Luxfer cylinder and full charge | 660 + 20.6 g | Intelligent Energy’s UAV guide lists a 1 L, 300 bar M10H/F based on supplier data. Rév’s current **breathing-air** listing gives 700 g rounded and distinguishes the M10H metric thread from the M10F tapered thread. Luxfer advertises a UAV business. The sources leave the currently supplied hydrogen-approved part and cylinder/regulator pairing unconfirmed. [Intelligent Energy guide, p. 2](https://www.intelligent-energy.com/wp-content/uploads/2022/11/Cylinder-Guide-1.pdf#page=2) · [Rév catalogue](https://www.gascylinders.eu/scba_es_eletmento_palackok) · [Luxfer UAV applications](https://www.luxfercylinders.com/application/drone-and-uav/) |
| H3 regulator assembly | 305 g | Used in both arithmetic cases. Matching nominal M18×1.5 threads alone cannot establish a compatible cylinder and regulator assembly. [H3 catalogue, p. 28](https://www.h3dynamics.com/_files/ugd/22c4f2_f4e582c7d92447379fa4e2a12e382fd9.pdf#page=28) |
| T-Motor MN4006 KV380 | 272 g | Four motors at 68 g including wires. [T-Motor specifications](https://store.tmotor.com/product/mn4006-kv380-motor-antigravity-type.html) |
| Remaining flight hardware | 592 g | Carried over from the project ledger for the frame, landing gear, propellers, ESCs, flight electronics and wiring. A documented Tarot 650 example weighs **476 g for frame alone**, leaving just 116 g for the rest of this allowance. A scale measurement would directly test this assumption. [Project ledger](hardware.md) · [Tarot TL65B01](https://www.robotshop.com/products/tarot-iron-man-650-folding-carbon-fiber-quadcopter-frame) |
| Electrical buffer, converter cores, hybrid integration | 176 + 48 + 75 g | The 7S equivalent is a mass reference using two published battery sizes. The electrical architecture and 75 g integration allowance still need validation. [Project ledger and component datasheets](hardware.md) |

| Luxfer cylinder mass assumption | At 25 g sensor payload | Maximum total payload at 3 kg | At 300 g sensor payload |
|---|---:|---:|---:|
| 660 g dry | 2,893.6 g | 131.4 g | 3,168.6 g |
| 700 g dry | 2,933.6 g | 91.4 g | 3,208.6 g |

The Pressure Tech LW351 is a real lightweight hydrogen regulator. Its 2026 datasheet specifies 200 g for the regulator and **140 g for its companion CV414 valve**, bringing the pair to 340 g before other hardware. Replacing the complete 305 g H3 assembly with that pair adds at least 35 g. [Pressure Tech LW351 and CV414-SC datasheet, p. 1](https://www.pressure-tech.com/files/131/LW351%20and%20CV414_SC%20Datasheet.pdf)

## Hover power

On a 24 V bench the MN4006 KV380 with a 14×4.8 carbon propeller produced 675 g-force at 58 W and 798 g-force at 77 W. The following estimates linearly interpolate between those points, add 20 W for avionics and divide the combined load by an assumed 90% conversion efficiency. Airframe interference, wind and flight transients can change the result. [T-Motor measured thrust table](https://store.tmotor.com/product/mn4006-kv380-motor-antigravity-type.html)

| Takeoff mass | Required thrust per rotor | Electrical input per rotor | Fuel-cell-side demand | Buffer contribution above rated 300 W |
|---|---:|---:|---:|---:|
| 2,893.6 g | 723.4 gf | 65.5 W | 313.2 W | 13.2 W |
| 2,933.6 g | 733.4 gf | 67.0 W | 320.1 W | 20.1 W |
| 3,000 g | 750.0 gf | 69.6 W | 331.5 W | 31.5 W |

With an assumed battery discharging from 90% to 10% at 95% efficiency, a 22.015 Wh pack can deliver **16.73 Wh** to that deficit. At 3 kg this gives about **31.9 minutes of steady hover**. This calculation excludes climb, travel and landing and assumes constant demand. The 20.6 g fill could supply the A300’s rated 16.6 g/h for about 74 minutes before residuals or reserve, so the battery can govern the mission well before the cylinder is empty. [A300 rated consumption](https://www.h3dynamics.com/_files/ugd/22c4f2_f4e582c7d92447379fa4e2a12e382fd9.pdf#page=15) · [Project electrical assumptions](hardware.md)

Three alternate propeller checks help interpret the result. The MN4006’s published 15- and 16-inch tests start above 750 gf. The EVO version’s separate 16-inch test brackets 750 gf at 698 gf/63 W and 846 gf/82 W, giving **69.7 W**. The heavier MN5006 KV300 with an 18×6.1 gives **61.4 W** at 750 gf, or **295 W** fuel-cell-side, but its four 108 g wired motors add **160 g**. Even using the lighter cylinder figure, this raises the 25 g payload case to 3,053.6 g before any frame changes. The assumed 680 mm diagonal airframe would have only 23.6 mm static clearance between neighboring 18-inch disks. [MN4006 bench table](https://store.tmotor.com/product/mn4006-kv380-motor-antigravity-type.html) · [MN4006 EVO bench table](https://store.tmotor.com/product/mn4006-EVO-kv380-motor-antigravity-type.html) · [MN5006 mass and 18-inch bench table](https://www.ligpower.com/product/ligpower-mn5006-kv300-motor-antigravity-type.html)

For a 300 g payload with the 660 g cylinder and MN4006 motors, the maximum complete allowance for frame, propellers, ESCs, landing gear, avionics and their wiring is **423.4 g**. That target is 52.6 g lighter than the reference Tarot frame alone. Manufacturer confirmation of the hydrogen package, an itemized flight assembly on a scale, and a measured hover power at the fuel-cell bus would determine whether a different frame and propulsion combination can close both budgets.
