# 1,500 kg civilian fixed-wing UAV: SITL results

Simulation only. 500-3000 m, ISA density, 180-220 m/s cruise, CD0 0.022, k 0.0557, CLmax 1.2, 11 kN sea-level static thrust, surfaces 35 ms lag and 80 deg/s. All aerodynamic and engine values are assumed. Each run varies mass +-10%, inertia +-15%, actuator lag +-30% and slew +-20% (the fault detector keeps the nominal model).

Jam threshold (0.08 for 0.1 s) was fixed before these seeds were run. Gains, including the flare gain, were tuned on seed 2026 only.

| Seed | Gust | GNSS outage | Jam recovered | Jam detected | Engine-out landing | False faults |
|---|---|---|---|---|---|---|
| 101 | 100/100 | 100/100 | 300/300 | 285/300 | 100/100 | 0/100 |
| 202 | 100/100 | 100/100 | 300/300 | 286/300 | 100/100 | 0/100 |
| 303 | 100/100 | 100/100 | 300/300 | 283/300 | 100/100 | 0/100 |

Worst cases: gust bank 4.0 deg, final track error 2 m; outage position error 810 m; jam bank 42.8 deg, altitude loss 9 m; touchdown sink 1.34 m/s, ground speed 72 m/s, lowest touchdown airspeed 65 m/s; glide up to 50.1 km.

Undetected jams are those stuck close to the commanded position; they count as recovered only if the flight still meets the limits.

## Limits

- Landing is on flat ground wherever the glide ends: no site or runway selection, no terrain, no de-crab, no ground roll or gear loads, no ground effect. A radar altimeter is assumed.
- Touchdown is fast; gear and field length are not sized.
- Jam combined with engine out, and double faults, are not tested.
- Single engine.
