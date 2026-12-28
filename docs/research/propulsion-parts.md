# Propulsion and airframe parts for Dragon-S and Dragon-L

As of 2026-12-26. Prices are US dollars before tax and shipping. AUW is all-up weight: takeoff mass with phone and battery. I assume an iPhone 17 Pro at 206 g, as in the repository's sizing files. T/W is thrust-to-weight ratio.

**How this was checked.** The session's network policy blocked direct page fetches. Every sourced figure is therefore a search-engine extract of the cited page, not a full read, and retail prices and stock come from cached listings of unknown age. To catch extraction errors I checked the motor-test rows three ways: volts × amps against listed watts, thrust ÷ watts against listed g/W, and a constant thrust coefficient down each table. 219 of the 251 rows had enough fields for at least one check. Four were off, all at 10–30% throttle and explained by rounding. The other 32 rows are unchecked. Open the product page before ordering.

| Tag | Meaning |
|---|---|
| [M] | Maker's own data |
| [T] | Independent test, review, paper or press report |
| [R] | Retailer listing |
| [G] | Government source |
| [C] | Calculated here from the cited data (method in §6) |
| [E] | **Estimate. No source found** |

**What changed after this research** (the design documents are what counts; this file stays as the record of
the search):

- Dragon-S flies on the 4S LiPo 1800 mAh pack only. The 4S Li-ion pack that section 1 picks was dropped by the
  owner on 27 December 2026: the finished design is about 100 g heavier than the estimate here, and that pack
  then holds too little thrust near its end (`docs/DESIGN.md`, section 2).
- Masses, flying times and wind figures in this file are the estimates made before the CAD models existed. The
  current ones are in `sizing/README.md`.

## 1. Bottom line

| | Dragon-S | Dragon-L |
|---|---|---|
| Motor | EMAX ECO II 2004 3000KV, $13.40, in stock | EMAX ECO II 2807 1300KV, $19.49, in stock |
| Prop | 90 mm ducted-type 3-blade: Gemfan D90S-3 or HQ DT90x3 | Gemfan 7042 2-blade for endurance, HQ 7x3.5x3 for wind |
| Main battery | 4S1P 18650 Li-ion, 3000 mAh, 45 A, 208 g | 6S1P 21700 Li-ion, 4500 mAh, 97.2 Wh, 434 g |
| Second battery | 4S 1300 mAh LiPo, 163 g | 6S 2200 mAh 70C LiPo, 349 g |
| Dry mass, no phone or battery | 264 g, partly [E] | 599 g, partly [E] |
| AUW with a 206 g phone (Li-ion / LiPo) | 678 g / 633 g | 1,239 g / 1,154 g |
| Hover power, whole aircraft [C] | 184 W / 169 W | 236 W / 215 W |
| Hover time on 80% of the pack [C] | 11 min / 5 min | 20 min / 11 min |
| Sustained thrust per motor [C] | 393 g / 547 g | 806 g / 1,321 g |
| Sustained T/W [C] | 2.3 / 3.5 | 2.6 / 4.6 |

"Sustained" means limited by the battery's continuous current, not by the motors.

### What to change in the current plan

1. **Dragon-L needs about 264 W to hover at 1.35 kg, not 175 W.** The likely range is 200 to 302 W. Four real aircraft scaled to the same mass and prop size give 215 to 302 W (§6). Flight times worked out from 175 W are about 51% too long.
2. **A 6S1P Li-ion pack cannot give Dragon-L T/W ≥ 4.** Its current limit caps it at 2.6 (P45B) or 3.0 (P50B). A 70C LiPo should reach 4.6. Li-ion still holds a steady 20 m/s wind, which needs only about 1.4 kg of thrust (§5).
3. **Dragon-S will weigh about 264 g dry, not 200–220 g,** so it takes off at 633 g with LiPo or 678 g with Li-ion. Only an 850 mAh LiPo keeps it under 600 g, for about 4 minutes of hover. Bought 3.5-inch frames with ducts already weigh 114–141 g.
4. **Keep 6S packs at 4.5 Ah if you fly on airliners.** The 5.0 Ah pack is 108 Wh and needs airline approval. A 6S2P pack (194–216 Wh) is not allowed on passenger aircraft at all (§8).
5. **Use shallow ring guards on Dragon-S, not deep ducts.** Ducts save 8–20% power in still air, but shrouded rotors took up to 3 times the pitching moment in side gusts (§4).
6. **Order before 9 February 2027,** when a 25% tariff on drone components starts (§10).

## 2. Values for the simulator and sizing model

Values read from the repository on 2026-12-26 at about 21:00 UTC. Others are editing those files, and I did not change them.

### `sim/vehicles/`

| Parameter | Dragon-S now | Suggested | Dragon-L now | Suggested | Basis |
|---|---|---|---|---|---|
| `mass_kg` | 0.56 | 0.68 Li-ion, 0.63 LiPo | 1.35 | 1.24 expected; keep 1.35 as a growth case | §12 roll-up |
| `hover_power_w` | 125 at 0.56 kg | **145** at 0.56 kg, 184 at 0.68 kg | 175 at 1.35 kg | **264** at 1.35 kg, 236 at 1.24 kg | [C] §6 |
| `max_thrust_kgf`, full pack, no sag | 1.9 | 2.8 to 3.3 | 6.4 | 8.8 (7042-2) or 10.3 (HQ 7x3.5x3) | S: [E], scaled from Cine35 data. L: [M] EMAX table |
| Sustained thrust the battery allows, kgf | not modelled | 1.6 Li-ion, 2.2 LiPo | not modelled | 3.2 P45B, 3.8 P50B, 5.3 LiPo 70C | [C] §8 |
| `usable_fraction` | 0.85 | 0.80 | 0.85 | 0.80 | [C] §8 |
| `resistance_ohm` | 0.020 | LiPo 0.020, Li-ion 0.065 | 0.075 | 0.09 | [E] |
| `torque_per_thrust_d` | 0.075 | 0.12 | 0.075 | 0.075 (7042-2), 0.085 (7.5x4.6x3) | 0.085 is worked out from T-Motor's shaft power and rpm [C]. The others are [E] |
| `drive_efficiency` | 0.72 | 0.68 | 0.80 | **0.68** | 0.66–0.70 between 350 and 1,460 g, shaft against battery power in T-Motor's 2807 table [C]. S is [E] |

Two points matter for control:

- **Rate gains.** `rate_gains()` scales them from `max_thrust_kgf`. With these motors the real loop gain would be 37–61% higher on Dragon-L, and 47–74% higher on Dragon-S, than a design based on 6.4 and 1.9 kgf. That risks oscillation, so use the no-sag figure for gains and the sustained figure for performance limits.
- **Current limit.** Set `MOT_BAT_CURR_MAX` to the pack rating: 45 A for P45B, 60 A for P50B. ArduPilot [documents it](https://ardupilot.org/copter/docs/current-limiting-and-voltage-scaling.html) as a battery current limit that can cut throttle to 60%. One user [reports](https://discuss.ardupilot.org/t/max-allowed-current-from-battery-parameter-is-actually-maximum-current-per-motor/144257) that 4.7 behaves as if the limit were per motor, so test it before relying on it.

### `sizing/bench/`

These two blocks replace the placeholder curves. The placeholders are 11% low on power for Dragon-S at 140 g and 5% low for Dragon-L at 350 g. I loaded both blocks in a copy of the sizing model and they work (§6).

```yaml
# Dragon-S, open prop
notes: T-Motor Cine35 6S, mean of Gemfan D90-3 and HQ DT90x3 without duct, sea level. Last point is an estimate of the EMAX 2004 limit on 4S
prop_diameter_in: 3.54
prop_pitch_in: 3.0
blades: 3
motor_mass_g: 18.0
prop_mass_g: 2.3
kv: 3000
bench_voltage: 16.0
drive_efficiency: 0.68
ct_static: 0.30
points_g_w:
  - [60, 12.3]
  - [126, 29.5]
  - [214, 58.5]
  - [318, 100]
  - [430, 155]
  - [550, 226]
  - [700, 334]
```

```yaml
# Dragon-L, planning curve
notes: T-Motor 2807 1250KV (volts x amps) scaled from 7.5 to 7.0 inch, sea level. Last point is EMAX 2807 1300KV with Gemfan 7042-2
prop_diameter_in: 7.0
prop_pitch_in: 4.2
blades: 2
motor_mass_g: 54.0
prop_mass_g: 5.5
kv: 1300
bench_voltage: 25.2
drive_efficiency: 0.68
ct_static: 0.14
points_g_w:
  - [39, 4.7]
  - [161, 22.7]
  - [353, 61.8]
  - [604, 128]
  - [887, 225]
  - [1100, 306]
  - [2190, 1187]
```

Overrides to use with them in `sizing/vehicles/`:

| Vehicle | Override | Now | Suggested | Why |
|---|---|---|---|---|
| Dragon-S | `guard_power_factor` | 1.05 | 1.05 | Unchanged, but for a different reason: ring guards save about 5%, installation losses add 10% |
| Dragon-S | `guard_max_thrust_factor` | 0.95 | 1.0 | T-Motor measured under 3% change in peak thrust with a duct |
| Dragon-L | `guard_power_factor` | none | 1.10 | No installation loss is modelled yet |
| Dragon-L | `usable_fraction` | 0.85 | 0.80 | §8 |

The same planning curves as formulas, in bench watts per motor at sea level (T in grams):

- Dragon-S with ring guards: P = 3.65 + 0.01639 × T^1.5, within 4% from 60 to 660 g [C]
- Dragon-L: P = 6.16 + 0.008257 × T^1.5, within 2% from 160 to 1,100 g [C]

The raw points are in §11.

## 3. Dragon-S: motors and props

### Candidate motors

| Motor | Mass | Mount, shaft | Peak thrust | Price and stock |
|---|---|---|---|---|
| **[EMAX ECO II 2004 3000KV](https://shop.emax-usa.com/products/eco-ii-2004-brushless-motor-choose-kv)** (4S) | 16.4 g without leads [M]; [18.0 g](https://fpv-db.com/motors/emax-eco-ii-2004/) in a database [T] | 12×12 mm M2, 1.5 mm T-mount | 1,170 g at 506 W, 5-inch prop, 16 V [M] | $13.40, in stock at EMAX USA, [Pyrodrone](https://pyrodrone.com/products/copy-of-emax-eco-ii-2004-brushless-motor-3000kv) and [B&H](https://www.bhphotovideo.com/c/product/1818737-REG/emax_eco220043000_eco_ii_2004_brushless.html) |
| **[T-Motor F2004 3000KV](https://www.ligpower.com/product/f2004-kv3000-fpv-motor.html)** (4S) | 16.4 g [M] | 1.5 mm T-mount; mount pattern not captured | 890 g, 4-inch prop [M] | $20.99, in stock at [Rotor Riot](https://rotorriot.com/products/t-motor-f2004-1700kv-micro-motor-1-5mm-shaft) |
| [T-Motor Cine35 2100KV](https://www.ligpower.com/product/cine-35-cinewhoop-motor.html) (6S) | 19.6 g or [31.9 g](https://www.t-hobby.com/products/cinematic-3-5-6s-motor); the maker's pages conflict | 12 mm M2, 1.5 mm | 868–883 g, 90 mm props [M] | $37.90; [4-pack](https://pyrodrone.com/products/t-motor-cine-35-6s-motor-set-for-3-5-cinewhoop-fpv-drone-4pcs) $129.99, out of stock |
| [SpeedyBee 2006 1950KV](https://pyrodrone.com/products/speedybee-2006-1950kv-bee35-3-5-inch-fpv-motor-4-pcs) (6S) | 23 g | not captured | no thrust table found; 514.5 W peak | $86.99 for four, or $23.00 each at NewBeeDrone |
| [AxisFlying C206 1960KV](https://www.axisflying.com/products/fpv-brushless-motor-c206-2006) (6S) | 22 g | not captured | 869 g, 90 mm 3-blade [M] | US price not captured |
| [GEPRC SPEEDX2 2105.5 2650KV](https://pyrodrone.com/products/geprc-speedx2-2105-5-2650kv-motor-for-3-4-inch-cinewhoop-4-5-inch-toothpick-1-pc) | 21–22 g | 12×12 mm M2 | no thrust table found; 559 W peak | $28.99, out of stock |
| [AxisFlying C224 2204.5 3500KV](https://www.getfpv.com/axisflying-c224-2204-5-motor-1900kv-3500kv.html) (4S) | 22 g | not captured | "over 850 g" at about 25 A, sold for Gemfan or HQ D90-3 props [R]. No thrust table found | not captured |
| [BetaFPV LAVA 2006 2400KV](https://betafpv.com/products/lava-series-2006-brushless-motors) | 22.2 g | not captured | no thrust table found; 563.8 W peak | $25.99, sold out |

**Why the EMAX 2004.** It is the cheapest, it is in stock at three US shops, and its 3000KV winding suits 4S. The best test data for 90 mm props is from the 6S Cine35. It should carry over: 3000KV × 14.8 V is within 5% of 2100KV × 22.2 V, and the stators are 2004 and 2004.6. AOS RC also [advises](https://www.aos-rc.com/designs/aos-supernova-1605-3900kv) larger 2004-size motors for these blunt-tipped props [T].

**No test of this exact motor with a 90 mm prop on 4S was found.** I estimate 570–680 g of thrust per motor at 14.8 V and 690–830 g at 16.8 V [E]. Check it on a thrust stand first. If it falls short, the AxisFlying C224 3500KV is a 4S motor made for these props.

### Power at equal thrust

Bench watts per motor, corrected to sea level [C from M]. An x marks a value below the lowest tested row, where I held efficiency constant. Those values are optimistic.

| Motor and prop | Prop, in | W at 120 g | W at 140 g | W at 160 g | g/W at 140 g | Max thrust, g |
|---|--:|--:|--:|--:|--:|--:|
| [T-Motor Cine30, HQ DT76x3](https://www.ligpower.com/product/cine-30-3-inch-cinewhoop-motor.html) | 3.0 | 38.2 | 46.2 | 54.8 | 3.0 | 722 |
| [T-Motor F2004 3000KV 4S, HQ T76x3](https://www.ligpower.com/product/f2004-kv3000-fpv-motor.html) | 3.0 | 26.9 x | 33.9 x | 41.4 x | 4.1 | 768 |
| [EMAX 2004 3000KV 6S, HQ T3x3x3](https://www.rotorama.com/assets/docs/8d174e681997ba83d9a4f01c556df0d1/46711-1/emax-eco-ii-2004-3000kv-manual-en.pdf) | 3.0 | 32.6 x | 41.1 x | 50.2 x | 3.4 | 561 |
| [T-Motor Cine35, HQ DT90x3, **in duct**](https://www.ligpower.com/product/cine-35-cinewhoop-motor.html) | 3.5 | 24.1 x | 30.0 | 35.8 | 4.7 | 867 |
| [T-Motor Cine35, Gemfan D90-3, **in duct**](https://www.ligpower.com/product/cine-35-cinewhoop-motor.html) | 3.5 | 24.9 | 30.3 | 35.7 | 4.6 | 883 |
| [T-Motor Cine35, HQ DT90x3, open](https://www.ligpower.com/product/cine-35-cinewhoop-motor.html) | 3.5 | 26.8 | 32.6 | 38.9 | 4.3 | 868 |
| [T-Motor Cine35, Gemfan D90-3, open](https://www.ligpower.com/product/cine-35-cinewhoop-motor.html) | 3.5 | 28.6 | 34.6 | 40.7 | 4.1 | 863 |
| [T-Motor Cine35, Gemfan DT90-5, open](https://www.ligpower.com/product/cine-35-cinewhoop-motor.html) | 3.5 | 26.5 | 32.8 | 39.5 | 4.3 | 843 |
| [EMAX 2004 3000KV 6S, Gemfan 3520-3](https://www.rotorama.com/assets/docs/8d174e681997ba83d9a4f01c556df0d1/46711-1/emax-eco-ii-2004-3000kv-manual-en.pdf) | 3.5 | 27.2 x | 34.3 x | 41.9 x | 4.1 | 636 |
| [T-Motor P1604 3800KV 4S, Gemfan 3520-3](https://www.ligpower.com/product/p1604-fpv-motor.html) | 3.5 | 36.5 | 45.0 | 54.1 | 3.1 | 514 |
| [iFlight XING2 1404 3000KV 4S, 4030](https://fpv-db.com/motors/iflight-xing2-1404/) | 4.0 | 19.6 x | 24.7 x | 30.1 x | 5.7 | 489 |
| [T-Motor F2004 3000KV 4S, Gemfan 4023](https://www.ligpower.com/product/f2004-kv3000-fpv-motor.html) | 4.0 | 22.2 x | 27.9 x | 34.1 x | 5.0 | 890 |
| [T-Motor F2004 1700KV 6S, Gemfan 4023](https://www.ligpower.com/product/f2004-fpv-motor.html) | 4.0 | 22.6 x | 28.4 x | 34.8 x | 4.9 | 857 |
| [EMAX 2004 2400KV 6S, Gemfan 4023-3](https://fpv-db.com/motors/emax-eco-ii-2004/) | 4.0 | 23.0 x | 29.0 x | 35.4 x | 4.8 | 930 |
| [T-Motor F1404 2900KV 4S, Gemfan 4024-2](https://fpv-db.com/motors/t-motor-f1404/) | 4.0 | 24.5 x | 30.9 x | 37.7 | 4.5 | 393 |
| [T-Motor P1804 2400KV 6S, Gemfan 4023-3](https://www.ligpower.com/product/p1804-fpv-motor.html) | 4.0 | 37.2 | 46.3 | 56.1 | 3.0 | 619 |

- **Reference value:** 4.1–4.3 g/W open and 4.6–4.7 g/W in a duct at 140 g, from T-Motor's Cine35 tables.
- **3-inch props** need 1–38% more power than open 3.5-inch props, and turn faster. The low end comes from extrapolated T-Motor F2004 rows.
- **4-inch props** give little here. Six of the seven motor sets land between 18% less and 5% more power than a ducted 3.5-inch prop, all extrapolated. The seventh, the P1804, needs about 50% more. Four 4-inch rings also measure about 215 mm across with no gap between them [C], which leaves no room for the body.
- **Blade count:** the 5-blade DT90-5 costs only 1% more power than a 3-blade at 150 g, but 7% more at 430 g. It turns 12% slower at hover, which should be about 3 dB quieter [E]. It is worth trying as the quiet option.
- **2-blade against 3-blade** on the same 1404 motor: the 2-blade needs 3% less power at 170 g and 10% less at 260 g.

### Props

| Prop | Mass | Price for 4 | Stock |
|---|---|---|---|
| Gemfan D90S-3, T-mount, 1.5 mm | 2.3 g | $2.69 to $3.99 | Out of stock at [Pyrodrone](https://pyrodrone.com/products/gemfan-d90-ducted-durable-3-blade-2cw-2ccw) and [NewBeeDrone](https://newbeedrone.com/products/gemfan-d90s-3-ducted-90mm-3-5inch-t-mount-1-5mm-2ccw-2cw); unclear at [RaceDayQuads](https://www.racedayquads.com/products/gemfan-d90s-t-mount-tri-blade-3-prop-4-pack-choose-your-color) |
| [HQ DT90x3](https://www.hqprop.com/hqprop-duct-t90mmx3-for-cinewhoop-grey-2cw2ccw-poly-carbonate-p0351.html) | 2.35 g | not captured | not captured |
| [Gemfan D90-3 with M5 hub](https://www.gfprops.com/products/d90.html), 1.5 mm adapters included | 2.3 g | $2.69 | not captured |

Order the T-mount version with 1.5 mm shaft holes. The M5 version needs adapters on this motor.

## 4. Prop guards and ducts

### Measured effect in still air

T-Motor tested the same Cine35 motor and props with and without a ducted cinewhoop frame. This is the cleanest comparison I found. Bench watts per motor at equal thrust [C from [M](https://www.ligpower.com/product/cine-35-cinewhoop-motor.html)]:

| Thrust, g | Gemfan D90-3 open, W | In duct, W | Change | HQ DT90x3 open, W | In duct, W | Change |
|--:|--:|--:|--:|--:|--:|--:|
| 130 | 32 | 28 | −12% | 30 | 27 | −8% |
| 160 | 41 | 36 | −12% | 39 | 36 | −8% |
| 200 | 54 | 47 | −13% | 53 | 49 | −8% |
| 300 | 93 | 81 | −13% | 92 | 85 | −8% |
| 430 | 155 | 133 | −14% | 155 | 143 | −8% |
| 660 | 297 | 246 | −17% | 304 | 272 | −10% |
| 860 | 465 | 372 | −20% | 490 | 434 | −11% |

Peak thrust changed by less than 3%. The gain is in power, not in maximum thrust.

### Other evidence

| Source | Finding |
|---|---|
| [Hobbyist thrust stand](https://rotorbuilds.com/build/20986), 3-inch, about 2019 [T] | Full duct +27% efficiency, stock ducts +19%, thin guards about +10%. The four thin guards weighed about 6 g and gave 15 g more thrust at hover |
| [Another build log](https://rotorbuilds.com/build/25591) [T] | Stock ducts drifted in slight wind. The builder reports no thrust lost after shortening them, but gives no figures |
| [Univ. of Maryland, 17 shroud shapes](https://drum.lib.umd.edu/handle/1903/8752), 16 cm rotor [T] | Up to 94% more thrust at the same power. Best shape: lip radius 13% of diameter, 10° diffuser, length half the diameter, smallest tip gap. A sharper lip drags less in forward flight but can stall in hover |
| [arXiv 2609.20965](https://arxiv.org/abs/2609.20965) [T] | A guard narrowing by 15° was about 35% more efficient than a straight one at 43 g of thrust. 30° was worse than 15° |
| [Small-quad shroud paper](https://www.researchgate.net/publication/322280347_Propeller_shrouding_influence_on_lift_force_of_mini_unmanned_quadcopter) [T] | Conflicts with the others: lift rose 15% as the gap grew from 5 to 35 mm. A plain tight ring can hurt |

### Behaviour in wind

| Source | Finding |
|---|---|
| [Shrouded rotor in side gusts](https://www.researchgate.net/publication/269574050_Performance_Flight_Testing_of_Shrouded_Rotor_Micro_Air_Vehicle_in_Edgewise_Gusts), wind tunnel and free flight [T] | Up to 3 times the pitching moment and 80% more drag than the same rotor without a shroud. It held hover in gusts up to 3 m/s |
| [Quad with four shrouds](https://www.researchgate.net/publication/280841394_Development_of_a_Quad_Shrouded_Rotor_Micro_Air_Vehicle_and_Performance_Evaluation_in_Edgewise_Flow), same group [T] | About 2.5 times the drag and pitching moment. Tolerated about 3 m/s, against more than 5 m/s without shrouds. A [related paper](https://arc.aiaa.org/doi/10.2514/1.C032463) says more than 4 m/s |

Those research aircraft had little control authority, so use the ratios and not the absolute gust limits. I found no measured gust data for shallow rings on a 3.5-inch quad.

### Recommendation for Dragon-S

- Use a ring 12–15 mm tall with a rounded inlet lip of 4–5 mm radius and a 1.5 mm tip gap [E].
- I planned hover power halfway between the open and ducted curves. Fit a full duct only for indoor use.
- Keep the guards light. A 10% power saving is cancelled by 7% more mass, which is about 45 g [C].

## 5. Dragon-L: motors and props

### Candidate motors

All have a 19×19 mm M3 mount or a 19 mm bolt circle unless noted.

| Motor | Mass | Peak thrust, 6S | Price and stock |
|---|---|---|---|
| **[EMAX ECO II 2807 1300KV](https://shop.emax-usa.com/products/eco-ii-2807-brushless-motor-1300kv-1500kv-1700kv)** | 47.6 g without leads [M]; [54 g](https://www.racedayquads.com/products/emax-eco-ii-2807-1300kv-motor) listed at RDQ, probably with leads [R] | 2,190 g (7042-2), 2,580 g (HQ 7x3.5x3) [[M](https://www.rotorama.com/assets/docs/af1a6b7b7aa519058f4be979a30a3bcb/46221-1/emax-eco-ii-2807-1300kv-manual-en.pdf)] | $19.49, in stock at EMAX USA, [Pyrodrone](https://pyrodrone.com/products/emax-eco-ii-2807-stator-for-7-propeller-freestyle-heavy-lifter-and-long-range-crafts-1300kv) and [B&H](https://www.bhphotovideo.com/c/product/1818744-REG/emax_eco228071300_eco_ii_2807_brushless.html) |
| **[BrotherHobby Avenger 2806.5 1300KV](https://www.racedayquads.com/products/brotherhobby-avenger-2806-5-1300kv)** | 41 g **with** leads [R] | no thrust table found; 5.62 g/W maximum [[R](https://www.progressiverc.com/products/brotherhobby-avenger-2806-5-1300kv-brushless-motor)] | $32.49 at RDQ, in stock; $29.99 at [Rotor Riot](https://rotorriot.com/products/2806-5-1300-kv-motor-avenger-brotherhobby) |
| [T-Motor F90 2806.5 1300KV](https://www.ligpower.com/product/f90-fpv-motor.html) | 46.6 g with cable [M] | 2,117 g (7042-2), 2,361 g (HQ 7x4x3) [M] | $35.99 to $37.99, out of stock at US shops; $29.90 from the maker, stock unclear |
| [iFlight XING2 2809 1250KV](https://pyrodrone.com/products/iflight-xing2-2809-1250kv-brushless-cinelifter-motor) | 60.7 g with leads [R] | table not captured; 1,145 W peak | $46.99, in stock at Pyrodrone |
| [T-Motor CINE66 2812 925KV](https://www.ligpower.com/product/cine66-fpv-motor.html), for 8-inch | 76.4 g [M] | 2,451 g (HQ 8x4x3) [M] | $45.90 |

AOS RC, an independent tester, [describes](https://www.aos-rc.com/recommended-parts/7in-freestyle-long-range) the EMAX as strong for the money but heavy, and recommends 1300KV on 6S for this class [T].

The Avenger would save 52 g for a set of four. That cuts hover power from 236 to about 223 W and adds about one minute on Li-ion [C]. It costs $42–52 more, and I found no thrust table for it.

### Power at equal thrust

| Motor and prop (all 6S) | Prop, in | W at 300 g | W at 340 g | W at 400 g | W at 1,000 g | g/W at 340 g | Max thrust, g |
|---|--:|--:|--:|--:|--:|--:|--:|
| [T-Motor Cine60 6S, T6143-3](https://www.ligpower.com/product/cine-60-6-inch-cinematic-fpv-motor.html) | 6.0 | 59.9 | 70.4 | 87.4 | 303 | 4.8 | 1,789 |
| [T-Motor F90 1300KV, Gemfan 7042-2](https://www.ligpower.com/product/f90-fpv-motor.html) | 7.0 | 38.5 x | 46.1 | 57.8 | 221 | 7.4 | 2,117 |
| [T-Motor F90 1300KV, HQ 7x4x3](https://www.ligpower.com/product/f90-fpv-motor.html) | 7.0 | 39.8 x | 48.0 x | 60.7 | 227 | 7.1 | 2,361 |
| [**EMAX 2807 1300KV, Gemfan 7042-2**](https://www.rotorama.com/assets/docs/af1a6b7b7aa519058f4be979a30a3bcb/46221-1/emax-eco-ii-2807-1300kv-manual-en.pdf) | 7.0 | 43.8 x | 52.8 x | 67.4 x | 266 x | 6.4 | 2,190 |
| [**EMAX 2807 1300KV, HQ 7x3.5x3**](https://www.rotorama.com/assets/docs/af1a6b7b7aa519058f4be979a30a3bcb/46221-1/emax-eco-ii-2807-1300kv-manual-en.pdf) | 7.0 | 43.8 x | 52.8 x | 67.4 x | 266 x | 6.4 | 2,580 |
| [Hobbywing 2807SL 1300KV, HQ 7x3.5x3](https://www.hobbywing.com/en/uploads/file/20250207/99e1bcc7d91785b4c03d1186798c1bbb.pdf) | 7.0 | 44.9 x | 54.2 x | 69.2 x | 246 | 6.3 | 2,824 |
| [iFlight XING 2806.5 1300KV, Gemfan 7040-3](https://www.rotorama.com/assets/docs/ec9ffd2b01314ef43cfd180d59f13ec6/46245-1/iflight-xing-2806.5-1300kv-manual-en.pdf) | 7.0 | 49.9 x | 60.3 x | 76.9 x | 266 | 5.6 | 1,159 |
| [T-Motor V2808 1300KV, Gemfan 7040-3](https://www.ligpower.com/product/v2808-fpv-motor.html) | 7.0 | 75.2 | 84.8 | 100 | 299 | 4.0 | 2,467 |
| [T-Motor 2812 900KV, 7.5x4.6x3](https://uav-en.tmotor.com/2026/fpv-propellers_0228/1361.html) | 7.5 | 43.9 | 51.0 | 62.3 | 212 | 6.7 | 2,400 |
| [T-Motor 2807 1250KV, 7.5x4.6x3](https://uav-en.tmotor.com/2026/fpv-motor_0126/1333.html) | 7.5 | 46.3 | 54.8 | 67.9 | 249 | 6.2 | 2,178 |
| [T-Motor F100 1100KV, HQ 8x4.5x3](https://www.ligpower.com/product/f100-fpv-motor.html) | 8.0 | 34.4 x | 41.5 x | 52.9 x | 224 | 8.2 | 2,597 |
| [T-Motor CINE66 925KV, HQ 8x4x3](https://www.ligpower.com/product/cine66-fpv-motor.html) | 8.0 | 46.9 x | 56.6 x | 72.2 x | 229 | 6.0 | 2,451 |
| [T-Motor 2812 1155KV, 8x5x3](https://uav-en.tmotor.com/2026/fpv-propellers_0228/1362.html) | 8.0 | 51.5 | 60.1 | 72.2 | 224 | 5.7 | 3,801 |
| [T-Motor 2810 900KV, 9.5x5x3](https://uav-en.tmotor.com/2026/fpv-motor_0126/1334.html) | 9.5 | 36.7 | 43.2 | 53.5 | 195 | 7.9 | 2,345 |

- **EMAX rows are extrapolated.** The maker publishes only 1,100 g and full-throttle points, and the 1,100 g figures are identical for both props, so they may not be separate tests.
- **Planning curve.** I used the T-Motor 2807 1250KV table instead. It has the same stator size and data down to 39 g. I raised its power by 7.1% to go from its 7.5-inch prop to 7.0 inches. The result is 58.7 W at 340 g (5.8 g/W). At 1,100 g it is within 1% of EMAX's own figure.
- **The F90 figures look optimistic** at low throttle (§6). Do not plan on 7 g/W or more.
- **6-inch** needs about 20% more power than the planning curve at 340 g. It only makes sense for a smaller frame.
- **8-inch** is not a clear win. Results run from 29% less to 2% more power, and the best one is extrapolated. At equal efficiency the larger disc saves 12.5%. Motors that are 13–25 g heavier each, plus a frame about 35 mm longer, cancel most of that [C]. The 9.5-inch row, 26% less, shows what a real step would take.

### Props

| Prop | Mass | Price for 4 | Use |
|---|---|---|---|
| **Gemfan 7042 2-blade** | [5.5 g](https://www.gemfanhobby.com/7042-flash-pc-2-blade.html) [M] | [$4.99](https://www.racedayquads.com/products/gemfan-flash-7042-bi-blade-7-prop-4-pack-choose-your-color) | Endurance. 1–5% less power than HQ 7x4x3 on the same motor up to 1,800 g |
| **HQ 7x3.5x3** | [7.8 g](https://www.getfpv.com/hqprop-dp-7x3-5x3-v1s-pc-propeller-set-of-4-black.html) (V1S) or [8.8 g](https://www.hqprop.com/https-hqprop-7x35x3-light-grey-2cw2ccw-poly-carbonate-p0320.html) | [$4.99](https://pyrodrone.com/products/hqprop-7x3-5x3-light-grey-2cw-2ccw-poly-carbonate) | Wind. 18% more peak thrust than the 7042 on the EMAX. AOS RC's best all-rounder, with low vibration [T] |
| Gemfan LR 7035 2-blade | [6.5 g](https://www.gemfanhobby.com/lr-7035-pc-2-blade-m5.html) [M]; shops list 4.2 g | $3.29 to $4.99 | AOS RC's long-range pick. Efficient, less peak thrust [T] |

### Wind and altitude

Momentum-theory estimate for Dragon-L, using the drag area of 0.030 m² from the simulator file, which is itself an estimate [C]:

| Steady wind, m/s | Lean angle | Total thrust, g | Power at 1,239 g, W | Minutes on 97.2 Wh | Power at 1,350 g, W |
|--:|--:|--:|--:|--:|--:|
| 0 | 0° | 1,239 | 236 | 20 | 264 |
| 10 | 9° | 1,253 | 209 | 22 | 233 |
| 15 | 19° | 1,309 | 264 | 18 | 284 |
| 20 | 31° | 1,448 | 411 | 11 | 426 |

A steady 10–15 m/s wind costs little, because the moving air reduces induced power. Above 15 m/s, drag takes over quickly. The repository's sizing model treats phone and rotor drag separately and is more cautious: 42° of lean and 445 W at 20 m/s. Both stay well inside the 3.2 kgf sustained limit.

**Lean angle, not thrust, sets the limit.** With my data, that model lets Dragon-L on Li-ion hold up to 21 m/s before it reaches the 45° lean limit in its file. That is only about 1 m/s above the gust requirement. Dragon-S on Li-ion holds about 11 m/s at its 30° limit [C].

Thin air matters on hikes. Changes against sea level [C]:

| Place | Air density, kg/m³ | Hover power | Max thrust, motor-limited | Max thrust, battery-limited |
|---|--:|--:|--:|--:|
| Sea level, 15 °C | 1.23 | 0% | 0% | 0% |
| Las Vegas, 610 m, 40 °C | 1.05 | +8% | −14% | −5% |
| 1,500 m, 25 °C | 0.99 | +11% | −19% | −7% |
| 2,500 m, 15 °C | 0.90 | +16% | −26% | −10% |
| 3,500 m, 5 °C | 0.82 | +22% | −33% | −12% |

## 6. How far to trust the bench tables

**Method.** I normalised each table to 1.225 kg/m³ using the listed test temperature, or 25 °C where none was given, and interpolated between rows. Hover power for the whole aircraft is four motors × 1.10 + avionics. The 1.10 covers frame blockage, wiring losses and attitude corrections. Avionics with servos are 5 W on Dragon-S and 8 W on Dragon-L. All three are [E].

| Case | Dragon-S | Dragon-L |
|---|---|---|
| Plan | Halfway between the open and ducted Cine35 curves, × 1.10 | T-Motor 2807 curve scaled to 7.0 inches, × 1.10 |
| Best | Full duct, no installation loss | F90 with 7042-2, × 1.05 |
| Worst | Open props, × 1.10 | Plan + 15%, where the least efficient reference aircraft lands |

**Problems found in the sources**

| Issue | What I did |
|---|---|
| T-Motor's 2026 motor pages (2807, 2810, 2812) appear to list **shaft** power, not battery power, so their g/W looks about 1.5 times too good at hover. Its propeller pages list battery power | Used volts × amps for the motor pages. The two 2812 sets in §11 come from propeller pages |
| The F90 tables show an overall efficiency of 0.51–0.54 at 340 g. Eight other 7 to 7.5-inch tables give 0.29–0.47 | Used the F90 only as the best case |
| The F2004 1700KV table's rpm does not fit its thrust: the thrust coefficient is a third below that of the same-named prop on the F1404 | Used its thrust and watts, not its rpm |
| An [independent F90 test](https://database.tytorobotics.com/tests/xmre/tmotor-f90-1300kv-with-gemfan-7042x2) gives half the expected thrust per rpm. Cause unknown, perhaps an inverted prop | Rejected |
| Many retailer pages quote one peak g/W figure with no prop or throttle | Ignored |

Overall efficiency here means ideal induced power divided by electrical power.

**Cross-check against complete aircraft.** These are makers' claims, so they lean optimistic.

| Aircraft | Takeoff, g | Pack, Wh | Claimed min | Average W if 90% is used | g/W | Scaled to our drone |
|---|--:|--:|--:|--:|--:|--:|
| [T-Motor Cine35 test craft](https://www.ligpower.com/product/cine-35-cinewhoop-motor.html), frame not stated | 520 | 30.0 | 15 | 108 | 4.8 | 121 W at 560 g |
| Same, 6S 3000 mAh pack | 634 | 64.8 | 28 | 125 | 5.1 | 104 W at 560 g |
| Same, 160 g payload | 680 | 30.0 | 10 | 162 | 4.2 | 121 W at 560 g |
| [DJI Avata 2](https://www.dji.com/avata-2/specs), ducted, hover | 377 | 31.7 | 21 | 82 | 4.6 | 124 W at 560 g |
| [T-Motor Cine60 test craft](https://www.ligpower.com/product/cine-60-6-inch-cinematic-fpv-motor.html), 6 in | 940 | 108.0 | 40 | 146 | 6.4 | 215 W at 1,350 g |
| [iFlight Chimera7 Pro V2](https://shop.iflight.com/Chimera7-Pro-V2-6S-O4-HD-Pro2259), 7.5 in, hover | 1,621 | 172.8 | 30 | 311 | 5.2 | 253 W at 1,350 g |
| [iFlight CineLR 7](https://iflighteurope.com/products/cinelr-7-6s-o4-hd?shpxid=10c13470-f166-461b-a884-66483b81f07e), 7.5 in, hover | 1,628 | 172.8 | 25 | 373 | 4.4 | 302 W at 1,350 g |
| [DJI Air 2S](https://www.bhphotovideo.com/c/product/1632435-REG/dji_cp_ma_00000354_01_air_2s_drone.html), 7.2 in [E], hover | 595 | 40.4 | 30 | 73 | 8.2 | 256 W at 1,350 g |

- **Dragon-L:** the plan of 264 W at 1,350 g sits inside the references' 215 to 302 W.
- **Dragon-S:** the plan of 145 W at 560 g is above all four references (104 to 124 W). The Avata 2 has full ducts, and T-Motor does not state its test craft's frame or whether it hovered. So the claims may be optimistic, or my plan cautious. Treat 126 W, my ducted best case, as reachable and 145 W as safe.

**Three further checks**

- **Bench against flight.** T-Motor publishes flight times for test craft with its Cine35 and Cine60 motors. If the packs were flown to empty, average flight power was 0.92 to 1.16 times the bench figure in seven tests (mean 1.06) [C]. That takes the ducted table for the Cine35. My 1.10 factor falls inside the range.
- **Independent model.** The repository's sizing model, loaded with the §2 blocks and overrides, gives hover power within 1% of mine for the three recommended cases. Its sustained T/W is 4–7% lower because it assumes a half-used pack.
- **Hover throttle.** ArduPilot's [7-inch reference build](https://discuss.ardupilot.org/t/arducopter-7-long-range-standard-build/77368) lists `MOT_THST_HOVER` = 0.14 [T]. Dragon-L at 1,239 g with 8.8 kgf of motor thrust also gives 0.14.

**Hover power and time at the weights in the brief** (LiPo: 4S 1300 and 6S 2200 mAh. Li-ion: 43.2 and 97.2 Wh) [C]:

| Drone | AUW, g | Thrust per motor, g | Hover W, plan (range) | g/W, whole aircraft | Minutes, LiPo | Minutes, Li-ion |
|---|--:|--:|--:|--:|--:|--:|
| Dragon-S | 480 | 120 | 120 (103 to 127) | 4.0 | 8 | 17 |
| Dragon-S | 540 | 135 | 139 (120 to 146) | 3.9 | 7 | 15 |
| Dragon-S | 600 | 150 | 158 (137 to 166) | 3.8 | 6 | 13 |
| Dragon-L | 1,200 | 300 | 226 (170 to 259) | 5.3 | 10 | 21 |
| Dragon-L | 1,350 | 338 | 264 (200 to 302) | 5.1 | 9 | 18 |
| Dragon-L | 1,500 | 375 | 302 (230 to 346) | 5.0 | 8 | 15 |

## 7. Reference frames and builds

### Frames

| Frame | Diagonal | Mass | Main plate or arm | Price |
|---|---|---|---|---|
| [BetaFPV Pavo35](https://pyrodrone.com/products/betafpv-pavo35-brushless-3-5-whoop-quadcopter-frame) with ducts | 148 mm | 113.9 g | 3 mm top, 1.5 mm bottom | $59.99 |
| [GEPRC CL35 V2](https://usa.banggood.com/Geprc-CL35-V2-142mm-Wheelbase-3_5-Inch-CineWhoop-Frame-Kit-Support-DJI-O3-Air-Unit-for-Cinelog35-V2-RC-Drone-FPV-Racing-p-1986745.html?akmClientCountry=America) with ducts | 142 mm | 133.7 g | 3.5 mm | $66.49 |
| [SpeedyBee Bee35](https://wrekd.com/products/speedybee-bee35-cinewhoop-3-5-micro-frame-kit-choose-version) with ducts | 153 mm | 138 g | 3.5 mm top, 2 mm bottom | $45.99 |
| [AxisFlying C35 V2](https://shop.addictiverc.com/products/axisflying-cineon-c35-v2-3-5inch-cinewhoop-frame-kit) with ducts | 152 mm | 140.7 g | not captured | $52.00 |
| [ButterFPV FR7 V6](https://butterfpv.com/products/fr7-7-inch-long-range-fpv-frame-v6), 7-inch | not captured | 185 g | two 30.5 mm stack mounts | $69.99 |
| [HGLRC MY7](https://www.fpv24.com/en/hglrc/hglrc-my7-7-inch-long-range-fpv-frame-kit), 7-inch | 335 mm | 217 g | 6 mm | €35.90 |
| [AOS UL7 V5](https://www.aos-rc.com/designs/aos-ul7-v5), 7-inch | 312 mm | 230 g | 3 mm in the extract; verify | $120 |
| [AOS 7 O3](https://www.diyfpv.com/product/aos-7-o3-7-long-range-fpv-drone-frame-kit), 7-inch | 313 mm | about 230 g | 8 mm | $69.99 to $154.99 |
| [GEPRC MOZ7](https://geprc.com/product/gep-moz7-frame/), 7-inch | 320 mm | 310 g | 6 mm, 30.5 mm stack | not captured |

### Complete aircraft

| Aircraft | Mass without battery | Flight time |
|---|---|---|
| [BetaFPV Pavo35](https://oscarliang.com/betafpv-pavo35/) | 238 g, no video unit | 6–12 min claimed, about 4 min in review [T] |
| [GEPRC Cinelog35 V2](https://geprc.com/product/geprc-cinelog35-v2-hd-o3-fpv-drone/) | 264–286 g | 5–8.5 min claimed |
| [AxisFlying C35 V3](https://blog.unmanned.tech/axisflying-cineon-35-v3-review/) | 345 g | 4–5 min in review [T] |
| [GEPRC Cinebot35 O4 Pro](https://www.unmannedtechshop.co.uk/blogs/knowledge-base/geprc-cinebot35-o4-pro-cinewhoop-review) | 391 g | 10–11 min claimed, 5–8 min in review [T] |
| [Budget 7-inch build](https://oscarliang.com/150-dollar-7inch-fpv-drone/) | 473 g | 18.7 min in light wind, 14.5 min in 27 km/h wind [T]. 6S 4000 mAh Li-ion listed |
| [GEPRC MK5D-LR7](https://newbeedrone.com/products/geprc-mk5d-lr7-hd-o3-long-range-fpv) | 585 g | not captured |
| [iFlight Chimera7 ECO](https://shop.iflight.com/Chimera7-ECO-6S-Pro2066) | 660 g | 30 min hover claimed, 6S 8000 mAh |
| [GEPRC MOZ7 V2](https://oscarliang.com/geprc-moz7-v2/) | 782 g listed, **about 843 g measured** [T] | Just under 16 min over 15 km, 6S 6000 mAh Li-ion [T] |

Reviewers get roughly half the claimed cinewhoop times. The MOZ7 weighed about 60 g more than its listing, so leave a mass margin.

### Geometry notes [C]

- **Dragon-S rings:** 90 mm prop + 1.5 mm gap + 1.5 mm wall gives a 96 mm ring. At a 152 mm diagonal the motors are 107.5 mm apart and the aircraft is about 204 mm wide, so it fits the 215 mm footprint.
- **Dragon-S phone placement:** at that diagonal, neighbouring discs are only 17.5 mm apart. A phone lying flat over the centre would cover 21–27% of every disc (iPhone 17 Pro to 17 Pro Max). Mount it upright, or well clear of the discs.
- **Dragon-L phone placement:** at a 300 mm diagonal a flat phone covers only 1–2% of each disc, so its position can be chosen for balance and camera view.

## 8. Batteries

Hover figures use the dry masses in §12 plus a 206 g phone. I count 80% of the printed watt-hours as usable. Ranges run from my worst to my best power case. LiPo current ratings are inflated, so I used only part of the label value [E].

### Dragon-S (4S)

| Pack | Product | Mass, g | Wh | Sustained A assumed | AUW, g | Hover W | Hover min | Sustained g per motor | T/W | Price, stock |
|---|---|--:|--:|--:|--:|--:|--:|--:|--:|---|
| 4S LiPo 850 mAh 70C | [CNHL MiniStar](https://chinahobbyline.com/products/cnhl-ministar-series-850mah-14-8v-4s-70c-lipo-battery-with-xt60-plug) | 110 | 12.6 | 30 (half of label) | 580 | 152 | **4** (4 to 5) | 328 | 2.3 | $22.99 Pyrodrone |
| **4S LiPo 1300 mAh 100C** | [CNHL Black](https://www.racedayquads.com/products/cnhl-black-series-14-8v-4s-1300mah-100c-lipo-battery-xt60) | 163 | 19.2 | 65 (half of label) | 633 | 169 | **5** (5 to 6) | 547 | 3.5 | $17.99 RDQ, in stock |
| 4S LiPo 1500 mAh 130C | CNHL Black V2 | 164 | 22.2 | 75 (capped at 50C) | 634 | 169 | **6** (6 to 7) | 600 | 3.8 | $35.98 a pair, CNHL |
| 3S1P 18650 3000 mAh, 45 A | mass scaled from the 4S pack [E] | 157 | 32.4 | 45 (label) | 627 | 167 | **9** (9 to 11) | 319 | 2.0 | not looked up |
| 4S1P 18650 P30B 3000 mAh | [Flywoo](https://flywoo.net/products/flywoo-explorer-molicell-p30b-18650-4s1p-3000mah-lionpack-battery) | 196.5 | 43.2 | 30 (cell rating) | 666 | 180 | **12** (11 to 13) | 307 | 1.8 | $39.99 |
| **4S1P 18650 V45 3000 mAh** | [Auline](https://www.getfpv.com/auline-18650-v45-4s-3000mah-14-8v-45a-li-ion-battery-xt30.html) | 208 | 43.2 | 45 (label) | 678 | 184 | **11** (11 to 13) | 393 | 2.3 | $54.99 GetFPV, in stock |
| 4S1P 21700 P45B 4500 mAh | [Flywoo](https://flywoo.net/products/flywoo-explorer-molicell-p45b-21700-4s1p-4500mah-lionpack-battery) | 294 | 64.8 | 45 (cell rating) | 764 | 215 | **14** (14 to 17) | 396 | 2.1 | $33.99 to $49.99 |

**Pick the 45 A Li-ion pack.** It doubles the LiPo's flight time for 45 g more. The P30B version is cheaper, but its 30 A limit leaves only about 307 g of sustained thrust per motor, well below the 400 g target. The V45 pack reaches about 393 g, just short of it. A 21700 pack adds three minutes but takes the drone to 764 g. The [Auline pack](https://www.racedayquads.com/products/auline-18650-v45-4s-3000mah-14-8v-45a-li-ion-battery-xt30) is listed at 208 g [R].

A 3S pack saves about 50 g but has less power available, and 3000KV is then too slow for good thrust. I would not use it.

### Dragon-L (6S)

| Pack | Product | Mass, g | Wh | Sustained A assumed | AUW, g | Hover W | Hover min | Sustained g per motor | T/W | Price, stock |
|---|---|--:|--:|--:|--:|--:|--:|--:|--:|---|
| 6S LiPo 2200 mAh 40C | [CNHL](https://chinahobbyline.com/products/cnhl-2200mah-22-2v-6s-40c-lipo-battery-with-xt60-plug-gl-warehouse), listed 347 g, a reviewer weighed 382 g | 382 | 48.8 | 62 (70% of label) | 1,187 | 223 | **11** (9 to 14) | 1,078 | 3.6 | $21.44 to $25.99 |
| **6S LiPo 2200 mAh 70C** | [CNHL G+Plus](https://chinahobbyline.com/products/cnhl-gplus-series-2200mah-22-2v-6s-70c-lipo-battery-with-xt60-plug) | 349 | 48.8 | 92 (60% of label) | 1,154 | 215 | **11** (10 to 15) | 1,321 | 4.6 | $27.99, global warehouse only |
| 6S LiPo 3300 mAh 40C | [CNHL](https://chinahobbyline.com/products/cnhl-3300mah-22-2v-6s-40c-lipo-battery-with-xt60-plug) | 535 | 73.3 | 92 (70% of label) | 1,340 | 261 | **13** (12 to 18) | 1,321 | 3.9 | $44.99, out of stock |
| **6S1P 21700 P45B 4500 mAh** | [Flywoo](https://flywoo.net/products/flywoo-explorer-molicell-p45b-21700-6s1p-4500mah-lionpack-battery) | 434 | 97.2 | 45 (cell rating) | 1,239 | 236 | **20** (17 to 26) | 806 | 2.6 | $49.99, 3 left; $59.99 Defiance RC, sold out |
| 6S1P 21700 P50B 5000 mAh | [WREKD](https://wrekd.com/products/6s1p-21-6v-molicel-p50b-5000mah-li-ion-battery-pack) | 450 | 108.0 | 60 (cell rating) | 1,255 | 240 | **22** (19 to 29) | 950 | 3.0 | $126.00 |
| 6S2P 21700 P50B 10,000 mAh | [WREKD](https://wrekd.com/products/6s2p-21-6v-molicel-p50b-10000mah-li-ion-battery-pack?shpxid=8fe0efb9-f15d-4453-97a8-ac73b1ca29ec) | 900 | 216.0 | 120 (cell rating) | 1,705 | 356 | **29** (25 to 38) | 1,398 | 3.3 | $252.00 |

**Carry one P45B Li-ion pack and one or two 70C LiPos.** Use Li-ion for normal filming and LiPo for gusty days. Supply of the 6S1P pack is thin. Flywoo has started shipping it with BAK P45D cells rated at 60 A, which would raise T/W to about 3.1. The [Auline S70](https://www.racedayquads.com/products/auline-21700-s70-4500mah-6s-22-2v-70a-li-ion-battery-xt60) (428 g, $99.99) and [Upgrade Energy](https://www.progressiverc.com/products/upgrade-energy-dark-lithium-red-6s-4500mah-li-ion-battery) (428 g, $124.99) equivalents were both out of stock.

### Usable energy

| Cell | Capacity at load, to 2.5 V | Cold |
|---|---|---|
| [Molicel P45B](https://cdn03.plentyone.com/i9a0e0hd8l6w/frontend/Datenblaeter/Molicell/INR21700P45B/p45b-datasheet.pdf), 16.2 Wh, 70 g [M] | 4.15 Ah at 10 A, 4.10 Ah at 20 A (minimum values) | 3.85 Ah at 0 °C, 3.60 Ah at −20 °C |
| [Molicel P50B](https://www.dnkpower.com/wp-content/uploads/2024/11/Molicel-INR21700P50B.pdf), 18.0 Wh, 71 g [M, mass R] | 4.66 Ah at 10 A, 4.60 Ah at 20 A | not captured |
| [Molicel P30B](https://www.molicel.com/inr-18650-p30b/), 10.8 Wh, 48 g [M] | not captured | not captured |

- **Li-ion:** at hover current about 92% of the rated amp-hours is available, at slightly under nominal voltage. Keeping a 10% reserve leaves about 80% of the printed watt-hours [C].
- **LiPo:** the common hobby rule is to use no more than 80%, to protect the pack [T].

### Air travel

- [Up to 100 Wh](https://www.faa.gov/hazmat/packsafe/airline-passengers-and-batteries): allowed for personal use with no FAA quantity limit. Spares go in the cabin. Airlines may be stricter [G].
- 101–160 Wh: needs airline approval, and at most two spares [G].
- Above 160 Wh: not allowed on passenger aircraft [G]. This rules out any 6S2P pack.
- A pack sold as 22.2 V and 4500 mAh may be labelled 99.9 Wh, which still passes.

### Phone mass

Against the 206 g assumed here, a 165 g phone adds about a minute of Li-ion hover time to either drone. A 249 g phone, the heaviest in the [avionics report](avionics-and-prior-art.md), costs about a minute [C].

### Clip-on battery for the phone

I advise against it. At an assumed 120 g [E], it raises hover power by 23% on Dragon-S and 13% on Dragon-L [C].

## 9. Charging without a laptop

All of these have their own screen and buttons. USB-C input needs a wall adapter of 100 W or more and a 5 A cable, about $45 together [E].

| Charger | Mass | Cells | USB-C input | Price |
|---|---|---|---|---|
| **[ISDT 608PD](https://oscarliang.com/isdt-608pd-charger/)** | 85 g | 1–6S | 100 W (one shop says 140 W) | [$36.99](https://www.progressiverc.com/products/isdt-608pd) to [$42.99](https://pyrodrone.com/products/isdt-608pd-dc-240w-10a-lipo-1-6s-usb-c-universal-pocket-charger) |
| [HOTA T6](https://www.racedayquads.com/products/hota-t6-pd-15a-1-6s-ac-dc-smart-charger) | 93 g | 1–6S | 90 W | $44.49 at RDQ, $49.99 at Pyrodrone, both in stock |
| [SkyRC B6neo+](https://skyrc.com/b6neo+) | not captured | 1–6S | up to 126 W with a 140 W adapter | about $39.99 |
| [SkyRC B6neo](https://oscarliang.com/skyrc-b6neo-lipo-charger/) | 82 g | 1–6S | 80 W claimed, **51 W measured** [T] | $39.99 to $49.99 |
| [ToolkitRC M4 Pocket](https://oscarliang.com/toolkitrc-m4-pocket/) | about 82 g | **4S maximum** | 80 W | $35.99. Cannot charge Dragon-L |

On a 100 W adapter, expect about 75 minutes for the 97 Wh pack from 20% and about 60 minutes for the 43 Wh pack [E]. The 608PD, T6 and B6neo also take DC input, so a car's 12 V supply should work with the right lead. Check the input range first [E].

## 10. Where to buy, and what could go wrong

| Shop | Best for |
|---|---|
| EMAX USA, Pyrodrone, B&H | EMAX motors |
| RaceDayQuads, GetFPV | Batteries, props, chargers, Avenger motors |
| Rotor Riot | T-Motor F2004, Avenger |
| Flywoo, WREKD, Defiance RC | Li-ion packs |
| CNHL | LiPo packs. Check that the listing ships from the US |

**Tariffs and rules**

- **Drone components:** [25% from 9 February 2027](https://www.whitehouse.gov/wp-content/uploads/2026/08/Annex-III.pdf) when imported for use in drones. The list includes propellers, Li-ion batteries and speed controllers [G]. I could not confirm the tariff lines for motors.
- **Chinese goods:** a [proposal reported in November](https://dronexl.co/2026/11/25/trump-china-tariffs-dji-drones-batteries-motors-section-301/) would put small DC motors and most Li-ion batteries at 20%, on top of existing duties. Comments close 5 January 2027 and no start date is set [T].
- **FCC Covered List:** it blocks new radio authorisations for foreign drone parts. It [does not ban buying or using](https://www.fcc.gov/covered-list-faqs-uas-and-uas-critical-components) parts that never needed one, such as generic batteries [G]. I read motors and props the same way, but the FAQ does not name them.
- **Prices are already moving.** GetFPV's [tariff page](https://www.getfpv.com/tariff), updated 21 April 2026, announces higher prices on affected items and a free-shipping minimum of $199, up from $99 [R].

**Stock problems seen**

- T-Motor F90, T-Motor Cine35 and several other 3.5-inch cinewhoop motors were sold out.
- Gemfan D90S-3 T-mount props were out at two of three shops. Order props first, and accept HQ DT90x3.
- Every 6S1P 4500 mAh Li-ion pack I found was sold out or nearly so.
- Batteries ship by ground only, so a traveller needs an address that works for about a week [E].

## 11. Raw test data

251 rows in 37 sets. Empty fields were not captured. `listed_g_per_W` is the maker's figure. Where `power_W` is empty, multiply volts by amps if both are listed; otherwise divide thrust by `listed_g_per_W`. `tm2807_1250_7546` and `tm2810_900_955` are left blank on purpose, because the watts listed there appear to be shaft power. Set `tyto_f90` is the rejected test. `mid` is an EMAX part-throttle point with no throttle given.

Some values with no test temperature on the page are entered as 25 °C. Blade counts for `xing1404_4030`, `f2004_1700_4023`, `f2004_3000_4023` and `emax2004_5in_4s` are assumed.

| set | Motor and prop | Prop, mm | Blades | Air, °C | Source |
|---|---|--:|--:|--:|---|
| `c35_d90_open` | Cine35 2004.6 2100KV, GF D90-3, no frame | 90 | 3 | 25 | [link](https://www.ligpower.com/product/cine-35-cinewhoop-motor.html) |
| `c35_d90_duct` | Cine35 2004.6 2100KV, GF D90-3, in Oddity duct frame | 90 | 3 | 25 | [link](https://www.ligpower.com/product/cine-35-cinewhoop-motor.html) |
| `c35_hq_open` | Cine35 2004.6 2100KV, HQ DT90x3 (T90-3), no frame | 90 | 3 | 25 | [link](https://www.ligpower.com/product/cine-35-cinewhoop-motor.html) |
| `c35_hq_duct` | Cine35 2004.6 2100KV, HQ DT90x3 (T90-3), in Oddity duct frame | 90 | 3 | 25 | [link](https://www.ligpower.com/product/cine-35-cinewhoop-motor.html) |
| `c35_dt5_open` | Cine35 2004.6 2100KV, GF DT90-5 (5-blade), no frame | 90 | 5 | 25 | [link](https://www.ligpower.com/product/cine-35-cinewhoop-motor.html) |
| `emax2004_3520_6s` | EMAX ECO II 2004 3000KV, GF3520-3, 22.2 V | 89 | 3 | 25 | [link](https://www.rotorama.com/assets/docs/8d174e681997ba83d9a4f01c556df0d1/46711-1/emax-eco-ii-2004-3000kv-manual-en.pdf) |
| `p1604_3800_4s` | T-Motor P1604 3800KV, GF3520-3, 4S | 89 | 3 | 25 | [link](https://www.ligpower.com/product/p1604-fpv-motor.html) |
| `p1604_2850_6s` | T-Motor P1604 2850KV, GF3520-3, 6S | 89 | 3 | 25 | [link](https://www.ligpower.com/product/p1604-fpv-motor.html) |
| `emax2004_5in_4s` | EMAX ECO II 2004 3000KV, 5-inch prop (type not captured), 16 V | 127 | 3 | 25 | [link](https://www.rotorama.com/assets/docs/8d174e681997ba83d9a4f01c556df0d1/46711-1/emax-eco-ii-2004-3000kv-manual-en.pdf) |
| `c30_dt76` | Cine30 6S, HQ DT76-3, no frame | 76 | 3 | 25 | [link](https://www.ligpower.com/product/cine-30-3-inch-cinewhoop-motor.html) |
| `f2004_3000_d76` | T-Motor F2004 3000KV, GF D76-3, 4S | 76 | 3 | 8 | [link](https://www.ligpower.com/product/f2004-kv3000-fpv-motor.html) |
| `f2004_3000_t76` | T-Motor F2004 3000KV, HQ T76x3, 4S | 76 | 3 | 8 | [link](https://www.ligpower.com/product/f2004-kv3000-fpv-motor.html) |
| `emax2004_t3_6s` | EMAX ECO II 2004 3000KV, HQ T3x3x3, 22.2 V | 76 | 3 | 25 | [link](https://www.rotorama.com/assets/docs/8d174e681997ba83d9a4f01c556df0d1/46711-1/emax-eco-ii-2004-3000kv-manual-en.pdf) |
| `f2004_1700_4023` | T-Motor F2004 1700KV, GF4023-3, 6S | 102 | 3 | 8 | [link](https://www.ligpower.com/product/f2004-fpv-motor.html) |
| `f2004_3000_4023` | T-Motor F2004 3000KV, GF4023-3, 4S | 102 | 3 | 8 | [link](https://www.ligpower.com/product/f2004-kv3000-fpv-motor.html) |
| `f1404_4024` | T-Motor F1404 2900KV, GF4024-2, 4S | 102 | 2 | 25 | [link](https://fpv-db.com/motors/t-motor-f1404/) |
| `f1404_4023` | T-Motor F1404 2900KV, GF4023-3, 4S | 102 | 3 | 25 | [link](https://fpv-db.com/motors/t-motor-f1404/) |
| `xing1404_4030` | iFlight XING2 1404 3000KV, 4030 prop, 4S | 102 | 2 | 25 | [link](https://fpv-db.com/motors/iflight-xing2-1404/) |
| `emax2004_2400_4023` | EMAX ECO II 2004 2400KV, GF4023-3, 6S | 102 | 3 | 25 | [link](https://fpv-db.com/motors/emax-eco-ii-2004/) |
| `p1804_4023` | T-Motor P1804 2400KV, GF4023-3, 6S | 102 | 3 | 25 | [link](https://www.ligpower.com/product/p1804-fpv-motor.html) |
| `f90_7042` | T-Motor F90 2806.5 1300KV, GF7042-2 | 178 | 2 | 27 | [link](https://www.ligpower.com/product/f90-fpv-motor.html) |
| `f90_743` | T-Motor F90 2806.5 1300KV, HQ 7x4x3 | 178 | 3 | 27 | [link](https://www.ligpower.com/product/f90-fpv-motor.html) |
| `emax2807_7042` | EMAX ECO II 2807 1300KV, GF7042-2, 25.2 V | 178 | 2 | 25 | [link](https://www.rotorama.com/assets/docs/af1a6b7b7aa519058f4be979a30a3bcb/46221-1/emax-eco-ii-2807-1300kv-manual-en.pdf) |
| `emax2807_7353` | EMAX ECO II 2807 1300KV, HQ 7x3.5x3, 25.2 V | 178 | 3 | 25 | [link](https://www.rotorama.com/assets/docs/af1a6b7b7aa519058f4be979a30a3bcb/46221-1/emax-eco-ii-2807-1300kv-manual-en.pdf) |
| `tm2812_900_7546` | T-Motor 2812 900KV, 7.5x4.6x3 | 190 | 3 | 25 | [link](https://uav-en.tmotor.com/2026/fpv-propellers_0228/1361.html) |
| `tm2807_1250_7546` | T-Motor 2807 1250KV, 7.5x4.6x3 (W = V x I) | 190 | 3 | 25 | [link](https://uav-en.tmotor.com/2026/fpv-motor_0126/1333.html) |
| `v2808_7040` | T-Motor VELOX V2808 1300KV, GF7040-3 | 178 | 3 | 25 | [link](https://www.ligpower.com/product/v2808-fpv-motor.html) |
| `xing2806_7040` | iFlight XING 2806.5 1300KV, GF7040-3 | 178 | 3 | 25 | [link](https://www.rotorama.com/assets/docs/ec9ffd2b01314ef43cfd180d59f13ec6/46245-1/iflight-xing-2806.5-1300kv-manual-en.pdf) |
| `hw2807_7353` | Hobbywing 2807SL 1300KV, HQ 7x3.5x3 | 178 | 3 | 25 | [link](https://www.hobbywing.com/en/uploads/file/20250207/99e1bcc7d91785b4c03d1186798c1bbb.pdf) |
| `v3008_7546` | T-Motor V3008 1155KV, T7546-3 | 190 | 3 | 25 | [link](https://store.tmotor.com/product/v3008-fpv-motor.html) |
| `tyto_f90` | Tyto user test, F90 1300KV, GF7042-2 (REJECTED) | 178 | 2 | 25 | [link](https://database.tytorobotics.com/tests/xmre/tmotor-f90-1300kv-with-gemfan-7042x2) |
| `cine60_6143` | T-Motor Cine60 6S, T6143-3 | 152 | 3 | 25 | [link](https://www.ligpower.com/product/cine-60-6-inch-cinematic-fpv-motor.html) |
| `v2808_1500_6143` | T-Motor VELOX V2808 1500KV, T6143-3 | 152 | 3 | 25 | [link](https://www.ligpower.com/product/v2808-fpv-motor.html) |
| `cine66_8040` | T-Motor CINE66 2812 925KV, HQ8040-3 | 203 | 3 | 25 | [link](https://www.ligpower.com/product/cine66-fpv-motor.html) |
| `f100_8045` | T-Motor F100 2810 1100KV, HQ8045-3 | 203 | 3 | 25 | [link](https://www.ligpower.com/product/f100-fpv-motor.html) |
| `tm2812_1155_853` | T-Motor 2812 1155KV, 8x5x3 | 203 | 3 | 25 | [link](https://uav-en.tmotor.com/2026/fpv-propellers_0228/1362.html) |
| `tm2810_900_955` | T-Motor 2810 900KV, 9.5x5x3 (W = V x I) | 241 | 3 | 25 | [link](https://uav-en.tmotor.com/2026/fpv-motor_0126/1334.html) |

```csv
set,throttle,thrust_g,current_A,voltage_V,power_W,rpm,listed_g_per_W
c35_d90_open,20,60,0.53,,13,9579,
c35_d90_open,30,126,1.27,,31,13997,
c35_d90_open,40,213,2.48,,60,18114,3.57
c35_d90_open,50,315,4.21,,101,21988,3.12
c35_d90_open,60,425,6.49,,155,25697,2.74
c35_d90_open,70,546,9.41,,225,29206,2.43
c35_d90_open,80,652,12.39,,296,32197,
c35_d90_open,100,863,20.03,,476,37527,
c35_d90_duct,20,62,,,11,,
c35_d90_duct,30,129,1.15,,28,14347,
c35_d90_duct,40,218,2.23,,54,18534,
c35_d90_duct,50,320,3.77,,90,22529,3.55
c35_d90_duct,60,433,5.72,,137,26394,
c35_d90_duct,80,663,10.59,,252,33205,
c35_d90_duct,100,883,16.69,,394,39162,
c35_hq_open,20,60,0.5,,12,,5.01
c35_hq_open,30,126,1.22,24.03,29,14051,4.3
c35_hq_open,40,215,2.46,,59,,3.65
c35_hq_open,50,320,4.28,,103,,3.11
c35_hq_open,60,432,6.64,,159,,2.72
c35_hq_open,70,554,9.81,,235,,2.36
c35_hq_open,80,665,13.11,,313,31503,
c35_hq_open,90,763,16.97,,404,33848,
c35_hq_open,100,868,21.38,,507,36002,
c35_hq_duct,30,131,1.19,24,28,14280,4.61
c35_hq_duct,40,219,2.34,,56,18379,
c35_hq_duct,50,325,4.04,,97,,3.37
c35_hq_duct,60,436,6.18,,148,,2.95
c35_hq_duct,70,558,9.02,,215,,2.6
c35_hq_duct,80,668,11.9,,282,31839,
c35_hq_duct,90,768,15.41,,364,34161,
c35_hq_duct,100,867,19.05,,448,36317,
c35_dt5_open,20,68,0.56,,13,9216,
c35_dt5_open,30,148,1.5,,36,13395,
c35_dt5_open,40,243,3.03,,73,17247,3.35
c35_dt5_open,50,355,5.28,,127,20735,2.8
c35_dt5_open,60,474,8.2,,196,23731,2.42
c35_dt5_open,70,592,11.87,,283,,2.09
c35_dt5_open,80,694,,,378,,
c35_dt5_open,100,843,,,576,,
emax2004_3520_6s,40,345,6.1,22.2,135,31500,2.55
emax2004_3520_6s,50,407,7.5,22.2,,,2.44
emax2004_3520_6s,60,414,8.1,22.2,,,2.3
emax2004_3520_6s,70,516,10.2,22.2,,,2.28
emax2004_3520_6s,80,582,11.1,22.2,246,,2.36
emax2004_3520_6s,90,603,11.8,22.2,262,,2.3
emax2004_3520_6s,100,636,12.4,22.2,275,,2.31
p1604_3800_4s,20,91.2,1.5,16.8,25.9,17311,3.52
p1604_3800_4s,40,202.2,4.6,16.7,76.6,25612,2.64
p1604_3800_4s,60,292.4,7.7,16.7,127.6,30693,2.29
p1604_3800_4s,80,380.5,11,16.6,182.5,35220,2.08
p1604_3800_4s,100,514.1,16.8,16.5,277.8,40750,1.85
p1604_2850_6s,20,104.1,1.4,25.2,35.4,19580,2.94
p1604_2850_6s,40,235.7,4.2,25.1,105.8,28437,2.23
p1604_2850_6s,60,349.7,7.2,25.1,179.9,34220,1.94
p1604_2850_6s,80,461.7,10.4,25,259.5,38863,1.78
p1604_2850_6s,100,618.8,15.8,24.9,394.6,44032,1.57
emax2004_5in_4s,40,378,6.7,16,107,,3.53
emax2004_5in_4s,50,477,9.9,16,158,,3.01
emax2004_5in_4s,90,1060,30.5,16,488,,2.17
emax2004_5in_4s,100,1170,31.6,16,506,,2.31
c30_dt76,10,13,0.15,,4,6350,3.64
c30_dt76,20,52,0.59,,14,12503,3.7
c30_dt76,30,110,1.45,,35,18020,3.17
c30_dt76,40,188,2.86,,69,23081,2.73
c30_dt76,50,280,5.05,,121,28074,2.31
c30_dt76,60,380,7.7,,184,32423,2.06
c30_dt76,70,469,10.93,,261,35838,1.8
c30_dt76,80,565,14.6,,348,39206,1.62
c30_dt76,90,647,18.82,,447,41937,1.45
c30_dt76,100,722,23.46,,556,44086,1.3
f2004_3000_d76,50,252.92,5.45,15.86,86.49,,2.92
f2004_3000_d76,55,293.93,6.99,15.82,110.54,,2.66
f2004_3000_d76,60,336.2,8.38,15.79,132.38,,2.54
f2004_3000_d76,65,379.7,9.55,15.77,150.51,,2.52
f2004_3000_d76,70,420.14,10.96,15.72,172.32,,2.44
f2004_3000_d76,80,527.04,14.96,15.65,234.14,,2.25
f2004_3000_d76,90,604.76,18.88,15.56,293.68,,2.06
f2004_3000_d76,100,794.52,26.55,15.43,409.71,,1.94
f2004_3000_t76,50,214.4,3.99,15.9,63.4,,3.38
f2004_3000_t76,55,261.45,5.26,15.87,83.43,,3.13
f2004_3000_t76,60,308.73,6.57,15.84,104.01,,2.97
f2004_3000_t76,65,355.65,7.84,15.82,123.94,,2.87
f2004_3000_t76,70,391.56,9,15.79,142,,2.76
f2004_3000_t76,80,504.09,12.38,15.72,194.74,,2.59
f2004_3000_t76,90,587.94,15.97,15.64,249.85,,2.35
f2004_3000_t76,100,767.72,22.61,15.56,351.87,,2.18
emax2004_t3_6s,40,300,5.9,22.2,131,,2.29
emax2004_t3_6s,50,364,7.7,22.2,171,,2.13
emax2004_t3_6s,60,378,8.3,22.2,184,,2.05
emax2004_t3_6s,100,561,12.7,22.2,282,,1.99
f2004_1700_4023,50,224.7,2.38,23.98,57.13,20595,3.93
f2004_1700_4023,60,321.74,4.29,,102.83,,
f2004_1700_4023,70,424.27,6.15,,147.05,,
f2004_1700_4023,80,555.63,9.27,,221.31,,
f2004_1700_4023,90,650.62,12.03,,286.57,,
f2004_1700_4023,100,857.41,18.19,23.77,432.37,,
f2004_3000_4023,50,281.13,4.94,15.91,78.51,,3.58
f2004_3000_4023,55,330.1,6.34,15.87,100.58,,3.28
f2004_3000_4023,60,382.64,7.73,15.84,122.42,,3.13
f2004_3000_4023,65,440.47,9.12,15.8,144.21,,3.05
f2004_3000_4023,70,479.7,10.41,15.78,164.21,,2.92
f2004_3000_4023,80,609.44,14.45,15.69,226.77,,2.69
f2004_3000_4023,90,695.66,18.29,15.61,285.51,,2.44
f2004_3000_4023,100,890.03,25.46,15.51,394.93,,2.25
f1404_4024,50,158.42,2.25,,,16242,4.19
f1404_4024,55,184.12,2.78,,,17406,3.94
f1404_4024,60,210.68,3.38,,,18446,3.71
f1404_4024,70,262.59,4.71,,,20469,3.32
f1404_4024,80,313.81,6.24,,,22153,3
f1404_4024,90,357.9,7.9,,,23547,2.7
f1404_4024,100,393.15,9.53,,,24573,2.46
f1404_4023,50,170.51,2.57,,,15090,3.95
f1404_4023,55,194.68,3.16,,,16226,3.67
f1404_4023,60,217.53,3.81,,,17046,3.41
f1404_4023,70,260.85,5.19,,,18686,3
f1404_4023,80,304.33,6.71,,,19992,2.71
f1404_4023,90,337.24,8.3,,,21052,2.43
f1404_4023,100,361.95,9.9,,,21765,2.19
xing1404_4030,50,186,2.4,,,,4.84
xing1404_4030,60,215,3.13,,,,4.29
xing1404_4030,70,269,4.51,,,,3.73
xing1404_4030,80,307,6.1,,,,3.15
xing1404_4030,90,362,9.4,,,,2.41
xing1404_4030,100,489,13.8,,,,2.22
emax2004_2400_4023,40,376,5.4,,,,2.9
emax2004_2400_4023,50,442,7.5,,,,2.46
emax2004_2400_4023,60,535,9.1,,,,2.45
emax2004_2400_4023,70,659,11.8,,,,2.33
emax2004_2400_4023,80,804,15.1,,,,2.22
emax2004_2400_4023,100,930,18.8,,451.2,,2.06
p1804_4023,20,81.1,0.9,24,22,,3.69
p1804_4023,40,198.4,3.3,24,77.9,,2.55
p1804_4023,60,294.2,6.5,23.9,154.3,,1.91
p1804_4023,80,454.8,10,23.8,237.8,,1.91
p1804_4023,100,618.8,15.3,23.8,364.4,,1.7
f90_7042,30,319.66,1.78,24.24,43.23,8506,7.39
f90_7042,40,552.09,3.86,24.2,93.35,10772,5.91
f90_7042,50,836.04,7.22,24.14,174.32,13240,4.8
f90_7042,60,1196.6,12.15,24.04,292.09,15407,4.1
f90_7042,70,1474.19,18.25,23.95,437.12,17166,3.37
f90_7042,80,1783.25,24.52,23.83,584.3,18809,3.05
f90_7042,90,1969.91,32.06,23.71,760.06,20211,2.59
f90_7042,100,2116.55,41.26,23.54,971.16,21357,2.18
f90_743,30,353.46,2.14,24.24,51.97,8192,6.8
f90_743,40,596.38,4.55,24.19,110.13,10488,5.42
f90_743,50,947.57,8.83,24.1,212.9,12801,4.45
f90_743,60,1290.19,14.27,24.01,342.61,14807,3.77
f90_743,70,1585.74,20.64,23.9,493.17,16402,3.22
f90_743,80,1865.32,27.73,23.78,659.4,17739,2.83
f90_743,90,2210.2,36.73,23.63,867.82,18865,2.55
f90_743,100,2360.61,45.11,23.48,1059.16,19617,2.23
emax2807_7042,mid,1100,12.4,25.2,312.48,15360,3.52
emax2807_7042,100,2190,47.9,25.2,1207,,1.81
emax2807_7353,mid,1100,12.4,25.2,312.48,14600,3.52
emax2807_7353,100,2580,47.1,25.2,1186.9,,2.17
tm2812_900_7546,30,286.08,1.68,25.189,42.31,5842,6.763
tm2812_900_7546,35,390.02,2.439,25.176,61.4,6739,6.353
tm2812_900_7546,40,500.85,3.345,25.157,84.14,7569,5.953
tm2812_900_7546,45,626.1,4.503,25.135,113.18,8409,5.532
tm2812_900_7546,50,763.5,5.901,25.107,148.16,9261,5.153
tm2812_900_7546,55,914.16,7.549,25.073,189.27,10100,4.83
tm2812_900_7546,60,1065.15,9.42,25.039,235.86,10851,4.516
tm2812_900_7546,70,1370.77,13.749,24.955,343.1,12303,3.995
tm2812_900_7546,80,1701.35,18.926,24.853,470.4,13648,3.617
tm2812_900_7546,90,2051.2,25.313,24.728,625.9,14924,3.277
tm2812_900_7546,100,2400.22,32.542,24.587,800.1,16105,3
tm2807_1250_7546,10,39,0.2,22.27,,2297,
tm2807_1250_7546,20,161,0.97,22.25,,4575,
tm2807_1250_7546,30,353,2.64,22.22,,6628,
tm2807_1250_7546,40,604,5.46,22.17,,8556,
tm2807_1250_7546,50,887,9.69,22.09,,10340,
tm2807_1250_7546,60,1183,14.64,22,,11890,
tm2807_1250_7546,70,1463,20.96,21.89,,13186,
tm2807_1250_7546,80,1739,28.24,21.75,,14333,
tm2807_1250_7546,90,1986,36.06,21.61,,15269,
tm2807_1250_7546,100,2178,44.32,21.46,,15966,
v2808_7040,20,180.5,2,25.2,51.1,7976,3.53
v2808_7040,40,600.9,6.5,25.1,163.8,12281,3.67
v2808_7040,60,1075.3,13.4,25,333.8,15926,3.22
v2808_7040,80,1807.7,27.9,24.8,690.7,19724,2.62
v2808_7040,100,2466.8,47.4,24.5,1160.6,23322,2.13
xing2806_7040,50,593,,,141.2,,4.2
xing2806_7040,60,856,,,224.6,,3.81
xing2806_7040,70,1159,,,324.4,,3.57
hw2807_7353,40,596,5.3,,128,10925,4.66
hw2807_7353,80,2053,28.6,,688,19433,2.98
hw2807_7353,90,2482,38.7,,930,21096,2.67
hw2807_7353,100,2824,48.5,,1165,22329,2.43
v3008_7546,20,183,1.6,,41.3,,4.43
v3008_7546,40,634,6,,150,,4.23
v3008_7546,60,1260,17.6,,438.3,,2.88
v3008_7546,80,2131,32.2,,796.6,,2.67
v3008_7546,100,2815,53.9,,1314.4,,2.14
tyto_f90,a,71.8,,,24.3,5651,
tyto_f90,b,144.8,,,58.4,7929,
tyto_f90,c,230,,,112,10053,
tyto_f90,d,328.3,,,188.3,11952,
tyto_f90,e,413.7,,,277.9,13434,
tyto_f90,f,530.1,,,407.4,14533,
cine60_6143,10,29,0.22,,5,,
cine60_6143,20,117,0.84,,20,,
cine60_6143,30,252,2.03,,49,,
cine60_6143,40,417,3.94,,94,,
cine60_6143,50,641,6.8,,163,,
cine60_6143,60,872,10.45,,249,,
cine60_6143,70,1094,14.96,,355,,
cine60_6143,80,1341,20.28,,480,,
cine60_6143,90,1574,26.48,,623,,
cine60_6143,100,1789,33.4,23.42,782,24354,
v2808_1500_6143,20,192,,,64,,
v2808_1500_6143,40,569,,,197,,
v2808_1500_6143,60,951,,,381,,
v2808_1500_6143,80,1523,,,682,,
v2808_1500_6143,100,2176,,,1164,,
cine66_8040,30,417.23,3.1,25.22,78.22,7897,5.33
cine66_8040,35,511.31,4,25.21,100.84,8657,5.07
cine66_8040,40,603.2,4.94,25.2,124.5,9377,4.84
cine66_8040,45,695.81,5.9,25.19,148.62,9986,4.68
cine66_8040,50,790.22,6.86,25.18,172.83,10550,4.57
cine66_8040,60,998.05,9.26,25.16,232.85,11754,4.29
cine66_8040,70,1325.18,13.07,25.11,328.31,13399,4.04
cine66_8040,80,1680.88,18.42,25.05,461.31,14946,3.64
cine66_8040,90,2069.79,25.03,24.97,624.86,16377,3.31
cine66_8040,100,2450.57,32.2,24.88,801,17668,3.06
f100_8045,35,638.27,4.33,25.05,108.5,,
f100_8045,40,766.38,5.74,25.02,143.54,,
f100_8045,45,923.95,7.98,24.95,199.21,,
f100_8045,50,1093.76,10.65,24.89,265.19,,
f100_8045,55,1248.08,13.34,24.83,331.19,,
f100_8045,60,1435.92,15.61,24.77,386.76,,
f100_8045,70,1786.01,22.42,24.62,551.82,,
f100_8045,80,2122.12,30.54,24.51,748.34,,
f100_8045,90,2403.24,39.49,24.38,962.58,,
f100_8045,100,2597.38,48.59,24.22,1176.78,,
tm2812_1155_853,10,93.2,0.73,24.07,17.6,2938,5.29
tm2812_1155_853,20,354.6,2.68,24.04,64.4,5492,5.5
tm2812_1155_853,30,652.5,5.53,24,132.8,7246,4.91
tm2812_1155_853,40,983.4,9.3,23.93,222.5,8800,4.42
tm2812_1155_853,50,1423,16.24,23.81,386.8,10513,3.68
tm2812_1155_853,60,1915,23.1,23.71,547.6,12141,3.5
tm2812_1155_853,80,2933,45.54,23.39,1065,14990,2.75
tm2812_1155_853,100,3801,73.56,22.97,1690,17030,2.25
tm2810_900_955,10,34,0.17,22.27,,1654,
tm2810_900_955,20,159,0.8,22.25,,3307,
tm2810_900_955,30,375,2.25,22.23,,4842,
tm2810_900_955,40,650,4.76,22.18,,6247,
tm2810_900_955,50,955,8.35,22.12,,7502,
tm2810_900_955,60,1269,12.84,22.03,,8603,
tm2810_900_955,80,1888,24.61,21.82,,10421,
tm2810_900_955,100,2345,38.35,21.57,,11576,
```

## 12. Recommended sets, mass and price

The electronics lines come from the [avionics report, §8](avionics-and-prior-art.md), as it stood on 2026-12-26. Some of its items are estimates too.

### Dragon-S

| Item | Qty | Mass, g | Price | Basis |
|---|--:|--:|--:|---|
| **EMAX ECO II 2004 3000KV** | 4 | 72 | $53.60 | 18.0 g each, taken as including leads |
| **Gemfan D90S-3 or HQ DT90x3**, plus two spare sets | 4 fitted | 9 | $11.97 | 2.3 g each, $3.99 a set |
| Frame with four ring guards, home-made | 1 | 95 | $20.00 | [E] mass and price. Bought frames: 114–141 g, $46–66 |
| Flight electronics with wiring, one cradle servo and Remote ID | 1 set | 58 | $343.95 | Avionics report. The ESC is rated 45 A per motor; 30 A would do |
| Battery lead and plug, screws, strap | 1 set | 10 | $5.00 | [E] |
| Phone cradle and dampers, without the servo | 1 | 20 | $5.00 | [E] |
| **Dry mass** | | **264** | | |
| Phone, no case | 1 | 206 | | iPhone 17 Pro assumed; 165–249 g by model |
| **Battery A: Auline 4S1P V45, 3000 mAh Li-ion** | 1 | 208 | $54.99 | [R] |
| **Battery B: CNHL Black 4S, 1300 mAh 100C LiPo** | 1 | 163 | $17.99 | [R] |
| **Takeoff mass, A / B** | | **678 / 633** | | |
| **Total with both batteries, without / with electronics** | | | **$169 / $512** | |

- **Backup, same batteries and props:** four T-Motor F2004 3000KV, 16.4 g each, $83.96, in stock at Rotor Riot. It adds $30. Confirm its mounting pattern before cutting the frame.
- **Second backup, needs 6S packs:** four SpeedyBee 2006 1950KV, 23 g each, $86.99, with a 6S 1100 mAh LiPo at [$32.99](https://www.racedayquads.com/collections/6s-batteries). I could not source that pack's mass.
- **Mass matters:** each extra 50 g raises hover power by about 10% [C].

### Dragon-L

| Item | Qty | Mass, g | Price | Basis |
|---|--:|--:|--:|---|
| **EMAX ECO II 2807 1300KV** | 4 | 216 | $77.96 | 54 g each, taken as including leads |
| **Gemfan 7042 2-blade**, plus one spare set | 4 fitted | 22 | $9.98 | 5.5 g each |
| **HQ 7x3.5x3** wind set, fitted instead of the 7042 | 4 | (31–35) | $4.99 | 7.8–8.8 g each |
| Carbon 7-inch frame, bought or home-made | 1 | 215 | $70.00 | Mass [E], within bought frames at 185–230 g. Price: ButterFPV FR7 |
| Flight electronics with wiring, two cradle servos and Remote ID | 1 set | 96 | $448.44 | Avionics report. The ESC is rated 55 A per motor; motor peak is 48 A |
| Battery lead, XT60, screws, straps | 1 set | 20 | $10.00 | [E] |
| Phone cradle and dampers, without the servos | 1 | 30 | $8.00 | [E] |
| **Dry mass** | | **599** | | |
| Phone, no case | 1 | 206 | | iPhone 17 Pro assumed; 165–249 g by model |
| **Battery A: Flywoo 6S1P, 4500 mAh Li-ion, 97.2 Wh** | 1 | 434 | $49.99 | [R] |
| **Battery B: CNHL G+Plus 6S, 2200 mAh 70C LiPo** | 1 | 349 | $27.99 | [R] |
| **Takeoff mass, A / B** | | **1,239 / 1,154** | | |
| **Total with both batteries, without / with electronics** | | | **$259 / $707** | |

- **Backup, same props and batteries:** four BrotherHobby Avenger 2806.5 1300KV, 41 g each with leads, $119.96 to $129.96. Dry mass falls to 547 g and hover power to about 223 W, for about 21 minutes on Li-ion. Test one on a thrust stand first, because no thrust table was found.
- **Mass matters:** each extra 100 g raises hover power by about 11% [C].

### Shared

| Item | Price | Basis |
|---|--:|---|
| ISDT 608PD charger | $36.99 to $42.99 | [R] |
| 100–140 W USB-C wall adapter and 5 A cable | $45 | [E] |
| XT60 to XT30 adapter, fire-resistant battery bag | $15 | [E] |

**Both drones and the charging kit, before tax and shipping: about $530 without electronics.** The avionics report puts electronics for both drones, with one shared Remote ID module and a handset, at about $801. That makes about $1,330 in all.

### Check before spending the full amount

1. Buy one EMAX 2004 and one EMAX 2807 first. Measure thrust, volts and amps at hover thrust with the chosen props. This settles the largest uncertainty in the report.
2. Weigh every part as it arrives and update §2. About half of each dry mass is still an estimate, mainly the frame.
3. Confirm the Wh printed on the 6S Li-ion pack before booking a flight.
