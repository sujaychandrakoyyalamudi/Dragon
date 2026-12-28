# Filming in wind: the app's logic with the real ArduCopter code

Three numbers are the median, the value that 95 % of the pictures stay below, and the worst. Marks: the person's middle within 8° of its place in 95 % of the pictures, never outside the picture, cut off in less than 1 % of them, never nearer than the keep-out distance; for walk and circle also the distance within 2 m (S) or 3 m (L) in 95 %. Made by `ios/Tools/sitl_wind_sessions.py --save`.

## Dragon-S, wind 7 m/s, gusts to 10 m/s

| Shot | Air | Framing error, degrees | Distance error, m | Out of picture, s | Cut off, s | Lean, degrees | Limits that acted | True wind mean / gust (app's mean is off by) | Marks missed |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| follow, 1.4 m/s | calm | 1.1 / 4.2 / 7.5 | 0.6 / 0.8 / 1.0 | 0 | 0 | 4 / 11 / 21 | keep-out 46 s | 0.0 / 0.0 (+0.1) | all met |
| follow, 1.4 m/s | wind | 1.4 / 4.5 / 7.6 | 0.8 / 1.5 / 1.8 | 0 | 0 | 19 / 25 / 28 | keep-out 45 s | 7.0 / 9.4 (+0.1) | all met |
| follow, 1.4 m/s | gusts | 1.5 / 4.5 / 6.7 | 0.7 / 4.2 / 4.5 | 0 | 0 | 20 / 33 / 35 | keep-out 48 s, wind 21 s | 7.8 / 10.5 (-0.1) | distance |
| follow, 3.5 m/s | calm | 0.7 / 3.3 / 5.0 | 5.6 / 6.5 / 6.6 | 0 | 0 | 9 / 14 / 16 | keep-out 60 s | 0.0 / 0.0 (+0.2) | all met |
| follow, 3.5 m/s | wind | 0.9 / 4.1 / 7.5 | 6.2 / 7.9 / 8.5 | 0 | 0 | 22 / 32 / 33 | keep-out 59 s, wind 21 s, speed 17 s, largest distance 13 s | 7.0 / 9.4 (+0.0) | all met |
| follow, 3.5 m/s | gusts | 1.2 / 4.0 / 7.2 | 6.2 / 7.3 / 7.3 | 0 | 0 | 24 / 33 / 35 | keep-out 60 s, wind 35 s, speed 29 s, largest distance 19 s | 7.8 / 10.5 (-0.2) | all met |
| circle | calm | 0.7 / 1.6 / 3.5 | 0.1 / 0.3 / 0.4 | 0 | 0 | 4 / 7 / 10 | - | 0.0 / 0.0 (+0.2) | all met |
| circle | wind | 1.0 / 2.4 / 3.7 | 0.3 / 1.3 / 1.4 | 0 | 0 | 18 / 28 / 30 | keep-out 9 s | 7.0 / 9.4 (+0.1) | all met |
| circle | gusts | 1.2 / 3.1 / 7.9 | 0.2 / 1.4 / 1.6 | 0 | 0 | 20 / 31 / 35 | keep-out 14 s, wind 10 s | 7.7 / 10.9 (-0.1) | all met |
| dronie | calm | 0.6 / 1.5 / 4.4 | 0.3 / 6.3 / 6.3 | 0 | 0 | 3 / 15 / 19 | speed 5 s, height 2 s, keep-out 1 s, largest distance 1 s | 0.0 / 0.0 (+0.2) | all met |
| dronie | wind | 0.9 / 2.4 / 4.6 | 0.5 / 6.3 / 6.5 | 0 | 0 | 19 / 25 / 28 | speed 5 s, height 2 s, largest distance 1 s, keep-out 1 s | 7.1 / 8.8 (-0.2) | all met |
| dronie | gusts | 1.1 / 3.9 / 6.2 | 1.4 / 5.8 / 6.0 | 0 | 0 | 21 / 32 / 35 | keep-out 13 s, wind 8 s, speed 5 s, height 2 s, largest distance 1 s | 7.8 / 10.6 (-0.1) | all met |

Following the walk in careful mode:

| Lens | Wind | Distance error, m | Stood still, s | Framing error, degrees | Out of picture, s | Marks missed |
| --- | --- | --- | --- | --- | --- | --- |
| 1x | 0 m/s | 0.6 / 0.8 / 1.1 | 0.3 | 1.1 / 4.4 / 6.6 | 0 | all met |
| 1x | 3 m/s | 0.8 / 0.9 / 1.2 | 0.3 | 1.3 / 5.4 / 9.3 | 0 | all met |
| 1x | 5 m/s | 0.5 / 1.0 / 1.2 | 0.7 | 1.4 / 6.1 / 11.0 | 0 | all met |
| 1x | 7 m/s | 0.7 / 2.1 / 3.1 | 1.3 | 1.6 / 4.9 / 7.9 | 0 | distance |
| 0.5x | 0 m/s | 0.6 / 0.9 / 1.2 | 0.3 | 1.2 / 4.4 / 7.0 | 0 | all met |
| 0.5x | 3 m/s | 0.8 / 1.3 / 1.7 | 0.4 | 1.4 / 5.0 / 11.2 | 0 | all met |
| 0.5x | 5 m/s | 2.4 / 19.7 / 20.9 | 25.2 | 0.8 / 4.5 / 13.5 | 0 | distance |
| 0.5x | 7 m/s | 9.7 / 18.4 / 19.6 | 9.9 | 0.9 / 4.1 / 7.6 | 0 | distance |

- lost phone, wind: passed. takes off: height 2.45 m, person found; flies back the way it came: SmartRTL 3.0 s after the phone went silent, 42 m away; lands where it started: 0.10 m from the take-off point
- tree, wind: passed. takes off: height 2.43 m, person found; keeps its gap to walls and trees: nearest 3.23 m from the drone's middle (gap 1.30 m, may be off by 0.10 m); follows again: shot, 5.27 m away; “land” lands at once: landing; lands and stops its motors: landed, 4.96 m from the person, 38.62 m from the take-off point; stays where its owner has called the sky free: 1.35 m below that height at the highest; only velocity commands, none too fast: 0 other commands; fastest 2.62 m/s, up 0.12, down 0.23

## Dragon-L, wind 13 m/s, gusts to 17 m/s

| Shot | Air | Framing error, degrees | Distance error, m | Out of picture, s | Cut off, s | Lean, degrees | Limits that acted | True wind mean / gust (app's mean is off by) | Marks missed |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| follow, 1.4 m/s | calm | 1.1 / 3.0 / 4.9 | 0.5 / 1.9 / 2.4 | 0 | 0 | 8 / 17 / 18 | - | 0.0 / 0.0 (+0.3) | all met |
| follow, 1.4 m/s | wind | 2.0 / 5.5 / 9.8 | 0.4 / 1.7 / 2.1 | 0 | 0 | 29 / 46 / 51 | wind 15 s | 12.2 / 17.8 (+0.7) | all met |
| follow, 1.4 m/s | gusts | 2.5 / 6.0 / 11.5 | 0.9 / 3.0 / 4.4 | 0 | 0 | 31 / 51 / 55 | wind 29 s, keep-out 8 s | 13.7 / 18.3 (+0.8) | distance |
| follow, 3.5 m/s | calm | 0.6 / 3.8 / 4.5 | 1.4 / 2.1 / 2.5 | 0 | 0 | 8 / 12 / 19 | keep-out 44 s | 0.0 / 0.0 (+0.3) | all met |
| follow, 3.5 m/s | wind | 1.8 / 4.7 / 9.9 | 1.5 / 5.7 / 6.2 | 0 | 0 | 31 / 47 / 52 | keep-out 46 s, wind 5 s | 12.3 / 17.8 (+0.6) | all met |
| follow, 3.5 m/s | gusts | 2.0 / 7.2 / 13.8 | 1.6 / 10.1 / 11.5 | 0 | 0 | 34 / 50 / 55 | keep-out 49 s, wind 22 s, speed 1 s | 13.7 / 18.3 (+0.8) | all met |
| circle | calm | 0.5 / 1.1 / 1.4 | 0.1 / 0.3 / 0.4 | 0 | 0 | 5 / 9 / 11 | - | 0.0 / 0.0 (+0.2) | all met |
| circle | wind | 1.2 / 3.7 / 5.6 | 0.5 / 1.1 / 1.3 | 0 | 0 | 30 / 43 / 47 | - | 12.2 / 17.8 (+0.7) | all met |
| circle | gusts | 1.6 / 5.1 / 7.9 | 0.3 / 1.2 / 1.6 | 0 | 0 | 33 / 50 / 53 | wind 20 s, keep-out 6 s | 13.7 / 18.2 (+0.7) | all met |
| dronie | calm | 1.1 / 5.5 / 7.8 | 18.4 / 33.3 / 33.5 | 0 | 0 | 7 / 25 / 29 | speed 14 s, keep-out 0 s | 0.0 / 0.0 (+0.4) | all met |
| dronie | wind | 1.9 / 6.3 / 10.5 | 23.8 / 33.2 / 33.6 | 0 | 0 | 30 / 41 / 46 | speed 14 s | 12.6 / 17.8 (+0.6) | all met |
| dronie | gusts | 2.0 / 7.4 / 11.6 | 31.8 / 46.3 / 46.5 | 0 | 0 | 34 / 52 / 56 | wind 18 s, speed 14 s, largest distance 1 s | 14.2 / 20.5 (+0.5) | all met |

Following the walk in careful mode:

| Lens | Wind | Distance error, m | Stood still, s | Framing error, degrees | Out of picture, s | Marks missed |
| --- | --- | --- | --- | --- | --- | --- |
| 1x | 0 m/s | 0.5 / 1.3 / 1.9 | 0.0 | 1.0 / 2.8 / 4.5 | 0 | all met |
| 1x | 5 m/s | 0.7 / 1.5 / 2.3 | 0.5 | 1.7 / 6.1 / 9.9 | 0 | all met |
| 1x | 8 m/s | 0.9 / 2.0 / 2.5 | 1.6 | 1.6 / 7.3 / 16.9 | 0 | all met |
| 1x | 13 m/s | 0.8 / 3.4 / 4.3 | 1.0 | 2.1 / 8.2 / 14.8 | 0 | framing, distance |
| 0.5x | 0 m/s | 0.5 / 1.2 / 2.0 | 0.1 | 1.2 / 3.0 / 6.0 | 0 | all met |
| 0.5x | 5 m/s | 0.6 / 1.2 / 1.5 | 0.4 | 1.5 / 5.3 / 14.1 | 0 | all met |
| 0.5x | 8 m/s | 4.8 / 10.9 / 12.2 | 8.3 | 1.3 / 9.1 / 24.9 | 0 | framing, distance |
| 0.5x | 13 m/s | 4.0 / 14.2 / 15.1 | 4.1 | 1.9 / 8.7 / 18.8 | 0 | framing, distance |

- lost phone, wind: passed. takes off: height 4.87 m, person found; flies back the way it came: SmartRTL 2.6 s after the phone went silent, 81 m away; lands where it started: 0.37 m from the take-off point
- tree, wind: passed. takes off: height 4.85 m, person found; keeps its gap to walls and trees: nearest 3.04 m from the drone's middle (gap 2.30 m, may be off by 0.10 m); follows again: shot, 13.70 m away; “land” lands at once: landing; lands and stops its motors: landed, 13.85 m from the person, 36.83 m from the take-off point; stays where its owner has called the sky free: 1.55 m below that height at the highest; only velocity commands, none too fast: 0 other commands; fastest 2.74 m/s, up 0.27, down 0.52

