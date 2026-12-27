# Filming in wind: the app's logic with the real ArduCopter code

Three numbers are the median, the value that 95 % of the pictures stay below, and the worst. Marks: the person's middle within 8° of its place in 95 % of the pictures, never outside the picture, cut off in less than 1 % of them, never nearer than the keep-out distance; for walk and circle also the distance within 2 m (S) or 3 m (L) in 95 %. Made by `ios/Tools/sitl_wind_sessions.py --save`.

## Dragon-S, wind 8 m/s, gusts to 12 m/s

| Shot | Air | Framing error, degrees | Distance error, m | Out of picture, s | Cut off, s | Lean, degrees | Limits that acted | True wind mean / gust (app's mean is off by) | Marks missed |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| follow, 1.4 m/s | calm | 1.0 / 4.8 / 7.0 | 0.6 / 0.8 / 1.1 | 0 | 0 | 4 / 11 / 21 | keep-out 44 s | 0.0 / 0.0 (+0.1) | all met |
| follow, 1.4 m/s | wind | 1.4 / 5.0 / 7.7 | 0.9 / 5.5 / 6.2 | 0 | 0 | 22 / 32 / 34 | keep-out 49 s | 8.0 / 10.7 (-0.0) | distance |
| follow, 1.4 m/s | gusts | 1.8 / 5.8 / 11.6 | 0.9 / 5.9 / 6.0 | 0 | 0 | 26 / 39 / 41 | keep-out 50 s, wind 35 s | 9.0 / 12.5 (-0.2) | distance |
| follow, 3.5 m/s | calm | 0.6 / 3.3 / 4.9 | 5.6 / 6.5 / 6.7 | 0 | 0 | 9 / 14 / 16 | keep-out 60 s, largest distance 1 s, speed 0 s | 0.0 / 0.0 (+0.2) | all met |
| follow, 3.5 m/s | wind | 1.1 / 4.1 / 5.7 | 6.0 / 8.1 / 8.2 | 0 | 0 | 26 / 33 / 35 | keep-out 60 s, speed 3 s, largest distance 2 s | 8.0 / 10.6 (-0.1) | all met |
| follow, 3.5 m/s | gusts | 1.3 / 4.2 / 6.9 | 6.1 / 7.4 / 7.6 | 0 | 0 | 27 / 36 / 41 | keep-out 60 s, wind 35 s, speed 23 s, largest distance 20 s | 9.0 / 12.3 (-0.3) | all met |
| circle | calm | 0.8 / 1.6 / 3.5 | 0.1 / 0.3 / 0.4 | 0 | 0 | 4 / 8 / 11 | - | 0.0 / 0.0 (+0.1) | all met |
| circle | wind | 1.2 / 3.2 / 4.7 | 0.3 / 0.7 / 0.8 | 0 | 0 | 22 / 30 / 34 | - | 8.0 / 10.6 (-0.1) | all met |
| circle | gusts | 1.3 / 5.2 / 23.6 | 0.4 / 3.1 / 3.7 | 0 | 0 | 25 / 36 / 44 | keep-out 22 s, wind 15 s | 9.0 / 12.4 (-0.2) | distance |
| dronie | calm | 0.6 / 1.4 / 4.7 | 0.3 / 6.3 / 6.4 | 0 | 0 | 3 / 15 / 19 | speed 4 s, largest distance 1 s, keep-out 1 s, height 0 s | 0.0 / 0.0 (+0.2) | all met |
| dronie | wind | 1.2 / 2.8 / 5.2 | 3.0 / 6.3 / 6.6 | 0 | 0 | 24 / 35 / 38 | keep-out 20 s, speed 4 s, wind 4 s, largest distance 1 s, height 0 s | 8.3 / 10.6 (-0.2) | all met |
| dronie | gusts | 1.2 / 4.3 / 7.7 | 0.7 / 5.7 / 5.8 | 0 | 0 | 25 / 37 / 40 | wind 17 s, speed 5 s, keep-out 2 s, largest distance 1 s, height 0 s | 9.0 / 12.6 (-0.0) | all met |

- lost phone, wind: passed. takes off: height 2.45 m, person found; flies back the way it came: SmartRTL 2.8 s after the phone went silent, 42 m away; lands where it started: 0.48 m from the take-off point
- tree, wind: passed. takes off: height 2.45 m, person found; touches nothing: 4.00 m between the drone's middle and the nearest surface (mark 0.35 m); follows again: shot, 7.06 m away; “land” lands at once: landing; lands and stops its motors: landed, 7.34 m from the person, 36.21 m from the take-off point; only velocity commands, none too fast: 0 other commands; fastest 2.42 m/s, up 0.17, down 0.26

## Dragon-L, wind 15 m/s, gusts to 20 m/s

| Shot | Air | Framing error, degrees | Distance error, m | Out of picture, s | Cut off, s | Lean, degrees | Limits that acted | True wind mean / gust (app's mean is off by) | Marks missed |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| follow, 1.4 m/s | calm | 1.0 / 3.1 / 6.3 | 0.4 / 1.8 / 2.3 | 0 | 0 | 8 / 17 / 18 | - | 0.0 / 0.0 (+0.3) | all met |
| follow, 1.4 m/s | wind | 2.1 / 7.2 / 12.9 | 0.8 / 4.9 / 5.7 | 0 | 0 | 30 / 45 / 52 | wind 13 s, keep-out 10 s | 13.6 / 20.4 (+0.7) | distance |
| follow, 1.4 m/s | gusts | 2.7 / 9.4 / 12.2 | 1.2 / 8.9 / 10.9 | 0 | 0 | 36 / 53 / 58 | wind 35 s, keep-out 20 s, speed 0 s | 15.5 / 24.2 (+0.9) | framing, distance |
| follow, 3.5 m/s | calm | 0.6 / 3.7 / 5.2 | 1.5 / 2.2 / 2.6 | 0 | 0 | 8 / 13 / 19 | keep-out 45 s | 0.0 / 0.0 (+0.3) | all met |
| follow, 3.5 m/s | wind | 2.5 / 6.2 / 8.5 | 1.7 / 9.7 / 10.1 | 0 | 0 | 33 / 52 / 55 | keep-out 49 s, wind 22 s | 13.6 / 20.4 (+0.6) | all met |
| follow, 3.5 m/s | gusts | 2.2 / 8.6 / 13.8 | 1.8 / 11.2 / 12.9 | 0 | 0 | 37 / 54 / 57 | keep-out 49 s, wind 26 s, speed 10 s | 15.5 / 24.1 (+0.8) | framing |
| circle | calm | 0.5 / 1.1 / 1.6 | 0.1 / 0.3 / 0.6 | 0 | 0 | 5 / 9 / 12 | - | 0.0 / 0.0 (+0.1) | all met |
| circle | wind | 1.1 / 5.4 / 11.0 | 0.5 / 1.2 / 1.9 | 0 | 0 | 32 / 44 / 48 | - | 13.6 / 20.4 (+0.6) | all met |
| circle | gusts | 1.9 / 6.4 / 13.2 | 0.5 / 5.5 / 7.3 | 0 | 0 | 37 / 53 / 58 | wind 32 s, keep-out 12 s | 15.5 / 24.4 (+0.9) | distance |
| dronie | calm | 0.8 / 2.1 / 5.2 | 18.7 / 33.3 / 33.4 | 0 | 0 | 7 / 25 / 28 | speed 14 s, keep-out 0 s | 0.0 / 0.0 (+0.4) | all met |
| dronie | wind | 1.9 / 4.9 / 7.2 | 18.1 / 32.9 / 33.1 | 0 | 0 | 34 / 45 / 51 | speed 14 s, keep-out 1 s | 14.3 / 20.4 (+0.8) | all met |
| dronie | gusts | 3.0 / 10.2 / 14.8 | 20.4 / 32.4 / 32.6 | 0 | 0 | 39 / 51 / 55 | wind 37 s, speed 17 s, keep-out 4 s | 16.0 / 21.3 (+0.7) | framing |

- lost phone, wind: passed. takes off: height 4.70 m, person found; flies back the way it came: SmartRTL 2.5 s after the phone went silent, 82 m away; lands where it started: 0.33 m from the take-off point
- tree, wind: passed. takes off: height 4.68 m, person found; touches nothing: 2.83 m between the drone's middle and the nearest surface (mark 0.50 m); follows again: shot, 13.12 m away; “land” lands at once: landing; lands and stops its motors: landed, 13.26 m from the person, 36.30 m from the take-off point; only velocity commands, none too fast: 0 other commands; fastest 4.99 m/s, up 0.72, down 0.36

