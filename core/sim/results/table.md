| scenario | what happens | in picture, % | picture error, % | distance error, % | nearest to person, m | verdict |
| --- | --- | --- | --- | --- | --- | --- |
| follow | from behind on a winding path, a 4 s stop and a 90 deg turn | 100 / 100 | 3.7 / 3.6 | 12.3 / 5.6 | 3.6 / 11.2 | pass |
| orbit | around a person who strolls slowly | 100 / 100 | 3.0 / 2.1 | 5.0 / 3.5 | 4.4 / 12.7 | pass |
| dronie | pull back and up for 8 s | 100 / 100 | 1.9 / 2.0 | 3.7 / 4.4 | 3.6 / 10.6 | pass |
| tripod | vehicle holds, person walks past, away and then straight at the drone | 100 / 100 | 3.5 / 2.7 |  | 3.1 / 7.3 | pass |
| uphill | hike up a 30 % slope with switchbacks, drone behind | 100 / 100 | 3.8 / 3.5 | 7.3 / 5.3 | 3.8 / 11.4 | pass |
| lead_uphill | same slope, drone flies ahead of the hiker with the hill rising behind it | 100 / 100 | 3.3 / 3.7 | 4.9 / 4.6 | 4.2 / 11.7 | pass |
| runner | S 2.8 m/s, L 3.8 m/s: stops dead, runs on to the side, turns back | 100 / 100 | 5.3 / 3.9 | 31.2 / 10.0 | 4.0 / 11.1 | pass |
| occlusion | hidden for 1 s, 2 s and 5 s while walking | 100 / 100 | 4.8 / 4.7 | 25.9 / 9.8 | 4.9 / 13.7 | pass |
| crossing | three passers-by walk between the camera and the subject, no appearance score | 100 / 100 | 2.8 / 2.7 | 5.9 / 3.6 | 4.1 / 13.8 | pass |
| gusts | follow in the vehicle's design wind with turbulence and gusts | 100 / 100 | 4.6 / 7.8 | 22.8 / 4.8 | 4.8 / 14.4 | pass |
| posing | stands, lifts the arms, sits down, crouches | 100 / 100 | 4.0 / 2.0 | 5.6 / 5.3 | 4.3 / 12.9 | pass |
| from_above | the steepest view that the cradle allows, while the person walks, stops and walks back | 100 / 100 | 5.0 / 6.3 | 16.9 / 46.7 | 2.7 / 7.8 | pass |
| vanish | walks behind a building and does not come back | 100 / 100 | 2.8 / 3.0 |  | 4.6 / 12.8 | pass |

| scenario with obstacles | what happens | propellers to obstacle, m | nearest to person, m | distance error, % | back, s after the command | top speed, m/s | verdict |
| --- | --- | --- | --- | --- | --- | --- | --- |
| trees | follow along a path with trunks on alternating sides | 1.21 / 2.25 | 4.2 / 12.7 | 34.5 / 20.2 |  | 2.7 / 2.4 | pass |
| wall_behind | drone leads, flying backwards into a wall; the person stops in front of it | 1.11 / 6.64 | 3.2 / 7.8 | 28.0 / 11.3 |  | 2.8 / 2.4 | pass |
| pillar | come back with a pillar in the way | 1.19 / 3.23 | 4.0 / 8.1 |  | 11 / 16 | 2.3 / 2.4 | pass |
| corner | person walks round a building and is lost; come back | 1.34 / 2.10 | 4.1 / 8.2 |  | 33 / 30 | 2.6 / 3.0 | pass |
| trap | come back out of a dead end | 1.54 / 3.06 | 4.3 / 8.1 |  | 25 / 36 | 2.6 / 2.5 | pass |
| cornered | walls on three sides of the drone, the person walks up and stays right below it for 45 s | 0.64 / 1.17 | 0.7 / 0.6 | 62.3 / 76.0 |  | 2.7 / 3.1 | pass |
| by_wall | hovers beside a wall for 70 s while its position drifts that way at 6 cm/s | 0.96 / 1.81 | 3.5 / 12.3 |  |  | 0.4 / 0.6 | pass |
| by_wall_blind | hovers beside a wall for 70 s while its position drifts that way at 6 cm/s, and the scanner fails | 0.00 (known) / 0.00 (known) | 4.6 / 13.1 |  |  | 0.4 / 0.6 | known limit |
| by_tree | hovers beside a tree for 70 s while its position drifts that way at 6 cm/s | 0.96 / 1.79 | 3.4 / 11.7 |  |  | 0.5 / 0.6 | pass |
| by_tree_blind | hovers beside a tree for 70 s while its position drifts that way at 6 cm/s, and the scanner fails | 0.00 (known) / 0.00 (known) | 3.9 / 12.4 |  |  | 0.4 / 0.6 | known limit |
| by_hedge | hovers beside a low hedge for 70 s while its position drifts that way at 6 cm/s | 0.53 / 1.28 | 4.6 / 13.8 |  |  | 0.4 / 0.7 | known limit / pass |
| by_hedge_blind | hovers beside a low hedge for 70 s while its position drifts that way at 6 cm/s, and the scanner fails | 0.66 / 1.13 | 4.3 / 13.8 |  |  | 0.4 / 0.7 | known limit / pass |
| by_car | hovers beside a car (S) or a van (L) for 70 s while its position drifts that way at 6 cm/s | 0.70 / 1.41 | 4.7 / 13.8 |  |  | 0.4 / 0.6 | known limit / pass |
| by_car_blind | hovers beside a car (S) or a van (L) for 70 s while its position drifts that way at 6 cm/s, and the scanner fails | 0.76 / 1.23 | 4.1 / 13.4 |  |  | 0.4 / 0.6 | known limit / pass |
| between | between a wall and a person who stands 1 m away, 70 s, while its position drifts to the wall | 0.60 / 1.14 | 1.3 / 1.1 | 38.2 / 54.1 |  | 1.4 / 3.6 | pass |
| between_blind | between a wall and a person who stands 1 m away, 70 s, while its position drifts to the wall, and the scanner fails | 0.00 (known) / 0.00 (known) | 1.2 / 1.0 | 59.9 / 82.8 |  | 0.6 / 0.7 | known limit |
| under | hovers 5.0 m (S) or 10.0 m (L) high with a failed scanner while the person stands 0.5 m beside the point below for a minute, then steps aside |  | 0.0 / 0.0 |  |  | 0.4 / 0.6 | pass |
| under_close | hovers 4.0 m (S) or 8.0 m (L) high with a failed scanner while the person stands 0.1 m beside the point below for a minute and in the beam of the rangefinder, then steps aside |  | 0.0 / 0.0 |  |  | 0.4 / 0.6 | pass |
| under_side | hovers 5.0 m (S) or 10.0 m (L) high with a failed scanner while the person stands 1.0 m beside the point below for a minute, then steps aside |  | 0.1 / 0.2 |  |  | 0.4 / 0.6 | pass |
| steep | in careful mode ahead of a hiker on a 45 % slope: the hill rises behind the drone like a wall |  | 3.1 / 11.1 | 35.8 (known) / 14.6 |  | 2.9 / 3.6 | known limit / pass |
| cage | come back out of a closed cage: impossible | 1.06 / 2.08 | 6.9 / 17.5 |  |  | 1.4 / 2.5 | pass |
| hedge | come back over a long hedge | 1.82 / 2.30 | 4.2 / 7.6 |  | 43 / 27 | 2.7 / 2.5 | known limit / pass |
| film | flight plan: dronie, half an orbit, five way-points, return; 8 m (S) and 15 m (L) of height released |  | 3.5 / 8.4 |  | 70 / 121 | 2.7 / 2.6 | pass |
| film_scanner_fails | the same plan; the scanner falls silent during the half orbit |  | 3.2 / 6.8 |  | 20 / 35 | 2.7 / 2.6 | pass |
| rocket | straight up in careful mode: stops at the ceiling, goes on when the owner releases 7 m (S) and 20 m (L) |  | 3.3 / 9.2 | 4.7 / 5.3 |  | 1.0 / 1.5 | pass |
| show_time | the app's built-in plan with 8 m (S) and 40 m (L) of height released: dronie, once round, follow, rocket, back |  | 3.5 / 7.7 |  | 83 / 137 | 2.6 / 2.7 | pass |
| out_and_back | dronie under the ceiling in careful mode, and down again to where it began |  | 3.5 / 9.1 |  |  | 2.5 / 2.3 | pass |
| edge | in careful mode the person walks along the edge of the area that is set for the drone, no ring fitted |  | 4.6 / 11.3 | 66.5 / 20.1 |  | 2.6 / 2.6 | pass |
| edge_ring | in careful mode the person walks along the edge of the area that is set for the drone, with the ring |  | 4.6 / 11.1 | 66.5 / 18.2 |  | 2.6 / 2.6 | pass |
| walks_at_it | in careful mode the drone comes down from high up while the person walks at it |  | 3.4 / 7.8 | 7.4 / 10.2 |  | 2.8 / 2.2 | pass |
| takeoff | take-off in careful mode, then follow |  | 4.4 / 12.7 | 10.4 / 4.9 |  | 2.3 / 2.7 | pass |
| downwind | 100 m out and back in careful mode, on the way back the wind blows from behind |  | 4.0 / 7.9 |  | 93 / 102 | 2.9 / 2.7 | pass |
| lost_film | person walks behind a building during a shot of the plan | 1.11 / 2.13 | 4.0 / 8.4 |  | 48 / 50 | 3.3 / 2.8 | pass |
| hedges_tailwind | planned path over three hedges that end at the height of the path, wind from behind | 0.70 / 2.14 | 3.9 / 12.0 |  |  | 2.7 / 2.4 | pass |
| hedges_headwind | planned path over three hedges that end at the height of the path, wind from ahead | 1.47 / 1.29 | 4.8 / 10.7 |  |  | 2.8 / 2.9 | pass |
| hedges_light_wind | planned path over three hedges that end at the height of the path, light wind from any side | 1.51 / 2.14 | 4.0 / 11.8 |  |  | 2.6 / 2.6 | pass |
| poles_run | follow a runner (S 2.8 m/s, L 5 m/s) past poles and along a wall in dim light | 1.54 / 3.24 | 4.6 / 14.8 | 179.7 (known) / 458.5 (known) |  | 3.0 / 3.9 | known limit |

| what sees the way, m/s | Dragon-S by day | dim light | Dragon-L by day | dim light |
| --- | --- | --- | --- | --- |
| scanner and the phone's depth: the camera looks along the way | 2.6 | 2.6 | 2.2 | 2.5 |
| scanner alone: the camera looks elsewhere | 1.7 | 2.4 | 1.6 | 2.3 |
| the phone's depth alone: the scanner has failed, the camera looks along the way | 2.3 | 2.3 | 1.5 | 1.5 |
| ring alone: the scanner has failed, the camera looks elsewhere | holds | holds | holds | holds |
