| scenario | what happens | in picture, % | picture error, % | distance error, % | nearest to person, m | verdict |
| --- | --- | --- | --- | --- | --- | --- |
| follow | from behind on a winding path, a 4 s stop and a 90 deg turn | 100 / 100 | 3.6 / 3.6 | 12.3 / 5.6 | 3.6 / 11.2 | pass |
| orbit | around a person who strolls slowly | 100 / 100 | 3.0 / 2.2 | 5.0 / 3.5 | 4.4 / 12.7 | pass |
| dronie | pull back and up for 8 s | 100 / 100 | 1.9 / 2.0 | 3.7 / 4.4 | 3.6 / 10.5 | pass |
| tripod | vehicle holds, person walks past, away and then straight at the drone | 100 / 100 | 3.5 / 2.7 |  | 3.1 / 7.3 | pass |
| uphill | hike up a 30 % slope with switchbacks, drone behind | 100 / 100 | 3.8 / 3.6 | 7.3 / 5.3 | 3.8 / 11.4 | pass |
| lead_uphill | same slope, drone flies ahead of the hiker with the hill rising behind it | 100 / 100 | 3.3 / 3.7 | 4.9 / 4.6 | 4.2 / 11.7 | pass |
| runner | S 2.8 m/s, L 3.8 m/s: stops dead, runs on to the side, turns back | 100 / 100 | 5.3 / 3.9 | 31.2 / 10.1 | 4.0 / 11.1 | pass |
| occlusion | hidden for 1 s, 2 s and 5 s while walking | 100 / 100 | 4.8 / 4.7 | 25.9 / 9.8 | 5.0 / 13.7 | pass |
| crossing | three passers-by walk between the camera and the subject, and all look the same to the app | 100 / 100 | 2.8 / 2.7 | 5.8 / 6.3 | 4.1 / 13.4 | pass |
| two_pass | two people walk one after the other between the drone and the person, at half the distance and near the drone | 100 / 100 | 3.8 / 3.6 | 35.2 / 24.5 | 4.4 / 12.5 | known limit / pass |
| five_pass | five people walk past in a loose group between the drone and the person and behind them, in both directions | 100 / 100 | 3.2 / 3.7 | 41.2 / 30.0 | 4.2 / 11.5 | pass |
| over_them | the person walks past somebody who stands beside the way: the drone behind them would fly over that one | 100 / 100 | 3.3 / 3.1 | 25.0 / 39.8 | 4.3 / 12.3 | pass |
| head_in_beam | asked for its lowest height with somebody right under it whom the camera never sees: they stay in the beam of the rangefinder | 100 / 100 | 4.7 / 2.0 | 6.1 / 4.8 | 3.8 / 11.8 | pass |
| head_beside_beam | asked for its lowest height with somebody right under it whom the camera never sees, 0.3 m beside the beam of the rangefinder | 100 / 100 | 4.7 / 3.4 | 6.6 / 4.8 | 4.1 / 11.8 | known limit |
| head_still | asked for its lowest height with somebody right under it whom the camera never sees: they stand still, the drone wanders in the wind | 100 / 100 | 4.0 / 3.4 | 11.9 / 13.9 | 3.3 / 7.8 | known limit |
| gusts | follow in the vehicle's design wind with turbulence and gusts | 100 / 100 | 4.5 / 9.0 | 22.3 / 4.9 | 4.8 / 14.4 | pass |
| posing | stands, lifts the arms, sits down, crouches | 100 / 100 | 4.0 / 2.0 | 5.6 / 5.4 | 4.3 / 12.9 | pass |
| from_above | the steepest view that the cradle allows, while the person walks, stops and walks back | 100 / 100 | 4.9 / 6.3 | 16.8 / 48.9 | 2.7 / 7.8 | pass |
| vanish | walks behind a building and does not come back | 100 / 100 | 2.8 / 3.1 |  | 4.6 / 12.8 | pass |

| scenario with obstacles | what happens | propellers to obstacle, m | nearest to person, m | distance error, % | back, s after the command | top speed, m/s | verdict |
| --- | --- | --- | --- | --- | --- | --- | --- |
| trees | follow along a path with trunks on alternating sides | 1.29 / 2.53 | 4.1 / 12.8 | 38.5 (known) / 41.9 (known) |  | 2.5 / 2.6 | known limit |
| wall_behind | drone leads, flying backwards into a wall; the person stops in front of it | 1.12 / 6.62 | 3.2 / 7.7 | 28.0 / 11.5 |  | 2.8 / 2.4 | pass |
| pillar | come back with a pillar in the way | 1.16 / 3.21 | 4.1 / 8.0 |  | 8 / 16 | 2.3 / 2.4 | pass |
| corner | person walks round a building and is lost; come back | 1.31 / 2.12 | 4.1 / 8.0 |  | 32 / 32 | 2.6 / 2.9 | pass |
| trap | come back out of a dead end | 1.55 / 3.07 | 4.2 / 8.2 |  | 17 / 49 | 2.5 / 2.6 | pass / known limit |
| cornered | walls on three sides of the drone, the person walks up and stays right below it for 45 s | 0.64 / 1.17 | 0.5 / 0.7 | 63.8 / 76.1 |  | 2.3 / 2.8 | pass |
| by_wall | hovers beside a wall for 70 s while its position drifts that way at 6 cm/s | 0.97 / 1.80 | 3.5 / 12.3 |  |  | 0.4 / 0.6 | pass |
| by_wall_blind | hovers beside a wall for 70 s while its position drifts that way at 6 cm/s, and the scanner fails | 0.00 (known) / 0.00 (known) | 4.6 / 13.1 |  |  | 0.4 / 0.6 | known limit |
| by_tree | hovers beside a tree for 70 s while its position drifts that way at 6 cm/s | 0.97 / 1.78 | 3.4 / 11.7 |  |  | 0.4 / 0.6 | pass |
| by_tree_blind | hovers beside a tree for 70 s while its position drifts that way at 6 cm/s, and the scanner fails | 0.00 (known) / 0.00 (known) | 3.9 / 12.4 |  |  | 0.4 / 0.6 | known limit |
| by_hedge | hovers beside a low hedge for 70 s while its position drifts that way at 6 cm/s | 0.53 / 1.26 | 4.6 / 13.4 |  |  | 0.4 / 0.7 | known limit / pass |
| by_hedge_blind | hovers beside a low hedge for 70 s while its position drifts that way at 6 cm/s, and the scanner fails | 0.65 / 1.12 | 4.3 / 13.4 |  |  | 0.4 / 0.7 | known limit / pass |
| by_car | hovers beside a car (S) or a van (L) for 70 s while its position drifts that way at 6 cm/s | 0.70 / 1.39 | 4.6 / 13.4 |  |  | 0.4 / 0.6 | known limit / pass |
| by_car_blind | hovers beside a car (S) or a van (L) for 70 s while its position drifts that way at 6 cm/s, and the scanner fails | 0.75 / 1.23 | 4.0 / 13.4 |  |  | 0.4 / 0.6 | known limit / pass |
| between | between a wall and a person who stands 1 m away, 70 s, while its position drifts to the wall | 0.59 / 1.12 | 1.3 / 1.1 | 38.3 / 57.7 |  | 1.5 / 3.3 | pass |
| between_blind | between a wall and a person who stands 1 m away, 70 s, while its position drifts to the wall, and the scanner fails | 0.00 (known) / 0.00 (known) | 1.2 / 1.0 | 59.8 / 82.9 |  | 0.6 / 0.7 | known limit |
| in_corner | in a corner of two walls, with a person who stands 1 m away, 70 s, while its position drifts into the corner | 0.60 / 1.15 | 1.1 / 1.4 | 48.5 / 30.6 |  | 2.4 / 3.2 | pass |
| under | hovers 5.0 m (S) or 10.0 m (L) high with a failed scanner while the person stands 0.5 m beside the point below for a minute, then steps aside |  | 0.0 / 0.0 |  |  | 1.4 / 0.6 | pass |
| under_close | hovers 4.0 m (S) or 8.0 m (L) high with a failed scanner while the person stands 0.1 m beside the point below for a minute and in the beam of the rangefinder, then steps aside |  | 0.1 / 0.0 |  |  | 1.1 / 0.6 | pass |
| under_side | hovers 5.0 m (S) or 10.0 m (L) high with a failed scanner while the person stands 1.0 m beside the point below for a minute, then steps aside |  | 0.1 / 0.2 |  |  | 1.4 / 0.6 | pass |
| steep | in careful mode ahead of a hiker on a 45 % slope: the hill rises behind the drone like a wall |  | 3.0 / 10.1 | 39.4 (known) / 16.0 (known) |  | 3.2 / 3.6 | known limit |
| cage | come back out of a closed cage: impossible | 1.06 / 2.43 | 6.9 / 17.3 |  |  | 1.4 / 2.4 | pass |
| hedge | come back over a long hedge | 1.93 / 2.27 | 4.0 / 7.8 |  | 37 / 22 | 2.9 / 2.4 | known limit / pass |
| film | flight plan: dronie, half an orbit, five way-points, return; 8 m (S) and 15 m (L) of height released |  | 3.3 / 8.2 |  | 70 / 117 | 2.7 / 2.8 | pass |
| film_scanner_fails | the same plan; the scanner falls silent during the half orbit |  | 3.3 / 6.5 |  | 20 / 34 | 2.7 / 2.6 | pass |
| rocket | straight up in careful mode: stops at the ceiling, goes on when the owner releases 7 m (S) and 20 m (L) |  | 3.3 / 9.2 | 4.6 / 5.4 |  | 0.9 / 1.5 | pass |
| show_time | the app's built-in plan with 8 m (S) and 40 m (L) of height released: dronie, once round, follow, rocket, back |  | 3.4 / 7.8 |  | 82 / 136 | 2.7 / 2.8 | pass |
| out_and_back | dronie under the ceiling in careful mode, and down again to where it began |  | 3.5 / 9.2 |  |  | 2.5 / 2.4 | pass |
| edge | in careful mode the person walks along the edge of the area that is set for the drone, no ring fitted |  | 4.6 / 11.3 | 68.4 / 17.8 |  | 2.6 / 2.7 | pass |
| edge_ring | in careful mode the person walks along the edge of the area that is set for the drone, with the ring |  | 4.6 / 11.3 | 68.3 / 18.1 |  | 2.6 / 2.7 | pass |
| walks_at_it | in careful mode the drone comes down from high up while the person walks at it |  | 3.4 / 7.8 | 7.4 / 9.6 |  | 2.9 / 2.2 | pass |
| takeoff | take-off in careful mode, then follow |  | 4.4 / 12.6 | 9.9 / 5.3 |  | 2.3 / 2.4 | pass |
| downwind | 100 m out and back in careful mode, on the way back the wind blows from behind |  | 4.0 / 7.9 |  | 93 / 108 | 2.9 / 2.7 | pass |
| looks_away | flies along beside the person with the camera on something else, a stranger walks through that picture, then on after the person |  | 3.8 / 11.2 |  |  | 1.9 / 3.2 | pass |
| lost_film | person walks behind a building during a shot of the plan | 1.14 / 2.12 | 4.0 / 8.4 |  | 47 / 50 | 3.3 / 2.7 | pass |
| hedges_tailwind | planned path over three hedges that end at the height of the path, wind from behind | 1.19 / 1.47 | 3.9 / 11.3 |  |  | 2.7 / 2.4 | pass |
| hedges_headwind | planned path over three hedges that end at the height of the path, wind from ahead | 1.47 / 1.75 | 4.8 / 11.1 |  |  | 2.8 / 3.2 | pass |
| hedges_light_wind | planned path over three hedges that end at the height of the path, light wind from any side | 1.10 / 1.75 | 3.8 / 11.5 |  |  | 2.8 / 2.8 | pass |
| poles_run | follow a runner (S 2.8 m/s, L 5 m/s) past poles and along a wall in dim light | 1.51 / 3.03 | 4.6 / 14.8 | 179.3 (known) / 486.7 (known) |  | 3.1 / 3.7 | known limit |

| what sees the way, m/s | Dragon-S by day | dim light | Dragon-L by day | dim light |
| --- | --- | --- | --- | --- |
| scanner and the phone's depth: the camera looks along the way | 2.6 | 2.6 | 2.2 | 2.5 |
| scanner alone: the camera looks elsewhere | 1.7 | 2.5 | 1.5 | 2.3 |
| the phone's depth alone: the scanner has failed, the camera looks along the way | 2.3 | 2.3 | 1.5 | 1.5 |
| ring alone: the scanner has failed, the camera looks elsewhere | holds | holds | holds | holds |
