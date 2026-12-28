# US regulations for Dragon-S and Dragon-L

As of 2026-12-26. Research notes for a hobby project, not legal advice.

**How this was checked.** This session's network policy blocked direct page fetches (faa.gov, docs.fcc.gov and others did not resolve). Government pages were therefore read as search-engine extracts, not in full. Each claim carries a tag:

| Tag | Meaning |
|---|---|
| **[P]** | Extract of the primary source itself (FAA, FCC, eCFR, NPS, state agency, or the CBO's or manufacturer's own document) |
| **[S]** | Secondary source only (trade press, law firm, drone-law blog, retailer) |
| **[I]** | My inference or an engineering estimate, not a quoted rule |
| **[U]** | Unverified or conflicting. Resolve before relying on it |

---

## 1. What this means for the Dragon design and for flying it

### Design requirements

| # | Constraint | Number | Applies to | Basis |
|---|---|---|---|---|
| D1 | Both drones are over 250 g, so each needs registration, exterior marking and Remote ID | 0.55 lb / 250 g takeoff mass, phone included | Both | §2.2, §4 |
| D2 | Carry a **purchased** Remote ID broadcast module that is on an FAA-accepted Declaration of Compliance. A self-flashed ArduRemoteID/ESP32 does not qualify | Budget 5 g, 3.3–17 V, about 15 mA average | Both | §4 |
| D3 | The person at the controls must be able to see the aircraft at all times. With a broadcast module, a visual observer does not substitute | Follow distance limited by eyesight, not radio range | Both | §2.4 |
| D4 | Altitude cap is above the **ground under the drone**, not above takeoff | 400 ft / 121.9 m AGL. Suggest a 110–115 m software limit [I] | Dragon-L | §2.5 |
| D5 | Pilot override must always win over the phone | Dedicated RC switch to manual or Loiter, plus link-loss RTL | Both | §2.4 |
| D6 | Never fly over people or moving vehicles | Lateral offset enforced in the tracking code | Both | §5 |
| D7 | Stand-off distances (AMA table) | ≤2.0 lb: 10 ft pilot, 25 ft spectators, 50 ft vehicles/structures. >2.0 lb: 25 / 60 / 80 ft | S is in the light tier, L in the heavy tier | §2.3 |
| D8 | Night lights | Anti-collision light visible 3 statute miles, with orientation visible | Both, if flown at night | §2.6 |
| D9 | Flight packs under 100 Wh, with Wh printed on the label | 4S LiPo ≤ 6.7 Ah, 6S LiPo ≤ 4.5 Ah | Both | §8 |
| D10 | Radios: buy FCC-certified transmitter and ESP32 modules, keep the supplied antenna type | 1 W conducted max, antenna ≤ 6 dBi | Both | §7 |
| D11 | Avoid thermal cameras and LiDAR rangefinders | Named in a pending FCC proposal | Both | §7.3 |

### Before the first flight

1. Pass TRUST (free, online) and carry proof.
2. Buy the Remote ID module. Search its serial number at `uasdoc.faa.gov` before paying, or at least before flying.
3. Register in FAA DroneZone as a **recreational flyer** ($5, 3 years, one number covers everything). Add Dragon-S and Dragon-L to the inventory, each with the module's serial number.
4. Put the registration number on the outside of both airframes.
5. Choose one FAA-recognized CBO and be able to name it. I suggest Flite Test (FTCA); see §2.3.
6. **Foreign visitors:** get the FAA to confirm your registration route in writing first. Its web page is ambiguous for a home-built drone (§3).

### Before every flight

1. Check a B4UFLY app for airspace class and TFRs. Get LAANC approval in controlled airspace.
2. In Nevada, check the distance to the nearest public airport. Under 5 miles needs FAA authorization or airport consent, **even in Class G** (§6.3).
3. Check who manages the land. National Parks, wilderness areas and Navajo Nation land are all no.
4. Confirm the Remote ID module reports a good self-test and position fix.
5. Fly for fun only. A monetized channel or a sponsor moves the flight under Part 107 [S].

### Short answers

- **Las Vegas Strip: do not fly.** Section 6.2 gives the reasons and the alternatives.
- **Follow-me is allowed** if you can see the drone, can take over instantly, and it stays off people.
- **A sub-250 g build is not realistic** with an iPhone on board.
- **Buying parts in the US is still legal.** Buy radios early, and buy all parts before 9 February 2027 if you can (§7).

---

## 2. Recreational flyer rules (49 USC 44809)

### 2.1 The conditions

The FAA's current guidance is Advisory Circular **91-57D**, issued 24 June 2025. It replaced 91-57C and reflects section 928 of the 2024 FAA Reauthorization Act [P] ([FAA](https://www.faa.gov/regulations_policies/advisory_circulars/index.cfm/go/document.information/documentID/1044036)). The AMA calls the changes largely administrative ([AMA](https://amablog.modelaircraft.org/amagov/2025/07/14/faa-releases-updated-advisory-circular-ac-91-57d-what-you-need-to-know/)).

A recreational flight must:

- be strictly recreational;
- follow the safety guidelines of an FAA-recognized CBO (membership is not required);
- stay within visual line of sight of the operator, or of a co-located observer in direct communication;
- have prior authorization in Class B, C, D and airport surface Class E airspace;
- stay at or below 400 ft AGL in Class G;
- be flown by someone who passed TRUST and carries proof;
- use a registered and marked aircraft ([FAA recreational flyers](https://www.faa.gov/uas/recreational_flyers), [49 USC 44809](https://uscode.house.gov/view.xhtml?req=44809&edition=prelim)) [P].

A flyer who breaks the CBO guidelines loses the exception and is treated as operating under Part 107 [P] ([FAA](https://www.faa.gov/blog/clearedfortakeoff/know-rules-operating-drones-over-people)).

### 2.2 Registration and marking

- Required above 0.55 lb (250 g). $5, valid 3 years, minimum age 13. One recreational registration covers the whole inventory [P] ([FAA](https://www.faa.gov/uas/getting_started/register_drone)).
- The number must be visible on the exterior [P] ([FAA FAQ](https://www.faa.gov/faq/do-i-need-register-my-drone-and-if-so-how-do-i-register)).
- One Remote ID module may be moved between drones if each drone is listed in the same inventory with that module's serial number [P] ([FAA Remote ID](https://www.faa.gov/uas/getting_started/remote_id)).

### 2.3 Community-based organizations

The FAA list shows four: AMA, First Person View Freedom Coalition (FPVFC), Flite Test Community Association (FTCA) and STEM+C [P] ([FAA](https://www.faa.gov/uas/recreationalfliers/faa-recognized-community-based-organizations)).

| CBO | People | Follow-me / autopilot | Night | Tag |
|---|---|---|---|---|
| **AMA** ([560](https://www.modelaircraft.org/system/files/documents/560.pdf), [handbook](https://www.modelaircraft.org/sites/default/files/documents/100.pdf)) | By mass. ≤2.0 lb: 10 ft pilot/helpers, 25 ft spectators, 50 ft vehicles/structures. >2.0 lb: 25 / 60 / 80 ft | Allowed. Pilot must be able to resume manual control. For phone-driven follow-me, a remote control "should be available for a spotter" | Not confirmed | [P], document dated 2021 |
| **FTCA** ([guidelines](https://ftca.flitetest.com/safety-guidelines/)) | 50 ft lateral from spectators, never directly over people | Allowed if in direct control, in VLOS, and overridable at all times, including RTH | 3-statute-mile light, or a well-lit area | [P], page is about 4 years old |
| **FPVFC** ([guidelines](https://fpvfc.org/safety-guidelines)) | A 25 ft buffer appears in the 2020 version; the current figure is unclear | Nothing found on follow-me | Not confirmed | [U] |
| **STEM+C** ([page](https://stemplusc.org/stemc-cbo/)) | Text not retrieved | Text not retrieved | Text not retrieved | [U] |

**Recommendation [I].** Name FTCA as the CBO, because the AMA text expects a second person with a remote and this is a solo project. Program the AMA stand-off distances as software minimums, since they are the only ones scaled by mass. Use the FTCA 50 ft rule for bystanders where it is stricter:

| Minimum distance in software | Dragon-S (<2 lb) | Dragon-L (>2 lb) |
|---|---|---|
| From the pilot/subject | 3.5 m | 8 m |
| From bystanders | 16 m | 19 m |
| From vehicles and structures | 16 m | 25 m |

(Rounded up from 10, 25, 50, 60 and 80 ft.)

Dragon-S in tight or crowded spaces is where this bites. "More people around" is not a use case the rules support outdoors. Indoor flight is outside FAA airspace rules [I], but needs the property owner's permission.

### 2.4 Does autonomous follow-me satisfy line of sight?

**Yes, if you can see the drone throughout.** I found no FAA rule or guidance that bans automated modes for recreational flyers. AC 91-57D reportedly mentions automated features such as return-to-home and keeps the flyer responsible [P]. I could not read its full text, so any follow-me wording there is [U].

Two layers apply, and the second is stricter:

1. **44809** allows line of sight by the operator *or* a co-located visual observer. Vision must be unaided except for corrective lenses [P] ([AC 91-57D copy](https://skybrary.aero/sites/default/files/bookshelf/36369.pdf)).
2. **Remote ID by broadcast module, 14 CFR 89.115(a)**: "The person manipulating the flight controls ... must be able to see the unmanned aircraft at all times throughout the operation" [P] ([eCFR](https://www.ecfr.gov/current/title-14/chapter-I/subchapter-F/part-89/subpart-B/section-89.115)). Both Dragons will fly this way, so an observer cannot stand in for the pilot [I].

Consequences for the software [I]:

- Being filmed does not break the rule. Walking into trees while the drone stays above them does.
- Do not offer shots that pass behind terrain, buildings or canopy. If the subject is lost, stop and hover, then RTL.
- Set a maximum follow radius from your own eyesight test. Start at 60 m for S and 150 m for L; these are engineering guesses, not legal limits.
- Keep the RC transmitter in hand. It is also what satisfies the CBO override requirement.

### 2.5 The 400 ft ceiling

- The limit is measured above ground level below the aircraft. A default ArduPilot altitude fence measures above *home*, so it does not enforce this rule in hills [I].
- **Cliff-edge risk [I]:** launch at a canyon rim, fly 50 m out over a 300 m drop, and the drone is instantly at 300+ m AGL. That breaks the rule although it never climbed. Dragon-L needs a terrain-aware limit.
- Part 107's extra height near tall structures is not part of the recreational exception [I].
- Flights above 400 ft are possible only at approved fixed sites. H.R. 6460, which would widen that for Class E, passed the House on 24 March 2026; I found no Senate passage ([Congress.gov](https://www.congress.gov/bill/119th-congress/house-bill/6460)) [P].

### 2.6 Night

Recreational night flight is allowed under the CBO's rules. The FAA "strongly recommends" CBOs require anti-collision lighting visible for 3 statute miles, or a sufficiently lit area [P] ([AC 91-57D](https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_91-57D.pdf)). FTCA requires it.

### 2.7 What changed in 2025–2026

| Item | Status as of late December 2026 | Effect on Dragon |
|---|---|---|
| **Part 108 (BVLOS)** | Not final. At White House review since 10 July 2026, statutory date of 7 December 2026 missed, nothing published as of about 14 December [S] ([1](https://droneauthority.org/laws/part-108), [2](https://uashield.com/guides/part-108-bvlos-status)). Some sites wrongly call it final | None. No BVLOS for hobbyists |
| **Executive Orders 14305 and 14307** | Signed 6 June 2025 ([White House](https://www.whitehouse.gov/presidential-actions/2025/06/restoring-american-airspace-sovereignty/)) [P] | Indirect: drives the next two rows |
| **Section 2209 rule** (sites can request drone restrictions) | Proposed 6 May 2026, Docket FAA-2026-4558. No final rule found [S] ([Venable](https://www.venable.com/insights/publications/2026/05/faa-releases-section-2209-proposed-rule-on-drone)) | Watch in 2027 |
| **SAFER SKIES Act** | In force. Trained state and local police may track and, for a credible threat, disable drones, under an interim rule effective 1 July 2026 [S] ([HSToday](https://www.hstoday.us/subject-matter-areas/unmanned-vehicles/new-federal-counter-drone-rule-gives-local-police-and-corrections-agencies-authority-to-detect-disable-dangerous-drones/)) | A drone near an event can lawfully be taken down |
| **FAA enforcement policy** | Legal action is now the default for flights that endanger people or violate airspace (January 2026) [S] ([DroneLife](https://dronelife.com/2026/02/06/faa-tougher-stance-unauthorized-drone-operations/)) | Expect fines, not warnings |
| **Southern border TFR** | No drones within 1 nautical mile of the US–Mexico border, surface to 400 ft, 19/20 October 2026 to 19 October 2027 [S] ([DroneLife](https://dronelife.com/2026/10/16/drone-flight-restrictions-us-mexico-border/)) | Hard no-fly zone in CA, AZ, NM, TX |
| **DHS "moving no-fly zone" NOTAM 6/4375** | Cancelled 15 April 2026. Now a caution-only advisory for vehicles, plus fixed-site restrictions under FDC 6/3366 to April 2028 [S]/[P] ([FAA TFR](https://tfr.faa.gov/tfr3/?page=detail_6_3366), [AMA](https://amablog.modelaircraft.org/amagov/2026/04/16/national-security-notam-6-3366/)) | Stay away from federal convoys and sites |
| **Stadium TFR** | Standing: 3 nm radius, up to 3,000 ft, venues of 30,000+ seats, 1 hour before to 1 hour after major games [S] ([overview](https://dronedesk.io/blog/faa-restrictions-on-drones-during-stadium-events-explained/)) | Allegiant Stadium covers much of the Strip on game days [I] |

**Penalties [U].** Most 2026 coverage gives up to $75,000 per violation; other sources say $27,500 for individuals. I could not confirm either on an FAA page.

---

## 3. Foreign visitors

Foreign nationals may fly recreationally. They need TRUST like anyone else [P] ([FAA international operators](https://www.faa.gov/uas/resources/foreign_operators)). The FAA does not recognize foreign drone licenses.

| Situation | Route | Tag |
|---|---|---|
| US citizen or permanent resident | Normal DroneZone registration | [P] |
| Visitor, drone **registered in another country**, with Remote ID | File a free Notice of Identification in DroneZone. Carry the Confirmation of Identification at the control station. It expires after one year | [P] ([89.130](https://www.ecfr.gov/current/title-14/chapter-I/subchapter-F/part-89/subpart-B/section-89.130)) |
| Visitor, drone **not registered anywhere** (a fresh home-build) | Register in DroneZone. The result is a "recognition of ownership", not US registration | [P] but **ambiguous**, see below |

**The ambiguity.** The FAA page also says that if a drone "is not registered in a country outside the United States and/or does not have Remote ID", it may only fly inside a FRIA. Read literally, a visitor's home-built drone would be confined to a FRIA *even with* a Remote ID module, unless it is registered abroad first. The regulations do not clearly say that. The page is about two years old.

**Do this if you are a visitor:** ask the FAA UAS Support Center in writing before flying. If the answer is unclear and your home country can register the drone, register it there and file the Notice of Identification. That route matches the page's wording exactly [I].

---

## 4. Remote ID for a home-built drone

### 4.1 What is required

A home-built drone is exempt from the Remote ID *production* rules but **not** from the *operating* rules [P] ([14 CFR 89.501](https://www.law.cornell.edu/cfr/text/14/89.501), [final rule](https://www.federalregister.gov/documents/2021/01/15/2020-28948/remote-identification-of-unmanned-aircraft)). There are two legal options:

1. **Broadcast module.** Its serial number must be on an FAA-accepted Declaration of Compliance (DoC) *and* in your registration. It must work from takeoff to shutdown. If it fails in flight, land as soon as practicable.
2. **Fly only inside a FRIA**, within line of sight. These are mostly model-club fields, so this is useless for travel but fine for test flights.

### 4.2 Is a self-built ArduRemoteID (ESP32) module enough?

**No, not on its own.** The rule tests whether the module's serial number is on an FAA-accepted DoC, and a self-flashed board is on none.

- The home-built exemption covers "unmanned aircraft". It does not mention modules [P].
- Whoever produces a module must meet 14 CFR 89.520 and 89.530: tested to an accepted means of compliance, a standard-format serial number, a label, audits and product support [P] ([eCFR Part 89](https://www.ecfr.gov/current/title-14/chapter-I/subchapter-F/part-89)).
- The ArduRemoteID project says the same: compliance is the user's or manufacturer's responsibility, and US manufacturers must file a DoC [P] ([README](https://github.com/ArduPilot/ArduRemoteID)).
- Could you file your own? FAA AC 89-2 says the producer may be an individual, while the FAA consumer page says submissions come only from manufacturers. The paperwork is out of proportion for one drone either way [I].
- Some blogs say DIY ESP32 modules are acceptable. That contradicts the regulation.

Use ArduRemoteID on the bench only. Do not transmit it in flight beside the certified module, because two identities for one aircraft would be misleading. With a standalone module, leave ArduPilot's OpenDroneID feature off [I].

### 4.3 Modules

A third-party mirror counted 487 accepted declarations, 90 of them broadcast modules, on 27 November 2026 [S] ([lookup](https://droneauthority.org/tools/remote-id-lookup)). I could not open the FAA list. **Verify each number at [uasdoc.faa.gov](https://uasdoc.faa.gov/listDocs/RID000000056) before buying.**

| Module | Mass | Size (mm) | Position source | Power | Price | FAA tracking no. | Buy in US |
|---|---|---|---|---|---|---|---|
| Phoenix UAS mRID | 2.2 g | 24×14×8 | **Needs external** u-blox M9/M10 | 3.3–5 V, <40 mA | [$59](https://www.phoenixuas.us/store) | RID000000679 (maker's claim) | Phoenix UAS, Rotor Riot, DIYFPV |
| **Dronetag BS** | 1.5 g with wire antennas, 3 g in enclosure; V2 listed at 5 g | 23×16×12 | **Built in** (u-blox M10) | [3.3–17 V, 15 mA avg, 50 mA max](https://help.dronetag.com/dronetag-bs/specification/) | [$89](https://shop.dronetag.com/products/41-dronetag-bs.html) to [$102](https://www.dronenerds.com/collections/dronetag/products/dronetag-bs-remote-id-solution-for-fpv) | RID000000257 (mirror) | DroneNerds, [Lumenier](https://www.lumenier.com/products/dronetag-bs-v2-remote-id-module), GetFPV |
| BlueMark db122fpv | 4 g | 28×28×4 | **Needs external** NMEA/UBX | From drone | [about $45](https://dronescout.co/product/dronebeacon-db122fpv-remoteid-broadcast-module/) | [RID000000175](https://download.bluemark.io/db122fpv.pdf) | Ships from the Netherlands; US stock not found |
| Flite Test EZ ID | 10 g | not found | not confirmed | not found | [$70](https://www.readymaderc.com/products/details/85732-flite-test-ft-ez-id-remote-id-module) to $109 | not found | ReadyMadeRC |
| BlueMark db150 | 12.5 g | not found | Built in [U] | not found | not found | [RID000001962](https://download.bluemark.io/db150.pdf) | not found |
| Ruko R111/R111S | 13.5 g | not found | Built in, own battery | Internal, about 5 h | [$40–50](https://www.ruko.net/products/ruko-r111-remote-id-module) | not found | Ruko |
| Holy Stone HSRID01 | 11–14 g (conflicting) | not found | Built in, own battery [U] | Internal [U] | about $90 | [RID000000290](https://autelpilots.com/threads/holy-stone-rid-module-is-available.11656/) | Holy Stone. Update firmware: [CVE-2024-52876](https://nvd.nist.gov/vuln/detail/CVE-2024-52876) |
| Spektrum SkyID | 14 g | not found | Built in [U] | not found | $55–99 | not found | ReadyMadeRC |
| BlueMark db120 | about 25 g | not found | Built in [U] | not found | $149 | [RID000000058](https://download.bluemark.io/db120.pdf) | not found |

Prices and stock came from cached retailer pages. The Dronetag DRI (1.5 g) and BlueMark db300 are integration parts for manufacturers, so skip them.

### 4.4 Pick

**Dronetag BS.** Reasons:

- It has its own GNSS receiver, so a Remote ID fault and a flight-controller GPS fault stay separate.
- It needs only power, with no link to ArduPilot. The mRID sits in the GPS wiring, and one retailer lists its ArduPilot support as "testing pending".
- One unit can serve both drones if both are in your inventory.

Allow 5 g and a clear sky view for its antenna, away from the phone. **Cheapest alternative:** BlueMark db122fpv (4 g, about $45), if you accept wiring it to the GPS.

Check when buying: the V2 may have a different declaration from the original BS [U]. Ask the seller for the tracking number.

---

## 5. People, vehicles and the 250 g question

- The FAA states that neither Part 107 nor 44809 permits flight **over people or over moving vehicles**. Part 107 has separate exceptions for certified aircraft categories or waivers [P] ([FAA](https://www.faa.gov/blog/clearedfortakeoff/know-rules-operating-drones-over-people)).
- "Over" means directly above any part of a person. Flying *near* people is governed by the CBO distances in §2.3.
- **Yourself:** I found nothing that says whether a recreational flyer may hover over their own head. Treat the subject as a person and keep a lateral offset [I]. A top-down selfie shot needs a tilted camera from the side.
- **No crowds:** the FAA says no recognized CBO's guidelines allow recreational flight over open-air crowds [P].
- Prop guards on Dragon-S reduce injury. They do not create any legal permission.

**Why 250 g matters.** At or below 0.55 lb, a recreational drone needs no registration or Remote ID. Line of sight, airspace, TRUST and people rules still apply.

**Can Dragon get there? No [I].** The limit includes everything on board:

| Phone | Mass | Left for the entire drone |
|---|---|---|
| iPhone Air | [165 g](https://www.macrumors.com/2025/09/09/iphone-air-weight/) | about 84 g |
| iPhone 17 Pro | [206 g](https://www.macrumors.com/2025/09/09/iphone-air-weight/) | about 43 g |
| iPhone 17 Pro Max | 233 g | about 16 g |

About 84 g would have to cover four motors, props, guards, frame, electronics, GPS, battery and a safe phone mount. Design for registration and Remote ID instead.

---

## 6. Where you can fly

FAA rules govern the air. Landowners govern takeoff, landing and operating from the ground. You need both.

### 6.1 By land type

| Land | Status | Tag and source |
|---|---|---|
| **National Parks** and all NPS sites (Grand Canyon, Zion, Yosemite, Death Valley, Lake Mead) | **Banned** to launch, land or operate. Misdemeanor, up to 6 months and $5,000 | [P] [NPS](https://www.nps.gov/articles/uncrewed-aircraft-in-the-national-parks.htm) |
| **Designated wilderness** (any agency) | **Banned** | [P] [Forest Service](https://www.fs.usda.gov/managing-land/fire/aviation/uas/recreation), [BLM](https://www.blm.gov/arizona/public-room/fact-sheet/permits-and-regulations) |
| **National Forests** outside wilderness | Generally allowed. Check local closures. Avoid campgrounds, trailheads, wildlife and fires | [P] same Forest Service page |
| **BLM land** outside wilderness | Generally allowed. Some areas need a permit, for example Alabama Hills, CA | [P] BLM |
| **National Wildlife Refuges** | Banned | [S] |
| **Navajo Nation**, including Monument Valley | **Banned** everywhere on the Nation. Antelope Canyon too, per a secondary source | [P] [Navajo Parks](https://navajonationparks.org/permits/commercial-film-photography) |
| Other tribal land | Assume no without written permission | [I] |
| **Cities** | Varies by city code | see below |

### State parks

| State | Rule | Tag and source |
|---|---|---|
| **Nevada** | Aircraft may take off or land only where the park supervisor approves (NAC 407.125). Several parks explicitly ban drones. Assume no at Valley of Fire unless the park says yes | [P] [NAC 407](https://www.leg.state.nv.us/nac/NAC-407.html), [example](https://parks.nv.gov/cave-rock-state-park-park-rules). Valley of Fire itself: [S] |
| **California** | Banned in wilderness, cultural and natural preserves. Elsewhere set by district orders, many of which ban drones. Check each park | [P] [CA State Parks](https://parks.ca.gov/?page_id=29229) |
| **Utah** | Permit needed. **Dead Horse Point:** November–February only, $10/day, not at the main viewpoint. **Goblin Valley:** year-round permit, $15/day, no weekends or holidays March–October | [P] [Dead Horse](https://stateparks.utah.gov/parks/dead-horse/drone-regulations/), [Goblin Valley](https://stateparks.utah.gov/parks/goblin-valley/drone/). Confirm fees |
| **Arizona** | All recreational drone use prohibited | [P] [AZ FAQ](https://azstateparks.com/frequently-asked-questions-faq-about-arizona-state-parks-trails) |
| **Colorado** | Not allowed except in designated areas. Cherry Creek and Chatfield have model fields | [P] older [text](https://www.law.cornell.edu/regulations/colorado/2-CCR-405-1-100), [S] for the fields |

**California from 1 January 2027 (AB 2113):** no flying within 400 ft of amusement parks or outdoor ticketed events, $500 fine [S] ([summary](https://droneauthority.org/news/california-ab-2113-signed-400-foot-drone-ban-events-amusement-parks-2027)).

### 6.2 Las Vegas Strip: do not fly

1. **Airspace.** The Strip is in Harry Reid's Class B airspace. Several sources report a LAANC grid ceiling of **0 ft**, so there is no instant approval [S] ([local club](https://www.lvhdp.com/where-to-fly/on-the-las-vegas-strip)). I could not open the FAA facility map.
2. **Manual approval is not a practical route.** Sources disagree on whether recreational flyers can even request it for a 0 ft cell. Quoted times run from days to 90 days [U].
3. **State crime.** Flying within 5 miles of an airport without airport consent or FAA authorization is a misdemeanor under NRS 493.109 [P] ([Nevada Legislature](https://www.leg.state.nv.us/nrs/nrs-493.html)).
4. **People and traffic.** Crowds and moving cars are almost everywhere below.
5. **Property.** Casinos are private land and can refuse launches and remove you. I found no published MGM or Caesars drone policy [U].
6. **Local code.** The *City* of Las Vegas bans launching from streets, rights-of-way and public parking lots (LVMC 13.58.030) [S]. Most of the Strip is in unincorporated Clark County, and I found no county ordinance specific to it [U].
7. **Events.** Stadium TFRs apply on Allegiant Stadium game days. Check tfr.faa.gov for New Year's Eve; I could not find whether a TFR is planned.

For Strip footage, use the iPhone in the hand or from an observation deck.

### 6.3 Legal alternatives near Las Vegas

| Place | Status | Note |
|---|---|---|
| **Red Rock Canyon NCA** (BLM) | Recreational drones allowed. No launch or landing in La Madre Mountain or Rainbow Mountain Wilderness | [P] [official FAQ](http://www.redrockcanyonlv.org/frequently-asked-questions/). The best scenic choice. One blog claims the Scenic Drive is off limits [U], so ask at the visitor center |
| **Clark County parks** | 28 approved since November 2025, up from 8 | [S] [DroneXL](https://dronexl.co/2026/02/07/clark-county-expands-drone-approved-parks/). Some are in controlled airspace |
| **Clark County Shooting Complex, Lone Mountain** | On the approved list. Listed as Class G | [S] [LVHDP](https://www.lvhdp.com/where-to-fly/clark-county-parks/list-of-clark-county-parks) |
| **Willie McCool field**, North Las Vegas | The only park that city designates for drones | [S] |
| **William Bennett Field** | Model-club field listed as a FRIA. Good for early test flights | [S], confirm it is current |
| **BLM dry lake beds** south of the city | Probably fine as ordinary BLM land | [U]. Check airspace and local closures |

**The 5-mile rule also applies in Class G**, where there is no LAANC approval to point to. Near a small public airport you would need the operator's consent [I]. Build a "nearest airport under 5 miles" warning into the app's preflight check.

### 6.4 iPhone apps

The old FAA "B4UFLY" app is retired. The FAA's B4UFLY page lists six approved providers: **Airspace Link (AirHub), Aloft (Air Aware), AutoPylot, Avision, FlightLoop and UASidekick** [P] ([FAA](https://www.faa.gov/uas/getting_started/b4ufly)). All but FlightLoop show iOS support; FlightLoop's was unclear. All six also provide LAANC, and any of them will show the same grid ceilings. AutoPylot is free and does both B4UFLY and LAANC [S].

---

## 7. FCC, radios and buying parts

### 7.1 Radio rules

- 2.4 GHz digital transmitters may use up to **1 W conducted**, limited to 8 dBm per 3 kHz, with antennas up to 6 dBi before power must drop [P] ([47 CFR 15.247](https://www.ecfr.gov/current/title-47/chapter-I/subchapter-A/part-15/subpart-C/subject-group-ECFR2f2e5828339709e/section-15.247)).
- **ExpressLRS is not a problem in itself.** Buy a transmitter with an FCC ID. The RadioMaster Boxer ELRS manual lists 2A337-BOXER-ELRS and up to 30 dBm on FCC firmware [P] ([manual](https://cdn.shopify.com/s/files/1/0609/8324/7079/files/Boxer_User_Manual.pdf)). At line-of-sight distances 100 mW is plenty [I].
- Small ELRS **receivers** also transmit telemetry. I could not confirm that common models have their own FCC IDs [U].
- **ESP32:** use modules with an FCC ID on the metal shield and keep the approved antenna type. Many Espressif modules are certified ([list](https://compliancetesting.com/fcc-testing-certification-for-espressif-esp32-devices/)) [S].
- **Your own boards:** 47 CFR 15.23 exempts home-built devices that are not sold, not made from a kit, and limited to five for personal use. You must still follow good engineering practice and cause no interference [P] ([15.23](https://www.law.cornell.edu/cfr/text/47/15.23)).

### 7.2 Covered List timeline

| Date | Action |
|---|---|
| 22 Dec 2025 | All foreign-made drones and "UAS critical components" added. **New** models cannot get FCC authorization ([DA 25-1086](https://docs.fcc.gov/public/attachments/DA-25-1086A1.pdf)) [P] |
| 7 Jan 2026 | Blue UAS and Buy American items exempted, later extended to 1 Jan 2028 ([fact sheet](https://docs.fcc.gov/public/attachments/DOC-423277A1.pdf)) [P] |
| 15 Jun 2026 | "Toy drones" exempted: no more than 150 g, no camera, GPS or brushless motors. **Does not help Dragon** ([DA 26-588](https://docs.fcc.gov/public/attachments/DA-26-588A1.pdf)) [P], criteria [S] |
| 21 Jul 2026 | **Proposal** to stop import and sale of existing foreign "military-grade" models: 55 lb and up, thermal, LiDAR, docks, sprayers. Not final as of mid-December ([DA 26-758](https://docs.fcc.gov/public/attachments/DA-26-758A1.pdf)) [P]/[S] |
| 13 Oct 2026 | New devices cannot contain logic parts made by companies *named* on the list ([FCC 26-50](https://docs.fcc.gov/public/attachments/FCC-26-50A1.pdf)) [P]. I found nothing naming Espressif |
| **22 Dec 2026** | Import and sale of nine DJI-linked brands and XAG prohibited, 60 days after Federal Register publication ([DA 26-1374](https://docs.fcc.gov/public/attachments/DA-26-1374A1.pdf)) [P]. Not relevant to Dragon parts |

### 7.3 What this means for a hobby build

- **Owning, building and flying are not restricted.** The FCC says the list does not affect continued use of devices already bought. Nothing needs authorization now that did not need it before [P] ([FCC FAQ](https://www.fcc.gov/covered-list-faqs-uas-and-uas-critical-components)).
- The FCC's component list names flight controllers, radios, navigation, sensors, batteries and motors. It reads this as parts "designed and intended primarily" for drones.
- **Bare motors, ESCs and batteries** contain no radio, so the authorization freeze should not reach them [I]. The FCC says this directly only about generic batteries.
- **Radio parts** are where supply will tighten: existing certified models can be sold, new foreign ones cannot be certified. Choose established parts and buy spares.
- **Avoid thermal and LiDAR parts.** The July proposal would hit their sale, not your use of them. Prefer an optical-flow or barometric solution, or buy a rangefinder early.
- **Tariffs.** Proclamation 11055 put 25% on imported small drones from 3 September 2026. A 25% duty on drone parts starts **9 February 2027** [S] ([KPMG](https://kpmg.com/us/en/taxnewsflash/news/2026/08/united-states-section-232-tariffs-drones-components.html), [GHY](https://www.ghy.com/trade-compliance/us-section-232-tariffs-drones-uas-components/)). Sources disagree on whether separately imported motors are covered [U]. Order before then.

I found no reporting on actual hobby-shop stock levels [U].

---

## 8. Travel and privacy

### Batteries on planes

| Rule | Tag |
|---|---|
| Spare lithium batteries go in **carry-on only**. Remove them if a bag is gate-checked | [P] [FAA PackSafe](https://www.faa.gov/hazmat/packsafe/resources/airline-passengers-batteries) |
| Up to 100 Wh: allowed, no FAA quantity limit for personal use | [P] |
| 101–160 Wh: airline approval, maximum two spares. Over 160 Wh: forbidden | [P] [chart](https://www.faa.gov/hazmat/packsafe/printable-chart) |
| Protect terminals: tape, original packaging, or a separate bag each | [P] |
| Power banks, including a MagSafe pack: carry-on. Two per person on international flights since 27 March 2026, no recharging on board | [S] |
| IATA may drop the 101–160 Wh option in 2027 | [U] single source |

Keep every flight pack under 100 Wh. Volts × amp-hours gives watt-hours, so 6S at 4.5 Ah is 99.9 Wh and 4S at 6.7 Ah is 99.2 Wh. Buy packs with Wh printed on the label; airline staff may refuse unlabelled home-made packs [I]. Check your airline's own limit.

### Privacy

- **Nevada (NRS 493.103):** a property owner can sue if you fly under 250 ft over their land *again* after being told not to. Treble damages for injury. Takeoff and landing are excluded [P] ([text](https://nevada.public.law/statutes/nrs_493.103)).
- **California (Civil Code 1708.8):** liability for entering airspace over someone's land to capture private activity. Penal Code 647(j) covers recording where privacy is expected [S].
- **Arizona, Utah, Colorado:** not verified [U].
- **Practice:** film yourself, not strangers, and stay off windows, yards, campsites and wildlife. Remote ID broadcasts your takeoff position publicly.

---

## 9. Still open

1. **FAA answer for a visitor's unregistered home-built drone** (§3). This is the one that could stop the project for a foreign visitor.
2. DoC numbers for the exact module revision bought, checked at uasdoc.faa.gov.
3. Full text of AC 91-57D on automated modes, and the current FTCA guidelines.
4. LAANC grid values for the Strip and the chosen Clark County park.
5. Part 108 and Section 2209: re-check in January 2027.
6. Civil penalty maximum for an individual ($75,000 or $27,500).
7. Arizona, Utah and Colorado privacy statutes.

To let a future session read the primary pages, allow these hosts in the environment's network settings: `www.faa.gov`, `uasdoc.faa.gov`, `www.ecfr.gov`, `docs.fcc.gov`, `www.fcc.gov`, `www.nps.gov`, `www.modelaircraft.org`, `ftca.flitetest.com`.
