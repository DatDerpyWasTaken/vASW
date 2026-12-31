# Sea Radar and IR Camera

Both work from the ship models the simulator draws. vASW finds a ship's model by its title in the Community and Official folders, or beside vASW, and reads the same triangles. If a model is not on this computer, or is locked, a plain built-in ship of about the right size is used instead.

## Sea Radar

Press **SEA RADAR** on the MAP or RADAR page.

- **Echoes** come from each ship's shape, the way it faces and its range. Side-on ships are brightest. Nothing is drawn from the contact list.
- **Shadows** fall behind ships, turbines and hills. Low down, a big ship hides a small one behind it.
- **Clutter** comes from waves, rain, land and wind farms. **SEA FILTER** takes most of the sea away.
- **Submarines** show if surfaced. At periscope depth only the masts show, which are easy to miss in a rough sea.
- **Click an echo** for a close look, with the ship's own shadow. The click goes to the nearest echo, up to 16 pixels away. The square on the radar is the sea the close look covers, at its true size.
- **Sea state** is read from the simulator: its wind (MSFS) or its waves (X-Plane).
- **RANGE -** and **RANGE +** step from 0.5 NM out to the farthest the chosen radar goes. The horizon still limits what it sees.

### Radars

The radar is the one your aircraft carries. Change **AIRCRAFT** in the menu or in **SETTINGS**: EH10 has Blue Kestrel, EH10ASAC has Crowsnest, the Sea Kings have Searchwater and the rest have AN/APY-10.

The Sea Kings can't see 20 degrees each side of the nose. Turn to look there. A close look at something in that part says **MASKED**.

| | Blue Kestrel | Crowsnest | Searchwater | AN/APY-10 |
| --- | --- | --- | --- | --- |
| Aircraft | Merlin HM.2 | Merlin ASaC | Sea King | P-8 |
| Farthest range | 100 NM | 200 NM * | 200 NM | 200 NM * |
| Detection range | 25 NM on a small target | 35% over Searchwater | * | * |
| Beam width * | 1.5 degrees | 2.0 degrees | 2.0 degrees | 1.8 degrees |
| Close look detail | 3 m * | 5 m * | 8 m * | 1 m |
| Extra mode | | MTI | | PERISCOPE |

\* An estimate: no published figure was found.

- **MTI** (moving target indication) keeps only what moves towards or away from you at about 8 knots or more. Sea, land and stopped ships go, and so do ships crossing square-on. Turbine blades still show.
- **PERISCOPE** cuts the sea right down, so masts stand out. It goes out to 30 NM *.
- Crowsnest is there mainly to find aircraft. This page only shows the surface.

## IR Camera

Press **IR CAMERA**, or **SLEW IR** in a close look. It opens in its own window and needs a graphics card with OpenGL 3.3.

| Do this | To |
| --- | --- |
| Drag, or arrow keys | Steer |
| Wheel, or + and - | Zoom |
| Click, or Space | Track a ship or a place. Again to let go |
| B | White hot or black hot |
| G | Hold the gain |

Exhausts are the hottest thing on a ship, with a plume that bends downwind. Engine rooms and sunlit sides are warm. The sea looks colder where waves mirror the sky.

**Where the exhausts are** comes from, in this order:

1. `assets/ship_exhausts.json`: positions found by looking at each model that does not mark its own. An empty list means none, as on nuclear ships and barges. Add or correct a ship here: metres right, up and forward, then the radius.
2. The model's own smoke points, such as `Smoke_Center` or `FX_EXHAUST_L`.
3. Parts of the model named as a funnel or exhaust.
4. A guess: the top of the works aft of the middle.

**Position** comes straight from MSFS every frame (`sim_feed.py`). In X-Plane, or aboard a ship or submarine, it is worked out from vASW's own reports.

## What Is Made Up

- How strongly ships reflect is scaled to published averages for their size. Temperatures are typical values.
- Hills have the right coast but invented heights.
- MSFS does not share its wave height, so the waves are worked out from its wind. They will not match the simulator's wave for wave.
- German turbines are at their registered positions. Other wind farms are in the right place, to within a few miles, but in made-up rows.

## Sources

- Sea return: NRL sea clutter model, Gregers-Hansen and Mital, 2012.
- Blue Kestrel: 25 NM from [Wikipedia, AW101](https://en.wikipedia.org/wiki/AgustaWestland_AW101); 100 NM from the [Baloogan database](https://wiki.baloogancampaign.com/index.php/DataAircraft?ID=3336), which is for a game.
- Searchwater: 370 km from the [CMANO database](https://www.cmano-db.com/aircraft/37/), also for a game. The later radar's 30-40% more range from [FlightGlobal, 2002](https://flightglobal.com/sea-king-aew7-provides-step-change-for-uk-royal-navy/42914.article), and its moving target modes from [Wikipedia](https://en.wikipedia.org/wiki/Searchwater) and [Thales](https://www.thalesgroup.com/en/node/21641).
- AN/APY-10: modes from [Wikipedia](https://en.wikipedia.org/wiki/AN/APY-10). The 1 m detail is the published 0.9 m of the AN/APS-137 it replaced.
- Coast: Natural Earth 1:10m, public domain.
- UK wind farms: Renewable Energy Planning Database, UK government, Open Government Licence v3.0. A few positions corrected.
- Other wind farms: PyPSA powerplantmatching, CC BY 4.0.
