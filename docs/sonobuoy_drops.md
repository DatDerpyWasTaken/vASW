# Sonobuoys falling in MSFS

Each DIFAR, DICASS or XBT you launch in MSFS leaves the aircraft as a black tube, opens a white
parachute after about a second, falls to the sea, splashes, and leaves an orange float with an
aerial. The float stays until the buoy's channel is given back.

**A buoy works once it is in the water.** Under the parachute it falls at about 30 m/s (100 ft/s), so:

| Height | Time to the water |
|---|---|
| 200 ft | 4 s |
| 500 ft | 8 s |
| 1,000 ft | 13 s |
| 10,000 ft | 1 min 45 s |

While it falls, the top right of the screen shows `BUOY 5 FALLING` with the seconds left, and the map
shows a parachute where the buoy is, with its channel and the same countdown.

It keeps some of the aircraft's speed at first and drifts with the wind, so it lands ahead of where
you let it go: about 330 m from a P-8 at 1,000 ft. Several can fall at once.

The `vasw-sonobuoy` folder must be in the MSFS Community folder, and MSFS restarted. Without it, in
X-Plane, or on deck, a buoy works after a second (an XBT at once) and nothing is shown.

In multiplayer the host works out the fall for everyone's buoys. Each player with the models sees
their own fall, and the host sees everyone's. If a player's vASW is older than this, their buoys work at once.

## Files

- `sonobuoy_drop.py`: the fall, and the program that moves the models in MSFS
- `sonobuoy_model/buoy_geometry.py`, `build_sonobuoy.py`: the shapes and the MSFS package
- `sonobuoy_model/reference/`: the photos it was made from, with who took each and its licence
  (`sources_*.json`); `collect_references.py` fetches them

## What it is based on

- 30 m/s: Ultra's SSQ-53D(3) and SSQ-553G datasheets
- Black tube, white labels, purple collar, four-cornered canopy on four lines: DVIDS 3542070 (USS Howard) and 9564660
- How the canopy comes out: patent US4423660A
- The mass (17 kg) and the canopy's size (0.8 m) are estimates that agree with 30 m/s. The splash's size and the float's shape are guesses.
