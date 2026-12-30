# Link to the RAF Poseidon aircraft

vASW and the RAF Poseidon MRA1 add-on talk on this computer only, at `http://127.0.0.1:8767`.
Code: `tactical_feed.py` (the server), `p8_link.py` (the counting), `vASW.py` (launching and the light).

- `GET /tactical`: the map for the cockpit display, refreshed once a second.
- `POST /p8`: the aircraft reports its launchers about twice a second.

## In play

With aircraft type P8 and multi-crew on in the aircraft, a DIFAR, DICASS or XBT can only be
launched if one is loaded in the aircraft. This covers LAUNCH, joining someone else's session and AUTO drops
(an AUTO drop waits until one is loaded). Torpedoes and dipping sonar are never held back.

BUOY AVAIL, over the LAUNCH button, matches the light in the cockpit. It shows only while the aircraft is
connected, and is blue when a buoy can be launched.

The cockpit's guarded RELEASE button launches the selected sonobuoy without vASW's own ARM.

Letting a torpedo go in the aircraft launches one in vASW with the selected frequency and mode, without
vASW's own ARM and whatever the launch bar shows. This works with multi-crew on or off.

With multi-crew off, another aircraft type, or no word from the aircraft for 10 seconds, vASW launches as usual.

## Messages

The aircraft sends `{"v":1,"mc":0|1,"loaded":0-30,"sid":"","ack":0,"rel":0,"torp":0}`: multi-crew, buoys loaded, the last
vASW run it saw, the last `used` it took out of its launchers, its count of RELEASE presses, and its count of torpedoes let go (0 if missing).

vASW answers `{"v":1,"sid":"","p8":true,"used":0,"done":0,"draws":true}`: this run of vASW, whether it is a P8 in a
session, sonobuoys launched under multi-crew, the last RELEASE dealt with, and
whether vASW shows falling buoys in the simulator (if not, the aircraft can).

- Buoys left = `loaded - (used - ack)`, or `loaded` if the `sid` isn't this run's.
- When the `sid` changes, the aircraft sets `ack` to `used` and takes nothing out.
- RELEASE presses and torpedoes are not acted on if they were made before the first post, during a silence of over
  10 seconds, or in a jump of more than 5.
- In a shared cockpit `torp` must not be synced between computers, or each vASW launches the same torpedo.
- Refused: posts from web pages (an `Origin` of http, https or null, 403), over 2 KB (413), or malformed (400).
