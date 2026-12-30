# Multi-crew: several players in one aircraft

Players are one crew when they are in the same multiplayer game, fly as an aircraft, use the same
CALLSIGN, and have MULTI-CREW on (main menu, or SETTINGS in the game). Everyone sets the same AIRCRAFT too.
One player in the game hosts as usual; it can be a member of the crew or anyone else.

Code: `multicrew.py` (who is in a crew, following the aircraft), `vASW.py` (the rest).

## What the crew shares

- **Position.** A member without a running simulator goes by the crewmate's simulator. The top bar then
  shows CREW POSITION instead of the simulator link. In a shared cockpit each member uses their own simulator.
- **Channels.** The crew has one block of channels, whoever launches.
- **Falling buoys** on the map and card, and in each member's simulator.
- **Bearing lines** marked on an azigram.
- **The Poseidon's launchers.** A member whose vASW isn't connected to the aircraft launches from the
  crewmate's: same BUOY AVAIL light, and the buoy is taken out of that aircraft (see `p8_cockpit_link.md`).
- **One dipping sonar, one AUTO drop.** A second member can't lower a sonar or turn AUTO on.

Buoys, torpedoes, contacts and radio messages were already shared with everyone by the host.
Everyone else sees the crew as one aircraft. Displays, radar settings and ARM stay each member's own.

## Messages

Position packets (`vASW-peer`) and the host's `players` list also carry `crew`, `follow` (no simulator of
their own), `auto`, `height` (feet) and `p8` (sonobuoys left in the aircraft, or null).

`vASW-crew` packets go straight between members:
`{"kind":"vASW-crew","id","action_id","event":"buoy","selection","channel","release","spend"}` and
`{"kind":"vASW-crew","id","action_id","event":"line","channel","bearing","freq","label"}`.
`spend` is the id of the member whose aircraft the buoy comes out of, or null.

## Limits

- All members need this version. With an older host the crew still works, but each member gets their own channels.
- Two members launching the last buoy within about a second of each other can both succeed.
- Players joined with `--server-host` don't get each other's `vASW-crew` packets, only what the host sends.
