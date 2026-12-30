# Website ship feed — guide for the modvirtual.net agent

This guide is for the agent that builds and runs **modvirtual.net**. It explains
how to make the website the single source of surface ships for **vASW**, the
anti-submarine-warfare simulator used by MODv members.

## What we want

- Staff add, move and remove ships **on the website map**.
- The website publishes those ships at a new endpoint, **`GET /api/map/ships`**.
- vASW polls that endpoint every few seconds and mirrors it. A ship on the
  website appears in vASW, moves when the website moves it, and disappears
  when the website removes it.
- While vASW's Ship Source is set to WEBSITE (the default), users **cannot add
  surface ships inside vASW**. The website is the only way to add them, and
  vASW's random civilian traffic is switched off.

vASW already does all of this (from the next release after v0.3.6). The website
side is what's left.

## How the site works today (for reference)

The home page map already polls `GET /api/map/flights`, which returns:

```json
{
  "updatedAt": "2026-11-29T11:59:33.275Z",
  "flights": [
    { "callsign": "RRR2134", "latitude": 52.45859, "longitude": 9.68847,
      "altitude": 182, "groundspeed": 0, "heading": 2, "aircraft": "A332" }
  ]
}
```

The ship feed follows the same shape and conventions. Build it beside the
flights route (the site is a Next.js app, so that's `app/api/map/ships/route.ts`
next to the existing flights route) and reuse the same data access patterns.

## 1. Store ships

Add a `ships` table (or collection) with these fields:

| Field | Type | Notes |
|---|---|---|
| `id` | string, primary key | **Never changes** for the life of the ship. vASW uses it to match updates. A UUID is fine. |
| `name` | string, ≤ 32 chars | Shown in vASW, e.g. `HMS DUNCAN`. |
| `latitude` | number | Degrees, −90 to 90, WGS84. |
| `longitude` | number | Degrees, −180 to 180. |
| `heading` | number | Degrees **true**, 0–359. Direction of travel. |
| `speed` | number | **Knots**, 0–60. |
| `positionAt` | timestamp | When `latitude`/`longitude` were true. Update it **every** time the position, heading or speed changes. |
| `class` | string | One of the vASW classes below. |
| `team` | string | `BLUFOR`, `REDFOR` or `Neutral`. |
| `model` | string, optional | Exact MSFS SimObject title, e.g. `seafront-type45`. Leave empty to let vASW pick one for the class. |
| `modelLibrary` | string, optional | `Auto`, `Miltech Mission Hub`, `GAIST Ultra`, `Seafront Sightseeing` or `All Libraries`. Default `Auto`. |

Valid `class` values (anything else is treated as `Unknown`):

```
Destroyer, Frigate, Carrier, Civilian, Cruise, Fishing, Hospital, Cutter,
Tanker, Triton, Adelaide, Juan Carlos, Arleigh Burke, Independence,
Ticonderoga, Sinking Container Ship, Sinking Sail Ship, USV, Unknown
```

Only surface ships go in this feed, because anyone can open it. Submarines use a
separate private page. See `website_submarines.md`.

## 2. Publish `GET /api/map/ships`

Response, `Content-Type: application/json`:

```json
{
  "updatedAt": "2026-11-29T12:00:05.000Z",
  "ships": [
    {
      "id": "8f1c2d4e-0b7a-4c55-9b0e-2f6f7f1c9a10",
      "name": "HMS DUNCAN",
      "latitude": 50.30,
      "longitude": -4.20,
      "heading": 90,
      "speed": 12,
      "positionAt": "2026-11-29T11:58:40.000Z",
      "type": "Surface-Ship",
      "class": "Destroyer",
      "team": "BLUFOR",
      "model": "",
      "modelLibrary": "Auto"
    }
  ]
}
```

Rules vASW depends on:

1. **Always return every current ship.** The feed is a full snapshot, not a
   list of changes. A ship missing from the response is **deleted** in vASW.
2. **An empty list means "no ships"**, and vASW will remove them all. If the
   database or the page fails, return HTTP 5xx instead. vASW then keeps the
   ships it has and retries.
3. Timestamps are ISO-8601 in UTC with a `Z`, like the flights feed.
4. Don't cache the response for more than a couple of seconds
   (`Cache-Control: no-store` is simplest).
5. Keep it fast. vASW polls every 5 seconds from each host or single player.

### Movement: send `positionAt`, don't animate on the server

vASW moves each ship forward from its last known position using `heading` and
`speed`, counting from `positionAt`. So the website does **not** need to update
positions continuously. A ship steaming straight at 12 kn only needs one row
update when someone changes it.

When staff move a ship, change its course or change its speed, write the new
`latitude`, `longitude`, `heading`, `speed` **and** a fresh `positionAt`. If
you want waypoint routes later, do it the same way: when the ship reaches a
waypoint (computed on the server), write the new heading and position.

The website's own map should use the same rule to draw where a moving ship is
now, so the website and vASW show the ship in the same place:

```
distance_nm = speed * (now - positionAt) / 3600
position = point reached from (latitude, longitude) along heading for distance_nm
```

vASW caps this at 120 seconds past `positionAt` and works from its own clock.
Because of that, **any ship that is moving should get a fresh `positionAt`
(with the extrapolated position written back) at least once a minute.** A
scheduled job that rewrites moving ships every 30–60 seconds is enough.

## 3. Access control

Pick one and tell the vASW maintainer which you chose.

- **Public (simplest).** No auth, like `/api/map/flights`. Anyone can see the
  ships, including REDFOR positions.
- **Token (recommended if REDFOR positions should stay hidden).** Require
  `Authorization: Bearer <token>` and return 401 without it. Only the server
  operator gets the token. vASW reads it from the `VASW_SHIP_FEED_TOKEN`
  environment variable (or `website_ships.token` in `config.json`). Players
  without a token simply don't get the feed, and their vASW falls back to
  locally added ships.

Whichever you choose, don't send the token in the URL.

## 4. Admin UI on the map

Members with a staff role (re-use the site's existing role checks) need to be
able to:

- **Add** a ship by clicking the map, then filling in name, class, team, speed
  and heading (and optionally the model).
- **Move** a ship by dragging it, or by entering a lat/lon.
- **Change** its heading and speed.
- **Remove** it.

Every change must update `positionAt` (see above). Ordinary members and the
public should see ships on the map but never get these controls.

Draw ships with their own icon so they aren't confused with aircraft, and use
the team colours the map already uses for aircraft, if it has them.

## 5. Check it works

1. With no ships, `curl -s https://modvirtual.net/api/map/ships` returns
   `{"updatedAt": "...", "ships": []}` with HTTP 200 (add
   `-H "Authorization: Bearer <token>"` if you chose the token option).
2. Add a ship on the map. Within 5 seconds the response contains it with every
   field above, and `id` stays the same on later requests.
3. Change its speed. `positionAt` changes, and the response position matches
   where the website map draws the ship.
4. Delete it. It is gone from the next response.
5. Stop the database (or force an error). The endpoint returns 5xx, not an
   empty list.

## vASW side (already done, for reference)

- Feed URL: `https://modvirtual.net/api/map/ships` by default. Override it with
  `website_ships.url` in `config.json` or the `VASW_SHIP_FEED_URL` environment
  variable.
- Config block (all optional):

  ```json
  "website_ships": { "enabled": true, "url": "https://modvirtual.net/api/map/ships", "token": "", "interval_seconds": 5 }
  ```

- In multiplayer, only the host polls the website and shares ships with joined
  players. Joined players never call the endpoint.
- The menu's Traffic panel has a **Ship Source** toggle:
  - **WEBSITE (SERVER)**, the default, takes surface ships only from this feed.
    Local surface ships and civilian traffic are locked.
  - **LOCAL (OWN SHIPS)** ignores the website. Website ships are removed and
    players add their own.

  The choice is saved with the scenario. If the website is down, players switch
  to LOCAL themselves, so vASW never falls back on its own.
