# Submarine reports from vASW: guide for the modvirtual.net agent

## What this does

vASW runs each website submarine after staff place it. An HF order can send it
deeper, turn it or stop it, and a torpedo can make it dodge. Until now the
website couldn't see any of that.

Now the vASW host sends what each website submarine is really doing every 10
seconds. The website should use it to show the real depth, and the real
position once vASW has taken a sub off its website route.

Read `website_submarines.md` first. This adds to it.

## 1. Add `POST /api/map/subs/state`

Put it next to the submarine page, at `app/api/map/subs/state/route.ts`.

vASW sends:

```
POST /api/map/subs/state
Authorization: Bearer <the person's submarine token>
Content-Type: application/json
```

```json
{
  "sentAt": "2026-12-04T12:00:05.120Z",
  "submarines": [
    {
      "id": "a1b2c3",
      "inGame": true,
      "latitude": 50.12345,
      "longitude": -4.54321,
      "heading": 90.0,
      "speed": 6.0,
      "depth": 180.5,
      "orderedDepth": 300.0,
      "onWebsiteRoute": false,
      "evading": false,
      "radio": "diving"
    },
    { "id": "d4e5f6", "inGame": false }
  ]
}
```

| Field | Meaning |
|---|---|
| `sentAt` | When vASW measured it, already matched to the website's clock (from your `Date` header). UTC with a `Z`. |
| `id` | The submarine's id from `/api/map/subs`. |
| `inGame` | `false` if it was sunk or deleted in vASW. No other fields are sent then. |
| `latitude`, `longitude`, `heading`, `speed` | Where it really is, its course in degrees true and speed in knots. |
| `depth` | Its depth now, in metres. It changes slowly while it dives or comes up. |
| `orderedDepth` | The depth it was last ordered to, or `null` if no order changed it. |
| `onWebsiteRoute` | `true` while it follows the website's place and route. `false` after an HF order to change course or speed, stop or go somewhere, or if a player drives it. |
| `evading` | `true` while it dodges a torpedo. |
| `radio` | `idle`, `rising`, `transmitting`, `listening`, `receiving` or `diving`. |

Answer `204` (or `200`) when it's saved.

## 2. Only accept reports from trusted tokens

**This is important.** Anyone with a submarine token can read the page. If
everyone could also report, any member could move submarines on the website.

- Add a "may report" tick box for each person on the submarine admin page.
  Staff tick it only for people who host the game.
- A token without the tick gets `403`. vASW then stops trying until the token
  changes, and shows no message, so this is normal for most members.
- Without a token, or with a wrong one, answer `401`.
- Only accept reports for submarines that token can see.
- Ignore unknown ids. Ignore numbers out of range (latitude ±90, longitude
  ±180, heading 0–360, speed 0–60, depth 0–600). Reject bodies over 100 KB or
  with more than 200 submarines.
- Accept at most one report every 5 seconds per token. vASW sends one every 10.

If two hosts report the same submarine, keep the report with the newest
`sentAt`.

## 3. Store the latest report

Keep only the newest report for each submarine, with the time it arrived. Don't
change `latitude`, `longitude` or `positionAt` from a report. Those are still
the staff's starting place, and vASW counts from them.

A report is **fresh** if it arrived less than 60 seconds ago. Treat an older
one as missing: the host may have closed vASW.

## 4. Show it on the map

For each submarine with a fresh report:

1. **Depth:** show the reported `depth`. If `orderedDepth` is set and
   different, show it too, for example `180 m, ordered 300 m`.
2. **Position:**
   - `onWebsiteRoute: true`: keep using your own sum from
     `website_submarines.md`. It matches vASW.
   - `onWebsiteRoute: false`: draw it at the reported position. Between reports,
     move it on from there along `heading` at `speed`, counting from `sentAt`.
     Don't draw its website route as the way it's going, and mark it as
     "under vASW orders".
3. **`inGame: false`:** grey it out and mark it "sunk or removed in vASW".
4. **Arrival times:** if you show the time to reach each waypoint, use these
   rules too. Once a sub is off its website route, show "under vASW orders"
   instead of arrival times.

With no fresh report, show it exactly as before.

When staff place the submarine again (a new `positionAt`), vASW puts it back
on the website route and the next report says `onWebsiteRoute: true`.

## 5. Send the newest report back with the subs

So a new host carries on where the last one left off, add the newest report for
each sub to `GET /api/map/subs`, as `report`. Use exactly what vASW sent, plus
its `sentAt`:

```json
{
  "id": "a1b2c3",
  "latitude": 50.0,
  "longitude": -4.5,
  "positionAt": "2026-12-04T11:00:00.000Z",
  "report": {
    "sentAt": "2026-12-04T12:00:05.120Z",
    "inGame": true,
    "latitude": 50.12345,
    "longitude": -4.54321,
    "heading": 200.0,
    "speed": 10.0,
    "depth": 180.5,
    "orderedDepth": 300.0,
    "onWebsiteRoute": false
  }
}
```

- Send it even when it isn't fresh. vASW decides: it only uses a report sent
  after `positionAt` and less than 6 hours old.
- Leave `report` out if there is none.
- vASW then:
  - with `onWebsiteRoute: false`, puts the sub where it was reported, moved on
    along `heading` at `speed` (at most 30 minutes' worth), and keeps it on
    that course instead of the website route;
  - with `orderedDepth`, keeps diving or rising to it;
  - with `inGame: false`, doesn't bring the sub back.
- Placing the sub again on the website (a new `positionAt`) puts it back on its
  website route, as before.

Only the host or a single player reads the subs, so all players in one game
see the same thing.

## 6. Check it works

1. Without a token, the page returns 401. With a token that isn't ticked, 403.
2. With a ticked token, a report is saved and the depth shows on the map.
3. In vASW, send the submarine an HF order to go to 300 m. Within about 10
   seconds the website shows it ordered to 300 m, and the depth goes up as it
   dives.
4. Send an HF order to change course. The website shows it leaving its route.
5. Close vASW. After a minute the website shows the sub as before.
6. Place the sub again on the website. It goes back on its route in both.

## Formations (ships)

vASW doesn't know about formations. It moves each ship from its own position,
course, speed and `positionAt` in `/api/map/ships`. So:

- Work out each ship's place in the formation on the website, as an offset from
  the leader.
- Whenever the leader turns or changes speed, and at least once a minute, write
  each member's position, course and speed with a fresh `positionAt`. vASW then
  follows the formation with no changes.
- **Break off:** take the ship out of the group and save its live position,
  course and speed with `positionAt` = now, so it doesn't jump.
- Submarines in a formation need their own route: a copy of the leader's route
  moved over by their offset. A sub given an HF order leaves the formation in
  vASW, and its report then says `onWebsiteRoute: false`.

## vASW side (already done)

- Only the host or a single player sends reports, and only once the submarine
  page has answered. Players who join never send them.
- The address is the submarine page's address with `/state` on the end. To use
  another, set `VASW_SUB_REPORT_URL`, or `"website_subs": { "report_url": "..." }`
  in `config.json`.
- `404` makes vASW wait 5 minutes and try again, so it's safe to release vASW
  before the website is ready. Other errors make it wait 30 seconds.
- The token is only sent over https.
