# Website submarines: guide for the modvirtual.net agent

## What this does

Staff place submarines on the website. vASW loads **all** of them for any member
with a token, because everyone needs the same submarines to hunt. But only the
people staff choose are **told** about a submarine.

**Keep submarines out of `/api/map/ships` and every other public page.** Anyone
can open those, so players could look up where the submarines are.

## 1. Let staff choose people

Every submarine has two lists of members:

| List | What those people can do |
|---|---|
| **Managers** | See it on the website and in vASW, move it, change it, delete it |
| **Viewers** | See it on the website and in vASW, but not change it |
| **Everyone else** | Nothing on the website. In vASW it is there, but hidden until sonar finds it |

- Staff pick people from the member list, by searching for a name or callsign.
- The person who makes a submarine is a manager automatically.
- Site admins can always see and manage all of them.
- Everyone else must not see it anywhere **on the website**: not on the map, in
  search, in the page's code or in any data the pages load.
- **Check access on the server for every request.** Hiding it on the page is
  not enough.
- Removing someone must work straight away.
- Keep a log of who was added or removed, when, and by whom.

A "copy the same people to all submarines in this exercise" button would save
staff time.

## 2. Give each person their own token

A token is a long random secret, like a password for a program.

- Every active member can make one on their profile page.
- Show it once. Save only a hash of it, never the token itself.
- Let the member replace it, and let staff cancel it.
- A suspended member's token must stop working.

## 3. Store the submarines

| Field | Type | Notes |
|---|---|---|
| `id` | text | Never changes |
| `name` | text, up to 32 characters | Also used in HF messages |
| `latitude`, `longitude` | number | Degrees |
| `heading` | number | 0 to 359, degrees true |
| `speed` | number | 0 to 40 knots |
| `depth` | number | 0 to 600 metres |
| `class` | text | One of the names below |
| `team` | text | `BLUFOR`, `REDFOR` or `Neutral` |
| `positionAt` | timestamp | When it was at that latitude and longitude |
| `managers`, `viewers` | lists of member ids | Never sent to vASW |

Classes: `Kilo`, `Akula`, `Delta`, `Borei`, `Yasen`, `Astute`, `Vanguard`,
`Trafalgar`. vASW treats anything else as `Akula`.

## 4. Publish `GET /api/map/subs`

vASW sends `Authorization: Bearer <token>`. Find the member who owns the token,
then return **every submarine**. Set `viewer` for that member:

- `true` if they are a viewer, a manager or a site admin.
- `false` for everyone else.

Send a real `true` or `false`, not text. vASW treats anything else as `false`.

```json
{
  "updatedAt": "2026-12-02T21:00:00.000Z",
  "submarines": [
    {
      "id": "5f1c2d4e",
      "name": "RED ONE",
      "latitude": 49.9,
      "longitude": -5.2,
      "heading": 45,
      "speed": 5,
      "depth": 120,
      "class": "Kilo",
      "team": "REDFOR",
      "viewer": false,
      "positionAt": "2026-12-02T20:15:00.000Z"
    }
  ]
}
```

- **No token, or a wrong one:** return 401.
- **A real token, but there are no submarines at all:** return 200 with an empty
  list.
- **Something broke:** return 5xx, never an empty list. An empty list tells
  vASW to remove every submarine.
- Always return the full list. A missing submarine is removed from vASW.
- Send `Cache-Control: no-store`.
- Limit how often wrong tokens can be tried.
- Never put a token in a web address or in a log.

## 5. How movement works

**The website must show the submarine moving.** The website and vASW both work
out its position with the same sum, so they always show the same place. vASW
also reports what each sub is really doing, such as depth changes and HF
orders. See `website_sub_reports.md`.

### What is stored

- `latitude`, `longitude` and `positionAt` are the **starting place and time**.
- Keep sending that starting place in `/api/map/subs`. Don't send the live
  position there, or vASW will count the movement twice.
- Don't update these on a timer.
- `positionAt` must be UTC with a `Z` on the end.

### Work out where it is now

Use the website **server's** clock, not the viewer's computer. Send the
server's time to the map page so it can correct its own clock. Redraw the
marker every second. The server must also send a correct `Date` header, as vASW
uses it to match clocks.

1. `distance = speed x (now - positionAt in hours)`, in nautical miles. Use 0 if
   `positionAt` is in the future.
2. **No route:** go that distance from the start along `heading`.
3. **With a route:** go from the start to the first point, then to each point in
   order, at `speed`. There is no slowing down or curving at corners.
4. **`routeLoop: false`:** stop at the last point.
5. **`routeLoop: true`, two or more points:** after the last point, go back to
   the **first route point** (not the start) and repeat.

Every leg is a great circle. Use an Earth radius of **3440.065 NM**.

```js
const R = 3440.065, rad = Math.PI / 180;

function dist(a, b) {
  const p = a.latitude * rad, q = b.latitude * rad;
  const dp = q - p, dl = (b.longitude - a.longitude) * rad;
  const h = Math.sin(dp / 2) ** 2 + Math.cos(p) * Math.cos(q) * Math.sin(dl / 2) ** 2;
  return 2 * R * Math.atan2(Math.sqrt(h), Math.sqrt(1 - h));
}
function bearing(a, b) {
  const p = a.latitude * rad, q = b.latitude * rad, dl = (b.longitude - a.longitude) * rad;
  return Math.atan2(Math.sin(dl) * Math.cos(q),
    Math.cos(p) * Math.sin(q) - Math.sin(p) * Math.cos(q) * Math.cos(dl));
}
function travel(a, brg, nm) {
  const p = a.latitude * rad, d = nm / R;
  const q = Math.asin(Math.sin(p) * Math.cos(d) + Math.cos(p) * Math.sin(d) * Math.cos(brg));
  const l = a.longitude * rad + Math.atan2(Math.sin(brg) * Math.sin(d) * Math.cos(p),
    Math.cos(d) - Math.sin(p) * Math.sin(q));
  return { latitude: q / rad, longitude: ((l / rad + 540) % 360) - 180 };
}

// sub: the stored submarine. now: server time in milliseconds.
function livePosition(sub, now) {
  const start = { latitude: sub.latitude, longitude: sub.longitude };
  const route = sub.route || [];
  let left = sub.speed * Math.max(0, now - Date.parse(sub.positionAt)) / 3600000;
  if (!(sub.speed > 0)) return start;
  if (!route.length) return travel(start, sub.heading * rad, left);

  const first = dist(start, route[0]);
  if (left < first) return travel(start, bearing(start, route[0]), left);
  left -= first;

  const points = route.slice();
  if (sub.routeLoop && route.length > 1) {
    points.push(route[0]);
    let lap = 0;
    for (let i = 1; i < points.length; i++) lap += dist(points[i - 1], points[i]);
    if (lap > 0) left %= lap;
  }
  for (let i = 1; i < points.length; i++) {
    const leg = dist(points[i - 1], points[i]);
    if (left < leg) return travel(points[i - 1], bearing(points[i - 1], points[i]), left);
    left -= leg;
  }
  return points[points.length - 1];
}
```

### When staff change something

| Staff action | What to save |
|---|---|
| Drag it to a new place | New place, and `positionAt` = now |
| Change speed, heading or the route | Place = its **live** position, and `positionAt` = now |
| Change the route | Also remove the points it has already passed |
| Change depth, name, team, class or people | Leave the place and `positionAt` alone |

A depth change is only picked up the next time `positionAt` changes.

Work out the live position with the **old** values first, then save everything
together. Otherwise the submarine will jump.

For a looping route, reorder the points so the next one is first. Don't remove
the passed points.

### Routes

Each submarine can have a route. Only its managers can change it, and only its
managers and viewers can see it.

```json
"route": [
  { "latitude": 50.0, "longitude": -4.9 },
  { "latitude": 50.05, "longitude": -4.9 }
],
"routeLoop": false
```

- Let staff click points on the map, drag them, reorder them and delete them.
- Use up to 200 points. vASW ignores any after that.
- For no route, send an empty list. The submarine goes straight along its
  heading, so use speed 0 to keep it still.

### When vASW leaves the line

- It leaves to dodge a torpedo, then sails back to the website's position.
- It leaves for good if it gets an HF order to change course, change speed, stop
  or go somewhere, or if a player drives it. Staff bring it back by placing it
  again on the website.
- If it is sunk or deleted in vASW, it stays gone until staff place it again or
  vASW restarts.

vASW reports all of these. See `website_sub_reports.md`.

## 6. Check it works

1. Without a token, the page returns 401.
2. Make a submarine with one viewer. That person's token returns it with
   `"viewer": true`. Another member's token returns it with `"viewer": false`.
3. Signed out, search the map page's data for the submarine's name. It must not
   be there.
4. Remove the viewer. Their token returns `"viewer": false` straight away.
5. Rename it. `positionAt` stays the same.
6. Move it. `positionAt` changes.
7. Give it a route. The marker moves along it, and reloading the page doesn't
   send it back to the start.
8. Change its speed halfway. It carries on from where it is, without a jump.
9. Compare it with vASW. Both show the same place.

## vASW side (already done)

- Set the token as `VASW_SUB_TOKEN` on the computer running the game. Or use
  `"website_subs": { "token": "..." }` in `config.json`, but then anyone who
  gets that file has the token.
- Ship Source must be WEBSITE. In multiplayer only the host needs a token.
- Once it has connected, submarines come only from the website. Local ones are
  hidden until Ship Source is LOCAL.
- Viewers always see their submarines in vASW, with the name and class.
- For everyone else vASW says nothing. The submarine is hidden until sonar finds
  it, and even then vASW shows no name, class or team.
- In multiplayer the host's computer decides. Players who join are never told,
  even if they are viewers.
- **This hides submarines in the game, not from a determined cheat.** vASW must
  know where every submarine is, so a member who opened this page with their own
  token could read it. Cancel a token if you suspect that.
