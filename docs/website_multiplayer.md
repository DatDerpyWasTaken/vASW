# Multiplayer through the website: guide for the modvirtual.net agent

## What this does

Until now vASW players connected straight to each other over UDP. That only
works on one local network, or after the host sets up port forwarding.

Now vASW sends all its multiplayer traffic through modvirtual.net. Everyone
signs in with their own website token and joins a **room** (by default `MODV`).
The website passes every packet to everyone else in the same room. One player
in the room is the host. The host runs the game: submarines, HF orders, buoys,
torpedoes. Everyone else sees the host's game.

The website doesn't need to understand the packets. It only passes them on,
and makes sure each room has only one host.

## 1. Add `POST /api/mp/exchange`

Put it at `app/api/mp/exchange/route.ts`. Each vASW player calls it about twice
a second. Each call sends what that player has to say and fetches what
the others said since its last call.

```
POST /api/mp/exchange
Authorization: Bearer <the person's submarine token, or their ship feed token>
Content-Type: application/json
```

```json
{
  "room": "MODV",
  "id": "4f1c2a9e-...",
  "callsign": "ALPHA",
  "role": "HOST",
  "since": 1380,
  "packets": [ { "kind": "vASW-aircraft", "id": "4f1c2a9e-...", "lat": 50.1 } ]
}
```

| Field | Meaning |
|---|---|
| `room` | Room name: capitals, digits, `-` and `_`, up to 24 characters. |
| `id` | A random id for this run of vASW. It's new each time vASW starts. |
| `callsign` | The player's callsign, for messages. |
| `role` | `HOST`, `SERVER` (a dedicated host), `JOIN`, or `OFF`. |
| `since` | The `seq` from this player's last answer, or `null` on its first call. |
| `packets` | JSON objects to pass on. Don't change them. Often empty. |

Answer `200`:

```json
{
  "seq": 1384,
  "packets": [
    { "seq": 1381, "from": "9a0b...", "packet": { "kind": "vASW-state", "...": "..." } }
  ],
  "hostTaken": { "callsign": "CHARLIE" }
}
```

- `seq` is the room's message counter after storing this call's packets.
- `packets` holds every stored message in the room with a `seq` greater than
  `since`, oldest first, **leaving out the caller's own** (`from` equal to
  its `id`). When `since` is `null`, send no packets, only `seq`, so a new
  player doesn't get old messages.
- Only include `hostTaken` when it applies (see section 3).

## 2. Who may use it

- No token, or a wrong one: `401`. A token that's turned off: `403`. vASW then
  goes back to the local network for that session and tells the player.
- Any member with a submarine or ship token may join. If you want staff to
  choose, add a "may play multiplayer" tick box and answer `403` without it.
- Reject bodies over 1 MB with `413`, and single packets over 256 KB. The
  host's state packet is the big one: usually a few KB, about 1 KB per contact.
  Above 60 KB vASW splits it into a main packet and `vASW-state-part` packets.
  Pass those through like any other packet.
- Pass on every `kind`, including ones not named here. Multi-crew uses `vASW-crew`.
- Allow at least 4 calls a second per token. vASW makes about 2.
- **Don't put this page under the same Cloudflare rate limit as
  `/api/map/subs`.** A 20-player exercise is about 40 calls a second in total.
  If players' IPs get blocked here, the block also stops their ship and sub
  feeds.
- If you must slow a player down, answer `429` with `Retry-After` in seconds.
  vASW waits that long. After 3 refusals in a row it stops using the website for
  multiplayer that session and goes back to the local network.
- Don't log packet contents. They can include positions of players.

## 3. One host per room

Keep the room's host: its `id`, `callsign` and when it last called.

- When a call has `role` `HOST` or `SERVER`:
  - If the room has no host, or its host hasn't called for **10 seconds**,
    this caller becomes the host.
  - If it is the host, update its last call time.
  - If another host is still calling, **don't store** this caller's packets
    whose `kind` is `vASW-host`, `vASW-state` or `vASW-state-part`. Add
    `"hostTaken": {"callsign": "<the host's callsign>"}` to the answer. vASW
    then switches that player to JOIN and tells them who hosts. Store its other
    packets as normal.
- When the host stops calling, the next player to call as host takes over
  after 10 seconds.

## 4. Storing messages

Keep messages in memory: the site runs as one Node server behind Caddy, so a
`Map` of rooms in a module works. Use a database only if you run more than
one copy.

For each room keep:

- `seq`: a counter that only goes up.
- `messages`: `{ seq, from, packet, at }`. Drop messages older than **20
  seconds**, and keep at most 2000.
- `host`: as in section 3.
- When it was last used. Delete rooms nobody has called for 10 minutes.

Each call:

1. Check the token and the body.
2. Work out the host (section 3).
3. Store each packet as `{ seq: ++room.seq, from: id, packet, at: now }`.
4. Answer with `room.seq` and the messages after `since`, as in section 1.

## 5. Showing who is playing (optional)

A small "Multiplayer" box on the map page could list each room, its host and
the callsigns that called in the last 10 seconds. Don't show positions unless
staff are signed in.

## 6. Check it works

1. Without a token: `401`.
2. Two calls from different ids in room `TEST`: the second caller gets the
   first caller's packets, and not its own.
3. A first call with `since: null` gets no packets.
4. Two callers with `role: HOST`: the second answer has `hostTaken` with the
   first caller's callsign, and its `vASW-state` packets don't reach anyone.
5. The first host stops calling. After 10 seconds the second can host.
6. In vASW: one player hosts and one joins, on different networks with no port
   forwarding. The joiner sees the host's subs, and an HF order from the joiner
   turns the sub on both screens.

## vASW side (already done)

- `web_relay.py` makes the calls. All the old multiplayer packets go through it
  unchanged.
- The room is `MODV` unless the player sets `VASW_MP_ROOM`, or
  `"multiplayer": { "room": "..." }` in `config.json`.
- The address is `https://modvirtual.net/api/mp/exchange`. To use another, set
  `VASW_MP_RELAY_URL` or `"multiplayer": { "relay_url": "..." }`.
- vASW goes back to direct UDP when there's no token, the website answers 401,
  403 or 404, answers 429 three times in a row, or it can't reach the website
  for 20 seconds. So it's safe to
  release vASW before this page exists.
- Players can still choose the old way with `"multiplayer": { "transport": "direct" }`,
  or by giving a host address with `--server-host`.
- The token is only sent over https.
