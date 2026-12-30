# Submarine HF messages: guide for the modvirtual.net agent

## What this does

Submarines in vASW come up to periscope depth on a timer and send an encrypted
message on HF. Aircraft in range pick it up and can read it with the cypher key.

The website controls the timer, the frequencies, the message text and the keys.
**vASW does the encrypting.** The website only stores settings and serves them
as JSON.

## 1. Store the settings

Keep one settings record, plus an optional record for each submarine.

| Field | Type | Allowed | Default | Meaning |
|---|---|---|---|---|
| `enabled` | true/false | | `true` | Turns all messages on or off |
| `intervalMinutes` | number | 1 to 1440 | 30 | Time between messages from each sub |
| `frequencyKhz` | list of numbers | 3000 to 30000 | 6390, 8520, 12840 | One is picked at random per message |
| `periscopeDepthM` | number | 5 to 40 | 18 | Depth the sub comes up to, in metres |
| `transmitSeconds` | number | 5 to 600 | 45 | How long the signal lasts. The first quarter (8 seconds at most) is a steady tone so players can tune in |
| `rangeNm` | number | 10 to 12000 | 1500 | How far away aircraft can hear it |
| `key` | text | letters and numbers | `TRAINING` | Cypher key. Case and spaces are ignored |
| `messages` | list | up to 1500 characters each | the example below | One is picked at random per message |
| `submarines` | object | | empty | Different settings for one sub, by name |

vASW ignores any missing or invalid field and uses the default. Numbers outside
the allowed range are moved to the nearest limit.

## 2. Publish `GET /api/map/hf`

Put it next to the ship feed, at `app/api/map/hf/route.ts`.

```json
{
  "updatedAt": "2026-12-02T16:20:00.000Z",
  "enabled": true,
  "intervalMinutes": 30,
  "frequencyKhz": [6390, 8520, 12840],
  "periscopeDepthM": 18,
  "transmitSeconds": 45,
  "rangeNm": 1500,
  "key": "NEPTUNE7",
  "messages": [
    { "id": "m1", "text": "VZCZCSUB{SERIAL}\n(FIGS)JJJJJSSSSS(LTRS)RR RNCOMCEN\nDE RNSUBC {NR} {FILED}\nZNR UUUUU\nR {DTG}\nFM {SUB}\nTO RNCOMCEN\nBT\nROUTINE\nON PATROL.\nALL SYSTEMS NORMAL.\nNEXT REPORT AS SCHEDULED.\nBT\nNNNN" }
  ],
  "submarines": {
    "RED ONE": { "intervalMinutes": 10, "frequencyKhz": [4500], "key": "BARENTS" },
    "RED TWO": { "enabled": false }
  }
}
```

- A name under `submarines` must match the contact's name in vASW. Capitals do
  not matter. It can use any field except `submarines`.
- vASW asks for this every 15 seconds. If the website is down, vASW keeps the
  last settings it got.
- Return an error (HTTP 5xx) if the settings can't be read. Don't return `{}`,
  because that means "use the defaults".
- Send `Cache-Control: no-store`.

## 3. Protect it with a token

**This page must not be public.** It holds the keys and the message text, so
anyone who opened it could read every message without decrypting anything.

- Require the header `Authorization: Bearer <token>`.
- **Accept the same member tokens as `/api/map/subs`** (they start with `vsub_`),
  so one token works for both. Check them the same way: compare the hash, and
  refuse cancelled tokens and suspended members.
- **Only accept the tokens of staff or game hosts here.** Return 403 for other
  members. Otherwise every member with a token could read the keys and messages.
- `VASW_HF_TOKEN` in the server's `.env` is no longer needed. It can keep working.
- Return 401 if the token is missing or wrong.
- Never put the token in the web address.
- People who only join a game need no token, because the host sends them the
  encrypted messages.

Give players the cypher key another way, such as a briefing page for signed-in
members.

## 4. Build the admin page

Staff only. Reuse the site's existing staff role check.

- **On/off switch** for all messages.
- **Minutes between messages**, as a number box.
- **Frequencies** in kHz, with add and remove.
- **Periscope depth, time on the air and range**, as number boxes.
- **Cypher key**, with a button that makes a random one.
- **Message editor:** a large fixed-width text box for each message, with add
  and remove, a character count and a preview with the blanks filled in.
- **Per-submarine settings:** pick a name, then change only what is different.
- Reject values outside the limits in the table.

### Blanks that vASW fills in

| Blank | Becomes | Example |
|---|---|---|
| `{SUB}` | The submarine's name | `HMS EXAMPLE` |
| `{SERIAL}` | A three-digit serial | `142` |
| `{NR}` | The message number | `042` |
| `{DTG}` | Date and time sent | `021620Z DEC 2026` |
| `{FILED}` | Five minutes before that | `021615Z DEC 2026` |
| `{TIME}` | Time sent | `1620Z` |
| `{TIME+120}` | That many minutes later | `1820Z` |

Text is sent in capitals. Use plain English characters only, because anything
else becomes `?`.

## 5. Check it works

1. Without the token, the page returns 401.
2. With the token, it returns the JSON above and a 200.
3. Set `intervalMinutes` to 1 and `transmitSeconds` to 5. A sub should come up
   and send within a few minutes.
4. Change the key. The next message should only decrypt with the new key.
5. Set `enabled` to `false`. Subs should go back down and stop sending.

## vASW side (already done)

- Web address: `https://modvirtual.net/api/map/hf`. Change it with `VASW_HF_URL`
  or `hf.url` in `config.json`.
- Without the website, vASW uses the defaults. The same fields can go in an
  `hf` block in `config.json`. Website settings win over that block.
- To ignore the website: `"hf": { "useWebsite": false }`.
- The cypher is made up for the game. Never use it for real secrets.
