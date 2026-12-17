# TurnPilot phone-car contract

This file is for the companion app developer. It describes what the phone sends to the car, what the car reports back, and the rules both sides follow. The JSON Schemas in `schemas/` (`route.v1.json`, `status.v1.json`, `phone.v1.json`) are the machine-readable half of the contract. The car's tests validate every fixture and every status document against them, and the app should test against the same files.

Three params carry everything:

| Param | Written by | Content |
|---|---|---|
| `TurnPilotRoute` | phone | One route or control document (see [Route document](#route-document)). See [The route param](#the-route-param) for when navd removes or rewrites it. |
| `TurnPilotNavStatus` | car (navd) | The status document (see [Status document](#status-document)). navd is its only writer: the car refuses BLE `params.set` and sunnylink `saveParams` for it, and reads are allowed. |
| `TurnPilotPhone` | phone | A hello, written on connect and with each route send (see [Phone presence](#phone-presence)). |

All three are JSON objects. The manager clears them when it starts, and none of them goes into the logs' `initData`. They survive ignition off.

## Transports

Every transport carries the same documents, unchanged.

| Situation | Phone to car | Car to phone |
|---|---|---|
| In the car, BLE (default) | `params.set {values: {TurnPilotRoute: <doc>, NavigationEnabled: true}}` | `params.get {keys: ["TurnPilotNavStatus"]}` at 1 Hz while a trip is active, plus `telemetry.subscribe {trip: {hz: 1}, driving: {hz: 1}}` for live pose and engagement |
| Comma online, BLE down | sunnylink `saveParams` | sunnylink `getParams` every 2 s |
| comma connect destination | athena `setNavDestination` | none: the car asks the phone for a route |
| Desk, replay, simulator | `Params().put` under `OPENPILOT_PREFIX` (`phone.py --link local`) | `Params().get` |
| Bench and first drives | `phone.py --link ssh` runs `Params().put` on the device | the same over ssh |

BLE rules that shape the documents:

- A JSON param accepts only an object or a list over BLE, so every document is an object.
- One BLE message carries at most 65,518 bytes of JSON. The car therefore caps every document at 60,000 bytes (see [Size](#size)).
- BLE has no `params.remove` and refuses `null`. Cancel is a document, not a removal.
- BLE hands the car a parsed object, and `Params` re-serializes it. The bytes the car stores differ from the bytes the phone sent, so nothing in this contract depends on exact bytes.

### The route param

The param holds one document, and the car reads it twice a second. Status, not the param, is the record of what the car holds.

- On arrival, cancel or expiry, navd removes the param only while it still holds a document navd has read: the route, the cancel, or a route waiting to replace it. A document the phone wrote since stays, and the car reads it next. A next leg sent just before the car parks therefore survives.
- After refusing or ignoring a document, navd writes back the document it keeps (its route, or a bare destination waiting for one), so a restarted navd loads that rather than the refused document. The bytes differ from the phone's (`Params` re-serializes), so compare content, never bytes.
- When the car keeps no route (none, or one it gave up on), navd removes a refused route or bare destination instead, so a restarted navd does not act on it. A refused document the car would never act on (a rejected format, version or provider) stays, and status reports it.
- A cancel followed at once by a new trip may land within one read, so the car sees only the trip. Set the trip's `parent` to the route status shows (see [Reroute handshake](#reroute-handshake), rule 5), and the car replaces the route either way.

Send `NavigationEnabled: true` in the same `params.set` as each route. If the car's navigation process is off, BLE still accepts the route and nothing reads it. When status shows no matching `route.id` within 5 s of a send, show a loud "Car did not take the route".

navd writes status on transitions, not every second. Between writes, compute live distances by projecting `trip.pose` onto your own copy of the route. Each status write carries `progress.s` (meters along the route) so the two stay in step.

## Route document

The car parses five shapes. Which of them it drives onroad depends on the provider (see [Provider rule](#provider-rule)).

### Size

Measure a document as the UTF-8 length of `json.dumps(doc, separators=(',', ':'), ensure_ascii=False)`: compact JSON, keys in the order you send them, no escaping of non-ASCII characters. Never measure stored bytes.

- Every document, a gz wrapper included, is at most 60,000 bytes. The car accepts a 60,000-byte document and rejects 60,001 bytes with cause `size`.
- A gz document decompresses to at most 1,000,000 bytes. The car rejects more with cause `size`.
- A document's lines decode to at most 20,000 points, and an osrm document's steps list at most 5,000 intersections in all. The car rejects more with cause `size`.

### Field limits

The car rejects a document with cause `format` when:

- a string is not valid Unicode (a JSON escape that decodes to a lone surrogate);
- an `id` or a `parent` (a route's or a bare destination's) is longer than 128 characters or not a string (onroad, while the car follows a route, a bare destination whose `parent` does not name the current route is refused with `notParent`);
- a destination name, road name or banner text is longer than 256 characters, or any other string the car keeps (`spoken`, `exit`, `maneuver`, `provider`, lane words) is longer than 1,024;
- a step lists more than 32 `lanes`, a banner part more than 32 components, or `lane_count` is over 32;
- a lane lists more than 16 indications, or a lane component more than 16 directions;
- the lines add up to more than 2,000 km;
- a coordinate, `meters` or `seconds` is not a finite JSON number, or a flag is not `true` or `false`;
- a `bannerInstructions` item has no numeric `distanceAlongGeometry` of 0 or more, or no `primary` object, or a `secondary` or `sub` that is neither an object nor null;
- a banner part's fields are not of the types stock navd reads;
- a number is too large for a float, or the nesting is deeper than the car's JSON reader goes.

Alert texts built from a document are cut to 512 characters.

### Shape 1: v0

This is today's `RouteCodec.encode` output, byte for byte:

```json
{"steps":[{"line":"o}oeF~cejVyA?yA?yA?yA?yA?yA?yA?yA?","turn":"Ahead","road":"First Ave","spoken":"Head north on First Ave","seconds":30},
          {"line":"_tpeF~cejV?qB?qB?qB?qB?oB?qB","turn":"Right","road":"Oak St","spoken":"Turn right onto Oak St","seconds":25},
          {"line":"_tpeFtndjVyA?yA?yA?yA?yA?","turn":"Left","road":"Second Ave"}],"seconds":65}
```

The third step has neither `spoken` nor `seconds`. `RouteCodec` writes one line with no spaces; the line breaks here are for reading.

- It has no `v` key. The car reads a missing `v` as 0.
- `RouteCodec` omits a step's `seconds` when it is 0 and `spoken` when it is null. The car reads a missing `seconds` as 0 and a missing `spoken` as null. The top-level `seconds` is always written.
- `line` is an encoded polyline at precision 5, as `decodeLine` reads it.
- `turn` is `Left`, `Right`, `Ahead` or `Arrive`. The app collapses Google's maneuver into this word by substring, so the car treats it only as a side hint and classifies the maneuver from geometry.
- The id is `v0-` plus the first 16 hex digits of SHA-1 over the UTF-8 of every step's `line` joined with `\n`. Compute it the same way to match status.
- The destination is the last vertex of the last line.
- The provider is `unknown`, because today's app builds v0 from Google Routes. The car parses a v0 document and refuses it onroad with cause `provider`.

### Shape 2: v1 envelope

Use this shape for routes built from OSM. Every field the car adds is optional, and `RouteCodec` ignores unknown keys, so an app that only reads `steps` keeps working.

```json
{"v":1,"id":"6f1c...","seq":7,"answers":12,"parent":"0b9e...","created_ms":1765900000000,
 "provider":"valhalla_osrm","precision":6,
 "origin":{"lat":32.7497,"lon":-117.1947,"heading":219},
 "destination":{"lat":32.8751,"lon":-117.2098,"name":"Office"},
 "route":{"seconds":814,"meters":16962,"steps":[
   {"line":"...","turn":"Right","road":"Main St","spoken":"Turn right onto Main St","seconds":40,
    "meters":410,"maneuver":"turn|right",
    "lanes":[{"ind":["left"],"valid":false},{"ind":["straight","right"],"valid":true}],
    "lane_count":2,
    "junction":{"branches":3,"openings":[{"m_before":22,"side":"right"}]},
    "oneway":true,"divided":false,"exit":"12B","manual":false}]}}
```

Envelope fields:

| Field | Meaning |
|---|---|
| `v` | Major version, `1`. |
| `id` | Route id. Send one: status, cancel and reroutes refer to it. A v1 document without an `id` gets `v1-` plus 16 hex digits of SHA-1 over its compact JSON as the car re-serialized it, which the phone cannot reproduce. |
| `seq` | Your own send counter. |
| `answers` | The status `request.seq` this route answers (see [Reroute handshake](#reroute-handshake)). |
| `parent` | The id of the route this one replaces. |
| `created_ms` | Phone wall clock. It orders documents and never feeds expiry. |
| `provider` | `valhalla_osrm`, `google_routes_v2`, `sim`, `fixture_osm`, `fixture_google` or `unknown` (the default). |
| `precision` | Polyline precision of every `line`: `5` (default) or `6`. |
| `origin` | `{lat, lon, heading}` where the route was computed. |
| `destination` | `{lat, lon, name}`. Without it, the destination is the last vertex. The name appears in "Resuming route to <name>". |

Step fields beyond v0's:

| Field | Meaning |
|---|---|
| `meters` | Step length. The decoded line must be within 5% or 5 m of it, whichever is larger. |
| `maneuver` | The provider's raw value: OSRM `type|modifier` (for example `off ramp|slight right`, `depart|`) or a Google `Maneuver` name. Do not collapse it. |
| `lanes` | Approach lanes at this step's maneuver, left to right, each `{ind: [indications], valid}`. |
| `lane_count` | Lanes on the approach: the Valhalla intersection `lanes` length, or the OSM `lanes` / `lanes:forward` tag. Defaults to the length of `lanes`. |
| `junction` | `{branches, openings: [{m_before, side}]}`: side roads before the junction, in meters before its vertex. |
| `oneway`, `divided`, `exit` | From OSM. `oneway` or `divided` alone does not allow a lane change away from the curb. |
| `manual` | `true` makes the car announce the maneuver and leave it to the driver. |
| `driving_side` | `right` (default) or `left`. It sets the curb side of each maneuver, and the car counts lanes from that edge. When it differs from the car's own setting, the car shows "Route drives on the <side>: lanes read from the <side>" once per route it drives, so again after a reroute. Always send it. |

Only OSM and Valhalla data can fill `lanes`, `lane_count`, `junction`, `oneway`, `divided` and `exit`. Google Routes has none of them.

### Shape 3: osrm passthrough

```json
{"v":1,"id":"6f1c...","provider":"valhalla_osrm","destination":{"lat":33.0779,"lon":-96.7501,"name":"Home"},
 "osrm":{"steps":[ ...Valhalla format=osrm routes[0].legs[0].steps, unchanged... ]}}
```

- Send `routes[0].legs[0].steps` exactly as Valhalla returns them. The car maps OSRM steps one to one, and step *i*'s maneuver is at its first point.
- `geometry` can be a GeoJSON `LineString` or an encoded polyline. An encoded polyline is read at the envelope's `precision`, which defaults to 6 for this shape (Valhalla's `polyline6`).
- Lanes come from each step's first intersection (the maneuver's own junction). Intersections inside a step belong to no maneuver.
- Missing `bannerInstructions` are synthesized from the next step's `maneuver{type, modifier}`.
- `voiceInstructions` are not used. Strip them to save space.

The 13 km Valhalla research route is 83,626 bytes of steps, and 79,836 bytes without `voiceInstructions`. Both are over the 60,000-byte cap, so osrm documents normally travel as shape 4.

### Shape 4: gz wrapper

```json
{"v":1,"gz":"H4sIAAAAAAAA..."}
```

`gz` is standard base64 of the gzip of a shape 1, 2, 3 or 5 document. The car rejects a gz inside a gz with cause `format`. The 12 km Valhalla test fixture (`tests/fixtures/osm/valhalla_plano.osrm.json`) is 71 KB unwrapped and under 12 KB wrapped.

### Shape 5: control documents

- Cancel: `{"v":1,"cancel":true,"id":"<route id>"}`. The car ends guidance for that route and removes the param. A document with `"cancel": true` is a cancel whatever else it carries.
- Bare destination: `{"v":1,"id":"d-1","destination":{"lat":32.87,"lon":-117.21,"name":"Office"}}` with no `route`, `osrm` or `gz`. The car shows "Route needed from phone" every 30 s and asks for a route with `request.kind = "route"` and its pose. Onroad, while the car follows a route, a bare destination replaces it only with `parent` set to the current id, as a route does (handshake rule 5). Otherwise the car rejects it with cause `notParent` and the route keeps running.
- comma connect's destination (athena `setNavDestination`, read from `NavDestination`) cannot carry a parent. Onroad, while the car follows a route, the car ignores it: the route keeps running, status shows `route.state = "rejected"` with `route.reason = "notParent"`, and the car plays `tpNavSkip` "New destination ignored: cancel the route first". Offroad, or with no route, the car asks the phone for a route to it. The car reads each value once, so a value it cannot use is rejected once, not twice a second.

### Rules for every route

- A step's maneuver happens at its first vertex. The phone's `steps` and the car's steps map one to one, so `progress.step` and `next.step` index your own `steps`.
- Each step's first point lies within 15 m of the previous step's last point.
- Each line decodes to at least 2 finite points with latitude in [-90, 90] and longitude in [-180, 180].
- When a step has no `seconds` (or 0), the car estimates its time at 13.4 m/s. When it has no `meters`, the car measures the decoded line.
- v0 and v1 routes carry no arrive step. The car adds the arrival at the last vertex. OSRM routes keep their own arrive step.

## How the car reads maneuvers

The car classifies each maneuver from the provider's label and the heading change across the vertex, measured from bearings 15-30 m on each side (shorter when the next junction is closer). Right turns are positive angles, left turns negative. The car reads the table from the top, and the first row that matches decides.

| Kind | When |
|---|---|
| `arrive` | The arrive step, or the arrival the car adds |
| `none` | The first step, or a depart |
| `manual` | U-turns, roundabouts, ferries, `manual: true`, more than 135 deg, or a junction with under 4 m of road on one side (the car cannot measure it) unless the provider labels it straight |
| `keep` | The provider says ramp or fork |
| `none` | Merge, straight, name change, or a v0 `Ahead` |
| `turn` | 45 deg or more |
| `keep` | 15-45 deg, and the provider names a side |
| `none` | Anything else, such as a bend under 15 deg |

A side with too little road for a bearing measures past a nearby name change or straight continue, where the road runs within 1.5 m of a straight line, so a plain turn just after a name change is not left to the driver.

The car announces a manual maneuver at 200 m ("U-turn ahead: you take it") and does not steer it. A U-turn, roundabout or ferry is named as such. Any other manual maneuver is a "Sharp turn" only when the car measured its corner past 135 deg; one it could not measure, or one marked `manual: true` and measured at 135 deg or less, is announced "Turn ahead: you take it". A turn, keep or manual maneuver that follows it within 30 m plus its turn-in distance is named in the same announcement ("U-turn ahead, then right turn: you take it", with ", then turn" or ", then sharp turn" by the same rule) and left to the driver too, and so on down the run. "Navigation resumed" plays once the car is 30 m past the last of them. It sets turn speed from the corner geometry and its own steering limits.

With no trusted GPS fix and the car not placed on the route, the car plays "Waiting for GPS" ("Turns resume with a fix") once per loss, when the next maneuver is within lane-request range or the car has never been placed.

`navInstruction` follows stock navd, whose banner on step *i* describes the maneuver at the end of step *i*. The car therefore shows step *i+1*'s maneuver while you drive step *i*.

## Rejections

Every rejection is loud: status shows `route.state = "rejected"` with `route.reason` set to the cause, the car plays `tpNavSkip` "Route rejected: <cause>", and the previous valid route keeps running. A document the car parsed and then refused (for example `notParent` or `abandoned`) is named in `route.id` by its own `id`, a gz document's inner one included. A document the parser itself refuses is named by its top-level `id` only when the parser would take that id (1-128 characters of valid Unicode). Otherwise `route.id` is null: a 50,000-character id, a lone surrogate, a document JSON cannot read (nesting too deep included), or a gz wrapper with no top-level `id`.

| Cause | Meaning | What to do |
|---|---|---|
| `version` | `v` is not 0 or 1. The alert reads "Route format too new: update TurnPilot". | Send a version within `status.proto`. |
| `size` | Over 60,000 bytes, a gz over 1,000,000 bytes decompressed, lines that decode to more than 20,000 points, or OSRM steps that list more than 5,000 intersections. | Wrap in gz, or strip `voiceInstructions`. The point and intersection limits count the decoded route, so gz does not lift them. |
| `format` | Not JSON, not an object, a field of the wrong type, a value over a limit in [Field limits](#field-limits), bad base64 or gzip, or a gz inside a gz. `route.reason` carries only the cause, and the car logs the detail, cut to 200 characters. | Fix the document. Validate against `route.v1.json`. |
| `polyline` | A line does not decode to 2 finite, in-range points, or a step's line is more than 5% (and 5 m) off its `meters`. | Check `precision`. |
| `gap` | A step starts more than 15 m from the previous step's end. | Send the steps of one leg, in order. |
| `empty` | No steps, a route shorter than 1 m, or a v1 document with no route, osrm, cancel or destination. | Send at least one step with a line of 2 or more distinct points. |
| `farFromCar` | Onroad, the car is more than max(50 m, 10 s x speed) from the route. | Route from the car's pose. |
| `startsBehind` | Onroad, at 3 m/s or more, the route runs more than 90 deg off the car's heading where the car joins it. | Pass the car's heading to the router. |
| `stale` | A reroute answer whose `answers` is not the open `request.seq`. | Answer the current request. |
| `abandoned` | An id the car gave up on (skip, off route, wrong direction, missed turn). | Send a new id. |
| `provider` | The provider is not allowed to drive. The alert reads "Route source not allowed for driving: send an OSM route". | See [Provider rule](#provider-rule). |
| `notParent` | Onroad, a replacement route or bare destination that answers no request and whose `parent` is not the current id. | Set `parent` to the current route id. |

A route the car took without its pose is checked against the first fix of 50 m accuracy or better onroad: a route stored offroad and resumed at the next drive, or one sent around the onroad transition. If that check fails with `farFromCar` or `startsBehind`, the car plays "Route rejected: <cause>", gives the route up as `abandoned`, and asks for a reroute (`request.kind = "reroute"`, `request.reason` the cause) from its pose. No "Resuming route" plays, and the reroute counts toward handshake rule 6.

The car accepts a route whose start is behind it: progress starts at the car's projection, so a late reroute or a restart mid-drive still loads.

## Provider rule

The car executes only routes it is allowed to drive. `status.exec_providers` lists them, so read status before you send.

- By default the car drives `valhalla_osrm`, `fixture_osm` and `sim` routes only.
- It parses and validates `google_routes_v2`, `fixture_google` and `unknown` routes (every v0 document) but does not drive them. Offroad, status shows `route.state = "held"`, `route.reason = "provider"` and `route.executable = false`. At the onroad transition, or at once if the route arrives onroad, the car rejects it with cause `provider`. Offroad, while the car holds a route it drives, it rejects such a route with cause `provider` too, and the stored route resumes at the next drive.
- One constant controls this: `ALLOW_GOOGLE_ROUTES` in `nav/providers.py`, `False` by default. It stays `False` until Kellen decides otherwise.

Today's app output is v0 built from Google Routes, so the car refuses it onroad. To drive, the app sends a v1 envelope (shape 2) or an osrm passthrough (shape 3) with `provider: "valhalla_osrm"`, routed on OSM data. Until the app routes on the phone, `phone.py` routes with Valhalla on a laptop.

The Google Maps Platform terms restrict use in a device embedded in a vehicle, use with a non-Google map, high-risk activities and caching route coordinates beyond 30 days. A comma driving a Google route runs into all four, and the comma draws routes on an OSM basemap and uploads logs. That is the reason for the default.

If the gate is ever opened, the car withholds Google geometry from the map (no `navRoute`), leaves banner text empty, keeps the route out of its logs and uses no road names in alerts.

## Destinations, previews and geocoding

These rules apply to every trip that can be sent to the car.

- Search car-bound destinations with an OSM geocoder. Sending Google Places coordinates to a non-Google router is itself a terms question.
- Use Photon (or a self-hosted geocoder) for typeahead.
- Call public Nominatim only on an explicit submit, at most 1 request per second, with an identifying app User-Agent, a local result cache and visible "© OpenStreetMap contributors" attribution. Its usage policy forbids client-side autocomplete.
- Any preview of a car-bound trip draws the exact geometry of the document sent to the car, never a separately computed Google route. The driver sees the route the car turns along.
- Show ODbL attribution ("© OpenStreetMap contributors") wherever OSM routes or maps appear.

## iOS

Android comes first. On iOS, car trips are display-only:

- An iOS app writes no `TurnPilotRoute` and no destination until a lawyer has read Apple DPLA 3.3.3(F)(i), which bars location-using iOS apps designed or marketed for automatic or autonomous vehicle control.
- If the iOS app shows real-time route guidance, its EULA carries the notice DPLA 3.3.3(F)(iii) requires.

## Status document

navd writes `TurnPilotNavStatus` on every state, phase, lane-stage, request, phone or alert transition, and every 60 s while following. That is a few writes per minute.

```json
{"v":1,"proto":{"min":0,"max":1},"caps":["v0","gz","osrm","cancel","bare_destination","lanes","keep"],
 "exec_providers":["valhalla_osrm","fixture_osm","sim"],
 "boot":"navd-start-id","seq":431,"ts_ms":0,"last_active_mono":0,"onroad":true,
 "route":{"id":"6f1c...","state":"rerouting","reason":"skippedTurn","provider":"valhalla_osrm","answers":12,
          "received_mono":0,"executable":true},
 "progress":{"step":4,"s":2140.5,"m_to_next":212,"m_left":8120,"s_left":610,"gps":"ok"},
 "next":{"step":5,"turn":"Left","kind":"turn","side":"left","angle":-88,"road":"Elm St",
         "phase":"armed","v_turn":2.7,"manual":false},
 "lane":{"need":"left","why":"lanes","stage":"Waiting","by":"nav"},
 "car":{"pilot":"Engaged","blinker":null,"blindSpot":null,"laneTimer":0},
 "request":{"seq":12,"kind":"reroute","reason":"skippedTurn","since_ms":0,
            "pose":{"lat":0,"lon":0,"bearing":92,"speed":11.2,"acc":3.1},
            "avoid":{"step":5,"lat":0,"lon":0,"kind":"turn","side":"left"}},
 "phone":{"state":"ok","link":"ble"},
 "alert":{"event":"tpNavSkip","text":"Turn skipped: too fast"},
 "abandoned":["0b9e..."],"request_seq":12}
```

- `v`, `proto`, `caps`, `exec_providers`, `boot`, `seq`, `ts_ms`, `onroad` and `route` are always present. The other sections can be missing or null.
- `caps` lists the shapes the car parses. `exec_providers` lists the providers it drives.
- `route.state` is `idle` (no route, `id` null), `pending`, `held`, `active`, `rerouting`, `replace_pending`, `suspended`, `arrived`, `ended` or `rejected`.
- `route.received_mono` and `last_active_mono` are readings of the device's monotonic clock.
- `progress.gps` is `ok`, `deadReckoning` or `lost`.
- `next.phase` is `pending`, `prepare`, `armed`, `committed`, `executing`, `done`, `skipped`, `missed` or `manual`.
- `boot` changes when navd restarts. `seq` counts writes within one `boot`.
- `route.id` is a string of 1-128 characters, or null. For a refused document, see [Rejections](#rejections).
- `alert` is the latest route alert, such as "Route accepted", "Rerouting" or a rejection, or the car's latest turn skip or handback (`tpNavSkip`, such as "Turn skipped: too fast" or "Turn missed"; `tpNavHandback`, such as "Turn ahead: you take it"), written on the tick it is first raised. It carries the event and the first line of text only. On a tick with both, the turn skip or handback stands over the car's "Rerouting", so `route.state`, `route.reason` and `request` carry the reroute and `alert` carries its cause, as in the example above. A skip or handback the car raises about the route itself on that tick (such as "Navigation ended: repeated reroutes") stands instead. A skip or handback of a route the car replaced on that same tick is not written. Turn prompts, TAKE CONTROL alerts, notices and the "Turn speed control lost" handback are not written.
- `abandoned` lists up to 8 route ids the car gave up on, oldest first, each 1-128 characters. A restarted navd reads it back and keeps refusing them.
- `request_seq` is the last `request.seq` the car issued, open or not: an integer of 0 or more, 0 before the first request. A restarted navd continues the numbering, so a seq never repeats within a boot. `status.v1.json` states both fields.
- With no turn timing profile on the car, a route is accepted and shown but not executed, and the driver takes the turns. `route.state` stays `active`. Once per route and drive, when the car starts following it onroad, `alert` reads `{"event":"tpNavHandback","text":"Turn timing profile unreadable: you take the turns"}`. `alert` keeps only the latest alert written there, so a later one ("Rerouting", "Phone disconnected") replaces it.
- The write on the tick a waiting replacement (`replace_pending`) takes over carries `progress` and `next` as null: navd has not yet tracked the new route. The next write carries them.

Mapping to the app (`Car.kt`, `RoutePlan.kt`):

| App field | Status field |
|---|---|
| `Guidance.step`, `nextMeters`, `remaining`, `secondsLeft` | `progress.step`, `m_to_next`, `m_left`, `s_left`, recomputed from pose between writes |
| `Guidance.turn` | `next.turn` (the app's `Turn` names) |
| `CarLive.lane` | `lane.stage`: `Off`, `Waiting` or `Changing` (the app's `LaneStage`). `Waiting` means the car asked for a lane and waits for the driver's stalk. |
| `CarLive.blinker`, `blindSpot`, `laneTimer` | `car`, written on every change while a lane need is active (the BLE `driving` topic has no blinker field) |

Drive lane prompts from `lane.need` and `lane.stage`, not from the app's `changesLanes` rule. Nav lane changes run at any speed, and the car moves only after the driver signals, which matches the app's own premise.

## Phone presence

Write `TurnPilotPhone` on connect and with each route send:

```json
{"v":1,"app":"commacompanion","ver":"0.4.0","link":"ble","seq":7,"ts_ms":0}
```

`link` is `ble`, `sunnylink`, `ssh` or `local`. There is no heartbeat: each BLE `params.set` is a blocking flash write on the device. On BLE the car reads presence from `SunnylinkLocalBluetoothStatus.connected`: 0 is lost, 1 or more is present. On other links the 15 s reroute timeout is the only detector. navd logs `ver` and `link` on each acceptance.

## Versioning

- `v` is the major version. The car advertises the range it reads in `status.proto` and its features in `caps`. Read status before the first send.
- Added fields never bump `v`. Both sides ignore unknown fields, and no schema sets `additionalProperties: false`.
- Removing a field or changing its meaning bumps `v`.
- The car rejects a document outside its range with cause `version`.

## Reroute handshake

1. The car asks. It increments `request.seq` and fills `request.pose` and `request.avoid` when the car is off route (more than 30 m to the side for 3 s, or no progress over 60 m of travel), after a skipped or missed maneuver, when the start-heading check fails (over the first 50 m above 3 m/s, more than 60 deg off the route), or when the driver took a manual maneuver another way.
2. The phone answers from `request.pose` with the heading set (Valhalla `heading` and `heading_tolerance`), avoids `request.avoid` (Valhalla `exclude_locations`), and sends a route with `answers` set to `request.seq` and `parent` set to the old id. Without the avoid point, a router returns the same turn or a U-turn back to it.
3. The car accepts only when `answers` equals the open `request.seq` and the route passes the near-the-car check. Otherwise it rejects with cause `stale`.
4. After 15 s with no answer, the car plays `tpNavHandback` "No new route". openpilot stays engaged. The request stays open, and a late answer resumes guidance with "Navigation resumed".
5. Onroad, the car accepts a replacement that answers no open request only when its `parent` equals the current id. Otherwise the cause is `notParent`. This stops a stale queued sunnylink write from replacing the route. If a maneuver is committed, the replacement waits (`route.state = "replace_pending"`) until that maneuver finishes. When an accepted replacement changes the next maneuver, the car plays a chimed "New route: <next maneuver>". With no current route, the car accepts any valid executable document.
6. Three consecutive skips or reroutes within 2 km end navigation with "Repeated reroutes".

After a skip, off route, wrong direction or missed turn, the car records the route id and never reloads it, across a navd restart too. Only a new id resumes guidance.

## Disconnects and restarts

| Event | Car behaviour |
|---|---|
| Phone lost, car on route | Keeps driving the stored route. Shows "Phone disconnected: route continues, no reroutes" without a chime. |
| Phone lost, reroute needed | After 15 s plays "Navigation ended: phone not connected" and keeps the route as `suspended`. |
| Phone reconnects | Read status first. The same `route.id` resumes display, answer an open `request`, and resend a missing route if the trip is active. |
| Manager restart | The manager clears `TurnPilotRoute`. Status shows `route.id = null` onroad. Resend the route. |
| Ignition off, then a new drive | The route survives. At the onroad transition the car plays "Resuming route to <name>" ("Resuming route to destination" without a name), unless the route starts far from the car: then the near-car check rejects it and the car asks for a reroute (see [Rejections](#rejections)). Send a cancel to end it. |
| navd restarts within a boot (navigation switched off and on) | `status.boot` changes. The car reads its last status back: receipt and activity times, the `abandoned` ids, and an open reroute request, which reopens with the same `seq` and `since_ms`. Answer a request once per (`seq`, `since_ms`), not per `boot`: an answer already sent is still taken. The route the car gave up on waits for the answer and is not driven. Status keeps its id (even before the car reads the route param back), rule 5 still names it as the parent, and a cancel of that id ends it. A status the car cannot read is ignored. |
| navd dies | openpilot stays engaged and plays "Navigation stopped: navd not responding". Navigation stays off for that drive. A navd message with a value this build cannot read counts as navd stopped and plays "Navigation stopped: navd message unreadable". |
| Bare destination | State `pending`, `request.kind = "route"`. "Route needed from phone" every 30 s until answered. |

## Expiry

A route expires 30 minutes after the later of its receipt and its last active moment, both on the device's monotonic clock. `created_ms` never feeds expiry, so a skewed phone or device clock cannot expire a route early or keep it too long. On expiry the car removes the param, unless the phone has written a new document since (see [The route param](#the-route-param)), and shows "Previous route expired".

## Arrival

Within 40 m of the destination the car plays "Arriving: take over to park" and ends navigation. openpilot stays engaged. The car removes `TurnPilotRoute` once it is 25 m past the destination, or when it parks after arriving, unless the phone has written a new document since: the car reads that one next.
