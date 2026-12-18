# TurnPilot phone-car contract

This file is for the companion app developer. It describes what the phone sends to the car, what the car reports back, and the rules both sides follow. The JSON Schemas in `schemas/` (`route.v1.json`, `status.v1.json`, `phone.v1.json`) are the machine-readable half of the contract. The car's tests validate every fixture and every status document against them, and the app should test against the same files.

Two more files belong with this one:

- [`docs/turnpilot/BLE_PHONE.md`](../../../docs/turnpilot/BLE_PHONE.md) specifies the Bluetooth link underneath these documents: pairing, framing, encryption, JSON-RPC and telemetry. Its golden vectors are in `openpilot/tools/turnpilot/tests/fixtures/ble/`, and `openpilot/tools/turnpilot/tests/test_ble_golden.py` checks them against the car's own session code.
- `tests/fixtures/status/` (next to this file) holds 62 status documents written by the car's own navd on a simulated drive, one per situation the app must handle, each named in its [`README.md`](tests/fixtures/status/README.md). Every one validates against `status.v1.json`, and `tests/test_golden_status.py` regenerates them byte for byte, so they change only when the car's behaviour does. Test the app's status reader against them.

Three params carry everything:

| Param | Written by | Content |
|---|---|---|
| `TurnPilotRoute` | phone | One route or control document (see [Route document](#route-document)). See [The route param](#the-route-param) for when navd removes or rewrites it. |
| `TurnPilotNavStatus` | car (navd) | The status document (see [Status document](#status-document)). navd is its only writer: the car refuses BLE `params.set` and sunnylink `saveParams` for it, and reads are allowed. |
| `TurnPilotPhone` | phone | A hello, written on connect and with each route send (see [Phone presence](#phone-presence)). |

All three are JSON objects. The manager clears them when it starts, and none of them goes into the logs' `initData`. They survive ignition off.

Of the keys in this contract, the phone writes only `TurnPilotRoute`, `TurnPilotPhone` and `NavigationEnabled`. The car also refuses remote writes to its other TurnPilot keys, `TurnPilotModelStatus`, `TurnPilotNavMigrated` and `TurnPilotNnlcMigrated` (`openpilot/sunnypilot/sunnylink/athena/params_guard.py:23-26`): a `params.set` that names one of them, or `TurnPilotNavStatus`, fails whole with `-32001` "KEY is not available", and nothing in it is written (BLE_PHONE.md, Rules for params.set).

## Transports

Every transport carries the same documents, unchanged.

| Situation | Phone to car | Car to phone |
|---|---|---|
| In the car, BLE (default) | `params.set {values: {TurnPilotRoute: <doc>, NavigationEnabled: true}}` | `params.get {keys: ["TurnPilotNavStatus"]}` at 1 Hz while a trip is active, plus `telemetry.subscribe {"topics":{"trip":{"hz":1},"driving":{"hz":1}}}` for live pose and engagement. The `topics` wrapper is required: the flat form gets `-32001` "topics must be an object" (`ble/rpc.py:125-132`). |
| Comma online, BLE down | sunnylink `saveParams` | sunnylink `getParams` every 2 s |
| comma connect destination | athena `setNavDestination` | none: the car asks the phone for a route |
| Desk, replay, simulator | `Params().put` under `OPENPILOT_PREFIX` (`phone.py --link local`) | `Params().get` |
| Bench and first drives | `phone.py --link ssh` runs `Params().put` on the device | the same over ssh |

`ble/` means `openpilot/sunnypilot/system/ble/`. BLE_PHONE.md covers the link itself, the session order (the `TurnPilotPhone` write first, then `telemetry.subscribe`, then a status read) and every error the app must handle. BLE rules that shape the documents:

- A JSON param accepts only an object or a list over BLE, so every document is an object.
- One BLE message carries at most 65,518 bytes of JSON. The car therefore caps every document at 60,000 bytes (see [Size](#size)).
- BLE has no `params.remove` and refuses `null`. Cancel is a document, not a removal.
- BLE hands the car a parsed object, and `Params` re-serializes it. The bytes the car stores differ from the bytes the phone sent, so nothing in this contract depends on exact bytes.

### The route param

The param holds one document, and the car reads it twice a second. Status, not the param, is the record of what the car holds.

- On arrival, cancel or expiry, navd removes the param only while it still holds a document navd has read: the route, the cancel, or a route waiting to replace it. A document the phone wrote since stays, and the car reads it next. A next leg sent just before the car parks therefore survives.
- After refusing or ignoring a document, navd writes back the document it keeps (its route, or a bare destination waiting for one), so a restarted navd loads that rather than the refused document. The bytes differ from the phone's (`Params` re-serializes), so compare content, never bytes.
- When the car keeps no route (none, or one it gave up on), navd removes a refused route or bare destination instead, so a restarted navd does not act on it. A refused document the car would never act on (a rejected format, version or provider) stays, and status reports it.
- A cancel followed at once by a new trip may land within one read, so the car sees only the trip. Set the trip's `parent` to the route status names in `route.running` (see [Reroute handshake](#reroute-handshake), rule 5), and the car replaces the route either way.

Send `NavigationEnabled: true` in the same `params.set` as each route. If the car's navigation process is off, BLE still accepts the route and nothing reads it. When status shows the sent id in neither `route.id` nor `route.waiting` within 5 s of a send, show a loud "Car did not take the route". While it shows the id in `route.waiting`, show "New route waits for the turn to finish".

navd writes status on transitions, not every second. Between writes, compute live distances by projecting `trip.pose` onto your own copy of the route. Each status write carries `progress.s` (meters along the route) so the two stay in step.

## Route document

The car parses five shapes. Which of them it drives onroad depends on the provider (see [Provider rule](#provider-rule)).

### Size

Measure a document as the UTF-8 length of `json.dumps(doc, separators=(',', ':'), ensure_ascii=False)`: compact JSON, keys in the order you send them, no escaping of non-ASCII characters. Never measure stored bytes.

- Every document, a gz wrapper included, is at most 60,000 bytes. The car accepts a 60,000-byte document and rejects 60,001 bytes with cause `size`.
- A gz document decompresses to at most 1,000,000 bytes. The car rejects more with cause `size`.
- A document's lines decode to at most 20,000 points, and an osrm document's steps list at most 5,000 intersections in all. The car rejects more with cause `size`. Both limits count the document as sent, so intersections the phone pruned (see [Pruning intersections](#pruning-intersections)) do not count (`adapters.py:29-30,235-251`).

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
 "osrm":{"steps":[ ...Valhalla format=osrm routes[0].legs[0].steps, without voiceInstructions, pruned... ]}}
```

- Send `routes[0].legs[0].steps` as Valhalla returns them, with two optional exceptions: strip `voiceInstructions`, and drop the intersections the car never reads (see [Pruning intersections](#pruning-intersections)). The car accepts the steps unchanged too, within the limits in [Size](#size). The car maps OSRM steps one to one, and step *i*'s maneuver is at its first point.
- `geometry` can be a GeoJSON `LineString` or an encoded polyline. An encoded polyline is read at the envelope's `precision`, which defaults to 6 for this shape (Valhalla's `polyline6`).
- Lanes come from each step's first intersection (the maneuver's own junction). Intersections inside a step belong to no maneuver.
- Missing `bannerInstructions` are synthesized from the next step's `maneuver{type, modifier}`.
- `voiceInstructions` are not used. Strip them to save space.

The 13 km Valhalla research route is 83,626 bytes of steps, and 79,836 bytes without `voiceInstructions`. Both are over the 60,000-byte cap. Pruned, a city route fits unwrapped: the 12 km Valhalla test fixture drops from 71,241 to 23,041 bytes, and the 17 km FOSSGIS demo route from 31,138 to 9,350. Longer routes travel as shape 4.

#### Pruning intersections

Pruning is optional: the phone MAY drop intersections the car never reads, and the car parses a pruned and an unpruned document to the same route. It is recommended for every Valhalla route, because it keeps long trips under the size limits.

The car reads two things from a step's `intersections` (`adapters.py:528-552`):

- the first intersection, the maneuver's own junction: its `lanes` and the number of its `bearings`;
- every intersection within 60 m of the step's end (`OPENING_WINDOW`, `adapters.py:19`): its `location`, `bearings`, `in` and `out`, which give the side roads just before the next maneuver (`adapters.py:465-478`).

Every other intersection only counts toward the 5,000-intersection limit. If you prune, drop intersection *j* of a step only when *j* is 1 or more and its distance to the step's end is over 80 m, measured this way:

1. Decode the step's `geometry` at the document's `precision` (6 unless the envelope says otherwise).
2. Take the vertex of that line nearest the intersection's `location`. Valhalla and OSRM put every intersection on a vertex of its step's line. If several vertices are equally near (a line through the same point twice), take the one nearest the step's end.
3. The distance is the length of the line from that vertex to its last vertex.

80 m is the car's 60 m plus 20 m for distance arithmetic that differs from the car's. A measure that is never longer, such as the straight-line distance from the location to the line's last vertex, keeps more and is also safe. Change nothing else: keep each step's first intersection, keep every kept intersection unchanged and in order, and leave every other field of the step and the document as Valhalla sent it. If a step's `geometry` or one of its intersections' `location` does not decode, leave that step whole, so the car refuses the document as the router made it.

Pruning is lossless. On the three osrm fixtures in the repo (the OSRM demo route, the Plano Valhalla route and the FOSSGIS answer), the car parses the pruned and the unpruned document to the same route in every field but its size: geometry, distances, times, maneuvers, lanes, lane counts, branches, side roads and banners (`openpilot/tools/turnpilot/phone.py:284-321` `prune`, `openpilot/tools/turnpilot/tests/test_phone.py:504-643` `TestPrune`). The same held, once, on six more Valhalla routes of 9 to 208 km built on local tiles outside the test suite. Pruning dropped 78 to 94% of the intersections on those nine routes, and 41 to 72% of a Valhalla route's gz wrapper. `phone.py` prunes every Valhalla route it builds, and the app should too, so every trip takes the same path. Prune before you measure the size. The limits count the document as sent, so a route whose router steps list more than 5,000 intersections can still go once pruned. `phone.py` sends it: the pruned document, as sent, must pass the car's parser, and the lossless comparison reads the router's steps with the intersection count lifted (`phone.py:332-375`, `test_phone.TestPrune.test_route_over_the_intersection_cap_only_before_pruning_is_sent`). Always send an `id`: a v1 document without one gets a content id, which pruning changes. The 80 m binds the car: if it ever reads intersections farther from a step's end, this section changes first (`test_phone.py:573-576`).

### Shape 4: gz wrapper

```json
{"v":1,"id":"6f1c...","gz":"H4sIAAAAAAAA..."}
```

`gz` is standard base64 of the gzip of a shape 1, 2, 3 or 5 document. Put the inner document's `id` at the top level too, the same string. The car reads the inner id for a document it parses, and the top-level one names a wrapper its parser refuses (see [Rejections](#rejections); `link.py:149-157`, `route_doc.py:197-208`). A v0 document has no `id`, so its wrapper carries none. Put `parent`, `answers` and every other field in the inner document before wrapping: the car reads only `v`, `id` and `gz` from the wrapper (`route_doc.py:220-223`, `link.py:117-130`). The car rejects a gz inside a gz with cause `format`. The 12 km Valhalla test fixture (`tests/fixtures/osm/valhalla_plano.osrm.json`) is 71 KB unwrapped and under 12 KB wrapped, and 23 KB unwrapped and under 6 KB wrapped once pruned.

A wrapper still over 60,000 bytes is a trip too long for one document: refuse it loudly in the app ("Route too long for the car"). There is no multi-document leg handoff. Pruned, one document holds roughly 100 to 130 km of dense suburban route, and freeway routes go much farther. That is an estimate from two dense samples, 464 and 570 gz bytes per km.

### Shape 5: control documents

- Cancel: `{"v":1,"cancel":true,"id":"<route id>"}`. The car ends guidance for that route and removes the param. A document with `"cancel": true` is a cancel whatever else it carries. The id can name `route.running`, the bare destination status shows, or `route.waiting`, the document the car holds until the current turn winds down (`link.cancels`, `link.py:550-554`). A cancel drops a waiting document at once: it never takes over, and the car refuses it as `abandoned` from then on. Navigation then ends as for any cancel: behind a committed turn the cancel waits for that turn to end and wind down (at most 10 s more), and the route ends `ended` with reason `cancelled` (`link._cancel`, `link.py:719-733`). The car ignores a cancel that names any other id and logs `turnpilot.cancel_ignored`. A cancel of either id also drops the waiting document, so on End, name `route.running`, or `route.id` while `running` is null (a bare destination, or a `held` route).
- Bare destination: `{"v":1,"id":"d-1","destination":{"lat":32.87,"lon":-117.21,"name":"Office"}}` with no `route`, `osrm` or `gz`. The car shows "Route needed from phone" every 30 s and asks for a route with `request.kind = "route"`, its pose, and the destination in `request.destination`. Onroad, while the car follows a route, a bare destination replaces it only with `parent` set to the current id, as a route does (handshake rule 5). Otherwise the car rejects it with cause `notParent` and the route keeps running.
- comma connect's destination (athena `setNavDestination`, read from `NavDestination`) cannot carry a parent. Onroad, while the car follows a route, the car ignores it: the route keeps running, status shows `route.state = "rejected"` with `route.reason = "notParent"`, and the car plays `tpNavSkip` "New destination ignored: cancel the route first". Offroad, or with no route, the car asks the phone for a route to it: `request.destination` holds its `lat` and `lon`, with `name` null. The car reads each value once, so a value it cannot use is rejected once, not twice a second.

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

Every rejection is loud: status shows `route.state = "rejected"` with `route.reason` set to the cause for 10 s, the car plays `tpNavSkip` "Route rejected: <cause>", and the previous valid route keeps running. Through those 10 s `route.running` names that route (null if there is none), so keep its readouts and take `parent` from `route.running`, not from `route.id`. A document the car parsed and then refused (for example `notParent` or `abandoned`) is named in `route.id` by its own `id`, a gz document's inner one included. A document the parser itself refuses is named by its top-level `id` only when the parser would take that id (1-128 characters of valid Unicode). Otherwise `route.id` is null: a 50,000-character id, a lone surrogate, a document JSON cannot read (nesting too deep included), or a gz wrapper with no top-level `id` (send one: see [Shape 4](#shape-4-gz-wrapper)).

| Cause | Meaning | What to do |
|---|---|---|
| `version` | `v` is not 0 or 1. The alert reads "Route format too new: update TurnPilot". | Send a version within `status.proto`. |
| `size` | Over 60,000 bytes, a gz over 1,000,000 bytes decompressed, lines that decode to more than 20,000 points, or OSRM steps that list more than 5,000 intersections. | Strip `voiceInstructions`, prune intersections ([Pruning intersections](#pruning-intersections)) and wrap in gz. The point and intersection limits count the decoded route, so gz does not lift them. A trip still over a limit is too long for one document: say so loudly. |
| `format` | Not JSON, not an object, a field of the wrong type, a value over a limit in [Field limits](#field-limits), bad base64 or gzip, or a gz inside a gz. `route.reason` carries only the cause, and the car logs the detail, cut to 200 characters. | Fix the document. Validate against `route.v1.json`. |
| `polyline` | A line does not decode to 2 finite, in-range points, or a step's line is more than 5% (and 5 m) off its `meters`. | Check `precision`. |
| `gap` | A step starts more than 15 m from the previous step's end. | Send the steps of one leg, in order. |
| `empty` | No steps, a route shorter than 1 m, or a v1 document with no route, osrm, cancel or destination. | Send at least one step with a line of 2 or more distinct points. |
| `farFromCar` | Onroad, the car is more than max(50 m, 10 s x speed) from the route. | Route from the car's pose. |
| `startsBehind` | Onroad, at 3 m/s or more, the route runs more than 90 deg off the car's heading where the car joins it. Where the route passes the car's spot more than once within 5 m of the nearest pass (out and back, or the same street twice), the car joins the first pass, in route order, that runs within 45 deg of its heading, else the first within 90 deg, and refuses only when none does (`route_doc._start`, `route_doc.py:391-432`). | Pass the car's heading to the router. |
| `stale` | A reroute answer whose `answers` is not the open `request.seq`. | Answer the current request. |
| `abandoned` | An id the car gave up on (skip, off route, wrong direction, missed turn), an id it ended (cancelled, expired, arrived once the car drops the route, repeated reroutes), or a document a cancel dropped while it waited for a turn. The car refuses it for the rest of the manager session (see [Reroute handshake](#reroute-handshake)). | Send a new id. A route whose status showed `arrived` or `ended` is finished: end the trip and never resend it. |
| `provider` | The provider is not allowed to drive. The alert reads "Route source not allowed for driving: send an OSM route". | See [Provider rule](#provider-rule). |
| `notParent` | Onroad, a replacement route or bare destination that answers no request and whose `parent` is not the current id. | Set `parent` to the id `route.running` shows. |

A route the car took without its pose is checked against the first fix of 50 m accuracy or better onroad: a route stored offroad and resumed at the next drive, or one sent around the onroad transition. If that check fails with `farFromCar` or `startsBehind`, the car plays "Route rejected: <cause>", gives the route up as `abandoned`, and asks for a reroute (`request.kind = "reroute"`, `request.reason` the cause) from its pose. No "Resuming route" plays, and the reroute counts toward handshake rule 6.

The car accepts a route whose start is behind it: progress starts at the car's projection, so a late reroute or a restart mid-drive still loads.

## Provider rule

The car executes only routes it is allowed to drive. `status.exec_providers` lists them, so read status before you send.

- By default the car drives `valhalla_osrm`, `fixture_osm` and `sim` routes only.
- It parses and validates `google_routes_v2`, `fixture_google` and `unknown` routes (every v0 document) but does not drive them. Offroad, status shows `route.state = "held"`, `route.reason = "provider"` and `route.executable = false`. At the onroad transition, or at once if the route arrives onroad, the car rejects it with cause `provider`. Offroad, while the car holds a route it drives, it rejects such a route with cause `provider` too, and the stored route resumes at the next drive.
- One constant controls this: `ALLOW_GOOGLE_ROUTES` in `nav/providers.py`, `False` by default. It stays `False` until Kellen decides otherwise.

Today's app output is v0 built from Google Routes, so the car refuses it onroad. To drive, the app sends a v1 envelope (shape 2) or an osrm passthrough (shape 3) with `provider: "valhalla_osrm"`, routed on OSM data. `valhalla_osrm` covers hosted and on-phone Valhalla alike. For the first drives the app routes with Valhalla on a hosted server (see [Hosted Valhalla](#hosted-valhalla)), and later on the phone with offline tiles. `phone.py` routes the same way for bench work, on local tiles (`--region`) or on a hosted server (`--valhalla-url`).

The Google Maps Platform terms restrict use in a device embedded in a vehicle, use with a non-Google map, high-risk activities and caching route coordinates beyond 30 days. A comma driving a Google route runs into all four, and the comma draws routes on an OSM basemap and uploads logs. That is the reason for the default.

If the gate is ever opened, the car withholds Google geometry from the map (no `navRoute`), leaves banner text empty, keeps the route out of its logs and uses no road names in alerts.

## Hosted Valhalla

The app gets its routes from a Valhalla server. The default is the public FOSSGIS server, which needs no account or key. This is the request body `openpilot/tools/turnpilot/valhalla_route.py:31-41` builds:

```
POST https://valhalla1.openstreetmap.de/route
Content-Type: application/json
User-Agent: <app name>/<version> (Android)

{"locations":[{"lat":32.749794,"lon":-117.194686,"type":"break","heading":219,"heading_tolerance":45},
              {"lat":32.875135,"lon":-117.209777,"type":"break"}],
 "costing":"auto","format":"osrm","banner_instructions":true,"voice_instructions":false,
 "directions_options":{"units":"kilometers"}}
```

- The first location is the car's position. For a new trip, take it from the BLE `trip` telemetry's `pose`, which holds `lat`, `lng` (longitude), `bearing` and `v_ego` (m/s) (`openpilot/sunnypilot/system/ble/trip_tracker.py:180-186`). When you answer the car's request, take it from status `request.pose`, which holds `lat`, `lon`, `bearing`, `speed` (m/s) and `acc` (`link._open_request`, `link.py:887-888`). Send `heading` (the bearing in whole degrees) and `heading_tolerance: 45` only when the pose has a bearing and its speed (`v_ego` or `speed`) is at least 3 m/s (`HEADING_SPEED_MIN`, `route_doc.py:36`). Otherwise leave both out.
- A reroute adds `"exclude_locations":[{"lat":<request.avoid.lat>,"lon":<request.avoid.lon>}]` (see [Reroute handshake](#reroute-handshake)).
- Take the answer only when `code` is `Ok` and it has exactly one leg. Build shape 3 from `routes[0].legs[0].steps` with `provider: "valhalla_osrm"`, without `voiceInstructions` and, recommended, pruned. The lines are polyline6, so a preview decodes them at 1e6.
- `openpilot/tools/turnpilot/tests/fixtures/fossgis_demo.request.json` is this body for the demo route, byte for byte, and `fossgis_demo.response.json` is the server's answer to it. Only that form was tried live, once (2026-12-17T20:11:52Z: HTTP 200, 32,514 bytes). The reroute form is UNVERIFIED live.

The FOSSGIS usage policy, and what this contract adds to it:

- Send a User-Agent that names the app and its version, never a library default (okhttp, Dalvik).
- Send at most 1 request per second, app-wide, one at a time. Route when the driver picks a destination and when the car asks, never per keystroke.
- Show "© OpenStreetMap contributors" with a link to https://www.openstreetmap.org/fixthemap wherever the app shows a route or map from OSM.
- Give an operator contact email on the app's website or store entry.
- Make the endpoint a setting. Never hardcode it.
- Fail loudly. An HTTP error, a Valhalla error, a timeout or an answer whose `code` is not `Ok` shows its cause (for example "Routing server unreachable"); on the road the car's own handback follows ("No new route" after 15 s). Never switch servers on your own: another endpoint is a setting the driver picks.
- Hosted routing sends the trip's start and end to the server's operator. FOSSGIS is volunteer-run, with no availability guarantee, for personal and light use. An app for other drivers needs a paid or self-hosted server.

Stadia Maps hosts the same engine and is allowed as an explicit setting: `POST https://api.stadiamaps.com/route/v1?api_key=<key>` with the same body, except that `units` goes at the top level (`"units":"kilometers"`) instead of in `directions_options`. Use `auto` costing only, never a `*_traffic` costing: Stadia's terms (section 30.2.1) bar its traffic products from driver assistance. The free tier is non-commercial. Never log the URL, which holds the key. The Stadia form is UNVERIFIED live.

`phone.py --valhalla-url URL` sends this request for bench work by the same rules (`openpilot/tools/turnpilot/phone.py:432-484`): its own User-Agent (`TurnPilot-phone.py/<version>`, which `--user-agent` overrides), at most one request a second, failures that name the host and never the URL, no default endpoint, and no fallback to local tiles (`--region` and `--valhalla-url` exclude each other, `phone.py:771-773`).

## Destinations, previews and geocoding

These rules apply to every trip that can be sent to the car.

- Search car-bound destinations with an OSM geocoder. Sending Google Places coordinates to a non-Google router is itself a terms question.
- Use Photon (or a self-hosted geocoder) for typeahead. For the first drives this is komoot's public demo server: `GET https://photon.komoot.io/api/?q=<text>&lat=<lat>&lon=<lon>&limit=6&lang=en` with the same identifying User-Agent as routing. Its answer is GeoJSON: each `features[].geometry.coordinates` is `[lon, lat]`, and `properties` holds `name`, `housenumber`, `street`, `city`, `state`, `postcode`, `countrycode`, `osm_type` and `osm_id`. Search only after at least 3 characters and 350 ms without typing, cache the results, make the endpoint a setting, and show "© OpenStreetMap contributors". komoot allows the demo server only for very occasional searches and guarantees no availability, so heavier use needs a self-hosted Photon. This recipe is UNVERIFIED live: no request has been made to it.
- Call public Nominatim only on an explicit submit, at most 1 request per second, with an identifying app User-Agent, a local result cache and visible "© OpenStreetMap contributors" attribution. Its usage policy forbids client-side autocomplete.
- Any preview of a car-bound trip draws the exact geometry of the document sent to the car, never a separately computed Google route. The driver sees the route the car turns along.
- Show ODbL attribution ("© OpenStreetMap contributors") wherever OSM routes or maps appear.

## iOS

Android comes first. On iOS, car trips are display-only:

- An iOS app writes no `TurnPilotRoute` and no destination until a lawyer has read Apple DPLA 3.3.3(F)(i), which bars location-using iOS apps designed or marketed for automatic or autonomous vehicle control.
- If the iOS app shows real-time route guidance, its EULA carries the notice DPLA 3.3.3(F)(iii) requires.

## Status document

navd writes `TurnPilotNavStatus` on every state, phase, lane-stage, request, phone or alert transition, on every change of the `route` section (`running`, `waiting` and `turns` included), on every change of `next.signal` other than its `state` (a prompt that comes up, names another maneuver or clears), on every change of `onroad` or `vehicle`, and every 60 s while it holds a route or a bare destination (`link.write_status`, `link.py:1116-1157`). A change confined to `car` or to `next.signal.state` follows its own rule (`StatusKey`, `StatusWriter`, `link.py:427-461`):

- `car.blinker` counts on every change, also with no route and parked with the ignition on, so the app can show what the comma reads from the stalk. With the ignition off, `car` is null.
- The rest of `car` (`pilot`, `blindSpot`, `laneTimer`) counts only while a lane need is active, while `next.phase` is `prepare`, `armed`, `committed` or `executing` (`CAR_PHASES`, `link.py:68`), or while `next.signal` is up.
- `next.signal.state` follows the stalk, and a stalk resting at the detent edge can flip it faster than the phone polls, so a change of `state` alone counts as a change of `car`.
- A change confined to `car` or `next.signal.state` is written at most once a second (`CAR_WRITE_S`, `link.py:52`). navd keeps no queue: the next write carries the latest state, within a second of the change. A blinker, `pilot` or `state` value that comes and goes within that second may never reach status.

Every other change is written at once. On the demo drive navd wrote 35 documents in 863 s. On a turn approach where navd writes 10 documents a minute, a `car.pilot` flipping between `Engaged` and `Overriding` twice a second raises that to about 50. Flipping ten times a second, it gives the link alone about 58 writes a minute. A same-side blinker toggling 1, 2 or 5 times a second with the prompt up gives the link alone 41, 49 or 55 writes a minute, where each edge used to write at once (121, 241 and 601) (review measurements, 12-17).

The golden corpus in `tests/fixtures/status/` shows a real write for each situation below, including every `route.state`, `next.phase` and `next.signal.state`, both values of `route.turns`, a set `route.waiting`, a bare destination's `request.destination`, both lane stages with the blinker, and every rejection cause (`tests/test_golden_status.py`).

```json
{"v":1,"proto":{"min":0,"max":1},"caps":["v0","gz","osrm","cancel","bare_destination","lanes","keep"],
 "exec_providers":["valhalla_osrm","fixture_osm","sim"],
 "boot":"navd-start-id","seq":431,"ts_ms":0,"last_active_mono":0,"onroad":true,
 "route":{"id":"6f1c...","state":"rerouting","reason":"skippedTurn","provider":"valhalla_osrm","answers":12,
          "received_mono":0,"executable":true,"running":"6f1c...","waiting":null,"turns":"driver"},
 "progress":{"step":4,"s":2140.5,"m_to_next":212,"m_left":8120,"s_left":610,"gps":"ok"},
 "next":{"step":5,"turn":"Left","kind":"turn","side":"left","angle":-88,"road":"Elm St",
         "phase":"skipped","v_turn":2.7,"manual":false,"signal":null},
 "lane":{"need":"left","why":"lanes","stage":"Waiting","by":"nav"},
 "car":{"pilot":"Engaged","blinker":null,"blindSpot":null,"laneTimer":0},
 "vehicle":{"fingerprint":"TOYOTA_PRIUS","brand":"toyota","name":"Toyota Prius 2016"},
 "request":{"seq":12,"kind":"reroute","reason":"skippedTurn","since_ms":0,
            "pose":{"lat":0,"lon":0,"bearing":92,"speed":11.2,"acc":3.1},
            "avoid":{"step":5,"lat":0,"lon":0,"kind":"turn","side":"left"},"destination":null},
 "phone":{"state":"ok","link":"ble"},
 "alert":{"event":"tpNavSkip","text":"Turn skipped: too fast"},
 "abandoned":["0b9e...","6f1c..."],"request_seq":12}
```

- `v`, `proto`, `caps`, `exec_providers`, `boot`, `seq`, `ts_ms`, `onroad` and `route` are always present. The other sections can be missing or null.
- `caps` lists the shapes the car parses. `exec_providers` lists the providers it drives.
- `route.state` is `idle` (no route, `id` null), `pending`, `held`, `active`, `rerouting`, `replace_pending`, `suspended`, `arrived`, `ended` or `rejected`.
- `route.running` is the id of the route the car drives, or null when it drives none (`link.running`, `link.py:532-539`; `status.v1.json:32-33`). When set, it equals `route.id`, except during the 10 s a refused document is shown (`state` `rejected`): `route.id` then names the refused document, and `running` still names the route that keeps running. It is set while that route is `active`, `replace_pending`, `rerouting` or `suspended`, and while it is `arrived` until the car drops it (25 m past the destination, or parked). It is null with no route, for a bare destination (`pending`), for a route the car only shows (`held`), and once a route has `ended`. After a navd restart it names the route the car gave up on while the reopened request waits for its answer. Show the live readouts (guidance, `next.signal`, `lane`, `car`) only while `running` names your trip's route, and take `parent` from it, never from `route.id`.
- `route.waiting` is the id of a document the car took and holds until the current turn ends and winds down, or null (`link.waiting`, `link.py:541-548`; `status.v1.json:34-35`). The hold lasts while a maneuver is committed, then at most 10 s (`WIND_HOLD_S`) while the ended turn's speed cap and over-rotation watch run. The document is a replacement (`route.state` `replace_pending`), a reroute answer (the state stays `rerouting`, or `suspended` if the 15 s had already run out; the 15 s clock stops, so "No new route" does not play), or a bare destination. While the id you sent is `waiting`, show "New route waits for the turn to finish", not "Car did not take the route". A cancel naming it drops it (see [Shape 5](#shape-5-control-documents)). A reroute the car raises while a document waits (the committed turn missed, or a skip during the wind-down) drops it too: `waiting` goes null with no rejection and status shows `rerouting` with a new `request`. Answer that request with a new route, and do not resend the dropped document, which was routed before the reroute (`link.request_reroute`). Leaving the route does not drop it: the waiting document takes over once the turn winds down, and the car reroutes from there if it is still off that route.
- `route.turns` is `car` while TurnPilot will steer the upcoming turns of the route it drives, and `driver` for as long as it will not (`link._turns`, `link.py:1059-1071`; `status.v1.json:36-37`). It is `car` only while the running route is executable and `active` or `replace_pending`, and none of the causes below holds. In every other state it is `driver`, and `route.state` says why (during a rejection it describes the running route). On an `active` or `replace_pending` route, `route.reason` names the cause while `turns` is `driver`, and is null otherwise:
  - `noProfile`: the car has no turn timing profile ("Turn timing profile unreadable: you take the turns");
  - `capLost`: plannerd does not apply TurnPilot's turn speed cap ("Turn speed control lost: you take the turns", a handback that is not written to `alert`);
  - `degraded`: 15 s into following the route, the executor still lacks an input, such as this drive's `CarParams` ("Navigation degraded: no <input>", a notice that is not written to `alert`);
  - `manual`: the next maneuver is the driver's ("Turn ahead: you take it", "U-turn ahead: you take it"), until the car is 30 m past it ("Navigation resumed").

  Show "You take the turns" for as long as `turns` is `driver` on a route the car shows, not as a 10 s notice.
- `request.destination` is `{lat, lon, name}` for a route request (`request.kind` `route`, for a bare destination from the phone or from comma connect), and null for a reroute (`link.write_status`, `link.py:1125-1131`; `status.v1.json:132-141`). `name` can be null, as it is for comma connect's destination. Route to it from `request.pose`, never to your own trip's destination, and answer with `answers` set to `request.seq`.
- `route.received_mono` and `last_active_mono` are readings of the device's monotonic clock.
- `progress.gps` is `ok`, `deadReckoning` or `lost`.
- `next.phase` is `pending`, `prepare`, `armed`, `committed`, `executing`, `done`, `skipped`, `missed` or `manual`.
- `next.signal` is the turn prompt the car plays now, or null when none is up (`executor._signal`, `executor.py:1081-1093`; `status.v1.json:63-73`), for example `{"side":"left","road":"Elm St","text":"Signal left: Elm St","state":"wanted"}`. It has four fields:
  - `side` (`left` or `right`);
  - `road` (a string, or null);
  - `text`, the exact first line the car shows and speaks ("Signal left: Elm St", or "Signal left" with no road name);
  - `state`: until turn-in, `on` while the driver's same-side blinker is on and `wanted` while it is off. At turn-in it latches: `on` if the blinker was on at that moment, otherwise `late`, and the car logs the maneuver `unsignalled`. A blinker turned on after turn-in leaves `late` as it is.

  On the car the state follows the stalk with no delay. Status writes a change of `state` alone at most once a second (see above), so a stalk let off for less than a second may never show `wanted` in status, and the latest state is there within a second. Hazards are no signal. A same-side blinker still on from the maneuver before counts like any other: a stalk held through two rights shows `on` for the second, and one the wheel cancels shows `wanted` once it goes off (`executor._blinker`, `executor.py:531-535`). A blinker already on when the prompt falls due counts, and that prompt does not chime (`executor._prompt`, `executor.py:1022-1057`). A keep (a fork, a ramp or a 15-45 deg slight turn) stays `on` once the driver's blinker, put on after its prompt fell due, has been on for 1 s (`KEEP_SIGNAL_S`): its blinker goes off as the car moves over, and that brings no chime back and no unsignalled log. A blinker already on as the keep's prompt falls due (a lane change's tail, the stalk of a turn just done) does not count that way, and neither does a shorter blink. The prompt is up from the tick it falls due until its maneuver ends. For up to 10 m past a turn, `next` still shows that turn while `next.signal` already belongs to the maneuver after it, so take side and road from `next.signal`. A maneuver first seen inside its turn-in distance gets no prompt: its `next.signal` stays null.

  `next.signal` is null whenever the car plays no prompt: while `route.state` is `rerouting` or `suspended` (`link.py:1111`), and while the car is off the route or has no position, unless the maneuver is already committed (`executor.py:1090-1091`). Lane-change prompts stay on `lane.need` and `lane.stage`.
- `vehicle` is the last car the comma saw, or null before it has seen one (`status.v1.json:94-103`): `fingerprint` is the platform (`TOYOTA_PRIUS`), `brand` its brand (`toyota`), and `name` the first name opendbc lists for the platform (`Toyota Prius 2016`), or the fingerprint where opendbc lists none (`navd.vehicle_section`, `navd.py:210-227`). navd reads it from `CarParamsPersistent`, so it outlives the drive and a restart, and it is in every document navd writes. Show `name`: BLE `params.get` returns null for `CarParamsPersistent` and every other bytes key. A car the comma does not recognise is no car: the comma shows "Car Unrecognized", and the `CarParams` it saves for it are opendbc's mock car (fingerprint `MOCK`, brand `mock`), or empty (`navd.a_car`, `navd.py:162-167`). Such a drive leaves `vehicle` as it was. A navd that starts while `CarParamsPersistent` names no car, such as after a reboot that follows that drive, writes null until the comma sees a car again. `vehicle` is null too while `CarParamsPersistent` cannot be read.
- `boot` changes when navd restarts. `seq` counts writes within one `boot`.
- `route.id` is a string of 1-128 characters, or null. For a refused document, see [Rejections](#rejections).
- `alert` is the latest route alert, such as "Route accepted", "Rerouting" or a rejection, or the car's latest turn skip or handback (`tpNavSkip`, such as "Turn skipped: too fast" or "Turn missed"; `tpNavHandback`, such as "Turn ahead: you take it"), written on the tick it is first raised. It carries the event and the first line of text only. On a tick with both, the turn skip or handback stands over the car's "Rerouting", so `route.state`, `route.reason` and `request` carry the reroute and `alert` carries its cause, as in the example above. A skip or handback the car raises about the route itself on that tick (such as "Navigation ended: repeated reroutes") stands instead. A skip or handback of a route the car replaced on that same tick is not written. Turn prompts are not written to `alert`: the one up now is `next.signal`. TAKE CONTROL alerts, notices and the "Turn speed control lost" handback are not written.
- `abandoned` lists up to 8 route ids the car will not take again, oldest first, each 1-128 characters: routes it gave up on or ended, and documents a cancel dropped (see [Reroute handshake](#reroute-handshake)). navd itself remembers the latest 64 for the rest of the manager session. A restarted navd reads the 8 listed back and keeps refusing them. A manager restart clears the list.
- `request_seq` is the last `request.seq` the car issued, open or not: an integer of 0 or more, 0 before the first request. A restarted navd continues the numbering, so a seq never repeats within a boot. `status.v1.json` states both fields.
- With no turn timing profile on the car, a route is accepted and shown but not executed, and the driver takes the turns. `route.state` stays `active`, with `route.turns` `driver` and `route.reason` `noProfile` for as long as that lasts. Once per route and drive, when the car starts following it onroad, `alert` reads `{"event":"tpNavHandback","text":"Turn timing profile unreadable: you take the turns"}`. `alert` keeps only the latest alert written there, so a later one ("Rerouting", "Phone disconnected") replaces it.
- The write on the tick a waiting replacement (`replace_pending`) takes over carries `progress` and `next` as null: navd has not yet tracked the new route. The next write carries them.

Mapping to the app (`Car.kt`, `RoutePlan.kt`):

| App field | Status field |
|---|---|
| `Guidance.step`, `nextMeters`, `remaining`, `secondsLeft` | `progress.step`, `m_to_next`, `m_left`, `s_left`, recomputed from pose between writes |
| `Guidance.turn` | `next.turn` (the app's `Turn` names) |
| `CarLive.lane` | `lane.stage`: `Off`, `Waiting` or `Changing` (the app's `LaneStage`). `Waiting` means the car asked for a lane and waits for the driver's stalk. |
| `CarLive.blinker` | `car.blinker`, written on every change, at most once a second, with or without a route while the ignition is on (the BLE `driving` topic has no blinker field) |
| `CarLive.blindSpot`, `laneTimer` | `car`, written on every change, at most once a second, while a lane need is active, while `next.phase` is `prepare`, `armed`, `committed` or `executing`, or while `next.signal` is set |
| Turn-signal prompt (new) | `next.signal`: show `text`. `state` `wanted` asks for the stalk, `on` confirms it, `late` means turn-in passed unsignalled. |
| The car's name (new) | `vehicle.name`, null before the comma has seen a car |
| The route the car drives (new) | `route.running`: the live readouts and `parent` follow it, not `route.id` |
| "New route waits for the turn to finish" (new) | `route.waiting` equal to the id the phone sent |
| "You take the turns" (new) | `route.turns` `driver` on a route the car shows; `route.reason` or `route.state` says why |
| Route request destination (new) | `request.destination` while `request.kind` is `route` |

Drive lane prompts from `lane.need` and `lane.stage`, not from the app's `changesLanes` rule. Nav lane changes run at any speed, and the car moves only after the driver signals, which matches the app's own premise.

## Phone presence

Write `TurnPilotPhone` on connect and with each route send:

```json
{"v":1,"app":"commacompanion","ver":"0.4.0","link":"ble","seq":7,"ts_ms":0}
```

`link` is `ble`, `sunnylink`, `ssh` or `local`. On BLE, the `params.set` that writes this document is the first record of every connection. After a resume that first record must arrive within 10 s; it moves the link to its `session` phase, and only then does `SunnylinkLocalBluetoothStatus.connected` count the phone (`ble/session.py:27,108-110`; `docs/turnpilot/BLE_PHONE.md`, TurnPilot session, step 1; `link.py:42,302-310`). There is no heartbeat: each BLE `params.set` is a blocking flash write on the device. On BLE the car reads presence from `SunnylinkLocalBluetoothStatus.connected`: 0 is lost, 1 or more is present. On other links the 15 s reroute timeout is the only detector. navd logs `ver` and `link` on each acceptance.

## Versioning

- `v` is the major version. The car advertises the range it reads in `status.proto` and its features in `caps`. Read status before the first send.
- Added fields never bump `v`. Both sides ignore unknown fields, and no schema sets `additionalProperties: false`.
- Removing a field or changing its meaning bumps `v`.
- The car rejects a document outside its range with cause `version`.

## Reroute handshake

1. The car asks. It increments `request.seq` and fills `request.pose` and `request.avoid` when the car is off route (more than 30 m to the side for 3 s, or no progress over 60 m of travel), after a skipped or missed maneuver, when the start-heading check fails (over the first 50 m above 3 m/s, more than 60 deg off the route), or when the driver took a manual maneuver another way.
2. The phone answers from `request.pose` with the heading set (Valhalla `heading` and `heading_tolerance`), avoids `request.avoid` (Valhalla `exclude_locations`), and sends a route with `answers` set to `request.seq` and `parent` set to the old id, the one `route.running` names. Without the avoid point, a router returns the same turn or a U-turn back to it.
3. The car accepts only when `answers` equals the open `request.seq` and the route passes the near-the-car check. Otherwise it rejects with cause `stale`. A refused answer leaves the request open: route again from the current `request.pose` and answer with a new id. Switch the trip to the new route only once status shows its id.
4. After 15 s with no answer, the car plays `tpNavHandback` "No new route". openpilot stays engaged. The request stays open, and a late answer resumes guidance with "Navigation resumed".
5. Onroad, the car accepts a replacement that answers no open request only when its `parent` equals the current id, the one `route.running` names. Otherwise the cause is `notParent`. This stops a stale queued sunnylink write from replacing the route. If a maneuver is committed, the replacement waits (`route.state = "replace_pending"`, with `route.waiting` naming it) until that maneuver finishes and winds down, at most 10 s after it ends. A reroute answer waits the same way, and the state stays `rerouting` (or `suspended`). When an accepted replacement changes the next maneuver, the car plays a chimed "New route: <next maneuver>". Onroad, a replacement that takes over while the old route runs starts from where the car is at takeover, on the old route's track projected onto the new one, and "New route" names the maneuver ahead of that point. A turn the car took while the replacement waited is therefore not announced again. A reroute answer, a route that takes over after a suspension, and one that takes over while the car has no usable position on the old route start from the car's position when the car parsed them (`link.carried_start`, `link.py:331-358`). Where the new route passes the car's point more than once within 5 m (a route back over the car's own road, or the same street twice), the car joins the pass that runs along the old route's direction there (the nearest pass when none does). For a replacement parsed with the car's pose, it looks only from 50 m before the start found at the parse to 50 m past that start plus the distance driven since, so the same street driven twice the same way keeps the pass the parse chose. With no current route, the car accepts any valid executable document.
6. Three consecutive skips or reroutes within 2 km end navigation with "Repeated reroutes".

The car records a route id and never takes it again when it gives the route up (skip, off route, wrong direction, missed turn), when it ends it (cancelled, expired, repeated reroutes, and an arrival once the car drops the route 25 m past the destination or parked), and when a cancel drops it while it waits for a turn (`link._end`, `link.py:647-666`; `link._abandon`, `link.py:556-561`). A resend is refused with cause `abandoned`, for the rest of the manager session: navd remembers the latest 64 ids, and a navd restart reads back the 8 that status lists. Only a new id resumes guidance. A manager restart clears the list, so the phone must not rely on it: a route whose status showed `arrived` or `ended` is finished. End the trip, and never resend that route.

## Disconnects and restarts

| Event | Car behaviour |
|---|---|
| Phone lost, car on route | Keeps driving the stored route. Shows "Phone disconnected: route continues, no reroutes" without a chime. |
| Phone lost, reroute needed | After 15 s plays "Navigation ended: phone not connected" and keeps the route as `suspended`. |
| Phone reconnects | Read status first. While `route.running` names the trip's route, resume display and answer an open `request`. A route whose status shows `arrived` or `ended` is finished: end the trip and never resend it. Resend a route only while the trip is active and status shows no route of it. The car refuses an id it lists in `abandoned`: route again from the car's pose and send a new id. |
| Manager restart | The manager clears `TurnPilotRoute` and the ids the car refuses. Status shows `route.id = null` onroad. Resend the route while the trip is active. Never resend a route whose status showed `arrived` or `ended`: the car no longer refuses it and would drive it again. |
| Ignition off, then a new drive | The route survives. At the onroad transition the car plays "Resuming route to <name>" ("Resuming route to destination" without a name), unless the route starts far from the car: then the near-car check rejects it and the car asks for a reroute (see [Rejections](#rejections)). Send a cancel to end it. |
| navd restarts within a boot (navigation switched off and on) | `status.boot` changes. The car reads its last status back: receipt and activity times, the `abandoned` ids, and an open reroute request, which reopens with the same `seq` and `since_ms`. Answer a request once per (`seq`, `since_ms`), not per `boot`: an answer already sent is still taken. An answer the car refused leaves the request open: answer it again with a new id (rule 3). The route the car gave up on waits for the answer and is not driven. Status keeps its id in `route.id` and `route.running` (even before the car reads the route param back), rule 5 still names it as the parent, and a cancel of that id ends it. A status the car cannot read is ignored. |
| navd dies | openpilot stays engaged and plays "Navigation stopped: navd not responding". Navigation stays off for that drive. A navd message with a value this build cannot read counts as navd stopped and plays "Navigation stopped: navd message unreadable". |
| Bare destination | State `pending`, `request.kind = "route"`, with the destination in `request.destination`. "Route needed from phone" every 30 s until answered. |

## Expiry

A route expires 30 minutes after the later of its receipt and its last active moment, both on the device's monotonic clock. `created_ms` never feeds expiry, so a skewed phone or device clock cannot expire a route early or keep it too long. On expiry the car removes the param, unless the phone has written a new document since (see [The route param](#the-route-param)), and shows "Previous route expired". Status shows `route.state` `ended` with `route.reason` `expired`. The trip is over: never resend that route.

## Arrival

Within 40 m of the destination the car plays "Arriving: take over to park" and ends navigation. openpilot stays engaged. The car removes `TurnPilotRoute` once it is 25 m past the destination, or when it parks after arriving, unless the phone has written a new document since: the car reads that one next. Once status shows `arrived`, the trip is over: end it and never resend that route. Until the car drops it, a resend of that route, or a restarted navd reading it back from the param, is ignored: status stays `arrived` and nothing plays (`link._offer_route`, `link._restore`).
