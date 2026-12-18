# Golden status documents

Each `.json` file here is one `TurnPilotNavStatus` document, exactly as the car's navd wrote it during a simulated drive. Use them to test how the companion app reads status: every file validates against `schemas/status.v1.json`, and the file name says which situation it captures. `CONTRACT.md` (Status document) defines the fields.

The documents come from the real navd code: the link, the executor, the outputs and the status writer, run on a simulated clock. The generator stands in for the rest, the way navd's closed-loop tests in `test_navd_integration.py` do:

- A simulated car and driving model (`test_executor.Sim`) drive the route and answer the executor's turn and lane requests.
- The simulated car also takes the place of navd's route tracker (`position.py`). It reports `progress`, the GPS state and the off-route latch, and the generator sets those directly for the off-route and GPS-lost cases.
- navd parses each route document on the tick that reads it, where the device parses it on a worker thread. The restart case parses one tick later, to capture the write between the two.
- `active_no_profile_handback.json` breaks the turn timing profile with a patch, and `rejected_error.json` injects a parse failure.

Each file is the first document navd wrote that matches its case. When a regenerated corpus has no matching document, generation fails, so a file cannot quietly come to show a different situation.

## Regenerate the corpus

From the repository root, with the environment the nav tests use:

```
python -m openpilot.tools.turnpilot.golden_status
python tools/test_runner.py openpilot/turnpilot/nav/tests/test_golden_status.py
```

`test_golden_status.py` regenerates every case and requires the stored bytes. It also validates each file against the schema. When it fails, a navd change altered what the phone receives. Regenerate, review the diff, and update `CONTRACT.md` if the change is one the app must handle. The generator lists any `.json` file here that is no longer a case. Delete those files by hand.

## What every document has in common

- The route is `trip-1`, a 900 m OSM route (`provider: valhalla_osrm`). It runs 300 m north on First Ave, turns right onto Oak St, and after 300 m turns left onto Elm St, ending at "Office". It is sent parked, and the drive starts between 20 m and 120 m along it. The lane cases use a 600 m first leg with a left-turn pocket, and the arrival cases end 40 m past the right turn. `active_done_left_prompt.json` and `active_done_right_stalk_held.json` put a second turn onto Elm St 30 m after the right: a left, or a second right.
- The phone is connected over BLE with one session (`phone: {state: ok, link: ble}`), except in the phone-lost cases.
- `vehicle` is the owner's 2016 Prius (`{fingerprint: TOYOTA_PRIUS, brand: toyota, name: Toyota Prius 2016}`): the comma has seen the car, as it has after its first drive. Only `idle_parked.json` is a fresh device that has never been onroad, with `vehicle: null`.
- `route.running` names the route the car drives, also while `route.id` names a refused document, and is null when it drives none. `route.turns` says who takes that route's turns: `car` only while TurnPilot steers them, `driver` otherwise (no route, a route the car only shows, rerouting, suspended, or a handback that `route.reason` names). `route.waiting` names a document the car holds until the current turn winds down, and is null in every other case.
- `car` is null while the ignition is off (`onroad: false`). With the ignition on it carries `pilot`, the blinker the comma reads, the blind spot and the lane-change timer.
- These values are fixed so that every file is byte-stable. No field is masked or rewritten after navd writes it:
  - `boot` is `00000000000000000000000000000001` (navd normally draws a random hex id). The navd started by a restart uses `...0002`.
  - `ts_ms` and `request.since_ms` count from `1765900000000` at the simulated monotonic clock's 1000 s, and advance with it.
  - `route.received_mono` and `last_active_mono` are readings of the simulated monotonic clock, kept to the microsecond. Treat them as opaque numbers, as on the device.
  - GPS fixes lie on the route at the simulated car's position, rounded to 1e-7 degrees, so `request.pose` repeats exactly.
- navd writes status on transitions, so each file is one write. Between writes the app projects `trip.pose` onto its own copy of the route.
- `alert` holds the most recent route alert, skip or handback until another replaces it. Many files still carry "Route accepted" from when the route was sent. navd does not write turn prompts such as "Signal right" and "Arriving: take over to park" there. Read prompts from `next.signal` and arrival from `route.state`.

## Cases

| File | Situation | What the app shows |
|---|---|---|
| `idle_parked.json` | A fresh device: navd started, parked, no route, no car seen yet (`vehicle: null`) | No trip and no car yet. The car's name appears once the comma has been onroad with it. |
| `idle_parked_blinker_left.json` | Ignition on, the car standing in P with no route (`onroad: true`, `car.pilot: Off`), the driver holding the stalk left (`car.blinker: Left`) | The stalk check: the comma reads the left blinker. |
| `idle_onroad.json` | Driving with no route, as after a manager restart | If the app has a trip in progress, resend it. |
| `held_provider_parked.json` | A `google_routes_v2` route sent parked | "The car will not drive this route: send an OSM route" (`held`, `executable: false`). |
| `pending_destination.json` | A bare destination sent onroad: `request.kind: route`, with `request.destination` (Office) | Route to `request.destination` from `request.pose`, and send it with `answers: 1`. |
| `active_parked_accepted.json` | `trip-1` accepted parked | "Route accepted". `progress` and `next` stay null until the drive starts. |
| `active_cruising.json` | Following `trip-1`, the right turn 180 m ahead (`phase: pending`) | Distance to the right turn onto Oak St. |
| `active_prepare.json` | The turn is near (`phase: prepare`) | The upcoming right turn. |
| `active_armed_signal_wanted.json` | The turn prompt is up, no blinker yet | `next.signal.text` ("Signal right: Oak St") as a prompt to signal. |
| `active_armed_signal_on.json` | The driver signals right (`car.blinker: Right`) | The prompt as answered. The state stays `on` while the blinker stays on, and latches `on` if it is still on at turn-in. |
| `active_armed_signal_cancelled.json` | The driver signalled right, then cancelled the stalk before turn-in (`car.blinker: null`): `signal.state` is `wanted` again | `next.signal.text` as a prompt to signal again. The car resumes its repeat chimes once the blinker has stayed off for 1 s. |
| `active_signal_late.json` | Turn-in passed with no signal (`signal.state: late`, also the commit) | The prompt as missed. |
| `active_signal_late_then_signalled.json` | Turn-in passed with no signal, then the driver signals right after turn-in (`phase: committed`, `car.blinker: Right`, `signal.state` still `late`) | The prompt as missed: a signal after turn-in does not answer it. |
| `active_committed.json` | The car committed to the turn | "Turning right". From here a replacement route waits. |
| `active_executing.json` | The car is in the turn | "Turning right". |
| `active_done.json` | The turn finished (`phase: done`) | The turn as done. The next write moves `next` to the left onto Elm St. |
| `active_done_left_prompt.json` | A right onto Oak St, then a left onto Elm St 30 m on. The driver signalled the right and let the stalk go at commit. The write on the tick the right is done, 6.3 m past its vertex: `next` still shows the right (`phase: done`) while `next.signal` is already the left's prompt (`Signal left: Elm St`, `wanted`) | Prompt for the left: take side and road from `next.signal`, not from `next`. |
| `active_done_right_stalk_held.json` | A right onto Oak St, then a second right onto Elm St 30 m on. The stalk is still on from the first right (held, or not yet cancelled by the wheel). The write on the tick the first right is done: `next.signal` is the second right's prompt, `on`, with `car.blinker: Right` | The prompt as answered: a stalk still on from the turn just done signals the next turn on its side, and the car does not chime. |
| `active_lane_waiting.json` | The left turn needs the left lane (`lane.need: left`, `stage: Waiting`, no blinker) | "Signal left to change lanes". The car moves only after the stalk. |
| `active_lane_waiting_signalled.json` | The driver has signalled left (`car.blinker: Left`) and the change has not started (`stage: Waiting`) | The request as answered, while the car waits for a gap. |
| `active_lane_changing.json` | The driver signalled left and the change runs (`stage: Changing`, `car.blinker: Left`) | "Changing lanes". |
| `active_manual_handback.json` | A step the phone marked `manual: true` (`next.kind` and `phase: manual`): `route.turns: driver`, `route.reason: manual` | "Turn ahead: you take it" from `alert`, for as long as `route.turns` stays `driver`. |
| `active_no_profile_handback.json` | The car has no turn timing profile: `route.turns: driver`, `route.reason: noProfile` | Guidance, plus "Turn timing profile unreadable: you take the turns" for as long as `route.turns` stays `driver`: the car does not steer the turns. |
| `active_phone_lost.json` | The BLE session dropped while the route runs (`phone.state: lost`) | On reconnect: the route ran on, and no reroutes were possible meanwhile. |
| `active_rerouted.json` | The car took the reroute answer: `trip-2` (`answers: 1`), `abandoned: ["trip-1"]` | Guidance on `trip-2`. Do not send `trip-1` again: the car refuses it as `abandoned`. |
| `active_resumed_late_answer.json` | An answer that came after the 15 s timeout | "Navigation resumed" on `trip-2`. |
| `replace_pending.json` | The phone sent `trip-2` (parent `trip-1`) as the turn starts, 3 m before the vertex (`phase: executing`): `route.waiting: trip-2` | "New route waits for the turn to finish". `route.id` and `next` are still `trip-1`'s. |
| `active_replacement_taken_over.json` | The write on the tick `trip-2` takes over, 37 m past the vertex once the turn has wound down: `progress` and `next` are null. `alert` is "Route accepted", because `trip-2`'s next maneuver is the left onto Elm St, as on `trip-1` | Keep the last guidance until the next write brings `trip-2`'s, from where the car is. |
| `rerouting_off_route.json` | The car left the route (`reason: offRoute`), request 1 with the car's pose | Route from `request.pose` with its heading, and send it with `answers: 1`, `parent: trip-1`. |
| `rerouting_off_route_after_prompt.json` | The car left the route while the right-turn prompt was up: on this write `next` still shows the turn `armed` (`pending` from the next write), with `signal: null` | Drop the signal prompt: the car no longer plays it. Answer the request as for `rerouting_off_route.json`. |
| `rerouting_skipped_turn.json` | The turn came too fast (`phase: skipped`), `alert` "Turn skipped: too fast" | Send a reroute that avoids `request.avoid` (the skipped turn). |
| `rerouting_missed_turn.json` | The car did not take the turn (`phase: missed`), `alert` "Turn missed" | As for a skip: answer and avoid the missed turn. |
| `rerouting_answer_waiting.json` | The phone answered `rerouting_missed_turn.json` at once with `trip-2` (`answers: 1`, `parent: trip-1`). The answer waits while the missed turn's speed cap winds down (up to 10 s): `route.waiting: trip-2`, while `route.id` is `trip-1`, `state` stays `rerouting` and the request stays open | "New route waits for the turn to finish", not "Car did not take the route". The car takes `trip-2` once the cap ends. |
| `rerouting_far_at_first_fix.json` | A route stored parked, and the next drive starts 5 km from it (`reason: farFromCar`) | Answer the request. `alert` reads "Rerouting"; the driver also heard "Route rejected: farFromCar". |
| `rerouting_after_navd_restart.json` | navd restarted mid-reroute: new `boot`, `seq` 1, the same request `seq` and `since_ms`. Its first write comes before it reads the stored route back (`provider: null`, `executable: false`, no `progress`) | Answer once per (`seq`, `since_ms`). An answer already sent is still taken. |
| `rerouting_after_navd_restart_read_back.json` | The restarted navd's next write: `trip-1` read back (`executable: true`), `progress` and `next` again, the request still open | As above. |
| `suspended_no_new_route.json` | No answer within 15 s (`reason: noNewRoute`), the request still open | "No new route". A late answer still resumes guidance. |
| `suspended_phone_lost.json` | A reroute needed while the phone was lost (`reason: phoneLost`) | On reconnect, answer the open request. |
| `suspended_gps_lost.json` | GPS lost (`progress.gps: lost`, `reason: gpsLost`) | "Navigation ended: GPS lost". The car resumes when GPS returns. |
| `suspended_gps_lost_after_prompt.json` | GPS lost while the right-turn prompt was up: on this write `next` still shows the turn `armed` (`pending` from the next write), with `signal: null` | Drop the signal prompt, and show "Navigation ended: GPS lost". |
| `arrived.json` | Within 40 m of Office (`state: arrived`) | Arrival. |
| `arrived_route_cleared.json` | 25 m past the destination the car drops the route (`progress: null`, `executable: false`, `route.running: null`). `abandoned` lists `trip-arrive` | End the trip, and do not send its route again. |
| `ended_cancelled.json` | The phone's cancel. `abandoned` lists `trip-1` | "Route cancelled". End the trip, and do not send its route again: the car refuses it (`rejected_abandoned_after_cancel.json`). |
| `ended_expired.json` | Parked 30 minutes after the last activity. `abandoned` lists `trip-1` | "Previous route expired". End the trip, and do not send its route again. |
| `ended_repeated_reroutes.json` | A third reroute within 2 km (`reason: repeatedReroutes`), all three ids abandoned | "Navigation ended: repeated reroutes". End the trip. Do not resend automatically. |

### Rejections

Each rejection below, except the last row, arrives while the car follows `trip-1`, which keeps running: `route.running` names `trip-1`, and `progress` and `next` still describe it. After 10 s status returns to `trip-1`'s own state, which is `rerouting` for the three rows sent during a reroute and `active` for the rest. `route.id` names the refused document, or is null when the car could not read an id from it.

| File | What the phone sent | `route.id` |
|---|---|---|
| `rejected_version.json` | `{"v": 9}`. `alert` reads "Route format too new: update TurnPilot" | `future-1` |
| `rejected_size.json` | A route of 60,001 bytes | `too-big` |
| `rejected_format.json` | A destination name of 257 characters | `bad-name` |
| `rejected_format_no_id.json` | A gz wrapper with no top-level `id` and invalid base64 | null |
| `rejected_polyline.json` | A step whose line decodes to one point | `bad-line` |
| `rejected_gap.json` | A step that starts 20 m from the previous step's end | `gap-1` |
| `rejected_empty.json` | A v1 document with no route, osrm, cancel or destination | `empty-1` |
| `rejected_far_from_car.json` | A route that starts 5 km from the car | `far-1` |
| `rejected_starts_behind.json` | A route that runs back the way the car came, at 10 m/s | `behind-1` |
| `rejected_provider_onroad.json` | A `google_routes_v2` route, onroad. `alert` reads "Route source not allowed for driving: send an OSM route" | `google-1` |
| `rejected_not_parent.json` | A replacement with no `parent` | `trip-9` |
| `rejected_not_parent_athena.json` | A comma connect destination (`NavDestination`). `alert` reads "New destination ignored: cancel the route first" | null |
| `rejected_error.json` | Any document, with a failure injected into navd's parse (a navd bug). `alert` reads "Route not usable: navd error" | null |
| `rejected_stale_answer.json` | During a reroute, an answer with `answers: 2` when request 1 is open. The request stays open | `trip-2` |
| `rejected_not_parent_answer.json` | During a reroute, an answer with no `answers` and `parent: trip-0`. The request stays open | `trip-2` |
| `rejected_abandoned.json` | During a reroute, `trip-1` again with `answers: 1`. The request stays open | `trip-1` |
| `rejected_abandoned_after_cancel.json` | After `ended_cancelled.json`, `trip-1` again, as an app that resends its route on reconnect. The car ended that route, so it is abandoned. No route runs (`route.running: null`, no `progress` or `next`), and after 10 s status reads `idle` | `trip-1` |

The other rejections play "Route rejected: <cause>", and `alert.text` carries that text.
