# TurnPilot v2 navigation: build plan

Base design: companion-brain. Both judges ranked it first: judge 1 gave it 31 points (execution-first next at 28), and judge 2 gave it 43 (mvp-ladder next at 42). There was no tie to break. Every item on both graft lists is in this plan or listed in the graft ledger (section 10) with the reason it was changed or dropped. Every `file:line` in this document was opened at 88990b7f7 while writing it. Anything not re-read is marked "research" or "unverified". Text added in the 12-17 integration round (D20-D28, U20-U29, WP15, WP18, WP19 and the passages that cite them) was checked against the working tree after fae631d6e, and its citations are to that tree.

This revision resolves 45 review findings: 18 from the codebase review (C1-C18) and 27 from the rules, safety and legal review (S1-S27). The Review log appendix gives each one a one-line resolution. The largest changes are these:

- TurnPilot never disengages openpilot. `tpFault`, the SOFT_DISABLE wrapper and its latch are gone, because after the review no trigger was left for them: the turn-memory clear now runs locally in modeld (S4), and a dead navd or mapsd no longer trips `processNotRunning` (S3).
- The car executes only OSM-sourced routes by default. Google and v0 documents are parsed but refused onroad until Kellen decides D1 (S19).
- The turn prompt is distance-based (100 ft plus reaction time before turn-in), and from that moment a turn-side blinker always means "turn", never "lane change" (S1, S17).
- Every TurnPilot alert sits below every driver-monitoring alert (S2).
- Corner speed also respects the Prius's steering rate, so a curb-side right is taken at about 1.8 m/s, not 3.1 m/s (S13).
- Chimes live outside the sunnypilot LFS store (C2). The plan adds a native build step (C3), a data-setup step that runs first (C10), and corrected work-package dependencies (C6).

The judges disagreed on three grafts. One line each:

- **Desire-memory clear.** Judge 1 says build it now. Judge 2 says build it only after logs show over-rotation. It gets built now: judge 1's red veto needs the clear (it clears a pulse when stopping begins with less than 5 deg turned), and v1 already measured the failure it fixes (a leftover pulse turned the car 122-126 deg into a curb). It stays marked unverified until R4 and the car.
- **Planner decel hunk (`a_cruise_min`).** Judge 1 says ship it. Judge 2 says gate it on evidence. It ships on, for two reasons. Kellen's rule is no features shipped off. The -0.5 m/s^2 cruise clip makes a 35 mph approach to a curb-side right start about 240 m out (section 5.8 simulation), longer than many urban blocks.
- **Phone heartbeat.** Judge 1 praised it. Judge 2 cut it. It is cut: BLE `params.set` writes with `block=True` (`ble/rpc.py:238`), so each heartbeat is a synchronous flash write inside `bluetooth_manager`.

## Decisions for Kellen (with defaults)

The build proceeds on each default until Kellen says otherwise.

| # | Decision | Default |
|---|---|---|
| D1 | Route source for routes the car executes | OSM only: Valhalla `format=osrm` (`valhalla_osrm`), `fixture_osm` and `sim`. navd parses Google (`google_routes_v2`, `fixture_google`) and v0 (`unknown`) documents but refuses them onroad with cause `provider` and "Route source not allowed for driving: send an OSM route". Car-bound destinations come only from an OSM geocoder, and any preview of a car-bound trip draws the exact geometry of the document sent to the car. This changes what the companion session was told: today's app output (v0, built from Google Routes) is refused onroad, and the app must send a v1 envelope with `provider: "valhalla_osrm"` (CONTRACT.md says so). If you accept the Google terms risk, only the provider gate and the withholding rules in section 4 change. |
| D2 | Signalling without software blinkers | Turns and keeps run on TurnPilot's intent. A chimed "Signal left" prompt fires at least 100 ft plus 2 s of travel before turn-in and repeats every 3 s until you signal. It never repeats at standstill (it does while the car brakes for a red), chimes at most 4 times per maneuver, and holds the last until turn-in is within 3 s. A same-side blinker counts while it is on before turn-in: one already on when the prompt falls due means that prompt does not chime, and one that goes off brings the prompt back after 1 s off (D21). The phone shows the prompt and whether you signalled (`next.signal`). From the prompt on, your turn-side blinker is a turn signal, never a lane change. Nav lane changes wait for your stalk in the requested direction, and go only toward a lane the car can establish: toward the curb from the model's lane lines, away from it from the route's per-lane list less any turn-only lanes at its ends. A needed lane the car cannot establish is yours to take ("Take the left lane yourself"), and the car neither asks for nor allows that change (EX-2). A keep asks for its lanes from n × max(800 m, 30 s × v) before the gore, n the lanes to cross, and a lane change under way puts a lane skip off down to the first pulse (EX-10). A lane request chimes "Signal left to change lanes" at most 4 times, the last 8 s before its deadline (section 5.3). A hardware blinker interface would remove the stalk step. |
| D3 | Resume from a stop | A chimed "Car holding: press RES when clear", shown in place of stock's silent "Press Resume to Exit Standstill" banner (U19), only while a route is loaded and a turn timing profile is loaded. With no route, navd lists no alert and the stock banner and sounds stay as on 88990b7f7 (DRV-1, within the scope of D16). `ToyotaStopAndGoHack` goes on after the 120 s empty-lot hold test. A comma pedal is the hardware alternative. |
| D4 | Enhanced BSM | On only if the trim has BSM radars. It is treated as an extra block, never as permission. |
| D5 | Where routing runs before the app does | Superseded for the app by D24 (12-17): the companion app routes on a hosted Valhalla server. `phone.py` stays the bench tool: pyvalhalla on local tiles (`--region`) or a hosted server (`--valhalla-url`, `phone.py:432-484,771-773`), sent over `ssh` on the comma's hotspot or BLE. On-device pyvalhalla stays a later option. |
| D6 | Valhalla tiles | Built for your home region under `~/turnpilot_data/valhalla/<region>/`. The region name is needed. |
| D7 | `NavigationEnabled` | On: the default flips to `"1"`, and a one-time migration in navd (`TurnPilotNavMigrated`) turns it on for installs that already stored `"0"`. navd and mapsd are added to selfdrived's ignored processes, so their death never disengages openpilot. navd runs at 20 Hz onroad and offroad (K7). mapsd runs only while a route or bare destination is loaded, when the mici panel can show it (DRV-4); its CPU is measured at R6. Map tiles may need comma prime (unverified); a tile failure loses only the panel map. |
| D8 | Turn speed and approach | v_turn is the lower of a lateral limit (0.8 × `maxLateralAccel` = 1.2 m/s^2) and a steering-rate limit (90 deg/s of wheel over a 6 m turn-in, provisional). That gives about 1.8 m/s for a 90 deg curb-side right and 2.7 m/s for a 90 deg far-side left. The approach curve is 1.0 m/s^2, with the cruise clip at 1.5 while the turn binds, and the command floor 0.4 m/s under v_turn so the car arrives within 0.1 m/s of it. |
| D9 | Desire-memory clear | On, verified at R4 and on the car |
| D10 | Arrival | Prompt and navigation end; openpilot stays engaged |
| D11 | U-turns and roundabouts | Announced at 200 m as manual; not rejected |
| D12 | iOS | Android first. iOS is display-only for car trips: no `TurnPilotRoute` or destination writes from iOS until a lawyer has read DPLA 3.3.3(F)(i). If iOS shows guidance, its EULA carries the F(iii) notice. |
| D13 | Driver monitoring during maneuvers | Untouched at stock thresholds. Every TurnPilot alert ranks below every DM alert. Notices that need no action (route accepted, phone, model, map and speed-control status) are silent `tpNavInfo` alerts that wait for a free screen, and each event takes its alerts one at a time, so a notice never holds a turn prompt back (K9). Nags at junctions are measured at R7 before any maneuver-aware work. |
| D14 | Blinker Pause Lateral (sunnypilot toggle, off by default) | While TurnPilot owns a side (a turn in `turnZone`, or a requested nav lane change), a blinker on that side does not pause steering (U18). An opposite-side blinker still pauses. |
| D15 | Disengagement by TurnPilot | Never. Every TurnPilot failure is a navigation handback (chime, logged cause, openpilot keeps driving) or a take-control warning while the car keeps steering. Stock disengagements (DM, `processNotRunning` for every process except navd and mapsd, car faults) are unchanged. NavSpeed in plannerd catches its own faults: its outputs go stock for the fault episode (no cap, stock decel clip) until 20 clean frames, with one handback and, if a maneuver was committed, one take-control warning. navd sees the cap missing and sends no more edges until it is back. |
| D16 | What "stock with no route" covers | Decided (12-17): parity is scoped. With no route loaded, plannerd's outputs and the alerts and sounds that `test_no_route_parity.py` covers equal stock 88990b7f7: onroad events, `longitudinalPlanSP.events`, planner outputs, the current alert and its sound, frame by frame over that test's drive (section 6). The process set is not stock: navd runs onroad and offroad, and mapsd runs only while a route or bare destination is loaded (DRV-4, U1). |
| D17 | A right-turn bay that opens late | Decided (12-17): a curb-side turn-only bay that opens under about 60 m before the junction, inside the turn's lane deadline of max(60 m, prompt distance, `turnZone` distance), is still skipped with a loud skip (`laneNotReached`, "Turn skipped: lane not reached") and a reroute. Until the bay opens the car may be in it (section 5.4); once it opens, a car in the through lane is proven wrong past the deadline (`executor._lanes`, `lanes.lane_skip`). |
| D18 | A left keep toward a lane the route lists but does not establish | Decided (12-17): with the car still in a lane the route's list proves wrong at the keep's deadline of max(300 m, 12 s × v), the keep is skipped with a loud skip (`laneNotReached`) and a reroute, never pulsed from that lane. A lane change under way puts the skip off down to 60 m before the gore (`executor._keep_ready`, section 5.12). |
| D19 | The coarse near-edge speed cap (section 5.1) | Decided (12-17): the stage 3c cap stays, with its cost. A coarse estimate of 6-19.5 m that never improves slows the car to about 1.4-4.3 m/s for 10-22 s before the loud `positionUntrusted` skip, and a GPS outage that never ends does the same. In return the cap roughly doubles the turns completed after GPS gaps and late fixes and keeps 0 speed violations. In the stage 3c review sweeps, dropping it during dead reckoning cut turns done after GPS gaps from 2,667 to 1,324, and capping only while the estimate improves cut turns done after a late good fix from 2,624 to 600 (`executor._ahead_d`, `COARSE_STD_M`). Revisit with field logs from overpasses, tunnels and urban canyons. |
| D20 | Neural-network lateral control (NNLC) | Decided (12-17): on. `NeuralNetworkLateralControl` defaults to `"1"` (U21, `params_keys.h:225`). The comma four has no NNLC toggle, and the 2016 Prius's NNLC model matches `TOYOTA_PRIUS` exactly, with no fuzzy fallback (`test_navd.TestNnlc`, `test_navd.py:1398-1554`). sunnypilot's UI removes the key while no car has been seen (`openpilot/selfdrive/ui/sunnypilot/ui_state.py:202-205`), and card reads it before it writes `CarParams` (`card.py:114,161-169`). So a fresh device drives its first drive without NNLC. navd turns NNLC on at the end of that drive and at every start once `CarParamsPersistent` names a torque-steered car (`navd.nnlc_on`, `navd.nnlc_allowed`, `navd.py:170-207`, called at `:317,525`; section 2.3). A car the comma does not recognise is no car: its `CarParams` are opendbc's mock car (fingerprint `MOCK`, brand `mock`) or empty, and they never turn NNLC on (`navd.a_car`, `navd.py:162-167`; `test_navd.TestNnlc.test_not_for_an_unrecognised_car`). An install that stored `"0"`, as an earlier v2 build did once the Prius was seen, gets `"1"` once, from its own one-time flag `TurnPilotNnlcMigrated`, set only once such a car has been seen; a `"0"` the owner sets after that stands. navd never turns it on while `EnforceTorqueControl` or `LateralJerkTorqueController` is on, because sunnypilot clears NNLC together with either (`ui_state.py:181-187`). |
| D21 | How the turn prompt chimes and reads the blinker | Decided (12-17): at most 4 chimes per maneuver (`PROMPT_CHIMES`), 3 s apart, and the fourth only once turn-in is within 3 s at the car's speed (`PROMPT_LAST_S`). Repeats stop only at standstill (`carState.standstill`, or under `MOVING_MPS`, 0.3 m/s), so a car braking for a red still hears them (`executor._prompt_chime`, `executor.py:1059-1073`). A same-side blinker counts while it is on before turn-in: `next.signal.state` reads `on` while it is on and `wanted` while it is off, and one already on when the prompt falls due means that prompt does not chime. At turn-in the state latches, `on`, or `late` with the `unsignalled` log, and a blinker after turn-in leaves `late` as it is (`executor._prompt`, `executor.py:1022-1057`). Hazards never count. A same-side stalk still on from the maneuver before counts like any other blinker: held through two rights it signals the second, with no chime and `on` latched at turn-in; once the wheel cancels it, the prompt comes back `SIGNAL_OFF_S` later (review3 L1: counting it as no signal chimed a driver who held it up to 3 times, and at 10-15 m logged the turn `unsignalled`; `test_executor_phases.TestBlinkerAfterATurn.test_stalk_held_through_two_rights_signals_the_second`). Known limit: a right 10 m after a right turns in 1.25 s after the first one's done, so a stale stalk that cancels after about 0.2 s leaves it unchimed and logged `unsignalled` (base chimed once at the due tick). A blinker that goes off before turn-in brings the chimes back once it has stayed off `SIGNAL_OFF_S`, 1 s (`executor.py:96-108`). A keep (a fork, a ramp or a 15-45 deg slight turn) is the exception: once the driver's blinker, put on after its prompt fell due, has been on for `KEEP_SIGNAL_S` (1 s), it stays `on`, because the keep's blinker goes off as the car moves over. The ladder's keep onto La Jolla Village Drive (r4 OSM) was signalled for 2.1 s, chimed again 0.53 s before turn-in and logged `unsignalled` without this. A blinker already on as the prompt falls due (a lane change's tail, the stalk of a turn just done) or a shorter blink does not latch it: latching on any blinker since the prompt silenced a keep's whole prompt after a lane change (review5 F1; `test_executor.TestSignalPrompt.test_keep_stays_signalled_once_on`). The phone sees the prompt and the driver's answer as `next.signal` (section 3.3). Why: 60 s stopped at a red inside the prompt zone chimed 19 times (research, `~/turnpilot_data/research/integ/blinker/probe_prompts_out.txt`) and a 5 mph crawl 5 or 6 times. Gating repeats on the executor's stopping verdict instead silenced the whole deceleration for a red, and latching `on` at the due tick silenced the prompt for a stalk that cancelled itself a moment later, such as a right's stalk as the prompt of the next right fell due (`test_executor.TestSignalPrompt`, `test_executor.py:548-829`; `test_executor_phases.TestBlinkerAfterATurn.test_stalk_of_the_last_right_does_not_silence_the_next`). The 1 s debounce departs from "repeats resume when the blinker goes off". The driver of the ladder's 874 s right on track 14-15 (r4) let the stalk off for 0.55 s about 36 m before turn-in and put it straight back, and without the debounce that drew a chime (`test_brief_gap_in_a_held_signal_is_not_chimed`, `test_executor.py:624`). On the car the state still follows the stalk with no delay; status writes a change of the state alone at most once a second (section 3.3). The cap mirrors a lane request's 4 chimes (`LANE_CHIMES`, `executor.py:182`), and steady approaches from 15 to 45 mph chime 3 times, as at fae631d6e (review measurement). |
| D22 | An opposite blinker near a turn | Decided (12-17; the carry window revised the same day after review3 M1): an opposite blinker held `OVERRIDE_S` (0.15 s) in `turnZone` before commit is `driverOverride`: the maneuver is skipped and a reroute requested. One already on when the zone begins counts too, as at fae631d6e. The exception is the carried stalk: a blinker on the side of the maneuver that last ended `done`, on without a break since that done, is ignored until `CARRY_S` (3 s) after the done, or while under `CARRY_M` (10 m) driven since it, but never past `CARRY_MAX_S` (4 s) (`executor._carried`, `_override`; `executor.py:116-129,521-529,1095-1101`; the done and its side are stamped in `_done` and `_taken`, `executor.py:814,1206`). Above 3.3 m/s the window is 3 s; from 2.5 m/s down, a standstill included, it is 4 s. A blinker on the other side is never carried: a driver who moves the stalk from right to left during a right signals away from a right that follows. Once the carried stalk goes off, the next on is the driver's; still on past the window, it is a signal. Hazards never count, and after commit nothing does. Why: a Toyota stalk cancels itself only as the wheel comes back, 0-2 s after the executor marks the turn done (2.9 m at the 1.44 m/s crawl out of a sim turn), so a left 20-40 m after a signalled right was skipped as "signalled away". The first fix ignored every blinker already on as the zone began, which also ignored a driver who signalled away 50-250 m out and held the stalk (`test_executor.TestPrompt.test_opposite_signal_before_the_zone_overrides`, `test_executor.py:508`). The second ignored a blinker on either side until both 3 s and 10 m had passed. 10 m took 6.9 s at the crawl, so a left 30 m after a right committed inside it against the driver's held right stalk, and a right 20 m after a right was pulsed although the driver had moved the stalk to left during the first (review3 M1; `test_executor_phases.TestBlinkerAfterATurn`, `test_executor_phases.py:386-518`). A car standing past the done keeps the stalk carried only to 4 s: past that, a stalk still on counts, and an opposite-side maneuver whose zone has begun is skipped. Known limit: a turn that commits inside the window is kept with the last turn's stalk still on. With the right's stalk held on, a left 20 or 22 m after a right is pulsed (it commits 1.25 s and 2.65 s after the right's done), and one 25, 27, 30, 35 or 40 m after it is skipped 4.2 s after the done (review measurements on the `test_executor_phases` pair geometry; the 30, 40 and 60 m skips are `test_stalk_held_past_the_window_is_an_override`). |
| D23 | What the device calls itself | Decided (12-17): lowercase "turnpilot", like sunnypilot's own lowercase wordmark, on the comma four home title, the comma 3X home header, the screensaver, the comma four offroad page, the startup alert and the update alert. The comma 3X pairing screen names the companion app, and both pairing screens say to type the code in the app, since the companion app has no QR scanner (U22-U29). `version.h`, the Bluetooth name, params, onboarding and terms text and `alerts_offroad.json` keep sunnypilot's text (`openpilot/turnpilot/tests/test_lfs_guard.py:12-17,226-284`); the phone's BLE status, the API, athena and the logs read the version (research). No image changes, so nothing new falls under the LFS rule. Five of the strings go through `tr()` and have no entries in `openpilot/selfdrive/ui/translations/*.po`: `tr("turnpilot Unavailable")` (U26), the comma 3X pairing steps "Open the companion app and tap Pair comma", "Type {} in the app" and "Type the code in the app" (U28), and the comma four title "type in app" (U29). A UI set to another language shows those lines in English. The pairing strings they replace had no entries either, but sunnypilot's "sunnypilot Unavailable" has entries in 14 of the translation files there, so U26 is the one line that loses its translation. That is an accepted fork limitation: the `.po` files stay as sunnypilot ships them. |
| D24 | Routing and search for the app's first drives | Decided (12-17): the companion app routes on the public FOSSGIS Valhalla server (`POST https://valhalla1.openstreetmap.de/route`, no account or key) with the body `valhalla_route.request()` builds (`valhalla_route.py:31-41`), and searches with komoot's public Photon server for typeahead, Nominatim only on submit. The endpoint is a setting. Stadia Maps or a self-hosted server is only an explicit choice, never a silent failover (no-fallbacks rule). CONTRACT.md (Hosted Valhalla; Destinations, previews and geocoding) holds both recipes and the usage obligations. Why: neither needs an account, Valhalla's `format=osrm` answer is a document the car drives (D1), and the one live request on the demo route (`openpilot/tools/turnpilot/tests/fixtures/README.md`) converts to a shape 3 document that parses and passes `check_fixture` (research). Both public servers are best-effort and for light, personal use; an app for other drivers needs its own servers. The Photon recipe and the reroute form are unverified live. On-phone Valhalla with offline tiles (valhalla-mobile) comes later. Supersedes D5 for the app. |
| D25 | Routes too big for one document | Decided (12-17): the phone may prune each osrm step's intersections to its first and those within 80 m of the step's end (the car reads only those: the 60 m `OPENING_WINDOW` plus a 20 m margin), puts the inner `id` on every gz wrapper, and refuses loudly a trip still over 60,000 bytes wrapped. There is no multi-document leg handoff. `phone.py` prunes every Valhalla route, checks the document as it will be sent, and refuses one whose pruning would change the car's parse (`phone.py:69-72,257-265,284-321,332-375`). The document as sent is the gate: the car's limits count it, not the router's steps, so the lossless comparison reads the router's steps with the 5,000-intersection count lifted, and a route whose unpruned steps list more than 5,000 intersections is sent once its pruned document fits (`test_phone.TestPrune.test_route_over_the_intersection_cap_only_before_pruning_is_sent`, `test_phone.py:597`). Why: pruning is lossless on every osrm fixture (`test_phone.TestPrune`, `test_phone.py:504-643`). It cuts the Plano fixture from 71,241 to 23,041 bytes and its gz wrapper from 11,685 to 5,585 (measured on this tree), and cut a Valhalla route's gz wrapper by 41-72% on eight routes (research: six of them on local tiles, outside the tests), so one document holds roughly 100-130 km of dense suburban route. Before this, `phone.py` parsed the document unwrapped, so it refused every Valhalla route over 60,000 bytes unwrapped (`osrm_doc` at fae631d6e). |
| D26 | Which TurnPilot keys a phone or sunnylink may write | Decided (12-17): of TurnPilot's keys, only `TurnPilotRoute` and `TurnPilotPhone`, plus `NavigationEnabled`. U20 blocks `TurnPilotModelStatus`, `TurnPilotNavMigrated` and `TurnPilotNnlcMigrated` as well as `TurnPilotNavStatus` (`params_guard.py:23-26`), for BLE `params.set` and sunnylink `saveParams` alike; reads stay allowed (`openpilot/turnpilot/tests/test_params_guard.py`). Why: modeld's desire helper is the only writer of `TurnPilotModelStatus` and navd acts on it (section 5.6), `TurnPilotNavMigrated` gates navd's start and its one-time migration (`process_config.py:135-136`, `navd.py:153-158`), and `TurnPilotNnlcMigrated` gates navd's one-time NNLC flip (`navd.py:176-197`). A remote write could hide a failed memory clear or re-run a migration over the user's own settings. |
| D27 | How the build gets onto the comma | Settled (12-17): installer URL `kaileh57/master`. Kellen approved a public mirror, `github.com/kaileh57/openpilot`, holding `master` only. On the development Mac, `origin` has both push URLs, and `.git/hooks/pre-push` refuses any other branch to the mirror, because v1 commas (installed from `kaileh57/turnpilot`) track the branch `turnpilot` at that address. The mirror replaced the old-name redirect to `kaileh57/turnpilot-v1`, so v1 commas get no more updates: their check fails, and after 27 onroad hours and 84 drives without one they show "connectivity needed" and stop starting (`system/updated/updated.py:34-35,320-321`, `system/hardware/hardwared.py:360`). History before this decision: the SSH install (`docs/turnpilot/INSTALL.md`, Path B) clones `github.com/kaileh57/turnpilot` with the installer's own steps (`openpilot/selfdrive/ui/installer/installer.cc:139,194-199`) and needs no GitHub change, only SSH on a comma that already runs software. The installer URL (Path A, `kaileh57/master`) clones `github.com/kaileh57/openpilot` (research: inferred from the installer service and other forks), which on 2026-12-17 redirected to `kaileh57/turnpilot-v1` (research), so today it would install v1. Open: kaileh57/openpilot must point at this repo for the installer path. Updates then follow the branch on whichever URL installed it, since the installer sets that URL and branch as the clone's origin (`installer.cc:148-149`). The fork never pushes LFS objects, so `test_lfs_guard.py` fails any LFS path that differs from 88990b7f7; a missing object would abort the install and every update (`installer.cc:198-199`). |
| D28 | Where a replacement route starts | Decided (12-17): a replacement that takes over onroad while the route runs (state `active` or `replace_pending`) starts its tracker from the car's position at takeover: the old tracker's `s`, as a point on the old route's path, projected onto the new document (`link.carried_start`, `link.py:331-358`; `Route.start_s`, `link.py:188-190`, used once by `navd._start`, `navd.py:721-730`). The "New route" check compares the maneuver ahead of that point (`link.py:851-854`). Where the new document passes that point more than once within `START_TIE_M` (5 m) of the nearest pass, as a replacement back over the car's own road does, the old route's direction there picks the first pass, in route order, that runs within 45 deg of it (`START_TIE_DEG`), else the first within 90 deg, and the nearest pass stands when none does (`route_doc._start`, `route_doc.py:391-432`, `START_TIE_M` at `:41`). For a replacement parsed with the car's pose, only the part of the new document from 50 m before its parsed start to 50 m past that start plus the odometer distance driven since the parse counts (`CARRY_MARGIN_M`, `link.py:62`), so the same street driven twice the same way keeps the pass the parse chose. The same tie rule picks a parsed route's own start from the car's heading. The 45 deg tier is for a loop back through the car's crossing: with only the 90 deg rule, a pass 70 deg off the heading took the car over a later pass 20 deg off (review4 F5; `test_route_doc.TestRejects.test_loop_back_through_the_crossing_joins_the_pass_along_the_heading`). Where an out-and-back route overlaps itself at the car, float noise used to pick the leg, and picking the return leg refused the route `startsBehind` 22% of the time; the car now joins the leg its heading runs along (review3 L2). A route that passes the car once starts where it did, byte for byte over 6795 demo and Google poses (review measurement). A reroute answer, a route that takes over after a suspension, and a takeover without a usable `s` (off route, `s` or `s_std` not finite, no progress) or whose point the new document refuses keep the document's own start, the car's projection when it was parsed: the old `s` may then lie on a road the car has left. Why: a replacement parsed 5 m before a committed right and released 37 m past it started its tracker at 295 m with the car at 337 m. The tracker recovers on the first fix when one arrived in the last 2 s, but with no fix in that window the turn already taken lay ahead of the stale start: a false `startsBehind` skip ("Turn skipped: too close at start") and reroute, and "New route" named that turn (review measurement: parsed at 295.4 m, taken over 37.2 m past the vertex with the car at 337.4 m; `test_navd_integration.TestClosedLoop.test_replacement_starts_where_the_car_is`, `test_navd_integration.py:594`; `test_link.TestCarriedStart`, `test_link.py:682-768`). A replacement that went back over the car's own road started on the return leg, at 450-580 m with the car at 20-200 m on the way out (review3 M2; `test_link.TestCarriedStart.test_out_and_back_replacement_starts_on_the_leg_the_car_drives`, `test_takeover_stays_near_where_the_replacement_was_parsed`; `test_route_doc.TestRejects.test_out_and_back_joins_the_leg_along_the_heading`). |

## 1. What gets built

The phone (the companion app, with `openpilot/tools/turnpilot/phone.py` standing in for it on the bench) does search, routing, rerouting, voice and the map. It writes a route document into a new param, `TurnPilotRoute`. The car has no router and never calls Mapbox.

A new `navd` (`openpilot/turnpilot/nav/navd.py`) replaces stock navd in the manager's `navd` slot. Stock navd is never imported. The new `navd` does five things:

- validates the document, in a worker thread so the 20 Hz loop never blocks on a parse;
- tracks progress at 20 Hz from fused GPS plus `vEgo` odometry;
- decides every maneuver (pulse, commit, skip, done);
- publishes stock `navInstruction` and `navRoute`, so stock mapsd and the mici panel keep working;
- publishes a typed intent message on the reserved `customReserved19` service.

Intent reaches the driving model only through the 8-wide desire pulse. A `DesireHelper` subclass is swapped in by one import line in each modeld runner, plus one line that lets it clear turn memory before `model.run`. The subclass also finishes a committed maneuver on its own if navd stops (section 5.9). Turn speed reaches the planner as one new `LongitudinalPlanSource`. Alerts go through `longitudinalPlanSP.events`, which selfdrived already merges (`selfdrived.py:279`).

TurnPilot never disengages openpilot. Its failures are navigation handbacks or take-control warnings, and a dead navd or mapsd no longer raises `processNotRunning` (one-line hunk at `selfdrived.py:157`).

The car reports back through a status param, `TurnPilotNavStatus`, whose names follow the companion's `CarLive` and `Guidance`. Every transport carries the contract unchanged:

- BLE `params.set`/`params.get` (no diff under `ble/`);
- sunnylink `saveParams`/`getParams`;
- `Params().put` in tests;
- `ssh` for the bench.

Upstream cost: 22 upstream files, with 152 lines added and 21 removed against 88990b7f7 (`git diff --numstat 88990b7f7` on the working tree, outside `openpilot/turnpilot`, `openpilot/tools/turnpilot` and `docs/turnpilot`), 94 of the added lines in `custom.capnp`. The count leaves out the five `openpilot/common/tests/fixtures/qrcode_*.npz` files the listing also shows: their bytes equal 88990b7f7's (`git hash-object --no-filters`), and only the LFS clean filter makes them look changed. Fourteen files carry the navigation hunks (U1-U21). Eight carry one-line UI text changes for the device brand and the pairing text (U22-U29, D23). There are no hunks in `desire_helper.py`, `log.capnp`, stock `navd.py`, `mapsd.py`, `controlsd.py`, driver monitoring, or anything under `ble/`. The one controls hunk is in sunnypilot's `controlsd_ext.py` (U18), and the one car-events hunk is in sunnypilot's `car_specific.py` (U19).

## 2. Architecture and files

```
phone / phone.py --params.set--> TurnPilotRoute, TurnPilotPhone (JSON params)
                 <--params.get-- TurnPilotNavStatus (written on transitions + 60 s refresh)
                                       |
gpsLocationSP | gpsLocationExternal | gpsLocation, carState, carControl, controlsState,
modelV2, longitudinalPlan, radarState, deviceMotion, deviceState, managerState,
selfdriveState, longitudinalPlanSP; params TurnPilotModelStatus (from modeld)
                                       v
                 navd (openpilot/turnpilot/nav/navd.py): 20 Hz onroad and offroad, parse worker thread
   |-- navInstruction 1 Hz, navRoute (<= 5,000 points) on change + every 10 s, and every 1 s for 10 s after
   |   managerState shows mapsd start (a msgq subscriber misses what was sent before its first read) --> stock mapsd, mici NavigationPanel
   |-- customReserved19 (TurnPilot intent, 20 Hz)
   |       |--> modeld / modeld_v2: TurnPilotDesireHelper --> desire pulse, lane change, turn memory clear,
   |       |                                                  local finish if intent stops; writes TurnPilotModelStatus
   |       |--> plannerd: NavSpeed in LongitudinalPlannerSP --> turnPilot target, a_cruise_min, events_sp
   |       |    (own readers: intent, managerState, selfdriveState)
   |       |                                                     --> selfdrived: alerts, soundd chimes
   |       |--> controlsd: controlsd_ext blinker-pause exemption on the side TurnPilot owns
   |       \--> selfdrived car events: stock resumeRequired hidden while holdPrompt is set (U19)
   |-- customReservedRawData0: accepted OSM route as the compact step model, in parts of <= 60,000 bytes
   \-- NavDestination mirror {tpRouteId} only (stock panel gate, ui_state.py:103,275)
```

Every `pm.send` in navd goes through `outputs.safe_send`, which refuses any serialized message over 80,000 bytes and reports `fault` with cause `msgSize`. msgq aborts the whole process with a C assert when one message exceeds a third of its queue (`msgq_repo/msgq/msgq.cc:246`), and `navRoute`, `customReservedRawData0` and `customReserved19` all use the 250 KB SMALL queue (`services.py:9,56,110`), so the hard limit is about 85 KB.

### 2.1 New files (our namespace)

| Path | Role |
|---|---|
| `openpilot/turnpilot/nav/route_doc.py` | `parse(raw) -> RouteDoc \| Control \| Reject(cause)`. Handles v0, v1, osrm and gz documents, precision 5 and 6. Rejects a gz document whose decompressed size exceeds 1 MB (cause `size`). |
| `openpilot/turnpilot/nav/adapters.py` | Converts app steps and OSRM/Valhalla steps to the internal step model. Synthesizes banners. Maps internal maneuvers to Mapbox type/modifier pairs for `navInstruction`. |
| `openpilot/turnpilot/nav/maneuvers.py` | `derive(doc) -> [Maneuver(s, kind, side, theta, R, v_turn, manual, lanes, lane_count, openings)]` |
| `openpilot/turnpilot/nav/position.py` | Position-source abstraction plus a 1-D along-route filter carrying `s_std`, with its own projection around the predicted `s` (section 5.1). |
| `openpilot/turnpilot/nav/lanes.py` | Lane index counted from the right road edge, the lane-validity rules, and the curb-side vision anchor detector (section 5.5). |
| `openpilot/turnpilot/nav/executor.py` | Per-maneuver state machine, pulse schedule, red veto, skip test, response check, done and clear, exits from `executing`, lane requests, undershoot and over-rotation detectors. |
| `openpilot/turnpilot/nav/resume.py` | The `wants_go` predicate for the "Car holding: press RES when clear" prompt (section 5.10). |
| `openpilot/turnpilot/nav/speed_model.py` | Copy of the stock cruise law (`get_cruise_accel`, jerk table) and the corner-speed formula, used by the skip test and by NavSpeed. It imports `ACCEL_MAX` from `opendbc.car.interfaces` and copies the jerk table, because importing `longitudinal_planner.py` would pull the acados MPC into navd (`longitudinal_planner.py:13`). A parity test compares both against the stock module. |
| `openpilot/turnpilot/nav/link.py` | Status writer, phone presence, reroute request and answer, `NavDestination` mirror and removal rule, expiry, onroad replacement rule. |
| `openpilot/turnpilot/nav/providers.py` | The provider gate: `EXECUTABLE_PROVIDERS`, the `ALLOW_GOOGLE_ROUTES = False` constant (D1), and `withhold(doc)`, the section 4 withholding rules used when the gate is open. |
| `openpilot/turnpilot/nav/outputs.py` | `navInstruction`/`navRoute` in the stock schema, `navRoute` simplification (Douglas-Peucker at 1 m, splitting at the middle point once its work passes 8 × n log2 n point distances, then a window around progress if still over 5,000 points), the RawData0 step-model log, `safe_send`. |
| `openpilot/turnpilot/nav/navd.py` | Main loop. Catches every per-tick exception and reports `fault` rather than dying. Parses documents in a worker thread. Runs the one-time `NavigationEnabled` migration. |
| `openpilot/turnpilot/nav/tuning.py`, `nav/profiles/*.json` | Per-model constants keyed by `ModelManager_ActiveBundleChestnut` and `ChestnutActive`, reloaded when `modelV2.big` flips. WP3 writes the skeleton with a provisional profile. |
| `openpilot/turnpilot/nav/CONTRACT.md`, `nav/schemas/{route,status,phone}.v1.json` | The phone contract and JSON Schemas shared with the app, including the provider rule, geocoder limits and iOS rules (section 4). |
| `openpilot/turnpilot/intent.py` | `IntentReader`: its own conflated `SubMaster(['customReserved19'])`, updated with `sm.update(0)` so it never blocks its host loop, freshness from `recv_time` (never `alive`/`freq_ok`, which SIMULATION fakes: v1 lesson). |
| `openpilot/turnpilot/desire.py` | `TurnPilotDesireHelper(DesireHelper)`, including the local finish when intent stops (section 5.9) |
| `openpilot/turnpilot/modeld_hooks.py` | `clear_turn_memory(runners)` for each queue layout; de-duplicates runners and skips `None` |
| `openpilot/turnpilot/blinker.py` | `blinker_view(car_state)`: the CarState proxy that hides the blinker on the side TurnPilot owns, used by the desire helper and by U18. It never raises: a failed build or read gives the raw `carState` for that frame and is logged (DRV-2) |
| `openpilot/turnpilot/nav_speed.py` | `NavSpeed`: target, decel clip, event relay, stale-intent handling (section 5.9) |
| `openpilot/turnpilot/events.py` | `TP_EVENTS_SP`, priorities and the per-event alert-text callbacks |
| `openpilot/turnpilot/assets/sounds/tp_prompt.wav`, `tp_skip.wav`, `tp_handback.wav`, `.gitattributes` | Three chimes, 48 kHz mono int16, generated by `openpilot/tools/turnpilot/make_sounds.py` (stdlib `wave` plus numpy; v1's generator imported scipy, which is not in the venv). The scoped `.gitattributes` holds `*.wav -filter -diff -merge -text`, which overrides the root LFS rule (checked with `git check-attr` on a scratch repo), so the chimes are plain git blobs and never touch sunnypilot's Hugging Face LFS bucket. |
| `openpilot/tools/turnpilot/` | `phone.py`, `valhalla_route.py`, `google_fixture.py`, `track_to_doc.py`, `check_fixture.py`, `desire_probe.py`, `replay_follow.py`, `replay_nav_model.py`, `replay_planner.py`, `play_sounds.py`, `offline.py`, `green.py`, `baseline_failures.txt`, `ble_golden.py`, `golden_status.py`; still to write: `calibrate/` (WP14), `ble_link.py` (WP15) |
| `openpilot/turnpilot/**/tests/` | Unit and contract tests, plus fixtures `app_v0.json` and `demo_gps.json` (a GPS extract of the public demo route, so WP4 needs no LogReader). Fixtures are JSON only: `*.npz` and `*.png` also fall under the root LFS rule. |
| `docs/turnpilot/BLE_PHONE.md` | The BLE link spec for the app's Kotlin developer: when the radio is on, the pairing UI, GATT, framing, CPace pairing, Noise KK resume, records, JSON-RPC, the TurnPilot session and telemetry (WP15). |
| `openpilot/tools/turnpilot/ble_golden.py`, `openpilot/tools/turnpilot/tests/fixtures/ble/`, `openpilot/tools/turnpilot/tests/test_ble_golden.py` | Golden BLE vectors from the real `session.Engine` with injected randomness (transcripts with an RSA and an EC car identity, and vectors per primitive). The identities come from the JSON, not from key files: the EC key from a documented seed, the RSA key from `golden_rsa.json`'s `inputs.car_identity_pem`, its only copy (`ble_golden.identity`, `ble_golden.py:60-73`). The repo's `.gitignore` drops `*.pem`, so the fixtures dir holds no `.pem`, and a test regenerates the vectors from the committed files alone (`test_regenerates_from_the_committed_files_only`, `test_ble_golden.py:47`). The test regenerates them byte for byte, replays the stored phone frames, and runs an independent client written from BLE_PHONE.md against the real engine (`test_ble_golden.py:1-9`). |
| `openpilot/tools/turnpilot/golden_status.py`, `openpilot/turnpilot/nav/tests/fixtures/status/`, `openpilot/turnpilot/nav/tests/test_golden_status.py` | 62 `TurnPilotNavStatus` documents written by the real navd on a simulated clock, one per situation the app handles, named in the directory's README. The test regenerates them byte for byte and validates each against `status.v1.json` (`test_golden_status.py:1-14`, WP19). |
| `openpilot/tools/turnpilot/tests/fixtures/fossgis_demo.request.json`, `fossgis_demo.response.json`, `README.md` | The FOSSGIS Valhalla request `phone.py` sends for the demo route, and the server's one live answer to it (2026-12-17), under ODbL like the OSM fixtures (D24). |
| `openpilot/turnpilot/tests/test_params_guard.py` | U20 as a phone meets it: BLE `params.set` through the real `Rpc` and `Params` refuses the four car-written keys and passes the three the phone writes (D26). |
| `openpilot/turnpilot/tests/test_lfs_guard.py` | Ship guards: no LFS path differs from 88990b7f7, in HEAD or in the index, and the device brand literals (D23, D27). |
| `docs/turnpilot/INSTALL.md` | The owner's guide: install, Prius setup, pairing, the optional eSIM and the checks before the first drive (D27). |
| `openpilot/turnpilot/nav/tests/fixtures/osm/` | `demo_osm.doc.json` (from `scratchpad/understand/osrm_demo.json`) and `valhalla_plano.osrm.json` (from `scratchpad/understand/extrouting/vh_tl_false.json`), trimmed to one route corridor, with a `LICENSE` stating they are © OpenStreetMap contributors under ODbL 1.0 and excluded from the repo's MIT grant |

### 2.2 Upstream hunks

| # | File and line | Change | Lines |
|---|---|---|---|
| U1 | `openpilot/system/manager/process_config.py:135` | `PythonProcess("navd", "openpilot.turnpilot.nav.navd", lambda started, params, CP: params.get_bool("NavigationEnabled") or not params.get_bool("TurnPilotNavMigrated"))`. navd also runs offroad, at the same 20 Hz, so it can acknowledge a route sent while parked and its intent never reads as stale to plannerd at drive start or shutdown (K7); it reads the params at 2 Hz either way. The second clause starts navd once on installs that stored `NavigationEnabled = "0"`, so navd can run the migration (section 2.3). mapsd (`:137-139`) runs only with its `navigation` gate (`:65`) and `NavDestination` set (DRV-4): with a route or a bare destination loaded, when the mici panel can show it. | 5 |
| U2 | `openpilot/common/params_keys.h:143` | `NavigationEnabled` default `"0"` becomes `"1"` (no features off). The manager writes defaults only for unset keys (`manager.py:57-61`), so U3's migration key covers existing installs. | 1 char |
| U3 | `params_keys.h`, before `};` at `:314` | `// turnpilot` block with six keys (`params_keys.h:315-321`, section 2.3), behind a blank line | 8 |
| U4 | `openpilot/cereal/custom.capnp:522-523` | Fill `CustomReserved19` with the intent struct. Name and ID unchanged. | ~50 |
| U5 | `custom.capnp`, after `bigModelReady @25` (`:362`) | `tpNavInfo @26` through `tpNavTakeControl @30` | 5 |
| U6 | `custom.capnp`, after `promptSingleHigh @32` (`:114`) | `tpPrompt @33`, `tpSkip @34`, `tpHandback @35`. soundd reads `alertSound.raw` (`soundd.py:163`), and stock `AudibleAlert` stops at 11 (`log.capnp:833-850`), so these values cannot collide with a stock sound. | 3 |
| U7 | `custom.capnp`, after `speedLimitAssist @3` (`:308`) | `turnPilot @4` | 1 |
| U8 | `openpilot/cereal/services.py`, after `:98` | `"customReserved19": (True, 20., 10),` | 1 |
| U9 | `openpilot/selfdrive/modeld/modeld.py:42` | `from openpilot.turnpilot.desire import TurnPilotDesireHelper as DesireHelper` | 1 |
| U10 | `modeld.py`, before `:439` (`mt1 = time.perf_counter()`, ahead of `model.run` at `:443`) | `DH.before_run(sm, (model,))`. `sm` already carries `carState` and `controlsState` (`modeld.py:326-327`). | 1 |
| U11 | `openpilot/sunnypilot/modeld_v2/modeld.py:37` | the same import alias | 1 |
| U12 | `modeld_v2/modeld.py`, before `:480` (ahead of `model.run` at `:484`) | `DH.before_run(sm, (model, small_model))` | 1 |
| U13 | `openpilot/sunnypilot/selfdrive/controls/lib/longitudinal_planner.py` | import; `self.nav_speed = NavSpeed(CP)` and `self.tp_a_cruise_min = 0.` after `:48`; `self.nav_speed.update(sm, self.events_sp)` after `:99`; a `turnPilot` entry in the targets dict (`:78-83`) plus one line after `:86` setting `tp_a_cruise_min` | ~6 in 4 hunks |
| U14 | `openpilot/selfdrive/controls/lib/longitudinal_planner.py`, after `:90` | `a_cruise_min = min(a_cruise_min, self.tp_a_cruise_min)` | 1 |
| U15 | `openpilot/sunnypilot/selfdrive/selfdrived/events.py`, after `:259` | `from openpilot.turnpilot.events import TP_EVENTS_SP` and `EVENTS_SP.update(TP_EVENTS_SP)` | 2 |
| U16 | `openpilot/selfdrive/ui/soundd.py:39-43` (`sound_list_sp`) | three entries with relative names such as `"../../../turnpilot/assets/sounds/tp_prompt.wav"`. soundd opens `BASEDIR + "/openpilot/selfdrive/assets/sounds/" + filename` and asserts mono, 16-bit, 48 kHz (`soundd.py:100-106`), so the name resolves to `openpilot/turnpilot/assets/sounds/`. | 3 |
| U17 | `openpilot/selfdrive/selfdrived/selfdrived.py:157` | `self.ignored_processes = {'mapd', 'navd', 'mapsd'}` | 1 (changed) |
| U18 | `openpilot/sunnypilot/selfdrive/controls/controlsd_ext.py:59` | `if self.blinker_pause_lateral.update(blinker_view(sm['carState'])):`, plus an import | 2 |
| U19 | `openpilot/sunnypilot/selfdrive/car/car_specific.py`, before `return events_sp` at `:51` | `if events.has(EventName.resumeRequired) and tp_hold_prompt(): events.remove(EventName.resumeRequired)`, plus an import. sunnypilot already removes the same event for interceptor cars at `:48-49`. | 3 |
| U20 | `openpilot/sunnypilot/sunnylink/athena/params_guard.py`, in `BLOCKED_PARAMS` (`:23-26`) | `"TurnPilotModelStatus"`, `"TurnPilotNavMigrated"`, `"TurnPilotNavStatus"` and `"TurnPilotNnlcMigrated"`: BLE `params.set` (`ble/rpc.py:230`, through `_check_keys` at `:202-205`; `params.get` does not check it) and sunnylink `saveParams` (`sunnylinkd.py:237`) refuse them. Only navd writes the status a restarted navd reads back and the two migration flags, and only modeld's desire helper writes its model status (D26). | 4 |
| U21 | `openpilot/common/params_keys.h:225` | `NeuralNetworkLateralControl` default `"0"` becomes `"1"` (D20). As with U2, the manager writes defaults only for unset keys, so navd's one-time NNLC flip (`TurnPilotNnlcMigrated`) and its fill at start and at each drive's end (section 2.3) cover existing installs and the UI's removal. | 1 char |
| U22 | `openpilot/selfdrive/ui/sunnypilot/mici/layouts/home.py:26` | comma four home title `"sunnypilot"` becomes `"turnpilot"` (D23) | 1 |
| U23 | `openpilot/selfdrive/ui/sunnypilot/layouts/home.py:54` | comma 3X home header: `brand = "turnpilot"` | 1 |
| U24 | `openpilot/system/ui/sunnypilot/widgets/screen_saver.py:34` | screensaver text, on by default: `"turnpilot"` | 1 |
| U25 | `openpilot/selfdrive/ui/mici/onroad/augmented_road_view.py:194,209,213,219` | comma four offroad page: "to use turnpilot", "turnpilot starting", "turnpilot can't start" | 4 |
| U26 | `openpilot/selfdrive/ui/onroad/alert_renderer.py:54` | startup alert: "turnpilot Unavailable" | 1 |
| U27 | `openpilot/selfdrive/ui/mici/layouts/offroad_alerts.py:383` | update alert: `"turnpilot {version} ({date}) is ready to install."` | 1 |
| U28 | `openpilot/selfdrive/ui/sunnypilot/layouts/settings/connect_phone.py:181-182` | comma 3X pairing instructions: "Open the companion app and tap Pair comma", was "Open the sunnylink app and tap Connect phone"; "Type {code} in the app" ("Type the code in the app" before a window opens), was "Scan the QR code on the right, or type {code}". The companion app has no QR scanner: its **Pair comma** sheet takes the typed code. The QR stays drawn. Pairing text, not brand. | 2 |
| U29 | `openpilot/selfdrive/ui/sunnypilot/mici/layouts/connect_phone.py:155` | comma four pairing title while a code shows: "type in app", was "scan or type". The QR stays drawn. Pairing text, not brand. | 1 |

Notes on these hunks:

- **Planner ordering.** The stock planner calls `LongitudinalPlannerSP.update` at `longitudinal_planner.py:56`, before `update_targets` at `:90`. NavSpeed therefore reads intent and raises its events first, and its command is used in the same frame.
- **NavSpeed and partial `sm` dicts.** The longitudinal maneuver suite drives the real `LongitudinalPlanner.update` with a plain dict that has no `selfdriveStateSP` and no SubMaster attributes (`openpilot/selfdrive/test/longitudinal_maneuvers/maneuver.py:96-111`). NavSpeed reads intent through its own `IntentReader`, and `managerState` and `selfdriveState` through its own SubMasters. From the planner's `sm` it reads only `carState.vEgo`, and only while it tracks a committed maneuver; otherwise it never touches `sm`.
- **Re-sync conflicts.** The enum appends (U5-U7) conflict on every re-sync where sunnypilot also appends. Those conflicts are loud and fixed by renumbering. U9-U12 sit in comma's most-churned files, at one line each.
- **Why the service keeps the name `customReserved19`.** `messaging.new_message(name)` initializes the `log.capnp` union field of that name, so the service key must match the field. Keeping the field name saves a `log.capnp` hunk. It also keeps sunnypilot's `validate_sp_cereal_upstream.py` CI check passing: the union variant already exists upstream at `log.capnp:2676`. The code uses one constant, `TP_INTENT = 'customReserved19'`.
- **UI text hunks (U22-U29).** Each is one string literal in a file sunnypilot edits often (two lines in U28), so a re-sync conflict there is loud and is resolved by keeping TurnPilot's text. `test_lfs_guard.TestDeviceBrand` fails if a re-sync brings a sunnypilot literal back, and `test_pairing_copy_matches_the_app` fails if either pairing screen asks the owner to scan (`test_lfs_guard.py:226-284`). The strings wrapped in `tr()` (U26, U28, U29) have no translations, an accepted fork limitation (D23).
- **Mac versus device builds.** Python loads the `.capnp` files at import (`openpilot/cereal/__init__.py`), but Python `Params` is a ctypes wrapper over `libparams_c` (`params.py:35`) with `params_keys.h` compiled in (`openpilot/common/params.cc:11`). After U2 or U3, `Params().put('TurnPilotRoute', ...)` raises `UnknownKeyName`, and BLE refuses the keys as "unknown param" (`rpc.py:198-211`), until the library is rebuilt. Every rung on the Mac therefore runs `scons -j$(sysctl -n hw.ncpu) openpilot/common openpilot/cereal` after U2, U3, U8 or U21, and a full `scons` before anything uses the C++ replay tool or loggerd, which include the generated `services.h` (`openpilot/tools/replay/replay.cc:7`, `openpilot/system/loggerd/loggerd.h:7`). R1 asserts the build is fresh. The device build regenerates everything as part of the normal scons build.

### 2.3 Params

| Key | Flags | Writer | Why |
|---|---|---|---|
| `TurnPilotRoute` | `CLEAR_ON_MANAGER_START \| DONT_LOG`, JSON | phone; navd removes it on arrival, cancel or expiry, only while it still holds a document navd has read (compare-and-remove by content, NAV-9). After refusing a document, navd writes back the document it keeps, or removes the refused one when it keeps none (section 3.2). | Not offroad-cleared: a chestnut load failure forces an onroad cycle (`modeld.py:306-310`, `modeld_v2/modeld.py:325-329`) that clears offroad-flagged keys (`manager.py:149-150`). `DONT_LOG` keeps up to 60 KB of route geometry out of each segment's `initData` (`logger.cc:58-66`). |
| `TurnPilotNavStatus` | same | navd, its only writer | Written on transitions and refreshed every 60 s. `Params.put` is non-blocking by default (`params.py:172-176`). A restarted navd reads it back (section 3.7), so BLE and sunnylink refuse writes to it (U20); reads stay allowed. |
| `TurnPilotPhone` | same | phone | A hello written on connect and with each route send. No heartbeat. |
| `TurnPilotModelStatus` | `CLEAR_ON_MANAGER_START`, JSON | the desire helper in modeld | `{layout, q, big, clear_seq_applied, clear_ok, local_finish, clear_seq_baseline}` (`clear_seq_baseline`: the `clearSeq` of the first intent the helper followed, so navd does not count a clear published before this modeld started as unapplied), written non-blocking (an async write, `params.cc:229-233`) when the runner layout is first seen, when the runner changes, and after each clear. modeld has no message path to selfdrived (`modeld.py:324` publishes only model services), so navd polls this key at 2 Hz and turns problems into alerts. BLE and sunnylink refuse writes to it (U20, D26). |
| `TurnPilotNavMigrated` | `PERSISTENT`, BOOL | navd | Set once after navd writes `NavigationEnabled = true` on an install that stored `"0"` before TurnPilot (`navd.migrate`, `navd.py:154-159`). After that, the user's own setting holds. BLE and sunnylink refuse writes to it (U20, D26). |
| `TurnPilotNnlcMigrated` | `PERSISTENT`, BOOL | navd | Set once, the first time navd sees a car NNLC runs on (`navd.nnlc_allowed`), after it writes `NeuralNetworkLateralControl = true`, over a stored `"0"` too (`navd.nnlc_on`, `navd.py:186-207`). After that, a `"0"` the owner sets stands. Its own key, apart from `TurnPilotNavMigrated`, so that a device that ran the `NavigationEnabled` migration under an earlier v2 build still gets the flip once. BLE and sunnylink refuse writes to it (U20, D26). |
| `NavDestination` | stock | navd mirrors `{"tpRouteId": "<id>"}` and nothing else | The panel shows only when this key is set (`ui_state.py:103,275`, `augmented_road_view.py:242`), and no running process reads its coordinates. The key is logged into `initData` (no `DONT_LOG`, `params_keys.h:142`), so the mirror carries no latitude or longitude. A value without `tpRouteId` is a bare destination from athena `setNavDestination` (`athenad.py:773-774`). Removal rule: see below. |
| `NavigationEnabled` | stock, default flipped to `"1"`, migrated once | the phone also sets `true` in the same `params.set` as each route | If navd is off, BLE would accept the route and nothing would read it. The phone treats "the sent id in neither `route.id` nor `route.waiting` within 5 s" as a loud "Car did not take the route". |
| `NeuralNetworkLateralControl` | stock (`PERSISTENT \| BACKUP`, BOOL), default flipped to `"1"` (U21) | navd fills it (see the NNLC paragraph below); sunnypilot's UI and card clear it | NNLC on for the Prius (D20). |

None of the keys use the `SunnylinkLocal` prefix, which BLE refuses (`params_guard.py:30-31`). `TurnPilotModelStatus`, `TurnPilotNavMigrated`, `TurnPilotNavStatus` and `TurnPilotNnlcMigrated` are in `BLOCKED_PARAMS` (`params_guard.py:23-26`, U20); of the keys in this table, the phone writes only `TurnPilotRoute`, `TurnPilotPhone` and `NavigationEnabled` (D26).

**NavDestination removal rule.** The manager clears offroad-flagged keys, `NavDestination` included, as soon as it sees `started` fall (`manager.py:149-150`) and only then writes `IsOffroad` with a blocking flash write (`manager.py:157-158`); `deviceState` arrives at 2 Hz (`services.py:27`). A chestnut retry produces exactly that sequence while the route must survive. navd therefore subscribes to `deviceState` and counts a removal as an athena `clearNavDestination` (route cancelled) only when all of these hold:

- `deviceState.started` was true continuously for the 3 s before the removal;
- it stays true, with `IsOffroad` false, for the 3 s after;
- neither `ChestnutRetry` nor `OnroadCycleRequested` was set in the last 10 s.

Otherwise navd re-mirrors `{tpRouteId}`.

**NavigationEnabled migration.** On start, navd checks `TurnPilotNavMigrated`. If it is unset, navd writes `NavigationEnabled = true` and `TurnPilotNavMigrated = true`. U1's gate starts navd while the migration key is unset, so the process that is gated by `NavigationEnabled` can still run once to turn it on. The phone's `NavigationEnabled: true` in each route send stays as a second path.

**NNLC.** navd turns NNLC on only for a car NNLC runs on: `CarParamsPersistent` names a torque-steered car, and neither `EnforceTorqueControl` nor `LateralJerkTorqueController` is on (`navd.nnlc_allowed`, `navd.py:170-183`). sunnypilot clears NNLC together with either of them (`openpilot/selfdrive/ui/sunnypilot/ui_state.py:181-187`). `navd.nnlc_on` (`navd.py:186-207`) runs at every navd start and at every onroad-to-offroad transition (`navd.py:317,525`), whether or not the car moved. Under those conditions it writes `NeuralNetworkLateralControl = true` where the key is unset, and once per install over a stored `"0"` too, keyed on its own flag, `TurnPilotNnlcMigrated`. A device that ran an earlier v2 build with the Prius seen holds sunnypilot's old default `"0"` and has `TurnPilotNavMigrated` set already, so the flip could not ride on that migration. The flag is set only once such a car has been seen, so a device that has not met the Prius yet keeps waiting, and a `"0"` the owner sets after the flip stands. Three things make the fill necessary. sunnypilot's UI removes the key while no `CarParamsPersistent` exists (`ui_state.py:176-208`), five times a second (`openpilot/selfdrive/ui/ui_state.py:26`). The manager writes defaults back only at its next start (`manager.py:57-61`). card reads the key at drive start, before it writes `CarParams` (`card.py:114,161-169`). A fresh device therefore runs its first drive without NNLC and every later drive with it. An upgraded device with `"0"` stored gets `"1"` at the first navd start or drive end after the Prius has been seen, and card reads it at the next drive's start (`test_navd.TestNnlc`, `test_navd.py:1398-1554`). That needs navd to run: U1's gate starts navd only while `NavigationEnabled` is on or `TurnPilotNavMigrated` is unset (`process_config.py:135-136`), so an upgraded device whose owner switched navigation off never gets the flip (section 11).

### 2.4 Intent message (`CustomReserved19`, service `customReserved19`, 20 Hz)

```capnp
struct CustomReserved19 @0xa4f1eb3323f5f582 {  # TurnPilot nav intent
  version @0 :UInt8;
  routeId @1 :Text;
  state @2 :NavState;            # idle pending active rerouting suspended arrived ended
  desire @3 :Intent;             # none turnLeft turnRight keepLeft keepRight
  pulseSeq @4 :UInt32;           # +1 = send one fresh rising edge
  repulseOk @5 :Bool;            # executor allows Q-6 refresh pulses (approach, < 15 deg turned)
  clearSeq @6 :UInt32;           # +1 = zero the turn channels of the model's desire memory
  laneNeed @7 :Side;             # none left right: the side a nav lane change is requested on
  laneNeedId @8 :UInt32;
  laneOk @9 :Bool;               # lanes.py verdict for laneNeed at this instant
  turnZone @10 :Bool;            # from the turn prompt through executing: a blinker on maneuverSide is a turn signal
  vTarget @11 :Float32;          # m/s command for the turnPilot source; 255 = no cap
  maneuverIdx @12 :Int16;
  maneuverKind @13 :Kind;        # none turn keep manual arrive
  maneuverSide @14 :Side;
  maneuverAngle @15 :Float32;    # deg, signed
  maneuverDistance @16 :Float32; # m to the junction vertex
  phase @17 :Phase;              # pending prepare armed committed executing done skipped missed manual
  vTurn @18 :Float32;
  stopping @19 :Bool;            # red-veto verdict (section 5.7)
  positionStd @20 :Float32;      # s_std, m
  gps @21 :GpsState;             # ok deadReckoning lost
  fault @22 :Bool;               # navd's own tick failures; consumers treat it like stale intent (section 5.9)
  faultCause @23 :Text;
  alerts @24 :List(Alert);       # events for NavSpeed to relay, each with its own text
  requestSeq @25 :UInt32;
  turnInDistance @26 :Float32;   # m from the vertex where turn-in starts; NavSpeed's local finish uses it
  holdPrompt @27 :Bool;          # navd shows "Car holding: press RES when clear"; U19 hides stock resumeRequired

  struct Alert {
    event @0 :UInt16;            # OnroadEventSP.EventName value
    text1 @1 :Text;
    text2 @2 :Text;
  }
  # nested enums NavState, Intent, Side, Kind, Phase, GpsState declared inside the struct
}
```

## 3. Phone-car contract

### 3.1 Transports

| Situation | Phone to car | Car to phone |
|---|---|---|
| In the car, BLE (default) | `params.set {values:{TurnPilotRoute:<doc>, NavigationEnabled:true}}` (`ble/rpc.py:226-239`, type-checked, `block=True`) | `params.get {keys:["TurnPilotNavStatus"]}` (`rpc.py:213-224`), polled at 1 Hz while a trip is active, plus `telemetry.subscribe {"topics":{"trip":{"hz":1},"driving":{"hz":1}}}` for live pose and engagement (`telemetry.py:19-23`). The `topics` wrapper is required: `rpc.py:128` reads `args.get("topics")`, and the flat form gets `-32001` "topics must be an object" (`rpc.py:125-132`). |
| Comma online, BLE down | sunnylink `saveParams` (subject to the onroad replacement rule, section 3.6) | sunnylink `getParams` every 2 s |
| comma connect destination | athena `setNavDestination` writes `NavDestination` | none (the car asks the phone for a route) |
| Desk, replay, sim | `Params().put` under `OPENPILOT_PREFIX` (`phone.py --link local`) | `Params().get` |
| Bench and first car drives | `phone.py --link ssh` runs a one-line `Params().put` on the device | same over ssh |

A JSON param accepts only a JSON object or list over BLE (`params.py:82-91` maps `dict` and `list` to `JSON`), so every document is an object. One BLE message carries at most 65,518 bytes of JSON: the 65,536-byte `SESSION_CAP` (`ble/link.py:21`) is enforced in link reassembly (`session.py:247,309`), less framing. `Rpc.handle` itself has no size check, so contract tests that claim "passes BLE" run through the session harness (WP12).

**Live distances.** Status is written on transitions, not every second. The phone gets live distance by projecting `trip.pose` (1 Hz) onto its own copy of the route. Each status write carries `progress.s` (route meters) so the two stay in step. We will propose a `nav` telemetry topic to PR-2187 upstream (built with the pattern at `telemetry.py:196-207`) that carries the same status document as a push. If it lands, the phone switches from polling to push and the car's logic does not change. No fork hunk is planned under `ble/`.

### 3.2 Route document (`TurnPilotRoute`)

The car parses five shapes. Which of them it executes onroad depends on the provider (section 4, D1).

**1. v0: today's `RouteCodec` output, byte for byte** (`Route.kt:6-21`): `{"steps":[{"line","turn","road","spoken"?,"seconds"?}],"seconds"}`.

- `RouteCodec` uses kotlinx `Json` without `encodeDefaults` (`Route.kt:17-18`), so it omits a step's `seconds` when it is 0 and `spoken` when it is null (`Route.kt:8-10`). The top-level `seconds` has no default (`Route.kt:14`), so it is always written. The parser reads a missing `seconds` as 0 and a missing `spoken` as null. The fixture `app_v0.json` includes a step with neither key.
- `id` is `v0-` plus the first 16 hex digits of SHA-1 over the UTF-8 of every step's `line` joined with `\n`. The phone can compute it from the same fields. Bytes cannot be used: BLE `params.set` hands the car a parsed dict, and `Params` re-serializes it with `json.dumps` (`params.py:88`), so the stored bytes differ from what the phone sent.
- The destination is the last vertex of the last line.
- The provider is `unknown`, because today's app builds v0 from Google Routes. Under D1 the car refuses it onroad (cause `provider`).
- Step *i*'s `turn` happens at the step's first vertex. `RoutePlan.of` places each cue at the joint before decoding the step's line (`RoutePlan.kt:183-190`), and appends `Arrive` itself, so v0 never carries an `Arrive` step.
- `turn` is only `Left`, `Right` or `Ahead`, collapsed by substring (`GoogleApi.kt:84-89`). The car classifies maneuvers from geometry, and the turn word is only a side hint.

**2. v1 envelope.** Every field the car adds is optional, and `RouteCodec` ignores unknown keys (`Route.kt:17`). An app that routes on OSM sends its steps in this envelope with `provider: "valhalla_osrm"`.

```json
{"v":1,"id":"uuid","seq":7,"answers":12,"parent":"uuid-old","created_ms":0,
 "provider":"valhalla_osrm|google_routes_v2|sim|fixture_osm|fixture_google",
 "precision":5,"origin":{"lat":0,"lon":0,"heading":181},"destination":{"lat":0,"lon":0,"name":"Home"},
 "route":{"seconds":900,"meters":12000,"steps":[
   {"line":"...","turn":"Right","road":"Main St","spoken":"Turn right onto Main St","seconds":40,
    "meters":410,"maneuver":"turn|right",
    "lanes":[{"ind":["left"],"valid":false},{"ind":["straight","right"],"valid":true}],
    "lane_count":2,
    "junction":{"branches":3,"openings":[{"m_before":22,"side":"right"}]},
    "oneway":true,"divided":false,"exit":"12B","manual":false}]}}
```

`maneuver` is the provider's raw value: a Google `Maneuver` name, or OSRM `type|modifier`. The app has to stop collapsing it. `lanes`, `lane_count` (the Valhalla intersection `lanes` array length, or the OSM `lanes`/`lanes:forward` tag), `junction`, `oneway`, `divided` and `exit` come only from OSM/Valhalla. Google Routes has none of them (critic check 18).

**3. osrm passthrough.** This is `{"v":1,"id","provider":"valhalla_osrm","destination":{...},"osrm":{"steps":[...]}}`, where `steps` is Valhalla `format=osrm` `routes[0].legs[0].steps`, by default without `voiceInstructions` and without the intersections the car never reads: each step keeps its first intersection and every intersection within 80 m of its end (the 60 m `OPENING_WINDOW`, `adapters.py:19`, plus a margin; CONTRACT.md, Pruning intersections). Pruning is optional for the phone, and the car parses the steps unchanged too. `phone.py` prunes every Valhalla route it builds and refuses one whose pruning would change the car's parse (`phone.py:346-375`, D25).

- OSRM and the app agree: step *i*'s maneuver is at its first point. The adapter maps steps one to one.
- Missing `bannerInstructions` are synthesized from step *i+1*'s `maneuver{type,modifier}`. The public OSRM server omits them (`osrm_demo.json`).
- Lane data comes from two places. The first is the `lanes` of the intersection at each maneuver, whose length is also `lane_count`. The second is the banner `sub` lane components, read by sunnypilot's unused `parse_banner_instructions` (`openpilot/sunnypilot/navd/helpers.py:143`) into `navInstruction.lanes`.

These documents are large. The cached Valhalla response is 83,651 bytes of steps, and 79,861 bytes after stripping `voiceInstructions`. Both exceed the BLE cap, so unpruned osrm documents travel as shape 4, where the same route is 12,980 bytes. Pruning shrinks them further: the Plano fixture goes from 71,241 to 23,041 bytes unwrapped and from 11,685 to 5,585 wrapped, and the FOSSGIS answer from 31,138 to 9,350 unwrapped (measured on this tree). A city route therefore fits unwrapped, and one gz document holds roughly 100 to 130 km of dense suburban route (an estimate from 464 and 570 gz bytes per km). On the 3 osrm fixtures the car parses pruned and unpruned documents to the same route in every field but size (`test_phone.TestPrune`, `test_phone.py:504-643`); the same held once on 6 Valhalla routes of 9 to 208 km built on local tiles outside the tests (research).

**4. gz wrapper.** `{"v":1,"id":"<the inner id>","gz":"<base64 gzip of any shape above>"}`. The top-level `id` names in status a wrapper the parser refuses (`route_doc.top_id`, `route_doc.py:197-207`; `link.prepare`, `link.py:149-157`). For a wrapper it parses, the car reads the inner id, and `parent` and `answers` go only in the inner document (`link._control_parent`, `link.py:117-130`). `phone.gz_wrap` copies the id (`phone.py:257-265`). A v0 document has no id, so its wrapper has none. A trip still over 60,000 bytes wrapped is refused loudly on the phone; there is no multi-document handoff (D25). This is the gzip+base64 pattern at `rpc.py:251`. The car rejects a document over 60,000 bytes that is not wrapped, and a wrapped document whose decompressed size exceeds 1 MB (cause `size` for both). Size is measured on both sides as the UTF-8 length of `json.dumps(doc, separators=(',', ':'), ensure_ascii=False)`, never as stored bytes.

**5. Control documents.**

- Bare destination: `{"v":1,"id","destination":{lat,lon,name}}` with no route.
- Cancel: `{"v":1,"cancel":true,"id":"<route id>"}`. This is a sentinel because BLE has no `params.remove` and refuses `null` (`params.py:82-91`).

**Adapter rules** (`adapters.py`, `maneuvers.py`):

- **Off-by-one.** Stock navd's banner on step *i* describes the maneuver at the end of step *i*, because `maneuverDistance = step distance - progress` (`navd.py:150-161`). `navInstruction` for step *i* therefore takes app or OSRM step *i+1*'s maneuver. Test: `test_turn_offset_by_one`.
- **Distances.** Distances come from the decoded polyline (`cumulative_distance`, `route.py:28-32`) whenever `meters` is absent. If `seconds` is 0 or missing, time is estimated at 13.4 m/s.
- **Kind.** The heading change θ is taken across the vertex, from bearings 15-30 m on each side:
  - `turn` when |θ| is 45 deg or more.
  - `keep` when |θ| is 15-45 deg at a fork, or the provider says ramp or fork.
  - `none` for bends under 15 deg and for provider straight, merge or name change.
  - `manual` for U-turns, roundabouts and |θ| over 135 deg, and for a junction with too little road on one side for a bearing, unless the provider labels it straight.
  - A side with too little road measures its chord past a nearby `none` step (a name change, a continue) up to the next real maneuver, where the road stays within 1.5 m of a straight line (EX-13, `maneuvers._reach_past_none`). A plain 90 deg turn just after a name change no longer goes to the driver as manual.
- **Corner radius.** R = T / tan(θ/2). T is 8 m curb side and 12 m far side, plus 3.5 m per extra exit lane when `lanes` says so. These are v1's Model 3 figures, to be re-measured.

**Validation.** Every failure is loud: state `rejected`, a cause, `tpNavSkip` "Route rejected: <cause>", and the old valid route keeps running. Checks:

- polylines decode, with at least 2 finite in-range points per step;
- steps join within 15 m;
- length within 5% of `meters` when given;
- `v` is 0 or 1;
- size limits (shape 4), at most 20,000 decoded points per document, and at most 5,000 OSRM intersections (cause `size`);
- field limits (cause `format`): valid Unicode; an `id`, or a `parent` (a route's or a bare destination's), a string of at most 128 characters (`route_doc._route`, `_body`; onroad, while the car follows a route, a bare destination whose `parent` does not name the current route is refused `notParent`); names, roads and banner texts of at most 256, other strings of at most 1,024; at most 32 lanes per step, 32 components per banner part and a `lane_count` of at most 32; at most 16 indications or directions per lane; lines that add up to at most 2,000 km; finite numeric coordinates, `meters` and `seconds`; each `bannerInstructions` item with a numeric `distanceAlongGeometry` of 0 or more and a `primary` object (`secondary` and `sub` an object or null), its parts of the types stock navd reads, of which the car keeps a typed copy of only what `navInstruction` reads (`adapters._banners`); no number too large for a float and no nesting deeper than the JSON reader goes (refused as `format`, "Route rejected: format", not as a navd error). CONTRACT.md lists them for the app;
- not expired;
- onroad, the provider is allowed (D1);
- onroad, the car lies within max(50 m, 10 s × v) of the route. Progress starts at that projection, so a late reroute or a navd restart mid-drive still loads.

Causes: `version`, `size`, `format`, `polyline`, `gap`, `empty`, `stale`, `startsBehind`, `farFromCar`, `abandoned`, `provider`, `notParent`. A reject's logged detail is cut to 200 characters, and every alert text in the intent to 512 (`outputs.ALERT_TEXT_MAX`). Status names a document parse refuses by its top-level `id` only when parse would take that id (1-128 characters of valid Unicode, `route_doc.top_id`); otherwise `route.id` is null (NAV-2, NAV-13). A document parsed and then refused by the link is named by its own `id`, a gz document's inner one included (`link.prepare`).

**Near-car check without a pose (NAV-12).** A route the car took offroad, stored from an earlier drive or parsed around the onroad transition, is checked against the first onroad fix of 50 m accuracy or better. If that check fails with `farFromCar` or `startsBehind`, navd raises `tpNavSkip` "Route rejected: <cause>", gives the route up as abandoned and opens a reroute request from the car's pose, with no "Resuming route" (`link._near_car`). That request counts toward the repeated-reroutes limit (section 3.6, rule 6). The check runs again at each onroad transition.

**The route param.** Status, not the param, records what the car holds (`link.py`):

- On arrival, cancel or expiry, navd removes the param only while it holds a document navd has read: the route, the cancel, or a route waiting to replace it. Documents are compared by content, because `Params` and BLE re-serialize. A document the phone wrote since stays for the next poll (NAV-9, `_remove_route_param`).
- After refusing or ignoring a document, navd writes back the document it keeps, so a restarted navd loads that rather than the refused one (`kept`). When it keeps nothing, it removes a refused route or bare destination instead; a document it would never act on (a bad format, version or provider) stays, and status reports it (NAV-5, `offer`).
- Offroad, while the car holds a route it may drive, a route from a provider D1 does not allow is rejected with cause `provider` and the stored route stays (NAV-14).
- A cancel stops a route at once even while the parse worker is busy with a large document: navd parses a plain (not gz) cancel of at most 512 bytes on the loop itself, and drops the documents written before it (NAV-3, `navd._quick_cancel`).
- A document nested deeper than the JSON reader goes can stay in the param after its `format` refusal, and stock `Params.get` raises on it. When navigation ends, the link keeps that param, logs it with `error=True` (`turnpilot.route_param_kept`, `unreadable`) and ends normally. The document is never driven, and a restarted navd refuses it again with `format` (NAV-13, `link._remove_route_param`).

Parsing runs in navd's worker thread. The 20 Hz loop keeps publishing the previous route's intent until the worker hands over a result.

**Abandoned routes.** After a skip, off-route, wrong direction or missed turn, navd records the route `id` and never reloads it. Only a new `id` resumes guidance.

**Expiry.** A document expires 30 minutes after the later of its receipt and its last active moment. Both are measured on the device's `CLOCK_MONOTONIC` and kept in status (`route.received_mono`, `last_active_mono`), so a navd restart within one boot keeps them; the param does not survive a manager start anyway. The phone's `created_ms` only orders documents and never feeds expiry, so a skewed phone or device wall clock cannot expire a route early or keep it too long. navd checks expiry on every tick, removes the param under the rule above, and raises `tpNavInfo` "Previous route expired".

**Stored route at the next drive.** `TurnPilotRoute` survives ignition off. On the first onroad transition with a stored, unexpired route, navd raises a chimed `tpNavPrompt` "Resuming route to <destination name>" ("Resuming route to destination" when the document has no name) before any maneuver is armed, unless the near-car check above already failed. Cancel from the phone ends it.

### 3.3 Status document (`TurnPilotNavStatus`)

```json
{"v":1,"proto":{"min":0,"max":1},"caps":["v0","gz","osrm","cancel","bare_destination","lanes","keep"],
 "exec_providers":["valhalla_osrm","fixture_osm","sim"],
 "boot":"navd-start-id","seq":431,"ts_ms":0,"last_active_mono":0,"onroad":true,
 "route":{"id":"uuid","state":"rerouting","reason":"skippedTurn","provider":"valhalla_osrm","answers":12,
          "received_mono":0,"executable":true,"running":"uuid","waiting":null,"turns":"driver"},
 "progress":{"step":4,"s":2140.5,"m_to_next":212,"m_left":8120,"s_left":610,"gps":"ok"},
 "next":{"step":5,"turn":"Left","kind":"turn","side":"left","angle":-88,"road":"Elm St",
         "phase":"skipped","v_turn":2.7,"manual":false,"signal":null},
 "lane":{"need":"left","why":"lanes","stage":"Waiting","by":"nav"},
 "car":{"pilot":"Engaged","blinker":null,"blindSpot":null,"laneTimer":0},
 "vehicle":{"fingerprint":"TOYOTA_PRIUS","brand":"toyota","name":"Toyota Prius 2016"},
 "request":{"seq":12,"kind":"reroute|route","reason":"skippedTurn","since_ms":0,
            "pose":{"lat":0,"lon":0,"bearing":92,"speed":11.2,"acc":3.1},
            "avoid":{"step":5,"lat":0,"lon":0,"kind":"turn","side":"left"},"destination":null},
 "phone":{"state":"ok|lost|unknown","link":"ble"},
 "alert":{"event":"tpNavSkip","text":"Turn skipped: too fast"},
 "abandoned":["uuid-old","uuid"],"request_seq":12}
```

`caps` lists the shapes the car parses; `exec_providers` lists the providers it will drive (D1), so the phone knows before it sends that a v0 or Google document will be held. `route.state` is one of `idle` (no route), `pending`, `held`, `active`, `rerouting`, `replace_pending`, `suspended`, `arrived`, `ended` or `rejected`. Offroad, a document from a provider D1 does not allow is parsed, validated and reported as `held` with reason `provider` and `executable: false`, so the phone learns early. It becomes `rejected` at the onroad transition, or at once if it arrives onroad or while the car holds a route it may drive (NAV-14). `route.id` is a string of 1-128 characters or null; a document parse refuses shows null unless parse would take its top-level id (section 3.2).

**Which route runs, which waits, and who turns (12-17, review3 and the app cross-check).** Three `route` fields and one `request` field tell the phone what `route.id` and `route.state` alone did not (schema `status.v1.json:32-37,132-141`, additive):

- `route.running` is the id of the route the car drives, any state, `arrived` until the car drops the route, or the id a restarted navd waits to read back; null with no route, for a bare destination, a `held` route and an ended one (`link.running`, `link.py:532-539`). When set, it equals `route.id`, except during the 10 s a refused document is shown (`REJECT_SHOW_S`): the phone keeps the running route's readouts and names it as `parent` (`test_link.TestRunning`, `test_link.py:1325`; `test_navd.TestRunningThroughARefusal`, `test_navd.py:1136`).
- `route.waiting` is the id of a route, reroute answer or bare destination the link took and holds until the committed turn ends and winds down (`WIND_HOLD_S`, 10 s, `navd.py:86`), else null (`link.waiting`, `link.py:541-548`; `link._wait_free`, `link.py:797-807`). The phone shows "New route waits for the turn to finish" for it instead of "Car did not take the route" (`test_link.TestWaiting`, `test_link.py:1395`).
- `route.turns` is `car` only while the route executes (`active` or `replace_pending`) and nothing keeps the car from steering its turns; otherwise `driver`, and on an executing route `route.reason` names the cause: `noProfile`, `capLost`, `degraded` (navd's `_driver_turns`, `navd.py:847-858`, `degraded` after `START_WAIT_S`, 15 s) or `manual`, the next maneuver handed to the driver (`link._turns`, `link.py:1059-1071`; `test_link.TestTurns`, `test_link.py:1436`). The phone shows "You take the turns" for as long as it reads `driver`, not as a passing notice.
- `request.destination` is `{lat, lon, name}` while `request.kind` is `route` (a bare destination, comma connect's with `name` null) and null for a reroute (`link.write_status`, `link.py:1125-1131`; `test_link.TestRequestDestination`, `test_link.py:1510`). The phone routes there from `request.pose`, not to its own trip's destination.

`alert` holds the latest alert written to status, event and first line only. That is the link's latest route alert, or the executor's latest skip or handback (`tpNavSkip`, `tpNavHandback`), written on the tick it is first raised (`navd._tell_phone`). On a tick with both, the executor's alert stands over the link's "Rerouting", so `route.state`, `route.reason` and `request` carry the reroute and `alert` carries its cause, as in the example. A skip or handback the link raises itself on that tick ("Navigation ended: repeated reroutes") stands instead, and a skip or handback of a route replaced on that tick is not written. Turn prompts are not written to `alert`: the prompt up now is `next.signal` (below). Take-control alerts, notices and navd's own "Turn speed control lost" handback are not written.

With no turn timing profile on the car (DRV-2, section 5.9), a route is accepted and shown but not executed: `route.state` stays `active` and `executable` true, with `route.turns` `driver` and `route.reason` `noProfile`, and once per route and drive, when navd starts following it onroad, `alert` reads `{"event":"tpNavHandback","text":"Turn timing profile unreadable: you take the turns"}`. The next alert written to status ("Rerouting", "Phone disconnected") replaces it.

**Mapping to the app** (`Car.kt:15-28`, `RoutePlan.kt:34-45`):

- `Guidance.step`, `nextMeters`, `remaining` and `secondsLeft` come from `progress.step`, `m_to_next`, `m_left` and `s_left`, recomputed live by the phone from pose between writes.
- `Guidance.turn` comes from `next.turn` (the app's `Turn` names).
- `CarLive.lane` comes from `lane.stage`, with values `Off`, `Waiting` or `Changing` (the app's `LaneStage`). `Waiting` means navd has asked for a lane and is waiting for the driver's stalk.
- `CarLive.blinker`, `blindSpot` and `laneTimer` come from `car`, because the BLE `driving` topic has no blinker field (critic check 8). `car.blinker` is written on every change, with or without a route; the rest of `car` only while a lane need is active, while `next.phase` is `prepare`, `armed`, `committed` or `executing` (`link.CAR_PHASES`, `link.py:68`), or while `next.signal` is set (`link.py:1144-1145`). Either is written at most once a second (below).
- The turn-signal prompt (new in the app) comes from `next.signal` (below).
- The car's name (new in the app) comes from `vehicle.name` (below).
- The route the car drives, a route waiting for the turn, "You take the turns" and a route request's destination (new in the app) come from `route.running`, `route.waiting`, `route.turns` and `request.destination` (above).
- `progress.step` indexes the phone's own `steps`, because the adapter maps steps one to one.

**Turn-signal prompt.** `next.signal` is `{side, road, text, state}` or null (`outputs.Signal`, `outputs.py:110`; `executor._signal`, `executor.py:1081-1093`; schema `status.v1.json:63-73`, additive and nullable). `text` is the exact first line the car shows and speaks ("Signal left: Elm St", `executor._signal_text`, `executor.py:1075-1079`). Until turn-in, `state` is `on` while a same-side blinker is on and `wanted` while it is off; the executor follows the stalk with no delay, and status writes a change of `state` alone at most once a second (below). At turn-in it latches: `on` if the blinker was on then, otherwise `late`, logged `unsignalled`; a blinker after turn-in leaves `late` as it is. Hazards do not count; a same-side stalk still on from the maneuver before does (D21). A blinker already on when the prompt falls due counts, and that prompt does not chime. `next.signal` is null whenever the car plays no prompt: the link nulls it unless the route executes (`active` or `replace_pending`), so while `route.state` is `rerouting` or `suspended` (`link.py:1111`, also while an executor still winds down a turn during a reroute), and the executor nulls it off the route or with `s_std` not finite, unless the maneuver is the committed one it still prompts (`executor.py:1090-1091`). The prompt is up from the tick it falls due until its maneuver ends, so for up to 10 m past a turn `next` still shows that turn while `next.signal` already belongs to the maneuver after it; the app takes side and road from `next.signal`. A maneuver first seen inside its turn-in distance gets no prompt and its `signal` stays null. Lane-change prompts stay on `lane.need` and `lane.stage`. The golden status corpus (`openpilot/turnpilot/nav/tests/fixtures/status/`, WP19) has a write for each state.

**The car's name.** `vehicle` is `{fingerprint, brand, name}` or null before the comma has seen a car (schema `status.v1.json:94-103`, additive). navd builds it from `CarParamsPersistent`: `carFingerprint`, `brand`, and the first name opendbc's `car_docs` list for the platform, or the fingerprint where the list is empty, as for 18 platforms (`navd.vehicle_section`, `navd.py:210-227`). A car the comma does not recognise is no car: card saves opendbc's mock `CarParams` for it (fingerprint `MOCK`, brand `mock`), or empty ones, and `vehicle_section` then keeps the last car it showed and logs `turnpilot.vehicle_not_a_car` (`navd.a_car`, `MOCK_FINGERPRINT` and `MOCK_BRAND`, `navd.py:83,162-167`; review3 L7: the app showed "MOCK", and NNLC was allowed for it). A navd that starts on such a param has no last car and writes null (`navd.py:321-322`), and unreadable bytes give null too. The Prius gives `{"fingerprint":"TOYOTA_PRIUS","brand":"toyota","name":"Toyota Prius 2016"}`. navd reads the param's bytes with its 2 Hz poll and parses them only when they change (`navd.py:321-322,589-591`), so the field costs one small file read and survives the drive and a navd restart. A change is a transition and written at once. The app needs it because BLE `params.get` returns null for every bytes key, `CarParams*` included (BLE_PHONE.md, The car's name). Tests: `test_navd.TestVehicle`, `test_navd.py:1305-1397` (`test_an_unrecognised_car_is_not_a_car`, `test_not_a_car_rows`); `test_link.TestVehicle`, `test_link.py:769-790`.

**Lane prompts.** The app's lane-prompt rule `changesLanes` (`Car.kt:36-37`: engaged, `laneTimer >= 0`, 20 mph or more) does not describe nav lane changes, which run at any speed. The app should drive `lanePrompt` from `lane.need` and `lane.stage`. The app's own premise that "the car only moves after the driver signals" (`Car.kt:44-46`) matches this plan's lane changes.

**When status is written.** On every state, phase, lane-stage, request, phone or alert transition, on every change of the `route` section (`running`, `waiting` and `turns` included), on every change of `next.signal` other than its `state` (a prompt that comes up, changes side, road or text, or clears), on every change of `onroad`, `vehicle` or `abandoned`, and every 60 s while a route or bare destination is held (`link.write_status`, `link.py:1116-1157`). The write key has two parts (`StatusKey`, `link.py:427-432`): everything above, and the limited part, which is `car.blinker` always (with no route and parked with the ignition on too; offroad `car` is null), the whole `car` section while it is watched (the mapping above), and `next.signal.state`. A change confined to the limited part is written at most once per `CAR_WRITE_S` = 1 s (`StatusWriter.write`, `link.py:450-461`). There is no timer and no queue: `write_status` runs every navd tick, so the first tick a second after the last write carries the latest state, and a value that comes and goes inside that second may never be written. `next.signal.state` joined the limited part in the 12-17 review round (review3 L3): it follows the stalk, a stalk resting at the detent edge can flip it faster than the phone polls, and each flip was a status write, a fsync'd params file. With the prompt up and the blinker toggled synthetically 1, 2 or 5 times a second, the link alone wrote 121, 241 and 601 documents a minute before and writes 41, 49 and 55 after (review measurements; the Prius lever read was steady on the ladder drive, so real rates sit lower; `test_link.TestCarAndSignal.test_signal_state_written_once_per_second`, `test_link.py:623`). The demo drive writes 35 documents in 863 s. On a turn approach where navd writes 10 documents a minute, a `car.pilot` flickering at 2 Hz raised that to 224 a minute before the rule and 50 after. The link alone, writing 1 a minute with a steady car, wrote 1,199 and 58 a minute at 10 Hz (review measurements, 12-17; `test_link.TestCarAndSignal`, `test_link.py:514-681`; `test_navd.TestParkedBlinker`, `test_navd.py:1290`). The write on the tick a waiting replacement takes over carries `progress` and `next` as null, because navd has not yet tracked the new route (NAV-16); the next write carries them.

**What a restarted navd reads back (NAV-5).** `abandoned` lists up to 8 route ids the car will not take again (given up on, ended, or dropped by a cancel while waiting, section 3.6), oldest first, each 1-128 characters, and `request_seq` is the last `request.seq` issued, open or not: an integer of 0 or more, 0 before the first request. `status.v1.json` states both. A restarted navd keeps refusing those ids, continues the numbering, and reopens an open reroute request with the same `seq`, pose and avoid point (section 3.7).

### 3.4 Phone presence (`TurnPilotPhone`)

`{"v":1,"app":"commacompanion","ver":"0.4.0","link":"ble|sunnylink|ssh|local","seq":7,"ts_ms":0}` is written on connect and with each route send. navd logs `ver` and `link` on each acceptance.

- On BLE, `SunnylinkLocalBluetoothStatus.connected` is an integer count of authenticated sessions (`bluetooth_manager.py:479`, `session.py:147-148`). The phone is lost when it reads 0 and present when it reads 1 or more. With one phone in the car, that is good enough.
- On other links there is no liveness signal. The 15 s reroute timeout (section 3.6) is the detector.

### 3.5 Versioning

`v` is the major version. The car advertises its range in `status.proto` and its features in `caps`, and the phone reads status before its first send. Added fields never bump `v`, and both sides ignore unknown fields. A removal or a change of meaning bumps `v`. An out-of-range document is rejected with cause `version` and the text "Route format too new: update TurnPilot". The JSON Schemas in `nav/schemas/` are the contract the app tests against. Car tests validate every fixture and every emitted status against them with a small validator in our test tree (`jsonschema` is not in the venv).

### 3.6 Reroute handshake

1. **The car asks** in these cases:
   - off route: lateral offset over 30 m for 3 s, or no progress over 60 m of travel;
   - a skipped or missed maneuver;
   - a failed start-heading check: over the first 50 m above 3 m/s, more than 60 deg off the route tangent;
   - a manual maneuver taken another way.

   It increments `request.seq` and fills `pose` and `avoid`. Without `avoid`, a router returns the same turn or a U-turn back to it.
2. **The phone answers** from `pose` with the heading set: Valhalla `heading`/`heading_tolerance`. It avoids the point with Valhalla `exclude_locations`. It writes a route with `answers=seq` and `parent=<old id>`, the id `route.running` shows.
3. **The car accepts** only when `answers` matches the current `seq` and the route passes the near-the-car check. Otherwise it rejects with cause `stale`. A refused answer leaves the request open (`link._reject`, `link.py:635-640`), so the phone can answer the same `seq` again with a new id.
4. **Timeout.** After 15 s with no answer, `tpNavHandback` "No new route" plays the handback chime. openpilot stays engaged. The request stays open, and a late answer resumes with `tpNavInfo` "Navigation resumed".
5. **Onroad replacements.** A replacement that does not answer an open request is accepted onroad only when its `parent` equals the current route `id`, the one `route.running` shows (otherwise cause `notParent`). That stops a stale queued sunnylink write from replacing the route (`sunnylinkd.py:234-244` writes any unblocked key), and the chime below makes every accepted change audible. If a maneuver is committed, the replacement waits (`route.state = "replace_pending"`, `route.waiting` naming it) until that maneuver reaches a terminal phase and winds down, at most `WIND_HOLD_S` (10 s) more; a reroute answer waits the same way while the state stays `rerouting` or `suspended`, and the 15 s timeout stops for it (`link._wait_free`, `link.py:797-807`; `link._timeouts`, `link.py:955-978`). When an accepted replacement changes the next maneuver, navd raises a chimed `tpNavPrompt` "New route: <next maneuver>". A replacement that takes over while the route runs starts from the car's position at takeover, on the pass along the old route's direction where the new route doubles back over the car's road, and "New route" names the maneuver ahead of it (D28). navd logs the `TurnPilotPhone` link on each acceptance. With no current route, any valid executable document is accepted. A bare destination follows the same rule as a route. comma connect's destination (athena `setNavDestination`) cannot carry a parent, so onroad, while a route runs, navd ignores it once: `tpNavSkip` "New destination ignored: cancel the route first", status shows `rejected` with `notParent`, and the `NavDestination` mirror names the running route again (NAV-6, `link._athena_refused`). Because a cancel followed at once by a new trip can land within one 2 Hz read, `phone.py` sets a new trip's `parent` to the route the car holds (`Phone._with_parent`, from `route.id`, or the `NavDestination` mirror while status shows a refusal; it does not read `route.running`), and warns that a gz document carries no parent.
   A cancel may name `route.running`, the bare destination status shows, the id a restarted navd waits to read back, or `route.waiting` (`link.cancels`, `link.py:550-554`). Any cancel the car takes drops a waiting document at once: it never takes over and is abandoned. Navigation then ends once no turn is committed (`link._cancel`, `link.py:719-733`; `test_link.TestCancelWaiting`, `test_link.py:1535`). Before this (APP_FINDINGS, trip end ignored while an answer waits), a cancel naming the waiting id was ignored, and the waiting answer took over after the owner ended the trip.
6. **Repeated reroutes.** Three consecutive skips or reroutes within 2 km end navigation (`tpNavHandback` "Repeated reroutes"). This bounds v1's 19-recalculation loop.

**Ids the car never takes again.** The link abandons a route id when it gives the route up (skip, off route, wrong direction, missed turn), when navigation ends (cancelled, expired, repeated reroutes, `clearNavDestination`, and an arrival once final, 25 m past the destination or parked), and when a cancel drops a waiting document (`link._end`, `link.py:647-666`; `link._abandon`, `link.py:556-561`). A resend is refused `abandoned` for the rest of the manager session: the link keeps the latest 64 (`ABANDONED_KEPT`), status lists the latest 8, and a restarted navd reads those back. Why ended routes joined: an app that resent its route on reconnect after a cancel or an arrival restarted the trip (`test_link.TestEndedRoutes`, `test_link.py:1584`; `test_navd.TestEndedRoutes`, `test_navd.py:1112`; corpus `rejected_abandoned_after_cancel.json`). A manager restart clears the list, so the phone's own rule stands: a route whose status showed `arrived` or `ended` is finished, and the phone never resends it.

### 3.7 Disconnects and restarts

| Event | Car behaviour |
|---|---|
| Phone lost, car on route | Keeps executing the stored route. A silent `tpNavInfo` notice "Phone disconnected: route continues, no reroutes" (K9). |
| Phone lost, reroute needed | After 15 s: `tpNavHandback` "Navigation ended: phone not connected". The route is kept as `suspended`. |
| Phone reconnects | The phone reads status first. While `route.running` names the trip's route, display resumes and an open `request` gets answered. A route whose status shows `arrived` or `ended` is finished: the phone ends the trip and never resends it. A route status does not show at all is resent only while the trip is active; an id in `abandoned` is refused, so the phone reroutes from the car's pose under a new id. |
| Manager restart | `TurnPilotRoute` and the abandoned ids are cleared (`manager.py:31-34`). The phone sees `route.id = null` onroad and resends while the trip is active, never a route whose status showed `arrived` or `ended`: the car no longer refuses it. |
| Chestnut retry onroad cycle | The route survives (not offroad-flagged). navd keeps running because its gate ignores `started`. The `NavDestination` removal rule (section 2.3) re-mirrors instead of cancelling. |
| Ignition off, then a new drive | The route survives. A chimed "Resuming route to <name>" plays at the onroad transition, unless the near-car check at the first good fix fails: then the route is abandoned and the car asks for a reroute (section 3.2). |
| navd restarts within a boot (navigation switched off and on) | `status.boot` changes. navd reads its last status back: receipt and activity times, the `abandoned` ids and `request_seq`, and an open reroute request, which reopens with the same `seq`, `since_ms`, pose and avoid point, so an answer in flight is still taken (NAV-5, `link._restore`). A route given up on waits for that answer and is not driven. A stored status of the wrong shape is ignored with a log (`link._previous`). Because navd writes the document it keeps back into the param after refusing one (section 3.2), the restarted navd loads that document, not the refused one. |
| navd dies or hangs | openpilot stays engaged (U17). NavSpeed raises `tpNavHandback` "Navigation stopped: navd not responding" once, in any state including idle. It also counts navd as stopped before any intent arrives, from its own `managerState` reader: navd meant to run and not running for 2 s, or running for 10 s with no intent (K11). An intent holding an enum value outside this build's schema counts as navd stopped in every reader and shows "Navigation stopped: navd message unreadable" (DRV-3). The RES prompt stops with navd, and stock's silent banner returns (section 5.10). A committed maneuver is finished locally by the desire helper and NavSpeed (section 5.9). The manager does not restart dead processes, so navigation stays off for the drive. |
| mapsd dies | openpilot stays engaged (U17). mapsd runs only while a route or bare destination is loaded (DRV-4). Onroad, while navd follows a route or `NavDestination` is set (a bare destination waiting for the phone's route included), and the manager means mapsd to run (`shouldBeRunning`) and it is not running, whatever its exit code, navd raises a silent `tpNavInfo` "Map display stopped" once per stop (K9). It is said again only after mapsd ran again, or in the next drive. The manager's own stop when the gate closes (`shouldBeRunning` false, a nonzero exit code until it is reaped) is not a stop. With no route and no destination nothing is listed. Guidance continues (`navd._watch_mapsd`). |
| NavSpeed faults (an exception in plannerd's NavSpeed) | openpilot stays engaged. NavSpeed's outputs go stock (no cap, `a_cruise_min` 0) until 20 planner frames in a row pass without a fault. It raises `tpNavHandback` once per fault episode, shown as "Navigation stopped" while navd's intent is fresh, and `tpNavTakeControl` "TAKE CONTROL" / "Navigation stopped mid-turn" if a maneuver was committed. navd sees plannerd's target above its cap and stops sending edges (section 5.9). A turn timing profile that does not load is a fault for the whole plannerd run, during which NavSpeed still relays the TurnPilot events navd lists (DRV-2). |
| Bare destination (athena, or a v1 doc with no route) | State `pending`, `request.kind = "route"` with the car's pose. `tpNavPrompt` "Route needed from phone" every 30 s until answered. The car keeps lane keeping. Onroad, while a route runs, a bare destination needs `parent`, and an athena destination is ignored (section 3.6, rule 5). |

## 4. Route source

The Google terms problem, stated plainly. This is the research's reading of the terms, not legal advice; no clause names driving automation. The Google Maps Platform Terms restrict use, not only display, and bar four things that a comma executing a Google route would run into:

- use of Core Services "in connection with" a device embedded in a vehicle (3.2.3(f));
- use with a non-Google map (3.2.3(e), Service Specific Terms 20.2). mapsd draws `navRoute` on a Protomaps/OSM basemap.
- High Risk Activities (3.2.1(c)(i));
- caching Routes lat/lng beyond 30 days (SST 20.3). rlogs upload to comma.

The terms also bar text-to-speech of Google content (3.2.3(a)(iv), (c)(vi)), which affects the app's voice guidance. The EEA exemption would need EEA billing, and that is unverified. Separately, Apple's DPLA 3.3.3(F)(i) bars location-using iOS apps designed or marketed for automatic or autonomous vehicle control, whatever the route source, and F(iii) requires a specific EULA notice for any app with real-time route guidance (D12). Mapbox would need a vehicle licence, and Kellen has banned it. No running process imports stock navd, so its Mapbox path is unreachable by construction.

**Provider gate (default, D1).** navd executes only `valhalla_osrm`, `fixture_osm` and `sim` documents. `google_routes_v2`, `fixture_google` and `unknown` (every v0 document) are parsed and validated, held offroad with `executable: false` (refused instead while the car holds a route it may drive, which stays, NAV-14), and refused onroad with cause `provider`, `tpNavSkip` "Route source not allowed for driving: send an OSM route", and a logged cause. Nothing ships off: `phone.py` already routes through Valhalla. Google fixtures are exercised by R2 and by the WP1/WP2 unit tests, which call the parsing and classification modules directly; R3-R5 run on OSM documents only. If Kellen accepts the terms risk, only this gate changes, and the withholding rules below then apply.

**Testing Google through fixtures only.** `openpilot/tools/turnpilot/google_fixture.py`:

- runs only with `--confirm <fixture-name>` matching the fixture name it is asked to write, and exits non-zero before any network call otherwise (amended after review: Kellen asked for the key to be used in testing, so the one fetch is run by the main session as a deliberate, single command, not by Kellen at a TTY);
- keeps a request ledger at `~/turnpilot_data/fixtures/google/ledger.json` and refuses once the ledger holds 3 requests in total, so no mistake can spend more than a few cents;
- prints the request summary (origin, destination, SKU, field mask, ledger count); `--confirm` is the confirmation, with no prompt;
- runs one fetch at a time: from the fixture check until its ledger entries and fixture are written, a fetch holds an exclusive `flock` on `ledger.lock`, so a second fetch reads the fixture and the ledger only after the first is done. Every file is written to a temporary file and renamed into place, and the ledger entry is written before the request goes out;
- refuses if an unexpired fixture of that name exists;
- reads the key with `security find-generic-password -s comma-maps-api-key -w` straight into the request header, and never prints, logs or commits it;
- sends exactly one `computeRoutes` request (`TRAFFIC_UNAWARE`, no origin heading, so the Essentials SKU per critic check 19; `polylineQuality: HIGH_QUALITY`), with the field mask `routes.distanceMeters,routes.duration,routes.legs.endLocation,routes.legs.steps.distanceMeters,routes.legs.steps.staticDuration,routes.legs.steps.polyline,routes.legs.steps.navigationInstruction,routes.legs.steps.startLocation,routes.legs.steps.endLocation`;
- writes the raw response plus a converted v1 document (`provider: fixture_google`) to `~/turnpilot_data/fixtures/google/<name>.json` with `created`/`expires` (30 days), outside git;
- treats any `fallbackInfo` downgrade as a loud error.

The main session runs the one fetch as a deliberate command; no build agent, test, loop or retry runs it. The budget is one request in total, between the public demo route's start and end (`5beb9b58bd12b691/0000010a--a51155e496`, San Diego I-5), never Kellen's places. The reroute fixture needs no request: `track_to_doc.py` builds it from the logged track after the t of about 855 s departure. A grep test asserts that nothing under `openpilot/turnpilot` imports `google_fixture`. No test, loop, timer or retry calls it. `phone.py watch` answers Valhalla reroutes automatically and never calls Google.

**Real-car default: Valhalla on OSM.** Its `format=osrm` output already carries lanes and intersections, and the car accepts it as shape 3, with `voiceInstructions` stripped and, by default, the intersections it never reads pruned (D25). The car accepts it unpruned too.

- **The app routes on a hosted Valhalla server** for the first drives (D24): by default the public FOSSGIS server (`POST https://valhalla1.openstreetmap.de/route`) with the body `valhalla_route.request()` builds (`valhalla_route.py:31-41`). The app sends an identifying User-Agent, at most 1 request per second one at a time, OSM attribution with a fixthemap link, and an operator contact email on its website or store entry. The endpoint is a setting, and failures are loud with no silent failover. Stadia Maps is allowed as an explicit setting, with `units` at the top level and never a `*_traffic` costing (unverified live). CONTRACT.md, Hosted Valhalla, holds the recipe and the pose mapping. The one live FOSSGIS answer is stored as `openpilot/tools/turnpilot/tests/fixtures/fossgis_demo.response.json`.
- **`phone.py` does the same for bench work:** `--valhalla-url URL` for a hosted server (`HostedValhallaRouter`, `phone.py:432-484`), or `--region R`, where it calls `valhalla_route.py` in `~/turnpilot_data/vh-venv` (pyvalhalla imports there; the repo venv does not have it) on tiles built under `~/turnpilot_data/valhalla/<region>/`. The two exclude each other (`phone.py:771-773`). It sends over `ssh` or BLE.
- **The app's later target** is on-phone Valhalla (valhalla-mobile or Ferrostar) with offline tiles, which takes the trip off a volunteer server. Any preview of a car-bound trip draws the exact geometry of the document sent to the car, never a separately computed Google route, so the driver watches the route the car will turn along. ODbL attribution goes in the app.
- **Destination search** for car-bound routes uses an OSM geocoder, because sending Google Places coordinates to a non-Google router is itself a terms question (research). Typeahead uses Photon (or a self-hosted geocoder): for the first drives komoot's public demo server, debounced to 3 characters and 350 ms, cached, with the endpoint a setting (D24; the recipe is in CONTRACT.md and is unverified live). Public Nominatim is called only on an explicit submit, at most 1 request per second, with an identifying app User-Agent, a local result cache and visible "© OpenStreetMap contributors" attribution, as its usage policy requires; it forbids client-side autocomplete.

CONTRACT.md records these as contract rules for the companion session: the provider gate, OSM-only destinations, preview equals executed geometry, the geocoder limits, and the iOS rules in D12.

**Withholding rules (only if D1 changes).** If Kellen accepts the Google terms risk and the provider gate opens, these apply to `google_routes_v2`, `fixture_google` and `unknown`:

- navd withholds `navRoute`, so mapsd never draws Google geometry on the OSM basemap. Without it, the panel shows no route line.
- `navInstruction` carries the car's own type, modifier and distances with the banner text left empty. The mici panel does not render banner text (research), so the panel loses nothing.
- The document is not logged to `customReservedRawData0`.
- Alert text carries no road names ("Signal left", not "Signal left: Elm St"), so Google names do not reach `selfdriveState` or `customReserved19`.

The residual under that choice: distances and angles derived from Google geometry would still reach rlogs through `navInstruction` (`services.py:55`, logged) and `customReserved19` (logged). The `NavDestination` mirror carries no coordinates for any provider (section 2.3).

## 5. Maneuver execution on the 2016 Prius

### 5.1 Position

`position.py` takes the freshest of three sources by `recv_time`: `gpsLocationSP` (fused, 20 Hz, latency-compensated and dead-reckoned by the fuser; `custom.capnp:486-496`, `services.py:98`), `gpsLocationExternal` and `gpsLocation`.

- **Trust.** A fix is trusted at `horizontalAccuracy` of 25 m or less.
- **Filter.** A 1-D along-route state `s` predicts `s += vEgo * dt` every frame. It corrects with its own projection: it searches only the route segments within `s_pred ± max(30 m, 3 × s_std)`, using `nearest_segment` and `cumulative_distance` from `route.py:19,28`, applies a Mahalanobis gate, and carries `s_std`. It does not use `RouteTracker.project()`: that window is anchored on the tracker's own progress, which only increases (`route.py:8,54,60`), so after dead reckoning the first returning fix would project to the window edge and trigger a false reroute, and a backward GPS correction could never reduce `s`.
- **GPS loss.**
  - No trusted fix for 2 s: `navInstruction.valid = False`. Stock navd keeps the last position when GPS drops and marks `navInstruction` invalid only when it has no step (`navd.py:57-72,141-147`), so instructions built on an old fix go out valid.
  - Dead reckoning continues to v1's bound of 480 m or 120 s. After that, `gps = lost`: navigation is suspended with `tpNavHandback` "GPS lost", and openpilot stays engaged.
  - When a fix returns within 30 m of the route near the predicted `s`, navigation resumes. Otherwise the car asks for a reroute. WP4 tests a correct resume after 480 m of dead reckoning.
- **Corners (P-1).** While a corner's correction is still being slewed into `s`, `Progress.residual` carries what is left of it: the tracker puts the car at `s + residual`, and the executor measures the distance to the next maneuver from there, with `s_std` less |residual|. A turn just after a turn is therefore placed at once.
- **Position gate.** A maneuver is skipped `positionUntrusted` when its `s_std` at the centre of its pulse window exceeds 4 m. That `s_std` is the estimate's (`s_std` less |residual|), or, while the executor carries the distance by odometry over a tracker jump (below), the `s_std` of the reading it holds. This absolute gate replaces the earlier "quarter of the remaining distance" rule, which allowed only 2 m at the 8 m curb pulse. The 4 m value is provisional; WP4 calibrates it against the measured error distribution, and R3 reports the share of maneuvers it would skip on the demo route.
- **Placed (EX-1).** The route is placed while that `s_std` is within the gate, and stays placed until it exceeds the gate by 1 m (`PLACED_HYST_M`), so a cap is not dropped and raised tick by tick. A turn's skip test stands on its distance only where the executor could act on it: its gate passed, a held reading within the gate, or a placed route. Its speed cap also stands on a coarse estimate. Unplaced, with `s_std` within 20 m (`COARSE_STD_M`, left again only past 21 m), or a held reading within 20 m, a turn ahead is capped on the near edge of the estimate, d - max(`s_std` - gate, 0), so the car is already slow when the fix becomes usable inside the first-pulse window (EX1-SKIPS-WHERE-BASE-TURNED, `executor._ahead_d`). The cap rises to d without a step as `s_std` comes down to the gate. Beyond 20 m (no fix, or a posed route's 50 m) a turn ahead is not capped. A coarse estimate that never comes good therefore slows the car before the loud `positionUntrusted` skip at the gate: in the stage 3c runs, estimates of 6-19.5 m slowed it to a minimum of 1.4-4.3 m/s, more than 1 m/s below its starting speed for 10-22 s, and a GPS outage that never ends does the same. Kellen kept the cap with that cost (D19). With no trusted fix and no placed route, when the next maneuver is within lane-request range or the route was never placed, navd raises `tpNavHandback` "Waiting for GPS" / "Turns resume with a fix" once per loss (`executor._wait_for_gps`).
- **Tracker jumps (K1, K4).** A one-tick change of the distance to a vertex more than max(3 m, 3 × `s_std`) beyond the odometry is logged as `positionJump`. Within 40 m of a turn or keep, the executor then carries the distance by odometry from the last consistent reading until the tracker agrees again within 3 m (`positionAgrees`); farther out the jump is followed as a correction (`executor._approach_d`).
- **Start heading.** No maneuver fires before the heading is verified (section 3.6, step 1). v1's standstill-planned route went the wrong way on 11-06. A fix's heading counts from 3 m/s, or from 1 m/s when its bearing accuracy is 5 deg or better (the fuser holds its heading by gyro at a slow start, EX-11). When a turn's first pulse falls due at turn-in and only the unverified heading withholds it, the turn is skipped `headingUnverified` ("Turn skipped: heading uncertain") rather than passing the vertex without a pulse.
- **Turned angle.** navd measures the angle turned during a maneuver from `deviceMotion.orientationNED` yaw, unwrapped, from the incoming leg: the yaw the car held 20 m before the vertex (`YAW_REF_M`), or at the first edge when that goes out farther from the vertex. A turn the driver began before the pulse therefore counts in full (K5). It needs no GPS. The desire helper keeps its own estimate for the local finish (section 5.9).

### 5.2 Per-maneuver state machine

`pending -> prepare -> armed -> committed -> executing -> done`, with exits to `skipped`, `missed` and `manual`.

- `committed` starts at the first rising edge and only moves forward from there. Nothing skips or cancels a committed maneuver.
- Only one maneuver may be at `committed` or later at a time.
- `executing` starts at 15 deg turned (turns) or 5 m before the gore (keeps).
- **Exits from `executing`.** Besides done at the done angle (section 5.5), `executing` ends at the first of these:
  - the car has travelled 30 m past the vertex by odometry;
  - after at least 15 deg turned, yaw rate stays under 3 deg/s for 2 s of moving time (the car has stopped turning);
  - 15 s of moving time in `executing`. Moving time counts only frames above 0.3 m/s, so waiting for oncoming traffic or pedestrians never runs it out.

  The maneuver then goes to `done` (with `clearSeq` and the desire set to `none`) if the heading is within 20 deg of the exit leg's bearing. Otherwise it goes to `missed`: `tpNavSkip` "Turn missed" and a reroute request with `avoid`. A turn the model abandoned at 40 deg, or took into a 60 deg opening on a 90 deg route, therefore always reaches a terminal phase, and a phone replacement waiting in `replace_pending` is released.
- **Keep ends.** A pulsed keep ends 20 m past the gore or after 15 s of moving time. Where the branches already lie at least 8 m apart at the keep's angle and the car is more than half that off the route, it stayed on the mainline: `missed` with `wrongExit`. Otherwise it is `done`, and off-route detection decides (EX-16, `executor._keep_mainline`).
- **A vertex passed without a pulse (K4, K6).** With openpilot lateral off, after a tracker jump, with the start heading unverified, or with its first pulse still withheld by the commit guard (section 5.5), a turn can reach its vertex unpulsed. One tick past the vertex is no verdict, so the turn stays in its approach and what the car does decides, measured from the incoming leg's yaw. The done angle, or one of the exits above within 20 deg of the exit leg, ends it `done` with no chime, clear or reroute (logged `done` with `pulsed=False` and the cause `driver`, `noPulse` or `positionJump`; the first tick past the vertex logs `unpulsed`, and a turn in `turnZone` with openpilot lateral inactive logs `latInactive` once). Under 15 deg turned 10 m past the vertex by odometry, or another exit, is the loud `missed` path, or after a tracker jump a skip `positionJump` ("Turn skipped: position uncertain"). A keep passed without a pulse is judged by route progress instead (`_keep_passed`), because yaw cannot tell a gentle diverge.
- **Reached late.** `startsBehind` ("Turn skipped: too close at start") applies only at the route's start, to a turn or keep first seen inside its turn-in distance; a maneuver the start already lies past is passed quietly. Once the route is underway, a turn first seen a few metres after the last one is approached as any other, and its first pulse goes out at once (EX-12). One first seen behind the car (a tracker jump past it) is skipped with the cause `alreadyPassed` ("Turn skipped: already passed") but without a reroute: the driver may have taken it, and off-route detection decides (EX-6, `executor._unreached`). After a manual maneuver whose end was held back by a poor position, the cause is `positionUntrusted`.
- **Speed release.** NavSpeed's `turnPilot` source releases at 10 m past the vertex by odometry, whatever the phase, also for a turn that ended there unpulsed. A turn still `executing` keeps its cap until it ends, wherever its vertex is, because a turn begun late from a wait in the junction is still in its corner 10 m past it (EX-5, section 5.8).
- **Profiles.** `tuning.py` loads the profile for `ModelManager_ActiveBundleChestnut` and `ChestnutActive`, and reloads it when `modelV2.big` flips mid-drive (section 5.5). With no bundle, stock modeld runs the small model even with the chestnut attached (critic check 5). A model without a measured profile gets the provisional constants and a one-time silent `tpNavInfo` notice "Turn timing not calibrated for this model", raised only while navd follows a route (K9, DRV-1). Navigation still runs.

### 5.3 Desire seam and signalling

**`TurnPilotDesireHelper` (`openpilot/turnpilot/desire.py`)** subclasses the shared `DesireHelper`. Both runners construct it (`modeld.py:357`, `modeld_v2/modeld.py:377`).

- **No intent.** With no fresh intent (`recv_time` age over 0.25 s), no held nav desire, no local finish under way and no active mask, it calls `super().update()` unchanged. Stock behaviour is then frame-identical, which `test_desire_parity.py` (WP9) checks against stock `DesireHelper`.
- **Intent present.** With fresh intent, it does three things in order:
  1. Optionally enters a nav lane change by setting `lane_change_state = laneChangeStarting` itself, before calling `super()`. The stock rising-edge branch at `desire_helper.py:61` runs only from `off`, so the nav entry wins at any speed, including 20 mph and above.
  2. Calls `super().update()` with `blinker_view(carState)`, a CarState proxy whose blinker on the side TurnPilot owns reads false (the mask).
  3. Writes the nav desire after `super()` returns, so it takes precedence over sunnypilot's lane turn and the stock lane-change desire (`:105-115`), and sets `lane_turn_direction` to `none` while a nav maneuver holds a desire (section 6 explains why).
- **Gaps in intent.** Through a gap, the helper keeps outputting the last nav desire unchanged until the gap reaches the stale threshold (provisional 0.5 s, fixed at R6; section 5.9). A shorter gap makes no edge, because the desire never drops to `none`. Past the threshold the helper starts the local finish and outputs `none`. After any frame of `none` it never re-emits a held desire: when intent returns, it stays at `none` until `pulseSeq` changes. A gap therefore can never produce the unplanned fresh edge that v1 measured restarting a turn.

The mask gives the stalk guards without any `desire_helper.py` hunk. TurnPilot owns a side in two cases: a turn or keep on that side is in `turnZone`, or a nav lane change toward that side is requested or under way.

- **During a nav turn or keep.** `turnZone` starts at the turn prompt (below) and lasts through `executing`: turnZone holds while d is at most max(prompt distance, 40 m, 4 s × v), and once set it latches until the maneuver reaches a terminal phase. In `turnZone`, a driver blinker on `maneuverSide` is masked. The `:61` edge cannot start `preLaneChange`, the "Steer Left to Start" prompt does not appear, and `LaneTurnController` (`lane_turn_desire.py:36-42`) sees no blinker. From the prompt on, a turn-side blinker means "turn", never "lane change". Lane changes toward the turn side happen only through `laneNeed` (section 5.4), whose deadline always falls before the turn prompt, so one stalk edge never has two meanings. `LaneTurnDesire` defaults to `"0"` (`params_keys.h:265`), but users can turn it on.
- **After a nav lane change.** The mask holds until the driver releases the stalk. Stock completion at `:94-101` then goes to `off`, not back to `preLaneChange`. One correction to execution-first: the ALC latch `prev_lane_change` (`auto_lane_change.py:127-131`, reset only from `off`) already blocks a second automatic change under NUDGELESS. What an unmasked held stalk does cause is a `preLaneChange` re-entry with a steer prompt, and a second change on a nudge.
- **Releasing the mask** happens only on release (both blinkers off), so stock never sees a false rising edge. If intent goes stale while TurnPilot owns a side, the mask keeps that side until its blinker turns off, so the local finish (section 5.9) is not interrupted.
- **Blinker Pause Lateral.** sunnypilot's `BlinkerPauseLateral` reads raw `carState` in controlsd and returns "pause" whenever one blinker is on below `BlinkerMinLateralControlSpeed` (`controlsd_ext.py:59`, `blinker_pause_lateral.py:29-44`; default 20 mph, `params_keys.h:156`). With that user toggle on (`BlinkerPauseLateralControl`, `params_keys.h:157`), a driver who obeys "Signal left" would drop `latActive` for every urban turn. U18 passes `blinker_view(sm['carState'])` instead, so a blinker on the side TurnPilot owns never pauses steering. An opposite-side blinker still pauses. `blinker_view` reads its own `IntentReader`, updated with `sm.update(0)`, so controlsd's 100 Hz loop never waits on it. It follows the same release rule: on stale intent it keeps the last owned side until that blinker turns off.

**Turns proceed on TurnPilot's own intent.** There is no consent step. The Prius cannot light its blinkers: there is no lighting message in the Toyota TX list (`opendbc/safety/modes/toyota.h:7-33`), and only Hyundai's carcontroller reads `CC.leftBlinker` (critic check 10).

**The turn prompt is distance-based.** Texas Transportation Code 545.104(b) and California Vehicle Code 22108 require a continuous signal for the last 100 ft before turning. Each turn and keep raises `tpNavPrompt` "Signal left: Elm St" (OSM routes carry the road name) when d ≤ d_ti + 30.5 m + 2 s × v, where d is the distance to the vertex, d_ti the turn-in offset from the vertex (5 m, from the profile) and v the current speed. That leaves 100 ft of signal before turn-in plus 2 s to react. On the shipped approach curve from 35 mph, it fires about 55 m before the vertex. Unsignalled, the prompt repeats 3 s apart (3.1 s in the 20 Hz simulation) until turn-in, within three limits (D21; `executor._prompt_chime`, `executor.py:1059-1073`): it never repeats at standstill (`carState.standstill`, or under `MOVING_MPS`, 0.3 m/s), it chimes at most 4 times per maneuver (`PROMPT_CHIMES`), and the fourth waits until turn-in is within 3 s at the car's speed (`PROMPT_LAST_S`, `executor.py:98-104`). A car braking for a red still moves, so the prompt still repeats through the deceleration; a creep at 0.3 m/s counts as moving. Approaches from 10 to 45 mph chime 3 or 4 times as before, a 5 mph crawl that chimed 5 or 6 times now chimes 4, and 60 s stopped at a red inside the prompt zone, which chimed 19 times, chimes only while the car moves: on the approach and while braking, and the rest of its four after the green if turn-in is still ahead (`test_executor.TestSignalPrompt`, `test_executor.py:548-829`: `test_no_repeats_at_standstill`, `test_repeats_while_braking_for_a_red`, `test_crawl_is_capped`).

The driver's answer is live until turn-in (`executor._prompt`, `executor.py:1022-1057`). From the moment the prompt falls due, the maneuver is signalled while a same-side blinker is on, and one already on at that moment means that prompt does not chime. A blinker that goes off before turn-in brings the repeats back once it has stayed off `SIGNAL_OFF_S`, 1 s (`executor.py:105-108`), so a stalk let off for a moment and put straight back draws no chime (D21). At turn-in the answer latches: a maneuver turned in without a same-side blinker is logged `unsignalled`, and a blinker after turn-in does not undo that. Hazards never count. A same-side stalk still on from the maneuver before counts: held through two rights it signals the second, and once the wheel cancels it the prompt comes back `SIGNAL_OFF_S` later (D21). The phone sees the prompt and the driver's answer as `next.signal` (section 3.3). `turnZone` starts at the same instant.

The car turns whether or not the driver signals. A driver blinker opposite the maneuver side, held 0.15 s in `turnZone` before commit (`OVERRIDE_S`, `executor.py:132`), counts as `driverOverride`: the maneuver is skipped and a reroute requested. One already on as the zone begins counts too: a driver who signals away 250 m out and holds the stalk gets the skip (`executor._override`, `executor.py:1095-1101`; D22). The exception is the carried stalk. A Toyota stalk cancels itself only as the wheel comes back, 0-2 s after the executor marks a turn `done`. So a blinker on the side of the maneuver that last ended `done`, on without a break since that done, is no signal away until `CARRY_S` (3 s) after the done, or while under `CARRY_M` (10 m) driven since it, but never past `CARRY_MAX_S` (4 s) (`executor._carried`, `executor.py:521-529`; the done and its side are stamped in `_done` and `_taken`, `executor.py:814,1206`). A blinker on the other side is never carried. Once the carried stalk goes off, the next on is the driver's; still on past the window, it is a signal, and an opposite one then skips the turn, also on a car standing past the done. A turn that commits inside the window is kept with the last turn's stalk still on, as a left up to 22 m after a right is (D22). Hazards never count. After commit it is ignored.

**Nav lane changes wait for the driver's stalk**, because the car cannot signal and has no trusted blind-spot sensing:

- Enhanced BSM is alpha, polls only above about 7 mph, and fails silent (critic check 11).
- navd sets `laneNeed` only when route lane data proves the current lane wrong and the lane on that side is one the car can establish (section 5.4, EX-2), after the verdict has held for 0.5 s. The car then plays `tpNavPrompt` "Signal left to change lanes", which is distinct from the turn prompt. It is said when the request starts, at half and at a quarter of the time the request then had left to its deadline (each only while that point is over 11 s out), and 8 s before the deadline unless the request started inside that. Chimes are at least 3 s apart and at most 4 per request (`laneNeedId`), and the text is not listed between chimes. Turn lane requests are paced the same way, with the turn's lane deadline (EX10-LANE-PROMPT-NAG, `executor._need_chime`). For a needed lane the car cannot establish, it sets no `laneNeed` and plays `tpNavHandback` "Take the left lane yourself" / "The car cannot confirm that lane" once per maneuver and side. Outside `turnZone` the driver's stalk then reaches the stock lane change, with stock's own checks, as with no route.
- `laneOk` is published only with `laneNeed`, read live toward that lane (`executor._guidance`). The 0.5 s hold can leave `laneNeed` set with `laneOk` false just after a finished change; the desire helper starts no change then (`desire.py`, the `laneOk` gate).
- A driver blinker rising edge on that side after the request starts the change. A stalk already on must be cycled.
- The 20 mph floor (`:11,61`), the nudge and the brake latches are skipped.

The real limits stay:

- `lateral_active` and `LANE_CHANGE_TIME_MAX`, through the stock `:56` gate;
- a user's `AutoLaneChangeTimer` OFF (-1), through the same gate;
- completion when the model's lane-change probability drops below 0.02 after 0.5 s (`:94`);
- at entry only, the blind-spot and edge checks, which stock applies only in `preLaneChange` (`:75-81`), plus `laneOk` from `lanes.py`;
- a driver blinker the other way cancels the change.

**ALC OFF is respected.** The default `AutoLaneChangeTimer` is `0`, which is NUDGE, not OFF (`params_keys.h:154`, `auto_lane_change.py:15-22`). When the user has set OFF (-1), route acceptance raises `tpNavPrompt` "Lane changes are off: maneuvers that need one will be skipped". A turn whose lane data proves a change is needed is then skipped `laneNotReached` and rerouted. A keep that needs a lane change asks for nothing; it is skipped only once it is within a turn's request distance (max(400 m, 15 s × v)) and still needs the change (EX-10). Turns that need no lane change are unaffected.

### 5.4 Which lane is valid (`lanes.py`)

`lanes.py` counts the lane index from the right road edge, using `modelV2` `laneLines`, `laneLineProbs`, `roadEdges` and `roadEdgeStds`. On a two-way road the left edge lies beyond oncoming traffic, so the count is only meaningful from the right.

The curb side is the route's own (its `driving_side`, which also sets each maneuver's curb flag), not modeld's convention from the driver's seat. When the two differ, the executor counts lanes from the route's curb and says so once per executor, so again after a reroute: `tpNavInfo` "Route drives on the left: lanes read from the left", logged as `curbSide` (EX-17). A document with no `driving_side` reads as right.

**What establishes a lane (EX-2).** A lane line is a position and a probability, with no colour or dash pattern. Away from the curb, a white line with a same-direction lane beyond and a centre line with oncoming lanes beyond read the same, and on an undivided road the far edge lies past the oncoming lanes. The car never asks for, or allows, a change into a lane it cannot establish.

**Changes toward the curb** (right in the US) are allowed only when the model shows two lane lines on that side bounding at least 2.8 m, with a road edge beyond the second line (the low end of `lane_bounds` is 1 or more). Route lane data no longer counts here: the index it would be read against comes from the model, and that strip may be a shoulder or a parking lane. A lane line followed by a road edge is never enough on its own: that is also a freeway shoulder, a bike lane plus a parking lane, or a parking lane against the curb. TurnPilot runs its own edge check at all speeds, because sunnypilot's RELC is off by default (`params_keys.h:196`) and gated to 20 mph or more (`relc.py:17`).

**Changes away from the curb** need lanes the route establishes along the approach of at least the high end of the lane index + 2 (`lanes.lane_ok`). The route describes the junction, not the road 300 m before it. A lane the junction carries straight on (indications `straight`, `through` or `none`) is taken to run back along the approach. A run of turn-only lanes at either end of the junction's list (a left-turn pocket, a right-turn bay, an exit-only lane) may open only 30-75 m before the vertex, so it establishes nothing upstream (`RouteLanes.pockets`, `established`). A `lane_count` with no per-lane list cannot say which lanes are which and establishes nothing (`unlisted`). `oneway` or `divided` alone is never enough: a one-lane one-way street or a divided road with one lane each way has no second lane. Before a curb-side turn-only run has opened, the model counts one lane fewer from the curb, so the lanes the car may be in reach up by that run.

**With no lane data** (every Google route, and OSM ways without lane tags), the car never requests a change away from the curb, and the turn is taken from the current lane. The car prompts "Left turn ahead" when the turn enters `prepare` (at max(400 m, 15 s × v)) with no lane request, unless the signal prompt is due within one chime gap, so it does not hold that prompt back (EX-14). A turn first seen inside its turn-in distance gets "Left turn ahead" as its only announcement (EX-12). A driver who wants another lane changes lanes the stock way before the turn prompt (stock `DesireHelper` rules: the 20 mph floor, nudge or ALC, blind spot). From the prompt on, the turn-side blinker is a turn signal only (section 5.3). This keeps execution-first's "target the leftmost lane" default out, and it cannot loop on skips.

**Skip and reroute for lanes** happens only when lane data proves every lane the car may be in invalid, held for 0.5 s, and the valid lane is not reached by the deadline:

- max(60 m, the turn prompt distance, the `turnZone` distance) before an urban turn, so a lane request always ends before the turn-side blinker starts meaning "turn";
- max(300 m, 12 s × v) before a gore.

Requests start at max(400 m, 15 s × v) before a turn, and at n × max(800 m, 30 s × v) before a keep, n being the lanes to cross (at least 1; EX-10, `lanes.lane_request_start`, `lanes_to_cross`). The cause is `laneNotReached`. Each request's "Signal left to change lanes" follows the chime schedule in section 5.3.

Three rules soften the deadline:

- **Pockets (EX-9).** When the nearest valid lane for every lane the car may be in lies in the far-end turn-only run, only the driver can take it, once it opens. The turn is then skipped at the first-pulse distance, not at the request deadline, which can put the skip inside `turnZone`, after the turn prompt. A turn-only bay at the curb end gets no such deferral. The model counts it only once it opens, so until then the car may be in it (`lanes._candidates`). A bay that opens under about 60 m before the junction, inside the deadline, leaves a car in the through lane proven wrong too late, and the turn is skipped and rerouted (D17).
- **A change under way (EX-10).** A lane change in progress, or one that ended under 1 s ago (`LANE_SETTLE_S`, so the debounced verdicts have not yet seen it), puts the skip off, down to the first-pulse distance for a turn and 60 m before the gore for a keep (`keep_lead_min_m`). Below those it is too late.
- **No first pulse from a wrong lane.** Past the deadline, no first pulse goes out while the car is proven in a wrong lane; the skip or the right lane comes first.

**What the model cannot tell.** It cannot tell a double yellow from a white line, and it knows nothing of bus or turn-only lanes without route data. "Never change into an invalid lane" therefore holds as far as the lanes the car can establish, and the driver's eyes at the stalk for the rest. At a junction with both a left pocket and a right-turn bay, once the bay opens, a car left in the leftmost through lane gives the same lane bounds, (1,2), as a car in the pocket. That frame proves no lane wrong, so the turn goes out from it, possibly across the pocket after the driver ignored "Take the left lane yourself" (EX-9, section 11).

### 5.5 Pulse timing

modeld feeds the model rising edges only, and zeroes index 0 (`modeld.py:213-216`, `modeld_v2/modeld.py:169-173`).

- **Edges.** On a `pulseSeq` change with `lateral_active`, the helper outputs one `none` frame, then the desire. Between edges it holds the value, including through `latActive` gaps (lateral is off at 0.3 m/s or less, `controlsd.py:114,119-120`) and intent gaps shorter than the stale threshold (section 5.3). Dropping to `none` and back would be an unplanned edge. An edge requested while `lateral_active` is false is dropped, and navd's response check re-requests it. navd itself sends no edge while `carControl.latActive` is false, or while plannerd does not apply its speed cap (section 5.9). A turn whose vertex the car passes without a pulse is judged by what the car does (section 5.2).
- **Queue length Q.** In stock modeld, Q is 132: the `state_desire_q` length read from the model header (critic gap 1). modeld_v2 assigns `DH.turn_repulse = min(desire_frames) - 2` after construction (`modeld_v2/modeld.py:378-380`). The subclass's `turn_repulse` property setter records Q = value + 2 when that assignment happens after `__init__`. The helper writes Q to `TurnPilotModelStatus`, so navd's resume rule uses the same value.
- **Refresh pulses.** While `repulseOk` (approach, under 15 deg turned), the helper sends a refresh edge when the last edge is Q - 6 frames old, 6 frames before it leaves memory.
- **Stock re-pulse not used.** Nav never uses the stock `turn_frames % turn_repulse` re-pulse (`desire_helper.py:105-107`). It ignores `lateral_active`, and with stock modeld's 98 it fires inside the 132-frame memory.

**Schedule.** These are v1's method and constants, provisional until WP0 and the car kit:

- **Curb side** (right): one pulse, anchored on vision. v1 found that the model takes the first opening on the desired side, and GPS alone (WP4 accepts a 3 m median and 5 m p95 along-route error) would land an 8 m pulse anywhere from about 3 to 13 m before the vertex.
  - GPS opens a window 20 m before the vertex.
  - Inside the window, the pulse fires when `lanes.py`'s anchor detector sees the turn-side road edge open (a break in `modelV2.roadEdges`, or the lane lines ending; WP0 sets the detector and its thresholds) at 8 m or less ahead, and the anchor agrees with GPS: |d_gps - d_anchor| ≤ max(4 m, 2 × `s_std`). An opening that disagrees, such as a driveway 15 m short of the junction, is ignored.
  - If no agreeing anchor appears by the hard deadline at d_gps = 5 m, the pulse fires there only when `s_std` ≤ 2 m. Otherwise the maneuver is skipped `positionUntrusted`.
  - Every pulse logs its trigger (`anchor` or `gps`). The anchor detector is unverified until WP0 measures it on the demo route's junctions.
- **Far side** (left): the first pulse at clamp(6 s × v, 15 m, 40 m).
  - With `junction.openings` data, the first pulse waits until the car is past the last opening on the turn side.
  - Without that data, the lead is capped at 20 m.
  - An entry pulse goes out at 10 m unless an edge went out in the last 1.5 s.
- **Keeps:** the first pulse at max(60 m, 5 s × v) before the gore, only when the keep lane rule holds (section 5.12); refresh by the Q - 6 rule up to the gore, and none past it; the keep ends 20 m past the gore (section 5.2).
- **No first pulse into a turn the car arrives at too fast.** A turn's first pulse (`executor._approach`) is withheld on any tick whose skip-test verdict (the law, caps and hold of section 5.8) puts turn-in over v_turn plus the tolerance. The pulse waits, and the skip test's 5-frame count skips the turn as `tooFast` (EX1-UNPLACED-COMMIT). Both use one prediction per tick, so a tick that counts toward a skip never also commits. Once any verdict has judged the turn too fast, the pulse also waits until 5 consecutive verdicts (`skip_frames`) say it is not, the same count the skip uses, so one low `aEgo` or `aTarget` reading during the skip count cannot commit a turn the count would skip (R2-GUARD-FLICKER). A turn never judged fast commits on its first verdict, so a turn a few metres after the last pulses at once (EX-12). Keeps have no corner speed and are never withheld. The whole guard is `executor._commit_blocked`, called from `_approach` right before `_commit`. It covers a turn the tracker places only inside its window, such as a cold start or a fix returning after a GPS gap, which used to be pulsed at 8.2-13.4 m/s. Its cost in the stage 3d sweeps: 18 of 1,800 runs with noisy readings that used to complete are skipped `tooFast` (10 of them had turned in over the limit, 8 under it by at most 0.04 m/s), and some first pulses go out later, by up to 1.2 m in the late-fix and reroute sweeps and 7.8 m with noisy readings. Verdicts that keep alternating complete neither count and carry the turn past its vertex unpulsed (section 5.2; section 11). Re-entry edges after commit (section 5.7) do not pass through this guard, and no edge goes out while stopping in any case (`executor._edge_ok`).
- **No new edge** after 15 deg turned, or while the model's planned curvature toward the side exceeds 0.005 1/m. The one exception is the resume edge below.
- **Resume after a long stop.** modeld runs and swaps its state queues on every frame, standstill included (`modeld.py:230-231`), so a yield longer than Q frames (6.6 s at Q = 132) erases the turn desire with the car part-way into the junction. If the car spent at least Q - 6 frames at standstill during `executing` and has turned less than angle - 30 deg, exactly one fresh edge goes out when `latActive` returns and `stopping` clears. The yaw-based done and clear bound it. WP0 and R4 measure it on a replayed pedestrian yield if the demo route has one; otherwise R7.
- **Re-entry after a stop before turn-in.** Section 5.7: the entry edge is a new first pulse and obeys this schedule's window.
- **Model swap mid-drive.** Both runners fall back from the big model to the small one on a runtime error (`modeld.py:448`, `modeld_v2/modeld.py:488`), and the small model never received the pulses. navd watches `modelV2.big` (`log.capnp:1065`, set every frame at `modeld.py:473` and `modeld_v2/modeld.py:514`). On a flip, navd reloads the profile and logs the cause. A stepping executor raises a chimed `tpNavPrompt` "Model changed: turn timing not calibrated"; otherwise, while navd follows a route, it is a silent `tpNavInfo` notice, and with no route nothing is listed (K9, DRV-1). A committed maneuver with under 15 deg turned gets a fresh `pulseSeq`, because the new model has no memory of the old pulse. An executing turn gets `tpNavTakeControl` "TAKE CONTROL" / "Model changed mid-turn"; the car keeps steering, and done and the clear run on yaw as usual.
- **Response check.** Within the profile's `response.window_s` of the edge (provisional 1.0 s), the model's plan must move toward the side: its lateral offset at `reach` m of arc reaches `plan_dy_min_m`, or its heading within that arc passes `plan_heading_min_deg` (`tuning.Response`). `desireState` is not used, because it echoes every pulse (WP0). Otherwise one more edge is allowed, then the maneuver is `missed`: `tpNavSkip` "Turn missed" and a reroute request.
- **Done** at turned >= max(25 deg, angle - 10 deg), or by one of the exits in section 5.2. navd then increments `clearSeq` and drops the desire to `none`. v1 measured both failure modes this rule avoids: clearing at 5-16 deg made the model abandon the turn, and a leftover pulse after 55 deg turned the car 122-126 deg into the curb.
- **No "Turning" alert.** The helper leaves `lane_turn_direction` at `none` during nav maneuvers, so sunnypilot's LOW-priority "Turning Left/Right" alert (`selfdrived.py:385-389`) never covers TurnPilot's alerts, and the navigation panel shows the turn instead (section 6).
- **Blendful.** Holding the desire keeps Blendful off for the whole maneuver (`modeld_v2/modeld.py:507`), as intended.

### 5.6 Desire-memory clear (unverified until R4 and the car)

`DH.before_run(sm, runners)` runs once per frame, immediately before `model.run` (U10, U12). That is after the previous run swapped its state buffers (`modeld.py:230-231`; `model_adapters.py:206-208`), so it touches the buffer the next run reads. On a new `clearSeq`, or when the local finish reaches its clear point (section 5.9), it calls `clear_turn_memory(runners)` and drops the held desire. `before_run` also integrates the helper's own turned-angle estimate from `sm['carState'].vEgo` and `sm['controlsState'].curvature`.

`clear_turn_memory` first de-duplicates the runners by identity and drops `None`: in modeld_v2, `small_model` can be `None`, and after a fallback `model` is the same object as `small_model` (`modeld_v2/modeld.py:333-335,491`). For each remaining runner it zeroes channels 1-2 (turnLeft, turnRight; slice `1:3`) of the desire history:

- **Stock `ModelState`:** keys in `model.state_pairs` containing `desire` only. `pack_inputs` also puts a `desire` pulse view into `input_queues` (`modeld.py:196-198`), and that one must not be touched. The target is `state_desire_q` (132, 1, 8).
- **modeld_v2 `NativeTinygradAdapter`:** the same rule on `model.adapter.state_pairs` (`model_adapters.py:156,170-171`).
- **modeld_v2 stock-dependency adapters:** `adapter.input_queues['desire_q']`, shape (frame_skip × N, ., 8) (`stock_dependencies.py:139`). This queue is shifted inside the jitted graph, so whether an in-place zero survives is unverified per layout.

The write uses warmup's pattern: read to numpy (about 4 KB), zero, then `assign(...).realize()` (`modeld.py:245`).

**Feedback to navd.** modeld has no message path to selfdrived: it publishes only `modelV2`, `drivingModelData`, `cameraOdometry` and `modelDataV2SP` (`modeld.py:324`), and `ModelDataV2SP` has no field for this (`custom.capnp:467-484`). The helper therefore writes `TurnPilotModelStatus` (section 2.3) with the layout (`stock`, `native`, `stockdep` or `unknown`), Q, `big`, the last `clearSeq` applied and whether the clear succeeded. navd polls it at 2 Hz. An unknown layout, a failed clear, or a published `clearSeq` the helper has not applied within 2 s (`CLEAR_CONFIRM_S`; the helper's `clear_seq_baseline` is not counted) raises a silent `tpNavInfo` notice "Turn memory clear unsupported on this model" once per drive, through the intent's `alerts` list (K9, K10). The first two are raised only while navd follows a route (DRV-1). The turn still runs, and the over-rotation detector (section 5.11) is the backstop.

The clear fires in four cases:

- at done;
- on any abort before turn-in;
- when stopping begins after a pulse with less than 5 deg turned (section 5.7);
- in the local finish, at the done angle or at standstill under 5 deg (section 5.9).

Unverified: whether intent also persists in `state_feat_q`, and the read-back cost over the chestnut's USB GPU.

### 5.7 Red always means stop

There is no light detector in v2. Stopping comes from the model's e2e candidate, always in the planner's `min()` (`longitudinal_planner.py:117-131`). `shouldStop` alone is useless while moving: `should_stop` is `v_ego < 0.3 and a_target < 0.1` (`drive_helpers.py:16-17`; also `modeld.py:76`, `modeld_v2/modeld.py:252`). navd therefore computes `stopping` as true when any of these holds:

- `modelV2.action.shouldStop`;
- `longitudinalPlan.shouldStop` (`log.capnp:1247`);
- the model plan reaches below 0.5 m/s at a plan point whose `position.x` is no more than `d_junction + 5 m` (`fill_model_msg.py:91-92`);
- the car is at standstill.

While stopping, no turn or keep edge goes out. A right at a red therefore waits at the line with no desire in the model.

If stopping starts after a pulse with less than 5 deg turned, navd increments `clearSeq`. When the plan clears and `latActive` holds, the entry edge is treated as a new first pulse. It obeys the same schedule window (section 5.5): curb side only inside the vision-anchored window at 8 m or less, far side only past the last opening and within the lead or the 20 m cap. It goes out only if the car has turned less than 15 deg. A car that stopped in a queue 30 m short of the junction therefore does not re-pulse when the queue moves, and cannot take a driveway or an earlier street on the turn side. A car that waits in the junction at or past the vertex by odometry (a far-side left giving way) is still to turn, and gets its new first pulse when it moves, down to 10 m past the vertex. Straight on to there is not a turn taken: the maneuver is `missed` (EX-5). TurnPilot never supplies a "go", so there is no right on red. v1's 11-06 failure (a turn desire pulled the car through a red right) is addressed only as far as the model sees the light.

A false positive (a queue of cars) only delays the pulse. A false negative leaves stock behaviour plus a pulse, which is the logged residual risk.

### 5.8 Turn speed, skip and reroute

**Corner speed.** v_turn is the lower of two physical limits:

- **Lateral:** v_lat = sqrt(0.8 × `CP.maxLateralAccel` × R). For `TOYOTA_PRIUS` that is 0.8 × 1.502 = 1.2 m/s^2 (`opendbc_repo/opendbc/car/torque_data/params.toml:69`).
- **Steering rate:** v_rate = ω_max × L_ramp / δ(R), where δ(R) = steerRatio × atan(wheelbase / R) in degrees of wheel, with steerRatio 15.74 and wheelbase 2.7 m (`opendbc_repo/opendbc/car/toyota/values.py:234`). L_ramp is the distance over which the wheel winds up at turn-in, provisionally 6 m. ω_max is provisionally 90 deg/s, 0.9 × the 100 deg/s at which the Toyota carcontroller starts cutting the steer request (`carcontroller.py:34-35,121-122`): above that rate, `common_fault_avoidance` drops the request bit for one frame after every 17 consecutive frames (`opendbc_repo/opendbc/car/lateral.py:174-192`). The EPS's real authority is what limits the turn, and WP14 measures both constants.

| Corner | R | Wheel angle | v_lat | v_rate | v_turn |
|---|---|---|---|---|---|
| 90 deg curb-side right | 8 m | 293.5 deg | 3.10 m/s | 1.84 m/s | 1.84 m/s |
| 90 deg far-side left | 12 m | 199.6 deg | 3.79 m/s | 2.71 m/s | 2.71 m/s |

Once the model responds to the pulse, R is re-taken from its plan as 1 / κmax, with κmax = max |`orientationRate.z` / `velocity.x`| over plan points up to 3 s with `velocity.x` above 1 m/s, and both limits are applied to that R. A first reading is often wider than the corner (a clothoid entry partly in view, a junction not yet resolved), so the plan's R follows EX-7 (`executor._corner_speeds`, `speed_model.plan_corner`):

- Up to turn-in, the plan's R only tightens the route's corner, so the car can still meet the route's corner, or a later, tighter reading, when it turns in.
- From turn-in, the plan's R may raise the corner speed, but only once a reading has shown the whole corner: the plan's heading toward the side reaches the remaining angle less the done margin somewhere along the plan. A wide turn is then not taken at 4 mph.
- Readings go on into the turn while a raised speed stands, so a later, tighter reading takes it back at once. The raise climbs from the route corner's speed along the approach curve's mirror image (`speed_model.corner_command`), so the car never carries more speed than it can shed again at 1.5 m/s^2.

The skip test and NavSpeed use the same functions from `speed_model.py`.

**Why the stock cruise law needs a hunk.** The planner turns `v_target` into `v_cruise`. `get_cruise_accel` is `clip(v_cruise - v, a_min, ACCEL_MAX)` with `ACCEL_MAX = 2.0`, followed by a jerk window from min(a_cruise_prev, a_target_prev) - j × dt to a_cruise_prev + j × dt (`longitudinal_planner.py:28-33`, `opendbc_repo/opendbc/car/interfaces.py:28`). That is a proportional law with gain 1/s, clipped below at `A_CRUISE_MIN = -0.5` (`longitudinal_planner.py:23`). Two consequences:

- The car trails any published curve by roughly its decel in m/s.
- At -0.5, slowing from 35 mph to a 90 deg curb-side right starts about 240 m out and still arrives 2.4 m/s fast.

I simulated the law with its real bounds (`ACCEL_MAX`, the a_target_prev jerk floor), the jerk table, a 0.3 s actuator lag, a set speed equal to the start speed and turn-in 5 m before the vertex (`scratchpad/design/final/approach_sim3.py`). The earlier simulation (`scratchpad/design/synth/approach_sim2.py`) hardcoded a 1.5 upper clip and a_prev only; for these approaches the two give identical numbers, because neither bound binds while decelerating with a non-binding e2e accel. Onset is the distance at which achieved decel first exceeds 0.05 m/s^2:

| Setup (v_turn 1.84 m/s, curb-side right) | Onset from 20 mph | 25 mph | 30 mph | 35 mph | Speed at turn-in | Peak decel (m/s^2) |
|---|---|---|---|---|---|---|
| clip -0.5, curve 0.5, no lag compensation | 78 m | 124 m | 178 m | 241 m | 3.37-4.22 m/s | 0.50 |
| clip -1.5, curve 1.0, no compensation | 41 m | 64 m | 90 m | 122 m | 3.30-3.32 m/s | 1.41 |
| clip -1.5, curve 1.0, command lowered by 1.0 m/s, floor at v_turn | 51 m | 76 m | 105 m | 138 m | 2.10 m/s | 1.00 |
| the same with the floor at v_turn - 0.4 m/s (shipped) | 51 m | 76 m | 105 m | 138 m | 1.88-1.90 m/s | 1.00 |

With the floor at v_turn the car arrives 0.26 m/s over, which at R = 8 m asks about 103 deg/s of wheel, past the 100 deg/s guard. Lowering the floor by 0.4 m/s (`scratchpad/design/final/approach_sim4.py`) brings arrival to 1.88-1.90 m/s, about 93 deg/s, with the same onset and peak decel. With v_turn 2.71 m/s (a 90 deg left) the shipped row starts 48-136 m out and arrives at 2.75-2.78 m/s. In steady approach the shipped law never reaches the 1.5 clip. The clip is headroom for the jerk-limited catch-up when a route or a re-taken v_turn arrives late.

**What ships:**

- **Published command.** NavSpeed publishes v_cmd(d) = max(v_turn - 0.4 m/s, v_cap(d) - 1.0 m/s), where v_cap(d) = sqrt(v_turn^2 + 2 × 1.0 × max(d - 5, 0)). The source is `turnPilot`, the value is `(v_cmd, a_ego)`, and `a_ego` is the incoming argument passed through unchanged, as the `cruise` entry (`longitudinal_planner.py:79` in sunnypilot) and SCC-Map (`map_controller.py:99-100`) do. That matters because `:90` reseeds `output_a_target` from it for the MPC.
- **Several turns.** The command is the lowest v_cmd(d) over every turn navd caps on: the committed turn, the last committed turn until it releases, and the turns ahead up to the first skipped or missed one, each on its distance once placed, or on the near edge of a coarse estimate before then (section 5.1).
- **Approach hold (EX-3).** A car below the curve, after a stop or a slow start near a turn or behind the last turn's cap, would be pulled up toward v_cmd(d) at up to `ACCEL_MAX` and reach turn-in faster than it can shed. With openpilot longitudinal, navd therefore holds the command at the highest constant speed H under which the cruise law still reaches the guarded turn's turn-in (the nearest within 100 m whose turn-in is ahead) at no more than v_turn + 0.15 m/s - 0.05 m/s (`speed_model.approach_hold`). The hold is never above the plain command, so a car on or above the curve gets the law above unchanged. From last tick's hold the search gallops up or down by what the law needs, releasing the hold once the guarded turn's own command meets the aim. When a hold starts, it bisects between that command and the floor. It uses at most 8 predictions per tick. If they run out, the best hold proven to meet the aim stands, or, with none proven, the lowest one proven to fail; it never restarts from the floor, which on the 3b ladder dropped the published command by up to 4.9 m/s for one tick (APPROACH-HOLD-CHATTER). When no hold down to the floor (v_turn - 0.4 m/s) meets the aim, the hold is released before commit, and the skip test decides. For the committed turn (the guarded turn is the one committed, before its turn-in) no skip test runs, so the hold stays at the floor instead of releasing to the plain curve, which would pull the car over the limit (R1-HOLD-GIVEUP-AFTER-COMMIT, `approach_hold(committed=)`, `executor._v_target`). Under noisy readings the published command can then flap between the floor and a regained hold (section 11). Its start and end are logged (`hold`). Its timing on the device is unmeasured.
- **Release.** The `turnPilot` source returns no cap (`vTarget = 255`) once the car is 10 m past the vertex by odometry, whatever the phase, so a maneuver stuck in a phase can never hold the car slow on the new road. A turn still `executing` keeps its cap until it ends (EX-5, section 5.2).
- **Clip.** `tp_a_cruise_min` is -1.5 while `turnPilot` is the binding source and 0 otherwise. U14 (`a_cruise_min = min(a_cruise_min, self.tp_a_cruise_min)`, after `:90`, where the binding source is known) lowers the clip only then. The `forceDecel` path is unaffected, because its cruise target of 0 wins the `min()`.
- **Ordering.** The clip (1.5) is at least the decel the skip test assumes (it simulates with the 1.5 clip), which is at least the curve decel (1.0). A clip at 1.5 m/s^2 is a firm but ordinary stop, far from Toyota's -3.5 limit, which fits "never brake hard for a turn".
- **The model can brake harder.** The e2e candidate still wins `min()` when the model wants more, and no plan counts on it.

**Skip test** (pre-commit, every frame in `prepare`/`armed`). `speed_model.py` integrates the same cruise law forward from the current speed and accel, with `ACCEL_MAX`, the jerk window carrying a_target_prev, the -1.5 clip and 0.3 s lag, under exactly the command NavSpeed is sent: the lowest command of every cap, under the approach hold (EX-4, `speed_model.predict`). A turn just after another is therefore not skipped for a pull the car never gets, and a car at a standstill moves off in the prediction when the law pulls it. If the predicted speed at turn-in exceeds v_turn plus a tolerance for 5 consecutive frames, the maneuver is `skipped` (`tooFast`). No first pulse goes out on a tick with that verdict, and once a verdict has been too fast, none until 5 consecutive verdicts are not (section 5.5), so a turn placed late at speed waits for this count instead of being pulsed. The test pauses while stopping (the car then reaches the junction from a stop) and while the turn's position is not placed. It skips only while `carControl.latActive` is true: no pulse goes out while openpilot does not steer, so the driver takes the corner at their own speed and the vertex decides (section 5.2). The test keeps counting meanwhile, so it skips at once if lateral comes on too fast. The tolerance is 0.5 m/s when the lateral limit binds and 0.15 m/s when the steering-rate limit binds (0.15 m/s is about 7 deg/s of wheel at R = 8 m, which keeps the rate under 100 deg/s). A skip means:

- no desire;
- `tpNavSkip` "Turn skipped: too fast";
- a reroute request with `avoid`;
- the car keeps its lane at normal speed.

Other skip causes: `laneNotReached`, `positionUntrusted` (section 5.1 gate, and the curb pulse's deadline case in section 5.5), `driverOverride`, `startsBehind` (at the route's start only, section 5.2), `alreadyPassed` (first seen behind the car once the route is underway, with no reroute, section 5.2), `headingUnverified` (section 5.1) and `positionJump` (a vertex passed without a pulse after a tracker jump, section 5.2). Each plays "Turn skipped: <cause>" with the texts in section 6. Nothing skips after `committed`.

**Without openpilot longitudinal** (Alpha Long off), NavSpeed cannot slow the car. navd raises a silent `tpNavInfo` "Turn speed control unavailable" once per drive (K9) and a chimed `tpNavPrompt` "Slow for turn" before each turn. The skip test then assumes the driver brakes at the curve's 1.0 m/s^2, and there is no approach hold.

**When plannerd does not apply the cap.** With openpilot longitudinal, navd checks `longitudinalPlanSP` every tick. A planner target above every cap navd sent in the last 0.5 s, on 3 plans in a row, means NavSpeed is not applying it (a NavSpeed fault, or navd's intent stale or faulted as NavSpeed sees it). navd then raises `tpNavHandback` "Turn speed control lost: you take the turns" once, or `tpNavTakeControl` "TAKE CONTROL" / "Turn speed control lost" if a maneuver is committed, and the executor sees openpilot lateral as off: no edge goes out, prompts still go out by distance, and a turn reached unpulsed is judged by what the car does (`navd._check_cap`, `LateralOff`). When `turnPilot` is seen binding at a recent cap on 10 plans in a row, the edges return with a silent `tpNavInfo` "Turn speed control back".

### 5.9 Faults and handback

TurnPilot never disengages openpilot (D15). Its failures end in one of two ways, and neither changes engagement.

**Navigation endings and handbacks** are `tpNavHandback` (PERMANENT, `tp_handback` chime): no new route, phone gone, GPS lost, repeated reroutes, a manual maneuver ahead, a lane the car cannot confirm (section 5.4), waiting for GPS (section 5.1), turn speed control lost (section 5.8), navd not responding or unreadable, a NavSpeed fault (below), and a route the car cannot execute without a turn timing profile (below). The cause is logged and appears in status. openpilot keeps driving as stock sunnypilot. This follows the 10-30 "always drive" and 11-07 "no give-up handbacks" rulings.

**Take-control warnings** are `tpNavTakeControl` (WARNING, `promptRepeat`): turn too tight or turning too far (section 5.11), model changed mid-turn (section 5.5), turn speed control lost with a maneuver committed (section 5.8), navigation stopped mid-turn (below). The car keeps steering, because dropping lateral mid-turn is worse and a turn under way is never cancelled. Driver torque takes over through MADS overriding. selfdrived shows a WARNING alert only while openpilot is active.

**When navd stops.** Intent counts as stopped when it is older than the stale threshold by `recv_time`, or when navd sets `fault` (3 consecutive failed ticks; an intent navd cannot build is replaced by the minimal fault intent, so nothing a document holds raises out of navd's tick, NAV-1). A `navRoute`, `navInstruction` or RawData0 output that raises fails the tick without stopping the others or the intent, and a failed `navInstruction` build stays the tick's failure until a build succeeds (`navd._publish`). An intent holding an enum value outside this build's schema also counts as stopped, in modeld, plannerd, controlsd and selfdrived alike (`intent.unknown_raws`, DRV-3), and its alerts read "Navigation stopped: navd message unreadable". The threshold is provisionally 0.5 s; R6 measures navd's p99.9 tick gap on the device before it is fixed. navd parses documents in a worker thread, so a large document cannot stall the tick that publishes intent. Three components react on their own, so no single dead process leaves a turn unsafe:

- **The desire helper (local finish).** It keeps `maneuverAngle`, `maneuverSide` and `phase` from the last fresh intent, and has integrated its own turned angle since the first edge as the sum of `vEgo × curvature × dt`. modeld's SubMaster already carries `carState` and `controlsState` (`modeld.py:326-327`), and U10/U12 pass that `sm` to `before_run`. On a stop during `committed` or `executing`, it drops the desire to `none`; the pulse already in memory keeps the turn going for up to Q frames. It runs `clear_turn_memory` when its turned angle reaches max(25 deg, angle - 10 deg), or at once if the car is at standstill with under 5 deg turned. It then stays at `none` until a new `pulseSeq` (section 5.3) and records `local_finish` in `TurnPilotModelStatus`.
- **NavSpeed in plannerd.** In any state, idle included (navd publishes intent at 20 Hz onroad and offroad, even with no route), it raises `tpNavHandback` "Navigation stopped: navd not responding" once per stop, and logs the cause. Intent never seen since plannerd started is not a stop by itself, so a planner without navd (tests, process replay) stays inert. NavSpeed's own `managerState` reader makes it one when the manager means to run navd and navd is not running for 2 s (it crashed), or has run for 10 s without one intent arriving (it hung before its first publish) (K11). If the last fresh phase was `committed` or `executing`, it also keeps the speed cap: it dead-reckons the distance from the last `maneuverDistance` with `carState.vEgo`, keeps publishing v_cmd(d) until 10 m past the vertex, and raises `tpNavTakeControl` "TAKE CONTROL" / "Navigation stopped mid-turn". With nothing committed, the cap releases at once. Without the cap, a committed left with its pulse in memory would be taken at cruise speed. Fresh intent withdraws a stop's handback.
- **NavSpeed's announcements.** selfdrived drops plannerd's events until it has initialized (up to 6 s into a drive), and its 5 s startup alert outranks every TurnPilot alert, so an alert listed for a few frames at drive start would never be shown. Each alert NavSpeed raises on its own is listed for at least 3 planner frames, and on until NavSpeed's own `selfdriveState` reader has seen it as the current alert for 2.5 s, waiting at most 15 s. A `tpNavTakeControl` raised while openpilot is not active is listed for the 15 s and logged as not shown.
- **NavSpeed's own faults.** A plannerd crash would disengage openpilot, so no exception leaves NavSpeed: its constructor, `update()`, `v_target` and `a_cruise_min` each catch it. A fault starts a fault episode: NavSpeed's outputs are stock (`v_target` no cap, `a_cruise_min` 0), the exception is logged once, `tpNavHandback` is raised once (shown as "Navigation stopped" while navd's intent is fresh; none if a navd stop was already announced), and `tpNavTakeControl` once if a maneuver was committed. Its outputs return only after 20 planner frames (1 s) in a row without a fault, so a fault that recurs keeps them stock and raises nothing more. A turn timing profile that does not load is such a fault for the whole plannerd run: every update raises without one, and NavSpeed still relays the TurnPilot events navd lists (below). navd sees the planner's target above its cap and stops sending edges (section 5.8).
- **A broken turn timing profile (DRV-2).** navd has no profile when the running model's profile does not load, or when `provisional.json` itself does not. It then shows a route (`navRoute`, `navInstruction`, status) but never builds its executor, so there is no desire, no cap, no RES prompt and no intent fault (`navd._no_profile`, `navd._idle`). Once per route and drive, when it starts following the route onroad, navd lists `tpNavHandback` "Turn timing profile unreadable: you take the turns", held for a screen free of other TurnPilot alerts, and raises it through the link so that `status.alert` names the cause. With only the model's profile broken, the desire helper, NavSpeed and selfdrived fall back to `provisional.json` (`desire._load_profiles`), and the car shows navd's text. With `provisional.json` broken, nothing has a profile. The desire helper is the stock `DesireHelper` and reads no intent, and `blinker_view` gives the stock view. NavSpeed faults as plannerd starts: one handback, then stock outputs for the whole plannerd run. It still relays the TurnPilot events navd lists, reading intent with a fixed 0.5 s stale threshold (`FALLBACK_STALE_S`, provisional's value), so navd's no-profile handback reaches selfdrived mid-drive. selfdrived, also without a profile, shows each relayed alert with its event's generic text and "Turn timing profile unreadable" on the second line: the handback reads "Navigation stopped" / "Turn timing profile unreadable" (`events.PROFILE_ALERTS`). Without a profile, NavSpeed tracks no maneuver and announces no navd stop. With no executor nothing marks arrival, so such a route stays until a cancel or expiry and resumes at each drive.
- **selfdrived.** Its TurnPilot alert callbacks and `tp_hold_prompt()` catch their own exceptions and fall back to each event's generic text and to stock's `resumeRequired` banner, so TurnPilot can never crash selfdrived (`events.py`). navd and mapsd are in `ignored_processes` (U17). A crash, a crash loop after a re-sync, or a renderer death no longer raises `processNotRunning` (`selfdrived.py:415-421`), which carries NO_ENTRY and SOFT_DISABLE (`events.py:696-699`). navd catches every per-tick exception anyway, and the manager does not restart dead processes, so navigation stays off for the rest of that drive.

**Why `tpFault` is gone.** The earlier plan soft-disabled through a wrapper at `selfdrived.py:660` when intent went stale, or navd faulted, while a maneuver was committed. That disengaged mid-turn, against "never cancel a turn under way", and it did not stop the failure it targeted: the queued pulse stays in model memory for up to 6.6 s, and nothing cleared it during the 3 s soft disable. Once the clear runs locally in modeld and navd's death is no longer engage-critical, no trigger is left. The wrapper hunk, `handback.py` and the one-shot latch are dropped.

**Also dropped from the graft lists:** "GPS lost with a maneuver within 30 s" (judge 1) and "position lost while committed" (judge 2) are not handbacks. Before commit, an untrusted position is a `positionUntrusted` skip. After commit, done and the clear run on yaw (section 5.1), so a GPS loss leaves nothing unsafe.

### 5.10 Stops and resume

Without the stop-and-go hack or an interceptor, the Toyota carcontroller requests standstill on stopping: the condition is `enableGasInterceptor or not STOP_AND_GO_HACK` (`opendbc_repo/opendbc/car/toyota/carcontroller.py:183-185`, the critic's corrected reading). `longcontrol` then holds in `stopping` while `cruise_standstill` is set (`longcontrol.py:13-15`). Stock `resumeRequired` is silent (WARNING, no sound, `events.py:408-414`).

- **The prompt.** navd raises a chimed `tpNavPrompt` "Car holding: press RES when clear" when `wants_go` (`nav/resume.py`) holds: `cruiseState.standstill` is set, `modelV2.action.desiredAcceleration` has been above 0.2 for 0.5 s, `modelV2.action.shouldStop` is false, and no lead is closer than 4 m (`radarState.leadOne`). The predicate leaves out the `stopping` verdict and `longitudinalPlan.shouldStop`, because both are true at any standstill and would suppress the prompt forever. The wording asks the driver to judge the road, so it is not a go cue at a light. It runs only while navd follows a route the link executes, a turn timing profile is loaded, and openpilot longitudinal is on: the executor runs it while it steps, and navd itself before the executor is built. With no route navd lists nothing and the stock banner stays as it is (DRV-1); `test_no_route_parity.py` checks this against 88990b7f7 at held standstills (D16).
- **Stock's banner.** For Toyota with openpilot longitudinal, stock raises `resumeRequired` (WARNING, LOW, silent) at standstill whenever the planner wants to resume (`openpilot/selfdrive/car/car_events.py:62-67`). At LOW it would outrank the LOWEST TurnPilot prompt, so the chime would never play. navd sets `holdPrompt` exactly while the RES prompt is in the intent's `alerts` list, and U19 removes `resumeRequired` in sunnypilot's car-specific events, the same way sunnypilot already removes it for interceptor cars (`car_specific.py:45-49`). If navd stops, `holdPrompt` goes stale and the stock banner returns.
- **Seeing RES.** The SmartDSU path emits only `gapAdjustCruise` as a button event (`opendbc_repo/opendbc/car/toyota/carstate.py:205-208`), so RES is seen as `cruiseState.standstill` falling.
- **The hack.** `ToyotaStopAndGoHack` (`params_keys.h:255`, alpha) is enabled only after the calibration kit's 120 s standstill hold test passes in an empty lot.
- **The pedal.** A comma pedal (0x201) is the hardware alternative: `longcontrol` ignores cruise standstill with an interceptor (critic gap 9).

### 5.11 Undershoot and over-rotation

The Prius holds about 1.5 m/s^2 lateral, so 90 deg urban turns run wide (research). Stock is blind here:

- `steerSaturated` needs more than 10 m/s (`latcontrol.py:11,26-27`);
- the torque integrators freeze below 5 m/s (`latcontrol_torque.py:100`).

**Undershoot trigger.** During `executing`, sign × (`desiredCurvature` - `curvature`) > 0.3 × |`desiredCurvature`| for 0.5 s with |`desiredCurvature`| > 0.03 1/m. Both values come from `controlsState`. A projected exit miss over 1.5 m also triggers it.

**Over-rotation trigger.** During `executing`, and for 30 m of travel after the turn ends, turned angle exceeds angle + 30 deg. This catches a memory clear that did not take. Once a later maneuver commits, the yaw is that maneuver's, so the ended turn's watch stops checking: a second turn to the same side within the watch is the route, not over-rotation (EX-8). The watch still carries the ended turn's cap until 10 m past its vertex.

**Response.** `tpNavTakeControl` (WARNING, `promptRepeat`) "TAKE CONTROL" / "Turn too tight" or "TAKE CONTROL" / "Turning too far". The car keeps steering and does not disengage. Driver torque takes over through MADS overriding. `torqueState` outputs are logged for the calibration kit.

### 5.12 Forks, exits, manual maneuvers, arrival

**Forks and exits.** Keep desires (`keepLeft`/`keepRight`, log.Desire 5/6) are emitted nowhere in the tree today. A keep is an unsignalled move toward the ramp, so it gets the same lane safeguards as a lane change:

- Toward a lane `lanes.lane_ok` establishes (section 5.4), the keep pulse may go out once route lane data marks every lane the car may be in valid. Until then navd requests a stalk-gated nav lane change toward the ramp side, with the entry checks (blind spot, edge, `laneOk`), from n × max(800 m, 30 s × v) before the gore, n being the lanes to cross (EX-10). If the change is not done by the gore deadline of max(300 m, 12 s × v), the keep is skipped and rerouted (`laneNotReached`); a change under way puts that off down to 60 m before the gore.
- When the route counts or lists a lane on the ramp side beyond the car that the car cannot establish (a lane it only counts, or an exit or fork lane that may open only near the gore), navd asks for nothing. Unless the car may already be in a valid lane, it plays `tpNavHandback` "Take the right lane yourself" once (EX-2). The keep then pulses unless the lane list proves every lane the car may be in wrong, so a car left in such a lane is skipped and rerouted at the deadline rather than pulsed from it (`executor._keep_ready`, D18).
- Otherwise (no lane data, the curb edge unseen, or no lane on the ramp side), `lanes.py` finds no qualifying lane between the car and the ramp, and the keep pulse goes out from the current lane.
- With `AutoLaneChangeTimer` OFF, a keep that needs a lane change asks for nothing, and is skipped once it is within max(400 m, 15 s × v) of the gore and still needs one (section 5.3).
- A keep's refresh pulses end at the gore, and its end is checked against the mainline (section 5.2).

WP0 measures whether the 1.0 small model responds to `keepRight`, comparing it against `laneChangeRight` at the demo's I-5 off-ramp. If it does not respond, the keep itself becomes a nav lane change into the exit lane, followed by the model's own lane following. A right exit is a change toward the curb. A left exit is a change away from the curb and needs lanes the route establishes (section 5.4); `divided` or `oneway` alone is not enough.

**Manual maneuvers.** U-turns, roundabouts and turns sharper than 135 deg need near full lock (about 400-480 deg of wheel, research). The car announces them at 200 m with `tpNavHandback` "U-turn ahead: you take it" and does not pulse. A U-turn, roundabout or ferry is named for what it is. Any other manual maneuver is a "Sharp turn" only when its corner was measured past 135 deg; one the car could not measure, or a provider-marked manual measured at 135 deg or less, is announced "Turn ahead: you take it" (EX-13, `executor._sharp`). A turn, keep or manual maneuver that follows within 30 m plus its turn-in distance is named in the same announcement ("U-turn ahead, then right turn: you take it", ", then turn" or ", then sharp turn" by the same rule) and left to the driver too, and so on down the run (`executor._fold`); name changes and straight-through labels are passed over. Once the car is 30 m past the last of the run, with a trusted fix or a placed route, it says "Navigation resumed" once (`tpNavInfo`). If the driver went another way, it requests a reroute.

**Arrival.** Within 40 m, `tpNavPrompt` "Arriving: take over to park" plays and navigation ends. openpilot stays engaged. navd removes `TurnPilotRoute` once the car is 25 m past the destination, the same rule as stock (`navd.py:176-182`), or when it parks after arriving, in both cases only while the param holds a document navd has read (section 3.2).

## 6. Alerts and chimes

There are five `OnroadEventSP` appends and three new sounds. PERMANENT is used wherever the driver must hear the alert while disengaged, because `update_alerts` clears WARNING unless the stock machine or MADS is active (`selfdrived.py:585-586`; `mads/state.py:132-133`). No TurnPilot event defines NO_ENTRY, SOFT_DISABLE or IMMEDIATE_DISABLE.

| Event | Type | Priority | Sound | Text |
|---|---|---|---|---|
| `tpNavInfo` @26 | PERMANENT | LOWEST | none | Notices: Route accepted, Rerouting, Navigation resumed, Route cancelled, Previous route expired, Phone disconnected: route continues, no reroutes, Route drives on the <side>: lanes read from the <side>, Turn speed control unavailable, Turn speed control back, Turn timing not calibrated for this model, Model changed: turn timing not calibrated (no executor stepping), Turn memory clear unsupported on this model, Map display stopped, Navigation degraded: no <input> |
| `tpNavPrompt` @27 | PERMANENT | LOWEST | `tpPrompt` (new) | Signal left: <road>, Signal left to change lanes, Left turn ahead, Car holding: press RES when clear, Route needed from phone, Resuming route to <name>, New route: <next maneuver>, Arriving: take over to park, Lane changes are off: maneuvers that need one will be skipped, Slow for turn, Model changed: turn timing not calibrated (stepping executor) |
| `tpNavSkip` @28 | PERMANENT | LOWEST | `tpSkip` (new) | Turn skipped: too fast, lane not reached, position uncertain, signalled away, too close at start, already passed, heading uncertain; Turn missed; Route rejected: <cause>; Route format too new: update TurnPilot; Route source not allowed for driving: send an OSM route; Route not usable: navd error; New destination ignored: cancel the route first |
| `tpNavHandback` @29 | PERMANENT | LOWEST | `tpHandback` (new) | Navigation ended: phone not connected, repeated reroutes, GPS lost; No new route; Navigation stopped: navd not responding; Navigation stopped: navd message unreadable; Navigation stopped (a NavSpeed fault); U-turn ahead: you take it (also Roundabout, Ferry, Sharp turn, Turn, with ", then <maneuver>" for a folded run); Take the left lane yourself / The car cannot confirm that lane; Waiting for GPS / Turns resume with a fix; Turn speed control lost: you take the turns; Turn timing profile unreadable: you take the turns |
| `tpNavTakeControl` @30 | WARNING | LOWER | `promptRepeat` (stock) | TAKE CONTROL / Turn too tight, Turning too far, Model changed mid-turn, Turn speed control lost, Navigation stopped mid-turn |

**Priorities.** AlertManager shows one alert, the one with the highest (priority, start_frame) (`alertmanager.py:62-64`), and soundd plays only that alert's sound (`selfdriveState.alertSound`, `soundd.py:163`). Driver-monitoring alerts start at LOW: `driverDistracted1` and `driverUnresponsive1` are LOW, level 2 is MID and level 3 is HIGH (`events.py:352-397`; the scale is in `events_base.py:19-25`). Every TurnPilot event sits strictly below LOW, so no TurnPilot alert can replace a DM alert or its sound, whatever frame it starts on.

The cost is that any LOW stock alert also hides TurnPilot's. Three matter. Stock `resumeRequired` (LOW, silent) would hide the RES prompt; U19 removes it while that prompt is up (section 5.10). sunnypilot's "Turning Left/Right" (`laneTurnLeft`/`laneTurnRight`, LOW, `openpilot/sunnypilot/selfdrive/selfdrived/events.py:192-205`) is raised whenever `modelDataV2SP.laneTurnDirection` is set (`selfdrived.py:385-389`), so the helper leaves `lane_turn_direction` at `none` during nav maneuvers, and that alert never covers `tpNavTakeControl`. Stock `laneChange` (LOW) can hide a TurnPilot prompt for the few seconds of a nav lane change; that is accepted.

**Where the text comes from.** Each event's text comes from its own entry in the intent's `alerts` list (`{event, text1, text2}`), so two TurnPilot alerts active together never show each other's text. A callback reads a lazily created module-level `IntentReader` inside selfdrived, because selfdrived's own SubMaster lacks the service. Alert callbacks get selfdrived's `sm` (`openpilot/sunnypilot/selfdrive/selfdrived/events_base.py:141-142`). When intent is stale, faulted or never seen, the callbacks use texts hard-coded in `openpilot/turnpilot/events.py` ("Navigation stopped: navd not responding", "TAKE CONTROL" / "Navigation stopped mid-turn"), never whatever navd wrote last. An intent with an enum value outside the schema is not read at all, and its events show "Navigation stopped: navd message unreadable". An event raised while fresh intent lists no text for it shows the event's generic text: "Navigation stopped" for NavSpeed's own fault handback. When the reader failed to build on a broken turn timing profile, each alert gives "Turn timing profile unreadable" as its second line (DRV-2). NavSpeed raises only the events navd lists and its own `tpNavHandback` and `tpNavTakeControl`.

**One alert at a time per event (K9).** selfdrived keeps one alert per event and chimes only when `alertSound` changes, so two listings of one event back to back would show as one alert with one chime. navd's `AlertList` (`outputs.py`) therefore takes each event's alerts one at a time and never replaces one waiting. The executor's time-critical alerts (a turn prompt, a skip, the arrival, the RES prompt) queue as if raised 2.7 s earlier (`URGENT_LEAD_S`), ahead of notices raised less than that before them, and every urgent alert the executor posts on one tick is raised, two on one event included (EX-14). The next alert's turn comes 0.2 s after the one before has left the screen, so it chimes and does not cut the one before. navd's own notices go on `tpNavInfo` and wait in navd, one at a time, until no other TurnPilot alert is listed, waiting or still on the screen, so a notice never holds a turn prompt back and never goes over a prompt, skip, handback or take-control alert; after 10 s (`NOTICE_WAIT_MAX_S`) a waiting notice may pass other notices only (`navd._post_notice`). Every alert text in the intent is cut to 512 characters.

**No route, stock alerts (DRV-1, D16).** With no route, navd lists no alert and never sets `holdPrompt`. `openpilot/turnpilot/tests/test_no_route_parity.py` runs navd idle, NavSpeed in the planner, selfdrived's events and a real AlertManager beside 88990b7f7's planner and car events, frame by frame, through stops, RES conditions, an unknown runner layout, a dead mapsd and a model flip. On that drive the onroad events, `longitudinalPlanSP.events`, the planner outputs, the current alert and its sound equal 88990b7f7's. That is the extent of the parity claim: the process set is not stock, because navd runs onroad and offroad, and mapsd runs only while a route or bare destination is loaded (DRV-4).

**Registration.** `EVENTS_SP.update(TP_EVENTS_SP)` runs at the end of `events.py`, before any `EventsSP()` snapshots its keys (`events.py:76-79`). Event names resolve through `EVENT_NAME_SP`, built from the schema enumerants (`events.py:25`), so the appended names need no other registration. `openpilot/turnpilot/events.py` imports only from `events_base`, `opendbc.car.structs` and `openpilot.cereal`, never from sunnypilot's `events.py`, so importing it first (as `test_events.py` does) cannot hit a circular import.

**Sounds.** The three sounds append to `AudibleAlert` after `promptSingleHigh @32`, plus three `sound_list_sp` entries whose relative names point into `openpilot/turnpilot/assets/sounds/` (U16). They are plain git blobs, outside the LFS rule (section 2.1). soundd asserts every listed file at startup (`soundd.py:100-106`), so WP11 opens each one through soundd's own path rule.

**The navigation panel.** Any visible alert hides the mici navigation panel while it shows (`openpilot/selfdrive/ui/mici/onroad/augmented_road_view.py:242`). Only `AlertSize.none` alerts leave it up (`openpilot/selfdrive/ui/onroad/alert_renderer.py:96-98`), and the alert sanity test forbids text on those. TurnPilot alerts are therefore small (one line) with 2.5 s durations (`events.ALERT_DURATION`, shorter than the 3 s prompt repeat), so the panel comes back between prompts. `tpNavTakeControl` uses the stock mid size.

**Tests.** The stock alert tests cover only stock `EVENTS` (`test_alerts.py:21-24`). Our test applies the same sanity rules to `TP_EVENTS_SP`, with callbacks evaluated against a fake SubMaster, and adds the DM priority test (WP11).

## 7. Work packages

Each package is one to two agent-hours. Every package keeps R0 green and touches no network. Use this shared setup from the repo root:

```bash
cd /Users/kaileh57/Projects/turnpilot
export PATH=$PWD/.venv/bin:$PATH
export PYTHONPATH=$PWD:$PWD/opendbc_repo:$PWD/msgq_repo:$PWD/rednose_repo:$PWD/teleoprtc_repo:$PWD/tinygrad_repo
export TP_DATA=$HOME/turnpilot_data COMMA_CACHE=$HOME/turnpilot_data/cache DEMO=5beb9b58bd12b691/0000010a--a51155e496
# after any change to params_keys.h, services.py or a .capnp file (full `scons` before using tools/replay or loggerd):
scons -j$(sysctl -n hw.ncpu) openpilot/common openpilot/cereal
```

**What "green" means.** Two tests fail at baseline on this Mac, on every rerun, and both sit inside the R0, WP3 and WP10 commands:

- `openpilot.cereal.messaging.tests.test_messaging.TestMessaging.test_recv_one_retry`: `TypeError: cannot pickle 'msgq._ipc.SubSocket' object`, because macOS starts multiprocessing workers with spawn;
- `openpilot.selfdrive.controls.tests.test_leads.TestLeads.test_radar_fault`: `ProcessLookupError` in `openpilot/system/manager/process.py:114`.

`test_runner.py`'s `-k` can only include tests (`tools/test_runner.py:264`), so S0 records these IDs in `openpilot/tools/turnpilot/baseline_failures.txt`. Green means no failure or error outside that file. `python -m openpilot.tools.turnpilot.green <paths>` runs `tools/test_runner.py` on the paths and fails on anything else.

**Low-impact test mode.** On the Mac that also runs the owner's work, run the suites at background priority, a few workers wide, with no window:

```bash
export SCALE=1 TP_BACKGROUND_QOS=1
taskpolicy -b python -m openpilot.tools.turnpilot.green -j 2 openpilot/turnpilot/nav/tests openpilot/turnpilot/tests
```

- `SCALE=1`: importing a UI module then sizes the UI without calling `rl.init_window`. Without it, `application.py` opens a 1x1 raylib window, and a suite run opened several (review3 M3). `green.py` sets `SCALE=1` itself unless the caller set it; `tools/test_runner.py` alone does not. Never run the tests under `openpilot/selfdrive/ui` or `openpilot/system/ui` this way, and never render the UI.
- `taskpolicy -b` runs the process and its workers at background QoS, so the owner's apps keep the CPU.
- `-j 2` bounds the workers. `green.py` defaults to `-j min(4, CPUs)`; `tools/test_runner.py` defaults to one worker per CPU, 18 on this Mac.
- `TP_BACKGROUND_QOS=1` skips the two wall-clock tests, `TestCpu.test_loop_under_five_percent` and `TestIntentCadence.test_intent_fresh_across_drive_start_and_shutdown`, with a reason that says why: background QoS throttles the child, so their timing bounds measure the scheduler and fail by design (`test_navd_integration.py:1535-1545`; `TestBackgroundQos`, `test_navd_integration.py:1675`). Run those two alone, at normal priority, with the variable unset: `python tools/test_runner.py -j 1 openpilot/turnpilot/nav/tests/test_navd_integration.py::TestCpu openpilot/turnpilot/nav/tests/test_navd_integration.py::TestIntentCadence` (they took 34.5 s together, review measurement). `green.py` does not set `TP_BACKGROUND_QOS`.
- One heavy process at a time, no repeat loops. After a crash or segfault, stop that line of testing and report it.

**No network.** Replay harnesses open logs only inside `openpilot/tools/turnpilot/offline.py`, which patches `URLFile._request` (`openpilot/tools/lib/url_file.py:91`) to raise on any cache miss, so a missing file fails loudly instead of downloading from comma's servers. Unit tests read only committed JSON fixtures and never construct a `LogReader`.

**Order.**

- S0 runs first, before anything else and before the scratchpad can be cleared.
- WP0, WP1, WP3 and WP8 run in parallel.
- WP2 needs WP1. WP4 needs WP1 and WP2.
- WP5 needs WP1 and WP3. WP6 needs WP5.
- WP7 needs WP2, WP3, WP4 and WP8.
- WP9 and WP11 need WP3. WP10 needs WP3 and WP7 (`speed_model.py`).
- WP17 (navd integration) needs WP5, WP6, WP7 and WP8.
- WP12 needs WP3, WP5 and WP6.
- WP13 needs WP9-WP12 and WP17.
- WP14 and WP15 are car stage. WP16 is blocked.
- WP18 (ship guards) and WP19 (golden status corpus) need WP17; WP19 is redone whenever navd's status changes.

**S0: data and build setup (do first).** The research data lives in the session scratchpad, which a reboot or routine cleanup can clear.

1. Copy the cached demo-route data into the durable cache: `rsync -a /private/tmp/claude-501/s/990067037334/scratchpad/understand/cache/ $COMMA_CACHE/` (about 330 MB, 230 entries).
2. Copy `scratchpad/understand/osrm_demo.json`, `scratchpad/understand/extrouting/vh_tl_false.json`, the scripts WP0 ports (`scratchpad/understand/scripts/replay_modeld_live.py`, `modeld_replay.py`) and `scratchpad/design/final/approach_sim3.py` and `approach_sim4.py` into `$TP_DATA/research/`.
3. Run the build line above, and write `offline.py`, `green.py` and `baseline_failures.txt`.
4. From the cached qlogs, under the offline guard, extract `openpilot/turnpilot/nav/tests/fixtures/demo_gps.json` (GPS fixes for segments 0-15).
5. Run R0.

Accept: `ls $COMMA_CACHE | wc -l` prints 230; the offline guard raises on an uncached URL; R0 is green against the baseline file.

**WP0: desire-response probe (measure first; tools only).**

- **File:** `openpilot/tools/turnpilot/desire_probe.py`, ported from `$TP_DATA/research/replay_modeld_live.py` and `modeld_replay.py`.
- **Method:** replay demo segment 10 through stock modeld on Metal, patching `DH.desire` to send single pulses against a no-pulse baseline:
  - `turnRight` near the La Jolla right;
  - `keepRight` versus `laneChangeRight` at the I-5 off-ramp;
  - pulses at 2-3 m/s (the shipped v_turn range, section 5.8) and at 4-5 m/s. v1 saw the model drop a turn desire after braking to 4-5 m/s at 4 of 4 junctions, so the lower speeds are the main risk to measure;
  - standstill negatives near t of about 700 s and 830 s;
  - a pedestrian or traffic yield mid-turn, if the cached segments contain one, for the resume rule (section 5.5).
- **Anchor detector:** at each curb-side junction in the cached segments, record `roadEdges`, `roadEdgeStds` and `laneLines` on the turn side over the last 30 m, and set the detector and thresholds for the curb-pulse anchor (section 5.5), including how often a driveway produces a false opening.
- **Records:** `desireState[d]` and the 30 m planned lateral offset relative to baseline, plus the plan velocity response.
- **Output:** `openpilot/turnpilot/nav/profiles/small_model.json` with response thresholds, margins and anchor parameters.
- **Accept:** two baseline runs are frame-identical; the profile is written; the keep finding and the low-speed response are recorded.
- **Command:** `python -m openpilot.tools.turnpilot.desire_probe --route $DEMO/10 --out openpilot/turnpilot/nav/profiles/small_model.json`

**WP1: contract.**

- **Files:** `nav/route_doc.py`, `nav/adapters.py` (step model half), `CONTRACT.md`, `schemas/*.json`, `tests/mini_schema.py`, `tests/fixtures/osm/` (both OSM fixtures, trimmed to one corridor, plus `LICENSE`).
- **Interface:** `parse(raw: bytes | dict, pose | None) -> RouteDoc | Control | Reject(cause)`. Parsing is provider-agnostic; the provider gate lives in navd.
- **Tests:**
  - shapes: v0 exactly as `RouteCodec.encode` writes it, including a step with neither `seconds` nor `spoken` (fixture `app_v0.json`), v1, osrm (`valhalla_plano.osrm.json`), gz, cancel, bare destination;
  - every reject cause;
  - an `id` or a `parent`, a route's or a bare destination's, over 128 characters or not a string is refused with `format`, the schema agrees, and `link.prepare` reads no parent from a refused bare destination (`test_intake.TestLengthCaps.test_id_and_parent`, `test_bare_destination_parent_reaches_the_link_capped`);
  - polyline vectors matching `decodeLine` at precision 5 and 6;
  - `test_turn_offset_by_one`;
  - banner synthesis on `demo_osm.doc.json`;
  - a 60,000-byte unwrapped document accepted and 60,001 bytes rejected (`size`); a gz document decompressing to more than 1 MB rejected (`size`);
  - schema validation of every fixture.
- **Command:** `python tools/test_runner.py openpilot/turnpilot/nav/tests/test_route_doc.py openpilot/turnpilot/nav/tests/test_intake.py` (`test_intake.py`: the stage 3 size and field limits)

**WP2: maneuvers and fixtures.**

- **Files:** `nav/maneuvers.py`, `tests/fixtures/osm/demo_osm.doc.json`.
- **Interface:** `derive(doc) -> list[Maneuver]`.
- **Tests:**
  - synthetic T, Y, ramp, U-turn and roundabout geometries;
  - Google enum and OSRM `type|modifier` tables;
  - θ from geometry when only `turn` exists;
  - `demo_osm.doc.json`'s 7 steps classify as depart (none), on ramp right (keep), merge slight left (none), off ramp slight right (keep right), turn right (turn), turn left (turn), arrive;
  - `valhalla_plano.osrm.json` yields `lanes` and `lane_count` at the maneuvers whose intersections carry them;
  - angles within 5 deg of hand measurement.
- **Command:** `python tools/test_runner.py openpilot/turnpilot/nav/tests/test_maneuvers.py`

**WP3: schema, params and build (U2-U8, U21).**

- **Files:** the `custom.capnp`, `services.py` and `params_keys.h` hunks; `turnpilot/intent.py`; the `nav/tuning.py` skeleton with a provisional profile (v1 schedule constants, ω_max 90 deg/s, L_ramp 6 m, d_ti 5 m, stale threshold 0.5 s, curb window 20/8/5 m, position gate 4 m, command floor 0.4 m/s under v_turn, skip tolerance 0.5 m/s lateral-bound and 0.15 m/s rate-bound).
- **Build:** the scons line in the setup block, run after the hunks.
- **Tests:**
  - `messaging.new_message('customReserved19')` round-trips every field, including a two-entry `alerts` list;
  - `Params().check_key` succeeds for all six keys, and `Params().get_default_value('NavigationEnabled') is True` (a stale `libparams_c` fails here, loudly);
  - `NeuralNetworkLateralControl` defaults to true and stays `PERSISTENT | BACKUP` (U21, D20; `test_schema.test_nnlc_on_by_default`, `test_schema.py:162`);
  - `Params` put/get of the six keys under a prefix;
  - BLE `Rpc(Params()).handle` `params.set` of each phone-written key in-process (`rpc.py:59,68`);
  - `IntentReader` returns in under 5 ms with no publisher (it calls `sm.update(0)`);
  - the existing service tests pass.
- **Command:** `python -m openpilot.tools.turnpilot.green openpilot/cereal/messaging/tests openpilot/sunnypilot/system/ble/tests openpilot/turnpilot/tests/test_schema.py openpilot/turnpilot/tests/test_intent.py`

**WP4: position.**

- **File:** `nav/position.py`.
- **Interface:** `update(sm, t) -> Progress(s, s_std, lateral, heading_err, gps_state, trusted, off_route, residual)`. `residual` is the part of a corner's correction still being slewed into `s` (P-1, section 5.1).
- **Tests,** on `fixtures/demo_gps.json` through an in-process `GpsFuser` and the maneuver points from WP2's `derive()` on `demo_osm.doc.json`:
  - the median along-route error at maneuver points is under 3 m and p95 at most 5 m. Stock navd fires steps 17-28 m late (research);
  - no false off-route before t = 850 s, and off-route within 5 s of the departure near 855 s;
  - a 20 s dropout gives `deadReckoning`, then `lost` past 480 m or 120 s;
  - after 480 m of dead reckoning, the returning fix projects near the predicted `s` and resumes with no reroute (`test_resume_after_dead_reckoning`);
  - a GPS correction behind the prediction reduces `s`;
  - never `ok` on a fix older than 2 s;
  - the `s_std` distribution at maneuver points is recorded and the 4 m gate checked against it.
- **Command:** `python tools/test_runner.py openpilot/turnpilot/nav/tests/test_position.py`

**WP5: navd process (U1).**

- **Files:** `nav/navd.py`, `nav/outputs.py`, `nav/link.py` (status, mirror and expiry half).
- **Behaviour:**
  - 20 Hz onroad and offroad, so plannerd never reads its intent as stale at drive start or shutdown (K7);
  - detects a new document at 2 Hz by comparing the bytes of the file at `Params().get_param_path('TurnPilotRoute')`, because `Params.get` always parses JSON (`params.py:155-163`); parses in a worker thread;
  - publishes `navInstruction` (1 Hz, `allManeuvers`, lanes, `valid=False` after 2 s without a fix) and `navRoute` (simplified to 5,000 points or fewer, on change and every 10 s, and every 1 s for 10 s after managerState shows mapsd start), every message through `safe_send`;
  - logs OSM documents once on `customReservedRawData0` as the compact step model in parts of at most 60,000 bytes;
  - applies the provider gate (section 4);
  - writes status on transitions and every 60 s; mirrors `NavDestination` as `{tpRouteId}`; applies the removal rule (section 2.3);
  - runs the `NavigationEnabled` migration, and turns NNLC on where D20 says (`navd.migrate`, `navd.nnlc_on`, `navd.py:154-207`).
- **Tests** run in-process under `OpenpilotPrefix`, in the pattern of `test_navigation.py:158-215`, unless marked:
  - `requests.get` patched to raise from navd start to exit;
  - in a fresh interpreter: `subprocess.run([sys.executable, '-c', "import sys, openpilot.turnpilot.nav.navd; assert 'openpilot.selfdrive.navigation.navd' not in sys.modules"])` exits 0. A `sys.modules` check inside the suite would flake, because `test_runner` imports every collected module in the parent and `test_navigation.py:20` imports stock navd;
  - in a subprocess: a route of 19,995 points (the 20,000-point intake cap less 5) publishes `navRoute` and RawData0 and exits with code 0, every message under 80,000 bytes (`test_long_route_no_abort`);
  - a reject keeps the old route;
  - an injected exception gives `fault` with a cause, not a crash;
  - offroad acknowledgement;
  - expiry: 30 minutes after monotonic receipt or last activity; a phone `created_ms` 2 hours off neither expires nor extends the route;
  - park and resume: a stored route at the onroad transition raises the chimed "Resuming route to <name>" before any maneuver is armed;
  - an abandoned `id` is refused, and so is an ended one (cancelled, arrived) for the rest of the manager session (`test_navd.TestEndedRoutes`, `test_navd.py:1112`);
  - `NavDestination`: the manager's ordering (clear, then the `IsOffroad` write) during a simulated chestnut onroad cycle, with the removal in the same tick as a started-to-not-started `deviceState` in both orders, keeps the route and re-mirrors; a removal with `started` true for 3 s before and after cancels;
  - the mirror holds only `tpRouteId`, never latitude or longitude;
  - provider gate: a `google_routes_v2`, `fixture_google` or v0 document is held offroad with `executable: false`, rejected with `provider` and `tpNavSkip` at the onroad transition, rejected at once when it arrives onroad or offroad over a stored route the car may drive (which stays), and never produces `navRoute`, banner text, RawData0 or a maneuver;
  - provider gate open (D1 flipped): the gate is one module constant, `ALLOW_GOOGLE_ROUTES` in `nav/providers.py`. With it patched to `True`, a `google_routes_v2`, `fixture_google` or v0 document is accepted onroad and produces maneuvers and intent, and the section 4 withholding rules hold: no `navRoute`, empty banner text in `navInstruction`, no RawData0, and no road names in alert text (`test_provider_gate_open_withholds`). Flipping D1 is then a one-line change that is already tested;
  - migration: stored `NavigationEnabled = "0"` with no migration key becomes true and sets the key; with the key set and the user's value false, it stays false.
  - NNLC (D20): on a fresh device the UI removes the key, the first drive runs without it, and navd turns it on at that drive's end, so the next drive steers on the Prius's own NNLC model, and an ignition cycle without moving is enough; a stored `"0"` is turned on once per install, keyed on `TurnPilotNnlcMigrated`, also on a device that already set `TurnPilotNavMigrated`, and not before a car NNLC runs on has been seen; the owner's later "0" stands; never against another torque controller, never for a car that steers by angle, never for an unrecognised car (`MOCK`, or empty `CarParams`) (`test_navd.TestNnlc`, `test_navd.py:1398-1554`);
  - `vehicle` keeps the last car through a drive the comma does not recognise and logs `turnpilot.vehicle_not_a_car` (`test_navd.TestVehicle`, `test_navd.py:1305-1397`);
  - `ui_constraints`, the copy of sunnypilot's NNLC gating the NNLC tests use, compiles `UIStateSP._enforce_constraints` from `ui_state.py`'s source and imports no UI module, so the suite opens no window (`test_navd.TestUiConstraints`, `test_navd.py:1267`).
- **Command:** `python tools/test_runner.py openpilot/turnpilot/nav/tests/test_navd.py openpilot/selfdrive/navigation`

**WP6: link.**

- **File:** `nav/link.py`, request and answer half.
- **Tests,** on a fake clock and Params:
  - phone lost when `SunnylinkLocalBluetoothStatus.connected` is 0, present at 1 or more;
  - reroute answered;
  - stale answer rejected;
  - 15 s timeout, then a late answer resumes;
  - an onroad replacement accepted only when its `parent` is the current `id` or it answers an open request (`notParent` otherwise);
  - a replacement that changes the next maneuver raises the chimed "New route: <next maneuver>", and the `TurnPilotPhone` link is logged;
  - a replacement deferred during commit and released when that maneuver reaches any terminal phase;
  - cancel, also of the id waiting for the turn, which drops it (`test_link.TestCancelWaiting`, `test_link.py:1535`);
  - an ended route (cancelled, expired, arrived) refused `abandoned` on resend (`test_link.TestEndedRoutes`, `test_link.py:1584`);
  - `route.running` through a refusal and after an end, `route.waiting` for a deferred replacement, answer or destination, `route.turns` with its causes, and `request.destination` (`test_link.TestRunning`, `TestWaiting`, `TestTurns`, `TestRequestDestination`, `test_link.py:1325-1534`);
  - bare destination;
  - the 3-reroutes-in-2-km cap;
  - status write count equals the transition count plus the 60 s refreshes, with a change confined to `car` or `next.signal.state` written at most once per second and its latest state within a second; a new prompt's side, road or text is not held back, nor are other changes; `car.blinker` reaches status parked with no route (`test_link.TestCarAndSignal`, `test_link.py:514-681`, `test_signal_state_written_once_per_second` at `:623`; `test_navd.TestParkedBlinker`, `test_navd.py:1290`);
  - a replacement that takes over while the route runs starts where the car is, on the leg it drives where the replacement doubles back, near where it was parsed where it drives the same street twice; a reroute answer, or a takeover with no usable position, from its own start (`test_link.TestCarriedStart`, `test_link.py:682-768`; `test_route_doc.TestRejects.test_out_and_back_joins_the_leg_along_the_heading`, `test_route_doc.py:340`; D28);
  - `vehicle` written at once when it changes, and the schema refuses a malformed one (`test_link.TestVehicle`, `test_link.py:769`).
- **Command:** `python tools/test_runner.py openpilot/turnpilot/nav/tests/test_link.py openpilot/turnpilot/nav/tests/test_link_navd.py` (`test_link_navd.py`: navd restarts within a boot, the route param, and the near-car check, with navd in-process)

**WP7: executor.**

- **Files:** `nav/executor.py`, `nav/speed_model.py`, `nav/resume.py`.
- **Interface:** `step(progress, sm) -> intent fields`.
- **Table-driven tests:**
  - curb pulse: fires on an agreeing anchor at 8 m or less inside the 20 m window; ignores a disagreeing anchor (a driveway 15 m short); with no anchor, fires at d_gps = 5 m only when `s_std` ≤ 2 m, else `positionUntrusted`; logs the trigger;
  - far-side lead, 20 m cap and openings wait; entry pulse;
  - turn prompt: across 15-35 mph approaches it leads turn-in by at least 30.5 m + 2 s × v, repeats every 3 s while no same-side blinker is on, at most 4 times, while braking for a red but never at standstill, not at all when the driver already signals that side as it falls due, again 1 s after a blinker goes off but not for a 0.55 s gap, and logs `unsignalled` (`test_prompt_leads_turn_in`, `test_executor.py:466`; `TestSignalPrompt`, `test_executor.py:548-829`);
  - `next.signal` follows the blinker between `wanted` and `on` until turn-in and latches there (`late` stays `late`), ignores hazards, is null off the route or without a position unless the turn is committed, and status carries it, nulled unless the route executes (`TestSignalPrompt`; `test_link.TestCarAndSignal.test_no_signal_unless_the_route_executes`, `test_link.py:654`);
  - no edge after 15 deg or while stopping (`test_red_veto_rolling`: plan stops 8 m short of the junction at 6 m/s with `shouldStop` false, so no edge);
  - clear when stopping begins under 5 deg;
  - re-entry obeys the window (`test_reentry_waits_for_window`: cleared pulse, stop 30 m short, plan clears there, no edge until the schedule window);
  - response check and missed;
  - done at the right angle increments `clearSeq`;
  - exits from `executing`: an abandoned turn at 40 deg, and a turn into a 60 deg opening on a 90 deg route, both reach a terminal phase, and the speed cap releases 10 m past the vertex; a 20 s standstill yield does not trip the 15 s moving-time exit (`test_executing_always_terminates`);
  - a mid-turn standstill longer than Q - 6 frames gives exactly one resume edge when `latActive` returns (`test_midturn_stop_longer_than_queue`);
  - a `modelV2.big` flip mid-approach gives a fresh `pulseSeq` and the chimed prompt; mid-turn it gives `tpNavTakeControl` and no edge (`test_model_swap`);
  - `keepRight` with no lane data, while the model shows two lane lines and a lane to the right, sends no keep edge until the nav lane change completes (`test_keep_waits_for_ramp_lane`);
  - skip boundaries from `speed_model` (`test_skip_matches_cruise_law`);
  - commit guard: one low `aEgo` or `aTarget` reading during the skip count does not commit a turn judged too fast, the pulse goes out exactly 5 calm verdicts after the last fast one, and a turn never judged fast commits on its first verdict (`TestCommitGuard`, R2-GUARD-FLICKER);
  - a committed turn whose hold search finds no hold that meets the aim keeps its hold at the floor, and turns in between v_turn - 0.4 m/s and v_turn plus the tolerance (`test_committed_turn_keeps_its_hold`, R1-HOLD-GIVEUP-AFTER-COMMIT);
  - nothing skipped after commit;
  - `positionUntrusted` above 4 m `s_std`; `driverOverride` before commit, an opposite blinker already on as `turnZone` begins included, ignored after; the last turn's stalk ignored inside the carry window (its own side only, at most 4 s) and an override past it, a stalk moved to the other side during the turn an override at once, and a same-side stalk still on the answer to the next prompt: `on`, no chime (`test_opposite_signal_before_the_zone_overrides`, `test_executor.py:508`; `test_executor_phases.TestBlinkerAfterATurn`, `test_executor_phases.py:386-518`);
  - manual announcement at 200 m; arrival at 40 m;
  - undershoot fires at 0.5 s and over-rotation at angle + 30 deg; neither changes engagement (`test_undershoot_never_disengages`);
  - `speed_model` equals the stock `get_cruise_accel` on a grid that includes a_target_prev different from a_cruise_prev and positive accel up to `ACCEL_MAX`, and its jerk table equals `J_CRUISE_BP`/`J_CRUISE_VALS` (`test_cruise_law_parity`);
  - v_turn is 1.84 m/s at R = 8 m and 2.71 m/s at R = 12 m with the provisional profile (`test_v_turn_rate_bound`);
  - `wants_go` at standstill with the model wanting to go raises the RES prompt within 0.6 s, and never with `shouldStop` or a lead under 4 m (`test_res_prompt`).
- **Command:** `python tools/test_runner.py openpilot/turnpilot/nav/tests/test_executor.py openpilot/turnpilot/nav/tests/test_executor_caps.py openpilot/turnpilot/nav/tests/test_executor_lanes.py openpilot/turnpilot/nav/tests/test_executor_phases.py` (the stage 3 files: caps EX-1, 3, 4, 6, 7; lanes EX-2, 9, 10, 15, 16; phases EX-5, 8, 11, 12, 14, 17 and P-1)

**WP8: lanes.**

- **File:** `nav/lanes.py`.
- **Interface:** `lane_ok(model_v2, side, route_lanes) -> Allowed | Blocked(reason)`, `lane_index(model_v2)` counted from the right edge, and `anchor(model_v2, side, thresholds) -> distance | None` (the caller passes the profile's thresholds; WP0 sets them). `route_lanes` is a plain record (lane validity, `lane_count`), so WP8 waits for neither WP2 nor WP3.
- **Tests,** on synthetic `laneLines`/`roadEdges` for 1-, 2- and 3-lane one-way roads and 2- and 4-lane two-way roads:
  - `test_no_away_from_curb_without_lane_data`;
  - away from the curb is blocked on a one-lane one-way street and on a 1+1 divided road even with `oneway`/`divided` set, blocked with a `lane_count` and no per-lane list, and allowed when the lanes the route establishes (the junction's list less the turn-only runs at its ends) are at least the high end of the index + 2 (EX-2);
  - toward the curb is blocked for a freeway shoulder, a parking lane, a bike lane plus parking lane, and a line followed by an edge within one lane; it is allowed with two lines at least 2.8 m apart and an edge beyond (`test_toward_curb_needs_two_lines`);
  - an expired deadline with lane data gives `laneNotReached`; with no lane data, the deadline never skips;
  - `anchor` reports an edge opening and ignores a continuous edge.
- **Command:** `python tools/test_runner.py openpilot/turnpilot/nav/tests/test_lanes.py`

**WP9: desire seam (U9-U12, U18).**

- **Files:** `turnpilot/desire.py`, `turnpilot/modeld_hooks.py`, `turnpilot/blinker.py`.
- **Tests,** in the `DummyCarState` style of `test_lane_turn_desire.py`:
  - one edge per `pulseSeq`; none while `lateral_active` is false;
  - a hold across a `latActive` gap makes no edge;
  - intent stale for 0.3 s during `executing`, then fresh with an unchanged `pulseSeq`, gives zero rising edges in the modeld input; a gap past the threshold starts the local finish, and intent returning with the same `pulseSeq` gives no edge (`test_intent_gap_no_edge`);
  - local finish: the integrated turned angle reaching max(25 deg, angle - 10 deg) runs the clear once; standstill under 5 deg clears at once (`test_local_finish`);
  - the Q - 6 refresh only with `repulseOk`; Q is 132 by default and `turn_repulse + 2` after a modeld_v2-style assignment;
  - a stalk-confirmed nav lane change starts at 5 mph and at 25 mph with no `preLaneChange` frame (`test_lane_change_needs_stalk`: no stalk, no change);
  - blind spot, edge and `laneOk` false block entry;
  - a held stalk after completion gives `off` and no second change;
  - prompt raised at 75 m on a two-lane two-way road, left blinker rising edge at 70 m and 22 mph: `lane_change_state` stays `off` and no lane-turn desire (`test_prompted_blinker_never_changes_lane`);
  - a same-side blinker in `turnZone` gives no stock lane change and no lane-turn desire, and `lane_turn_direction` stays `none` during nav maneuvers;
  - ALC OFF gives no nav lane change but turns still pulse;
  - stale intent with nothing committed gives stock behaviour;
  - with `BlinkerPauseLateralControl = 1`, `BlinkerPauseLateral.update(blinker_view(cs))` does not pause for a same-side blinker in `turnZone` or on the `laneNeed` side, still pauses for an opposite blinker, and keeps not pausing when intent goes stale mid-turn until that blinker turns off (`test_blinker_pause_exemption`).
- **Memory clear:** `clear_turn_memory` on CPU fakes of the stock, native and stock-dependency layouts zeroes channels 1-2 only and leaves the `desire` pulse view untouched, in 2 ms or less. Runner tuples containing `None` or the same object twice clear each runner once. `TurnPilotModelStatus` records the layout (`unknown` for an unrecognised one), Q, and each clear's result, and a runner identity change rewrites it.
- **Regression:** the stock tests build stock `DesireHelper` (`test_lane_turn_desire.py:6,25`, `test_auto_lane_change.py:9,25`), so running them proves nothing about the subclass. `openpilot/turnpilot/tests/test_desire_parity.py` does two things instead. It re-runs the test classes of those two modules with their module-level `DesireHelper` rebound to `TurnPilotDesireHelper` (a `patch.object` in our file, no edit to theirs). It also drives stock and subclass side by side for 10,000 randomized frames with no intent (blinkers, torque, speed, `lateral_active`, lane-change probability, blind spots, edges, ALC modes) and asserts frame-identical `desire`, `lane_change_state`, `lane_change_direction` and `lane_turn_direction`.
- **Command:** `python tools/test_runner.py openpilot/turnpilot/tests/test_desire.py openpilot/turnpilot/tests/test_desire_parity.py openpilot/turnpilot/tests/test_modeld_hooks.py openpilot/turnpilot/tests/test_blinker.py openpilot/sunnypilot/selfdrive/controls/lib/tests`

**WP10: planner seam (U13, U14).**

- **Files:** `turnpilot/nav_speed.py`.
- **Tests:**
  - the source switches to `turnPilot` when it is lowest; `tp_a_cruise_min` is -1.5 only then;
  - the returned `a` equals the incoming `a_ego`;
  - with no intent, output is identical to stock across randomized `sm`, and NavSpeed reads nothing from a dict that holds only `carState` (`test_partial_sm_dict`);
  - relayed events carry their own texts;
  - stale intent in any state, idle included, raises `tpNavHandback` with the hard-coded text; with a committed maneuver it keeps the cap by dead reckoning to 10 m past the vertex and raises `tpNavTakeControl`; with nothing committed the cap releases at once (`test_stale_intent`);
  - an intent with an enum value outside the schema counts as navd stopped (`test_unreadable_intent_is_navd_stopped`);
  - a navd that crashed, or never publishes, hands back once through NavSpeed's `managerState` reader (K11, `test_crashed_navd_hands_back_once`, `test_navd_that_never_publishes_hands_back_once`);
  - a fault at every entry point gives stock outputs, a transient fault hands back once and recovers after 20 clean frames, and a recurring fault is one episode (`test_fault_at_every_entry_point_gives_stock_outputs`, `test_transient_fault_hands_back_once_and_recovers`, `test_recurring_fault_is_one_episode`);
  - with `provisional.json` broken, NavSpeed hands back once, keeps stock outputs for the run, and still relays the TurnPilot events navd lists, through the real planner too (`test_broken_profile_still_relays_navd`, `test_broken_profile_relay_reaches_the_plan`);
  - NavSpeed's own alerts stay listed until selfdrived has shown them, at most 15 s (`test_held_until_shown`, `test_handback_at_drive_start_reaches_the_driver`);
  - the cap releases 10 m past the vertex whatever the phase.
- **Closed-loop test** `test_approach_achieved_speed` drives the real `LongitudinalPlanner` (U13 and U14 applied) with a point-mass car (0.3 s lag), no lead, and a non-binding e2e accel. From 8.9, 11.2, 13.4 and 15.6 m/s, with v_turn 1.84 and 2.71 m/s:
  - achieved speed at turn-in is at most v_turn + 0.15 m/s (both shipped corners are rate-bound; v_turn + 0.5 m/s applies only where the lateral limit binds);
  - accel is at least -1.5 on every frame;
  - slowing starts no earlier than 145 m out at 35 mph (138 m simulated), and decel stays at or under 1.1 m/s^2 once the curve binds from a steady approach.
- **Command:** `python -m openpilot.tools.turnpilot.green openpilot/turnpilot/tests/test_nav_speed.py openpilot/selfdrive/controls/tests openpilot/selfdrive/test/longitudinal_maneuvers openpilot/sunnypilot/selfdrive/controls/lib/smart_cruise_control/tests`. The longitudinal maneuver suite (245 tests) drives the real planner with a partial dict, so it is the check that NavSpeed stays out of stock callers' way.

**WP11: events, sounds, ignored processes, resume banner (U15-U17, U19, three wavs).**

- **Files:** `turnpilot/events.py`, `turnpilot/assets/sounds/` (three wavs and `.gitattributes`), `openpilot/tools/turnpilot/make_sounds.py`, `openpilot/tools/turnpilot/play_sounds.py`.
- **Tests:**
  - no TurnPilot event defines NO_ENTRY, SOFT_DISABLE or IMMEDIATE_DISABLE, and randomized event sets with TurnPilot events give the same `enabled` and `active` as without them (`test_tp_events_never_change_engagement`);
  - for every `TP_EVENTS_SP` entry, added on the same or a later frame than each of `driverDistracted1`-`3` and `driverUnresponsive1`-`3`, `AM.current_alert` is the DM alert and `selfdriveState.alertSound` is the DM sound (`test_dm_alerts_win`);
  - two concurrent TurnPilot events show their own texts, and with stale intent the callbacks show the hard-coded texts (`test_alert_text_per_event`);
  - `managerState` with navd or mapsd not running, with no route and with a route pending, raises no `processNotRunning` and leaves engagement unchanged (`test_navd_death_keeps_engagement`; NavSpeed's handback is tested in WP10);
  - at standstill with stock car events raising `resumeRequired`, fresh intent with `holdPrompt` set makes the TurnPilot RES prompt the current alert with its chime; with stale intent, `resumeRequired` stays (`test_res_prompt_outranks_stock`);
  - with no TurnPilot events, randomized event sets give stock results;
  - alert sanity rules on `TP_EVENTS_SP`;
  - every new `AudibleAlertSP` has a `sound_list_sp` entry whose file opens through soundd's path rule as mono, 16-bit, 48 kHz, and `git check-attr filter` reports `unset` for it (`test_sounds_not_lfs`);
  - `make_sounds.py` regenerates byte-identical files.
- **Command:** `python tools/test_runner.py openpilot/turnpilot/tests/test_events.py openpilot/selfdrive/selfdrived/tests openpilot/sunnypilot/mads/tests`

**WP12: phone stand-in and fixture tools.**

- **Files:** `phone.py` (`--link local|ssh|ble-inproc`; `--region R` or `--valhalla-url URL`; `send`, `cancel`, `status`, `watch`, `route --from fixture|valhalla`, `setup`; Valhalla documents pruned and gz wrappers carrying the inner id, D25), `valhalla_route.py`, `google_fixture.py`, `track_to_doc.py`, `check_fixture.py`.
- **Contract tests** go through the BLE session `Harness` and `Phone` from `ble/tests/test_ble_session.py:61-244`, so the link's `SESSION_CAP` is exercised, not only `Rpc.handle`:
  - a 60 KB v1 `valhalla_osrm` document passes BLE and is accepted;
  - a 60,001-byte document passes BLE and navd rejects it with `size`;
  - a document over the session cap fails at the link;
  - the gz osrm document is accepted;
  - `app_v0.json` is held offroad and rejected onroad with `provider`;
  - cancel and status read-back work.
- **Fixture tool tests:** `google_fixture.py` exits non-zero before any network call without `--confirm`, when `--confirm` does not match the fixture name, when an unexpired fixture of that name exists, and when the ledger is full (`test_google_fixture_needs_confirm`, with the network layer patched to raise). Concurrent fetches lose no ledger entry, fetch one name once and never share a temporary file (`test_no_ledger_entry_lost`, `test_same_name_fetched_once`, `test_writers_never_share_a_temp_file`); the grep test finds no import of it under `openpilot/turnpilot`.
- **Command:** `python tools/test_runner.py openpilot/tools/turnpilot/tests`

**WP17: navd integration.**

- **Files:** `nav/navd.py` (wiring), `nav/link.py`.
- **Work:** wire position, executor, lanes, `resume.py` and the `TurnPilotModelStatus` poll into navd's loop; publish intent with the `alerts` list; watch `managerState` for mapsd; handle `modelV2.big` flips; check that plannerd applies the cap (`longitudinalPlanSP`, section 5.8). After a maneuver ends, navd keeps stepping its executor until the ended turn's cap and over-rotation watch, and a passing turn's cap, end, at most 10 s (`WIND_HOLD_S`), and holds replacements and cancels meanwhile.
- **Tests:**
  - an in-process navd run over `demo_gps.json` and `demo_osm.doc.json` produces the planned maneuvers in order, with every intent field filled;
  - an `unknown` layout or a failed clear in `TurnPilotModelStatus` raises one "Turn memory clear unsupported" notice (`tpNavInfo`) per drive while a route is followed;
  - onroad, mapsd not running while it should run raises "Map display stopped" (`tpNavInfo`) once per stop while a route is followed or `NavDestination` is set, never for the manager's own stop, and nothing with no route and no destination; a mapsd start gets `navRoute` at once and every second for 10 s, and a subscriber created after the start gets the route within about 1 s;
  - with no route, navd lists no alert and never sets `holdPrompt` (DRV-1; `test_no_route_parity.py` checks onroad events, planner outputs, the current alert and its sound against 88990b7f7 over one drive, D16);
  - with no turn timing profile, a route is shown but not executed, and the `tpNavHandback` "Turn timing profile unreadable: you take the turns" reaches the driver through the real NavSpeed and selfdrived (`TestNoProfile`); with `provisional.json` broken too, it reaches `longitudinalPlanSP.events` after NavSpeed's own handback, and selfdrived shows "Navigation stopped" / "Turn timing profile unreadable" (`test_broken_provisional_handback_reaches_the_driver`);
  - an executor skip or handback reaches `status.alert` once, on the tick it is first raised, over the link's "Rerouting" but never over a skip or handback the link raised that tick, and never onto a replacement released that tick (`test_navd.TestStatusAlert`); on the demo drive, each too-fast skip's reroute request is written with "Turn skipped: too fast" (`TestDemoDrive.test_skip_text_reaches_the_phone`);
  - the loop stays under 5% of one core on the Mac with a document parse in flight.
- **Command:** `python tools/test_runner.py openpilot/turnpilot/nav/tests/test_navd_integration.py openpilot/turnpilot/tests/test_no_route_parity.py`

**WP13: replay harnesses.**

- **Files:** `replay_follow.py`, `replay_nav_model.py` (A/B), `replay_planner.py`.
- **Accept:** R2-R5 run unattended under the offline guard, on OSM documents only, and print per-maneuver rows, including the pulse trigger (`anchor` or `gps`) and whether the position gate would have skipped it.
- **Skip bypass (arm B).** `replay_nav_model.BypassExecutor` overrides `_too_fast`, which records the skip test's verdict (`would_skip`) and never skips, and `_commit_blocked`, which returns False and lifts the whole commit guard (section 5.5), so arm B pulses a turn the human drove too fast on its schedule. A harness that bypasses the skip must override `_commit_blocked`, not `_arrives_fast`: `_arrives_fast` is the shared verdict, and overriding it would also change the hold and cap prediction path. In stage 3c the harness overrode only `_too_fast`, so arm B withheld every first pulse on the human-speed logs and R4 `--ab` failed `pulses_on_trigger` and `clear_decays_faster`. The stage 3d override fixes that cause (`test_bypass_arm_pulses_a_turn_the_skip_test_would_skip`). The stage 3d ladder rerun (`research/stage3/final_3d`) confirms it: all four `--ab` runs are back to stage 3b's verdicts, and La Jolla pulses at navd d 4.99 m.
- **Timing:** the 20 Hz loop under 5% of one core on the Mac, with the tick-gap distribution recorded. Re-check on the device at R6.

**WP14: tuning profiles and on-car calibration kit (car stage).**

- **Files:** `tuning.py` (real profiles), `openpilot/tools/turnpilot/calibrate/`.
- **Procedures,** each with an analyzer that writes a profile for the active bundle:
  - low-speed lateral authority at 2-6 m/s with `openpilot/tools/lateral_maneuvers`;
  - steering rate and turn-in distance (ω_max, L_ramp) on a 90 deg corner in an empty lot;
  - longitudinal lag from `aTarget` to `aEgo` in the drive logs, which sets `approach.lag_s` (LAG-CALIBRATION, section 11);
  - pulse lead against turn-in on a hand-built route, and the turn-in offset d_ti;
  - the curb-pulse anchor on Kellen's own junctions;
  - keep response;
  - a 10-20 mph nav lane change;
  - the memory clear A/B;
  - the 120 s standstill hold with `ToyotaStopAndGoHack`;
  - RES while a stop is commanded.

**WP15: BLE live transport (spec done; the radio is car stage).**

- **Done (12-17): the spec and golden vectors.** `docs/turnpilot/BLE_PHONE.md` specifies the link for the app's Kotlin developer: when the radio is on, pairing on both comma UIs, GATT, framing, the CPace pairing ceremony, Noise KK resume, records, JSON-RPC, the TurnPilot keys and session, every error the app must handle, and telemetry. `openpilot/tools/turnpilot/ble_golden.py` writes the golden vectors in `openpilot/tools/turnpilot/tests/fixtures/ble/` (transcripts with an RSA and an EC car identity, and per-primitive vectors) from the real `session.Engine` with injected randomness. Both identities come from the JSON, with no `.pem` file: the EC key from a seed, the RSA key from `golden_rsa.json` (`ble_golden.py:60-73`). `test_ble_golden.py` regenerates them byte for byte from the committed files alone, and its independent client, written from BLE_PHONE.md with only the primitives a Kotlin app has, pairs, resumes and hits the size cap live against the real engine (`test_ble_golden.py:1-9`). `openpilot/turnpilot/tests/test_params_guard.py` checks the keys the phone may write over BLE and sunnylink (D26).
- **To do, car stage. File:** `ble_link.py` (not written yet), which ports the `Phone` client from `ble/tests/test_ble_session.py:61-244`.
- **Dependency:** `bleak`, installed in a separate tools venv (not in the repo's `uv.lock`).
- **Accept:** route sent and status read over the air on the bench; MTU, latency, pairing and coexistence with the hotspot measured on Kellen's comma (risk R1).
- **Command (spec half):** `python tools/test_runner.py openpilot/tools/turnpilot/tests/test_ble_golden.py openpilot/turnpilot/tests/test_params_guard.py`

**WP18: ship guards (done 12-17).**

- **Files:** `openpilot/turnpilot/tests/test_lfs_guard.py`, `openpilot/turnpilot/tests/test_params_guard.py`, the UI hunks U22-U29, `docs/turnpilot/INSTALL.md`.
- **Tests:** no LFS path differs from 88990b7f7 in HEAD or in the index, since a missing LFS object aborts the install and every update (D27); the device brand literals are lowercase "turnpilot" and sunnypilot's are gone from the listed files, and both pairing screens say to type the code in the app, never to scan (`TestDeviceBrand`, `test_pairing_copy_matches_the_app`, D23); the car-written keys refuse BLE and sunnylink writes (D26).
- **Command:** `python tools/test_runner.py openpilot/turnpilot/tests/test_lfs_guard.py openpilot/turnpilot/tests/test_params_guard.py`

**WP19: golden status corpus (done 12-17).**

- **Files:** `openpilot/tools/turnpilot/golden_status.py`, `openpilot/turnpilot/nav/tests/fixtures/status/` (62 cases and a README), `openpilot/turnpilot/nav/tests/test_golden_status.py`.
- **Tests:** regenerating every case from the real navd gives the stored files byte for byte; each validates against `status.v1.json`; together they cover every `route.state`, `next.phase` and `next.signal` state, both lane stages with the blinker, every rejection cause, both request kinds, a navd restart and a lost phone, plus `vehicle` set and null, the blinker parked with no route, the prompt against the blinker (`wanted`, `on`, `late`, and `late` with the blinker on after turn-in), the next prompt on the tick a right is done (a left `wanted`, and a second right `on` with the first right's stalk still on), no prompt while rerouting or suspended, `route.running` through a refusal and null once a route ends or is dropped past the destination, `route.waiting` for a replacement and for a reroute answer held by the wind-down, `route.turns` `car` and `driver` (`manual`, `noProfile`), `request.destination` for a bare destination, and a cancelled route resent and refused `abandoned` (`test_golden_status.py:1-14`). On a deliberate change: `python -m openpilot.tools.turnpilot.golden_status`, then review the diff against CONTRACT.md.
- **Command:** `python tools/test_runner.py openpilot/turnpilot/nav/tests/test_golden_status.py`

**WP16: BeamNG v2 bridge (blocked).** There is no v2 bridge, beamngpy is not installed, and the PC is unreachable. When it exists, routes come from Valhalla on `~/turnpilot_data/valhalla/west_coast_usa_signals` through the same param, with no sim branch in `openpilot/turnpilot`.

## 8. Test ladder

R0-R5 run on the Mac. R4 is the MVP gate: it shows that documents parse, the tracker follows real GPS, pulses fire only where planned, the real small model responds against a baseline, and nothing touches the network. It cannot show that the car turns.

| Rung | Command | Pass | Unverified until the car |
|---|---|---|---|
| R0 baseline | `python -m openpilot.tools.turnpilot.green openpilot/selfdrive/navigation openpilot/sunnypilot/selfdrive/controls/lib/tests openpilot/sunnypilot/system/ble/tests openpilot/selfdrive/selfdrived/tests openpilot/sunnypilot/mads/tests openpilot/cereal/messaging/tests openpilot/selfdrive/controls/tests openpilot/selfdrive/test/longitudinal_maneuvers` | Green (no failure outside `baseline_failures.txt`) before and after every hunk | none |
| R1 unit and contract | the scons line, then `python tools/test_runner.py openpilot/turnpilot openpilot/tools/turnpilot/tests` | All pass: build freshness (`check_key('TurnPilotRoute')`, `NavigationEnabled` default true), no-network lifecycle, off-by-one, BLE session round trip, schemas, never-disengage and DM-priority tests, closed-loop approach | Real BLE MTU, latency and pairing on Kellen's comma |
| R2 fixtures | `python -m openpilot.tools.turnpilot.check_fixture openpilot/turnpilot/nav/tests/fixtures/osm/demo_osm.doc.json --route $DEMO`; after the one manual fetch, the same on `$TP_DATA/fixtures/google/demo_main.json` | Valid, unexpired, 95% of logged fixes before t = 855 s within 15 m of the route. If Google's route diverges, record it, with no second fetch. | Google and OSM geometry quality on Kellen's roads |
| R3 follower, open loop | `python -m openpilot.tools.turnpilot.replay_follow --route $DEMO --segments 0-15 --doc openpilot/turnpilot/nav/tests/fixtures/osm/demo_osm.doc.json` (rlog, 10 Hz GPS) | Crossing error at most 5 m p95; reroute request within 5 s of the 855 s departure and none before 850 s; never `ok` on a fix older than 2 s; 0 faults. Reports `s_std` at each window centre and the share of maneuvers the 4 m gate would skip (target under 10%; recorded either way). | comma four GPS, gps_fuser on device, urban canyons |
| R4 model A/B (MVP gate) | `python -m openpilot.tools.turnpilot.replay_nav_model --route $DEMO/10 --doc <same> --ab` | Live navd plus `TurnPilotDesireHelper` in stock modeld on Metal, against the same frames with no route. The harness blocks logged `carControl` and publishes `latActive = vEgo > 0.3`, because the logged `latActive` drops in t = 640-660 s. Pulses land at their planned trigger (agreeing vision anchor, or the GPS deadline) ± 2 m, and the anchor agrees with GPS within 4 m at the curb-side junctions. Responses beat baseline by the WP0 margins. 0 pulses at standstill or while stopping. With the memory clear, `desireState[turn]` decays faster than without, and non-turn frames match baseline. | Springbock under modeld_v2 (the Mac runs only the small model; `chestnut_compiled()` is `False`, `modeld/helpers.py:41-42`); closed-loop turning; the clear on the chestnut's USB GPU |
| R5 planner closed loop | `python -m openpilot.tools.turnpilot.replay_planner --route $DEMO/10 --nav-log <R4 rlog> --closed-loop` | The real planner with logged `modelV2` and a point-mass car. `turnPilot` binds before the La Jolla right. Achieved speed at turn-in at most v_turn + 0.15 m/s where the rate limit binds, v_turn + 0.5 m/s where the lateral limit binds. turnPilot's own command at least -1.5 on every frame where it sets the cruise target (`min_a_target_turnpilot`: the cruise law's accel, whether or not it wins the planner's min); a run where turnPilot never sets the target fails. The minimum planner output and achieved accel over all frames are reported, with the source and winning candidate of each frame below -1.5, as information only: the stock lead MPC brakes harder than -1.5 when a lead calls for it, as it does on stock. No TurnPilot event changes engagement. | SmartDSU accel tracking, the PCM standstill latch, the model's own braking on the Prius |
| R6 parked bench | install the build; `python -m openpilot.tools.turnpilot.phone send --link ssh ...`, then BLE; set `OnroadCycleRequested`; `python -m openpilot.tools.turnpilot.play_sounds` | navd running; 20 Hz loop under 5% of one core; navd's p99.9 tick gap over 10 minutes measured, and the stale threshold set to max(0.5 s, 2 × p99.9); the route survives the onroad cycle; the panel shows it (OSM document); every TurnPilot sound plays (`play_sounds.py` stops selfdrived and publishes `selfdriveState` with `alertSound` raw 33-35, because the `alertDebug` path only plays `prompt`, `events.py:186-194`); status round trip; mapsd CPU recorded, and mapsd's startup from fork to its first read measured (navd's 1 s `navRoute` resends last 10 s after a start); killing navd onroad leaves no `processNotRunning` and plays the handback chime | BLE on Kellen's AGNOS; Enhanced BSM radar replies |
| R7 empty lot, then quiet roads | calibration kit (WP14); then in order: a stalk lane change at 15 mph, an empty exit, quiet rights, a protected left, a right with a pedestrian yield, a deliberate fast approach (skip and reroute), a red at a right turn, a turn with Blinker Pause Lateral on, a phone drop | Every failure alerted with its cause in the log; zero unexplained edges. Each drive's rlog replays through R3-R5. | (these rungs are the car) |
| R8 Kellen's drive | A to B | Disengagements per drive (north-star metric); maneuvers executed, skipped and handed back, with causes | none |
| BeamNG | blocked (WP16) | not a gate | none |

## 9. Fatal flaws closed

The judges named no fatal flaws in companion-brain or execution-first. Every flaw they named in the other two designs is closed here, and each fix has a named test.

| Flaw (judge, design) | Fix in this plan | Test that proves it |
|---|---|---|
| The red gate keyed on `shouldStop`, which is true only below 0.3 m/s (both judges, stock-max) | Plan-based `stopping` veto plus a clear when stopping starts under 5 deg (5.7) | `test_red_veto_rolling` (WP7); R4 standstill and stopping negatives |
| The approach curve and commit test assumed decel the -0.5 cruise clip cannot give: 1.0-1.5 m/s^2 in stock-max, up to 2.0 in mvp-ladder (both judges) | U14 lowers the clip to -1.5 only while `turnPilot` binds; lag-compensated command; the skip test integrates the same law (5.8) | `test_approach_achieved_speed` (WP10), `test_skip_matches_cruise_law`, `test_cruise_law_parity` (WP7), R5 |
| Plannerd rung checked only `v_target`/`aTarget` (both judges, mvp-ladder) | R5 and WP10 assert achieved speed in closed loop | R5 |
| Unsignalled nav lane changes away from the curb on edge evidence alone (both judges, mvp-ladder) | Stalk-gated nav lane changes; no away-from-curb request without lanes the route establishes (a per-lane list less its turn-only end runs); toward-curb changes need two lane lines with an edge beyond; lane index from the curb edge (5.3, 5.4, EX-2) | `test_lane_change_needs_stalk` (WP9), `test_no_away_from_curb_without_lane_data`, `test_toward_curb_needs_two_lines` (WP8) |
| Undershoot soft-disabled mid-turn (judge 2, mvp-ladder) | `tpNavTakeControl` WARNING; the car keeps steering (5.11) | `test_undershoot_never_disengages` (WP7), `test_tp_events_never_change_engagement` (WP11) |

## 10. Graft ledger

Judge 1 list:

| # | Graft | Where | Status |
|---|---|---|---|
| 1 | Turns on own intent with a chimed signal prompt; stalk only for nav lane changes | 5.3 | Adopted. Companion-brain's skip-if-no-consent is removed. The prompt is now distance-based (S17). |
| 2 | Respect ALC OFF with a loud notice | 5.3 | Adopted |
| 3 | Lane-validity rule, index from the right edge | 5.4, WP8 | Adopted, with stricter rules (S7). The driver-initiated nav change with no lane data is removed (S1). |
| 4 | `with_turnpilot_handback` for real faults | 5.9 | Adopted, then removed in review (S3, S4): no trigger is left once the clear runs locally in modeld and navd's death no longer disengages. "GPS lost with a maneuver within 30 s" stays dropped (5.9). |
| 5 | One-shot latch, no NO_ENTRY, excluded from `has_disable_events` | 5.9 | Removed with item 4. No TurnPilot event defines NO_ENTRY. |
| 6 | Desire-memory clear in both runners | 5.6, U10, U12, WP9 | Adopted. Placement is `before_run`, ahead of the `mt1` line; it now also runs the local finish. |
| 7 | Q - 6 re-pulse; hold through `latActive` gaps | 5.5, WP9 | Adopted, plus holding through short intent gaps (S5) |
| 8 | Full red veto | 5.7, WP7 | Adopted; the re-entry edge obeys the schedule window (S9) |
| 9 | `a_cruise_min` hunk active only while binding | 5.8, U14 | Adopted at -1.5 (curve 1.0), so the ordering holds |
| 10 | Corner speed from the model plan | 5.8 | Adopted, with the steering-rate limit applied to the re-taken R (S13) |
| 11 | Pin lane-change state on a same-side blinker; pin after a nav change until release; nav entry ahead of `:61` | 5.3 | Adopted through the CarState mask, with no `desire_helper.py` hunk. The pin now starts at the turn prompt (S1). |
| 12 | RES as standstill falling; SnG after the hold test; pedal | 5.10, WP14 | Adopted, with a separate `wants_go` predicate so the prompt can fire (S16) |
| 13 | Per-bundle profiles and notice; calibration kit; `s_std` and `positionUntrusted` | 5.1, 5.2, 5.8, WP14 | Adopted. The position gate is absolute (4 m) and the curb pulse is vision-anchored (S12). |
| 14 | Never reload abandoned ids; osrm steps; banner synthesis; `parse_banner_instructions` | 3.2, WP1, WP2 | Adopted |
| 15 | WP0 desire probe first | WP0 | Adopted |
| 16 | "Unverified until the car" column; achieved speed in plannerd rungs | 8, WP10 | Adopted |
| 17 | Route doc `DONT_LOG`; logged once on RawData0, OSM only; plan on a typed slot | 2.3, 4, WP5 | Adopted on `CustomReserved19`. RawData0 carries the compact step model in parts of at most 60,000 bytes (C1). |
| 18 | 30-min expiry; `requests.get`-raises lifecycle test; grep test; manual confirmation; one-request budget; contract tests at 60 KB and 60,001 B; R4 publishes `latActive` | 3.2, 4, WP5, WP12, R4 | Adopted. Expiry is on the device's monotonic clock (S26); the confirmation needs a TTY (S25); the 60 KB tests run through the BLE session (C18). |

Judge 2 list:

| # | Graft | Where | Status |
|---|---|---|---|
| 1 | WP0 first; R4 passes on its margins | WP0, R4 | Adopted |
| 2 | Runnable ladder, env block, unverified column, `demo_osm.doc.json`; achieved-speed rung | 7, 8 | Adopted, with S0, the build line and the baseline-failure file (C3, C4, C10) |
| 3 | SoftDisableView with latch, real faults only, no NO_ENTRY, undershoot and skips non-disengaging | 5.9, 5.11 | Non-disengaging undershoot and skips adopted. The SoftDisableView and latch were removed in review (S3, S4). "Position lost while committed" stays dropped (5.9). |
| 4 | Cut 1 Hz status and the 5 s heartbeat; BLE status for phone loss; propose a BLE nav topic | 3.1, 3.3, 3.4 | Adopted |
| 5 | Log the route once on RawData0, OSM only; position-source abstraction and dropout test | 4, 5.1, WP4 | Adopted; the filter uses its own projection (C9) |
| 6 | Fixture hygiene; reroute fixture from the logged track; under 5% CPU | 4, WP12, WP13 | Adopted; OSM fixtures carry an ODbL licence (S24) |
| 7 | Lane-validity rule with two-way-road tests | 5.4, WP8 | Adopted, with shoulder, parking and one-lane cases (S7) |
| 8 | Offset test, banner synthesis, lanes, `allManeuvers`, `valid=False` after 2 s, proximity validation, abandoned ids, no-network test | 3.2, 5.1, WP1, WP5 | Adopted |
| 9 | Split signalling | 5.3 | Adopted |
| 10 | Stalk-hold guards | 5.3 | Adopted through the mask. The NUDGELESS claim is corrected (5.3). |
| 11 | Real queue length, hold through gaps, response check, done angle, `positionUntrusted` | 5.5, 5.8 | Adopted, plus exits from `executing` (S10) and the resume rule (S11) |
| 12 | Concrete memory clear on `state_pairs` only, CPU fakes plus Metal A/B, built only after logs show over-rotation | 5.6, WP9, R4 | Mechanics adopted. The "only after logs" gate is dropped (top of document). |
| 13 | `a_cruise_min` as a gated work package | 5.8, U14 | The gate is dropped; it ships on |
| 14 | Profiles, notice, calibration kit, RES detection | 5.2, 5.10, WP14 | Adopted |

Also dropped from the base design:

- the 5 s `TurnPilotPhone` heartbeat;
- the at-least-1 Hz status writes;
- the per-turn stalk consent;
- overriding ALC OFF;
- the gated DM maneuver allowance (D13).

From the other designs, these were not taken:

- stock-max's subclass of stock `RouteEngine` (it couples to a moving alpha class);
- stock-max's arrival soft-disable;
- execution-first's hold-and-confirm lefts (they contradict the 11-08 ruling that lefts are driven);
- execution-first's private capnp on `customReservedRawData0`.

## 11. Risks and unknowns

- **Model response.** Whether the 1.0 models take junction turns and keeps from pulses alone at Prius speeds is unknown. The steering-rate limit pushes turn speed down to about 1.8-2.7 m/s, below the 4-5 m/s at which v1 saw the model drop a turn desire, so WP0's low-speed probe is the first gate. If the model does not respond, turns become loud skips and misses. Springbock is measurable only on the car, and only if a bundle is selected.
- **Prius steering.** A 90 deg corner needs 165-310 deg of wheel (research); the rate limit keeps the commanded wheel rate near 90 deg/s, but ω_max and L_ramp are provisional until WP14. Expect `tpNavTakeControl` on many urban turns until the profile is tuned. Kellen accepts this.
- **Curb-pulse anchor.** The vision anchor is a new detector with no measurement behind it yet. If WP0 finds the model's road edges do not open reliably at junctions, curb-side rights fall back to the GPS deadline with a 2 m `s_std` requirement, and more of them skip as `positionUntrusted`.
- **Unprotected lefts.** Yielding to oncoming traffic is the model's alone. R7 starts with protected lefts.
- **Red lights.** The red rule holds only as far as the model sees the light. The veto stops TurnPilot from adding a go.
- **Memory clear.** Unverified for the feature queue and for the modeld_v2 stock-dependency layout. The over-rotation warning is the backstop.
- **Never disengaging.** With `tpFault` gone, a turn that goes wrong under way relies on the take-control warnings and the driver. Stock disengagement paths (DM, car faults, `processNotRunning` for every other process) are untouched.
- **Google route source.** Today's app output is refused onroad until D1 is decided, so the companion app must route on OSM before it can drive the car. D24 picks hosted Valhalla on OSM for that.
- **Hosted routing and search (D24).** The FOSSGIS Valhalla server and komoot's Photon demo server are single volunteer-run servers with no availability guarantee, meant for light personal use. A server that is down or slow makes a reroute fail loudly, and the car hands back with "No new route" after 15 s. The trip's start and end go to the server's operator. Only one FOSSGIS request has been made, on the demo route (2026-12-17); the reroute form, Photon and Stadia are unverified live. An app for other drivers needs a paid or self-hosted server, and on-phone Valhalla removes the dependency.
- **Long trips (D25).** A trip over about 100-130 km of dense suburban route does not fit one document even pruned and wrapped, and the phone refuses it loudly. There is no multi-document handoff yet.
- **Known gaps after stage 3.** A first pulse that lands with 15 deg or more already turned goes straight to `executing`: no response event is logged and the plan's corner radius is not re-taken for it. `tpNavTakeControl` is a WARNING, so selfdrived does not show it while openpilot is inactive; NavSpeed logs it as not shown. Stage 3 left these partly fixed or not fixed:
  - **EX-9, lane pockets (partly fixed).** At a junction with both a left pocket and a right-turn bay, once the bay opens, a car left in the leftmost through lane reads as lane bounds (1,2), the same as a car in the pocket, and the turn goes out from it (section 5.4). A right-turn bay that opens under about 60 m before the junction is still skipped and rerouted (D17). Telling these apart needs a model-based detector of the car's own lane changes, or lane data along the approach.
  - **EX-15, keep memory (partly fixed).** Keeps are no longer refreshed past the gore, but at 25 m/s the keep's last edge stays in the model's memory 0.6-0.75 s into the next maneuver (0.75 s with a 100 m gap, 0.60 s with 150 m). The clear zeroes only the turn channels (`modeld_hooks.TURN_CHANNELS`) and runs only for turns (`executor._done`); `desire.py` should also clear keep memory when a keep is done.
  - **EX-16, keep wrong exit (partly fixed).** The mainline check at a keep's end engages only for keeps of about 23.6 deg or more. The demo's 10.4 deg keep, with its branches 3.69 m apart there, is judged done, and off-route detection stays the backstop for gentle keeps.
  - **NAV-5, restart restore (partly fixed).** A restarted navd restores from the last status write, which is non-blocking. A write still in flight when navd stopped is not restored.
  - **P-1, placement after a corner (partly fixed).** The false skip is gone, but right after a corner the tracker's belief lags the truth by about 5-6 m until the corner's correction arrives, so a close second turn pulses late. A right 10 m after the first pulses at a true 2.8 m; lefts 10 and 15 m after pulse at a true 5.0 and 8.3 m while navd reads 10.3 and 14.5 m. The fix belongs in `position.py` and needs K1-K3 re-validated.
  - **NAV-18, blocking mirror write (not fixed).** `link.Mirror.set` writes `NavDestination` with a blocking `Params.put` on a route change, a re-mirror or an athena refusal. On the Mac that takes 0.14 ms median and 0.47 ms at most; the device's flash is unmeasured.
  - **Hold-path handback in selfdrived (not done).** No selfdrived-side handback exists for the `resumeRequired` hold path in `car_specific.py`. A one-shot event there would never show, because it lands before selfdrived initializes or under its 5 s startup alert, so it needs NavSpeed's hold-until-shown logic.
  - **K13, curb-pulse anchor (not fixed).** The anchor (a turn-side road edge or lane line opening) never fires on the demo drive: R4 gets 0 readings in 38 frames at the curb-side junction in stages 3a and 3b, and the La Jolla turn pulses on its GPS deadline (navd d 4.99 m).
  - **Approach hold cost (unmeasured).** The hold runs up to 8 predictions per tick, and the skip test one more (`executor._arrives_fast`). On the Mac, after stage 3c, `Executor.step`'s p99 is 0.53 ms and its worst tick with 9 predictions 1.4 ms; the comma device is unmeasured.
  - **EX-11, start heading (partly fixed).** Each new executor starts with the heading unverified, so a verified heading is not carried across a reroute. The fuser's heading from 1 m/s covers most reroutes, but it needs the car to have passed 5 m/s earlier in the drive, so a parked start 10-15 m before a turn gets the loud `headingUnverified` skip.
  - **LAG-CALIBRATION (not fixed).** The skip test, the approach hold and the commit guard integrate the cruise law with a 0.3 s actuator lag (`approach.lag_s`). A slower real response puts turn-in over the limit: in the stage 3c review, a left R12 started from a stop 26 m out turns in at 3.82 m/s with a 0.6 s lag and 4.65 m/s with 0.8 s, against a limit of 2.86 m/s, and the stage 3d tree gives the same figures. The fix is to measure the Prius's lag from `aTarget` to `aEgo` on the car and set `approach.lag_s` to it (WP14).
  - **S11-PLAN-TIGHTER-AFTER-COMMIT (not fixed, predates stage 3c).** Once the model takes the pulse, the plan's corner may tighten v_turn up to turn-in (section 5.8). A plan corner whose radius reads 0.5-0.85 times the route's right after the pulse lowers v_turn while the car is at the route corner's approach speed, often still accelerating, and nothing after commit can shed it: up to 2.4 m/s over the new limit. In the stage 3c review 121 of 192 such runs turned in over it (a left R40 read as R20, from a stop 30 m out, turns in at 6.89 m/s against 4.61); after stage 3d, 119 of 192, worst +2.37 m/s. Holding the floor after commit does not help. The remedy has to act before the pulse. Two options, neither validated: aim the approach under v_turn by a margin where the radius comes only from map geometry, or limit acceleration inside the pulse window.
  - **R2-GUARD-FLICKER, first verdict (partly fixed).** The commit guard's hysteresis needs a fast verdict before the low reading, so one low reading on a turn's very first verdict still commits the pulse. Of the stage 3c review's 12 first-verdict cases (`r2c_k0`), 9 still pulse on the stage 3d tree, as on 52ce61b6d, worst turn-in 3.75 m/s against 2.86 (R12) and 6.09 against 5.98 (R25). A variant that commits a first verdict only with a 0.25 m/s margin would close 10 of 12 but delays 252 first pulses across the stage 3d sweeps (cold start, GPS gap, late fix, reroute, close turns and stops), so it was not adopted.
  - **Withheld-pulse limbo (partly fixed).** Verdicts that alternate so neither count completes (fast, then 4 calm, repeating) carry a turn past its vertex unpulsed. `_unpulsed` then ends it as `missed` with "Turn missed" and a reroute, or `done` with the cause `noPulse` if the driver takes it (section 5.2). It is loud, but the alert does not say the turn was too fast. None of 1,800 noisy-reading runs reached it. A `tooFast` skip at turn-in was tried and reverted: it skipped 6 turns that complete without it.
  - **Post-commit hold chatter (cost of R1-HOLD-GIVEUP-AFTER-COMMIT).** The committed turn's hold stays at the floor on ticks where no hold meets the aim, so under noisy readings the published command can flap between the floor and a regained hold or the plain curve. One-tick `vTarget` drops over 0.5 m/s in the noisy-reading sweep rise from 298 without the fix to 1,232 with it. The car's `aTarget` does not swing more: reversals per run fall from 0.65 to 0.56, and the largest peak-to-peak from 3.17 to 2.85 m/s^2.
  - **Skip text in status (partly fixed).** `status.alert` carries the executor's skips and handbacks (section 3.3), but not navd's own "Turn speed control lost" handback or its take-control alert, which `navd._step_executor` raises straight into navd's alert list. For the first, `route.turns` reads `driver` with `route.reason` `capLost` for as long as the cap is lost (section 3.3).
- **BLE.** PR-2187 is open and may change. Pairing, MTU and coexistence with the hotspot are unmeasured on Kellen's comma. The app's side is now pinned by BLE_PHONE.md and the golden vectors (WP15), so a change to PR-2187's session code fails `test_ble_golden.py` instead of passing silently; `ble_link.py` and the real radio remain.
- **NNLC on the first drive (D20).** A fresh device drives its first drive without NNLC, because the UI removes the key before any car is seen and card reads it before writing `CarParams`; navd turns it on at that drive's end. A device that ran an earlier v2 build, with `"0"` stored, gets the one-time flip (`TurnPilotNnlcMigrated`) at its first navd start or drive end on this build, but only if navd runs: with `NavigationEnabled` off and `TurnPilotNavMigrated` set, U1's gate never starts navd (`process_config.py:135-136`), and NNLC stays off until navigation is switched on or NNLC is set by hand. The order of card, the UI and navd on the device itself is unverified: `test_navd.TestNnlc` replays it on the Mac.
- **Status writes near a turn (D21).** `car` counts as a status change from `prepare` through `executing` and while a prompt is up, not only while a lane need is active, and `car.blinker` always. A change confined to `car` or to `next.signal.state` is written at most once a second, so a `car.pilot` flickering at 2 Hz raises navd's writes on a turn approach from 10 a minute to about 50, and a blinker toggled 5 times a second with the prompt up gives the link alone 55 a minute, where each edge used to be a write (601) (review measurements). Each write is a non-blocking param write of 0.7-1.8 KB (the golden corpus); the device's flash cost is unmeasured (compare NAV-18).
- **Install path (D27).** Settled: the installer URL `kaileh57/master` clones the `kaileh57/openpilot` mirror, which every push of `master` updates. SSH (INSTALL.md, Path B) remains the fallback. Neither has run on a comma.
- **Kellen's car.** Trim (BSM radars), EPS firmware, ZSS, a gas interceptor, and whether TSS-P radar tracks arrive through the SmartDSU are all unknown.
- **Re-syncs.** Enum appends conflict every re-sync and are renumbered by hand. The subclass and alias approach means upstream changes to `DesireHelper.update` drift silently rather than conflict. `test_desire_parity.py` (WP9) is the tripwire: it fails when the subclass and the re-synced stock class diverge with no intent. U18 depends on `BlinkerPauseLateral.update` keeping its CarState argument.

## Appendix: Review log

One line per finding. C = codebase reviewer, S = rules, safety and legal reviewer, numbered in the order the review listed them.

| # | Finding | Resolution |
|---|---|---|
| C1 | msgq aborts navd on messages over a third of the 250 KB queue | Fixed: `safe_send` refuses anything over 80,000 bytes; RawData0 carries the compact step model in parts of at most 60,000 bytes; gz documents are capped at 1 MB decompressed (`size`); `navRoute` is simplified to 5,000 points or fewer; WP5 runs a long route in a subprocess and asserts exit 0; since stage 3 the intake caps a document at 20,000 points, and the test runs 19,995 (2, 2.1, 3.2, WP5). |
| C2 | New wavs fall under the LFS rule and the bucket Kellen cannot push to; v1's generator needs scipy | Fixed: chimes move to `openpilot/turnpilot/assets/sounds/` with a scoped `.gitattributes` (`git check-attr` on a scratch repo shows filter unset), `sound_list_sp` uses relative names that soundd's path rule resolves, `make_sounds.py` uses stdlib `wave` plus numpy, and fixtures are JSON only (2.1, U16, WP11). |
| C3 | `libparams_c` and generated C++ go stale after U2, U3, U8 | Fixed: the scons line is in the env block, WP3 and R1, with a full `scons` before C++ replay or loggerd; WP3 and R1 assert `check_key('TurnPilotRoute')` and the `NavigationEnabled` default (2.2 notes, 7, 8). |
| C4 | R0 is not green at baseline on the Mac | Fixed: both test IDs are recorded in `baseline_failures.txt`, `green.py` fails only on failures outside it, and R0, WP3 and WP10 use it (7, 8). |
| C5 | The 245-test longitudinal maneuver suite passes a partial dict to the real planner | Fixed: the suite is in R0 and WP10; NavSpeed reads intent, `managerState` and `selfdriveState` through its own readers and touches only `carState.vEgo` in the planner's `sm`, and only while it tracks a committed maneuver (`test_partial_sm_dict`) (2.2 notes, WP10). |
| C6 | Work packages depend on files created by parallel or later packages | Fixed: U4-U8, `intent.py` and the `tuning.py` skeleton move to WP3; WP2 needs WP1, WP4 needs WP1 and WP2, WP7 needs WP3, WP10 needs WP7, WP12 needs WP3, WP5 and WP6; WP17 wires position, executor and lanes into navd before WP13 (7). |
| C7 | No path from modeld to selfdrived for the "clear unsupported" notice | Fixed with the param option: the helper writes `TurnPilotModelStatus`, navd polls it and raises the notice (a silent `tpNavInfo` since stage 3, K9); a `ModelDataV2SP` field was not chosen because it needs fill lines in both runners (`modeld.py:484`, `modeld_v2/modeld.py:525`) (2.3, 5.6). |
| C8 | NavDestination removal races the manager's offroad clear | Fixed together with S15: navd subscribes to `deviceState`, and one rule (started for 3 s before and after, no `ChestnutRetry` or `OnroadCycleRequested` in 10 s) replaces both proposals; 3 s is used because it also covers the 1 s case; WP5 reproduces the manager ordering in both orders (2.3, WP5). |
| C9 | `RouteTracker.project()` window is anchored on monotonic progress | Fixed: `position.py` projects within `s_pred ± max(30 m, 3 × s_std)` using `nearest_segment` and `cumulative_distance`; WP4 tests resume after 480 m of dead reckoning and a backward correction (5.1, WP4). |
| C10 | `COMMA_CACHE` does not exist and research data is in the volatile scratchpad | Fixed: S0 copies the cache, fixtures and ported scripts first; `offline.py` makes a cache miss raise; WP4 reads a committed `demo_gps.json` instead of LogReader (7, WP4). |
| C11 | The "never imported" check flakes under `test_runner` | Fixed: the check runs in a fresh interpreter via `subprocess.run` (WP5). |
| C12 | Flipping the default does nothing on installs that stored `"0"` | Fixed: navd runs a one-time migration keyed on `TurnPilotNavMigrated`, and U1's gate starts navd while that key is unset; the phone's write stays as a second path (2.3, U1, U3, WP5). |
| C13 | No tool plays arbitrary sunnypilot sounds | Fixed: `play_sounds.py` stops selfdrived and publishes `selfdriveState` with `alertSound` raw 33-35; R6 uses it (2.1, WP11, R6). |
| C14 | Cruise law described with a 1.5 upper clip and an `a_prev` jerk floor | Fixed: text uses `ACCEL_MAX = 2.0` and min(a_cruise_prev, a_target_prev); `speed_model.py` imports `ACCEL_MAX` and copies the jerk table (importing the planner would pull the acados MPC into navd, `longitudinal_planner.py:13`) with a parity test; the rerun (`approach_sim3.py`) gives identical numbers for decelerating approaches (5.8, WP7). |
| C15 | `connected` is a session count, not a boolean | Fixed: lost at 0, present at 1 or more (3.4, WP6). |
| C16 | `RouteCodec` omits `seconds` = 0 and `spoken` = null | Fixed: the parser defaults a step's missing `seconds` and `spoken`, and `app_v0.json` includes such a step; the top-level `seconds` has no default in `Route.kt:14` and is always written (3.2, WP1). |
| C17 | The stalk mask does not reach Blinker Pause Lateral | Resolved by S8's fix rather than an acceptance prompt or skip: with U18 the prompted blinker no longer pauses steering, so there is nothing to warn about; tested in WP9 (5.3, D14). |
| C18 | `SubMaster.update()` blocking, duplicate or `None` runners, no raw-byte param API, BLE cap not exercised | Fixed: `IntentReader` calls `sm.update(0)`; `clear_turn_memory` de-duplicates and drops `None`; navd compares the bytes of the file at `get_param_path`; the 60 KB and 60,001-byte tests run through the BLE session `Harness` and `Phone` (2.1, 5.6, WP3, WP5, WP12). |
| S1 | Obeying the left-turn prompt can start a lane change into oncoming traffic | Fixed: `turnZone` starts at the turn prompt and latches; a turn-side blinker after the prompt is never a lane change; lane changes toward the turn side happen only through `laneNeed`, backed by lane data, whose deadline is max(60 m, prompt distance) so it always ends before the prompt; the "driver signals before turnZone with no lane data" path is removed; `test_prompted_blinker_never_changes_lane` (5.3, 5.4, WP9). |
| S2 | TurnPilot alerts can replace DM alerts and their sounds | Fixed: four events at LOWEST and `tpNavTakeControl` at LOWER, strictly below the LOW DM alerts (ties go to the later start frame, so MID would fail); the helper leaves `lane_turn_direction` at `none` so the LOW "Turning" alert cannot hide TurnPilot's, and U19 hides the LOW stock `resumeRequired` while the RES prompt is up; `test_dm_alerts_win`, `test_res_prompt_outranks_stock` (6, 5.10, WP11). |
| S3 | NavigationEnabled on makes navd and mapsd engage-critical | Fixed: U17 adds both to `ignored_processes`; NavSpeed raises a chimed handback on stale intent in any state, idle included, and on a navd that crashed or never published (K11); navd reports a mapsd stop onroad while it follows a route or a destination is set, once per stop; `test_navd_death_keeps_engagement` (5.9, 3.7, WP11). |
| S4 | tpFault soft-disables mid-turn and leaves the queued pulse in memory | Fixed: the helper finishes locally (turned angle from `vEgo × curvature` via the `sm` passed to `before_run`, clear at the done angle), NavSpeed keeps the speed cap, `tpNavTakeControl` replaces the mid-turn fault, parsing runs in a worker thread, and the stale threshold is set from R6's measured p99.9 tick gap; with no trigger left, `tpFault`, its wrapper and its latch are removed (5.9, WP9, WP10, R6). |
| S5 | An intent gap mid-turn creates an unplanned rising edge | Fixed: the helper holds the desire through gaps below the threshold, and after any `none` frame stays at `none` until `pulseSeq` changes; `test_intent_gap_no_edge` (5.3, WP9). |
| S6 | Keeps bypass every lane-change safeguard | Fixed: a keep pulse goes out only from the lane nearest the ramp side or with route lane validity; otherwise a stalk-gated nav lane change comes first, with skip and reroute at the deadline; `test_keep_waits_for_ramp_lane` (5.12, WP7). |
| S7 | Lane rules accept shoulders, parking lanes and one-lane roads | Fixed, then tightened in stage 3 (EX-2): toward the curb needs two lines at least 2.8 m apart with an edge beyond (route lane data no longer counts there); away from the curb needs lanes the route establishes, the junction's list less its turn-only end runs, at least the high end of the index + 2; a bare `lane_count`, `oneway` or `divided` never counts; a needed lane the car cannot establish is the driver's ("Take the left lane yourself"); WP8 covers shoulder, parking, bike plus parking, one-lane one-way and 1+1 divided (5.4, 5.12, WP8). |
| S8 | Blinker Pause Lateral drops steering when the driver obeys the prompt | Fixed: U18 passes `blinker_view(carState)` to `BlinkerPauseLateral` in `controlsd_ext.py`, exempting the side TurnPilot owns; `test_blinker_pause_exemption`; D14 (2.2, 5.3, WP9). |
| S9 | The post-stop entry edge has no distance gate | Fixed: it is a new first pulse that obeys the schedule window; `test_reentry_waits_for_window` (5.7, WP7). |
| S10 | A maneuver can stay in `executing` forever | Fixed: exits at 30 m past the vertex, 2 s of steady heading, or 15 s of moving time (so a yield cannot trip it), ending in `done` or `missed` by heading; the speed source releases 10 m past the vertex in any phase; `test_executing_always_terminates` (5.2, 5.8, WP7). |
| S11 | A mid-turn stop longer than the desire memory loses the turn | Fixed: exactly one resume edge after Q - 6 standstill frames with under angle - 30 deg turned, bounded by done and the clear; `test_midturn_stop_longer_than_queue`, measured in WP0/R4 or R7 (5.5, WP7). |
| S12 | The position budget contradicts the 8 m curb pulse | Fixed: GPS opens a 20 m window, the curb pulse fires on an agreeing vision anchor, the GPS deadline needs `s_std` ≤ 2 m, and an absolute 4 m gate replaces the d/4 rule; R3 reports the skip share and R4 checks the anchor (5.1, 5.5, R3, R4). |
| S13 | Corner speed ignores the Prius's steering rate | Fixed: v_turn = min(lateral, rate limit) with provisional ω_max 90 deg/s and L_ramp 6 m, giving 1.84 and 2.71 m/s, applied to the re-taken R and the skip test; the command floor drops to v_turn - 0.4 m/s and the skip tolerance to 0.15 m/s where the rate limit binds, because the rerun showed the old floor arriving at about 103 deg/s (`approach_sim4.py`); one correction: the carcontroller drops the request for one frame per 17 frames above 100 deg/s (`lateral.py:174-192`), not for good, so WP14 measures the real EPS limit; `test_v_turn_rate_bound` (5.8, WP7, WP14). |
| S14 | A mid-drive big-to-small model fallback silently loses the desire | Fixed: navd watches `modelV2.big` (both runners fall back, `modeld.py:448`, `modeld_v2/modeld.py:488`), reloads the profile, announces it (chimed while the executor steps, a silent `tpNavInfo` notice otherwise since stage 3), re-pulses under 15 deg and warns mid-turn; `test_model_swap` (5.5, WP7). |
| S15 | NavDestination removal races the chestnut onroad cycle | Fixed with the single rule described under C8, tested in both tick orders (2.3, WP5). |
| S16 | "Press RES to go" can never fire | Fixed: a separate `wants_go` predicate without the standstill-bound `stopping` or `longitudinalPlan.shouldStop`, worded "Car holding: press RES when clear"; it moves to navd so its text comes through the alerts list (test in WP7 rather than WP10), and because the LOWEST prompt would lose to stock's LOW `resumeRequired`, U19 removes that silent banner while the prompt is up (5.10, U19, WP7, WP11). |
| S17 | The signal prompt comes too late for 100 ft of signalling | Fixed: the prompt fires at d ≤ d_ti + 30.5 m + 2 s × v, repeats every 3 s until a same-side blinker, logs `unsignalled`, and starts `turnZone`; `test_prompt_leads_turn_in` (5.3, WP7). The repeats were bounded on 12-17 (D21). |
| S18 | Six events share one text pair | Fixed: `alerts @24 :List(Alert)` gives each event its own text, and stale-intent texts are hard-coded in `events.py`; `test_alert_text_per_event` (2.4, 6, WP11). |
| S19 | Google-sourced routes are executed by default | Fixed: the provider gate refuses `google_routes_v2`, `fixture_google` and `unknown` (v0) onroad with cause `provider`, holds them offroad, and R3-R5 run OSM only; D1 and CONTRACT.md record the change to what the companion was told (D1, 3.2, 4, WP5, WP12). |
| S20 | The NavDestination mirror logs destination coordinates | Fixed: the mirror is `{tpRouteId}` for every provider, since the UI gate checks presence only (`ui_state.py:103,275`) and no running process reads the coordinates; WP5 asserts it (2.3, WP5). |
| S21 | D1 contradicts section 4 on Google search and preview | Fixed: car-bound destinations come only from an OSM geocoder, and any preview draws the executed document's geometry; recorded in CONTRACT.md (D1, 4). |
| S22 | Nominatim usage limits are missing | Fixed: Photon for typeahead; public Nominatim only on submit, at most 1 request per second, with an app User-Agent, a cache and attribution; in CONTRACT.md (4). |
| S23 | iOS destination entry arguably falls under DPLA F(i); F(iii) EULA notice missing | Fixed: iOS is display-only for car trips until legal review, and shows the F(iii) notice if it displays guidance; in CONTRACT.md (D12, 4). |
| S24 | An attribution field does not satisfy ODbL in an MIT repo | Fixed: OSM fixtures live in `fixtures/osm/` with an ODbL 1.0 `LICENSE` excluding them from the MIT grant, trimmed to one corridor (2.1, WP1). |
| S25 | `--confirm <name>` can be typed by an agent | Superseded after review (Kellen asked for the key to be used in testing): `--confirm <name>` plus a 3-request ledger cap, run only by the main session. Original fix: the tool requires a TTY on stdin and stdout and a typed confirmation of the printed request summary, exits before any network call otherwise, and Kellen runs it himself; `test_google_fixture_needs_tty` (4, WP12, R2). |
| S26 | A stored route resumes silently; expiry mixes phone and device clocks | Fixed: a chimed "Resuming route to <name>" at the first onroad transition, and expiry on the device's monotonic receipt and last-active times, with `created_ms` used only for ordering; WP5 tests park-and-resume and a 2-hour phone clock offset (3.2, WP5). |
| S27 | A remote write can change the route mid-drive without the driver hearing | Fixed: onroad replacements need `parent` equal to the current `id` or must answer an open request (`notParent` otherwise), a changed next maneuver chimes "New route", and the `TurnPilotPhone` link is logged; WP6 tests (3.6, WP6). |
