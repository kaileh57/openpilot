# Install TurnPilot on the comma four for the 2016 Prius

This guide is for Kellen. It covers installing this build on the comma, setting it up for the Prius, pairing the companion app, the optional Google Fi eSIM, and the checks to run before the first drive. Anything marked (unverified) comes from source code or public documents and has not been seen on a real device.

## What you have and what this build is

This guide assumes this hardware:

- A comma four (device type `mici`) with a Chestnut, comma's USB-attached AMD GPU that runs the big driving models. Which comma is in the car comes from project notes, not from the device (unverified). A comma four has an **esim** entry under **Settings > network**; a comma 3X doesn't. Where the comma 3X differs, this guide says so.
- A 2016 Toyota Prius (TSS-P) with a SmartDSU, which lets openpilot control speed when alpha longitudinal is on.

The software is `kaileh57/turnpilot`, branch `master`. It is a fork of sunnypilot (openpilot 1.0 plus sunnypilot's Bluetooth phone link) that adds phone-driven turn-by-turn navigation: the companion app sends a route over Bluetooth, and the car steers its own turns, slows for them, and changes lanes when you move the stalk. It also steers with sunnypilot's neural-network lateral control (NNLC) by default. The home screen reads "turnpilot". This build has not been driven on a real car yet.

The comma reads the Prius's blinkers (CAN message `0x614`) but has no way to turn them on. The car makes each turn on TurnPilot's own intent whether or not you signal, so signal when it asks: your signal is the only one other drivers see.

## Install

Both paths put the build in `/data/openpilot`. Path A needs only the comma's setup screen, so use it unless it fails. Path B needs SSH on a comma that already runs software.

Do the whole install on Wi-Fi, not on the Fi eSIM. The first install downloads about 950 MB of large files (LFS objects), possibly an operating system (AGNOS) image of up to about 2.2 GB, and later one or two driving models.

### Path A: installer URL

The comma's setup screen turns `USER/BRANCH` into `https://installer.comma.ai/USER/BRANCH` (`openpilot/system/ui/mici_setup.py:465`). That installer clones `github.com/USER/openpilot.git` at `BRANCH` (unverified: inferred from comma's installer source and from other forks that rely on it).

`github.com/kaileh57/openpilot` is an install mirror of `kaileh57/turnpilot`, made on 2026-12-17. It carries `master` only. Every push of `master` from the development Mac goes to both repositories, and a hook there refuses any other branch on the mirror. On 2026-12-17, a laptop clone of the mirror with the installer's own commands got this build's `master` and all seven submodules; nobody has run it on a comma yet. To check that the mirror is current before you touch the device, run these on a laptop:

```
git ls-remote https://github.com/kaileh57/openpilot.git refs/heads/master
git ls-remote https://github.com/kaileh57/turnpilot.git refs/heads/master
```

Both must print the same hash. If they differ, use Path B.

To install with the URL, follow these steps:

1. If the comma runs software already, open **Settings > software** and tap **uninstall sunnypilot** (or **uninstall openpilot**). The comma restarts and resets its `/data` storage, which erases its settings, saved Wi-Fi networks, SSH keys and paired phones (the operating system does the reset; unverified exactly what it keeps). Then it shows the setup screen.
2. On the setup screen, connect to Wi-Fi.
3. Use **slide to install custom software** and type `kaileh57/master` as the URL.
4. Wait. The installer clones the repository, fetches its submodules and LFS files, and restarts into the first boot.

Every later update then comes through the mirror. If `kaileh57/openpilot` is renamed, deleted, or recreated, updates break or point somewhere else.

### Path B: SSH install

This path needs software already running on the comma, because the setup screen has no SSH. It clones the real `kaileh57/turnpilot` URL with the same steps the installer runs.

To turn on SSH, follow these steps:

1. On the comma, open **Settings > developer > ssh keys** and enter your GitHub username. The comma accepts every public key in your GitHub account.
2. Turn on **enable SSH** on the same screen.
3. Find the comma's IP address under **Settings > network**, below the Wi-Fi network name.
4. From a laptop on the same Wi-Fi, connect:

   ```
   ssh comma@IP_ADDRESS
   ```

   Replace `IP_ADDRESS` with the address from step 3.

To install, run these commands on the comma. If the SSH connection might drop, run `tmux` first so the commands keep running.

```
df -h /data
export GIT_LFS_SKIP_SMUDGE=1
rm -rf /data/tmppilot
git -c submodule.tinygrad.update=none clone --progress -b master --depth=1 --recurse-submodules https://github.com/kaileh57/turnpilot.git /data/tmppilot
cd /data/tmppilot
git -c 'remote.origin.fetch=^refs/heads/*' submodule update --init --depth 1 -- tinygrad_repo
git submodule update --init
./tools/lfs.sh pull
cd /data
mv /data/openpilot /data/openpilot.stock
mv /data/tmppilot /data/openpilot
sudo reboot
```

`df -h /data` shows free space: the old install stays in `/data/openpilot.stock`, so keep a few GB free. If `/data/openpilot.stock` already exists, delete it or pick another name first. `./tools/lfs.sh pull` downloads the LFS files from sunnypilot's public Hugging Face bucket and needs no token. These commands mirror the installer's (`openpilot/selfdrive/ui/installer/installer.cc`) but have not been run on a comma (unverified).

### First boot

After the restart, three things can happen before the home screen:

1. If the comma's operating system (AGNOS) is not version `20.8-sunnypilot.1`, the comma downloads and flashes that version (an image of up to about 2.2 GB) and restarts. A comma already on that version skips this.
2. The build compiles on the comma, because this branch ships source, not a prebuilt image. The screen shows a spinner with a progress bar. Expect tens of minutes (unverified: no measured figure exists). If the build fails, the screen shows the compiler error; photograph it.
3. If the Chestnut's firmware is out of date, the comma flashes it and won't go onroad until that finishes.

If the terms were never accepted on this comma, sunnypilot's onboarding and terms come next. The home screen then shows "turnpilot", the version line ("2026.003.000", the build date, and "master"), and a 7-character commit.

## Choose the driving model

With nothing selected, the comma runs the small Scarab model on its own GPU and leaves the Chestnut unused: openpilot 1.0 forces its built-in model runner to the small model. Navigation works with either model.

To run the big model on the Chestnut, follow these steps with the car off:

1. Open **Settings > models > select model**, then **big models**, and pick Springbock.
2. Wait. The comma downloads Springbock, then Scarab for its own GPU, one after the other. The models screen shows **downloading** and a percentage for each, and **downloaded** when the last one finishes.
3. Don't drive until both downloads finish. The big-model runner also builds the small model and stops onroad if the small model's file is missing.

Models download only while the car is off. Use Wi-Fi: the big model file checked into this repository is 765 MB, and Springbock is likely similar (unverified). If the big model fails to load, the runner retries once and then falls back to the small model.

## Set up the Prius

Until the comma has seen a car, it clears its car-specific settings (alpha longitudinal and NNLC) and hides the alpha longitudinal switch. So the setup starts by switching the car on once and off again.

To set up the Prius, follow these steps in order:

1. With the comma and SmartDSU connected, turn the Prius on (READY) and wait for the comma's driving screen. Check that it doesn't show "Dashcam Mode" and "Car Unrecognized". The car doesn't need to move. The comma reads the car's parameters, detects the SmartDSU, and saves the Prius as the last car it saw. Use READY: ON without READY is untested.
2. Turn the car off. As the comma leaves its driving screen, TurnPilot turns on NNLC for the Prius. There is no switch to set. (Unverified on a comma: this step runs in a simulated test with sunnypilot's own settings code.) If this comma ran an earlier TurnPilot v2 build, that build may have stored NNLC as `0`; this build turns it to `1` once, at the comma's first start on this build.
3. Open **Settings > developer**, turn on **alpha longitudinal**, and confirm. openpilot restarts its driving processes to apply it. The SmartDSU needs this toggle: without it the Prius keeps stock cruise control, and TurnPilot can't slow for turns ("Turn speed control unavailable") or prompt you at a standstill. The toggle's own warning applies: alpha longitudinal may disable automatic emergency braking.
4. Leave **navigation (alpha)** on, on the same screen. It is on by default.
5. Over SSH, print the steering and lane-change settings. The comma four has on-screen switches only for the last two.

   ```
   cd /data/params/d && for k in NeuralNetworkLateralControl TurnPilotNnlcMigrated EnforceTorqueControl LateralJerkTorqueController ToyotaEnforceStockLongitudinal AutoLaneChangeTimer BlinkerPauseLateralControl AlphaLongitudinalEnabled NavigationEnabled; do echo "$k=$(cat $k 2>/dev/null)"; done
   ```

6. Compare the output with the following table and fix anything that differs.

| Setting | Want | Why |
|---|---|---|
| `NeuralNetworkLateralControl` | `1` | Neural-network steering (NNLC); sunnypilot has an NNLC model for this car. On by default in this build, and TurnPilot writes `1` in step 2. If it prints `0` or nothing, see [Check NNLC](#check-nnlc). |
| `TurnPilotNnlcMigrated` | `1` | TurnPilot sets it in step 2. From then on TurnPilot fills in NNLC only when the setting is missing, so a `0` you set later stays. |
| `EnforceTorqueControl`, `LateralJerkTorqueController` | `0` or nothing | Either one on makes the comma switch NNLC off, and TurnPilot then leaves NNLC off. |
| `ToyotaEnforceStockLongitudinal` | `0` | Off by default. On, it forces stock cruise control, and TurnPilot can't control speed. |
| `AutoLaneChangeTimer` | `0` | Nudge, the default. Off (`-1`) stops navigation lane changes, so turns that need a lane are skipped. A nudgeless or timed value lets a turn signal you give early, at 20 mph or more and before TurnPilot's prompt, start a stock lane change toward the turn by itself. |
| `BlinkerPauseLateralControl` | your choice | Off (`0`) by default. When it is on, TurnPilot keeps steering through a blinker on the side it is turning or changing lanes toward; a blinker on the other side still pauses steering. |
| `AlphaLongitudinalEnabled` | `1` | Step 3. |
| `NavigationEnabled` | `1` | Step 4. |

Leave `ToyotaStopAndGoHack` off. It goes on only after the 120 s standstill hold test in an empty lot, which is part of the calibration kit.

### Check NNLC

The comma four has no NNLC switch, so the printout in step 5 is the check. On a comma 3X, the switch is **Settings > Steering > Neural Network Lateral Control (NNLC)**.

If `NeuralNetworkLateralControl` isn't `1` after step 2, find your case:

- `EnforceTorqueControl` or `LateralJerkTorqueController` prints `1`: TurnPilot doesn't touch NNLC while either is on. Run the command below.
- `NeuralNetworkLateralControl` and `TurnPilotNnlcMigrated` both print nothing: the comma hasn't saved the car. Repeat steps 1 and 2, and check that the driving screen came up without "Car Unrecognized".
- `NeuralNetworkLateralControl=0` with `TurnPilotNnlcMigrated=1`: NNLC was turned off after TurnPilot turned it on, for example from sunnylink. TurnPilot keeps that choice. To turn NNLC back on, run the command below.
- Anything else: run the command below.

The command turns off the two settings that conflict with NNLC and turns NNLC on. It takes effect the next time the car starts. Print the settings again afterwards to check.

```
cd /data/openpilot && python3 -c "from openpilot.common.params import Params; p = Params(); p.put_bool('EnforceTorqueControl', False, block=True); p.put_bool('LateralJerkTorqueController', False, block=True); p.put_bool('NeuralNetworkLateralControl', True, block=True)"
```

Keep `block=True`: without it the command can exit before the setting is saved. (Tested on a laptop, not on a comma.)

NNLC runs when the setting is `1`, the car steers by torque (the 2016 Prius does), and sunnypilot finds an NNLC model for the car. To check the model match after the next car start, run this; it should print `TOYOTA_PRIUS`, and `MOCK` means no model matched:

```
cd /data/openpilot && python3 -c "from openpilot.common.params import Params; from openpilot.cereal import custom; import openpilot.cereal.messaging as messaging; print(messaging.log_from_bytes(Params().get('CarParamsSPPersistent'), custom.CarParamsSP).neuralNetworkLateralControl.model.name)"
```

(Tested on a laptop with a made-up value, not on a comma.)

## Pair the phone

The companion app is the Android app named **comma** on the phone's home screen. The iOS app shows trips but doesn't send routes.

To install the Android app, open this link on the phone and install the file it downloads. When Android asks, allow your browser to install apps:

```
https://github.com/kaileh57/commacompanion/releases/latest/download/commacompanion.apk
```

The app's CI builds this APK on every change and publishes each build as its own GitHub release, numbered `v0.1.N`, where N is the CI run number. The app's version is `0.1.N`, and older releases are deleted. The link above always serves the newest build. Every build is signed with the same key, so a newer build installs over the old one and keeps the pairing. A copy built on your Mac has the same signature but is numbered `0.1.1`, so the phone refuses it over a newer CI build; install it from the Mac with `adb install -r -d` instead (below), which keeps the pairing. Uninstalling the app instead loses the pairing.

To get updates automatically, track the app with [Obtainium](https://github.com/ImranR98/Obtainium). Tap **Add app**, enter `https://github.com/kaileh57/commacompanion` as the **App source URL**, keep the default settings, and tap **Add**, then **Install**. Obtainium reads the version from the release tag (`v0.1.6`) and matches it with the installed app's `0.1.6`, so the next build shows as an update. Adding the app is slow, because Obtainium downloads the whole APK (about 96 MB) to read its package name. If you added the app earlier with **Version source** set to **Version from release date**, don't add it again (Obtainium answers "App already added"). Open its entry, tap the pencil icon, set **Version source** to **Version from release tag**, and go back. The date setting keeps working, but Obtainium then can't tell which build is installed.

If Android says the app "conflicts with an existing package" when you install or update it, the phone has the first test build from 2026-12-18, which was signed with a different key. Uninstall the comma app, install the current one, and pair the comma again.

The build carries a map-only Google key from the app repository's `MAPS_TILES_KEY` secret. CI checks before every upload that Google's Places and Routes APIs refuse it, so it can only draw the map. The app is a debug build, so it runs slower than a store app would. To build the app yourself instead, follow its README (`./gradlew :android:assembleDebug`, then `adb install -r -d`, because your own build is numbered `0.1.1`, older than any published one; `-d` lets Android install it over a newer debug build and keep the pairing).

The app talks to the comma over Bluetooth Low Energy, with sunnypilot's own pairing. Don't pair the comma in Android's Bluetooth settings; only the app connects to it. To plan a route the phone needs its own internet: places come from Photon and routes from the FOSSGIS Valhalla server, both built on OpenStreetMap.

To pair the phone on the comma four, follow these steps:

1. On the comma, open **Settings > bluetooth**. Check that **bluetooth** is on (the default).
2. Tap **connect phone**. The comma shows "starting bluetooth", then a QR code, "type in app", an 8-digit code such as `1234 5678`, and "expires in 1:59". The window lasts 120 s from when the code appears. If it says "bluetooth did not start", restart the comma and try again.
3. In the app, open the car list at the top of the home screen and tap **Pair comma**. The sheet reads "Code from Connect phone on the comma". Type the code in the **8-digit code** field and tap **Pair**. The app doesn't scan the QR code, so ignore it. If pairing fails, the app shows **Try again**.
4. When Android asks, allow **Nearby devices**. Android 11 and older ask for location instead. If you refuse it, the sheet shows "Nearby devices not allowed" above **Pair**. Once Android stops asking, tapping **Pair** opens the app's Android settings, where you can allow it. Later, the app's **Bluetooth** page shows **Allow Nearby devices** while the permission is missing.
5. The app shows 6 digits and "Tap Allow on the comma if it shows these". The comma shows 6 digits and "same code on your phone?". If they match, tap **allow this phone** on the comma within 30 s. If they differ, tap **deny**.
6. The comma shows "phone connected", and the app adds it to its car list.

After pairing, the app reconnects by itself while it is open or a drive is running. The Bluetooth icon on the comma's home screen is bright while a phone is connected and dim while it waits. The comma keeps up to 8 phones.

To plan a trip, the app needs to know where the car is. While the car runs and the comma has GPS, the app uses the comma's position. With the car off, or before the comma's first fix, it uses the phone's location, so allow **Precise** location when Android asks. If the trip planner shows "Precise location off · waiting for the car" or "Location off · waiting for the car", turn on precise location or the phone's location, or start the car and wait for the comma's GPS.

A destination set in comma connect instead of the app gets its route from the app only while the app is open on the phone. Until then, the comma keeps saying "Route needed from phone".

Once the comma has saved the car (step 1 of [Set up the Prius](#set-up-the-prius)), the app's car list shows it as "Toyota Prius 2016", and its page in the app lists the car as `TOYOTA_PRIUS`. That confirms from the phone that the comma recognized the Prius. A drive where the comma shows "Car Unrecognized" doesn't change the name, and TurnPilot doesn't turn NNLC on for it. If the comma restarts after such a drive, the app shows no car name until the comma sees the Prius again. (Unverified on a phone, as is the app's side of the pairing steps above: the labels come from the app's source and its emulator runs on 2026-12-17.)

To remove a phone, do both of these:

- In the app, tap **Bluetooth** on the home screen, then **Forget comma**.
- On the comma, open **Settings > bluetooth > phones**, tap the phone (its button reads **remove**), and slide the **slide to remove** control.

On a comma 3X the same flow is under **Settings > Bluetooth > Connect phone**. The screen reads "Open the companion app and tap Pair comma", "Type 1234 5678 in the app" and "Check that both screens show the same code, then tap Allow", and shows the QR code, the code, and the time left. Type the code in the app's **Pair comma** sheet; the QR code isn't used. Then the comma asks "Is the same code on your phone?" with **Allow** and **Deny**. Remove a phone with **REMOVE** next to it.

### Optional: add your Google Maps key

The app works without a Google key: it searches places with Photon and plans routes with Valhalla. To add your own key, open **Location & Nav > Google Maps key** in the app and use **Paste key**. The row then reads **Set**, or **Key refused** or **Not a Google key** if Google rejects it, or **Not saved** if the phone couldn't store it. **Remove key** deletes it. The key stays on the phone, sealed by Android's Keystore, and never goes to the comma.

What the key does today: the app uses it for place search and Google routes only while no comma is paired. With the comma paired, the app plans on OpenStreetMap, because the car refuses Google routes while driving. The street map under a route comes from the separate map-only key built into the app, set on 2026-12-18 (not yet seen drawing on a phone). If the map stays blank, the route line, the turn banner and the car's status still show.

## Optional: add a Google Fi eSIM

TurnPilot needs no cellular data. The phone link is Bluetooth, and navigation makes no network calls. A Fi data-only eSIM keeps the comma online without your phone's hotspot, for sunnylink settings, comma connect, update checks, and log uploads. Neither Fi nor comma supports this setup, and no public report of Fi working on a comma was found. The whole section is unverified: the APN that works, the format of Fi's QR code, and whether the modem sees Fi as home or roaming are all untested.

Before you start, check these limits:

- Fi gives data-only SIMs on the Flexible and Unlimited Premium plans only, and the data counts toward your plan.
- The comma must be on prime lite or no prime. With full comma prime, including the free first month, the comma four won't add or switch profiles and hides the APN and roaming settings.
- The comma four's modem has no T-Mobile Band 71 (600 MHz), so rural coverage is weaker than a phone's, and it tops out at 10 Mbps down and 5 Mbps up.
- Fi says tethering isn't supported on data-only SIMs, so don't use the comma's hotspot as your phone's internet.

To add the eSIM on the comma four, follow these steps:

1. Connect the comma to Wi-Fi so it has internet and the right time.
2. In **Settings > network**, set **apn settings** to `h2g2`, turn on **enable roaming**, and leave **cellular metered** on. Do this before switching profiles: the modem ignores an APN change after the network has refused it.
3. On a laptop, open your Fi account and go to Plan > Connect your tablet to show the data-only eSIM QR code. Don't scan it with your phone; the phone may install it and use up the one-time code.
4. On the comma, open **Settings > network > esim > add profile**, hold the QR code in front of the driver-facing camera, name the profile `fi`, and wait for "installing profile" to finish.
5. Tap the `fi` profile to switch to it. Don't delete the comma prime profile.
6. Over SSH, run `cat /dev/shm/modem`. It should show the state `CONNECTED` and an `ip_address`. Then, away from Wi-Fi, tap **check for update** under **Settings > software** to see that the comma reaches the internet over Fi.

If the comma says "not an LPA code", decode the QR with a plain QR reader that doesn't install eSIMs. If the text has three fields, `LPA:1$HOST$CODE`, install it over SSH:

```
cd /data/openpilot && python3 -m openpilot.common.esim.esim download 'LPA:1$HOST$CODE' fi
```

If the text has more than three fields and the extra ones are empty or `0`, try the first three alone. If Fi asks for a confirmation code, this comma can't install the profile.

If `/dev/shm/modem` shows the state `SEARCHING` with registration "denied", try a blank APN, then `h2g2-t`. After each change, restart and wait about 12 minutes before judging. After the first restart and the first drive, check that the active profile is still `fi`: the comma's eSIM chip can switch back to the comma profile on its own. Keep big downloads (updates, models) on Wi-Fi. On cellular the comma uploads mostly small logs, and it checks for updates by itself only every 3 days.

On a comma 3X there is no eSIM screen. Set the APN and roaming under **Settings > Network > Advanced** (shown only for prime lite or no prime), and use the `esim` commands above over SSH.

## Check everything before the first drive

Do these in order: parked, then an empty lot, then quiet roads.

### Parked

1. Park with the brake set and turn the Prius on (READY), so the comma is on its driving screen.
2. Check what the comma reads from the blinker stalk. The comma takes the blinkers from CAN message `0x614` (`BLINKERS_STATE` in opendbc's Toyota definitions). Nobody has seen that read work on this car: the one logged Prius drive never has a blinker on. This check is its first proof. Over SSH, run this watcher and leave it running:

   ```
   cd /data/openpilot && python3 -c '
   import openpilot.cereal.messaging as messaging
   sm = messaging.SubMaster(["carState"])
   last = None
   while True:
     sm.update(1000)
     cs = sm["carState"]
     now = "left" if cs.leftBlinker else "right" if cs.rightBlinker else "off"
     if now != last:
       print(now, flush=True)
       last = now
   '
   ```

   It prints `left`, `right`, or `off` each time the reading changes. Press Ctrl+C to stop it. (Tested on a laptop with simulated messages, not on a comma.)

3. While the watcher runs, try each of these and note what it prints:
   1. Hold the left stalk halfway, then release.
   2. Latch the left stalk fully, then cancel it.
   3. Tap the left stalk once (the 3-flash lane-change signal).
   4. Repeat the first three on the right.
   5. Turn on the hazards.

   Each signal should read `left` or `right` steadily while the lamp flashes, and the hazards should read `off`.

4. If any reading is wrong, save the watcher output, note the time so the log can be found, and don't drive a route yet. What the result means:
   - `off` for every stalk position: first check that the comma shows its driving screen, because with the car off the watcher prints only `off`. If it does, the comma doesn't read `0x614` on this car. The car would still make its turns, but every turn prompt would chime as if you never signalled, you couldn't skip a turn by signalling, and turns that need a lane change would be skipped, because lane changes start from your stalk.
   - The reading flickers with the lamp, or a tap reads for less than its 3 flashes: TurnPilot and openpilot both expect a steady reading for as long as the stalk is on.
   - The hazards read `left` or `right`: a one-sided hazard reading looks like a signal, and skips turns toward the other side as "signalled away".

5. Optional: see what the phone receives. On a comma four, neither screen shows the reading. The companion app doesn't show the blinker (checked in the app's source on 2026-12-17), and the comma four draws a turn-signal icon only beside a lane-change alert. A comma 3X draws it on the driving screen once **Settings > Visuals > Display Turn Signals** is on. The comma does send the reading to the phone whenever the car is on, parked included, at most once a second, but the app uses it only for its lane-change banner, while the car asks for a lane change. To print what the comma sends, run this over SSH:

   ```
   while sleep 1; do python3 -c "import json; c = json.load(open('/data/params/d/TurnPilotNavStatus'))['car']; print('car off' if c is None else c['blinker'])"; done
   ```

   It prints `car off` while the car is off, and otherwise `Left`, `Right`, or `None` once a second. It is too slow to show a flicker or a short tap, so use the watcher for those. If the watcher reads the stalk but this stays at `None`, the car still sees your blinker, but the phone doesn't: note the time, and expect the app's lane banner to miss your signal. (Tested on a laptop with saved status documents, not on a comma.)

6. In the companion app, tap **Start Drive**, search for a place a few blocks away, check the route, and tap **Start Drive** again. The car accepts routes while parked: within 5 s the trip bar should read **On car**.
7. Optional: hear every TurnPilot chime. This stops part of openpilot, so restart the comma afterwards:

   ```
   cd /data/openpilot && python3 -m openpilot.tools.turnpilot.play_sounds
   ```

### Empty lot

With alpha longitudinal on and a route loaded, engage at low speed and check that the car starts, slows, and stops smoothly. When the car stops and holds while the model wants to move, the comma chimes "Car holding: press RES when clear". Look, then push the cruise lever up (RES). The car should pull away. If RES does nothing, drive off yourself and note the time, so the log can be found. Without a route loaded, you get stock's silent "Press Resume to Exit Standstill" banner instead.

Then take short routes on quiet roads, rights first. On the first turn, signal at the first "Signal right" chime: the chimes should stop, and the app's "Signal right: ..." notice should clear. That is the first proof from the phone that the comma reads your blinker.

### What the chimes mean

TurnPilot uses three chimes of its own, plus openpilot's repeating warning sound:

- Two rising notes: do something (signal, change lanes, press RES).
- Two falling notes: the plan changed (a turn was skipped).
- Three falling notes, longer: you take over this part of the navigation.
- openpilot's repeating warning sound: take the wheel now.

The following messages come with those sounds. The examples say "left"; the right-side versions work the same way.

| Message | Sound | What it means and what to do |
|---|---|---|
| "Signal left: Elm St" | Two rising notes | A turn, or a keep (staying left at a fork), is coming, about 100 ft of signalling plus 2 s before the car turns in. Signal left. The car turns whether or not you signal. The app shows the same words until you signal. For when it repeats and how your blinker counts, see [The turn prompt and your blinker](#the-turn-prompt-and-your-blinker). |
| "Signal left to change lanes" | Two rising notes | The route needs the lane to your left. Check the mirror and over your shoulder (the 2016 Prius has no blind-spot sensors), then move the stalk left. The car starts the change at once, at any speed, with no nudge. A stalk already on must go off and on again. It chimes at most 4 times; if the car isn't in that lane by the deadline, the turn is skipped. |
| "Car holding: press RES when clear" | Two rising notes | The car is stopped and the model wants to move. Check the road, then push the cruise lever up. It appears only with a route loaded and alpha longitudinal on. |
| "Turn skipped: REASON" | Two falling notes | The car won't take this turn and keeps driving on openpilot; the comma asks the app for a new route. The reasons are too fast, lane not reached, position uncertain, signalled away, too close at start, heading uncertain, and already passed. |
| "Take the left lane yourself" | Three falling notes | The car can't confirm that lane, so it won't change into it. Change lanes yourself, by steering or with openpilot's own lane change (above 20 mph, signal and nudge the wheel). |
| Ending in "you take the turns", or starting with "Navigation stopped" | Usually three falling notes | Navigation stopped steering turns. openpilot keeps driving the road, and you drive the turns. |
| "TAKE CONTROL" | openpilot's repeating warning | Something went wrong during a turn: "Turning too far", "Turn too tight", "Model changed mid-turn", "Navigation stopped mid-turn", or "Turn speed control lost". openpilot keeps steering; take the wheel and finish the turn. |

Some messages show without a chime. Expect "Turn timing not calibrated for this model" once per drive with a route loaded: no model has measured turn timing yet, so the car uses the provisional timing it ships with.

### The turn prompt and your blinker

The "Signal left" prompt and your blinker follow these rules. The examples say "left"; right works the same way. The rules come from the code and its simulated drives; none of them has been seen on the car yet (unverified).

- Until you signal or the car turns in, the prompt repeats every 3 s, at most 4 times per turn. It doesn't repeat while the car is stopped, for example at a red light, but it does while the car is still moving, including while it brakes for the light. The fourth chime waits until the car is within 3 s of turning in, so the last one comes close to the turn.
- A left blinker silences it, including one already on when the prompt starts. If you cancel the blinker before the car turns in, the chimes come back once it has been off for 1 s, still at most 4 in all.
- A blinker still on from the last turn counts for a next turn on the same side. Hold the stalk through two rights and the second "Signal right" stays quiet. If the wheel cancels the stalk, that prompt chimes 1 s after the blinker goes off. A right only about 10 m (30 ft) after another right can come too soon for that chime, and the comma logs that turn as unsignalled.
- For 3 s after the car finishes a turn, a blinker still on toward that turn's side doesn't count as signalling away from the next turn; if the car pulls away slower than about 7 mph, or waits, that lasts up to 4 s. The Prius stalk cancels only as the wheel comes back, which can be after the car counts the turn as done. Once that blinker goes off, the next one you give counts. A blinker still on after those 3-4 s counts as a signal: toward the next turn's side it silences that prompt, and toward the other side it can skip the turn, also while you wait right after the turn. So cancel a stalk that didn't cancel itself, for example after a keep or a shallow turn.
- A right blinker held before the car commits to the left turn makes the car skip it ("Turn skipped: signalled away"), and the comma asks the app for a new route. A right blinker you switched on further back and kept on counts too. Inside those first 3-4 s after a right, the right stalk left on from it doesn't, so to skip a left that comes right after a right, move the stalk off and then on to the right again. A left only 20 m (65 ft) or so after a right comes inside that window, so the car makes it even with the right stalk still on.
- Moving the stalk to the other side during a turn counts at once: move it from right to left during a right, and a second right close behind is skipped as signalled away.
- Hazards never count as a signal.

## Update later

To update, follow these steps on Wi-Fi with the car off:

1. Open **Settings > software** and tap **check for update**.
2. When the button reads **download update**, tap it and wait.
3. Tap **install now**, or restart the comma.

The next boot compiles again behind the spinner. Leave **target branch** at `master`. An SSH install (Path B) updates from `github.com/kaileh57/turnpilot`; a Path A install updates through the `kaileh57/openpilot` mirror. On the Fi eSIM, the comma checks for updates by itself only every 3 days, but a check you start runs at once.

## Go back to stock sunnypilot

If you installed with Path B and kept the old install, swap it back over SSH:

```
sudo rm -rf /data/safe_staging/finalized
mv /data/openpilot /data/turnpilot.off && mv /data/openpilot.stock /data/openpilot && sudo reboot
```

The first line deletes any TurnPilot update that was downloaded but not installed. Without it, the old install's first boot can install that update over itself. The old install then updates itself as before, and if it expects a different AGNOS, its first boot flashes that. (Unverified on a comma.)

For a clean install instead, open **Settings > software** and tap **uninstall sunnypilot** (this build keeps sunnypilot's label). This erases the comma's settings, Wi-Fi networks, paired phones and `/data/openpilot.stock`, as in Path A. On the setup screen, enter sunnypilot's install URL for a comma four from sunnypilot's [recommended branch installations](https://community.sunnypilot.ai/t/recommended-branch-installations/235) page. With the Chestnut, use one of sunnypilot's chestnut branches (unverified which URL form the setup screen expects for them).
