# BLE phone link spec for the companion app

This document specifies the Bluetooth LE link that sunnypilot's `bluetooth_manager` process serves on the comma, and how the TurnPilot companion app uses it. It is written for the app's Kotlin developer, who should be able to build and test a client from it without reading the Python. The TurnPilot documents that travel over the link (route, status, hello) are specified in [the phone-car contract](../../openpilot/turnpilot/nav/CONTRACT.md); this document covers the transport underneath them.

Conventions:

- Paths are relative to the repo root. `ble/` means `openpilot/sunnypilot/system/ble/`, and `ui/` means `openpilot/selfdrive/ui/sunnypilot/`. A citation such as `ble/session.py:75-95` gives file and lines.
- The BLE code arrived with sunnypilot PR-2187 (commit `88990b7f7`), and TurnPilot does not edit anything under `ble/`. TurnPilot's only change on this path is four entries in the params guard (`openpilot/sunnypilot/sunnylink/athena/params_guard.py:23-26`).
- Bytes are hex. LE and BE mean little-endian and big-endian. `||` is concatenation.
- `b64u` is URL-safe base64 with the `=` padding removed (`ble/grants.py:17-22`).
- UNVERIFIED marks a claim that could not be checked against code or a primary source. The [list of UNVERIFIED items](#unverified-items) collects them.

The test vectors and their tools live in the repo:

| File | Contents |
| --- | --- |
| `openpilot/tools/turnpilot/tests/fixtures/ble/golden_rsa.json`, `golden_ec.json` | Deterministic transcripts of the real `session.Engine`: pairing, RPCs, telemetry and resume. One uses an RSA car identity, the other an EC one. Each stores its throwaway car identity key as `inputs.car_identity_pem`. The keys belong to no device (see the README there). |
| `openpilot/tools/turnpilot/tests/fixtures/ble/primitives.json` | Vectors for each building block: lv, CPace, session keys, records and rekey, Noise KK, framing at three MTUs, and signed bytes. |
| `openpilot/tools/turnpilot/ble_golden.py` | Regenerates the three JSON files by injecting fixed randomness into the real engine. |
| `openpilot/tools/turnpilot/tests/test_ble_golden.py` | Checks that regeneration is byte-identical, that the stored phone frames still pair and resume on the real engine, and runs an independent client written from this document against both. |

## Turn on Bluetooth and pair on the comma

### When the radio is on

The manager starts `bluetooth_manager` only when `BluetoothAllowed` is true and one of these holds (`openpilot/system/manager/process_config.py:100-105, 197`):

- `SunnylinkLocalBleGrants` is non-empty, so at least one phone is paired.
- A `SunnylinkLocalConnectPhoneRequest` is pending.
- The `SunnylinkLocalConnectPhoneWindow` state is not `closed`.

The gate has no onroad or offroad term, so a paired phone stays connected while driving. Inside the process, the radio is wanted when Bluetooth is allowed and either a pairing window is open or at least one phone is paired (`ble/bluetooth_manager.py:460-462`). The daemon then writes `BluetoothEnabled`, which AGNOS uses to attach the adapter (`ble/bluetooth_manager.py:112-116`). If no adapter becomes ready, the daemon writes the param again after 10 s, then after 20, 40 and 60 s, and every 60 s after that (`ble/bluetooth_manager.py:60-61, 463-472`).

| Param | Type and flags (`openpilot/common/params_keys.h`) | Default | Writer |
| --- | --- | --- | --- |
| `BluetoothAllowed` | BOOL, PERSISTENT, BACKUP (`:158`) | `"1"` | The Bluetooth toggle in settings |
| `BluetoothEnabled` | BOOL, PERSISTENT (`:159`) | `"0"` | The daemon only |
| `SunnylinkLocalConnectPhoneRequest` | JSON, CLEAR_ON_MANAGER_START, DONT_LOG (`:236`) | none | The UI writes `{"seq", "action", "phone"?}` |
| `SunnylinkLocalConnectPhoneWindow` | JSON, CLEAR_ON_MANAGER_START, DONT_LOG (`:237`) | none | The daemon |
| `SunnylinkLocalBleGrants` | JSON, PERSISTENT, DONT_LOG (`:238`) | none | The daemon: the list of paired phones |
| `SunnylinkLocalBleKey` | BYTES, PERSISTENT, DONT_LOG (`:239`) | none | The daemon: the car's X25519 static private key, made on first use (`ble/grants.py:34-39`) |
| `SunnylinkLocalBluetoothStatus` | JSON, CLEAR_ON_MANAGER_START, DONT_LOG (`:240`) | none | The daemon, see [Bluetooth status param](#bluetooth-status-param) |

The request actions are `open`, `cancel`, `allow`, `deny` and `remove` (`ble/connect_phone.py:23-24`), handled at `ble/bluetooth_manager.py:429-448`. Only the comma's UI writes them. BLE `params.set` refuses every `SunnylinkLocal*` key ([Rules for params.set](#rules-for-paramsset)).

### Pairing UI on the comma four (mici)

The owner's comma is most likely a comma four. The app does not need to know which device it talks to: both UIs drive the same daemon and the same wire protocol.

1. In settings, tap **bluetooth** (`ui/mici/layouts/settings.py:55-58`).
2. The panel has a **bluetooth** toggle bound to `BluetoothAllowed`, a **connect phone** button that shows the comma's name, and a **phones** page (`ui/mici/layouts/bluetooth.py:35-46`). On the phones page, each phone has **remove**, confirmed with **slide to remove** (`ui/mici/layouts/bluetooth.py:79-85`).
3. **connect phone** opens a page titled "type in app" with the QR code, the 8-digit code and "expires in m:ss" (`ui/mici/layouts/connect_phone.py:155-168`). The title was sunnypilot's "scan or type"; TurnPilot changed it because the companion app has no QR scanner (NAV_PLAN U29). If the radio does not start, it reads "bluetooth did not start" (`:127`).
4. When a phone proves the code, a page shows the 6-digit check code, "same code on your phone?", **allow this phone** and **deny** (`ui/mici/layouts/connect_phone.py:202-210`).
5. Close reasons map to short messages at `ui/mici/layouts/connect_phone.py:29-41`.

### Pairing UI on the comma 3 and 3X (tici)

1. In settings, open the **Bluetooth** panel (`ui/layouts/settings/settings.py:117`).
2. The panel has a **Bluetooth** toggle bound to `BluetoothAllowed`, a **Connect phone** button that is enabled only while the toggle is on, and one row per paired phone with **REMOVE** (`ui/layouts/settings/bluetooth.py:40-55, 74-76`).
3. **Connect phone** shows three numbered instructions, the QR code, the code as `1234 5678` and "Time left m:ss" (`ui/layouts/settings/connect_phone.py:178-184, 202-203`). The instructions read "Open the companion app and tap Pair comma", "Type 1234 5678 in the app" ("Type the code in the app" before the window opens) and "Check that both screens show the same code, then tap Allow" (NAV_PLAN U28). If the window is still not open after 15 s, the screen cancels it and shows "Bluetooth did not start" (`:24, 97-99`).
4. When a phone proves the code, a dialog reads "Code 883 593" and "Is the same code on your phone?" with **Allow** and **Deny** (`ui/layouts/settings/connect_phone.py:101-113`).
5. Close reasons map to messages at `ui/layouts/settings/connect_phone.py:26-36`: `granted`, `denied`, `no_answer`, `phone_left`, `wrong_codes`, `limit`, `timeout`, `bluetooth_off` and `no_key`.

The companion app pairs by the typed code only: the owner types the 8 digits into the app's **Pair comma** sheet. Both screens still draw the QR code, which carries the code plus the car's key hash and the window nonce, for an app that adds a scanner (see [Inputs from the QR code or a typed code](#inputs-from-the-qr-code-or-a-typed-code)).

Both UIs show a Bluetooth icon: hidden when the radio is off, dim while waiting, and bright when at least one phone has a session (`ble/connect_phone.py:105-109`, `ui/mici/layouts/home.py:37-39`, `ui/layouts/sidebar.py:75-79`).

The comma's display name is `comma ` plus the first 4 characters of the dongle ID, or of the serial when the dongle ID is `UnregisteredDevice` (`ble/connect_phone.py:69-73`). The source comment says the app builds the same name from DEVICE_KEYS, so the companion app should build it from `DEVICE_KEYS.id` the same way.

### The pairing window

- The window lasts 120 s, counted from when the radio is ready, not from the tap (`ble/connect_phone.py:21, 155-163`).
- The code is a random integer from 1 to 99,999,998, shown as 8 digits with leading zeros. The codes 11111111 through 88888888 with all digits equal, 12345678 and 87654321 are never drawn (`ble/connect_phone.py:29, 38-41`).
- The window nonce is 8 random bytes (`ble/connect_phone.py:136`).
- The QR text is `SLC1:` followed by `b64u(code as 4 bytes BE || SHA-256(car identity SPKI DER) || nonce)`. The payload is 44 bytes, so the text is 64 characters (`ble/connect_phone.py:60-62`).
- Once a phone proves the code, the window is held and its 120 s timer stops. The Allow prompt runs its own 30 s timer (`ble/connect_phone.py:151-157`, `ble/session.py:248-249`).
- Opening a new window replaces the old code and nonce (`ble/connect_phone.py:129-146`).

Golden example (`golden_rsa.json`, code 31415926): `SLC1:Ad9edskJkAMx58svoko3t-88jg3fzHZlVzsHBBBjih0uTR8FbWLP_n6uVgY`.

## GATT surface

| Item | Value | Source |
| --- | --- | --- |
| Primary service | `6530b12c-c8cc-4b5c-a767-5b842c630dfa` | `ble/bluetooth_manager.py:34` |
| RX characteristic (phone writes) | `a8b19254-6b8c-4074-8846-40b50f7f9583`, flags `write` and `write-without-response` | `:35, 47` |
| TX characteristic (car notifies) | `936a1543-21ef-40a0-9318-201db2f992f7`, flag `notify` only. The app enables it through the 0x2902 descriptor, which BlueZ serves for a notify characteristic (UNVERIFIED on AGNOS). | `:36, 48` |
| Advertisement | Type `peripheral`, `ServiceUUIDs` set to the service UUID. No local name and no TX power. | `:50-51` |
| GAP name (alias) | `comma` on every device. The source comment says the kernel puts it in the default scan response. | `:53-55` |
| Security flags | None. The source comment says an encrypt, secure or authorize flag would start OS pairing. | `:44` |
| Bonding | The adapter is set `Pairable=False`, and every device BlueZ lists as `Paired` is removed at setup. | `:296-303` |
| Discoverable | `DiscoverableTimeout=0`, `Discoverable=True` | `:305-306` |
| Indications | Not used. TX supports notify only. | `:48` |

The client depends on these behaviors:

- **Notifications go to every subscribed phone.** BlueZ sends a TX value change to each device that enabled notifications, never to one device (`ble/bluetooth_manager.py:118-121`). With two phones connected, each receives the other's frames. Filter every incoming frame by the link ID in bytes 1-2 and drop frames for other IDs.
- **The car never sends first.** Nothing is notified on a connection until the phone's first write creates the link (`ble/session.py:75-87`). Enable notifications before the first write, or the first reply is lost.
- **The car reads the MTU from each write.** BlueZ passes the ATT MTU in the `WriteValue` options, and the engine frames its replies with the MTU of the latest write (`ble/bluetooth_manager.py:354`, `ble/session.py:79, 342-343`). Finish the MTU exchange before the first write.
- **Oversized or offset writes disconnect.** A write with a non-zero offset, or longer than `mtu - 3`, makes the daemon disconnect the phone. BlueZ has already acknowledged the write at the ATT layer, so a disconnect is the only refusal (`ble/bluetooth_manager.py:356-360`). A long (prepared) write arrives joined at offset 0 and fails the length check.
- **A silent connection is reaped.** If devices are connected but the engine holds no link for 15 s, the daemon disconnects them (`ble/bluetooth_manager.py:261-270`). A link exists from the phone's first write.
- **The daemon ticks at 1 Hz.** Timers, hotspot answers and most telemetry pushes run on that tick (`ble/bluetooth_manager.py:57, 425-482`). Replies to handshake messages and to RPCs go out at once from the write handler.

The MTU is whatever the phone and BlueZ negotiate. The research pass found that BlueZ's sample `main.conf` documents `ExchangeMTU` with a default of 517 ([BlueZ main.conf](https://kernel.googlesource.com/pub/scm/bluetooth/bluez/+/master/src/main.conf)); that page was not re-checked for this document. Whether AGNOS overrides the value is UNVERIFIED.

## Framing

Every GATT value, in both directions, is one frame:

```
frame = flags(1) || link_id(2, BE) || chunk
flags = 0x01 (MORE) on every frame of a message except the last, else 0x00
```

Rules (`ble/link.py:32-61`):

- `max_frame = min(mtu - 3, 512)`, and `chunk` is at most `max_frame - 3` bytes. Bluetooth caps an attribute value at 512 bytes whatever the MTU (`ble/link.py:19`).
- The link ID is a value from 1 to 65535 that the phone picks. The car binds it to the connection on the first frame. It drops a connection whose first frame uses ID 0 or an ID that another live connection holds (`ble/session.py:80-87`). Pick a fresh random non-zero ID for each connection, and retry with another one if the first write is silently disconnected.
- A message is the concatenation of its chunks. Empty messages are not allowed.
- The car's reassembler rejects a frame of 3 bytes or fewer, any flag bit other than MORE, and a different link ID. Each of these clears its buffer and drops the link.
- Reassembly caps on the car: 1,024 bytes before the session exists, 65,536 bytes once it does (`ble/link.py:20-21`, `ble/session.py:247, 309`). A message over the cap drops the link.
- The car applies no cap to what it sends (`ble/session.py:342-343`). A `params.get` of several large keys can produce a message over 65,536 bytes, so size the phone's receive buffer for the largest reply it asks for, or ask for large keys one per call.

Frame counts for a 600-byte message (`primitives.json`, `framing`):

| MTU | Frames | Frame sizes |
| --- | --- | --- |
| 23 | 36 | 35 frames of 20 bytes, then one of 8 |
| 247 | 3 | 244, 244, 121 |
| 517 | 2 | 512, 94 |

There are no acknowledgments, sequence numbers or retransmissions above GATT. A frame lost inside a connection desynchronizes the record counters for good (see [Records](#records)). Treat any decode failure as fatal: disconnect, then reconnect and resume.

## Messages, phases and errors

A reassembled message starts with a type byte. Plain messages carry their body in the clear. After the handshake, every message is a record: `0x20 || ChaCha20-Poly1305(ciphertext || tag)`, and the decrypted inner plaintext is `record_type || body`.

### Plain messages

| Type | Name | Direction | Body | Body size |
| --- | --- | --- | --- | --- |
| `0x01` | CONNECT_START | phone to car | `01` (protocol version) | 1 |
| `0x02` | CONNECT_WINDOW | car to phone | `01` (PROTO) `01` (PAKE suite) `nonce(8)` `attempt(16)` | 26 |
| `0x03` | PAKE_A | phone to car | `ya` | 32 |
| `0x04` | PAKE_B | car to phone | `yb` | 32 |
| `0x05` | CONFIRM_A | phone to car | `ta` | 64 |
| `0x06` | CONFIRM_B | car to phone | `tb` | 64 |
| `0x10` | RESUME_1 | phone to car | Noise KK message 1: `e(32)` and the AEAD of `01` (17) | 49 |
| `0x11` | RESUME_2 | car to phone | Noise KK message 2: `e(32)` and the AEAD of `01` (17) | 49 |
| `0x7F` | ERROR | car to phone | `code(1)` | 1 |

Source: `ble/session.py:17-25`.

### Record types

| Type | Name | Direction | Body |
| --- | --- | --- | --- |
| `0x30` | DECISION | car to phone | `01` ALLOW, `02` DENY, `03` NO_ANSWER |
| `0x31` | DEVICE_KEYS | car to phone | Compact JSON, see [DEVICE_KEYS](#device_keys-car-to-phone) |
| `0x32` | PHONE_KEYS | phone to car | JSON, see [PHONE_KEYS](#phone_keys-phone-to-car) |
| `0x33` | GRANT_RESULT | car to phone | `01` GRANT_ADDED, `02` GRANT_REFUSED (`03` reserved) |
| `0x40` | RPC | both | JSON-RPC request or reply, see [RPC](#rpc) |
| `0x50` | STREAM | both | TCP tunnel to the comma's port 22, see [Streams](#streams) |
| `0x60` | TELEMETRY | car to phone | `{"t","ts","d"}` JSON, see [Telemetry](#telemetry) |

Source: `ble/session.py:20-23`.

### Error codes

| Code | Name | When | Car then |
| --- | --- | --- | --- |
| 1 | NO_WINDOW | CONNECT_START with no open window | Disconnects |
| 2 | BUSY | Another link is mid-ceremony | Disconnects |
| 3 | VERSION | CONNECT_START body not `01`, or a RESUME_1 payload not `01` | Disconnects |
| 4 | WRONG_CODE | The CONFIRM_A tag does not verify | Disconnects |
| 5 | WINDOW_CLOSED | The 5th wrong code against the same window nonce; the window closes with reason `wrong_codes` | Disconnects |
| 6 | TIMEOUT | A pre-auth phase idled 10 s, or 60 s passed since the first write | Disconnects |
| 8 | UNKNOWN_PHONE | RESUME_1 matched no grant | Stays connected, see below |

Source: `ble/session.py:21, 101-123, 208-259, 293-315, 352-353`. Code 7 is unused.

After ERROR 8 the car replaces the link with a fresh one in phase `new` that has no reassembler (`ble/session.py:312-315`). The next frame on that connection binds its link ID again, so the phone may send another RESUME_1 or a CONNECT_START, with the same ID or a new one. The 10 s idle timer restarts at the ERROR, and the 60 s total keeps counting from the connection's first write.

Most failures send no ERROR. The car disconnects without a word on a malformed frame, a reused or zero link ID, an over-cap message, a message type that does not fit the phase, a PAKE_A that is not 32 bytes or is a low-order point, a CONFIRM_A that is not 64 bytes, a record that fails authentication, any record sent while the car waits for the owner's Allow, an invalid PHONE_KEYS, and a RESUME_1 that is not 49 bytes (`ble/session.py:75-95, 178-206, 225-240, 261-270, 295-296`). The phone sees only a GATT disconnect.

### Phases on the car

| Phase | Entered when | Leaves on | Timer |
| --- | --- | --- | --- |
| `new` | The first write on a connection | CONNECT_START or RESUME_1 | 10 s idle or 60 s since the first write: ERROR 6 |
| `start` | CONNECT_WINDOW sent | PAKE_A | Same as `new` |
| `confirm` | PAKE_B sent | CONFIRM_A | Same as `new` |
| `decide` | CONFIRM_B sent; the window is held | The owner taps Allow or Deny | 30 s: DECISION `03`, then disconnect |
| `keys` | DEVICE_KEYS sent | PHONE_KEYS | 30 s: disconnect |
| `resumed` | RESUME_2 sent | The first valid record | Same as `new` |
| `session` | GRANT_ADDED sent, or the first valid record after RESUME_2 | Disconnect | None |

Source: `ble/session.py:27-32, 101-123`. While a link is in `start`, `confirm`, `decide` or `keys`, closing or replacing the window drops it (`ble/session.py:107-108`). A drop in `decide` or `keys` closes the window with reason `phone_left` (`ble/session.py:369-371`).

`SunnylinkLocalBluetoothStatus.connected` counts only links in `session` (`ble/session.py:147-148`). After a resume, send a record within 10 s; until then the car neither counts the phone nor keeps the link.

## Pairing ceremony

The phone is the CPace initiator (party A) and the Noise initiator. Every step below is pinned by `golden_rsa.json`, which uses code 31415926, link ID `0x1234` and MTU 247.

```
phone                                   car
  | CONNECT_START 01                     |
  |------------------------------------->|  phase new -> start
  |              CONNECT_WINDOW 01 01 nonce attempt
  |<-------------------------------------|
  | PAKE_A ya                            |
  |------------------------------------->|  phase confirm
  |                          PAKE_B yb   |
  |<-------------------------------------|
  | CONFIRM_A ta                         |
  |------------------------------------->|  phase decide, window held
  |                        CONFIRM_B tb  |
  |<-------------------------------------|
  |  both screens show the 6-digit check; the owner taps Allow on the comma
  |              [DECISION 01]           |
  |<-------------------------------------|  phase keys
  |              [DEVICE_KEYS {...}]     |
  |<-------------------------------------|
  | [PHONE_KEYS {...}]                   |
  |------------------------------------->|  grant saved, phase session
  |              [GRANT_RESULT 01]       |
  |<-------------------------------------|
  | [RPC ...] on the same connection     |
```

Square brackets mark records.

### Inputs from the QR code or a typed code

- The PRS (the CPace password) is the code as exactly 8 ASCII digits with leading zeros, for example `00012345` (`ble/connect_phone.py:165-169`). Strip the space from a typed `1234 5678`. A wrong PRS costs one of the window's 5 tries.
- To read a QR code, check that the text starts with `SLC1:` (`1` is the PAKE suite, `ble/link.py:16`), then b64u-decode the rest. Refuse any other prefix, or a payload that is not 44 bytes. `payload[0:4]` is the code as a big-endian integer, `payload[4:36]` is the car's key hash and `payload[36:44]` is the window nonce (`ble/connect_phone.py:60-62`).
- With a QR scan, check that CONNECT_WINDOW's nonce (`window_body[2:10]`) equals the QR nonce. The car puts the window's own nonce there (`ble/session.py:216-220`). If it differs, the phone reached another comma or a stale window: disconnect before sending PAKE_A, which costs that comma nothing. After DEVICE_KEYS, also check the key hash (see [DEVICE_KEYS](#device_keys-car-to-phone)).
- The companion app uses this path: the owner types the code into its **Pair comma** sheet. A typed code carries no nonce or key hash. With two commas showing windows nearby, a typed-code phone can reach the wrong one and burn one of its 5 tries. A BLE scan cannot tell commas apart, because every comma advertises the same UUID and name.

### CPace (draft-irtf-cfrg-cpace-21, CPACE-X25519-SHA512)

Constants (`ble/cpace.py:15-19`): `DSI = "CPace255"`, `CI = "sunnylink-ble-connect-v1"`, `p = 2^255 - 19`, `A = 486662`.

`lv(x)` is x's length as unsigned LEB128, followed by x (`ble/cpace.py:29-37`). Vectors: length 0 is `00`, 1 is `01`, 127 is `7f`, 128 is `8001`, 300 is `ac02`.

```
start_body  = 01                                   # CONNECT_START body (ad_a)
window_body = CONNECT_WINDOW body, 26 bytes        # (ad_b)
sid         = window_body[2:26] = nonce(8) || attempt(16)

# generator (cpace.py:71-75)
zpad    = max(0, 128 - len(lv(prs)) - len(lv(DSI)) - 1)    # 109 for an 8-digit PRS
gen_str = lv(DSI) || lv(prs) || lv(zpad zero bytes) || lv(CI) || lv(sid)
u       = int_LE(SHA-512(gen_str)[0:32]) & (2^255 - 1), then mod p
g       = elligator2(u), encoded as 32 bytes LE

# shares
scalar_a = 32 random bytes                         # X25519 clamps it
ya       = X25519(scalar_a, g)                     # send in PAKE_A
K        = X25519(scalar_a, yb)                    # all-zero K: abort
isk      = SHA-512(lv("CPace255_ISK") || lv(sid) || lv(K)
                   || lv(ya) || lv(start_body) || lv(yb) || lv(window_body))   # 64 bytes

# confirmation tags (cpace.py:88-90, 107-113)
mac_key  = SHA-512("CPaceMac" || sid || isk)      # plain concatenation, no lv
ta       = HMAC-SHA512(mac_key, lv(ya) || lv(start_body))     # send in CONFIRM_A
expect tb == HMAC-SHA512(mac_key, lv(yb) || lv(window_body))  # compare in constant time
```

Elligator2 for curve25519 with Z = 2 is the simple map of [RFC 9380 section 6.7.1](https://www.rfc-editor.org/rfc/rfc9380#section-6.7.1). The car runs the straight-line form from RFC 9380 appendix G.2.1 (`ble/cpace.py:46-68`), and the independent client in `test_ble_golden.py` uses the simple form below; both give the same x on the vectors.

```
tv1 = 2 * u^2 mod p
if tv1 == p - 1: tv1 = 0                 # the RFC's inv0 case
x1  = -A * inverse(1 + tv1) mod p
gx1 = x1^3 + A * x1^2 + x1 mod p
x   = x1 if gx1^((p-1)/2) mod p is 0 or 1, else (-x1 - A) mod p
```

Only x is needed, because X25519 works on x alone.

Golden values (code 31415926):

| Value | Hex |
| --- | --- |
| `window_body` | `01016d62cffe7eae56064a2547daaa7df6cc6db843ad3905b52c` |
| `g` | `09857f7cc0193629f0a4f3acc4f93590f3fd116846154aad476b77685edec355` |
| `ya` | `7ea3608215e95d000bbe8a70e82ee389c9f673ad0ebde0c926734bdb46245d66` |
| `yb` | `6a3eb5662d1a2ea11e467e33d9b863722d4eb7ff6e3e0507e93f9ae6afd29114` |

### Transcript hash, session keys and the check code

```
th  = SHA-256(start_body || window_body || ya || yb || ta || tb)     # 219 bytes in, link.py:100-104
okm = HKDF-SHA256(ikm = isk, salt = sid, info = "sunnylink-ble-connect-v1 keys", L = 68)
p2c = okm[0:32]          # phone-to-car record key
c2p = okm[32:64]         # car-to-phone record key
check = uint32_BE(okm[64:68]) mod 1,000,000, as 6 digits with leading zeros
```

Source: `ble/link.py:107-110`. The car shows the check as `883 593` (`ble/session.py:141-145`), and the phone should show the same grouping. The golden check is `883593`.

After CONFIRM_B the phone opens records with send key `p2c` and receive key `c2p`. Counters start at 0 in both directions and run on into the session; they do not reset at GRANT_RESULT.

Send nothing while the owner decides. Any record in phase `decide` drops the link (`ble/session.py:178-196`). Wait up to 30 s for DECISION; at 30 s the car sends `03` and disconnects.

### DEVICE_KEYS (car to phone)

After DECISION `01`, the car sends compact JSON (`ble/session.py:160-171`):

```json
{"v":1,"spki":"<b64u DER SubjectPublicKeyInfo>","alg":"RS256","static":"<b64u 32-byte X25519 public key>",
 "id":{"dongle_id":"0123456789abcdef","serial":"1a2b3c4d"},"sig":"<b64u signature>"}
```

- `alg` is `RS256` (RSASSA-PKCS1-v1_5 with SHA-256) or `ES256` (ECDSA P-256 with SHA-256, DER signature) (`ble/link.py:119-124`).
- The car signs with its device key. `BaseApi.get_key_pair` tries `/persist/comma/id_rsa` before `id_ecdsa` (`openpilot/common/api/base.py:10-11, 68-73`), so a comma that has `id_rsa` sends `RS256`.
- The `id` values are null when the car lacks the param.

The phone checks, in this order:

1. `v` is 1, `alg` is `RS256` or `ES256`, and `static` decodes to 32 bytes.
2. After a QR scan, `SHA-256(spki DER)` equals the QR key hash.
3. `sig` verifies over `signed_bytes("D", th, spki, static)`.

```
signed_bytes(role, th, spki, static) =
    "sunnylink-ble-keys-v1" || 00 || role ("D" = 0x44 for the car, "P" = 0x50 for the phone)
    || th(32) || SHA-256(spki DER)(32) || static(32)                  # 119 bytes, link.py:113-116
```

Keep the car's `static`, `spki`, `alg`, `dongle_id` and `serial`. The phone needs `static` to resume. In the golden run, DEVICE_KEYS is a 905-byte record carried in 4 frames at MTU 247.

### PHONE_KEYS (phone to car)

```json
{"v":1,"spki":"<b64u P-256 SPKI DER, 91 bytes>","alg":"ES256","static":"<b64u phone X25519 public key>",
 "id":{"name":"Pixel 9 Pro"},"sig":"<b64u DER ECDSA over signed_bytes(\"P\", th, phone spki, phone static)>"}
```

The car's checks (`ble/session.py:261-278`):

- `v` must be 1 and `alg` must be `ES256`. The car accepts no other phone algorithm.
- `static` must decode to 32 bytes.
- `id.name` must be a string of at most 80 UTF-8 bytes. The car collapses whitespace runs to single spaces and stores `phone` for an empty name.
- The signature must verify.
- A body that is not a JSON object, or that lacks a field, drops the link.
- When 8 phones are paired and this SPKI is not one of them, the car sends GRANT_RESULT `02`, closes the window with reason `limit`, and disconnects.

Send PHONE_KEYS within 30 s of DEVICE_KEYS.

The phone's P-256 SPKI is its grant ID on the car. Pairing again with the same SPKI replaces that grant and keeps its `added` time (`ble/session.py:280-291`). A fresh key pair for each pairing adds a new grant each time and uses up the limit of 8, so keep one P-256 key per install.

### GRANT_RESULT and what the car stores

On success the car saves `{"spki", "static", "name", "added", "last_seen"}` (Unix seconds) in `SunnylinkLocalBleGrants`. It drops any other live link with the same SPKI, closes the window with reason `granted`, and sends GRANT_RESULT `01` (`ble/session.py:280-291`). The connection is then in `session`, and the phone can send RPCs on it.

## Records

```
nonce(n) = 00 00 00 00 || uint64_LE(n)                         # 12 bytes, link.py:64-65
aad      = 20 || link_id(2, BE)                                # link.py:75
record   = 20 || ChaCha20-Poly1305_seal(key, nonce(n), inner = type || body, aad)    # RFC 8439 AEAD
```

- Each direction keeps its own counter `n`, starting at 0 and incremented after each record.
- Before sealing or opening record `n`, when `n > 0` and `n mod 65536 == 0`, replace the key with `rekey(key)`. Counters do not reset at a rekey (`ble/link.py:80-97`).
- `rekey(key)` is the first 32 bytes of `ChaCha20-Poly1305_seal(key, nonce(2^64 - 1), 32 zero bytes, empty aad)` (`ble/link.py:68-69`).
- A record needs at least 18 bytes: the 0x20 type, an inner type byte and a 16-byte tag (`ble/link.py:88`).
- The car's largest incoming message is 65,536 bytes, so a record body sent to the car is at most 65,518 bytes (65,536 minus the 0x20 byte, the inner type byte and the tag). `test_ble_golden.py` checks that the car accepts an RPC body of 65,518 bytes and disconnects on 65,519.

Vectors: `primitives.json`, `records`, has 3 sealed records and a rekeyed one at `n = 65536`.

## Resume with Noise KK

After pairing, every later connection resumes with `Noise_KK_25519_ChaChaPoly_SHA256` ([Noise revision 34](https://noiseprotocol.org/noise.html)). The phone is the initiator. The prologue is `sunnylink-ble-v1` (`ble/noise.py:15-16`). The protocol name is exactly 32 bytes, so `h` and `ck` start as the name itself.

```
HKDF2(ck, ikm): temp = HMAC-SHA256(ck, ikm); o1 = HMAC-SHA256(temp, 01); o2 = HMAC-SHA256(temp, o1 || 02)

h = ck = "Noise_KK_25519_ChaChaPoly_SHA256"
h = SHA-256(h || "sunnylink-ble-v1")
h = SHA-256(h || phone_static_pub)              # initiator's static first
h = SHA-256(h || car_static_pub)                # from DEVICE_KEYS.static

# RESUME_1 = 10 || e_pub || c1                  # 50 bytes
e_pub = X25519(e, 9);   h = SHA-256(h || e_pub)
ck, k = HKDF2(ck, X25519(e, car_static_pub))            # es
ck, k = HKDF2(ck, X25519(phone_static, car_static_pub)) # ss
c1 = ChaCha20-Poly1305_seal(k, nonce(0), 01, aad = h);  h = SHA-256(h || c1)

# RESUME_2 = 11 || re || c2
h = SHA-256(h || re)
ck, k = HKDF2(ck, X25519(e, re))                        # ee
ck, k = HKDF2(ck, X25519(phone_static, re))             # se
payload = ChaCha20-Poly1305_open(k, nonce(0), c2, aad = h)    # must be 01 (RESUMED)
h = SHA-256(h || c2)

k1, k2 = HKDF2(ck, empty)
phone send key = k1, phone receive key = k2
```

Source: `ble/noise.py:23-123`, `ble/session.py:293-315`. The record nonce format is the same as Noise's. The car tries each grant's phone static key until one decrypts RESUME_1. A RESUME_1 payload other than `01` gets ERROR 3.

After RESUME_2:

- Open records with the split keys, counters at 0. The car's reassembly cap is 65,536.
- The phase stays `resumed`, which is still pre-auth, until the first valid record. Send one at once: the TurnPilot hello ([TurnPilot session](#turnpilot-session)) works. On that record the car moves to `session`, updates `last_seen`, and drops any other link with the same grant (`ble/session.py:185-189`).
- On ERROR 8 the link stays up and resets (see [Error codes](#error-codes)).

ERROR 8 means this comma holds no grant for the phone's static key. The phone was removed on the comma, the comma's `SunnylinkLocalBleKey` changed, or the phone reached a different comma. Every comma advertises the same UUID and name, so the third case is real when the phone finds the comma by BLE scan. Do not delete the local grant on one ERROR 8 from a device found by BLE scan.

A `resumed` link that idles 10 s gets a plain ERROR `7F 06` and a disconnect, even though records are already set up on both sides (`ble/session.py:109-110`). Check the first byte of each message: `0x7F` is a plain ERROR, `0x20` is a record.

Golden values (`golden_rsa.json`, link ID `0x4321`):

- RESUME_1 frame: `004321 10 23075cba87172e3e0c0f9f0c62405d9be2d9b860a7470f371e64f3d20552246049d62cab8b66201081c53042b9d323bac6`
- Phone send key: `b9439a9a40b7980a83d4f8a7d35454368c4ef7e458a997b9be9db55d5366abfc`
- Phone receive key: `024da3b53b35e510b6943c112f75f94b6f1345127f532db70e39ffdd1ddcecb1`

## RPC

RPC records (type `0x40`) carry JSON-RPC 2.0 in UTF-8 (`ble/rpc.py:68-81, 257-260`).

- Request: `{"jsonrpc":"2.0","id":<int>,"method":"<name>","params":{...}}`. The car does not check `jsonrpc`. A missing or null `params` reads as `{}`.
- If `id` is not an integer, `method` is not a string, or `params` is not an object, the reply is error `-32600` "invalid request" with `id: null`. The link stays up.
- Reply: `{"jsonrpc":"2.0","id":<id>,"result":...}` or `{"jsonrpc":"2.0","id":<id>,"error":{"code":<int>,"message":"..."}}`.
- Error codes: `-32601` unknown method, `-32600` invalid request, `-32001` refused (every rule failure below).
- IDs are per connection. Replies to fast methods come back in request order. `hotspot.start` can answer later, on the 1 Hz tick, so match replies by `id`.
- The car writes its JSON with ASCII escapes for non-ASCII characters (`ble/session.py:375-376`).
- A record body that is not valid JSON gets `-32600`. A record of an unknown type drops the link (`ble/session.py:192-196`).

### Methods

| Method | Params | Result | Notes |
| --- | --- | --- | --- |
| `status.get` | none | `version`, `agnos`, `dongle_id`, `device_type`, `onroad`, `engaged`, `network{wifi_ssid, hotspot}`, `phones`, `capabilities` (`["ssh","telemetry"]`), and when known `free_space_percent`, `thermal_status`, `max_temp_c`, `battery_voltage` | `ble/rpc.py:185-197`. `device_type` is the devicetree model after `comma ` (`openpilot/common/hardware/comma/hardware.py:52-56`), for example `mici` on a comma four. The string a comma 3X reports is UNVERIFIED. |
| `params.get` | `{"keys":[...]}`, a list of at most 32 strings | `{"values":{key: value}}` | `ble/rpc.py:213-224`, see [Rules for params.get](#rules-for-paramsget) |
| `params.set` | `{"values":{key: value}}` | `{"ok":[keys]}`, in the order sent | `ble/rpc.py:226-239`, see [Rules for params.set](#rules-for-paramsset) |
| `params.metadata` | none | `{"params_metadata": base64(gzip(JSON schema))}` | `ble/rpc.py:241-254`. The reply is about 12 KB (11,800 bytes on this tree's desktop build). |
| `hotspot.start` | none | `{"ssid","password"}` | Answers at once if tethering is already on; otherwise waits up to 30 s, then `-32001` "hotspot did not start" (`ble/rpc.py:83-94, 105-111`) |
| `hotspot.stop` | none | `{}` | `ble/rpc.py:112-114` |
| `hotspot.credentials` | none | `{"ssid","password"}` | `-32001` "hotspot is off" (`ble/rpc.py:115-119`) |
| `phones.list` | none | `[{"name","added","last_seen","this"}]` | `this` marks the caller (`ble/rpc.py:120-122`) |
| `phones.forgetSelf` | none | `{}` | The car then deletes this grant and disconnects (`ble/rpc.py:123-124`, `ble/session.py:324-333`) |
| `telemetry.subscribe` | `{"topics":{"trip":{"hz":1},"driving":{"hz":1}}}` | `{"subscribed":{topic: hz},"available":["trip","driving"]}` | `topics` must be an object, or the reply is `-32001` "topics must be an object" (`ble/rpc.py:125-132`) |
| `telemetry.unsubscribe` | `{"topics":[names]}`; none or `[]` means all | `{"ok":true}` | `ble/rpc.py:133-140`, `ble/telemetry.py:88-99` |

### Rules for params.get

- `keys` must be a list of at most 32 strings, or the reply is `-32001` "keys must be a list of at most 32 names".
- An unknown key returns `null`.
- A known key that is unset returns its default from `params_keys.h`. With no default, it returns the type's empty value: JSON `{}`, BOOL `false`, INT `0`, FLOAT `0.0`, STRING `""` (`ble/rpc.py:21, 217-223`).
- A BYTES key returns `null`, set or not: the car replaces raw bytes with `null` (`ble/rpc.py:223`). `CarParams` is BYTES (`params_keys.h:23`), and so are `CarParamsCache`, `CarParamsPersistent` and `CarParamsPrevRoute` (`:24-26`), so reading any of them returns `null`. Read the car's name from the `vehicle` field of `TurnPilotNavStatus` instead (see [The car's name](#the-cars-name)).
- Never read a TIME key: `InstallDate`, `LastUpdateTime` or `UpdaterLastFetchTime` (`params_keys.h:57, 77, 135`). An unset TIME key reads `null` (`ble/rpc.py:21, 220-223`), but a set one ends the session, and the updater sets all three during normal running: `InstallDate` at its first start, `UpdaterLastFetchTime` after each fetch, and `LastUpdateTime` after each update cycle that ran without an error (`openpilot/system/updated/updated.py:272, 423-425, 471-472, 490-491`). Once set, its value is a Python `datetime` (`openpilot/common/params.py:97`), and `ble/rpc.py:223` replaces only bytes with `null`, so the `datetime` reaches the JSON encoder. `json.dumps` raises `TypeError` while the car encodes the reply (`ble/session.py:326, 375-376`). The write handler catches it and drops the link (`ble/session.py:94-95`). The phone gets no reply and no ERROR, only a GATT disconnect, and must resume. One TIME key in a `keys` list loses the whole call.
- `params.get` has no block list. It can read `TurnPilotNavStatus` and the other car-written keys, `SunnylinkLocalBluetoothStatus`, and `SunnylinkLocalConnectPhoneWindow`, which holds the live pairing code and QR text.

### Rules for params.set

The checks run in this order, and the first failure answers for the whole call (`ble/rpc.py:226-239`):

1. `values` must be an object: "values must be an object".
2. Any key in `BLOCKED_PARAMS` or with the `SunnylinkLocal` prefix: "KEY is not available" (`openpilot/sunnypilot/sunnylink/athena/params_guard.py:8-31`).
3. Any key unknown to `params_keys.h`: "unknown param KEY".
4. Each value's JSON type must match the param type exactly (`openpilot/common/params.py:82-91`). A JSON `true` or `false` is BOOL, an integer is INT, a number with a fraction or exponent is FLOAT, a string is STRING, and an object or array is JSON. The car does not convert between them: `1` for a BOOL fails, and so do `2` for a FLOAT and `1.0` for an INT. TIME and BYTES params cannot be set at all, because no JSON value maps to them. Failure: "bad value for KEY".
5. Only then does the car write the values, each as a blocking flash write. If any check fails, nothing is written.

There is no `null` and no remove. `BLOCKED_PARAMS` is `AdbEnabled`, `BluetoothAllowed`, `BluetoothEnabled`, `CompletedSunnylinkConsentVersion`, `CompletedTrainingVersion`, `DoReboot`, `DoShutdown`, `DoUninstall`, `GithubUsername`, `GithubSshKeys`, `HasAcceptedTerms`, `HasAcceptedTermsSP`, `OnroadCycleRequested`, `ParamsVersion`, `TurnPilotModelStatus`, `TurnPilotNavMigrated`, `TurnPilotNavStatus` and `TurnPilotNnlcMigrated`. The four `TurnPilot` keys are written by the car alone, and a phone can read them but never write them.

In Kotlin, send FLOAT params as `Double` values that serialize with a decimal point (`2.0`, not `2`), INT params as `Int` or `Long`, and BOOL params as `Boolean`.

### TurnPilot keys over BLE

`openpilot/turnpilot/tests/test_params_guard.py` checks the `params.set` outcomes in this table and the reads of the car-written keys, through the real `Rpc` and real `Params`:

| Key | Type (`params_keys.h`) | `params.set` | `params.get` | Use |
| --- | --- | --- | --- | --- |
| `TurnPilotRoute` | JSON, CLEAR_ON_MANAGER_START, DONT_LOG (`:321`) | Object or list accepted; string or `null` refused | Yes | The route or control document from the phone |
| `TurnPilotPhone` | JSON, CLEAR_ON_MANAGER_START, DONT_LOG (`:320`) | Accepted | Yes | The hello |
| `NavigationEnabled` | BOOL, PERSISTENT, default `"1"` (`:143`) | `true` or `false` only | Yes | Sent with each route |
| `NavDestination` | JSON, cleared at manager start and on the offroad transition (`:142`) | Accepted | Yes | Stock destination param. navd mirrors the route id into it; the phone does not write it. |
| `TurnPilotNavStatus` | JSON, CLEAR_ON_MANAGER_START, DONT_LOG (`:318`) | Refused: "TurnPilotNavStatus is not available" | Yes; unset reads `{}` | navd's status, polled at 1 Hz |
| `TurnPilotModelStatus` | JSON, CLEAR_ON_MANAGER_START (`:316`) | Refused: "TurnPilotModelStatus is not available" | Yes | Car-internal: modeld's desire helper writes it and navd acts on it |
| `TurnPilotNavMigrated` | BOOL, PERSISTENT (`:317`) | Refused: "TurnPilotNavMigrated is not available" | Yes | Car-internal: navd's one-time migration flag, which gates navd (`openpilot/system/manager/process_config.py:135-136`) |
| `TurnPilotNnlcMigrated` | BOOL, PERSISTENT (`:319`) | Refused: "TurnPilotNnlcMigrated is not available" | Yes | Car-internal: navd's one-time flag for turning neural network lateral control on over a stored `false` (`openpilot/turnpilot/nav/navd.py:186-207`) |
| `SunnylinkLocalBluetoothStatus` | JSON, CLEAR_ON_MANAGER_START, DONT_LOG (`:240`) | Refused | Yes | See [Bluetooth status param](#bluetooth-status-param) |

The same `BLOCKED_PARAMS` set guards sunnylink's `saveParams` (`openpilot/sunnypilot/sunnylink/athena/sunnylinkd.py:237`), so the car-written keys refuse remote writes on that transport too.

## TurnPilot session

This is what the companion app sends on the link. The documents themselves are specified in [the phone-car contract](../../openpilot/turnpilot/nav/CONTRACT.md). The `telemetry.subscribe` call below has the same method and params as the golden run's RPC id 5, and the route call has the shape of its RPC id 2. The golden run's `params.get` (id 3) also asks for `TurnPilotRoute` and an unknown key, to show both reply forms.

On every connection, after GRANT_RESULT or RESUME_2:

1. Write the hello as the first record. After a resume, it must arrive within 10 s, and it moves the link to `session`, so `SunnylinkLocalBluetoothStatus.connected` counts the phone. navd reads phone presence from that count when the hello says `"link":"ble"` (`openpilot/turnpilot/nav/link.py:42, 302-310`).

   ```json
   {"jsonrpc":"2.0","id":1,"method":"params.set","params":{"values":{"TurnPilotPhone":{"v":1,"app":"commacompanion","ver":"0.4.0","link":"ble","seq":1,"ts_ms":1765900000000}}}}
   ```

2. Subscribe to telemetry. Subscriptions belong to the connection, so subscribe again after every resume. The `topics` wrapper is required.

   ```json
   {"jsonrpc":"2.0","id":2,"method":"telemetry.subscribe","params":{"topics":{"trip":{"hz":1},"driving":{"hz":1}}}}
   ```

   The reply is `{"subscribed":{"trip":1.0,"driving":1.0},"available":["trip","driving"]}`. The flat form `{"trip":{"hz":1},"driving":{"hz":1}}` gets `-32001` "topics must be an object".

3. Read status before the first send, as the contract requires.

   ```json
   {"jsonrpc":"2.0","id":3,"method":"params.get","params":{"keys":["TurnPilotNavStatus"]}}
   ```

   The reply is `{"values":{"TurnPilotNavStatus":{...}}}`, or `{"values":{"TurnPilotNavStatus":{}}}` before navd's first write.

To send a route or a control document, write it with `NavigationEnabled` and a fresh hello in one call:

```json
{"jsonrpc":"2.0","id":4,"method":"params.set","params":{"values":{"TurnPilotPhone":{...,"seq":2},"NavigationEnabled":true,"TurnPilotRoute":{...}}}}
```

The reply lists the keys in the order sent: `{"ok":["TurnPilotPhone","NavigationEnabled","TurnPilotRoute"]}`. Keep each document at or under 60,000 bytes (the contract's size cap), so the whole RPC body stays under the 65,518-byte limit. The contract measures a document with non-ASCII characters as raw UTF-8, while the 65,518-byte limit counts the bytes on the wire, so send non-ASCII as raw UTF-8 rather than `\u` escapes. Cancel is a document, not a removal.

While a trip is active, poll `params.get {"keys":["TurnPilotNavStatus"]}` at 1 Hz. Ask for the status key alone: the car caps nothing it sends, and a status poll that also asks for `TurnPilotRoute` can return the whole route.

navd writes the status on the tick of each transition the phone acts on, and every 60 s while it holds a route or destination. A transition confined to the `car` section or to `next.signal.state` is written at most once a second, so polling faster than 1 Hz shows no more of either, and the latest state lands on the first navd tick after that second. A blinker change always counts as such a transition; a change to the rest of `car` counts only while a turn is near, a prompt is up or a lane need is active; and a turn prompt's `state` (`wanted`, `on`, `late`) follows the stalk under the same limit, while a prompt that comes up, changes or clears is written at once (`openpilot/turnpilot/nav/link.py:52, 427-461, 1096-1137`). The contract's status document lists the other transitions.

### What the status tells the app

The contract's status section is the full rule. These fields decide what the app does with each poll:

- `route.running` is the id of the route the car drives, or null. When set, it equals `route.id`, except during the 10 s status shows a refused document, when `route.id` names the refused one. Show live guidance only while `running` names the trip's route, and take a new trip's or reroute answer's `parent` from it.
- `route.waiting` is the id of a document the car took and holds until the current turn ends and winds down (at most 10 s after the turn), or null. While the sent id is there, show "New route waits for the turn to finish", not "Car did not take the route".
- `route.turns` is `car` while TurnPilot steers the upcoming turns, else `driver`. On a running route, `route.reason` gives the cause (`noProfile`, `capLost`, `degraded`, `manual`). Show "You take the turns" for as long as it reads `driver`.
- `request.destination` is where a route request (`request.kind` `route`) wants to go, `{lat, lon, name}`, with `name` null for a comma connect destination; it is null for a reroute. Route there from `request.pose`.
- To end a trip, send a cancel naming `route.running`, or `route.id` while `running` is null (a bare destination, or a `held` route). Any cancel the car takes also drops a document waiting for the turn, so that document never takes over. A cancel naming `route.waiting` is taken too.
- A route whose status shows `arrived` or `ended` is finished: end the trip and never resend it, also after a reconnect. The car refuses a resent id it ended or gave up on with `abandoned` for the rest of the manager session, but a manager restart clears that list.


### The car's name

`params.get` returns `null` for `CarParams` and every other BYTES key (see [Rules for params.get](#rules-for-paramsget)), so the app takes the car's name from the status document. That is the `vehicle` field of the `TurnPilotNavStatus` param, not of the `status.get` RPC result:

```json
"vehicle":{"fingerprint":"TOYOTA_PRIUS","brand":"toyota","name":"Toyota Prius 2016"}
```

- `fingerprint` is `CarParams.carFingerprint`, `brand` is `CarParams.brand`, and `name` is the first name opendbc's car docs list for the platform, or the fingerprint when they list none (`openpilot/turnpilot/nav/navd.py:210-227`). Show `name`.
- navd reads it from `CarParamsPersistent`, the last car the comma saw, so the field outlives the drive and a reboot. `vehicle` is `null` until the comma has seen a car, and also when navd cannot read `CarParamsPersistent` (`openpilot/turnpilot/nav/navd.py:210-227, 321-322, 589-591`, `openpilot/turnpilot/nav/schemas/status.v1.json:94-103`).
- A car the comma does not recognise ("Car Unrecognized") is not a car: card saves opendbc's mock `CarParams` for it (fingerprint `MOCK`, brand `mock`), or empty ones, and `vehicle` keeps the last real car (`openpilot/turnpilot/nav/navd.py:83, 162-167`). A navd that starts while the param holds such `CarParams`, for example after a reboot that followed the drive, writes `null` until the comma sees a car again.
- navd checks `CarParamsPersistent` on its 2 Hz param poll (`openpilot/turnpilot/nav/navd.py:78, 589-591`). A change of `vehicle` is a transition, so it is written without waiting for the 60 s refresh (`openpilot/turnpilot/nav/link.py:1116-1157`).

### Errors the app must handle

| What the phone sees | Cause | What to do |
| --- | --- | --- |
| GATT disconnect with no ERROR | Any protocol fault, a lost frame, an over-cap message, a link ID collision, or a record sent during `decide` | Reconnect with a new link ID and resume. Do not count it as a wrong code. |
| Plain `7F 01` | No pairing window open | Ask the owner to open **connect phone** on the comma. |
| Plain `7F 02` | Another phone is mid-ceremony | Retry after a few seconds. |
| Plain `7F 03` | Version mismatch | Show that this comma runs an incompatible link version. |
| Plain `7F 04` | Wrong code | Let the owner retype; each wrong code costs one of the window's 5 tries. |
| Plain `7F 05` | The 5th wrong code; the window closed | Ask the owner to open a new window. |
| Plain `7F 06` | A pre-auth phase idled 10 s, or 60 s passed since the first write; also an idle `resumed` link | Reconnect. After a resume, send the hello at once. |
| Plain `7F 08`, link still up | This comma holds no grant for the phone | Try the next comma found by BLE scan. Forget the pairing only after the owner confirms it, or after the comma reached by its stored address answers 8. |
| DECISION `02` | The owner tapped Deny | Stop; show "Not allowed on the comma". |
| DECISION `03` | Nobody tapped Allow within 30 s | Offer to pair again. |
| GRANT_RESULT `02` | 8 phones are already paired | Ask the owner to remove one on the comma. |
| `-32600` "invalid request" | The request was not valid JSON-RPC (`id` not an integer, for example) | A client bug: log it. |
| `-32601` "unknown method NAME" | The car does not offer the method | A client bug, or a build without telemetry. |
| `-32001` "KEY is not available" | `KEY` is guarded (`TurnPilotNavStatus`, `TurnPilotModelStatus`, `TurnPilotNavMigrated`, `TurnPilotNnlcMigrated`, `SunnylinkLocal*`, and the rest of `BLOCKED_PARAMS`) | A client bug: the phone writes only `TurnPilotRoute`, `TurnPilotPhone` and `NavigationEnabled`. |
| `-32001` "unknown param KEY" | The comma's build lacks the key | For `TurnPilotRoute`, show "This comma is not running TurnPilot". |
| `-32001` "bad value for KEY" | Wrong JSON type, for example a route sent as a string or a 1 for `NavigationEnabled` | A client bug: fix the serialization. |
| `-32001` "values must be an object", "keys must be a list of at most 32 names", "topics must be an object", "topics must be a list of names" | Malformed params | A client bug. |
| `-32001` "params metadata unavailable" | The car could not build its settings schema | Retry later; TurnPilot does not need `params.metadata`. |
| `-32001` "hotspot did not start", "hotspot is off", "wifi unavailable" | Hotspot methods | Show the message. |
| No reply after a write | The link dropped mid-call; nothing is retransmitted | After reconnecting, read status before sending again: the car may have taken the route before the link dropped. |
| The sent id in neither `route.id` nor `route.waiting` within 5 s of a send | navd did not take the route | Show "Car did not take the route" (the contract's rule). While it is in `route.waiting`, show "New route waits for the turn to finish". |
| `route.state` `rejected` with `route.reason` `abandoned` for a resent route | The car ended or gave up on that id | Do not send it again. If the trip is over (its status showed `arrived` or `ended`), end it; otherwise route again from the car's pose under a new id. |

## Bluetooth status param

The daemon writes `SunnylinkLocalBluetoothStatus` whenever a value changes (`ble/bluetooth_manager.py:479-482`):

```json
{"enabled": true, "connected": 1, "phones": 2}
```

| Field | Meaning |
| --- | --- |
| `enabled` | The radio is wanted: Bluetooth is allowed, and a window is open or at least 1 phone is paired |
| `connected` | Links in phase `session`. A resumed link counts only after its first record. |
| `phones` | Grants in `SunnylinkLocalBleGrants` |

The param is CLEAR_ON_MANAGER_START, so it is absent until the daemon's first tick. The UI indicator reads it (`ble/connect_phone.py:100-109`), and so does navd for phone presence (`openpilot/turnpilot/nav/link.py:302-310`). `connected` drops to 0 when BlueZ reports the disconnect, which can take up to the BLE supervision timeout after the phone leaves range; the timeout AGNOS uses is UNVERIFIED. The phone cannot write this param, and reading it over BLE says little, since a phone that can read it is connected.

## Telemetry and streams

### Telemetry

`telemetry.subscribe` registers topics for this connection only. A drop or disconnect removes them, so subscribe again after every resume (`ble/session.py:363-366`, `ble/telemetry.py:105-107`).

- Topics are `trip` and `driving`. Unknown topics are left out of `subscribed`. `hz` is clamped to 0.2-1.0, and a missing or bad `hz` becomes 1.0 (`ble/telemetry.py:19-23, 64-86`).
- Each push is a record of type `0x60` whose body is `{"t":"<topic>","ts":<wall ms>,"d":{...}}` (`ble/telemetry.py:143`). `ts` is the car's clock when the push went out, not when `d` was measured (`ble/telemetry.py:126`).
- Pushes go out on the 1 Hz tick, at once after a subscribe when the car already has a value, and at once when a trip starts, ends, changes engagement status or records a hard brake (`ble/telemetry.py:83-85, 109-121`, `ble/trip_tracker.py:122-134`, `ble/bluetooth_manager.py:403-404`).
- The worker reads cereal at 10 Hz and runs only while some phone is subscribed (`ble/telemetry.py:23`, `ble/bluetooth_manager.py:455-458`).

`driving` (`ble/telemetry.py:198-207`) is written only while the car is started:

```json
{"v_ego":12.0,"a_ego":0.2,"v_cruise":72.0,"status":"engaged","gas_pressed":false,"brake_pressed":false,"steering_pressed":false}
```

`v_ego` is in m/s and `a_ego` in m/s^2. `v_cruise` comes from `carState.vCruise`, which card sets from `v_cruise_kph`, so it is km/h (`openpilot/selfdrive/car/card.py:218`). `status` is one of `engaged`, `lat_only`, `long_only`, `override` or `disengaged`. There is no blinker field; navd's status document carries the blinker (see the contract's status document).

The `driving` topic keeps its last value after the car goes offroad. The worker updates it only while the car is started, nothing clears it, and the hub pushes whatever it holds at the subscribed rate (`ble/telemetry.py:109-112, 123-143, 198-207`). A `driving` push after the drive ends therefore repeats the last moving value, `v_ego` and `status` included, with a fresh `ts`. Trust `driving` only while the latest `trip` push has `"state":"active"`. When the car goes offroad (`deviceState.started` false), the tracker ends the trip and pushes `"state":"ended"` at once (`ble/trip_tracker.py:86-89`, `ble/telemetry.py:193-196`). The status document's `onroad` field says the same at the next status poll, since navd writes the status when `onroad` changes (`openpilot/turnpilot/nav/link.py:1116-1157`).

`trip` (`ble/trip_tracker.py:159-187`):

```json
{"id":"0badc0de-1","state":"active","status":"engaged","metric":false,"started_at":1765900000250,"ended_at":null,
 "duration_s":0.5,"distance_m":6.0,"dist":{"engaged":6.0,"lat_only":0.0,"long_only":0.0,"override":0.0,"disengaged":0.0},
 "time":{...same keys...},"overrides":0,"takeovers":0,"hard_brakes":0,"segments":[["engaged",6.0,0.5]],
 "coords":[[0.0,0.0101,0.0202,"engaged"]],"pose":{"lat":0.01,"lng":0.0201,"bearing":219.0,"v_ego":12.0}}
```

- The longitude key is `lng`, not `lon`.
- `coords` entries are `[seconds since trip start, lat, lng, status]`, recorded every 25 m or 5 s or on a status change, and thinned to stay at 160 or fewer (`ble/trip_tracker.py:17-19, 146-157`).
- `segments` holds at most 64 entries (`ble/trip_tracker.py:16, 118-120`).
- `pose` appears once the car has a GPS fix, and fixes within 1e-5 degrees of 0,0 are ignored (`ble/trip_tracker.py:136-142`).
- An `ended` trip is pushed once per subscriber (`ble/telemetry.py:133-137`).
- Trip tracking runs only while a phone is subscribed, so a trip that started before the phone subscribed counts only from that point.

The coordinates in the fixtures (near 0.01, 0.02) are synthetic.

### Streams

Records of type `0x50` tunnel TCP to `127.0.0.1:22` (SSH), and only that port (`ble/stream.py:13-31`). The TurnPilot app does not need them. For completeness:

```
body = stream_id(2, BE, non-zero) || kind(1) || payload
kind 01 OPEN:     port(2, BE) || window(4, BE)      phone to car
kind 02 OPEN_OK:  window(4, BE)                     car to phone; the car's window is 8,192
kind 03 DATA:     bytes                             both; the car sends at most 1,024 per chunk
kind 04 WINDOW:   credit(4, BE)                     both; the car grants credit after 2,048 bytes consumed
kind 05 CLOSE:    reason(1): 0 EOF, 1 error         both
kind 06 ERROR:    code(1) || UTF-8 message          car to phone; 1 refused, 2 unsupported port, 3 limit, 4 protocol
```

A connection can hold at most 8 streams, and an OPEN that has not connected after 5 s gets ERROR 1 (`ble/stream.py:25-30, 146-153`).

## Golden vectors and how to test a client

### Injected randomness

| Side | Value | Name in `inputs` | Where the car draws it |
| --- | --- | --- | --- |
| car | 8-digit code | `window_code` | `ble/connect_phone.py:39` |
| car | window nonce (8) | `window_nonce` | `ble/connect_phone.py:136` |
| car | attempt (16) | `attempt` | `ble/session.py:217` |
| car | CPace scalar (32) | `car_cpace_scalar` | `ble/cpace.py:98` |
| car | Noise ephemeral (32) | `car_noise_e` | `ble/noise.py:47` |
| car | static X25519 key | `car_static_priv` | `ble/grants.py:34-39` |
| car | identity key | `car_identity_pem` | `/persist/comma/id_rsa` on a device. In the vectors, the EC key comes from a seed and the RSA key's only copy is `golden_rsa.json` (see the README in the fixtures dir). |
| car | wall clock | `wall` | `added`, `last_seen`, telemetry `ts` |
| phone | link IDs | `link_id_pair`, `link_id_resume` | The phone's choice |
| phone | CPace scalar | `phone_cpace_scalar` | |
| phone | static X25519 key | `phone_static_priv` | |
| phone | P-256 key | `phone_p256_scalar` | |
| phone | ECDSA signature | `phone_sig` (in `pairing_values`) | Android Keystore signs with a random k |
| phone | Noise ephemeral | `phone_noise_e` | |
| both | MTU | `mtu` (247) | |

`ble_golden.py` patches these into the real engine in-process (the `secrets` modules that `connect_phone`, `session` and `cpace` import, the Noise key class, and `link.sign`) and signs ECDSA with RFC 6979. A Keystore signature cannot be reproduced, so a client test must inject `phone_sig` from the vector instead of signing. DER ECDSA signatures vary in length (usually 70 to 72 bytes for P-256), so do not assume a fixed size. RSA PKCS#1 v1.5 signatures are deterministic.

Regenerating gives identical files across processes and hash seeds:

| File | SHA-256 |
| --- | --- |
| `golden_rsa.json` | `f115944ed8f6b7c4b2ce37612909b89bf480056fa1d7289e306c89b9477fd533` |
| `golden_ec.json` | `44d6314bc18b83aec9819ffc52321af58d0bfd137d016fe51efb3e5b1a48e433` |
| `primitives.json` | `d18f395fe5a07b394211e72d58d96f466a0db3c8ea1361287af3021a137eabbb` |

### Transcript format

Each golden file holds `inputs`, `pairing_values`, `resume_values`, `replies`, `telemetry`, `connected_after_pair`, `connected_after_resume` and `transcript`. `transcript` is a list of events in wire order:

- `{"dir":"phone->car","note":"PAKE_A","message":"<hex>","frames":["<hex>",...],"plaintext":"<hex, records only>"}`
- `{"dir":"car->phone","frame":"<hex>"}` for each notification, then `{"dir":"car->phone","note":"reassembled message","message":"<hex>"}` and, for records, `{"dir":"car->phone","note":"decrypted record type 0x40","plaintext":"<hex>"}`
- `{"dir":"car","event":"..."}` for the owner's Allow tap, the saved grant and the phone leaving

The flow is the ceremony with Allow, PHONE_KEYS and GRANT_ADDED. Then come `status.get`, the TurnPilot `params.set`, a `params.get`, a refused `params.set` of `TurnPilotNavStatus` and `telemetry.subscribe`, then one `trip` push and one `driving` push. The phone disconnects, resumes on link `0x4321`, and calls `phones.list`. `status.get` there reports `"onroad":true` because the generator's in-memory params store has no `IsOffroad` key. Phone-side JSON is compact (`,` and `:` separators, keys in the order shown in this document). The route in the vectors is a bare-destination document that passes `route.v1.json`, and the hello passes `phone.v1.json`.

### Run the checks

From the repo root, with the repo's environment (`PATH=$PWD/.venv/bin:$PATH` and the `PYTHONPATH` from `docs/turnpilot/NAV_PLAN.md` section 7):

- `python tools/test_runner.py openpilot/tools/turnpilot/tests/test_ble_golden.py` runs these checks:
  - Regenerating the three files in a temporary directory matches the stored bytes, also from a copy of the fixtures dir that holds only the files git commits. Git ignores no file there.
  - The stored phone frames of both files, fed to a fresh real `Engine` that draws the vectors' car-side values, pair (grant saved, 1 connected) and resume (1 connected after the first resumed record), with no disconnect.
  - An independent client written from this document, using only SHA-2, HMAC, X25519, ChaCha20-Poly1305 and ECDSA/RSA, checks `primitives.json`, reproduces all 13 phone-to-car frames of each golden file byte for byte, and decrypts every car record.
  - The same client pairs and resumes live against the real engine with real randomness, has a 65,518-byte RPC body accepted, and is disconnected for 65,519 bytes.
- `python -m openpilot.tools.turnpilot.ble_golden` rewrites the stored files and prints their hashes. Run it only when the protocol changes on purpose, then update this document with it.
- `python tools/test_runner.py openpilot/sunnypilot/system/ble/tests` runs sunnypilot's own BLE suite (55 tests).

### A Kotlin test plan

1. Test each primitive against `primitives.json` in a JVM unit test: lv, generator, CPace shares, ISK and tags, session keys and check, records and rekey, Noise messages and split keys, framing at MTU 23, 247 and 517, and signed bytes.
2. Replay each golden file. Give the phone the vector's link ID, MTU, CPace scalar, static key, Noise ephemeral, and a signer that returns `phone_sig`. Feed it the `car->phone` frames, and assert that every frame it writes equals the vector's `phone->car` frames byte for byte, and that every decrypted car record equals the vector's plaintext.
3. For RPC frames to match byte for byte, build the same JSON. If the app's serializer orders keys differently, parse each vector plaintext and send it back through the client's RPC path, or compare plaintexts after decryption instead of frames.
4. Keep a live bridge test against the real engine as the integration check.

## Android implementation notes

These notes are carried from the research pass, with the Android and BouncyCastle sources it cited. They were not re-checked against those pages for this document. The app builds with `minSdk` 29 and `targetSdk` 36.

### Permissions

On Android 12 (API 31) and later, scanning needs `BLUETOOTH_SCAN` and connecting needs `BLUETOOTH_CONNECT`, both runtime permissions. `BLUETOOTH_SCAN` can carry `android:usesPermissionFlags="neverForLocation"` when the app does not derive location from scans. Up to API 30, declare `BLUETOOTH` and `BLUETOOTH_ADMIN` with `android:maxSdkVersion="30"`. Scanning on API 29 and 30 needs `ACCESS_FINE_LOCATION`, and background scanning there needs `ACCESS_BACKGROUND_LOCATION` ([Bluetooth permissions](https://developer.android.com/develop/connectivity/bluetooth/bt-permissions)). Whether plain scans on API 29-30 also need location services switched on is UNVERIFIED; the companion device guide states it for association.

### Connection sequence

1. Scan with a `ScanFilter` on the service UUID. The advertisement has no name to filter on.
2. Call `connectGatt(context, autoConnect, callback, BluetoothDevice.TRANSPORT_LE)`.
3. On `STATE_CONNECTED`, call `requestMtu(517)` and wait for `onMtuChanged`. On Android 14 and later, the first `requestMtu` asks for 517 whatever value is passed, and later calls are ignored ([Android 14 behavior changes](https://developer.android.com/about/versions/14/behavior-changes-all), [`BluetoothGatt.requestMtu`](https://developer.android.com/reference/android/bluetooth/BluetoothGatt#requestMtu(int))). Use the MTU from `onMtuChanged`. If the exchange fails, assume the ATT default of 23, which is also the car's floor (`ble/link.py:17`).
4. Call `discoverServices()`, then `setCharacteristicNotification(tx, true)`, and write `ENABLE_NOTIFICATION_VALUE` to the 0x2902 descriptor. Wait for `onDescriptorWrite`.
5. Write the first frame.

Do not call `createBond()`. The companion device pairing samples call it ([companion device pairing](https://developer.android.com/develop/connectivity/bluetooth/companion-device-pairing)), but the comma runs with `Pairable=False` and removes paired devices. Tell the owner not to pair the comma in the phone's Bluetooth settings.

### Writes and notifications

- Frame size is `min(mtu - 3, 512)`. A larger write disconnects the link (see [GATT surface](#gatt-surface)).
- Keep one GATT operation in flight and wait for its callback before the next. The reference page documents `ERROR_GATT_WRITE_REQUEST_BUSY` for a write issued while another is pending; how strictly other operation types are serialized is UNVERIFIED. On API 33 and later, `writeCharacteristic(characteristic, value, writeType)` returns a `BluetoothStatusCodes` value, with `ERROR_GATT_WRITE_REQUEST_BUSY` when the stack is busy, and `writeDescriptor(descriptor, value)` is the API 33 form. The older forms that set `characteristic.value` are deprecated ([`BluetoothGatt`](https://developer.android.com/reference/android/bluetooth/BluetoothGatt)). Wait for `onCharacteristicWrite` before the next frame.
- RX accepts both write types. With `WRITE_TYPE_DEFAULT`, the ATT response comes from BlueZ before the daemon has looked at the frame, so it confirms delivery, not acceptance. `WRITE_TYPE_NO_RESPONSE` sends ATT Write Commands, which get no response, so a burst avoids one round trip per frame. How much faster that is on AGNOS is UNVERIFIED.
- On API 33 and later, use `onCharacteristicChanged(gatt, characteristic, value)`. Below 33, the deprecated callback hands you `characteristic.value`, which the stack can overwrite; copy it at once (UNVERIFIED for current Android versions).
- Filter notifications by link ID before reassembly. Another phone's frames are expected, not an error.
- A 60,000-byte route needs about 119 frames at MTU 517. `requestConnectionPriority(CONNECTION_PRIORITY_HIGH)` shortens the connection interval for that burst.

### Crypto by API level

| Need | Platform option | Recommendation |
| --- | --- | --- |
| ChaCha20-Poly1305 | `Cipher` "ChaCha20/Poly1305/NoPadding", API 28+ ([`Cipher`](https://developer.android.com/reference/javax/crypto/Cipher)) | BouncyCastle `org.bouncycastle.crypto.modes.ChaCha20Poly1305`, so the same code runs in JVM tests |
| X25519, including CPace's multiply on a computed point | `KeyAgreement` "XDH", API 33+ only ([`KeyAgreement`](https://developer.android.com/reference/javax/crypto/KeyAgreement)) | BouncyCastle `org.bouncycastle.math.ec.rfc7748.X25519`: `scalarMult`, `scalarMultBase`, and `calculateAgreement`, which returns false on an all-zero result ([X25519 javadoc](https://downloads.bouncycastle.org/java/docs/bcprov-jdk18on-javadoc/org/bouncycastle/math/ec/rfc7748/X25519.html)) |
| SHA-256, SHA-512, HMAC | `MessageDigest`, `Mac` | Platform |
| HKDF-SHA256 | None built in | 10 lines on `Mac`, or BouncyCastle `HKDFBytesGenerator` |
| P-256 phone identity | Android Keystore EC key, "SHA256withECDSA", which returns DER | Keystore, so the key stays on the device. `publicKey.encoded` is the 91-byte SPKI the car expects. |
| X25519 phone static key | Keystore support for X25519 by API level is UNVERIFIED | Keep the 32 bytes encrypted under a Keystore AES-GCM key |
| Verify the car's RS256 or ES256 signature | `KeyFactory` with `X509EncodedKeySpec`, `Signature` "SHA256withRSA" or "SHA256withECDSA" | Platform |
| b64u | `java.util.Base64.getUrlEncoder().withoutPadding()` | Platform; the decoder accepts unpadded input |

Elligator2 needs modular arithmetic on 255-bit integers. `java.math.BigInteger` is enough, since this is not a hot path.

### Background and reconnects

- The session has no keepalive. The phone learns of a lost link from `onConnectionStateChange` after the supervision timeout. Then resume on a new connection with a new link ID.
- On API 34 and later, a foreground service that holds the link needs type `connectedDevice`, the `FOREGROUND_SERVICE_CONNECTED_DEVICE` permission, and a granted `BLUETOOTH_CONNECT` (among other qualifying permissions) ([foreground service types](https://developer.android.com/develop/background-work/services/fgs/service-types)). `specialUse` also works but needs a justification for Play review.
- `CompanionDeviceManager` association grants `REQUEST_COMPANION_RUN_IN_BACKGROUND` and `REQUEST_COMPANION_START_FOREGROUND_SERVICES_FROM_BACKGROUND`. From API 36, presence observation goes through `startObservingDevicePresence(ObservingDevicePresenceRequest)` ([companion device pairing](https://developer.android.com/develop/connectivity/bluetooth/companion-device-pairing)). Whether presence works for an unbonded BLE peripheral like the comma is UNVERIFIED.
- Connecting by a stored address (`getRemoteDevice(address)`, optionally with `autoConnect = true`) works only if the comma's BLE address is stable. `bluetooth_manager` does not enable LE privacy, so BlueZ likely uses the controller's public address, but whether AGNOS gives the controller a fixed address is UNVERIFIED. Fall back to a scan when a direct connect fails.
- Several commas in range look identical before the handshake. When a scan finds one that answers ERROR 8, try the next one.

## Gaps on the car side

These are open notes, not defects in the app's way of using the link.

1. `params.get` has no block list, so a paired phone can read `SunnylinkLocalConnectPhoneWindow`, including the live pairing code. A paired phone is trusted already, so this matters little, but a `SunnylinkLocal*` read guard in `ble/rpc.py:213-224` would close it. TurnPilot does not edit `ble/`.
2. The `driving` topic keeps resending its last value after the car goes offroad, with a fresh `ts` (`ble/telemetry.py:126, 198-207`). Clearing it when `started` is false, or adding a `started` field, would let the phone tell stale from live without the `trip` state.
3. A `params.get` of a set TIME key disconnects the phone instead of answering (see [Rules for params.get](#rules-for-paramsget)). Returning the ISO string, or `null` as for BYTES, in `ble/rpc.py:223` would fix it.

## UNVERIFIED items

- Which comma the owner has: most likely a comma four (mici UI), with the comma 3X (tici UI) also supported.
- Whether AGNOS on the owner's device attaches a Bluetooth adapter when `BluetoothEnabled` is set. "Bluetooth did not start" on the comma screen is the symptom if it does not.
- The ATT MTU that AGNOS's BlueZ negotiates (BlueZ's sample default is 517).
- Whether the comma's BLE address is public and stable across reboots.
- How fast BlueZ on AGNOS reports a disconnect after the phone leaves range.
- Whether `CompanionDeviceManager` presence observation works for an unbonded BLE device.
- Whether plain BLE scans on API 29-30 need location services on, beyond the permission.
- Whether the pre-API 33 `onCharacteristicChanged` value can change before the callback copies it.
- Whether BlueZ on AGNOS serves the 0x2902 descriptor for TX as expected. The golden and live tests drive the engine directly, not through BlueZ.
- How strictly Android serializes GATT operations other than writes, and how much faster write-without-response is on this link.
- Android Keystore support for X25519 keys by API level.
- The `device_type` string a comma 3X reports.
