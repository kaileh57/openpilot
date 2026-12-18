# BLE golden vectors

These files pin the comma's Bluetooth LE phone protocol byte for byte. The spec that explains them is `docs/turnpilot/BLE_PHONE.md`.

| File | Contents |
| --- | --- |
| `golden_rsa.json` | A full transcript of the real `session.Engine`: pairing, RPCs, telemetry, a disconnect and a resume. The car signs with the RSA identity. |
| `golden_ec.json` | The same flow with the EC identity. |
| `primitives.json` | Vectors for each building block: lv, CPace, session keys, records and rekey, Noise KK, framing and signed bytes. |

## The car identity keys are throwaway test keys

Both private keys exist only to make these vectors reproducible. They belong to no comma and sign nothing outside the tests. Never use them as a device key, a sunnylink key or a key for anything else.

Neither key has a file of its own. The repo's `.gitignore` drops `*.pem`, so a key file would be left out of every commit and the vectors could not be regenerated from a fresh clone. `ble_golden.identity()` gets each key this way:

- The EC key is a P-256 key whose private scalar is the SHA-256 of `golden:car identity p256`, taken as a big-endian integer modulo 2^255. The generator derives it from that seed.
- The RSA key is a random RSA-2048 key (public exponent 65537), generated once with the `cryptography` package. Its only copy is the `inputs.car_identity_pem` string in `golden_rsa.json`, and the generator reads it from there.

The generator never makes a key, because a new key changes every vector that carries the car's identity (the QR key hash, DEVICE_KEYS and the signature). If `golden_rsa.json` is missing, it stops with an error. Restore the file from git before regenerating, and never delete it to force a clean rebuild.

`golden_ec.json` stores its key as `inputs.car_identity_pem` too, for clients that want the PEM. The test checks that it equals the key derived from the seed.

## Regenerate and test

From the repo root, with the repo's environment (`PATH=$PWD/.venv/bin:$PATH` and the `PYTHONPATH` from `docs/turnpilot/NAV_PLAN.md` section 7):

- To check the vectors, run `python tools/test_runner.py openpilot/tools/turnpilot/tests/test_ble_golden.py`. The test regenerates all three JSON files in a temporary directory and compares bytes, once from this directory and once from a copy that holds only the files git commits. It checks that git ignores no file here. It replays the stored phone frames through the real engine. It also runs an independent client, written from the spec, against the stored files and against a live engine.
- To rewrite the JSON files after a deliberate protocol change, run `python -m openpilot.tools.turnpilot.ble_golden`. It reads the RSA key from the stored `golden_rsa.json` before it writes anything, and it prints the new SHA-256 of each file. Update the hashes in `docs/turnpilot/BLE_PHONE.md` at the same time, and tell the companion app's developer, whose tests use copies of these files.
