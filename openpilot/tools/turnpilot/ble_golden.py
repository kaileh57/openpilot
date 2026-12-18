"""Golden vectors for sunnypilot's BLE phone link, produced by the car's real session.Engine (docs/turnpilot/BLE_PHONE.md).

Every random draw is replaced by a named fixed value, on both sides:
  car:   identity key (RSA-2048 kept in golden_rsa.json's inputs, or P-256 from a seed: identity()), window code, 8-byte
         window nonce, 16-byte attempt, CPace scalar, X25519 static key, Noise ephemeral (resume), ECDSA k (RFC 6979
         deterministic for the EC identity)
  phone: X25519 static key, P-256 identity key, CPace scalar, Noise ephemeral, ECDSA k (RFC 6979 deterministic)
The phone half is driven by the repo's own protocol modules (cpace, noise, link) with compact JSON bodies, as an app would
send them. Nothing under openpilot/sunnypilot/system/ble/ is edited: module attributes are patched in this process only.

  python -m openpilot.tools.turnpilot.ble_golden [OUTDIR]

writes OUTDIR/golden_rsa.json, golden_ec.json and primitives.json (default: the fixtures dir) and prints their SHA-256.
tests/test_ble_golden.py regenerates them and requires byte equality with the stored files.
"""
import contextlib
import hashlib
import json
import sys
from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path
from unittest import mock

from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey, X25519PublicKey
from cryptography.hazmat.primitives.ciphers.aead import ChaCha20Poly1305

from openpilot.common.params import PYTHON_2_CPP, ParamKeyType
from openpilot.sunnypilot.system.ble import connect_phone as cp
from openpilot.sunnypilot.system.ble import cpace, grants, link, noise, rpc as rpc_mod, session as s
from openpilot.sunnypilot.system.ble.telemetry import TelemetryHub
from openpilot.sunnypilot.system.ble.trip_tracker import TripTracker

FIXTURES = Path(__file__).resolve().parent / "tests" / "fixtures" / "ble"
RSA_IDENTITY_SOURCE = "golden_rsa.json"  # inputs.car_identity_pem holds the only copy of the RSA test key
EC_IDENTITY_SEED = "car identity p256"  # seed() of this, big-endian, mod 2^255, is the EC test key's scalar
OUTPUTS = ("golden_rsa.json", "golden_ec.json", "primitives.json")
DEVICE = "/org/bluez/hci0/dev_A"
WALL = 1_765_900_000  # fixed unix seconds for grants and telemetry timestamps
ORIGINAL_SIGN = link.sign
ECDSA_K_NOTE = " ".join(("RFC 6979 deterministic (cryptography deterministic_signing=True); a phone using Android Keystore signs with a",
                         "random k, so tests must inject phone_sig rather than reproduce it"))


def h(b: bytes) -> str:
  return b.hex()


def seed(label: str, n: int = 32) -> bytes:
  # named fixed values: SHA-256 of a label, truncated; the label is in the vector next to the value
  return hashlib.sha256(b"golden:" + label.encode()).digest()[:n]


def compact(obj) -> bytes:
  return json.dumps(obj, separators=(",", ":"), ensure_ascii=False).encode()


def identity(kind: str):
  """The car's throwaway identity key (see the README in the fixtures dir). No key file: .gitignore drops *.pem.

  ec:  the P-256 key whose scalar is seed(EC_IDENTITY_SEED) as a big-endian integer mod 2^255.
  rsa: a random RSA-2048 key made once; its PEM is stored only as inputs.car_identity_pem of golden_rsa.json, read here.
  A key is never made here: a new one changes every vector that carries the identity."""
  if kind == "ec":
    return ec.derive_private_key(int.from_bytes(seed(EC_IDENTITY_SEED), "big") % 2**255, ec.SECP256R1())
  if kind != "rsa":
    raise ValueError(f"identity kind {kind!r}")
  path = FIXTURES / RSA_IDENTITY_SOURCE
  if not path.is_file():
    raise FileNotFoundError(f"{path} is missing: it holds the RSA test identity the golden vectors need")
  return serialization.load_pem_private_key(json.loads(path.read_text())["inputs"]["car_identity_pem"].encode(), password=None)


def spki(key) -> bytes:
  return key.public_key().public_bytes(serialization.Encoding.DER, serialization.PublicFormat.SubjectPublicKeyInfo)


def pem(key) -> str:
  return key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.TraditionalOpenSSL,
                           serialization.NoEncryption()).decode()


def det_sign(key, data: bytes) -> tuple[str, bytes]:
  # link.sign with RFC 6979 deterministic k for EC keys; RSA PKCS#1 v1.5 is already deterministic
  if isinstance(key, ec.EllipticCurvePrivateKey):
    return "ES256", key.sign(data, ec.ECDSA(hashes.SHA256(), deterministic_signing=True))
  return ORIGINAL_SIGN(key, data)


class MemParams:
  """An in-memory Params with the real types for the keys this transcript uses, and the real BLE typing rule."""
  TYPES = {"TurnPilotRoute": ParamKeyType.JSON, "TurnPilotPhone": ParamKeyType.JSON, "TurnPilotNavStatus": ParamKeyType.JSON,
           "NavigationEnabled": ParamKeyType.BOOL, "IsMetric": ParamKeyType.BOOL, "DongleId": ParamKeyType.STRING,
           "HardwareSerial": ParamKeyType.STRING}

  def __init__(self, values):
    self.data = dict(values)
    self.known = set(self.TYPES) | {"SunnylinkLocalBleGrants", "SunnylinkLocalBleKey", "BluetoothAllowed"}

  def get(self, key, block=False, return_default=False):
    return self.data.get(key)

  def get_type(self, key):
    return self.TYPES.get(key, ParamKeyType.BYTES)

  def get_bool(self, key):
    return bool(self.data.get(key))

  def put(self, key, value, block=False):
    self.data[key] = value

  def remove(self, key):
    self.data.pop(key, None)

  def python2cpp(self, proposed_type, expected_type, value, key):
    if (proposed_type, expected_type) not in PYTHON_2_CPP:
      raise TypeError(key)

  def all_keys(self):
    return [k.encode() for k in self.known]


class Shim:
  """Stands in for a module's `secrets` or key class: hands out the queued named values in order."""

  def __init__(self, **queues):
    self.queues = {k: list(v) for k, v in queues.items()}

  def take(self, kind):
    return self.queues[kind].pop(0)


@dataclass
class Car:
  params: MemParams
  window: cp.ConnectPhoneWindow
  engine: s.Engine
  hub: TelemetryHub


@contextlib.contextmanager
def car(inputs: dict, *, deterministic_sign: bool = True) -> Iterator[Car]:
  """The real Engine with every car-side draw taken from a golden file's inputs, and its pairing window open.

  With deterministic_sign=False the car signs DEVICE_KEYS with the real link.sign (a random ECDSA k for the EC identity):
  its bytes then differ from the vector, but nothing the phone sends depends on them."""
  params = MemParams({"DongleId": inputs["dongle_id"], "HardwareSerial": inputs["serial"], "BluetoothAllowed": True,
                      "SunnylinkLocalBleKey": bytes.fromhex(inputs["car_static_priv"]), "IsMetric": False,
                      "NavigationEnabled": True})
  cp_secrets = Shim(randbelow=[inputs["window_code"] - 1], token_bytes=[bytes.fromhex(inputs["window_nonce"])])
  session_secrets = Shim(token_bytes=[bytes.fromhex(inputs["attempt"])])
  cpace_secrets = Shim(token_bytes=[bytes.fromhex(inputs["car_cpace_scalar"])])
  noise_keys = Shim(generate=[X25519PrivateKey.from_private_bytes(bytes.fromhex(inputs["car_noise_e"]))])

  class NoiseKey:
    generate = staticmethod(lambda: noise_keys.take("generate"))
    from_private_bytes = staticmethod(X25519PrivateKey.from_private_bytes)

  hub = TelemetryHub(wall=lambda: inputs["wall"] + 0.5)
  with contextlib.ExitStack() as stack:
    p = stack.enter_context
    p(mock.patch.object(cp.BaseApi, "get_key_pair", return_value=("x", inputs["car_identity_pem"], "unused")))
    p(mock.patch.object(cp, "secrets", mock.Mock(randbelow=lambda n: cp_secrets.take("randbelow"),
                                                 token_bytes=lambda n: cp_secrets.take("token_bytes"))))
    p(mock.patch.object(s, "secrets", mock.Mock(token_bytes=lambda n: session_secrets.take("token_bytes"))))
    p(mock.patch.object(cpace, "secrets", mock.Mock(token_bytes=lambda n: cpace_secrets.take("token_bytes"))))
    p(mock.patch.object(noise, "X25519PrivateKey", NoiseKey))
    if deterministic_sign:
      p(mock.patch.object(link, "sign", det_sign))
    p(mock.patch.object(rpc_mod, "get_version", return_value="0.10.1"))
    p(mock.patch.object(rpc_mod.HARDWARE, "get_os_version", return_value="15.1"))
    p(mock.patch.object(rpc_mod.HARDWARE, "get_device_type", return_value="mici"))
    p(mock.patch.object(rpc_mod, "_wifi_status", return_value={"wifi_ssid": None, "hotspot": False}))
    p(mock.patch.object(rpc_mod.Rpc, "_device_state", return_value={"free_space_percent": 80.0, "thermal_status": "green",
                                                                     "max_temp_c": 45.0}))
    p(mock.patch.object(rpc_mod.Rpc, "_battery_voltage", return_value=12.6))

    window = cp.ConnectPhoneWindow()
    engine = s.Engine(params, window, wifi=lambda: None, telemetry=hub, wall=lambda: inputs["wall"])
    assert window.open(0.0, 1) == "ok"
    window.tick(0.0, True)
    yield Car(params, window, engine, hub)


class Recorder:
  """Routes engine actions to the phone and logs every frame in both directions, plus decoded messages."""

  def __init__(self, engine):
    self.engine = engine
    self.log: list[dict] = []
    self.phone = None

  def write(self, phone, message: bytes, now: float, note: str, plain: bytes | None = None):
    frames = link.frames(message, phone.lid, phone.mtu - 3)
    self.log.append({"dir": "phone->car", "note": note, "message": h(message), **({"plaintext": h(plain)} if plain else {}),
                     "frames": [h(f) for f in frames]})
    for f in frames:
      if not phone.connected:
        return
      self.route(self.engine.on_write(phone.device, f, phone.mtu, now))

  def route(self, actions):
    for kind, data in actions:
      if kind == "notify":
        self.log.append({"dir": "car->phone", "frame": h(data)})
        if self.phone is not None and self.phone.connected:
          self.phone.receive(data)
      else:
        self.log.append({"dir": "car", "event": "disconnect", "device": data})
        self.engine.on_disconnect(data)
        if self.phone is not None and self.phone.device == data:
          self.phone.connected = False


class GoldenPhone:
  """Phone side from the repo's protocol modules; every secret is an injected named value."""

  def __init__(self, rec: Recorder, device: str, lid: int, mtu: int, static: X25519PrivateKey, key, name: str):
    self.rec, self.device, self.lid, self.mtu, self.static, self.key, self.name = rec, device, lid, mtu, static, key, name
    self.connected = True
    self.inbox: list[bytes] = []
    self.reasm = link.Reassembler(lid)
    self.records: link.Records | None = None
    self.th = b""
    self.values: dict = {}
    rec.phone = self

  def receive(self, frame: bytes):
    if int.from_bytes(frame[1:3], "big") != self.lid:
      return  # notifications go to every subscribed phone: ignore other link ids
    msg = self.reasm.feed(frame)
    if msg is not None:
      self.inbox.append(msg)
      self.rec.log.append({"dir": "car->phone", "note": "reassembled message", "message": h(msg)})

  def pop(self, typ: int) -> bytes:
    msg = self.inbox.pop(0)
    assert msg[0] == typ, (msg[0], typ)
    return msg[1:]

  def pop_record(self, typ: int) -> bytes:
    assert self.records is not None
    inner = self.records.open(self.inbox.pop(0))
    assert inner[0] == typ, (inner[0], typ)
    self.rec.log.append({"dir": "car->phone", "note": f"decrypted record type 0x{typ:02x}", "plaintext": h(inner)})
    return inner[1:]

  def send_plain(self, typ: int, body: bytes, now: float, note: str):
    self.rec.write(self, bytes([typ]) + body, now, note)

  def send_record(self, typ: int, body: bytes, now: float, note: str):
    assert self.records is not None
    inner = bytes([typ]) + body
    self.rec.write(self, self.records.seal(inner), now, note, plain=inner)

  def ceremony(self, prs: bytes, scalar: bytes, now: float) -> bool:
    self.send_plain(s.CONNECT_START, bytes([s.PROTO]), now, "CONNECT_START")
    wbody = self.pop(s.CONNECT_WINDOW)
    sid = wbody[2:26]
    c = cpace.Cpace(True, prs, sid, bytes([s.PROTO]), wbody, scalar=scalar)
    self.send_plain(s.PAKE_A, c.public, now, "PAKE_A")
    yb = self.pop(s.PAKE_B)
    isk = c.isk(yb)
    ta = c.tag(isk)
    self.send_plain(s.CONFIRM_A, ta, now, "CONFIRM_A")
    if self.inbox and self.inbox[0][0] == s.ERROR:
      self.values["error"] = str(self.pop(s.ERROR)[0])
      return False
    tb = self.pop(s.CONFIRM_B)
    assert c.check(isk, yb, tb)
    th = link.transcript(bytes([s.PROTO]), wbody, c.public, yb, ta, tb)
    p2c, c2p, check = link.session_keys(isk, sid)
    self.records = link.Records(p2c, c2p, self.lid)
    self.reasm.cap = link.SESSION_CAP
    self.th = th
    self.values.update({"window_body": h(wbody), "sid": h(sid), "generator": h(cpace.generator(prs, cpace.CI, sid)),
                        "ya": h(c.public), "yb": h(yb), "isk": h(isk), "ta": h(ta), "tb": h(tb), "th": h(th),
                        "p2c_key": h(p2c), "c2p_key": h(c2p), "check": check})
    return True

  def phone_keys(self, device_spki_expected: bytes, now: float) -> int:
    doc = json.loads(self.pop_record(s.DEVICE_KEYS))
    dspki, dstatic, dsig = (grants.unb64(doc[k]) for k in ("spki", "static", "sig"))
    assert dspki == device_spki_expected
    assert link.verify(doc["alg"], dspki, link.signed_bytes("D", self.th, dspki, dstatic), dsig)
    own_spki, own_static = spki(self.key), self.static.public_key().public_bytes_raw()
    signed = link.signed_bytes("P", self.th, own_spki, own_static)
    alg, sig = det_sign(self.key, signed)
    body = compact({"v": 1, "spki": grants.b64(own_spki), "alg": alg, "static": grants.b64(own_static),
                    "id": {"name": self.name}, "sig": grants.b64(sig)})
    self.values.update({"device_keys_doc": doc, "car_static_pub": h(dstatic), "phone_signed_bytes": h(signed),
                        "phone_sig": h(sig), "phone_keys_body": body.decode()})
    self.send_record(s.PHONE_KEYS, body, now, "PHONE_KEYS")
    return self.pop_record(s.GRANT_RESULT)[0]

  def resume(self, car_static: bytes, e: X25519PrivateKey, now: float):
    hs = noise.KKHandshake(True, self.static, car_static, e=e)
    msg1 = hs.write(bytes([s.PROTO]))
    self.send_plain(s.RESUME_1, msg1, now, "RESUME_1")
    body = self.pop(s.RESUME_2)
    assert hs.read(body) == bytes([s.RESUMED])
    send, recv = hs.split()
    self.records = link.Records(send, recv, self.lid)
    self.reasm.cap = link.SESSION_CAP
    self.values.update({"noise_h": h(hs._h), "k_send(phone->car)": h(send), "k_recv(car->phone)": h(recv)})

  def rpc(self, rid: int, method: str, params: dict, now: float) -> dict:
    body = compact({"jsonrpc": "2.0", "id": rid, "method": method, "params": params})
    self.send_record(s.RPC, body, now, f"RPC {method}")
    return json.loads(self.pop_record(s.RPC))


def golden_inputs(identity_kind: str) -> dict:
  key = identity(identity_kind)
  return {
    "identity_kind": identity_kind,
    "car_identity_pem": pem(key),
    "car_identity_spki": h(spki(key)),
    "car_static_priv": h(seed("car static x25519")),
    "window_code": 31415926,
    "window_nonce": h(seed("window nonce", 8)),
    "attempt": h(seed("attempt", 16)),
    "car_cpace_scalar": h(seed("car cpace scalar")),
    "phone_cpace_scalar": h(seed("phone cpace scalar")),
    "phone_static_priv": h(seed("phone static x25519")),
    "phone_p256_scalar": h(seed("phone identity p256")),
    "phone_name": "Pixel 9 Pro",
    "car_noise_e": h(seed("car noise e")),
    "phone_noise_e": h(seed("phone noise e")),
    "link_id_pair": 0x1234,
    "link_id_resume": 0x4321,
    "mtu": 247,
    "wall": WALL,
    "dongle_id": "0123456789abcdef",
    "serial": "1a2b3c4d",
    "ecdsa_k": ECDSA_K_NOTE,
  }


def run(identity_kind: str) -> dict:
  inputs = golden_inputs(identity_kind)
  phone_key = ec.derive_private_key(int.from_bytes(bytes.fromhex(inputs["phone_p256_scalar"]), "big"), ec.SECP256R1())
  phone_static = X25519PrivateKey.from_private_bytes(bytes.fromhex(inputs["phone_static_priv"]))
  identity_spki = bytes.fromhex(inputs["car_identity_spki"])

  with car(inputs) as c:
    params, window, engine, hub = c.params, c.window, c.engine, c.hub
    rec = Recorder(engine)
    inputs["qr_text"] = window.state()["qr"]
    secret = window.secret()
    assert secret is not None
    prs = secret[0]
    inputs["prs"] = prs.decode()

    # pairing
    phone = GoldenPhone(rec, DEVICE, inputs["link_id_pair"], inputs["mtu"], phone_static, phone_key, inputs["phone_name"])
    assert phone.ceremony(prs, bytes.fromhex(inputs["phone_cpace_scalar"]), 0.0)
    rec.log.append({"dir": "car", "event": f"owner taps Allow; car prompt {engine.prompt()}"})
    rec.route(engine.answer(True, 1.0))
    assert phone.pop_record(s.DECISION) == bytes([s.ALLOW])
    result = phone.phone_keys(identity_spki, 1.0)
    assert result == s.GRANT_ADDED
    rec.log.append({"dir": "car", "event": f"grant saved: {params.data['SunnylinkLocalBleGrants']}"})

    # a session
    replies = {}
    replies["status.get"] = phone.rpc(1, "status.get", {}, 2.0)
    route = {"v": 1, "id": "golden-1", "provider": "valhalla_osrm",
             "destination": {"lat": 0.0301, "lon": 0.0402, "name": "Test destination"}}
    hello = {"v": 1, "app": "commacompanion", "ver": "0.4.0", "link": "ble", "seq": 1, "ts_ms": inputs["wall"] * 1000}
    replies["params.set"] = phone.rpc(2, "params.set", {"values": {"TurnPilotPhone": hello, "NavigationEnabled": True,
                                                                   "TurnPilotRoute": route}}, 2.0)
    replies["params.get"] = phone.rpc(3, "params.get", {"keys": ["TurnPilotNavStatus", "TurnPilotRoute", "NoSuchKey"]}, 2.0)
    replies["params.set refused"] = phone.rpc(4, "params.set", {"values": {"TurnPilotNavStatus": {"v": 1}}}, 2.0)
    replies["telemetry.subscribe"] = phone.rpc(5, "telemetry.subscribe", {"topics": {"trip": {"hz": 1}, "driving": {"hz": 1}}},
                                               2.0)
    tracker = TripTracker(boot_token="0badc0de", wall=lambda: inputs["wall"] + 0.25, is_metric=lambda: False)
    tracker.update(10.0, started=True, status="engaged", v_ego=0.0, a_ego=0.0, lat=0.0101, lng=0.0202, bearing_deg=219.0)
    tracker.update(10.5, started=True, status="engaged", v_ego=12.0, a_ego=0.2, lat=0.01, lng=0.0201, bearing_deg=219.0)
    hub.update_topic("trip", tracker.snapshot(), force_push=True)
    hub.update_topic("driving", {"v_ego": 12.0, "a_ego": 0.2, "v_cruise": 72.0, "status": "engaged", "gas_pressed": False,
                                 "brake_pressed": False, "steering_pressed": False})
    rec.route(engine.drain_telemetry(11.0))
    telemetry = [json.loads(phone.pop_record(s.TELEMETRY)) for _ in range(len(phone.inbox))]
    connected_after_pair = engine.connected()
    rec.log.append({"dir": "car", "event": "phone leaves (BLE disconnect)"})
    engine.on_disconnect(phone.device)

    # resume on a new connection
    again = GoldenPhone(rec, DEVICE, inputs["link_id_resume"], inputs["mtu"], phone_static, phone_key, inputs["phone_name"])
    car_static_pub = bytes.fromhex(phone.values["car_static_pub"])
    again.resume(car_static_pub, X25519PrivateKey.from_private_bytes(bytes.fromhex(inputs["phone_noise_e"])), 20.0)
    replies["phones.list"] = again.rpc(1, "phones.list", {}, 20.0)
    connected_after_resume = engine.connected()

  return {"inputs": inputs, "pairing_values": phone.values, "resume_values": again.values, "replies": replies,
          "telemetry": telemetry, "connected_after_pair": connected_after_pair,
          "connected_after_resume": connected_after_resume, "transcript": rec.log}


def primitives() -> dict:
  out: dict = {}
  out["lv_prefix"] = {str(n): h(cpace.lv(bytes(n))[:len(cpace.lv(bytes(n))) - n]) for n in (0, 1, 127, 128, 300)}
  sid = seed("primitive sid", 24)
  prs = b"31415926"
  out["cpace"] = {"ci": cpace.CI.decode(), "dsi": cpace.DSI.decode(), "prs": prs.decode(), "sid": h(sid),
                  "gen_str_sha512": h(hashlib.sha512(cpace.lv(cpace.DSI) + cpace.lv(prs) + cpace.lv(bytes(109)) +
                                                     cpace.lv(cpace.CI) + cpace.lv(sid)).digest()),
                  "generator": h(cpace.generator(prs, cpace.CI, sid))}
  ad_a, ad_b = bytes([1]), bytes([1, 1]) + sid
  a = cpace.Cpace(True, prs, sid, ad_a, ad_b, scalar=seed("prim a"))
  b = cpace.Cpace(False, prs, sid, ad_a, ad_b, scalar=seed("prim b"))
  isk = a.isk(b.public)
  assert isk == b.isk(a.public)
  k = X25519PrivateKey.from_private_bytes(seed("prim a")).exchange(X25519PublicKey.from_public_bytes(b.public))
  out["cpace"].update({"ad_a": h(ad_a), "ad_b": h(ad_b), "scalar_a": h(seed("prim a")), "scalar_b": h(seed("prim b")),
                       "ya": h(a.public), "yb": h(b.public), "K": h(k), "isk": h(isk), "ta": h(a.tag(isk)), "tb": h(b.tag(isk))})
  p2c, c2p, check = link.session_keys(isk, sid)
  out["session_keys"] = {"isk": h(isk), "salt_sid": h(sid), "info": link.KEYS_INFO.decode(), "p2c": h(p2c), "c2p": h(c2p),
                         "check": check}
  key, lid = seed("record key"), 0x1234
  recs = link.Records(key, bytes(32), lid)
  out["records"] = {"key": h(key), "link_id": lid, "aad": h(bytes([0x20]) + lid.to_bytes(2, "big")),
                    "seal": [{"n": i, "inner": h(bytes([0x40, i])), "record": h(recs.seal(bytes([0x40, i])))} for i in range(3)]}
  rk = link._rekey(key)
  n = link.REKEY_INTERVAL
  direct = bytes([0x20]) + ChaCha20Poly1305(rk).encrypt(link._nonce(n), b"\x40x", bytes([0x20]) + lid.to_bytes(2, "big"))
  slow = link.Records(key, bytes(32), lid)
  for _ in range(n):
    slow.seal(b"\x40-")
  assert slow.seal(b"\x40x") == direct
  out["records"]["rekey"] = {"rekeyed_key": h(rk), "n": n, "nonce": h(link._nonce(n)), "inner": h(b"\x40x"), "record": h(direct),
                             "rule": "before sealing or opening record n, if n > 0 and n % 65536 == 0: key = rekey(key)"}
  si, sr = X25519PrivateKey.from_private_bytes(seed("noise si")), X25519PrivateKey.from_private_bytes(seed("noise sr"))
  ei, er = X25519PrivateKey.from_private_bytes(seed("noise ei")), X25519PrivateKey.from_private_bytes(seed("noise er"))
  ini = noise.KKHandshake(True, si, sr.public_key().public_bytes_raw(), e=ei)
  res = noise.KKHandshake(False, sr, si.public_key().public_bytes_raw(), e=er)
  m1 = ini.write(b"\x01")
  assert res.read(m1) == b"\x01"
  m2 = res.write(b"\x01")
  assert ini.read(m2) == b"\x01"
  k1, k2 = ini.split()
  out["noise_kk"] = {"protocol": noise.PROTOCOL.decode(), "prologue": noise.PROLOGUE.decode(),
                     "phone_static": h(seed("noise si")), "car_static": h(seed("noise sr")), "phone_e": h(seed("noise ei")),
                     "car_e": h(seed("noise er")), "msg1": h(m1), "msg2": h(m2), "h": h(ini._h),
                     "phone_send_k1": h(k1), "phone_recv_k2": h(k2)}
  msg = bytes(i % 251 for i in range(600))
  out["framing"] = {"message_sha256": h(hashlib.sha256(msg).digest()), "message": "bytes(i % 251 for i in range(600))",
                    "link_id": 0x1234,
                    "by_mtu": {str(m): [h(f) for f in link.frames(msg, 0x1234, m - 3)] for m in (23, 247, 517)}}
  th = seed("th")
  spki_bytes = bytes.fromhex("3059301306072a8648ce3d020106082a8648ce3d03010703420004") + bytes(64)
  out["signed_bytes"] = {"th": h(th), "spki": h(spki_bytes), "static": h(seed("static")),
                         "D": h(link.signed_bytes("D", th, spki_bytes, seed("static"))),
                         "P": h(link.signed_bytes("P", th, spki_bytes, seed("static")))}
  return out


def render() -> dict[str, bytes]:
  """The three files, byte for byte as write() stores them."""
  out = {f"golden_{kind}.json": (json.dumps(run(kind), indent=1, sort_keys=False) + "\n").encode() for kind in ("rsa", "ec")}
  out["primitives.json"] = (json.dumps(primitives(), indent=1) + "\n").encode()
  return out


def write(outdir: Path) -> dict[str, str]:
  outdir.mkdir(parents=True, exist_ok=True)
  digests = {}
  for name, data in render().items():
    (outdir / name).write_bytes(data)
    digests[name] = hashlib.sha256(data).hexdigest()
  return digests


def main(argv: list[str]) -> int:
  outdir = Path(argv[0]) if argv else FIXTURES
  for name, digest in write(outdir).items():
    print(name, digest)
  return 0


if __name__ == "__main__":
  sys.exit(main(sys.argv[1:]))
