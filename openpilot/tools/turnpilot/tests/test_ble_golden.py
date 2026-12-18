"""The BLE golden vectors (tests/fixtures/ble/, docs/turnpilot/BLE_PHONE.md section 11) against the real car.

- TestGoldenVectors: regenerating the vectors gives the stored files byte for byte, and the stored phone->car frames still
  pair and resume on sunnypilot's real session.Engine.
- TestSpecClient: an independent phone written from BLE_PHONE.md with only the primitives a Kotlin app has (SHA-2, HMAC,
  X25519 on a raw u-coordinate, ChaCha20-Poly1305, ECDSA/RSA). Its code calls none of the car's protocol modules (cpace,
  noise, link): it checks primitives.json, reproduces every phone->car frame of both golden files, and pairs, resumes and
  hits the size cap live against the real Engine.
"""
import base64
import hashlib
import hmac
import json
import os
import subprocess
import tempfile
from pathlib import Path
from unittest import mock

from cryptography.exceptions import InvalidSignature
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec, padding, rsa
from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey, X25519PublicKey
from cryptography.hazmat.primitives.ciphers.aead import ChaCha20Poly1305

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.system.ble import connect_phone as cp, session as s
from openpilot.tools.turnpilot import ble_golden

FIXTURES = ble_golden.FIXTURES
GOLDEN = ("golden_rsa.json", "golden_ec.json")


def load(name: str) -> dict:
  return json.loads((FIXTURES / name).read_text())


class TestGoldenVectors(OpenpilotTestCase):
  def test_regenerated_vectors_are_byte_identical(self):
    with tempfile.TemporaryDirectory() as tmp:
      ble_golden.write(Path(tmp))
      for name in ble_golden.OUTPUTS:
        with self.subTest(name=name):
          # on a mismatch: python -m openpilot.tools.turnpilot.ble_golden, then review the diff and BLE_PHONE.md together
          self.assertEqual((Path(tmp) / name).read_bytes(), (FIXTURES / name).read_bytes(), name)

  def test_regenerates_from_the_committed_files_only(self):
    """A fresh clone holds the three JSON files and the README, nothing else: no key file (.gitignore drops *.pem)."""
    with tempfile.TemporaryDirectory() as clone, tempfile.TemporaryDirectory() as out:
      for name in (*ble_golden.OUTPUTS, "README.md"):
        (Path(clone) / name).write_bytes((FIXTURES / name).read_bytes())
      with mock.patch.object(ble_golden, "FIXTURES", Path(clone)):
        ble_golden.write(Path(out))
      for name in ble_golden.OUTPUTS:
        with self.subTest(name=name):
          self.assertEqual((Path(out) / name).read_bytes(), (FIXTURES / name).read_bytes(), name)

  def test_git_ignores_no_fixture_file(self):
    if subprocess.run(["git", "rev-parse", "--git-dir"], cwd=FIXTURES, capture_output=True).returncode != 0:
      self.skipTest("not a git checkout")
    names = sorted(p.name for p in FIXTURES.iterdir() if p.is_file())
    ignored = subprocess.run(["git", "check-ignore", "--", *names], cwd=FIXTURES, capture_output=True, text=True)
    self.assertEqual(ignored.returncode, 1, f"git would not commit: {ignored.stdout.split()} {ignored.stderr}")

  def test_fixture_identities_are_the_ones_in_the_vectors(self):
    for kind in ("rsa", "ec"):
      with self.subTest(kind=kind):
        inputs = load(f"golden_{kind}.json")["inputs"]
        key = ble_golden.identity(kind)
        self.assertEqual(ble_golden.pem(key), inputs["car_identity_pem"])
        self.assertEqual(ble_golden.spki(key).hex(), inputs["car_identity_spki"])
        qr = unb64u(inputs["qr_text"].split(":", 1)[1])
        self.assertEqual(qr[4:36], hashlib.sha256(ble_golden.spki(key)).digest())  # the key hash the phone checks
    # the EC identity comes from its documented seed, not from a stored key
    scalar = int.from_bytes(hashlib.sha256(b"golden:car identity p256").digest(), "big") % 2**255
    self.assertEqual(ble_golden.identity("ec").private_numbers().private_value, scalar)
    self.assertFalse(list(FIXTURES.glob("*.pem")))

  def test_stored_phone_frames_pair_and_resume_on_the_real_engine(self):
    for name in GOLDEN:
      with self.subTest(name=name):
        self.replay_through_engine(load(name))

  def replay_through_engine(self, golden: dict):
    """Feed the stored phone->car frames to a fresh Engine that draws the vector's car-side values. The car signs with the real
    link.sign, so an EC identity's DEVICE_KEYS bytes differ from the vector; nothing the phone sends depends on them."""
    inputs, pairing = golden["inputs"], golden["pairing_values"]
    phone_keys = json.loads(pairing["phone_keys_body"])
    now = 0.0
    with ble_golden.car(inputs, deterministic_sign=False) as c:
      engine = c.engine

      def no_disconnect(actions, step: str):
        self.assertEqual([data for kind, data in actions if kind == "disconnect"], [], step)
        return actions

      for e in golden["transcript"]:
        if e["dir"] == "phone->car":
          for frame in e["frames"]:
            no_disconnect(engine.on_write(ble_golden.DEVICE, bytes.fromhex(frame), inputs["mtu"], now), e["note"])
        elif e["dir"] == "car" and e["event"].startswith("owner taps Allow"):
          prompt = engine.prompt()
          self.assertIsNotNone(prompt)
          self.assertEqual(prompt["check"], f"{pairing['check'][:3]} {pairing['check'][3:]}")
          now = 1.0
          self.assertTrue(no_disconnect(engine.answer(True, now), "Allow"))
        elif e["dir"] == "car" and e["event"].startswith("grant saved"):
          saved = c.params.data["SunnylinkLocalBleGrants"]
          self.assertEqual([(g["spki"], g["static"], g["name"]) for g in saved],
                           [(phone_keys["spki"], phone_keys["static"], inputs["phone_name"])])
          self.assertEqual(engine.connected(), 1)
          self.assertFalse(c.window.active)  # closed with reason granted
        elif e["dir"] == "car" and e["event"].startswith("phone leaves"):
          self.assertEqual(engine.connected(), golden["connected_after_pair"])
          engine.on_disconnect(ble_golden.DEVICE)
          self.assertEqual(engine.connected(), 0)
          now = 20.0
        elif e["dir"] == "car":
          self.fail(f"unexpected car event in the vector: {e}")
      # the resumed link counts once its first record (phones.list) arrived
      self.assertEqual(engine.connected(), golden["connected_after_resume"])
      self.assertEqual(engine.connected(), 1)
      self.assertEqual(len(c.params.data["SunnylinkLocalBleGrants"]), 1)


# ---- an independent phone, from docs/turnpilot/BLE_PHONE.md only ----
PROTO = 0x01
CONNECT_START, CONNECT_WINDOW, PAKE_A, PAKE_B, CONFIRM_A, CONFIRM_B = 0x01, 0x02, 0x03, 0x04, 0x05, 0x06
RESUME_1, RESUME_2, ERROR = 0x10, 0x11, 0x7F
RECORD = 0x20
DECISION, DEVICE_KEYS, PHONE_KEYS, GRANT_RESULT, RPC, TELEMETRY = 0x30, 0x31, 0x32, 0x33, 0x40, 0x60
MORE = 0x01
PRE_SESSION_CAP, SESSION_CAP = 1024, 65536
REKEY_INTERVAL = 65536
CI = b"sunnylink-ble-connect-v1"
DSI = b"CPace255"
KEYS_INFO = b"sunnylink-ble-connect-v1 keys"
SIGNED_TAG = b"sunnylink-ble-keys-v1\x00"
NOISE_NAME = b"Noise_KK_25519_ChaChaPoly_SHA256"
NOISE_PROLOGUE = b"sunnylink-ble-v1"
P = 2**255 - 19
A = 486662
MAX_RPC_BODY = 65518


class ProtocolError(Exception):
  pass


def x25519(scalar: bytes, u: bytes) -> bytes:
  out = X25519PrivateKey.from_private_bytes(scalar).exchange(X25519PublicKey.from_public_bytes(u))
  if out == bytes(32):
    raise ProtocolError("all-zero X25519 output")
  return out


def x25519_base(scalar: bytes) -> bytes:
  return X25519PrivateKey.from_private_bytes(scalar).public_key().public_bytes_raw()


def nonce(n: int) -> bytes:
  return bytes(4) + n.to_bytes(8, "little")


def chacha_seal(key: bytes, n: int, plaintext: bytes, aad: bytes) -> bytes:
  return ChaCha20Poly1305(key).encrypt(nonce(n), plaintext, aad)


def chacha_open(key: bytes, n: int, ciphertext: bytes, aad: bytes) -> bytes:
  return ChaCha20Poly1305(key).decrypt(nonce(n), ciphertext, aad)


def hkdf_sha256(ikm: bytes, salt: bytes, info: bytes, length: int) -> bytes:
  prk = hmac.new(salt, ikm, hashlib.sha256).digest()
  out, t, i = b"", b"", 1
  while len(out) < length:
    t = hmac.new(prk, t + info + bytes([i]), hashlib.sha256).digest()
    out += t
    i += 1
  return out[:length]


def b64u(data: bytes) -> str:
  return base64.urlsafe_b64encode(data).rstrip(b"=").decode()


def unb64u(text: str) -> bytes:
  return base64.urlsafe_b64decode(text + "=" * (-len(text) % 4))


def compact(obj) -> bytes:
  return json.dumps(obj, separators=(",", ":"), ensure_ascii=False).encode()


def lv(data: bytes) -> bytes:
  n, out = len(data), bytearray()
  while True:
    byte = n & 0x7F
    n >>= 7
    out.append(byte | (0x80 if n else 0))
    if not n:
      return bytes(out) + data


def elligator2(u: int) -> int:
  # RFC 9380 section 6.7.1 simple form, curve25519, Z = 2 (the car runs the straight-line form of appendix G.2.1)
  tv1 = 2 * u * u % P
  if tv1 == P - 1:
    tv1 = 0
  x1 = (-A * pow(1 + tv1, P - 2, P)) % P
  gx1 = (x1 * x1 % P * x1 + A * x1 % P * x1 + x1) % P
  if pow(gx1, (P - 1) // 2, P) in (0, 1):
    return x1
  return (-x1 - A) % P


def cpace_generator(prs: bytes, sid: bytes) -> bytes:
  zpad = bytes(max(0, 128 - len(lv(prs)) - len(lv(DSI)) - 1))
  digest = hashlib.sha512(lv(DSI) + lv(prs) + lv(zpad) + lv(CI) + lv(sid)).digest()
  u = int.from_bytes(digest[:32], "little") & ((1 << 255) - 1)
  return elligator2(u % P).to_bytes(32, "little")


def cpace_isk(sid: bytes, k: bytes, ya: bytes, ad_a: bytes, yb: bytes, ad_b: bytes) -> bytes:
  return hashlib.sha512(lv(DSI + b"_ISK") + lv(sid) + lv(k) + lv(ya) + lv(ad_a) + lv(yb) + lv(ad_b)).digest()


def cpace_tag(isk: bytes, sid: bytes, share: bytes, ad: bytes) -> bytes:
  mac_key = hashlib.sha512(b"CPaceMac" + sid + isk).digest()
  return hmac.new(mac_key, lv(share) + lv(ad), hashlib.sha512).digest()


def frames(message: bytes, link_id: int, mtu: int) -> list[bytes]:
  size = min(mtu - 3, 512) - 3
  chunks = [message[i:i + size] for i in range(0, len(message), size)]
  return [bytes([MORE if i < len(chunks) - 1 else 0]) + link_id.to_bytes(2, "big") + c for i, c in enumerate(chunks)]


class Reassembler:
  def __init__(self, link_id: int):
    self.link_id, self.cap, self.buf = link_id, PRE_SESSION_CAP, b""

  def feed(self, frame: bytes) -> bytes | None:
    if len(frame) < 3 or int.from_bytes(frame[1:3], "big") != self.link_id:
      return None  # another phone's frame: notifications reach every subscriber
    if len(frame) == 3 or frame[0] & ~MORE & 0xFF:
      raise ProtocolError("malformed frame")
    self.buf += frame[3:]
    if len(self.buf) > self.cap:
      raise ProtocolError("message over cap")
    if frame[0] & MORE:
      return None
    msg, self.buf = self.buf, b""
    return msg


def rekey(key: bytes) -> bytes:
  return chacha_seal(key, 2**64 - 1, bytes(32), b"")[:32]


class Records:
  def __init__(self, send_key: bytes, recv_key: bytes, link_id: int):
    self.send, self.recv = send_key, recv_key
    self.aad = bytes([RECORD]) + link_id.to_bytes(2, "big")
    self.ns = self.nr = 0

  def seal(self, inner: bytes) -> bytes:
    if self.ns and self.ns % REKEY_INTERVAL == 0:
      self.send = rekey(self.send)
    out = bytes([RECORD]) + chacha_seal(self.send, self.ns, inner, self.aad)
    self.ns += 1
    return out

  def open(self, record: bytes) -> bytes:
    if len(record) < 18 or record[0] != RECORD:
      raise ProtocolError("not a record")
    if self.nr and self.nr % REKEY_INTERVAL == 0:
      self.recv = rekey(self.recv)
    inner = chacha_open(self.recv, self.nr, record[1:], self.aad)
    self.nr += 1
    return inner


def noise_hkdf2(ck: bytes, ikm: bytes) -> tuple[bytes, bytes]:
  temp = hmac.new(ck, ikm, hashlib.sha256).digest()
  o1 = hmac.new(temp, b"\x01", hashlib.sha256).digest()
  return o1, hmac.new(temp, o1 + b"\x02", hashlib.sha256).digest()


class NoiseKKInitiator:
  def __init__(self, s_priv: bytes, rs: bytes, e_priv: bytes):
    self.s, self.rs, self.e = s_priv, rs, e_priv
    self.h = self.ck = NOISE_NAME  # exactly 32 bytes, so h starts as the name
    self.k = b""
    self.mix_hash(NOISE_PROLOGUE)
    self.mix_hash(x25519_base(s_priv))  # the initiator's (phone's) static first
    self.mix_hash(rs)

  def mix_hash(self, data: bytes):
    self.h = hashlib.sha256(self.h + data).digest()

  def mix_key(self, ikm: bytes):
    self.ck, self.k = noise_hkdf2(self.ck, ikm)

  def write1(self, payload: bytes) -> bytes:
    e_pub = x25519_base(self.e)
    self.mix_hash(e_pub)
    self.mix_key(x25519(self.e, self.rs))  # es
    self.mix_key(x25519(self.s, self.rs))  # ss
    ct = chacha_seal(self.k, 0, payload, self.h)
    self.mix_hash(ct)
    return e_pub + ct

  def read2(self, msg: bytes) -> bytes:
    re, ct = msg[:32], msg[32:]
    self.mix_hash(re)
    self.mix_key(x25519(self.e, re))  # ee
    self.mix_key(x25519(self.s, re))  # se
    pt = chacha_open(self.k, 0, ct, self.h)
    self.mix_hash(ct)
    return pt

  def split(self) -> tuple[bytes, bytes]:
    return noise_hkdf2(self.ck, b"")  # (phone send, phone receive)


def signed_bytes(role: bytes, th: bytes, spki: bytes, static: bytes) -> bytes:
  return SIGNED_TAG + role + th + hashlib.sha256(spki).digest() + static


def verify_device_sig(alg: str, spki: bytes, data: bytes, sig: bytes) -> bool:
  pub = serialization.load_der_public_key(spki)
  try:
    if alg == "RS256" and isinstance(pub, rsa.RSAPublicKey):
      pub.verify(sig, data, padding.PKCS1v15(), hashes.SHA256())
    elif alg == "ES256" and isinstance(pub, ec.EllipticCurvePublicKey):
      pub.verify(sig, data, ec.ECDSA(hashes.SHA256()))
    else:
      return False
  except InvalidSignature:
    return False
  return True


class SpecPhone:
  def __init__(self, transport, link_id: int, mtu: int, static_priv: bytes, p256, name: str):
    self.t, self.lid, self.mtu, self.static, self.p256, self.name = transport, link_id, mtu, static_priv, p256, name
    self.reasm = Reassembler(link_id)
    self.records: Records | None = None
    self.out: dict = {}

  def send(self, message: bytes):
    self.t.write(self, frames(message, self.lid, self.mtu))

  def recv(self) -> bytes:
    while True:
      msg = self.reasm.feed(self.t.next_frame(self))
      if msg is not None:
        return msg

  def recv_plain(self, typ: int) -> bytes:
    msg = self.recv()
    if msg[0] == ERROR:
      raise ProtocolError(f"car error {msg[1]}")
    if msg[0] != typ:
      raise ProtocolError(f"expected 0x{typ:02x}, got 0x{msg[0]:02x}")
    return msg[1:]

  def send_record(self, typ: int, body: bytes):
    assert self.records is not None
    self.send(self.records.seal(bytes([typ]) + body))

  def recv_record(self) -> tuple[int, bytes]:
    assert self.records is not None
    inner = self.records.open(self.recv())
    return inner[0], inner[1:]

  def pair(self, prs: bytes, cpace_scalar: bytes, device_key_hash: bytes | None = None, qr_nonce: bytes | None = None,
           sign=None) -> int:
    self.send(bytes([CONNECT_START, PROTO]))
    wbody = self.recv_plain(CONNECT_WINDOW)
    if len(wbody) != 26 or wbody[0] != PROTO or wbody[1] != 1:
      raise ProtocolError("bad CONNECT_WINDOW")
    sid = wbody[2:26]
    if qr_nonce is not None and sid[:8] != qr_nonce:
      raise ProtocolError("not the comma whose QR code was scanned")
    ya = x25519(cpace_scalar, cpace_generator(prs, sid))
    self.send(bytes([PAKE_A]) + ya)
    yb = self.recv_plain(PAKE_B)
    k = x25519(cpace_scalar, yb)
    ad_a, ad_b = bytes([PROTO]), wbody
    isk = cpace_isk(sid, k, ya, ad_a, yb, ad_b)
    ta = cpace_tag(isk, sid, ya, ad_a)
    self.send(bytes([CONFIRM_A]) + ta)
    tb = self.recv_plain(CONFIRM_B)
    if not hmac.compare_digest(tb, cpace_tag(isk, sid, yb, ad_b)):
      raise ProtocolError("car failed key confirmation")
    th = hashlib.sha256(ad_a + wbody + ya + yb + ta + tb).digest()
    okm = hkdf_sha256(isk, sid, KEYS_INFO, 68)
    self.records = Records(okm[:32], okm[32:64], self.lid)
    self.reasm.cap = SESSION_CAP
    self.out.update({"th": th.hex(), "isk": isk.hex(), "check": f"{int.from_bytes(okm[64:68], 'big') % 1_000_000:06d}"})
    typ, body = self.recv_record()  # the owner reads the check code and taps Allow
    if typ != DECISION or body != bytes([1]):
      raise ProtocolError(f"not allowed: {body.hex()}")
    typ, body = self.recv_record()
    if typ != DEVICE_KEYS:
      raise ProtocolError("expected DEVICE_KEYS")
    doc = json.loads(body)
    dspki, dstatic, dsig = unb64u(doc["spki"]), unb64u(doc["static"]), unb64u(doc["sig"])
    if device_key_hash is not None and hashlib.sha256(dspki).digest() != device_key_hash:
      raise ProtocolError("device key does not match the QR code")
    if doc.get("v") != 1 or len(dstatic) != 32 or not verify_device_sig(doc["alg"], dspki, signed_bytes(b"D", th, dspki, dstatic), dsig):
      raise ProtocolError("bad DEVICE_KEYS")
    own_spki = self.p256.public_key().public_bytes(serialization.Encoding.DER, serialization.PublicFormat.SubjectPublicKeyInfo)
    own_static = x25519_base(self.static)
    to_sign = signed_bytes(b"P", th, own_spki, own_static)
    sig = sign(to_sign) if sign else self.p256.sign(to_sign, ec.ECDSA(hashes.SHA256()))
    self.send_record(PHONE_KEYS, compact({"v": 1, "spki": b64u(own_spki), "alg": "ES256", "static": b64u(own_static),
                                          "id": {"name": self.name}, "sig": b64u(sig)}))
    typ, body = self.recv_record()
    if typ != GRANT_RESULT:
      raise ProtocolError("expected GRANT_RESULT")
    self.out["car_static"] = dstatic.hex()
    return body[0]

  def resume(self, car_static: bytes, e_priv: bytes):
    hs = NoiseKKInitiator(self.static, car_static, e_priv)
    self.send(bytes([RESUME_1]) + hs.write1(bytes([PROTO])))
    msg = self.recv()
    if msg[0] == ERROR:
      raise ProtocolError(f"car error {msg[1]}")
    if msg[0] != RESUME_2 or hs.read2(msg[1:]) != bytes([1]):
      raise ProtocolError("bad RESUME_2")
    send, recv = hs.split()
    self.records = Records(send, recv, self.lid)
    self.reasm.cap = SESSION_CAP
    self.out["noise_h"] = hs.h.hex()

  def rpc(self, rid: int, method: str, params: dict) -> dict:
    self.send_record(RPC, compact({"jsonrpc": "2.0", "id": rid, "method": method, "params": params}))
    while True:
      typ, body = self.recv_record()
      if typ == RPC:
        reply = json.loads(body)
        if reply.get("id") == rid:
          return reply
      elif typ == TELEMETRY:
        self.out.setdefault("telemetry", []).append(json.loads(body))


class ReplayCar:
  """The car side of a golden transcript: checks each phone write against the stored frames and hands back the car's."""

  def __init__(self, transcript: list[dict]):
    self.t = [e for e in transcript if e["dir"] == "phone->car" or "frame" in e]
    self.i = 0
    self.checked = 0

  def write(self, phone, frs: list[bytes]):
    e = self.t[self.i]
    if e["dir"] != "phone->car":
      raise AssertionError(f"the phone wrote but the car was due to send at {self.i}")
    if [f.hex() for f in frs] != e["frames"]:
      raise AssertionError(f"frame mismatch at {e['note']}")
    self.checked += len(frs)
    self.i += 1

  def next_frame(self, phone) -> bytes:
    e = self.t[self.i]
    if e["dir"] != "car->phone":
      raise AssertionError(f"the phone waits but was due to write at {self.i}: {e.get('note')}")
    self.i += 1
    return bytes.fromhex(e["frame"])


class LiveCar:
  """The real Engine as the peer; any disconnect is raised. The owner taps Allow when the car prompts."""

  def __init__(self, engine, device: str):
    self.engine, self.device, self.queue = engine, device, []

  def write(self, phone, frs: list[bytes]):
    for f in frs:
      self.route(self.engine.on_write(self.device, f, phone.mtu, 0.0))

  def route(self, actions):
    for kind, data in actions:
      if kind != "notify":
        raise ProtocolError(f"car disconnected {data}")
      self.queue.append(data)

  def next_frame(self, phone) -> bytes:
    if not self.queue and self.engine.prompt() is not None:
      self.route(self.engine.answer(True, 0.0))
    if not self.queue:
      raise ProtocolError("nothing from the car")
    return self.queue.pop(0)


class TestSpecClient(OpenpilotTestCase):
  def test_primitives(self):
    v, x = load("primitives.json"), bytes.fromhex
    for n, prefix in v["lv_prefix"].items():
      self.assertEqual(lv(bytes(int(n)))[:len(prefix) // 2].hex(), prefix, n)
    c = v["cpace"]
    self.assertEqual(cpace_generator(c["prs"].encode(), x(c["sid"])).hex(), c["generator"])
    ya, yb = x25519(x(c["scalar_a"]), x(c["generator"])), x25519(x(c["scalar_b"]), x(c["generator"]))
    self.assertEqual((ya.hex(), yb.hex()), (c["ya"], c["yb"]))
    k = x25519(x(c["scalar_a"]), yb)
    self.assertEqual(k.hex(), c["K"])
    isk = cpace_isk(x(c["sid"]), k, ya, x(c["ad_a"]), yb, x(c["ad_b"]))
    self.assertEqual(isk.hex(), c["isk"])
    self.assertEqual(cpace_tag(isk, x(c["sid"]), ya, x(c["ad_a"])).hex(), c["ta"])
    self.assertEqual(cpace_tag(isk, x(c["sid"]), yb, x(c["ad_b"])).hex(), c["tb"])
    sk = v["session_keys"]
    okm = hkdf_sha256(x(sk["isk"]), x(sk["salt_sid"]), sk["info"].encode(), 68)
    self.assertEqual((okm[:32].hex(), okm[32:64].hex(), f"{int.from_bytes(okm[64:68], 'big') % 1_000_000:06d}"),
                     (sk["p2c"], sk["c2p"], sk["check"]))
    r = v["records"]
    recs = Records(x(r["key"]), bytes(32), r["link_id"])
    for item in r["seal"]:
      self.assertEqual(recs.seal(x(item["inner"])).hex(), item["record"])
    rk = r["rekey"]
    self.assertEqual(rekey(x(r["key"])).hex(), rk["rekeyed_key"])
    recs = Records(x(r["key"]), bytes(32), r["link_id"])
    recs.ns = rk["n"]  # jump the counter: the rekey happens before sealing record n
    self.assertEqual(recs.seal(x(rk["inner"])).hex(), rk["record"])
    nk = v["noise_kk"]
    ini = NoiseKKInitiator(x(nk["phone_static"]), x25519_base(x(nk["car_static"])), x(nk["phone_e"]))
    self.assertEqual(ini.write1(b"\x01").hex(), nk["msg1"])
    self.assertEqual(ini.read2(x(nk["msg2"])), b"\x01")
    self.assertEqual(ini.h.hex(), nk["h"])
    self.assertEqual([key.hex() for key in ini.split()], [nk["phone_send_k1"], nk["phone_recv_k2"]])
    f = v["framing"]
    msg = bytes(i % 251 for i in range(600))
    self.assertEqual(hashlib.sha256(msg).hexdigest(), f["message_sha256"])
    for mtu, frs in f["by_mtu"].items():
      self.assertEqual([fr.hex() for fr in frames(msg, f["link_id"], int(mtu))], frs, mtu)
    sb = v["signed_bytes"]
    self.assertEqual(signed_bytes(b"D", x(sb["th"]), x(sb["spki"]), x(sb["static"])).hex(), sb["D"])
    self.assertEqual(signed_bytes(b"P", x(sb["th"]), x(sb["spki"]), x(sb["static"])).hex(), sb["P"])

  def test_replay_golden_files(self):
    for name in GOLDEN:
      with self.subTest(name=name):
        self.replay(load(name))

  def replay(self, g: dict):
    inp, pv = g["inputs"], g["pairing_values"]
    p256 = ec.derive_private_key(int(inp["phone_p256_scalar"], 16), ec.SECP256R1())
    car = ReplayCar(g["transcript"])
    qr = unb64u(inp["qr_text"].split(":", 1)[1])
    self.assertEqual(len(inp["qr_text"]), 64)
    self.assertEqual(qr[4:36], hashlib.sha256(bytes.fromhex(inp["car_identity_spki"])).digest())
    phone = SpecPhone(car, inp["link_id_pair"], inp["mtu"], bytes.fromhex(inp["phone_static_priv"]), p256, inp["phone_name"])
    prs = f"{int.from_bytes(qr[:4], 'big'):08d}".encode()
    self.assertEqual(prs.decode(), inp["prs"])
    result = phone.pair(prs, bytes.fromhex(inp["phone_cpace_scalar"]), device_key_hash=qr[4:36], qr_nonce=qr[36:44],
                        sign=lambda data: bytes.fromhex(pv["phone_sig"]))  # a Keystore signature is random: inject it
    self.assertEqual(result, 1)
    self.assertEqual((phone.out["check"], phone.out["th"], phone.out["isk"]), (pv["check"], pv["th"], pv["isk"]))
    route = {"v": 1, "id": "golden-1", "provider": "valhalla_osrm",
             "destination": {"lat": 0.0301, "lon": 0.0402, "name": "Test destination"}}
    hello = {"v": 1, "app": "commacompanion", "ver": "0.4.0", "link": "ble", "seq": 1, "ts_ms": inp["wall"] * 1000}
    replies = g["replies"]
    self.assertEqual(phone.rpc(1, "status.get", {}), replies["status.get"])
    self.assertEqual(phone.rpc(2, "params.set", {"values": {"TurnPilotPhone": hello, "NavigationEnabled": True, "TurnPilotRoute": route}}),
                     replies["params.set"])
    self.assertEqual(phone.rpc(3, "params.get", {"keys": ["TurnPilotNavStatus", "TurnPilotRoute", "NoSuchKey"]}), replies["params.get"])
    self.assertEqual(phone.rpc(4, "params.set", {"values": {"TurnPilotNavStatus": {"v": 1}}}), replies["params.set refused"])
    self.assertEqual(phone.rpc(5, "telemetry.subscribe", {"topics": {"trip": {"hz": 1}, "driving": {"hz": 1}}}),
                     replies["telemetry.subscribe"])
    self.assertEqual([json.loads(phone.recv_record()[1]) for _ in g["telemetry"]], g["telemetry"])
    again = SpecPhone(car, inp["link_id_resume"], inp["mtu"], bytes.fromhex(inp["phone_static_priv"]), p256, inp["phone_name"])
    again.resume(bytes.fromhex(phone.out["car_static"]), bytes.fromhex(inp["phone_noise_e"]))
    self.assertEqual(again.out["noise_h"], g["resume_values"]["noise_h"])
    self.assertEqual(again.rpc(1, "phones.list", {}), replies["phones.list"])
    self.assertEqual(car.i, len(car.t))  # every stored frame used, in order
    self.assertEqual(car.checked, sum(len(e["frames"]) for e in g["transcript"] if e["dir"] == "phone->car"))

  def test_live_pair_resume_and_size_cap(self, mocker):
    """Real randomness on both sides: pair, a params.set body of exactly MAX_RPC_BODY bytes, resume (counted only after its
    first record), then one byte over the cap disconnects the phone."""
    mocker.patch.object(cp.BaseApi, "get_key_pair", return_value=("RS256", load("golden_rsa.json")["inputs"]["car_identity_pem"], "unused"))
    params = ble_golden.MemParams({"DongleId": "dongle", "HardwareSerial": "serial", "BluetoothAllowed": True})
    window = cp.ConnectPhoneWindow()
    engine = s.Engine(params, window, wifi=lambda: None)
    window.open(0.0, 1)
    qr = unb64u(window.state()["qr"].split(":", 1)[1])
    p256 = ec.generate_private_key(ec.SECP256R1())
    static = os.urandom(32)
    phone = SpecPhone(LiveCar(engine, "/dev/live"), int.from_bytes(os.urandom(2), "big") | 1, 185, static, p256, "live phone")
    self.assertEqual(phone.pair(f"{int.from_bytes(qr[:4], 'big'):08d}".encode(), os.urandom(32), qr[4:36], qr[36:44]), 1)
    self.assertEqual(engine.connected(), 1)
    reply = phone.rpc(7, "params.set", {"values": {"TurnPilotRoute": {"v": 1, "cancel": True, "id": "x"}, "NavigationEnabled": True}})
    self.assertEqual(reply["result"], {"ok": ["TurnPilotRoute", "NavigationEnabled"]}, reply)
    pad = MAX_RPC_BODY - len(compact({"jsonrpc": "2.0", "id": 8, "method": "params.set", "params": {"values": {"TurnPilotRoute": {"v": 1, "gz": ""}}}}))
    big = {"v": 1, "gz": "A" * pad}
    self.assertEqual(len(compact({"jsonrpc": "2.0", "id": 8, "method": "params.set", "params": {"values": {"TurnPilotRoute": big}}})),
                     MAX_RPC_BODY)
    self.assertEqual(phone.rpc(8, "params.set", {"values": {"TurnPilotRoute": big}})["result"], {"ok": ["TurnPilotRoute"]})
    engine.on_disconnect("/dev/live")
    again = SpecPhone(LiveCar(engine, "/dev/live"), int.from_bytes(os.urandom(2), "big") | 1, 517, static, p256, "live phone")
    again.resume(bytes.fromhex(phone.out["car_static"]), os.urandom(32))
    self.assertEqual(engine.connected(), 0)  # "resumed" is pre-auth until the first record
    self.assertIs(again.rpc(1, "phones.list", {})["result"][0]["this"], True)
    self.assertEqual(engine.connected(), 1)
    template = compact({"jsonrpc": "2.0", "id": 9, "method": "x", "params": {"pad": ""}})
    body = compact({"jsonrpc": "2.0", "id": 9, "method": "x", "params": {"pad": "A" * (MAX_RPC_BODY + 1 - len(template))}})
    self.assertEqual(len(body), MAX_RPC_BODY + 1)
    assert again.records is not None
    with self.assertRaisesRegex(ProtocolError, "disconnected"):
      LiveCar(engine, "/dev/live").write(again, frames(again.records.seal(bytes([RPC]) + body), again.lid, 517))
