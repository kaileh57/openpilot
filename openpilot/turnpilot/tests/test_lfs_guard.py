"""Ship guards for the device build.

LFS: the fork pushes with GIT_LFS_SKIP_PUSH=1, so a new LFS object never reaches sunnypilot's bucket. The installer and the
updater both run ./tools/lfs.sh pull (lfs.py), which fetches every pointer in the index from that bucket and aborts the
install or update when one is missing. So no LFS path may differ from the sunnypilot base 88990b7f7: an LFS-tracked path
(filter=lfs at that commit) or any blob that parses as a pointer (lfs.py finds pointers by content, not by attribute) must
carry the base's exact mode and blob. New binary assets go in a directory whose own .gitattributes opts out of LFS, as
openpilot/turnpilot/assets/sounds/.gitattributes does. HEAD and the index are both checked, so a staged file fails before it
is committed. The base commit must be present (it is in a development clone); a shallow or device checkout without it
skips with a message. Only local git objects are read: GIT_NO_LAZY_FETCH=1, no network.

Brand: the device says "turnpilot" (lowercase, like sunnypilot's own wordmark) on the comma four home title, the comma 3X
home header and the screensaver, plus the comma four offroad page, the startup alert and the update alert. The comma 3X
pairing screen names the companion app, not the sunnylink app. The companion app cannot scan a QR code (its pairing sheet,
Pair comma, takes the typed code), so both pairing screens say to type the code in the app; the QR stays drawn. version.h,
the Bluetooth alias, params, onboarding and terms text and alerts_offroad.json keep sunnypilot's text.
"""
import os
import re
import subprocess
import tempfile
import unittest
from pathlib import Path

BASE = "88990b7f73005f5ab01b7699382b2ef2b581fa55"  # sunnypilot master-dev 88990b7f7, the fork base
ROOT = Path(__file__).resolve().parents[3]
POINTER_VERSION = "https://git-lfs.github.com/spec/v1"
POINTER_RE = re.compile(rb"\Aversion " + re.escape(POINTER_VERSION.encode()) + rb"\noid sha256:([0-9a-f]{64})\nsize ([0-9]+)\n\Z")  # lfs.py:26
POINTER_MAX = 1024  # lfs.py cat_small: larger blobs are never read as pointers
INDEX = None  # entries() of the index instead of a commit


def git(cwd: Path, *args: str, stdin: bytes | None = None, env: dict | None = None) -> bytes:
  run_env = {**os.environ, "GIT_NO_LAZY_FETCH": "1", **(env or {})}
  return subprocess.run(["git", *args], cwd=cwd, input=stdin, capture_output=True, check=True, env=run_env).stdout


def base_present(cwd: Path, base: str = BASE) -> bool:
  """True when `base` is a commit in this clone. False only when the object is truly absent: not a git checkout, or a
  shallow or device clone without it."""
  if subprocess.run(["git", "rev-parse", "--git-dir"], cwd=cwd, capture_output=True).returncode != 0:
    return False
  run_env = {**os.environ, "GIT_NO_LAZY_FETCH": "1"}
  return subprocess.run(["git", "cat-file", "-e", f"{base}^{{commit}}"], cwd=cwd, capture_output=True, env=run_env).returncode == 0


def entries(cwd: Path, ref: str | None, env: dict | None = None) -> dict[str, tuple[str, str]]:
  """path -> (mode, blob id) for every blob in commit `ref`, or in the index when ref is INDEX. Submodules are left out."""
  out: dict[str, tuple[str, str]] = {}
  if ref is INDEX:
    for entry in filter(None, git(cwd, "ls-files", "--stage", "-z", env=env).split(b"\0")):
      meta, path = entry.split(b"\t", 1)
      mode, oid, _stage = meta.split()
      if mode != b"160000":
        out[path.decode(errors="surrogateescape")] = (mode.decode(), oid.decode())
    return out
  for entry in filter(None, git(cwd, "ls-tree", "-r", "-z", "--full-tree", ref, env=env).split(b"\0")):
    meta, path = entry.split(b"\t", 1)
    mode, kind, oid = meta.split()
    if kind == b"blob":
      out[path.decode(errors="surrogateescape")] = (mode.decode(), oid.decode())
  return out


def lfs_tracked(cwd: Path, ref: str | None, paths: list[str], env: dict | None = None) -> set[str]:
  """The paths whose filter attribute is lfs, read from the .gitattributes files of `ref` (or of the index)."""
  if not paths:
    return set()
  source = ["--cached"] if ref is INDEX else [f"--source={ref}"]
  out = git(cwd, "check-attr", *source, "-z", "--stdin", "filter", stdin=("\0".join(paths) + "\0").encode(), env=env)
  fields = out.split(b"\0")
  return {fields[i].decode(errors="surrogateescape") for i in range(0, len(fields) - 2, 3) if fields[i + 2] == b"lfs"}


def pointers(cwd: Path, blobs: set[str], env: dict | None = None) -> tuple[set[str], set[str]]:
  """(blobs that parse as LFS pointers, blobs missing from the local object store)."""
  if not blobs:
    return set(), set()
  checked = git(cwd, "cat-file", "--batch-check=%(objectname) %(objecttype) %(objectsize)", stdin=("\n".join(blobs) + "\n").encode(),
                env=env).decode().splitlines()
  missing = {line.split()[0] for line in checked if line.endswith(" missing")}
  small = [f[0] for f in (line.split() for line in checked) if len(f) == 3 and f[1] == "blob" and int(f[2]) <= POINTER_MAX]
  found: set[str] = set()
  if small:
    data = git(cwd, "cat-file", "--batch", stdin=("\n".join(small) + "\n").encode(), env=env)
    pos = 0
    for _ in small:
      header_end = data.index(b"\n", pos)
      oid, _kind, size = data[pos:header_end].split()
      body = data[header_end + 1:header_end + 1 + int(size)]
      pos = header_end + 1 + int(size) + 1
      if POINTER_RE.match(body):
        found.add(oid.decode())
  return found, missing


def lfs_drift(cwd: Path, ref: str | None = "HEAD", base: str = BASE, env: dict | None = None) -> list[str]:
  """Every LFS path at `ref` (or in the index) whose mode or blob differs from `base`, with the reason. Empty when nothing
  new would have to come from the LFS bucket."""
  head = entries(cwd, ref, env)
  old = entries(cwd, base, env)
  tracked = lfs_tracked(cwd, ref, sorted(head), env)
  changed = {path for path, entry in head.items() if old.get(path) != entry}
  pointer_blobs, missing = pointers(cwd, {head[path][1] for path in changed}, env)
  problems = []
  for path in sorted(changed):
    mode, oid = head[path]
    where = "absent at base" if path not in old else f"base has {old[path][0]} {old[path][1][:10]}"
    if oid in missing:
      problems.append(f"{path}: blob {oid[:10]} is not in the local object store, so it cannot be checked ({where})")
    elif path in tracked:
      problems.append(f"{path}: LFS-tracked (filter=lfs), {mode} {oid[:10]}, {where}")
    elif oid in pointer_blobs:
      problems.append(f"{path}: an LFS pointer outside LFS attributes, {mode} {oid[:10]}, {where}")
  return problems


GUIDANCE = " ".join((
  "A new or changed LFS object would never reach sunnypilot's bucket (the fork pushes with GIT_LFS_SKIP_PUSH=1),",
  "and lfs.py pull would then abort the install and every update on the device. Put new binary assets in a directory",
  "with its own .gitattributes ('*.png -filter -diff -merge -text', as openpilot/turnpilot/assets/sounds does),",
  "or restore the base file.",
))


class TestLfsShipGuard(unittest.TestCase):
  def setUp(self):
    if not base_present(ROOT):
      self.skipTest(" ".join((f"sunnypilot base {BASE[:9]} is not in this clone (shallow or device checkout),",
                              f"so LFS drift cannot be checked here; run it in a development clone, or fetch it: git fetch upstream {BASE}")))

  def test_head_ships_no_new_lfs_object(self):
    problems = lfs_drift(ROOT, "HEAD")
    self.assertEqual(problems, [], "LFS drift at HEAD:\n  " + "\n  ".join(problems) + "\n" + GUIDANCE)

  def test_index_ships_no_new_lfs_object(self):
    problems = lfs_drift(ROOT, INDEX)
    self.assertEqual(problems, [], "LFS drift in the index (staged):\n  " + "\n  ".join(problems) + "\n" + GUIDANCE)


class TestPointerFormat(unittest.TestCase):
  def test_pointer_format_matches_lfs_py(self):
    # the guard reads pointers the way the device's LFS client does
    source = (ROOT / "lfs.py").read_text()
    self.assertIn(f'POINTER_VERSION = "{POINTER_VERSION}"', source)
    self.assertIn(r'rb"\noid sha256:([0-9a-f]{64})\nsize ([0-9]+)\n\Z"', source)
    self.assertIn("int(line.split()[2]) <= 1024", source)


def pointer_bytes(seed: str, size: int = 123) -> bytes:
  oid = (seed * 64)[:64]
  return f"version {POINTER_VERSION}\noid sha256:{oid}\nsize {size}\n".encode()


class TestLfsDriftDetects(unittest.TestCase):
  """lfs_drift on a throwaway repository: it flags each way a new LFS object can ship and passes the opt-out."""

  def setUp(self):
    self.tmp = tempfile.TemporaryDirectory()
    self.repo = Path(self.tmp.name)
    # no global or system config: the user's lfs filter (filter.lfs.required) must not run on these commits
    self.env = {"GIT_CONFIG_GLOBAL": os.devnull, "GIT_CONFIG_NOSYSTEM": "1", "GIT_AUTHOR_NAME": "t", "GIT_AUTHOR_EMAIL": "t@t",
                "GIT_COMMITTER_NAME": "t", "GIT_COMMITTER_EMAIL": "t@t"}
    git(self.repo, "init", "-q", env=self.env)

  def tearDown(self):
    self.tmp.cleanup()

  def write(self, path: str, data: bytes) -> None:
    (self.repo / path).parent.mkdir(parents=True, exist_ok=True)
    (self.repo / path).write_bytes(data)

  def commit(self) -> str:
    git(self.repo, "add", "-A", env=self.env)
    git(self.repo, "commit", "-q", "-m", "c", env=self.env)
    return git(self.repo, "rev-parse", "HEAD", env=self.env).decode().strip()

  def test_flags_new_changed_and_stray_pointers(self):
    self.write(".gitattributes", b"*.png filter=lfs diff=lfs merge=lfs -text\n")
    self.write("art/kept.png", pointer_bytes("a"))
    self.write("art/changed.png", pointer_bytes("b"))
    self.write("readme.txt", b"hello\n")
    base = self.commit()
    self.assertEqual(lfs_drift(self.repo, "HEAD", base, self.env), [])

    self.write("art/changed.png", pointer_bytes("c"))  # a different object behind the same path
    self.write("art/new.png", pointer_bytes("d"))  # a new LFS object
    self.write("art/raw.png", b"\x89PNG not a pointer")  # tracked by LFS, committed raw: the next LFS-enabled commit converts it
    self.write("data/stray.bin", pointer_bytes("e"))  # a pointer under no LFS attribute: lfs.py pull still fetches it
    self.write("readme.txt", b"hello again\n")  # ordinary text: fine
    self.write("optout/.gitattributes", b"*.png -filter -diff -merge -text\n")
    self.write("optout/icon.png", b"\x89PNG kept in git")  # the sounds/.gitattributes pattern: fine
    self.commit()

    problems = lfs_drift(self.repo, "HEAD", base, self.env)
    flagged = sorted(p.split(":", 1)[0] for p in problems)
    self.assertEqual(flagged, ["art/changed.png", "art/new.png", "art/raw.png", "data/stray.bin"], problems)
    self.assertIn("absent at base", next(p for p in problems if p.startswith("art/new.png")))
    self.assertIn("outside LFS attributes", next(p for p in problems if p.startswith("data/stray.bin")))

  def test_index_is_checked_before_commit(self):
    self.write(".gitattributes", b"*.png filter=lfs diff=lfs merge=lfs -text\n")
    base = self.commit()
    self.write("staged.png", pointer_bytes("f"))
    git(self.repo, "add", "staged.png", env=self.env)
    self.assertEqual(lfs_drift(self.repo, "HEAD", base, self.env), [])
    self.assertEqual([p.split(":", 1)[0] for p in lfs_drift(self.repo, INDEX, base, self.env)], ["staged.png"])

  def test_mode_change_is_flagged(self):
    self.write(".gitattributes", b"*.png filter=lfs diff=lfs merge=lfs -text\n")
    self.write("a.png", pointer_bytes("a"))
    base = self.commit()
    os.chmod(self.repo / "a.png", 0o755)
    self.commit()
    self.assertEqual([p.split(":", 1)[0] for p in lfs_drift(self.repo, "HEAD", base, self.env)], ["a.png"])

  def test_absent_base_is_reported_absent(self):
    self.write("a.txt", b"a\n")
    head = self.commit()
    self.assertTrue(base_present(self.repo, head))
    self.assertFalse(base_present(self.repo, BASE))  # a clone without the base commit
    with tempfile.TemporaryDirectory() as plain:
      self.assertFalse(base_present(Path(plain), BASE))  # not a git checkout at all


# file -> (text that must be there, text that must be gone)
BRAND = {
  "openpilot/selfdrive/ui/sunnypilot/mici/layouts/home.py": ('UnifiedLabel("turnpilot", font_size=88', 'UnifiedLabel("sunnypilot"'),
  "openpilot/selfdrive/ui/sunnypilot/layouts/home.py": ('brand = "turnpilot"', 'brand = "sunnypilot"'),
  "openpilot/system/ui/sunnypilot/widgets/screen_saver.py": ('self.text = "turnpilot"', 'self.text = "sunnypilot"'),
  "openpilot/selfdrive/ui/onroad/alert_renderer.py": ('tr("turnpilot Unavailable")', 'tr("sunnypilot Unavailable")'),
  "openpilot/selfdrive/ui/mici/layouts/offroad_alerts.py": ('f"turnpilot {parts[0]} ({parts[3]}) is ready to install. "', 'f"sunnypilot {parts[0]}'),
  "openpilot/selfdrive/ui/sunnypilot/layouts/settings/connect_phone.py": ('tr("Open the companion app and tap Pair comma")',
                                                                         'Open the sunnylink app'),
}
OFFROAD_PAGE = "openpilot/selfdrive/ui/mici/onroad/augmented_road_view.py"
# pairing screen -> (text that must be there, text that must be gone)
PAIRING = {
  "openpilot/selfdrive/ui/sunnypilot/layouts/settings/connect_phone.py": (
    ['tr("Type {} in the app").format(format_code(int(window["code"]))) if window else tr("Type the code in the app")'],
    ["Scan the QR code"]),
  # comma four title right of the QR: "type in app" is 247 px in Inter Bold 48, so it fits on one line in the 264 px
  # there (536 - 8 - 240 - 24); "scan or type" (276 px) wrapped to two
  "openpilot/selfdrive/ui/sunnypilot/mici/layouts/connect_phone.py": (['tr("type in app") if show_code else tr("connect phone")'],
                                                                      ["scan or type"]),
}
SCAN_COPY = re.compile(r'tr(_noop)?\("[^"]*\bscan', re.IGNORECASE)  # a translated string telling the owner to scan


class TestDeviceBrand(unittest.TestCase):
  def test_brand_literals(self):
    for path, (wanted, gone) in BRAND.items():
      with self.subTest(path=path):
        source = (ROOT / path).read_text()
        self.assertIn(wanted, source)
        self.assertNotIn(gone, source)

  def test_offroad_page(self):
    source = (ROOT / OFFROAD_PAGE).read_text()
    self.assertEqual(source.count('"to use turnpilot"'), 2)
    self.assertIn('set_text("turnpilot starting")', source)
    self.assertIn('set_text("turnpilot can\'t start")', source)
    for gone in ('"to use sunnypilot"', '"openpilot starting"', '"openpilot can\'t start"'):
      self.assertNotIn(gone, source)

  def test_pairing_copy_matches_the_app(self):
    for path, (wanted, gone) in PAIRING.items():
      with self.subTest(path=path):
        source = (ROOT / path).read_text()
        for text in wanted:
          self.assertIn(text, source)
        for text in gone:
          self.assertNotIn(text, source)
        self.assertNotRegex(source, SCAN_COPY)

  def test_brand_is_lowercase_everywhere(self):
    # the owner typed "turnpilot", and sunnypilot's own device wordmark is lowercase
    for path in [*BRAND, OFFROAD_PAGE]:
      with self.subTest(path=path):
        self.assertNotRegex((ROOT / path).read_text(), r"TurnPilot|TURNPILOT|Turnpilot")


if __name__ == "__main__":
  unittest.main()
