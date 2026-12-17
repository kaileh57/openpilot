import os
import tempfile
import unittest
from unittest import mock

from openpilot.tools.lib.file_downloader import cache_file_path
from openpilot.tools.lib.url_file import URLFile, hash_url
from openpilot.tools.turnpilot import offline

DEMO_SEGMENT = "5beb9b58bd12b691/0000010a--a51155e496/10"
UNCACHED = "https://commadata2.blob.core.windows.net/commadata2/0000000000000000/00000000--0000000000/0/rlog.zst"


class TestOffline(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.TemporaryDirectory()
    self.root = self.tmp.name + "/"
    env = mock.patch.dict(os.environ, {"COMMA_CACHE": self.tmp.name})
    env.start()
    self.addCleanup(env.stop)
    self.addCleanup(self.tmp.cleanup)
    self.addCleanup(offline.disable)

  def cache(self, url: str, data: bytes) -> None:
    with open(self.root + hash_url(url) + "_length", "w") as f:
      f.write(str(len(data)))
    with open(self.root + hash_url(url) + "_0.0", "wb") as f:
      f.write(data)

  def test_uncached_url_raises(self):
    with offline.offline():
      with self.assertRaises(offline.OfflineError):
        URLFile(UNCACHED).read()
      with self.assertRaises(offline.OfflineError):
        URLFile(UNCACHED).get_length_online()
    self.assertFalse(os.path.exists(self.root + hash_url(UNCACHED) + "_0.0"))
    self.assertFalse(os.path.exists(self.root + "manifest.txt"))

  def test_force_download_raises(self):
    with offline.offline(), mock.patch.dict(os.environ, {"DISABLE_FILEREADER_CACHE": "1"}):
      with self.assertRaises(offline.OfflineError):
        URLFile(UNCACHED).read()

  def test_cached_url_reads(self):
    url = offline.blob_url(DEMO_SEGMENT, "qlog.zst")
    self.cache(url, b"cached bytes")
    with offline.offline():
      self.assertEqual(URLFile(url).read(), b"cached bytes")

  def test_context_restores_and_nests(self):
    original = URLFile._request
    with offline.offline():
      self.assertTrue(offline.enabled())
      with offline.offline():
        self.assertTrue(offline.enabled())
      self.assertTrue(offline.enabled())
    self.assertFalse(offline.enabled())
    self.assertIs(URLFile._request, original)

  def test_enable_stays_on(self):
    offline.enable()
    with offline.offline():
      pass
    self.assertTrue(offline.enabled())
    with self.assertRaises(offline.OfflineError):
      URLFile(UNCACHED).read()

  def test_segment_names(self):
    want = ("5beb9b58bd12b691", "0000010a--a51155e496", 10)
    for name in (DEMO_SEGMENT, "5beb9b58bd12b691|0000010a--a51155e496--10", "5beb9b58bd12b691|0000010a--a51155e496/10"):
      self.assertEqual(offline.segment_parts(name), want)
    with self.assertRaises(ValueError):
      offline.segment_parts("5beb9b58bd12b691/0000010a--a51155e496")
    self.assertEqual(offline.blob_url(DEMO_SEGMENT, "fcamera.hevc"),
                     "https://commadata2.blob.core.windows.net/commadata2/5beb9b58bd12b691/0000010a--a51155e496/10/fcamera.hevc")
    self.assertEqual(offline.blob_url(DEMO_SEGMENT, "qlog.zst"),
                     "https://commadata2.blob.core.windows.net/qlog/5beb9b58bd12b691/0000010a--a51155e496/10/qlog.zst")
    with self.assertRaises(ValueError):
      offline.blob_url(DEMO_SEGMENT, "rlog.bz2")

  def test_cached_file(self):
    with self.assertRaises(offline.OfflineError):
      offline.cached_file(DEMO_SEGMENT, "fcamera.hevc")
    url = offline.blob_url(DEMO_SEGMENT, "fcamera.hevc")
    self.cache(url, b"\x00\x00\x00\x01")
    self.assertEqual(offline.cached_file(DEMO_SEGMENT, "fcamera.hevc"), url)

  def test_cached_file_decompressed_log(self):
    with self.assertRaises(offline.OfflineError):
      offline.cached_file(DEMO_SEGMENT, "rlog.zst")
    local = cache_file_path(offline.blob_url(DEMO_SEGMENT, "rlog.zst"), "zst")
    with open(local, "wb") as f:
      f.write(b"capnp")
    self.assertEqual(offline.cached_file(DEMO_SEGMENT, "rlog.zst"), local)


if __name__ == "__main__":
  unittest.main()
