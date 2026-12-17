"""Offline guard for TurnPilot replay harnesses (NAV_PLAN section 7, "No network").

While the guard is on, URLFile never makes an HTTP request: a read that misses the download cache ($COMMA_CACHE)
raises OfflineError naming the URL, instead of downloading it from comma's servers. Use the `offline()` context
manager, or call `enable()` once at the top of a harness's main.

Route names such as "<dongle>/<log>/10" resolve through comma's API (requests) and a socket probe of the internal
endpoint, and neither goes through URLFile. Harnesses therefore name files with `cached_file`, which builds the blob
URL the API returns for a public route and refuses anything the cache does not hold.
"""
import contextlib
import os
import re
from collections.abc import Iterator

from openpilot.common.hardware.hw import Paths
from openpilot.tools.lib.file_downloader import cache_file_path
from openpilot.tools.lib.url_file import URLFile, hash_url

BLOB_ROOT = "https://commadata2.blob.core.windows.net"
# blob container per file name, as comma's v1/route/<route>/files API returns them for a public route
CONTAINERS = {
  "rlog.zst": "commadata2",
  "fcamera.hevc": "commadata2",
  "ecamera.hevc": "commadata2",
  "dcamera.hevc": "commadata2",
  "qlog.zst": "qlog",
  "qcamera.ts": "qlog",
}
SEGMENT_RE = re.compile(r"(?P<dongle>[0-9a-f]{16})[|/](?P<log>[0-9a-zA-Z-]+?)(?:--|/)(?P<seg>\d+)")

_original_request = URLFile._request


class OfflineError(RuntimeError):
  """A file was needed that the download cache does not hold. Not a URLFileException, so no retry path swallows it."""


def _refuse(self: URLFile, method: str, url: str, headers: dict[str, str] | None = None):
  raise OfflineError(f"offline: {method} {url} is not in the download cache {Paths.download_cache_root()}")


def enabled() -> bool:
  return URLFile._request is _refuse


def enable() -> None:
  """Refuse every URLFile request from now on, so a cache miss raises OfflineError."""
  URLFile._request = _refuse  # type: ignore[method-assign]


def disable() -> None:
  URLFile._request = _original_request  # type: ignore[method-assign]


@contextlib.contextmanager
def offline() -> Iterator[None]:
  """URLFile cache misses raise OfflineError inside the block. Leaves the guard as it found it, so blocks nest."""
  was_enabled = enabled()
  enable()
  try:
    yield
  finally:
    if not was_enabled:
      disable()


def is_cached(url: str) -> bool:
  """True when URLFile can read `url` from the cache: its length and its first chunk are stored."""
  root = Paths.download_cache_root()
  return os.path.exists(root + hash_url(url) + "_length") and os.path.exists(root + hash_url(url) + "_0.0")


def segment_parts(segment: str) -> tuple[str, str, int]:
  """(dongle_id, log_id, segment number) from "<dongle>/<log>/<n>", "<dongle>|<log>--<n>" or "<dongle>|<log>/<n>"."""
  m = SEGMENT_RE.fullmatch(segment.strip("/"))
  if m is None:
    raise ValueError(f"not a segment name: {segment!r} (expected <dongle_id>/<log_id>/<segment>)")
  return m["dongle"], m["log"], int(m["seg"])


def blob_url(segment: str, file_name: str) -> str:
  if file_name not in CONTAINERS:
    raise ValueError(f"unknown segment file {file_name!r}, expected one of {sorted(CONTAINERS)}")
  dongle, log, seg = segment_parts(segment)
  return f"{BLOB_ROOT}/{CONTAINERS[file_name]}/{dongle}/{log}/{seg}/{file_name}"


def cached_file(segment: str, file_name: str) -> str:
  """A URL or local path for one file of a segment that reads without the network.

  Returns the blob URL when URLFile's cache holds it. For a log, it also accepts the decompressed copy the C++ replay
  tool keeps in the same cache root. Raises OfflineError otherwise, naming both places it looked.
  """
  url = blob_url(segment, file_name)
  if is_cached(url):
    return url
  if file_name.endswith(".zst") and os.path.exists(local := cache_file_path(url, "zst")):
    return local
  where = f"{url}, md5 {hash_url(url)}, in {Paths.download_cache_root()}"
  raise OfflineError(f"offline: {file_name} of {segment} is not cached ({where})")
