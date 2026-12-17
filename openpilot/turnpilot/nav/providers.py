"""The provider gate (D1, plan section 4): which route sources the car drives, and what it withholds when the gate is open.

By default the car drives only routes built on OSM data. Google (`google_routes_v2`, `fixture_google`) and `unknown`
documents (every v0 document) are parsed and validated, held offroad and refused onroad with cause `provider`. Opening the
gate is the one-line change `ALLOW_GOOGLE_ROUTES = True`; the withholding rules then keep Google content out of the map,
the logs and the alert texts.

Every function reads ALLOW_GOOGLE_ROUTES when it is called, so patching the constant takes effect everywhere at once.
"""
from dataclasses import dataclass

from openpilot.turnpilot.nav.route_doc import UNKNOWN_PROVIDER, RouteDoc

EXECUTABLE_PROVIDERS = ('valhalla_osrm', 'fixture_osm', 'sim')  # routed on OSM data, or the simulator's own map
GATED_PROVIDERS = ('google_routes_v2', 'fixture_google', UNKNOWN_PROVIDER)  # driven only with the gate open, then withheld
ALLOW_GOOGLE_ROUTES = False  # D1: OSM only until Kellen accepts the Google terms risk


@dataclass(frozen=True)
class Withholding:
  """What navd keeps back for a route from a gated provider (section 4). All False for an OSM route."""
  nav_route: bool  # no navRoute, so mapsd never draws the route on the OSM basemap
  banner_text: bool  # navInstruction carries the car's own type, modifier and distances, with empty text
  raw_log: bool  # the document is not logged on customReservedRawData0
  road_names: bool  # alert texts and the maneuvers handed to the executor carry no road or destination names


WITHHOLD_NOTHING = Withholding(False, False, False, False)
WITHHOLD_ALL = Withholding(True, True, True, True)


def exec_providers() -> list[str]:
  """The providers the car drives, as status `exec_providers` advertises them."""
  return list(EXECUTABLE_PROVIDERS) + (list(GATED_PROVIDERS) if ALLOW_GOOGLE_ROUTES else [])


def executable(provider: str) -> bool:
  return provider in exec_providers()


def withhold(doc: RouteDoc) -> Withholding:
  """The withholding rules for a document. Anything not routed on OSM is withheld, whatever the gate says."""
  return WITHHOLD_NOTHING if doc.provider in EXECUTABLE_PROVIDERS else WITHHOLD_ALL
