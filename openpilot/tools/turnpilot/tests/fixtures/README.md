# phone.py test fixtures

Route data in `fossgis_demo.response.json`: © OpenStreetMap contributors, available under the Open Database License 1.0 (https://opendatacommons.org/licenses/odbl/1-0/, attribution details at https://www.openstreetmap.org/copyright). The file is a Derivative Database under the ODbL, excluded from the MIT license that covers the rest of this repository.

- `fossgis_demo.request.json`: the Valhalla route request phone.py sends (`valhalla_route.request()`) for comma's public demo route in San Diego (route `5beb9b58bd12b691/0000010a--a51155e496`), heading 219 deg.
- `fossgis_demo.response.json`: the FOSSGIS Valhalla server's answer to that request (`POST https://valhalla1.openstreetmap.de/route`, fetched once at 2026-12-17T20:11:52Z), byte for byte. Tests never call the server.
