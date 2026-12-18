"""GNSS reference stations served by the Spanish IGN real-time caster, from its NTRIP sourcetable.

    python -m gnss_sim_tools.webconfig.stations [--out data/ign/ergnss_stations.json]     # download again

Source: the sourcetable of ergnss-tr.ign.es port 2102 (the single-station mountpoints; port 2101 only lists the
network solutions CERCANA3, VRS3, MAC3, FKP3...). Each STR line gives mountpoint; identifier (place); format; ...;
network; country; latitude; longitude. The IGN caster relays its own network (ERGNSS) and those of the regions.
Limits of the source: coordinates rounded to 0.01 deg (about 1 km) and NO height. Nothing here is typed by hand.
"""
import argparse
import json
import os
import socket
import time

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
DEFAULT_FILE = os.path.join(REPO, 'data', 'ign', 'ergnss_stations.json')
HOST, PORT = 'ergnss-tr.ign.es', 2102
IGN_NETWORK = 'ERGNSS'


def fetch_sourcetable(host=HOST, port=PORT, timeout=20.0):
    with socket.create_connection((host, port), timeout=timeout) as s:
        s.sendall(('GET / HTTP/1.1\r\nHost: %s\r\nNtrip-Version: Ntrip/2.0\r\nUser-Agent: NTRIP gnss_sim/0.1\r\n'
                   'Connection: close\r\n\r\n' % host).encode())
        s.settimeout(timeout)
        buf = b''
        while b'ENDSOURCETABLE' not in buf:
            d = s.recv(65536)
            if not d:
                break
            buf += d
    lines = []                             # the header announces ISO-8859-1 but the table mixes it with UTF-8
    for ln in buf.split(b'\n'):
        try:
            lines.append(ln.decode('utf-8'))
        except UnicodeDecodeError:
            lines.append(ln.decode('iso-8859-1'))
    return '\n'.join(lines)


def parse_sourcetable(text):
    """-> (stations [dict(mountpoint, station, name, network, country, lat, lon, format, systems)], networks {id:
    operator}). Entries without coordinates (0, 0: network solutions, ephemeris streams) are dropped."""
    stations, networks = [], {}
    for line in text.splitlines():
        f = [x.strip() for x in line.split(';')]
        if f[0] == 'NET' and len(f) > 2:
            networks[f[1]] = f[2]
        if f[0] != 'STR' or len(f) < 11:
            continue
        try:
            lat, lon = float(f[9]), float(f[10])
        except ValueError:
            continue
        if lat == 0.0 and lon == 0.0:
            continue
        mp = f[1]
        stations.append(dict(mountpoint=mp, station=mp[:-2] if mp.endswith('3M') else mp, name=f[2], network=f[7],
                             country=f[8], lat=lat, lon=lon, format=f[3], systems=f[6]))
    stations.sort(key=lambda s: (s['network'] != IGN_NETWORK, s['network'], s['mountpoint']))
    return stations, networks


def build(text, source):
    stations, networks = parse_sourcetable(text)
    return dict(source=source, retrieved_utc=time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
                note='NTRIP sourcetable STR records: latitude and longitude as published (0.01 deg, about 1 km); the '
                     'sourcetable has no height. Networks other than ERGNSS are regional networks relayed by the IGN '
                     'caster.',
                networks=networks, stations=stations)


def load(path=None):
    """the cached list: dict(source, retrieved_utc, note, networks, stations); empty when the file is missing."""
    path = path or DEFAULT_FILE
    if not os.path.exists(path):
        return dict(source=None, retrieved_utc=None, note='no station file: %s' % path, networks={}, stations=[])
    with open(path, encoding='utf-8') as fh:
        return json.load(fh)


def distance_km(lat1, lon1, lat2, lon2):
    """distance [km] between points of the WGS-84 ellipsoid (the chord between them at height 0: shorter than the
    geodesic by 1e-5 at 100 km, far below the 1 km rounding of the station coordinates)."""
    import pymap3d as pm
    a = np.array(pm.geodetic2ecef(lat1, lon1, 0.0))
    b = np.array(pm.geodetic2ecef(np.asarray(lat2, float), np.asarray(lon2, float), 0.0))
    return np.linalg.norm(b.T - a, axis=-1) / 1e3


def nearest(stations, lat, lon, network=IGN_NETWORK):
    """the station of the network (None: any) nearest to (lat, lon) -> (station dict, distance km) or (None, None)."""
    cand = [s for s in stations if network is None or s['network'] == network]
    if not cand:
        return None, None
    d = distance_km(lat, lon, [s['lat'] for s in cand], [s['lon'] for s in cand])
    k = int(np.argmin(d))
    return cand[k], float(d[k])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--out', default=DEFAULT_FILE)
    ap.add_argument('--host', default=HOST)
    ap.add_argument('--port', type=int, default=PORT)
    a = ap.parse_args(argv)
    text = fetch_sourcetable(a.host, a.port)
    data = build(text, 'NTRIP sourcetable of %s:%d' % (a.host, a.port))
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    with open(a.out, 'w', encoding='utf-8') as fh:
        json.dump(data, fh, ensure_ascii=False, indent=1)
    with open(os.path.splitext(a.out)[0] + '_sourcetable.txt', 'w', encoding='utf-8') as fh:
        fh.write(text)
    n = sum(s['network'] == IGN_NETWORK for s in data['stations'])
    print('%d stations (%d of %s) -> %s' % (len(data['stations']), n, IGN_NETWORK, a.out))


if __name__ == '__main__':
    main()
