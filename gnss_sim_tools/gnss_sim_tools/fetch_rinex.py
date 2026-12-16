"""Download the IGS multi-GNSS broadcast navigation file (RINEX 3) of a date from BKG.

    python -m gnss_sim_tools.fetch_rinex [YYYY-MM-DD | today] [--out data/rinex]

Use it so that the simulated clock (ROS time, Gazebo sim time) can be the real UTC date, without time_offset_s:
the ephemerides must cover the simulated epoch (GPS records are valid +-2 h, GLONASS +-15 min). The daily file
of the current day is published progressively: for 'today', re-run it during the day.
"""
import argparse
import datetime as dt
import os
import urllib.request

URL = 'https://igs.bkg.bund.de/root_ftp/IGS/BRDC/{y}/{doy:03d}/BRDC00IGS_R_{y}{doy:03d}0000_01D_MN.rnx.gz'


def fetch(date, out):
    doy = date.timetuple().tm_yday
    url = URL.format(y=date.year, doy=doy)
    os.makedirs(out, exist_ok=True)
    path = os.path.join(out, os.path.basename(url))
    urllib.request.urlretrieve(url, path)
    return path


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('date', nargs='?', default='today')
    ap.add_argument('--out', default=os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__)))), 'data', 'rinex'))
    a = ap.parse_args(argv)
    d = dt.datetime.now(dt.timezone.utc).date() if a.date == 'today' else dt.date.fromisoformat(a.date)
    print(fetch(d, a.out))


if __name__ == '__main__':
    main()
