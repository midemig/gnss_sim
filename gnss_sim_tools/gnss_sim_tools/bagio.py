"""Reading ROS 2 bags without ROS: rosbags for the CDR decoding, mcap for the container.

Handles plain .mcap, sqlite3 bags (through rosbags.highlevel.AnyReader) and the whole-file zstd compressed
.mcap.zstd of the URJC recordings (streamed: never decompressed to disk). Message definitions are taken from the
bag itself (ublox_msgs, nmea_msgs are not in rosbags' stock typestore).
"""
import glob
import os

from rosbags.typesys import Stores, get_types_from_msg, get_typestore


def _typestore():
    return get_typestore(Stores.ROS2_JAZZY)


def _register(store, name, text):
    """register a ros2msg schema (with its '=====' separated dependencies) into store."""
    types = {}
    parts = text.split('=' * 80)
    types.update(get_types_from_msg(parts[0], name))
    for p in parts[1:]:
        lines = p.strip().splitlines()
        if not lines or not lines[0].startswith('MSG: '):
            continue
        sub = lines[0][5:].strip()
        if '/msg/' not in sub:
            sub = sub.replace('/', '/msg/')
        types.update(get_types_from_msg('\n'.join(lines[1:]), sub))
    try:
        store.register(types)
    except Exception:
        for k, v in types.items():          # already known types: register the new ones only
            try:
                store.register({k: v})
            except Exception:
                pass


def bag_files(path):
    if os.path.isfile(path):
        return [path]
    f = sorted(glob.glob(os.path.join(path, '*.mcap'))) or sorted(glob.glob(os.path.join(path, '*.mcap.zstd')))
    return f


def read_messages(path, topics):
    """yield (topic, log_time_ns, msg) for the requested topics, in file order."""
    files = bag_files(path)
    if not files:
        from pathlib import Path

        from rosbags.highlevel import AnyReader
        with AnyReader([Path(path)]) as r:
            conns = [c for c in r.connections if c.topic in topics]
            for c, t, raw in r.messages(connections=conns):
                yield c.topic, t, r.deserialize(raw, c.msgtype)
        return
    from mcap.reader import make_reader
    store = _typestore()
    for fn in files:
        if fn.endswith('.zstd'):
            import zstandard
            fh = open(fn, 'rb')
            stream = zstandard.ZstdDecompressor().stream_reader(fh, read_size=1 << 22)
        else:
            fh = stream = open(fn, 'rb')
        try:
            reader = make_reader(stream)
            known = set()
            for schema, channel, message in reader.iter_messages(topics=list(topics)):
                if schema.name not in known:
                    _register(store, schema.name, schema.data.decode())
                    known.add(schema.name)
                yield channel.topic, message.log_time, store.deserialize_cdr(message.data, schema.name)
        finally:
            fh.close()


def read_raw(path, topics=None, exclude=None):
    """yield (topic, msgtype, msgdef text, log_time_ns, CDR bytes) of every message (mcap / mcap.zstd bags)."""
    import re
    from mcap.reader import make_reader
    rx = re.compile(exclude) if exclude else None
    for fn in bag_files(path):
        if fn.endswith('.zstd'):
            import zstandard
            fh = open(fn, 'rb')
            stream = zstandard.ZstdDecompressor().stream_reader(fh, read_size=1 << 22)
        else:
            fh = stream = open(fn, 'rb')
        try:
            for schema, channel, message in make_reader(stream).iter_messages(topics=topics):
                if rx is not None and rx.search(channel.topic):
                    continue
                yield channel.topic, schema.name, schema.data.decode(), message.log_time, message.data
        finally:
            fh.close()
