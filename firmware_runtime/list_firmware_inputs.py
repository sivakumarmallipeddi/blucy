#!/usr/bin/env python3
"""List the MQTT topics the firmware programs subscribe to from outside.

Reads the Roboworld sources (read-only): for every program it pairs each
`strcmp(logic_name, "KEY:") ... sprintf(FIELD.topic_name` with the
`mosquitto_subscribe(..., FIELD.topic_name` calls and looks KEY up in
topics.cfg. Topics produced inside the firmware (NGC/, controls/, filters/,
clock/, PathPlanner/) are left out. A subscription whose key is missing from
topics.cfg is printed as "MISSING KEY" - the program subscribes to an empty
topic name there.

Optional: pass a vehicle log to count how often each topic appears in it.

Usage: list_firmware_inputs.py [vehicle.log]
"""
import collections
import glob
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..', 'firmware', 'wsl-drone-home', 'rob', 'Roboworld', 'sushidrop')
INTERNAL = ('NGC/', 'controls/', 'filters/', 'clock/', 'PathPlanner/')

KEY_RE = re.compile(r'strcmp\(\s*logic_name\s*,\s*"([^"]+)"\s*\)\s*==\s*0\s*\)\s*(?:\{\s*)?'
                    r'sprintf\(\s*([\w.\[\]>-]+?)\.topic_name')
SUB_RE = re.compile(r'mosquitto_subscribe\([^,]+,[^,]+,\s*([\w.\[\]>-]+?)\.topic_name')


def main():
    config = {}
    for line in open(glob.glob(os.path.join(ROOT, '*', 'robots', 'sushidrop', 'config', 'topics.cfg'))[0]):
        parts = line.split()
        if len(parts) >= 2 and not parts[0].startswith('#'):
            config[parts[0]] = parts[1]

    users = collections.defaultdict(set)
    for program in sorted(os.listdir(ROOT)):
        files = glob.glob(os.path.join(ROOT, program, 'robots', '**', '*.cpp'), recursive=True)
        text = ''.join(open(f, errors='ignore').read() for f in files)
        keys = {}
        for key, field in KEY_RE.findall(text):
            keys.setdefault(field, key)
        for field in SUB_RE.findall(text):
            key = keys.get(field)
            topic = config.get(key) if key else None
            users[topic or 'MISSING KEY %s (%s)' % (key, field)].add(program)

    counts = collections.Counter()
    if len(sys.argv) > 1:
        for line in open(sys.argv[1], errors='ignore'):
            counts[line.split(' ', 1)[0]] += 1

    for topic in sorted(users):
        if topic.startswith(INTERNAL):
            continue
        seen = ' %6d in log' % counts[topic] if len(sys.argv) > 1 else ''
        print('%-48s%s  %s' % (topic, seen, ', '.join(sorted(users[topic]))))


if __name__ == '__main__':
    main()
