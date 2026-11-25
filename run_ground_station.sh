#!/usr/bin/env bash
# Start the Blucy ground station (sushidrop.jar, the Java command program)
# against the simulation's broker.
#
# Expects the local copy in ground_station/ (not in git; see the guide,
# "Ground station"). It refuses to start unless the copy's broker addresses
# are 127.0.0.1, so it can never command the real vehicle by accident.
# Start the simulation first: firmware_runtime/run_closed_loop.sh --hmi
set -eu
here="$(cd "$(dirname "$0")" && pwd)"
app="$here/ground_station/Roboworld/hmi/robots/sushidrop"
cfg="$here/ground_station/Roboworld/robots/sushidrop/config/topics.cfg"
libs="$here/ground_station/jogl-linux-2.0-rc11"

for path in "$app/sushidrop.jar" "$cfg" "$libs/libgluegen-rt.so"; do
  [ -e "$path" ] || { echo "Missing $path (see the guide, 'Ground station')." >&2; exit 1; }
done

# Every broker line must say 127.0.0.1 (the file has Windows line endings).
if tr -d '\r' < "$cfg" | grep -E '^(Broker-address|Ground-Broker-address):' |
   grep -v -E ':[[:space:]]+127\.0\.0\.1[[:space:]]*$' | grep -q .; then
  echo "Refusing to start: $cfg points at a broker other than 127.0.0.1." >&2
  exit 1
fi

if ! ss -Hltn 'sport = :1883' 2>/dev/null | grep -q .; then
  echo "Note: nothing listens on port 1883 yet; start firmware_runtime/run_closed_loop.sh --hmi." >&2
fi

# The jar bundles an older JOGL (before 2.0-rc11) with Windows libraries only.
# JOGL 2.0-rc11 is the oldest version with Linux libraries, so its Java
# classes go first on the class path to match its libraries.
cp="$libs/gluegen-rt-2.0-rc11.jar:$libs/jogl-all-2.0-rc11.jar:$app/sushidrop.jar"

# The program reads ../../../robots/sushidrop/config/topics.cfg, so it must
# start from its own folder.
cd "$app"
exec java -Djava.library.path="$libs" -cp "$cp" Launcher "$@"
