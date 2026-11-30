#!/usr/bin/env bash
# Flash an ELF onto the Pico 2 through the Pi's OpenOCD, then stream its defmt
# log over RTT until Ctrl-C. This is the cargo runner, so `cargo run` does it.
#
#   scripts/flash.sh <elf>            flash, reset, follow the log
#   scripts/flash.sh --no-log <elf>   flash, reset, exit
#
# PG24_PI overrides the Pi to use (default pi@pg24-tof-pi).
set -euo pipefail

PI=${PG24_PI:-pi@pg24-tof-pi}
RTT_PORT=19021
here=$(cd "$(dirname "$0")" && pwd)
PATH=$PATH:$HOME/.cargo/bin   # cargo install puts defmt-print here

log=1
if [[ ${1:-} == --no-log ]]; then log=0; shift; fi
elf=${1:?usage: flash.sh [--no-log] <elf>}

remote=/tmp/pg24-motion
ssh "$PI" "mkdir -p $remote"
scp -q "$elf" "$PI:$remote/fw.elf"
scp -q "$here/pg24-pico.cfg" "$PI:$remote/pico.cfg"

if (( !log )); then
    exec ssh "$PI" "openocd -f $remote/pico.cfg -c 'program $remote/fw.elf verify reset exit'"
fi

# The RTT control block lives at a fixed address in the image; hand it to
# OpenOCD rather than have it scan all of RAM over a bit-banged link.
rtt=$(nm "$elf" | awk '$3 == "_SEGGER_RTT" { print "0x" $1 }')
[[ -n $rtt ]] || { echo "no _SEGGER_RTT symbol in $elf" >&2; exit 1; }

# OpenOCD runs on the Pi for as long as this script does; -tt ties its life to
# ours so Ctrl-C tears it down. RTT is forwarded back over the same ssh.
ocdlog=$(mktemp)
ssh -tt -o ExitOnForwardFailure=yes -L "$RTT_PORT:localhost:$RTT_PORT" "$PI" \
    "openocd -f $remote/pico.cfg \
        -c 'program $remote/fw.elf verify' \
        -c 'reset run' -c 'sleep 100' \
        -c 'rtt setup $rtt 0x30 {SEGGER RTT}' -c 'rtt start' \
        -c 'rtt server start $RTT_PORT 0'" \
    < /dev/null > "$ocdlog" 2>&1 &
ocd=$!
tail -n +1 -f "$ocdlog" --pid=$ocd | sed -u 's/^/[openocd] /' >&2 &
trap 'kill $ocd 2>/dev/null; wait $ocd 2>/dev/null; rm -f "$ocdlog"' EXIT

# The local end of the tunnel accepts immediately, so wait on OpenOCD itself.
until grep -q "Listening on port $RTT_PORT for rtt" "$ocdlog"; do
    kill -0 $ocd 2>/dev/null || { echo "openocd exited" >&2; exit 1; }
    sleep 0.2
done

defmt-print -e "$elf" tcp --port "$RTT_PORT"
