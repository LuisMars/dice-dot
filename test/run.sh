#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Builds and runs every test on this computer. Needs a C compiler.
set -e
cd "$(dirname "$0")/.."
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
run() (
    name=$1; shift
    ${CC:-cc} -O1 -Wall -Wextra -Werror -fsanitize=address,undefined -Imain "test/$name.c" "$@" -lm -o "$out/$name"
    "$out/$name" > "$out/$name.log" || { cat "$out/$name.log"; exit 1; }
    echo "ok $name"
)
pids=
run test_dice main/dice.c & pids="$pids $!"
run test_rattle main/rattle.c & pids="$pids $!"
run test_die3d main/dice.c & pids="$pids $!"       # includes die3d.c itself
run test_motion main/motion.c main/die3d.c main/dice.c & pids="$pids $!"
run test_redraw main/redraw.c main/motion.c main/die3d.c main/dice.c & pids="$pids $!"
for pid in $pids; do wait "$pid"; done
