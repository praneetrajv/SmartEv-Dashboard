#!/usr/bin/env bash
# run.sh - compile, keep the previous log, run the 70 s drive
# Usage: ./run.sh                          start at 80 %, scenario.txt
#        ./run.sh 21                       start at 21 % (Mission 2 proof)
#        ./run.sh -f scenarios/x.txt 80    another scenario file
#        ./run.sh -l                       live dashboard (log saved silently)
#        ./run.sh -l -t 1000               live, one tick per real second
set -euo pipefail
cd "$(dirname "$0")"

CFLAGS="-std=c11 -Wall -Wextra -pedantic -O2"

echo ">> compiling: gcc $CFLAGS"
gcc $CFLAGS -o smartev ./*.c -lm

# keep the previous run's outputs
[ -f smartev.log ] && mv -f smartev.log smartev.prev.log
[ -f gps.csv ]     && mv -f gps.csv gps.prev.csv

echo ">> running ./smartev $*"
live=false
for arg in "$@"; do [ "$arg" = "-l" ] && live=true; done

if $live; then
    ./smartev "$@" > smartev.log        # panel on the terminal, log to the file
else
    ./smartev "$@" | tee smartev.log
fi
