#!/usr/bin/env bash
# run.sh - compile, keep the previous log, run the 70 s drive
# Usage: ./run.sh            (start at 80 % charge)
#        ./run.sh 21         (start at 21 % charge - Mission 2 proof)
set -euo pipefail
cd "$(dirname "$0")"

CFLAGS="-std=c11 -Wall -Wextra -pedantic -O2"

echo ">> compiling: gcc $CFLAGS"
gcc $CFLAGS -o smartev ./*.c -lm

# keep the previous run's outputs
[ -f smartev.log ] && mv -f smartev.log smartev.prev.log
[ -f gps.csv ]     && mv -f gps.csv gps.prev.csv

echo ">> running ./smartev $*"
./smartev "$@" | tee smartev.log
