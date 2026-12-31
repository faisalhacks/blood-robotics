#!/usr/bin/env bash
set -euo pipefail
export PATH="/home/antigravity/.blood/bin:$PATH"

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$DIR"

BLOOD_CPU=native blood build --release --opt 3 --lto full -o bench_control_blood
clang -O3 -march=native bench_control.c -lm -o bench_control_c

echo "--- Run 1 ---"
./bench_control_blood
./bench_control_c
python3 bench_control.py

echo "--- Run 2 ---"
./bench_control_blood
./bench_control_c
python3 bench_control.py

echo "--- Run 3 ---"
./bench_control_blood
./bench_control_c
python3 bench_control.py

rm -f bench_control_blood bench_control_c
