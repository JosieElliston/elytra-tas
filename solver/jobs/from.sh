#!/bin/bash
#SBATCH -N1 -c8 --mem=14G -o /dev/null
# `beam full` from the 527's state at tick T, with no library from anywhere else: a beam writes `keep 16`, then seg
# rounds from it. why? to see what the recipe loses on the stretch from T to the finish alone, against the 527's own
# time from T (2026-12-10). sbatch -J NAME jobs/from.sh NAME T SEED ARGS... (ARGS go to the seg run);
# ROUNDS (40), BIN as seg.sh
cd ~/elytra-tas/solver
n=$1; T=$2; s=$3; shift 3
B=${BIN:-target/release/beam}
L=courses/academy/runs/beam/full_logs
$B full ${n}_t${T}_k$s prims fine arc look 6 from $T keep 16 seed $s > $L/${n}_t${T}_k$s.log 2>&1
$B full ${n}_t${T}_s$s prims fine arc from $T lib ${n}_t${T}_k$s est table seg ${ROUNDS:-40} seed $s "$@" > $L/${n}_t${T}_s$s.log 2>&1
