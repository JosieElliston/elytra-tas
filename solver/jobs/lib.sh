#!/bin/bash
#SBATCH -N1 -c8 --mem=14G -o /dev/null
# one library from scratch: a seed beam of width W from the 527's t222 state (`keep 16`; without SNOISE the beam is the same for
# every seed), then ROUNDS (60) `seg` rounds of `paths P`, the library saved every CKPT (5) rounds as NAME_rN.json.
# why? the cost of a library against its quality, and where on the course the rounds move it (2026-12-10).
# sbatch -J NAME jobs/lib.sh NAME W P SEED; BIN as seg.sh; SNOISE (0) for seed beams that differ by seed; EXTRA: more seg args
cd ~/elytra-tas/solver
n=$1; W=$2; P=$3; s=$4
B=${BIN:-target/release/beam}
L=courses/academy/runs/beam/full_logs
$B full ${n}_s${s}_k prims fine arc look 6 from 222 keep 16 width $W snoise ${SNOISE:-0} seed $s > $L/${n}_s${s}_k.log 2>&1
$B full ${n}_s$s prims fine arc from 222 lib ${n}_s${s}_k est table seg ${ROUNDS:-60} seed $s paths $P ckpt ${CKPT:-5} ${EXTRA:-} > $L/${n}_s$s.log 2>&1
