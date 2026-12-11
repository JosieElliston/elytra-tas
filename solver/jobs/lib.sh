#!/bin/bash
#SBATCH -N1 -c8 --mem=14G -o /dev/null
# one library from scratch: NBEAMS (1) seed beams of width W from the 527's t222 state, each `keep KEEP` (16) at
# `apart APART` (1), pooled; without SNOISE every seed's beam is the same. Then ROUNDS (60) `seg` rounds of
# `paths P` (EXTRA: more seg args), the library saved every CKPT (5) rounds as NAME_rN.json. why? the cost of a
# library against its quality, where on the course the rounds move it, and how big a start it wants (2026-12-10).
# sbatch -J NAME jobs/lib.sh NAME W P SEED; BIN as seg.sh
cd ~/elytra-tas/solver
n=$1; W=$2; P=$3; s=$4
B=${BIN:-target/release/beam}
L=courses/academy/runs/beam/full_logs
libs=""
for j in $(seq 1 ${NBEAMS:-1}); do
  k=${n}_s${s}_k$j; [ "${NBEAMS:-1}" = 1 ] && k=${n}_s${s}_k
  $B full $k prims fine arc look 6 from 222 keep ${KEEP:-16} apart ${APART:-1} width $W snoise ${SNOISE:-0} seed $((s * 100 + j)) > $L/$k.log 2>&1
  libs="$libs,$k"
done
$B full ${n}_s$s prims fine arc from 222 lib ${libs#,} est table seg ${ROUNDS:-60} seed $s paths $P ckpt ${CKPT:-5} ${EXTRA:-} > $L/${n}_s$s.log 2>&1
