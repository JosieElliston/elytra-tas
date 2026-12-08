#!/bin/bash
#SBATCH -N1 -c8 --mem=14G -o /dev/null
# one `beam full` seg run per node: sbatch -J NAME jobs/seg.sh NAME SEED ARGS... (from solver/, after an
# rsync of solver/ without target/ and a build on a node: srun -N1 -c8 cargo build --release -p academy --bin beam)
cd ~/elytra-tas/solver
n=$1; s=$2; shift 2
L=courses/academy/runs/beam/full_logs
target/release/beam full ${n}_s$s prims fine arc from 222 lib libA est table seg 40 seed $s "$@" > $L/${n}_s$s.log 2>&1
