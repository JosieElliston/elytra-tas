#!/bin/bash
#SBATCH -N1 -c8 --mem=14G -o /dev/null
# one `beam full` seg run per node: sbatch -J NAME jobs/seg.sh NAME SEED ARGS... (from solver/, after an
# rsync of solver/ without target/ and a build on a node: srun -N1 -c8 cargo build --release -p academy --bin beam);
# LIB (libA; several joined by `:`, since --export splits on commas), ROUNDS (40) and EST (table) from the
# environment (an argument given twice is read where it first appears, so these can't be passed as ARGS)
# (sbatch --export=ALL,LIB=A:B,ROUNDS=N); BIN for another build, so a rebuild leaves running jobs alone
cd ~/elytra-tas/solver
n=$1; s=$2; shift 2
L=courses/academy/runs/beam/full_logs
${BIN:-target/release/beam} full ${n}_s$s prims ${PRIMS:-fine arc} from 222 lib $(echo ${LIB:-libA} | tr : ,) est ${EST:-table} seg ${ROUNDS:-40} seed $s "$@" > $L/${n}_s$s.log 2>&1
