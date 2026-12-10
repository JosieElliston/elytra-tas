#!/bin/bash
#SBATCH -N1 -c8 --mem=14G -o /dev/null
# one `optimize` polish of runs/hybrid/NAME per node, as the 527's own step was polished:
# sbatch -J NAME jobs/opt.sh NAME [FLAGS...] (default flags --hybrid --plain --server --margin 0.012); log to
# courses/academy/runs/optimize_logs/NAME.log; BIN for another build (target2/release/optimize)
cd ~/elytra-tas/solver
n=$1; shift
mkdir -p courses/academy/runs/optimize_logs
if [ $# -eq 0 ]; then set -- --hybrid --plain --server --margin 0.012; fi
${BIN:-target2/release/optimize} "$@" "$n" > courses/academy/runs/optimize_logs/$n.log 2>&1
