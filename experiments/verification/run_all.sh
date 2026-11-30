#!/bin/bash
# Full replication, 4 processes x 4 threads. Resumable.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; cd "$HERE/../.."
{ for r in rep0 rep1 rep2; do for m in B2 ours_junctions ours_corners astar_line_lag B1; do echo "$r $m"; done; done
  echo "rep0 B0"; echo "rep0 oracle"; } |
  xargs -P 4 -L 1 bash -c 'bash experiments/common/setup/run.sh python experiments/verification/run_rep.py --rep "$0" --method "$1" --threads 4 2>&1 | grep -v datafile'
