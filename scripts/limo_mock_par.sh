#!/bin/bash
# Parallel LIMO mock runs in WSL (Ubuntu-20.04 + ROS 2 Foxy; python deps in ~/agsite). Logs: /tmp/mock_<tag>.log, /tmp/run_<tag>.log
# Example: bash scripts/limo_mock_par.sh 300 "open|" "trapin|--trap-drive-in" "clut|--clutter"
# usage: rehearse_par.sh <max_time> "tag1|mock args" "tag2|mock args" ...
# Each scenario gets its own ROS_DOMAIN_ID so mocks do not see each other; starts are 2 s apart so run folders differ.
source /opt/ros/foxy/setup.bash
export PYTHONPATH=~/agsite:$PYTHONPATH
cd /mnt/e/project_phase1/Agentic_pipeline
MT=$1; shift
i=10
for spec in "$@"; do
  TAG="${spec%%|*}"; ARGS="${spec#*|}"
  ( export ROS_DOMAIN_ID=$i
    python3 -m evaluation.limo_mock $ARGS > /tmp/mock_$TAG.log 2>&1 & M=$!
    sleep 3
    python3 ros2_main.py --max-time $MT --view-port 0 > /tmp/run_$TAG.log 2>&1
    kill -TERM $M; wait $M ) &
  i=$((i+1)); sleep 2
done
wait
for spec in "$@"; do
  TAG="${spec%%|*}"
  echo "== $TAG (${spec#*|})"
  grep -E "collisions:" /tmp/mock_$TAG.log
  grep -E "duration_s" /tmp/run_$TAG.log
done
