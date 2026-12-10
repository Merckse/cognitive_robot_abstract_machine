#!/usr/bin/env bash
# Overnight pick-up surveys of the HSR in MuJoCo, run one after another once the big
# side-grasp survey (pick-up-survey-20261207-2320) has finished. Nothing is committed.
set -u
REPOSITORY=/home/ubunut-merckse/libs/cram/cram-fork/cognitive_robot_abstract_machine
NIGHT=$REPOSITORY/pick-up-survey-night
DEMO=$REPOSITORY/coraplex/demos/coraplex_hsr_mujoco_demo
PYTHON=$REPOSITORY/.venv/bin/python
STL=/home/ubunut-merckse/libs/STL
WORKERS=6

cd "$DEMO" || exit 1
echo "$(date '+%F %T') waiting for the big survey to finish"
while pgrep -f "pick-up-survey-20261207-2320" >/dev/null; do sleep 60; done
echo "$(date '+%F %T') big survey finished"

run_survey() {
    local name=$1
    shift
    echo "$(date '+%F %T') starting $name"
    systemd-run --user --scope -q -p MemoryMax=24G -p MemorySwapMax=0 \
        "$PYTHON" demo-pick-up-survey.py "$@" --workers "$WORKERS" \
        --output "$NIGHT/$name" 2>&1 | grep -v WARNING
    echo "$(date '+%F %T') finished $name"
}

# 1. The dishwasher tab from above, at many grasp heights, turned 0 and 90 degrees.
run_survey 1-dishwasher-tab-top DISHWASHER_TAB --grasp-directions top \
    --grasp-heights 0.6 0.8 1.0 1.15 1.3 1.5 --object-yaws 0 90 \
    --distances 0.45 0.55 0.65 --bearings -15 0 15

# 2. Every object from above, taken at its top, turned 0 and 90 degrees, from 9 poses.
run_survey 2-all-objects-top --mesh-folder "$STL" --mesh-up-axis Y \
    --grasp-directions top --grasp-heights 1.0 --object-yaws 0 90 \
    --distances 0.45 0.55 0.65 --bearings -15 0 15

# 3. Every object from the side, turned 90 degrees (0 degrees is the big survey).
run_survey 3-all-objects-side-turned --mesh-folder "$STL" --mesh-up-axis Y \
    --grasp-directions side --object-yaws 90

# 4. Every object from the side, taken lower and higher than the big survey's 0.5.
run_survey 4-all-objects-side-heights --mesh-folder "$STL" --mesh-up-axis Y \
    --grasp-directions side --grasp-heights 0.3 0.7

echo "$(date '+%F %T') night finished"
