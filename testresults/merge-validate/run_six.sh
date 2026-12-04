#!/usr/bin/env bash
# Hall six-step checks; needs an F302 image built with --features sixstep.
set -uo pipefail
H=target/release/mmc-host.exe; O=testresults/merge-validate
hz(){ python -c "import math; print($1/(2*math.pi))"; }
cap(){ local name=$1; shift; echo ">>> $name"; timeout 60 $H capture --serial COM9 --baud 1000000 --divider 5 --title "$name" --out $O/$name.csv "$@" 2>&1 | grep -E 'captured|error|Error|NAK|refus'; sleep 1.5; }
cap six_catch_300 --duration 3 --drive hall-foc --amp 0.8 --hz=$(hz 300) --step-kind six-hall --step-amp 0.6 --step-hz=$(hz 300)
cap six_rev_120 --duration 8 --drive six-hall --amp 0.6 --hz=$(hz 250) --step-hz=$(hz -250)
echo '{"ss_conduction":180}' > $O/c180.json; $H apply --serial COM9 --profile $O/c180.json >/dev/null
cap six_rev_180 --duration 8 --drive six-hall --amp 0.6 --hz=$(hz 250) --step-hz=$(hz -250)
echo '{"ss_conduction":120}' > $O/c120.json; $H apply --serial COM9 --profile $O/c120.json >/dev/null
