#!/usr/bin/env bash
# Bench validation of the four merged branches on bench 2 (F302 + motor 3).
set -uo pipefail
H=target/release/mmc-host.exe; O=testresults/merge-validate
hz(){ python -c "import math; print($1/(2*math.pi))"; }
cap(){ local name=$1; shift; echo ">>> $name"; timeout 60 $H capture --serial COM9 --baud 1000000 --divider 5 --title "$name" --out $O/$name.csv "$@" 2>&1 | grep -E 'captured|error|Error'; sleep 1.5; }
# hall-speed-fixes: hall FOC + tracker at 200..500 rad/s el, both ways
for w in 200 300 500 -300; do cap hallfoc_w$w --duration 4 --drive hall-foc --amp 1.0 --hz=$(hz $w); done
# hall position at speed: 2 mechanical turns
cap hallpos_720 --duration 5 --drive hall-pos --amp 1.0 --hz 720
# charming-feynman: hall six-step catch of a turning rotor
cap six_catch_300 --duration 3 --drive hall-foc --amp 0.8 --hz=$(hz 300) --step-kind six-hall --step-amp 0.6 --step-hz=$(hz 300)
# hall six-step live reversal, 120 deg then 180 deg
cap six_rev_120 --duration 8 --drive six-hall --amp 0.6 --hz=$(hz 250) --step-hz=$(hz -250)
echo '{"ss_conduction":180}' > $O/c180.json; $H apply --serial COM9 --profile $O/c180.json >/dev/null
cap six_rev_180 --duration 8 --drive six-hall --amp 0.6 --hz=$(hz 250) --step-hz=$(hz -250)
echo '{"ss_conduction":120}' > $O/c120.json; $H apply --serial COM9 --profile $O/c120.json >/dev/null
# flying I-f entry with negative amps (and positive as reference)
cap if_fly_neg --duration 3 --drive hall-foc --amp 1.0 --hz=$(hz 200) --step-kind if --step-amp=-0.5 --step-hz=$(hz 200)
cap if_fly_pos --duration 3 --drive hall-foc --amp 1.0 --hz=$(hz 200) --step-kind if --step-amp 0.5 --step-hz=$(hz 200)
# tiny iq_limit: sensorless start must not panic the ISR
echo '{"iq_limit":0.08}' > $O/iq008.json; $H apply --serial COM9 --profile $O/iq008.json >/dev/null
cap sl_tiny_iqlim --duration 2 --drive sl --amp 0.5 --hz=$(hz 300)
echo '{"iq_limit":1.2}' > $O/iq12.json; $H apply --serial COM9 --profile $O/iq12.json >/dev/null
# sensorless regression check
cap sl_w400 --duration 4 --drive sl --amp 0.5 --hz=$(hz 400)
