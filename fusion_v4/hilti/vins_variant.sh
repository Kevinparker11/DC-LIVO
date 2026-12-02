#!/bin/bash
# DIAGNOSTIC copy of the Hilti VINS-Mono config with some keys changed, in its OWN output folder, so nothing it produces can enter the results of the real
# sequence folder. Nothing from a variant is adopted unless the protocol rule for tuning (addendum 5) is applied and stated.
#   ./vins_variant.sh exp04 extcal estimate_extrinsic=1
#   ./vins_variant.sh exp04 noise10 acc_n=0.0108 gyr_n=0.00173
# Writes ~/runs_hilti_<exp>_<name>/seq.env and prints the smoke-test command.
set -u
EXP=${1:-}; NAME=${2:-}; shift 2 2>/dev/null
[ -n "$EXP" ] && [ -n "$NAME" ] && [ $# -ge 1 ] || { sed -n 2,7p "$0"; exit 1; }
VINS_C=${VINS_C:-vinsmono_test}
BASE=~/runs_hilti_$EXP; OUT=~/runs_hilti_${EXP}_$NAME
[ -f "$BASE/seq.env" ] && [ -f "$BASE/hilti_config.yaml" ] || { echo "run setup_hilti.sh $EXP first"; exit 1; }
mkdir -p "$OUT"; cp "$BASE/hilti_extrinsics.yaml" "$OUT/"
cp "$BASE/hilti_config.yaml" "$OUT/hilti_config.yaml"
for kv in "$@"; do
  k=${kv%%=*}; v=${kv#*=}
  grep -q "^$k:" "$OUT/hilti_config.yaml" || { echo "key $k is not in the config"; exit 1; }
  sed -i "s|^$k:.*|$k: $v|" "$OUT/hilti_config.yaml"
done
sed -i "s|vins_output_$EXP/|vins_output_${EXP}_$NAME/|g" "$OUT/hilti_config.yaml"
sed -i "1a # DIAGNOSTIC VARIANT $NAME: $* (not the frozen setup)" "$OUT/hilti_config.yaml"
VCFG=/root/catkin_ws/src/VINS-Mono/config/hilti_${EXP}_$NAME.yaml
docker start $VINS_C >/dev/null 2>&1
docker exec $VINS_C mkdir -p /root/vins_output_${EXP}_$NAME/pose_graph
docker cp "$OUT/hilti_config.yaml" $VINS_C:$VCFG || exit 1
sed -e "s|^VINS_CFG=.*|VINS_CFG=$VCFG|" -e "s|^OUT_DIR=.*|OUT_DIR=$OUT|" -e "s|^export EXTRINSIC_YAML=.*|export EXTRINSIC_YAML=$OUT/hilti_extrinsics.yaml|" "$BASE/seq.env" > "$OUT/seq.env"
echo "variant $NAME: $*"; diff "$BASE/hilti_config.yaml" "$OUT/hilti_config.yaml" | grep '^[<>]' | head -12
echo "smoke test (results stay in $OUT):"
echo "  cd $(dirname "$(cd "$(dirname "$0")" && pwd)")/ && SEQ_ENV=$OUT/seq.env SMOKE=1 SMOKE_SECS=70 PLAY_RATE=0.25 FRONT=aloam ./run_fusion_study.sh F26"
echo "  python3 $(cd "$(dirname "$0")" && pwd)/smoke_diag.py $OUT SMOKE_F26_run1"
