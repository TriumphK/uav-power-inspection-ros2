#!/bin/bash
# exam.sh yard|storage 从 到：随机的情况一种一种地考，三架从头到尾跑，结果在 /tmp/exam_*.txt。PY 是生成场景用哪个 python（要有 lxml），默认就用 python3
K=$1; PY=${PY:-python3}; H=$(cd "$(dirname "$0")"; pwd); O=/tmp/exam_$K.txt; : > $O; case $K in yard) S=substation_110kv;; storage) S=storage_station;; esac
for k in $(seq $2 $3); do
  F=/tmp/rand_${K}_$k.yaml; W=$($PY $H/rand_$K.py $k $F); A=$(grep '^ambient' $F | cut -d' ' -f2); X="ambient:=$A"; [ $K = storage ] && X="$X wind_toward:=$W"
  echo "== 随机 $k：$X$([ $K = storage ] && grep '^  unit:' $F)" >> $O; $PY $H/make_scene.py $S $F > /dev/null
  XARGS="$X" VC_BIAS=0.2,1.5,0.5 VC_SEED=$((k+20)) LIMIT=130 bash $H/run.sh 3 $K >> $O 2>&1
  [ -n "$STORY" ] && sed -n '/## 过程/,$p' /tmp/rep_${K}3/report.md >> $O       # STORY=1：过程也写上
  [ -n "$STORY" ] && for i in $(grep -oE '读得不准 [^ ]+' $O | cut -d' ' -f2 | sort -u); do for f in /tmp/rep_${K}3/images/*_${i}_*; do [ -f $f ] && { echo "IMG ${k}_$(basename $f)"; base64 -w 0 $f; echo; }; done; done >> $O      # 读得不准的表，图也打出来
done; $PY $H/make_scene.py $S > /dev/null; echo done >> $O
