#!/usr/bin/env bash
# N8 long run (2026-11-17 night): two slots (desk via ssh, laptop local), each takes the next queue item,
# trains 4000 it, then exports + evaluates (plain and --stand-hold, 1.25/1.4/1.55 N·m, no-load 6.5).
# Queue state: ~/jduck_ops/n8/.taken ; summary: ~/jduck_ops/n8/summary.txt
set -u
OUT=~/jduck_ops/n8; mkdir -p $OUT; touch $OUT/.taken
R=navi@10.229.20.227; RRL=/home/navi/rl_control
# 2026-11-17 23:40: N8k4a/N8k4d stand still at 0.08 m/s forward (+0.01 m) — the low-speed stall again with the
# faster 6.5 rad/s servo; N8k4b walks but yaws 28–37°. Front of the queue: stronger relative speed tracking.
QUEUE=(
  "N8r4a|1|JDUCK_LIN_REL_W=4"
  "N8r4b|2|JDUCK_LIN_REL_W=4"
  "N8r4c|3|JDUCK_LIN_REL_W=4"
  "N8k4c|3|"
  "N8k4d|4|"
  "N8s20a|1|JDUCK_CAPS_S=20"
  "N8s20b|2|JDUCK_CAPS_S=20"
  "N8t20a|1|JDUCK_CAPS_T=2"
  "N8k4e|5|"
  "N8s20c|3|JDUCK_CAPS_S=20"
  "N8k4f|6|"
)
log() { echo "[$(date +%m-%d_%H:%M:%S)] $*" >> $OUT/summary.txt; }
gate() { bash -c "$(sed -n '/^gate() {/,/^}/p' ~/jduck_ops/long_O.sh); gate $1"; }
evaluate() {   # $1 name $2 desk|lap
  bash ~/rl_control/scripts/longrun/n8_eval.sh $1 $2 > $OUT/$1.eval.log 2>&1
  local m=""; for st in 1.25 1.4 1.55; do m+="[${st}] 原生 $(gate $OUT/$1.t$st.txt | cut -c1-120) | 零速保持 $(gate $OUT/$1.hold.t$st.txt | cut -c1-120)  "; done
  log "$1: $m"
}
take() {
  flock $OUT/.q python3 - "$@" <<PY
import sys
q = """$(printf '%s\n' "${QUEUE[@]}")""".strip().splitlines()
done = set(open("$OUT/.taken").read().split())
nxt = next((x for x in q if x.split("|")[0] not in done), "")
if nxt: open("$OUT/.taken", "a").write(nxt.split("|")[0] + "\n")
print(nxt)
PY
}
slot() {   # $1 desk|lap $2 first-running-name (or -)
  local where=$1 cur=$2
  while true; do
    if [ "$cur" = "-" ]; then
      local item; item=$(take); [ -z "$item" ] && { log "$where: 队列用完"; return; }
      IFS='|' read -r cur seed extra <<<"$item"
      log "$where 开始 $cur（seed $seed ${extra:-基础配方}）"
      if [ $where = desk ]; then
        ssh $R "cd $RRL && nohup setsid env N8_EXTRA=\"$extra\" bash scripts/longrun/n8_train.sh $cur $seed >/dev/null 2>&1 < /dev/null &"
      else
        ( cd ~/rl_control && nohup setsid env N8_EXTRA="$extra" bash scripts/longrun/n8_train.sh $cur $seed >/dev/null 2>&1 < /dev/null & )
      fi
    fi
    evaluate $cur $where
    cur="-"
  done
}
log "N8 长程开始：台式机 ${1:--}，笔记本 ${2:--}"
slot desk ${1:--} & slot lap ${2:--} & wait
log "N8 长程结束"
