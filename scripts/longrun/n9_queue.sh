#!/usr/bin/env bash
# N9 long run (2026-11-19 night): slippery feet (μ 0.3–1.0, floor 0.3) + yaw kicks 1 rad/s on the N8s20c recipe.
# trains 4000 it, then exports + evaluates (plain and --stand-hold, 1.25/1.4/1.55 N·m, no-load 6.5).
# Queue state: ~/jduck_ops/n8/.taken ; summary: ~/jduck_ops/n8/summary.txt
set -u
OUT=~/jduck_ops/n9; mkdir -p $OUT; touch $OUT/.taken
R=navi@10.229.20.227; RRL=/home/navi/rl_control
# 2026-11-17 23:40: N8k4a/N8k4d stand still at 0.08 m/s forward (+0.01 m) — the low-speed stall again with the
# faster 6.5 rad/s servo; N8k4b walks but yaws 28–37°. Front of the queue: stronger relative speed tracking.
QUEUE=(
  "N9a|3|"
  "N9b|1|"
  "N9c|2|"
  "N9d|4|"
  "N9k2a|3|JDUCK_YAW_KICK=2.0"
  "N9k2b|1|JDUCK_YAW_KICK=2.0"
  "N9m5a|3|JDUCK_FOOT_MU=0.5,1.0"
  "N9m5b|1|JDUCK_FOOT_MU=0.5,1.0"
)
log() { echo "[$(date +%m-%d_%H:%M:%S)] $*" >> $OUT/summary.txt; }
gate() { bash -c "$(sed -n '/^gate() {/,/^}/p' ~/jduck_ops/long_O.sh); gate $1"; }
evaluate() {   # $1 name $2 desk|lap
  bash ~/rl_control/scripts/longrun/n9_eval.sh $1 $2 > $OUT/$1.eval.log 2>&1
  local m=""; for st in 1.25 1.4 1.55; do m+="[${st}] 零速保持 $(gate $OUT/$1.hold.t$st.txt | cut -c1-120)  "; done
  m+="[滑地 μ0.4] $(gate $OUT/$1.hold.mu0.4.txt | cut -c1-120)"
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
        ssh $R "cd $RRL && nohup setsid env N8_EXTRA=\"$extra\" bash scripts/longrun/n9_train.sh $cur $seed >/dev/null 2>&1 < /dev/null &"
      else
        ( cd ~/rl_control && nohup setsid env N8_EXTRA="$extra" bash scripts/longrun/n9_train.sh $cur $seed >/dev/null 2>&1 < /dev/null & )
      fi
    fi
    evaluate $cur $where
    cur="-"
  done
}
log "N9 长程开始：台式机 ${1:--}，笔记本 ${2:--}"
slot desk ${1:--} & slot lap ${2:--} & wait
log "N9 长程结束"
