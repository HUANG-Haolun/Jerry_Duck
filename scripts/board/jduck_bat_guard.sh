#!/usr/bin/env bash
# 泰山派 2S 电池低压保护检查（上电前自动读取 ADS1115 电压）
MIN_V="${1:-7.35}"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
BAT_BIN="$REPO/duck_hw/ads1115_bat"
[ -x "$BAT_BIN" ] || BAT_BIN="/root/duck_hw/ads1115_bat"

if [ -x "$BAT_BIN" ]; then
    LINE=$(timeout 0.6s "$BAT_BIN" --trace 2>/dev/null | sed -n '2p' || true)
    V=$(echo "$LINE" | awk -F',' '{print $3}')
    if [ -n "$V" ]; then
        echo "[电池自检] 当前空载电压 = ${V} V（安全阈值 >= ${MIN_V} V）"
        LOW=$(awk -v v="$V" -v m="$MIN_V" 'BEGIN{print (v < m) ? 1 : 0}')
        if [ "$LOW" = "1" ]; then
            echo "⚠️ 警告：2S 电池电压偏低（${V} V < ${MIN_V} V），大动态走停或倒地爬起时易跌穿 6.5 V，请先充电！"
            if [ "${FORCE_LOW_BAT:-0}" != "1" ]; then
                echo "如需强制启动，请在命令前加 FORCE_LOW_BAT=1"
                exit 1
            fi
        fi
    fi
fi
