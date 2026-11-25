#!/usr/bin/env bash
# [宿主機或容器] 依 piper.repos 取得官方原始碼（含 git submodule），已存在則跳過。
source "$(dirname "$0")/_common.sh"
forward_to_container "$0" "$@"
cd /ws
mkdir -p src
vcs import --recursive --skip-existing --input piper.repos src
log "原始碼版本："
vcs export --exact src 2>/dev/null | sed 's/^/  /'
