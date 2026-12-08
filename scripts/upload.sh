#!/usr/bin/env bash
set -e

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
jetson="th@${1:-192.168.0.35}"
jetson_project="/home/th/myrobot/gureumi_jetson"

# 업로드와 빌드가 같은 SSH 연결을 사용하도록 해요.
ssh_options=(-o ControlMaster=auto -o ControlPersist=15s -o 'ControlPath=~/.ssh/gureumi-upload-%C')

# 소스와 설정을 비교해 바뀐 파일만 Jetson에 올려요.
rsync --archive --checksum --itemize-changes -e "ssh ${ssh_options[*]}" -- \
    CMakeLists.txt package.xml src include config scripts "$jetson:$jetson_project/"

# Jetson에서 ROS 2 패키지를 빌드해요.
ssh "${ssh_options[@]}" "$jetson" "cd '$jetson_project' && bash scripts/build.sh"
