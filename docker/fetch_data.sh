#!/usr/bin/env bash
# Downloads the authors' example bag (1.1 GB, link in README.md) into the directory given as first argument.
set -euo pipefail
dir="${1:?usage: fetch_data.sh <data dir>}"
mkdir -p "$dir"
curl -fL -C - -o "$dir/10_11.bag" \
  "https://drive.usercontent.google.com/download?id=1p4CjWm4BZ-QjbCw1od-qyOYsck_-l5Q1&export=download&confirm=t"
echo "5f0783f4899739a34d857284a046cb7751d37ee3877f6d2eb27722b391ddb2a4  $dir/10_11.bag" | sha256sum -c
