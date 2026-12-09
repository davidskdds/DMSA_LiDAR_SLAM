#!/bin/bash
# Download one Hilti-Oxford 2022 sequence + ground truth (public HuggingFace mirror, no account).
# Usage: docker/fetch_hilti.sh <dest_dir> [sequence=exp14_basement_2]
set -e
DEST=${1:?dest dir}; SEQ=${2:-exp14_basement_2}
B=https://huggingface.co/datasets/Hilti-Research/hilti-slam-challenge-2022/resolve/main
mkdir -p "$DEST"
# sequences with released GT: exp04/05/06 (sparse control points), exp14/16/18 (_imu.txt dense)
for g in ${SEQ}_imu.txt ${SEQ}.txt; do curl -fsL -o "$DEST/$g" "$B/ground_truth/$g" && break || rm -f "$DEST/$g"; done
curl -fL -C - -o "$DEST/$SEQ.bag" "$B/rosbags/$SEQ.bag"
