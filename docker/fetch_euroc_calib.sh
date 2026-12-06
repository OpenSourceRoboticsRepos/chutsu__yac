#!/bin/bash
# Fetch the EuRoC MAV calibration sequences used by yac (cam_april, imu_april; ASL format)
#   docker/fetch_euroc_calib.sh /path/to/euroc     -> /path/to/euroc/{cam_april,imu_april}/mav0/...
# The original ETH server (robotics.ethz.ch/~asl-datasets) is gone; EuRoC now lives in the ETH
# Research Collection (DOI 10.3929/ethz-b-000690084) as one 4.4 GB calibration_datasets.zip.
# remote_zip.py extracts only the inner cam_april.zip (559 MB) and imu_april.zip (452 MB) with HTTP range requests.
set -e
OUT=${1:-/data/euroc}
URL="https://www.research-collection.ethz.ch/server/api/core/bitstreams/5732e864-10f1-49e7-befb-669ee29ff770/content"
SIZE=4416030888
HERE="$(cd "$(dirname "$0")" && pwd)"
mkdir -p "$OUT"
for S in cam_april imu_april; do
  if [ -s "$OUT/$S/mav0/imu0/data.csv" ]; then echo "already present: $OUT/$S"; continue; fi
  if [ ! -s "$OUT/$S.zip" ]; then
    python3 -I "$HERE/remote_zip.py" "$URL" $SIZE "calibration_datasets/$S/$S.zip" "$OUT/$S.zip.part"
    mv "$OUT/$S.zip.part" "$OUT/$S.zip"
  fi
  mkdir -p "$OUT/$S"
  python3 -I -c "import zipfile,sys; zipfile.ZipFile(sys.argv[1]).extractall(sys.argv[2])" "$OUT/$S.zip" "$OUT/$S"
  rm -rf "$OUT/$S/__MACOSX"
  ls "$OUT/$S/mav0"
done
