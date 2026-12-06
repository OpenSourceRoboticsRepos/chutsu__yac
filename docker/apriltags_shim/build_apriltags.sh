#!/bin/bash
# Replacement for the deleted github.com/chutsu/apriltag ("modified AprilTags by Michael Kaess",
# which yac includes as <AprilTags/TagDetector.h> and links as libapriltags.a).
# Source: the same author's vendored copy of the Kaess / ETHZ (Kalibr ethz_apriltag2) detector in
# github.com/chutsu/cartesian (deps/src/ethz_apriltag, pinned commit), namespace renamed to AprilTags,
# plus the AprilGridDetector type yac expects (a const-callable 36h11 detector, black border 2 = Kalibr AprilGrid).
set -e
SHA=${CARTESIAN_SHA:-929485263f1310e5794bf0f523f11a8450c7081b}
PREFIX=${1:-/opt/yac}
cd "$PREFIX/src"
git init -q cartesian && cd cartesian
git remote add origin https://github.com/chutsu/cartesian
git config extensions.partialClone origin
git fetch -q --depth 1 --filter=blob:none origin "$SHA"
git sparse-checkout init --cone
git sparse-checkout set deps/src/ethz_apriltag
git checkout -q FETCH_HEAD
cp -r deps/src/ethz_apriltag "$PREFIX/src/apriltags" && cd "$PREFIX/src/apriltags"
mv include/ethz_apriltag include/AprilTags
grep -rl ethz_apriltag . | xargs sed -i 's/ethz_apriltag/AprilTags/g'
# AprilGridDetector: inserted before the final #endif of TagDetector.h
python3 - include/AprilTags/TagDetector.h <<'PY'
import sys
p = sys.argv[1]; s = open(p).read()
add = '''
namespace AprilTags {
// [replication shim] AprilGrid detector as used by yac: 36h11 family, black border of 2 bits.
struct AprilGridDetector {
  std::vector<TagDetection> extractTags(const cv::Mat &image) const {
    TagDetector detector(tagCodes36h11, 2);
    return detector.extractTags(image);
  }
};
} // namespace AprilTags
'''
i = s.rfind('#endif'); open(p, 'w').write(s[:i] + add + '\n' + s[i:])
PY
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$PREFIX"
make -j3 && make install
mv "$PREFIX/lib/libAprilTags.a" "$PREFIX/lib/libapriltags.a"
