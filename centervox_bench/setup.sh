# Run from centervox_bench. Keep the VAMP sources and Panda inputs local.
set -euo pipefail
rev=c71bf2bf2b524c7b16d235cc6a016fdf60cfb0f4
path=vcc-reproduction/vamp-vcc
cd ..
if [[ ! -d $path ]]; then
    git cat-file -e "$rev^{commit}" 2>/dev/null || git fetch --depth=1 origin "$rev"
    git archive "$rev" "$path" | tar -x
fi
if [[ $(git hash-object "$path/src/impl/vamp/collision/filter_centervox.hh") != 44dbc1d27778daf527052ab4e778e3f39e63cf0e ]]; then
    echo "Expected the CenterVox baseline from $rev in $path" >&2
    exit 1
fi
