# Запускайте из centervox_bench. Исходники VAMP и данные Panda остаются локально.
set -euo pipefail
rev=c71bf2bf2b524c7b16d235cc6a016fdf60cfb0f4
path=vcc-reproduction/vamp-vcc
cd ..
if [[ ! -d $path ]]; then
    git cat-file -e "$rev^{commit}" 2>/dev/null || git fetch --depth=1 origin "$rev"
    git archive "$rev" "$path" | tar -x
fi
if [[ $(git hash-object "$path/src/impl/vamp/collision/filter_centervox.hh") != 44dbc1d27778daf527052ab4e778e3f39e63cf0e ]]; then
    echo "В каталоге $path ожидается исходная версия CenterVox из коммита $rev" >&2
    exit 1
fi
