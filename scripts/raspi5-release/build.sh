#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
#
# Build the downloadable qemu-raspi5 packages. The libraries are linked in,
# so a package runs without installing anything.
#
#   scripts/raspi5-release/build.sh TARGET...
#
#   macos-arm64 macos-x86_64                    on a Mac
#   linux-arm64 linux-x86_64 windows-x86_64     in Docker, on an arm64 host
#
# Packages the committed tree (HEAD). Results: build/release/out
set -euo pipefail

PFX=/qemu-raspi5
JOBS=${JOBS:-$(getconf _NPROCESSORS_ONLN)}

SOURCES="
zlib-1.3.1.tar.gz 9a93b2b7dfdac77ceba5a558a580e74667dd6fede4585b91eefb60f03b72df23 https://github.com/madler/zlib/releases/download/v1.3.1/zlib-1.3.1.tar.gz
libpng-1.6.59.tar.gz 86a3e4b501f7f50e392c4e456ea158893e9a595b1c63eb88c7bb9f6cf8772dad https://downloads.sourceforge.net/project/libpng/libpng16/1.6.59/libpng-1.6.59.tar.gz
pixman-0.46.4.tar.gz d09c44ebc3bd5bee7021c79f922fe8fb2fb57f7320f55e97ff9914d2346a591c https://www.cairographics.org/releases/pixman-0.46.4.tar.gz
glib-2.84.4.tar.xz 8a9ea10943c36fc117e253f80c91e477b673525ae45762942858aef57631bb90 https://download.gnome.org/sources/glib/2.84/glib-2.84.4.tar.xz
libslirp-4.9.1.tar.gz 3970542143b7c11e6a09a4d2b50f30a133473c41f15ed0bdcc3b7a1c450d9a5c https://gitlab.freedesktop.org/slirp/libslirp/-/archive/v4.9.1/libslirp-v4.9.1.tar.gz
opus-1.5.2.tar.gz 65c1d2f78b9f2fb20082c38cbe47c951ad5839345876e46941612ee87f9a7ce1 https://downloads.xiph.org/releases/opus/opus-1.5.2.tar.gz
SDL2-2.32.10.tar.gz 5f5993c530f084535c65a6879e9b26ad441169b3e25d789d83287040a9ca5165 https://github.com/libsdl-org/SDL/releases/download/release-2.32.10/SDL2-2.32.10.tar.gz
"

sha256() { if command -v sha256sum >/dev/null; then sha256sum "$1"; else shasum -a 256 "$1"; fi | cut -d' ' -f1; }

# tar without this computer's user name
pack() {
    if tar --version | grep -q bsdtar; then
        COPYFILE_DISABLE=1 tar --uid 0 --gid 0 --uname root --gname root "$@"
    else
        tar --owner=root:0 --group=root:0 "$@"
    fi
}

# everything a build needs, so that the builds themselves are offline
fetch() {
    mkdir -p "$REL/src" "$REL/out"
    echo "$SOURCES" | while read -r file sum url; do
        [ -n "$file" ] || continue
        [ -s "$REL/src/$file" ] || curl -fsSL --retry 3 -o "$REL/src/$file" "$url"
        [ "$(sha256 "$REL/src/$file")" = "$sum" ] || { echo "$file: wrong checksum" >&2; exit 1; }
    done
    [ -x "$REL/meson/bin/meson" ] || { python3 -m venv "$REL/meson"; "$REL/meson/bin/pip" -q install "$TOP"/python/wheels/meson-*.whl packaging; }
    if [ ! -s "$REL/src/glib-subprojects.tar" ]; then
        local t; t=$(mktemp -d "$REL/glib.XXXXXX")
        tar -xf "$REL/src/glib-2.84.4.tar.xz" -C "$t" --strip-components 1
        (cd "$t" && "$REL/meson/bin/meson" subprojects download pcre2 libffi proxy-libintl)
        rm -rf "$t"/subprojects/packagecache "$t"/subprojects/*/.git
        pack -cf "$REL/src/glib-subprojects.tar" -C "$t" subprojects
        rm -rf "$t"
    fi
    (cd "$TOP" && "$REL/meson/bin/meson" subprojects download dtc keycodemapdb berkeley-softfloat-3 berkeley-testfloat-3)
    git -C "$TOP" archive --format=tar HEAD >"$REL/src/qemu.tar"
    pack -cf "$REL/src/qemu-subprojects.tar" -C "$TOP" --exclude .git \
        subprojects/{dtc,keycodemapdb,berkeley-softfloat-3,berkeley-testfloat-3}
    git -C "$TOP" describe --tags --match 'v*' >"$REL/src/VERSION"
    # offered next to the packages, for the licenses of the libraries in them
    (cd "$REL/src" && pack -cf "$REL/out/qemu-raspi5-library-sources.tar" [!q]*.tar* qemu-subprojects.tar)
}

# compile TARGET SRC WORK OUT
compile() {
    local target=$1 src=$2 w=$3 out=$4 os=${1%-*} cpu=${1#*-} triple cc ar strip windres= cflags ldflags= ui xf
    local sys=$w/sys
    [ "$cpu" = arm64 ] && cpu=aarch64
    rm -rf "$w"; mkdir -p "$sys$PFX/lib/pkgconfig" "$w/bin"
    cflags="-O2 -ffile-prefix-map=$w=."
    case $os in
    macos)
        triple=${cpu/aarch64/arm64}-apple-darwin; cc="clang -arch ${cpu/aarch64/arm64} -mmacosx-version-min=13.0"
        ar=ar; strip=strip; xf=darwin; prefix=; ui="--enable-cocoa --enable-coreaudio" ;;
    linux)
        triple=$cpu-linux-gnu; prefix=$triple-; xf=linux; ui="--enable-sdl --audio-drv-list=sdl" ;;
    windows)
        triple=$cpu-w64-mingw32; prefix=$triple-; xf=windows; ldflags=-static; cflags="$cflags -DLIBSLIRP_STATIC"; ui="--enable-sdl --audio-drv-list=dsound,sdl" ;;
    esac
    [ $os = macos ] || { cc=${prefix}gcc; ar=${prefix}ar; strip=${prefix}strip; }
    [ $os = windows ] && windres="windres = '${prefix}windres'"

    # only the libraries built here, and what they need in turn
    cat >"$w/bin/pkg-config" <<EOF
#!/bin/sh
export PKG_CONFIG_LIBDIR='$sys$PFX/lib/pkgconfig' PKG_CONFIG_SYSROOT_DIR='$sys'
unset PKG_CONFIG_PATH
exec $(command -v pkg-config) --static "\$@"
EOF
    chmod +x "$w/bin/pkg-config"
    local q; q="'$(echo "$cc" | sed "s/ /', '/g")'"
    cat >"$w/cross.ini" <<EOF
[binaries]
c = [$q]
objc = [$q]
ar = '$ar'
strip = '$strip'
pkg-config = '$w/bin/pkg-config'
$windres
[host_machine]
system = '$xf'
cpu_family = '$cpu'
cpu = '$cpu'
endian = 'little'
EOF
    unpack() { mkdir -p "$w/$1"; tar -xf "$src/$1".tar.* -C "$w/$1" --strip-components 1; cd "$w/$1"; }
    mes() {
        CFLAGS="$cflags" LDFLAGS="$ldflags" $MESON setup _b --cross-file "$w/cross.ini" --prefix=$PFX --libdir=lib \
            --buildtype=release -Dc_args="$cflags" -Dc_link_args="$ldflags" --default-library=static --wrap-mode=nodownload "$@"
        $MESON compile -C _b -j "$JOBS"
        DESTDIR="$sys" $MESON install -C _b --no-rebuild >/dev/null
    }
    auto() {
        CC="$cc" AR="$ar" CFLAGS="$cflags" CPPFLAGS="-I$sys$PFX/include" LDFLAGS="-L$sys$PFX/lib $ldflags" PKG_CONFIG="$w/bin/pkg-config" \
            ./configure --host="$triple" --prefix=$PFX --disable-shared --enable-static "$@"
        make -j "$JOBS"; make install DESTDIR="$sys" >/dev/null
    }

    unpack zlib-1.3.1
    if [ $os = windows ]; then
        make -f win32/Makefile.gcc PREFIX="$prefix" CFLAGS="$cflags" libz.a
        make -f win32/Makefile.gcc PREFIX="$prefix" DESTDIR="$sys" BINARY_PATH=$PFX/bin INCLUDE_PATH=$PFX/include LIBRARY_PATH=$PFX/lib install
    else
        CHOST=$triple CC="$cc" AR="$ar" CFLAGS="$cflags" ./configure --static --prefix=$PFX
        make -j "$JOBS" libz.a; make install DESTDIR="$sys" >/dev/null
    fi
    unpack libpng-1.6.59; auto --disable-tools --disable-tests
    unpack pixman-0.46.4; mes -Dtests=disabled -Ddemos=disabled -Dopenmp=disabled -Dgtk=disabled -Dlibpng=disabled
    unpack opus-1.5.2; mes -Dtests=disabled -Dextra-programs=disabled -Ddocs=disabled
    unpack glib-2.84.4; tar -xf "$src/glib-subprojects.tar"
    mes -Dtests=false -Dselinux=disabled -Dlibmount=disabled -Dnls=disabled -Dintrospection=disabled \
        -Dsysprof=disabled -Ddtrace=disabled -Dsystemtap=disabled -Dman-pages=disabled -Dglib_debug=disabled
    unpack libslirp-4.9.1; mes
    [ $os = macos ] || { unpack SDL2-2.32.10; auto --disable-rpath; }

    mkdir "$w/qemu"; cd "$w/qemu"; tar -xf "$src/qemu.tar"; tar -xf "$src/qemu-subprojects.tar"
    mkdir _b; cd _b
    # shellcheck disable=SC2086
    PKG_CONFIG="$w/bin/pkg-config" ../configure --cross-prefix=$prefix --cc="$cc" --objcc="$cc" --host-cc=cc --python="$(dirname "$MESON")/python3" --cpu="$cpu" \
        --extra-cflags="$cflags" --extra-ldflags="$ldflags" \
        --target-list=aarch64-softmmu --without-default-features --enable-system --enable-tcg --enable-hmp --enable-tools \
        --enable-fdt=internal --enable-slirp --enable-pixman --enable-png --enable-vnc --enable-relocatable \
        --enable-install-blobs --enable-strip --prefix=$PFX --bindir=$PFX --with-pkgversion="$(cat "$src/VERSION")" $ui
    ninja -j "$JOBS"
    DESTDIR="$w/inst" ninja install >/dev/null

    local p=$w/pkg/qemu-raspi5 exe= data=share/qemu
    [ $os = windows ] && { exe=.exe; data=share; }
    mkdir -p "$p/$data" "$p/licenses"
    cp "$w/inst$PFX"/qemu-system-aarch64$exe "$w/inst$PFX"/qemu-img$exe "$p/"
    cp -R "$w/inst$PFX"/$data/keymaps "$w/inst$PFX"/$data/efi-*.rom "$p/$data/"
    cp ../COPYING ../COPYING.LIB ../LICENSE "$p/"
    local f n
    for f in "$w"/{zlib,libpng,pixman,opus,glib,libslirp,SDL2}-*/{LICENSE,COPYING,COPYRIGHT,LICENSE.txt} "$w"/glib-*/subprojects/{pcre2*,libffi,proxy-libintl}/{LICENCE,LICENSE,COPYING}*; do
        [ -f "$f" ] || continue
        n=$(basename "$(dirname "$f")"); cp -L "$f" "$p/licenses/$n-$(basename "$f")"
    done
    if [ $os = macos ]; then                # the icon's resource fork cannot be signed
        xattr -c "$p/qemu-system-aarch64" "$p/qemu-img"
        codesign --force -s - "$p/qemu-system-aarch64" "$p/qemu-img"
    fi
    cd "$w/pkg"
    if [ $os = windows ]; then
        python3 -m zipfile -c "$out/qemu-raspi5-$target.zip" qemu-raspi5
    else
        pack -czf "$out/qemu-raspi5-$target.tar.gz" qemu-raspi5
    fi
    cd "$out"; rm -rf "${w:?}"/*
    echo "BUILT $target"
}

if [ "${1:-}" = --inside ]; then            # in the container
    MESON=/opt/meson/bin/meson
    compile "$2" /src /work /out
    exit
fi

TOP=$(cd "$(dirname "$0")/../.." && pwd); REL=$TOP/build/release
[ $# -gt 0 ] || { sed -n '4,13s/^# \{0,1\}//p' "$0"; exit 1; }
[ "$1" = --fetch ] && { fetch; exit; }
[ -n "${NO_FETCH:-}" ] || fetch
for t; do
    case $t in
    macos-*) MESON=$REL/meson/bin/meson; (compile "$t" "$REL/src" "$REL/$t" "$REL/out") ;;
    linux-*|windows-*)
        docker build -q -t "qemu-raspi5-build:${t%-*}" -f "$TOP/scripts/raspi5-release/${t%-*}.docker" "$TOP/python/wheels"
        docker run --rm -e JOBS="${JOBS_DOCKER:-$(docker info -f '{{.NCPU}}')}" -v "$REL/src:/src:ro" -v "$REL/out:/out" \
            -v "$TOP/scripts/raspi5-release/build.sh:/build.sh:ro" "qemu-raspi5-build:${t%-*}" bash /build.sh --inside "$t" ;;
    *) echo "unknown target: $t" >&2; exit 1 ;;
    esac
done
