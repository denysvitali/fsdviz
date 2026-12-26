#!/usr/bin/env bash
# browser-libs.sh [BROWSER_EXECUTABLE...]: make Playwright's Chromium start without root.
# Finds the shared libs ldd reports missing, maps each soname to its Debian package (Contents
# index), downloads the .deb (SHA256 from the Packages index) and extracts it under $out.
# Repeats until nothing is missing (new libs bring their own deps). Last stdout line = the
# LD_LIBRARY_PATH to use; everything else goes to stderr. No arg: whichever of Playwright's
# chromium and headless shell are installed (fails only if neither is).
set -euo pipefail

out=${FSDVIZ_BROWSER_LIBS:-${XDG_CACHE_HOME:-$HOME/.cache}/fsdviz/browser-libs}
libpath="$out/usr/lib/x86_64-linux-gnu:$out/lib/x86_64-linux-gnu"
mirror=https://deb.debian.org/debian
max_passes=8 max_pkgs=80 # bounds: a well-formed tree needs ~3 passes / ~20 packages

die() { echo "browser-libs: $*" >&2; exit 1; }
log() { echo "browser-libs: $*" >&2; }

exes=("$@")
if [ ${#exes[@]} -eq 0 ]; then
	# No arg: every Chromium Playwright (ui dir) would launch that is installed. Playwright has no
	# public API for the headless shell, so ask its registry (playwright-core).
	ui=$(cd "$(dirname "$0")/.." && pwd)
	found=$(cd "$ui" && node -e '
		const { registry } = require("playwright-core/lib/coreBundle").registry;
		for (const n of ["chromium", "chromium-headless-shell"]) console.log(registry.findExecutable(n).executablePath());') ||
		die "cannot ask Playwright for its browsers (run pnpm install --frozen-lockfile in $ui, or pass the executable)"
	mapfile -t exes <<<"$found"
	for i in "${!exes[@]}"; do [ -x "${exes[$i]}" ] || unset 'exes[i]'; done
	[ ${#exes[@]} -gt 0 ] || die "no Playwright Chromium installed (pnpm exec playwright install chromium-headless-shell)"
	exes=("${exes[@]}")
fi
for e in "${exes[@]}"; do [ -x "$e" ] || die "$e: not an executable (pnpm exec playwright install chromium-headless-shell?)"; done

# Sonames still unresolved with our dirs on the path.
missing() { LD_LIBRARY_PATH=$libpath ldd "${exes[@]}" 2>/dev/null | awk '/=> not found/{print $1}' | sort -u; }

[ -z "$(missing)" ] && { echo "$libpath"; exit 0; }

# shellcheck source=/dev/null
. /etc/os-release
[ "${ID:-}" = debian ] && [ "$(dpkg --print-architecture 2>/dev/null)" = amd64 ] ||
	die "only Debian amd64 is supported here; elsewhere install the deps as root: pnpm exec playwright install-deps chromium"
suite=${VERSION_CODENAME:?no VERSION_CODENAME in /etc/os-release}

mkdir -p "$out/.debs" "$out/.index"
exec 9>"$out/.lock" && flock 9 # parallel runs share one tree

# Reduced indexes, cached for a week: "soname pkg" and "pkg filename sha256".
idx="$out/.index"
fetch_index() {
	[ -n "$(find "$idx/$suite.pkgs" -mtime -7 2>/dev/null)" ] && [ "${1:-}" != force ] && return 0
	log "fetching $suite indexes from $mirror (~20 MB, once)"
	curl -fsSL "$mirror/dists/$suite/main/Contents-amd64.gz" | zcat |
		awk '$1 ~ /^(usr\/)?lib\/x86_64-linux-gnu\/[^\/]+\.so/ {
			n = split($1, p, "/"); split($NF, q, ","); sub(/.*\//, "", q[1]); print p[n], q[1] }' \
		>"$idx/$suite.so.tmp" || die "cannot fetch the Contents index"
	curl -fsSL "$mirror/dists/$suite/main/binary-amd64/Packages.xz" | xz -dc |
		awk '/^Package: /{p=$2} /^Filename: /{f=$2} /^SHA256: /{s=$2} /^$/{if(p)print p, f, s; p=""}' \
		>"$idx/$suite.pkgs.tmp" || die "cannot fetch the Packages index"
	mv "$idx/$suite.so.tmp" "$idx/$suite.so" && mv "$idx/$suite.pkgs.tmp" "$idx/$suite.pkgs"
}
fetch_index

installed() { [[ $(dpkg-query -W -f='${Status}' "$1" 2>/dev/null) == *"ok installed" ]]; }

# Download (cached, SHA256-checked) and extract one package; one index refresh on a stale entry.
get() {
	local pkg=$1 f sum deb
	read -r f sum < <(awk -v p="$pkg" '$1==p{print $2, $3; exit}' "$idx/$suite.pkgs") || die "$pkg: not in the $suite index"
	deb="$out/.debs/${f##*/}"
	if [ ! -f "$deb" ] && ! { curl -fsSL -o "$deb.tmp" "$mirror/$f" && mv "$deb.tmp" "$deb"; }; then
		[ "${2:-}" = retry ] && die "$pkg: download failed ($mirror/$f)"
		fetch_index force && get "$pkg" retry && return
	fi
	echo "$sum  $deb" | sha256sum -c --quiet - >&2 || { rm -f "$deb"; die "$pkg: SHA256 mismatch"; }
	dpkg-deb -x "$deb" "$out"
}

declare -A done_pkgs=()
for ((pass = 1; pass <= max_passes; pass++)); do
	mapfile -t libs < <(missing)
	[ ${#libs[@]} -eq 0 ] && { log "all libs present in $out"; echo "$libpath"; exit 0; }
	log "pass $pass: missing ${libs[*]}"
	for so in "${libs[@]}"; do
		pkg=$(awk -v s="$so" '$1==s{print $2; exit}' "$idx/$suite.so")
		[ -n "$pkg" ] || die "$so: no $suite package ships it"
		[ -n "${done_pkgs[$pkg]:-}" ] && continue
		if [ "$pkg" = libc6 ] || installed "$pkg"; then die "$so: $pkg is installed but the lib is not found (broken system?)"; fi
		[ ${#done_pkgs[@]} -lt $max_pkgs ] || die "more than $max_pkgs packages needed; giving up"
		log "  $so <- $pkg"
		get "$pkg"
		done_pkgs[$pkg]=1
	done
done
die "libs still missing after $max_passes passes: $(missing | tr '\n' ' ')"
