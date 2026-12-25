#!/bin/sh
# Runs an unpacked macOS or Linux package as a new operator's machine would: no home, none of this
# shell's environment, and on macOS nothing of Homebrew's in reach. No sound card and no serial port
# is opened, and nothing is written. Where there is a screen, --window also opens the real window,
# which reads its own picture back.
#
#   sh packaging/try_package.sh FOLDER [--window]
set -eu

package=$(cd "$1" && pwd)
clean="env -i HOME=/nonexistent PATH=/usr/bin:/bin"
programs=$package
case $(uname) in
Darwin)
    programs=$package/ProjectUltra.app/Contents/MacOS
    hidden='(version 1)(allow default)(deny file-read* (subpath "/opt/homebrew") (subpath "/usr/local"))'
    alone() { $clean sandbox-exec -p "$hidden" "$@"; }
    ;;
*)
    alone() { $clean "$@"; }
    ;;
esac

# try WORDS PROGRAM ARGUMENTS...: it must succeed and say WORDS.
try() {
    words=$1
    program=$2
    shift 2
    status=0
    said=$(alone "$programs/$program" "$@" 2>&1) || status=$?
    case $said in
    *"$words"*) ;;
    *) status="$status, without \"$words\"" ;;
    esac
    if [ "$status" != 0 ]; then
        echo "FAILED  $program $*: ended with $status, and said:"
        echo "$said"
        exit 1
    fi
    echo "ok      $program $*"
}

version=$(sed -n '1s/^ProjectUltra \([^,]*\),.*/\1/p' "$package/PARTS.txt")
for program in "$programs"/ultra_* "$programs"/station_live; do
    try "$version" "$(basename "$program")" --version
done
try "Output devices" station_live --list
try "Yaesu FT-891" station_live --radios
try "" station_live --self-test
try "" ultra_gui --self-test
try "Output devices" ultra_tnc --list
if [ "${2:-}" = --window ]; then
    try "" ultra_gui --check-window
fi
for file in GUIDE.txt LICENSE.txt licences/LGPL-2.1.txt; do
    if [ ! -s "$package/$file" ]; then
        echo "FAILED  $file is missing or empty"
        exit 1
    fi
done
echo "The package runs."
