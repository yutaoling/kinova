#!/bin/sh
set -eu
dirname=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
cd "$dirname"
export LD_LIBRARY_PATH="$dirname/lib:$dirname/../API${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec ./DevelopmentCenter "$@"
