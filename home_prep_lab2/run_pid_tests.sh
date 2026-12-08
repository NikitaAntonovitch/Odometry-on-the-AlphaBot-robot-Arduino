#!/usr/bin/env bash
# runs the C++ PID math tests (compile + execute)
# NOTE: on MSYS2/git-bash Windows hosts g++ needs ucrt64 on PATH for DLL resolution
set -e
cd "$(dirname "$0")"
if [[ "$OSTYPE" == msys* || "$OSTYPE" == cygwin* ]]; then
  if [ -d /c/msys64/ucrt64/bin ]; then export PATH="/c/msys64/ucrt64/bin:$PATH"; fi
fi
g++ -std=c++17 -O2 -Wall -o pid_test pid_test.cpp
./pid_test
