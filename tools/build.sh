#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../amr_v3/jerk_study"
source env.sh
cmake -S native -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 1
mkdir -p final13/build
cp build/amr*.so final13/build/
matlab -singleCompThread -batch "mex('-R2018a','-outdir','matlab','native/hybridMex.cpp')"
cp matlab/hybridMex.mexa64 final13/matlab/
cp matlab/hybridMex.mexa64 ../matlab/
