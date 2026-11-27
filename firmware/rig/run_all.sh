#!/usr/bin/env bash
# ARM_A5 end-to-end gate run (WSL). Sequential; ninja/ctest capped at 4 jobs.
#   bash rig/run_all.sh
set -u
cd "$(dirname "$0")/.."
LOGS=logs
mkdir -p "$LOGS"
source ~/venvs/wbs/bin/activate
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1

rm -rf fw/build
cmake -S fw -B fw/build -G Ninja -DCMAKE_BUILD_TYPE=Release > "$LOGS/cmake_configure.log" 2>&1
echo "configure_exit=$?" | tee "$LOGS/gates.txt"
cmake --build fw/build -j 4 > "$LOGS/build.log" 2>&1
echo "build_exit=$?" | tee -a "$LOGS/gates.txt"
echo "build_warnings=$(grep -ciE 'warning' "$LOGS/build.log")" | tee -a "$LOGS/gates.txt"
echo "arm_elf=$(test -f fw/build/arm_a5_stm32h723.elf && echo present || echo missing)" | tee -a "$LOGS/gates.txt"
arm-none-eabi-size fw/build/arm_a5_stm32h723.elf > "$LOGS/arm_size.txt" 2>&1
(cd fw/build && ctest -j 4 --output-on-failure) > "$LOGS/ctest.log" 2>&1
echo "ctest_exit=$?" | tee -a "$LOGS/gates.txt"
grep -E "tests passed" "$LOGS/ctest.log" | tee -a "$LOGS/gates.txt"
python rig/run_fil.py > "$LOGS/fil_run.log" 2>&1
echo "fil_exit=$?" | tee -a "$LOGS/gates.txt"
grep -E "cases passed" "$LOGS/fil_run.log" | tee -a "$LOGS/gates.txt"
sha256sum fw/build/arm_a5_stm32h723.elf fw/build/libarm_fil.so rig/arm4/arm4.xml > "$LOGS/artifact_sha256.txt"
(cd fw/firmware && sha256sum -c ../WBR_REUSED.sha256) > "$LOGS/wbr_reuse_check.txt" 2>&1
echo "wbr_reuse_exit=$?" | tee -a "$LOGS/gates.txt"
