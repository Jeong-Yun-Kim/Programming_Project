#!/usr/bin/env bash
# Lightweight compose self test with a locally present image (never pulls):
# CDI GPU under network_mode none, and shared loopback between two
# containers (docker/compose.selftest.yaml). Writes
# results/docker_validation/<UTC>-selftest/selftest.txt.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/compose_env.sh"
file="${PROJECT_ROOT}/docker/compose.selftest.yaml"
folder="${DOCKER_EVIDENCE_DIR}/$(date -u +%Y%m%dT%H%M%SZ)-selftest"
mkdir -p "${DOCKER_EVIDENCE_DIR}"
mkdir "${folder}"
cleanup() { docker compose -f "${file}" down --timeout 5 > /dev/null 2>&1 || true; }
trap cleanup EXIT

result=PASS
gpu=$(docker compose -f "${file}" run --rm gpu 2>&1) || result=FAIL
echo "${gpu}" | tee "${folder}/gpu.txt"
grep -q '^VULKAN_ICD [1-9]' <<< "${gpu}" || result=FAIL
grep -q '^INTERFACES lo $' <<< "${gpu}" || result=FAIL

docker compose -f "${file}" up --detach net-owner > /dev/null
net=$(docker compose -f "${file}" run --rm net-peer 2>&1) || result=FAIL
echo "${net}" | tee "${folder}/net.txt"
grep -q '^REPLY shared-loopback-ok$' <<< "${net}" || result=FAIL
grep -q '^INTERFACES lo$' <<< "${net}" || result=FAIL

echo "SELFTEST ${result}" | tee "${folder}/selftest.txt"
[[ ${result} == PASS ]]
