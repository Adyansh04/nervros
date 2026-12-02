#!/usr/bin/env bash
# Downloads the models nervros-speech reads by default: Parakeet-TDT-0.6B-v3 (int8, 25 European
# languages, 490 MB to download) and Silero VAD, from sherpa-onnx's releases.
#
#   scripts/speech-models.sh [folder]     # default ~/.cache/nervros/speech
set -euo pipefail

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    echo "usage: $0 [folder]   (default ~/.cache/nervros/speech)"
    exit 0
fi
readonly DIR="${1:-${HOME}/.cache/nervros/speech}"
readonly RELEASE="https://github.com/k2-fsa/sherpa-onnx/releases/download/asr-models"
readonly MODEL="sherpa-onnx-nemo-parakeet-tdt-0.6b-v3-int8"

mkdir -p "${DIR}"
# Unpacked beside the target and moved in whole, so an interrupted download leaves no half model.
part="$(mktemp -d "${DIR}/.part.XXXXXX")"
trap 'rm -rf "${part:?}"' EXIT
if [[ ! -d "${DIR}/${MODEL}" ]]; then
    curl -fL --progress-bar "${RELEASE}/${MODEL}.tar.bz2" | tar -xj -C "${part}"
    mv "${part}/${MODEL}" "${DIR}/${MODEL}"
fi
if [[ ! -f "${DIR}/silero_vad.onnx" ]]; then
    curl -fL --progress-bar -o "${part}/silero_vad.onnx" "${RELEASE}/silero_vad.onnx"
    mv "${part}/silero_vad.onnx" "${DIR}/silero_vad.onnx"
fi
echo "speech models in ${DIR}"
