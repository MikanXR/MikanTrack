#!/usr/bin/env bash
#
# Checks the NVIDIA libraries of an unpacked release whose fetch-nvidia.sh has been run:
# the CUDA provider library is there, every library the provider libraries and the
# NVIDIA libraries link that the folder holds resolves to the folder's copy, and the
# provider library links no NVIDIA library the fetch did not bring.
#
#   tools/linux/check_cuda_tree.sh <folder the tarball was unpacked into>
#
# The provider library carries no run path. In the app the NVIDIA libraries are loaded by
# path before it, which LD_LIBRARY_PATH stands in for here. What the folder does not hold
# is the NVIDIA driver's, and is not checked.

set -uo pipefail

if [[ $# -ne 1 ]]; then
	echo "usage: $0 <unpacked folder>" >&2
	exit 2
fi

FOLDER="$(cd "$1" && pwd)" || exit 2

test -f "${FOLDER}/libonnxruntime_providers_cuda.so" || { echo "the CUDA provider is not in the folder"; exit 1; }

failed=0
for elf in "${FOLDER}"/libonnxruntime_providers_*.so "${FOLDER}"/libcu*.so* "${FOLDER}"/libnvrtc*.so*; do
	resolved="$(LD_LIBRARY_PATH="${FOLDER}" ldd "${elf}")"
	while read -r name arrow path rest; do
		if [[ "${arrow}" == "=>" && -e "${FOLDER}/${name}" && "${path}" != "${FOLDER}/${name}" ]]; then
			echo "$(basename "${elf}") resolves ${name} to ${path}, not the folder's copy"
			failed=1
		fi
	done <<< "${resolved}"
done

# A CUDA or cuDNN library the provider links and the folder lacks is one the list no
# longer covers, which a newer ONNX Runtime would bring about
while read -r name arrow path rest; do
	if [[ "${name}" == libcu*.so* || "${name}" == libnv*.so* ]] && [[ ! -e "${FOLDER}/${name}" ]]; then
		echo "the CUDA provider links ${name}, which the fetch did not bring"
		failed=1
	fi
done <<< "$(LD_LIBRARY_PATH="${FOLDER}" ldd "${FOLDER}/libonnxruntime_providers_cuda.so")"

echo "===== ldd libonnxruntime_providers_cuda.so ====="
LD_LIBRARY_PATH="${FOLDER}" ldd "${FOLDER}/libonnxruntime_providers_cuda.so"
exit "${failed}"
