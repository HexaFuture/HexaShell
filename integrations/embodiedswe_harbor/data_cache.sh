# Source in the benchmark shell with the path to an existing data directory.
# A local Docker engine owns the image layers and BuildKit cache independently.
embodiedswe_data_cache() {
    local data root_device data_device docker_root cache path
    data=$(cd -P -- "${1:?Pass the data directory}" && pwd) || return 1
    root_device=$(stat -Lc %d /) || return 1
    data_device=$(stat -Lc %d "$data") || return 1
    if [[ "$data_device" == "$root_device" ]]; then
        echo "EmbodiedSWE cache would use the system disk ($data)" >&2
        return 1
    fi
    docker_root=$(docker info --format '{{.DockerRootDir}}') || return 1
    if [[ $(stat -Lc %d "$docker_root") != "$data_device" ]]; then
        echo "Select a local Docker engine with its data root on $data's filesystem ($docker_root)" >&2
        return 1
    fi
    cache="$data/embodiedswe-cache"
    for path in "$cache"{,/tmp,/xdg,/buildx,/pip,/uv,/huggingface,/huggingface/hub,/huggingface/datasets,/torch,/cuda,/triton,/pycache,/matplotlib}; do
        mkdir -p -m 700 -- "$path" || return 1
        if [[ $(stat -Lc %d "$path") != "$data_device" || ! -w "$path" ]]; then
            echo "Expected a writable cache on the data disk ($path)" >&2
            return 1
        fi
    done
    export HEXASHELL_EMBODIEDSWE_CACHE="$cache"
    export TMPDIR="$cache/tmp" TMP="$cache/tmp" TEMP="$cache/tmp"
    export XDG_CACHE_HOME="$cache/xdg" BUILDX_CONFIG="$cache/buildx"
    export PIP_CACHE_DIR="$cache/pip" UV_CACHE_DIR="$cache/uv" PYTHONPYCACHEPREFIX="$cache/pycache"
    export HF_HOME="$cache/huggingface" HF_HUB_CACHE="$cache/huggingface/hub"
    export HUGGINGFACE_HUB_CACHE="$HF_HUB_CACHE" HF_DATASETS_CACHE="$HF_HOME/datasets"
    export TORCH_HOME="$cache/torch" CUDA_CACHE_PATH="$cache/cuda" TRITON_CACHE_DIR="$cache/triton"
    export MPLCONFIGDIR="$cache/matplotlib"
}
embodiedswe_data_cache "$@"
