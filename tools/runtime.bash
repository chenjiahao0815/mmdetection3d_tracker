# 用 source 加载，仅影响当前终端。已配置 SDK 时优先使用用户的设置。
export ONNXRUNTIME_ROOT="${ONNXRUNTIME_ROOT:-$HOME/.local/opt/onnxruntime-gpu-1.22.0}"
for tracker_lib in "$HOME"/.local/lib/python3.*/site-packages/nvidia/*/lib "$ONNXRUNTIME_ROOT/lib"; do
  if [[ -d "$tracker_lib" && ":${LD_LIBRARY_PATH:-}:" != *":$tracker_lib:"* ]]; then
    export LD_LIBRARY_PATH="$tracker_lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  fi
done
unset tracker_lib
