#!/usr/bin/env bash
# Create the training environment of the handover policy (Stage 1, docs/sim_handover_policy.md).
#
#   bash src/ranger_sim/tools/setup_handover_venv.sh [--fallback]
#
# A virtual environment at ${HANDOVER_VENV:-~/.venvs/handover-train} that sees the system
# site packages (the ROS Python's numpy 1.21.5 and yaml) and installs the pinned training
# libraries of config/handover_train_requirements.txt (--fallback: its "#fallback" set)
# with numpy held at the system's version. It never calls pip outside the environment and
# never uses --user; ~/.local is hidden (PYTHONNOUSERSITE=1: its pandas does not import
# with numpy 1.21.5). The guard exits 1 when the environment's numpy is not the system's,
# and the import check exits 1 when the libraries do not run with it: then delete the
# environment (rm -rf "$VENV") and try --fallback. Downloads about 200 MB (torch, CPU).
# Simulation only: nothing here touches ROS, a robot or a CAN bus.
set -euo pipefail

VENV="${HANDOVER_VENV:-$HOME/.venvs/handover-train}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REQUIREMENTS="$HERE/../config/handover_train_requirements.txt"
SYSTEM_PYTHON=/usr/bin/python3
SYSTEM_SITE=/usr/lib/python3/dist-packages
TORCH_INDEX=https://download.pytorch.org/whl/cpu
export PYTHONNOUSERSITE=1

case "${1:-}" in
  "") FALLBACK=0 ;;
  --fallback) FALLBACK=1 ;;
  *) echo "usage: $0 [--fallback]" >&2; exit 2 ;;
esac

numpy_line() {  # "<version> <file>" of numpy in the given Python
  "$1" -c 'import numpy; print(numpy.__version__, numpy.__file__)'
}

before="$(numpy_line "$SYSTEM_PYTHON")"
version="${before%% *}"
echo "system numpy: $before"

if [[ ! -x "$VENV/bin/python" ]]; then
  "$SYSTEM_PYTHON" -m venv --system-site-packages "$VENV"
fi
echo "numpy==$version" > "$VENV/constraints.txt"

pins="$VENV/requirements.txt"
if [[ "$FALLBACK" == 1 ]]; then
  sed -n 's/^#fallback //p' "$REQUIREMENTS" > "$pins"
else
  grep -v '^#' "$REQUIREMENTS" | grep -v '^[[:space:]]*$' > "$pins"
fi
echo "installing ($([[ "$FALLBACK" == 1 ]] && echo fallback || echo main) set):"
sed 's/^/  /' "$pins"
"$VENV/bin/python" -m pip install --upgrade pip
"$VENV/bin/python" -m pip install -c "$VENV/constraints.txt" --extra-index-url "$TORCH_INDEX" \
  -r "$pins"

# The guard: the environment must use the system's numpy, unchanged.
inside="$(numpy_line "$VENV/bin/python")"
if [[ "${inside%% *}" != "$version" || "${inside#* }" != "$SYSTEM_SITE"* ]]; then
  echo "GUARD FAILED: the environment's numpy is '$inside', not the system's '$before'." >&2
  echo "Delete the environment (rm -rf $VENV) and try --fallback." >&2
  exit 1
fi
echo "guard: the environment uses the system numpy ($inside)"

# The import check: the libraries run with this numpy.
"$VENV/bin/python" - <<'EOF'
import numpy, torch, gymnasium, stable_baselines3, sb3_contrib
torch.from_numpy(numpy.zeros(3))
torch.zeros(3).numpy()
gymnasium.spaces.Box(-2, 2, (399,), numpy.float32).sample()
print("import check: numpy", numpy.__version__, "torch", torch.__version__, "gymnasium",
      gymnasium.__version__, "stable_baselines3", stable_baselines3.__version__,
      "sb3_contrib", sb3_contrib.__version__)
EOF

after="$(numpy_line "$SYSTEM_PYTHON")"
if [[ "$after" != "$before" ]]; then
  echo "The ROS Python's numpy changed: '$before' -> '$after'." >&2
  exit 1
fi
echo "the ROS Python's numpy is unchanged: $after"
echo "ready: PYTHONNOUSERSITE=1 $VENV/bin/python src/ranger_sim/tools/train_handover_policy.py ..."
