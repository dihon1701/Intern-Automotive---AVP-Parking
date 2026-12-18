#!/usr/bin/env bash
set -Eeuo pipefail

# ============================================================
# CONFIGURATION
# ============================================================

ORIGINAL_HOME="$HOME"
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

if [[ $# -lt 1 || $# -gt 2 ]]; then
    echo "Usage: $0 <NEW_OUTPUT_DIRECTORY> [CONFIG_JSON]"
    exit 2
fi

RUN_DIR="$(realpath -m -- "$1")"

CONFIG_FILE="${2:-$SCRIPT_DIR/configs/default.json}"

if [[ ! -f "$CONFIG_FILE" ]]; then
    echo "[STOP] Config file not found: $CONFIG_FILE"
    exit 1
fi

CONFIG_FILE="$(realpath -e -- "$CONFIG_FILE")"

if [[ -e "$RUN_DIR" ]]; then
    echo "[STOP] Output directory already exists:"
    echo "       $RUN_DIR"
    echo "Refusing to overwrite existing data."
    exit 2
fi

if [[ "$RUN_DIR" == "$ORIGINAL_HOME" ]]; then
    echo "[STOP] Unsafe output directory: HOME itself."
    exit 2
fi

if [[ ! -f "$SCRIPT_DIR/config_loader.py" ]]; then
    echo "[STOP] Missing config_loader.py"
    exit 1
fi

# Read normalized runtime paths from the validated JSON config.
if ! CONFIG_RUNTIME="$(
    python3 - "$SCRIPT_DIR" "$CONFIG_FILE" <<'PYCONFIG'
import sys

sys.path.insert(0, sys.argv[1])

from config_loader import load_config

config = load_config(sys.argv[2])
runtime = config["runtime"]

for key in ("metadrive_repo", "metadrive_venv", "ros_setup"):
    print(runtime[key])
PYCONFIG
)"; then
    echo "[STOP] Failed to load pipeline configuration."
    exit 1
fi

mapfile -t RUNTIME_VALUES <<< "$CONFIG_RUNTIME"

if [[ ${#RUNTIME_VALUES[@]} -ne 3 ]]; then
    echo "[STOP] Invalid runtime configuration."
    exit 1
fi

METADRIVE_REPO="${RUNTIME_VALUES[0]}"
METADRIVE_VENV="${RUNTIME_VALUES[1]}"
ROS_SETUP="${RUNTIME_VALUES[2]}"

PY="$METADRIVE_VENV/bin/python"

# Never place generated output inside source-code or runtime directories.
for protected_dir in "$SCRIPT_DIR" "$METADRIVE_REPO" "$METADRIVE_VENV"; do
    protected_real="$(realpath -m -- "$protected_dir")"

    case "$RUN_DIR/" in
        "$protected_real/"*)
            echo "[STOP] Output directory is inside a protected directory:"
            echo "       $protected_real"
            echo "Refusing to mix generated output with source/runtime files."
            exit 2
            ;;
    esac
done

# ============================================================
# PRE-FLIGHT CHECKS
# ============================================================

echo "========== PIPELINE PRE-FLIGHT =========="

for f in \
    export_metadrive_geometry_fine.py \
    analyze_metadrive_topology.py \
    classify_metadrive_lanes_fine.py \
    build_lanelet2_model_fine.py \
    build_metadrive_lanelet2_topology_fine.py \
    export_metadrive_lanelet2_fine.py \
    build_lanelet2_authoritative_topology_fine.py \
    validate_authoritative_topology_fine.py \
    lanelet2_routing_adapter_fine.py \
    test_lanelet2_routing_adapter_fine.py
do
    if [[ ! -f "$SCRIPT_DIR/$f" ]]; then
        echo "[STOP] Missing script: $SCRIPT_DIR/$f"
        exit 1
    fi
done

for f in config_loader.py io_utils.py validation.py; do
    if [[ ! -f "$SCRIPT_DIR/$f" ]]; then
        echo "[STOP] Missing shared module: $SCRIPT_DIR/$f"
        exit 1
    fi
done

[[ -d "$METADRIVE_REPO" ]] || {
    echo "[STOP] MetaDrive repository not found: $METADRIVE_REPO"
    exit 1
}

[[ -f "$METADRIVE_VENV/bin/activate" ]] || {
    echo "[STOP] MetaDrive virtual environment not found."
    exit 1
}

[[ -f "$ROS_SETUP" ]] || {
    echo "[STOP] ROS setup not found: $ROS_SETUP"
    exit 1
}

[[ -x "$PY" ]] || {
    echo "[STOP] Python interpreter not found: $PY"
    exit 1
}

ROS_PREFIX="$(cd -- "$(dirname -- "$ROS_SETUP")" && pwd -P)"
PYTHON_VERSION="$("$PY" -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')"
LANELET2_PYTHONPATH="$ROS_PREFIX/lib/python${PYTHON_VERSION}/site-packages"

[[ -f "$LANELET2_PYTHONPATH/lanelet2/__init__.py" ]] || {
    echo "[STOP] Lanelet2 Python binding not found:"
    echo "       $LANELET2_PYTHONPATH/lanelet2"
    exit 1
}

mkdir -p "$RUN_DIR"

export AVP_CONFIG_FILE="$CONFIG_FILE"
export AVP_OUTPUT_DIR="$RUN_DIR"

LOG_FILE="$RUN_DIR/pipeline.log"
CURRENT_STAGE="INITIALIZATION"
PIPELINE_STATUS="PASS"

exec > >(tee -a "$LOG_FILE") 2>&1

trap '
    rc=$?
    echo
    echo "[PIPELINE FAILED] Stage: $CURRENT_STAGE"
    echo "Exit code: $rc"
    echo "Log: $LOG_FILE"
    exit "$rc"
' ERR

echo "[OK] Source scripts: $SCRIPT_DIR"
echo "[OK] Output directory: $RUN_DIR"
echo "[OK] MetaDrive repository: $METADRIVE_REPO"
echo "[OK] MetaDrive environment: $METADRIVE_VENV"
echo "[OK] ROS2 setup: $ROS_SETUP"

# ============================================================
# HELPER FUNCTIONS
# ============================================================

stage() {
    CURRENT_STAGE="$1"
    echo
    echo "============================================================"
    echo "STAGE: $CURRENT_STAGE"
    echo "============================================================"
}

require_input() {
    if [[ ! -s "$RUN_DIR/$1" ]]; then
        echo "[STOP] Required input missing or empty: $1"
        return 1
    fi
    echo "[OK] Input: $1"
}

require_output() {
    if [[ ! -s "$RUN_DIR/$1" ]]; then
        echo "[STOP] Expected output missing or empty: $1"
        return 1
    fi
    echo "[OK] Output: $1"
}

# ============================================================
# STAGE 1 — METADRIVE GEOMETRY EXTRACTION
# ============================================================

stage "1/10 - Geometry extraction"

(
    cd "$METADRIVE_REPO"
    source "$METADRIVE_VENV/bin/activate"

    env -u PYTHONPATH "$PY" \
        "$SCRIPT_DIR/export_metadrive_geometry_fine.py"
)

require_output "metadrive_geometry_fine.json"

# ============================================================
# STAGE 2 — METADRIVE TOPOLOGY ANALYSIS
# ============================================================

stage "2/10 - Topology analysis"

require_input "metadrive_geometry_fine.json"

(
    cd "$METADRIVE_REPO"
    source "$METADRIVE_VENV/bin/activate"

    env -u PYTHONPATH "$PY" \
        "$SCRIPT_DIR/analyze_metadrive_topology.py"
)

require_output "metadrive_topology_report_fine.json"

# ============================================================
# STAGE 3 — LANE CLASSIFICATION
# ============================================================

stage "3/10 - Lane classification"

require_input "metadrive_geometry_fine.json"
require_input "metadrive_topology_report_fine.json"

(
    cd "$SCRIPT_DIR"
    "$PY" "$SCRIPT_DIR/classify_metadrive_lanes_fine.py"
)

require_output "metadrive_lane_classification_fine.json"

# ============================================================
# STAGE 4 — LANELET2 MODEL
# ============================================================

stage "4/10 - Lanelet2 model construction"

require_input "metadrive_lane_classification_fine.json"

(
    cd "$SCRIPT_DIR"
    "$PY" "$SCRIPT_DIR/build_lanelet2_model_fine.py"
)

require_output "metadrive_lanelet2_model_fine.json"

# ============================================================
# STAGE 5 — TOPOLOGY MAPPING
# ============================================================

stage "5/10 - Lanelet2 topology mapping"

require_input "metadrive_lanelet2_model_fine.json"
require_input "metadrive_topology_report_fine.json"

(
    cd "$SCRIPT_DIR"
    "$PY" "$SCRIPT_DIR/build_metadrive_lanelet2_topology_fine.py"
)

require_output "metadrive_lanelet2_topology_candidates_fine.json"

# ============================================================
# STAGE 6 — LANELET2 OSM EXPORT
# ============================================================

stage "6/10 - Lanelet2 OSM export"

require_input "metadrive_lanelet2_model_fine.json"
require_input "metadrive_lanelet2_topology_candidates_fine.json"

(
    cd "$SCRIPT_DIR"
    set +u
    source "$ROS_SETUP"
    set -u

    PYTHONPATH="$LANELET2_PYTHONPATH${PYTHONPATH:+:$PYTHONPATH}" \
        "$PY" "$SCRIPT_DIR/export_metadrive_lanelet2_fine.py"
)

require_output "metadrive_lanelet2_candidate_fine.osm"
require_output "metadrive_lanelet2_export_validation_fine.json"

STAGE6_STATUS="$(
    python3 - "$RUN_DIR/metadrive_lanelet2_export_validation_fine.json" <<'PYREPORT'
import json
import sys
from pathlib import Path

path = Path(sys.argv[1])

try:
    with path.open("r", encoding="utf-8") as f:
        report = json.load(f)
except Exception as exc:
    raise SystemExit(f"[STOP] Cannot read Stage 6 validation report: {exc}")

if not isinstance(report, dict):
    raise SystemExit("[STOP] Stage 6 validation report must be a JSON object.")

status = report.get("status")
if status not in {"PASS", "REVIEW_REQUIRED", "FAIL"}:
    raise SystemExit(f"[STOP] Invalid Stage 6 validation status: {status!r}")

print(status)
PYREPORT
)"

echo "[INFO] Stage 6 validation status: $STAGE6_STATUS"

case "$STAGE6_STATUS" in
    PASS)
        echo "[PASS] Stage 6 validation passed."
        ;;
    REVIEW_REQUIRED)
        PIPELINE_STATUS="REVIEW_REQUIRED"
        echo "[REVIEW_REQUIRED] Stage 6 completed with explained extra geometric transitions."
        ;;
    FAIL)
        echo "[STOP] Stage 6 validation status is FAIL."
        exit 1
        ;;
    *)
        echo "[STOP] Unexpected Stage 6 status: $STAGE6_STATUS"
        exit 1
        ;;
esac

# ============================================================
# STAGE 7 — AUTHORITATIVE TOPOLOGY MANIFEST
# ============================================================

stage "7/10 - Authoritative topology manifest"

require_input "metadrive_lanelet2_topology_candidates_fine.json"

(
    cd "$SCRIPT_DIR"
    "$PY" "$SCRIPT_DIR/build_lanelet2_authoritative_topology_fine.py"
)

require_output "metadrive_lanelet2_authoritative_topology_fine.json"

# ============================================================
# STAGE 8 — MANIFEST VALIDATION
# ============================================================

stage "8/10 - Authoritative topology validation"

require_input "metadrive_lanelet2_topology_candidates_fine.json"
require_input "metadrive_lanelet2_authoritative_topology_fine.json"

(
    cd "$SCRIPT_DIR"
    "$PY" "$SCRIPT_DIR/validate_authoritative_topology_fine.py"
)

# ============================================================
# STAGE 9 — ROUTING ADAPTER VALIDATION
# ============================================================

stage "9/10 - Lanelet2 routing adapter"

require_input "metadrive_lanelet2_candidate_fine.osm"
require_input "metadrive_lanelet2_authoritative_topology_fine.json"

(
    cd "$SCRIPT_DIR"
    set +u
    source "$ROS_SETUP"
    set -u

    PYTHONPATH="$LANELET2_PYTHONPATH${PYTHONPATH:+:$PYTHONPATH}" \
        "$PY" "$SCRIPT_DIR/lanelet2_routing_adapter_fine.py"
)

# ============================================================
# STAGE 10 — BFS ROUTING TEST
# ============================================================

stage "10/10 - BFS routing validation"

require_input "metadrive_lanelet2_candidate_fine.osm"
require_input "metadrive_lanelet2_authoritative_topology_fine.json"

(
    cd "$SCRIPT_DIR"
    set +u
    source "$ROS_SETUP"
    set -u

    PYTHONPATH="$LANELET2_PYTHONPATH${PYTHONPATH:+:$PYTHONPATH}" \
        "$PY" "$SCRIPT_DIR/test_lanelet2_routing_adapter_fine.py"
)

# ============================================================
# FINAL SUMMARY
# ============================================================

CURRENT_STAGE="FINAL SUMMARY"

echo
echo "Output directory:"
echo "$RUN_DIR"

echo
echo "Generated artifacts:"
for f in \
    metadrive_geometry_fine.json \
    metadrive_topology_report_fine.json \
    metadrive_lane_classification_fine.json \
    metadrive_lanelet2_model_fine.json \
    metadrive_lanelet2_topology_candidates_fine.json \
    metadrive_lanelet2_candidate_fine.osm \
    metadrive_lanelet2_export_validation_fine.json \
    metadrive_lanelet2_authoritative_topology_fine.json
do
    require_output "$f"
done

echo
echo "============================================================"
echo "             PIPELINE EXECUTION COMPLETED"
echo "============================================================"

echo "[INFO] All 10 stages returned exit code 0."
echo "[INFO] Pipeline validation status: $PIPELINE_STATUS"
echo "[PASS] All expected artifacts exist."

if [[ "$PIPELINE_STATUS" == "REVIEW_REQUIRED" ]]; then
    echo "[REVIEW_REQUIRED] Pipeline completed; inspect the Stage 6 validation report."
else
    echo "[PASS] Pipeline completed; all validations passed."
fi
echo "Log: $LOG_FILE"
