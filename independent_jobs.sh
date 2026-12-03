#!/bin/bash
# independent_jobs.sh - Submit independent static MDHODBRP LSF jobs on DTU HPC.
# Run from a login node in the repo root (build first with: make).
#
# Optional environment overrides:
#   INST_DIR=instances_parallel1   # root containing instance subfolders or flat *.csv dir
#   TT=/path/to/travel_time.csv    # default: <repo>/travel_time_updated3.csv
#   OUT_DIR=results_static         # outputs go to kpi/, passengers/, logs/ (and full/ if WRITE_FULL=1)
#   SEEDS=10   THREADS=1   MEM=4GB   WALLTIME=24:00
#   DEPOTS="5825 5826 5827"   CAPS="4 8 12"
#   FLEET_ARGS="--number_vehicles1 15 --number_vehicles2 8 --number_vehicles3 0"
#   WRITE_FULL=1                   # also write full route dumps compatible with audit_sa.py / matheuristic.py
#   EXTRA_ARGS="--greedy_only"     # any additional flags forwarded to ./mdodbrp_static
#   DRY_RUN=1                      # print bsub commands without submitting

set -euo pipefail
shopt -s nullglob

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
cd "$SCRIPT_DIR"

INST_DIR="${INST_DIR:-instances_parallel}"
TT="${TT:-${SCRIPT_DIR}/travel_time_updated3.csv}"
OUT_DIR="${OUT_DIR:-${SCRIPT_DIR}/results_static}"
SEEDS="${SEEDS:-10}"
THREADS="${THREADS:-1}"
MEM="${MEM:-4GB}"
WALLTIME="${WALLTIME:-24:00}"
DEPOTS="${DEPOTS:-5825 5826 5827}"
CAPS="${CAPS:-4 8 12}"
FLEET_ARGS="${FLEET_ARGS:---number_vehicles1 15 --number_vehicles2 8 --number_vehicles3 0}"
WRITE_FULL="${WRITE_FULL:-0}"
EXTRA_ARGS="${EXTRA_ARGS:-}"
DRY_RUN="${DRY_RUN:-0}"

if [ ! -x "./mdodbrp_static" ]; then
    echo "ERROR: ./mdodbrp_static not found or not executable. Build first with: make" >&2
    exit 1
fi
if [ ! -f "$TT" ]; then
    echo "ERROR: travel time file not found: $TT" >&2
    exit 1
fi

read -r -a DEPOT_ARR <<< "$DEPOTS"
read -r -a CAP_ARR <<< "$CAPS"

mkdir -p "$OUT_DIR/kpi" "$OUT_DIR/passengers" "$OUT_DIR/logs"
if [ "$WRITE_FULL" = "1" ]; then
    mkdir -p "$OUT_DIR/full"
fi

get_filename_requests() {
    local folder_name=$1
    case $folder_name in
        festival*)
            echo "1"
            ;;
        commuting*)
            echo "2"
            ;;
        concert*|nightlife*)
            echo "3"
            ;;
        *)
            echo "3"
            ;;
    esac
}

folders=("$INST_DIR"/*/)
if [ ${#folders[@]} -eq 0 ]; then
    folders=("$INST_DIR/")
fi

counterx=6
submitted=0

for folder in "${folders[@]}"; do
    folder_clean="${folder%/}"
    jobname=$(basename "$folder_clean")
    filename_requests=$(get_filename_requests "$jobname")
    files=("$folder_clean"/*.csv)
    if [ ${#files[@]} -eq 0 ]; then
        continue
    fi

    for input_file in "${files[@]}"; do
        file_basename=$(basename "$input_file" .csv)
        safe_base="${file_basename//,/_}"
        abs_input_file="$(cd "$(dirname "$input_file")" && pwd)/$(basename "$input_file")"

        for iter in $(seq 1 "$SEEDS"); do
            counterx=$((counterx + 1))
            seed1=$((111 + counterx))
            tag="${jobname}_${safe_base}_s${seed1}"
            kpi_file="${OUT_DIR}/kpi/${tag}_kpi.csv"
            pax_file="${OUT_DIR}/passengers/${tag}_passengers.csv"
            log_out="${OUT_DIR}/logs/${tag}.out"
            log_err="${OUT_DIR}/logs/${tag}.err"

            full_flag=""
            if [ "$WRITE_FULL" = "1" ]; then
                full_flag=" --output_file $(printf '%q' "${OUT_DIR}/full/${tag}.txt")"
            fi
            extra_flag=""
            if [ -n "$EXTRA_ARGS" ]; then
                extra_flag=" ${EXTRA_ARGS}"
            fi

            cmd="cd $(printf '%q' "$SCRIPT_DIR") && ./mdodbrp_static"
            cmd+=" --filename_requests ${filename_requests} $(printf '%q' "$abs_input_file")"
            cmd+=" --filename_travel_time $(printf '%q' "$TT")"
            cmd+=" --kpi_file $(printf '%q' "$kpi_file")"
            cmd+=" --passenger_file $(printf '%q' "$pax_file")"
            cmd+="${full_flag}"
            cmd+=" --number_depots ${#DEPOT_ARR[@]} --depot ${DEPOTS}"
            cmd+=" --type_vehicles ${#CAP_ARR[@]} --capacity_vehicles ${CAPS}"
            cmd+=" ${FLEET_ARGS}"
            cmd+=" --seed ${seed1} --threads ${THREADS}"
            cmd+=" --init_temperature 1.3 --lambda 0.9 --maxnrep 350 --increase_rep 800"
            cmd+="${extra_flag}"

            if [ "$DRY_RUN" = "1" ]; then
                echo "[DRY_RUN] bsub -J ${tag} -q hpc -n ${THREADS} -R span[hosts=1] -R rusage[mem=${MEM}] -M ${MEM} -W ${WALLTIME} -o ${log_out} -e ${log_err} ${cmd}"
            else
                bsub -J "${tag}" \
                     -q hpc \
                     -n "${THREADS}" \
                     -R "span[hosts=1]" \
                     -R "rusage[mem=${MEM}]" \
                     -M "${MEM}" \
                     -W "${WALLTIME}" \
                     -o "${log_out}" \
                     -e "${log_err}" \
                     "${cmd}"
            fi
            submitted=$((submitted + 1))
        done
    done
done

echo "Queued ${submitted} job(s). After completion, combine KPIs with:"
echo "  awk 'FNR==1 && NR!=1 {next} {print}' ${OUT_DIR}/kpi/*_kpi.csv > ${OUT_DIR}/summary_kpi.csv"
