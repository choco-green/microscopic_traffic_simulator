#!/bin/sh
set -eu

SCRIPT_DIR=$(CDPATH= cd "$(dirname "$0")" && pwd)
REPO_ROOT=$(CDPATH= cd "$SCRIPT_DIR/.." && pwd)
cd "$REPO_ROOT"

OUT_DIR=${OUT_DIR:-out/evaluation}
RUN_DIR="$OUT_DIR/runs"
SUMMARY_CSV="$OUT_DIR/summary.csv"
COMPARISONS_CSV="$OUT_DIR/comparisons.csv"

STEPS=${STEPS:-6000}
DT=${DT:-0.1}
SAMPLE_EVERY=${SAMPLE_EVERY:-10}
SEED=${SEED:-3201}
LOW_DEMAND_FACTOR=${LOW_DEMAND_FACTOR:-0.5}
HIGH_DEMAND_FACTOR=${HIGH_DEMAND_FACTOR:-1.5}
LOW_SPEED_MS=${LOW_SPEED_MS:-13.4112}
STOP_SPEED_MS=${STOP_SPEED_MS:-2}
MS_TO_MPH=2.2369362921
SCENARIOS="free_flow light_merge demand_surge on_ramp_full"

require_command() {
    if ! command -v "$1" >/dev/null 2>&1; then
        echo "Error: required command '$1' was not found." >&2
        exit 1
    fi
}

demand_factor() {
    case "$1" in
        low)
            printf '%s\n' "$LOW_DEMAND_FACTOR"
            ;;
        high)
            printf '%s\n' "$HIGH_DEMAND_FACTOR"
            ;;
        *)
            echo "Error: unknown demand label '$1'." >&2
            exit 1
            ;;
    esac
}

meter_label() {
    case "$1" in
        on)
            printf '%s\n' "metered"
            ;;
        off)
            printf '%s\n' "unmetered"
            ;;
        *)
            echo "Error: unknown metering value '$1'." >&2
            exit 1
            ;;
    esac
}

run_scenario() {
    run_id=$1
    scenario=$2
    demand=$3
    demand_multiplier=$4
    metering=$5
    prefix="$RUN_DIR/$run_id"
    log_file="$RUN_DIR/${run_id}.log"

    printf 'Running %-34s scenario=%-14s demand=%-4s factor=%-5s ramp_meter=%s\n' \
        "$run_id" "$scenario" "$demand" "$demand_multiplier" "$metering"

    if ! cargo run -q -p microscopic_traffic_simulator-cli -- \
        --scenario "$scenario" \
        --steps "$STEPS" \
        --dt "$DT" \
        --sample-every-steps "$SAMPLE_EVERY" \
        --seed "$SEED" \
        --demand-multiplier "$demand_multiplier" \
        --ramp-meter "$metering" \
        --output-prefix "$prefix" \
        >"$log_file" 2>&1
    then
        echo "Error: simulation failed for $run_id. Log output:" >&2
        cat "$log_file" >&2
        exit 1
    fi

    if [ ! -f "${prefix}_aggregate.csv" ]; then
        echo "Error: expected aggregate CSV was not created: ${prefix}_aggregate.csv" >&2
        exit 1
    fi

    if [ ! -f "${prefix}_vehicle_samples.csv" ]; then
        echo "Error: expected vehicle sample CSV was not created: ${prefix}_vehicle_samples.csv" >&2
        exit 1
    fi
}

write_summary_row() {
    run_id=$1
    scenario=$2
    demand=$3
    demand_multiplier=$4
    metering=$5
    prefix="$RUN_DIR/$run_id"

    awk -F, \
        -v run_id="$run_id" \
        -v scenario="$scenario" \
        -v demand="$demand" \
        -v demand_multiplier="$demand_multiplier" \
        -v metering="$metering" \
        -v steps="$STEPS" \
        -v dt="$DT" \
        -v low_speed="$LOW_SPEED_MS" \
        -v stop_speed="$STOP_SPEED_MS" \
        -v ms_to_mph="$MS_TO_MPH" '
        NR == FNR {
            if (FNR == 1) {
                next
            }

            aggregate_rows += 1
            sim_time_s = $2 + 0
            final_vehicle_count = $3 + 0
            mean_speed_ms = $4 + 0
            total_co2_kg = $6 + 0
            spawned_total = $7 + 0
            exited_total = $8 + 0

            sum_mean_speed_ms += mean_speed_ms
            if (aggregate_rows == 1 || mean_speed_ms < min_mean_speed_ms) {
                min_mean_speed_ms = mean_speed_ms
            }
            next
        }

        FNR == 1 {
            next
        }

        {
            vehicle_sample_count += 1
            connection_id = $4
            vehicle_speed_ms = $8 + 0
            sum_vehicle_speed_ms += vehicle_speed_ms

            if (vehicle_speed_ms < low_speed) {
                low_speed_samples += 1
            }
            if (vehicle_speed_ms < stop_speed) {
                stop_start_samples += 1
            }
            if (connection_id ~ /ramp/ && vehicle_speed_ms < low_speed) {
                ramp_low_speed_samples += 1
            }
        }

        END {
            avg_mean_speed_ms = aggregate_rows > 0 ? sum_mean_speed_ms / aggregate_rows : 0
            avg_vehicle_speed_ms = vehicle_sample_count > 0 ? sum_vehicle_speed_ms / vehicle_sample_count : 0
            throughput_vph = sim_time_s > 0 ? exited_total / sim_time_s * 3600 : 0
            co2_g_per_spawned = spawned_total > 0 ? total_co2_kg * 1000 / spawned_total : 0
            low_speed_pct = vehicle_sample_count > 0 ? low_speed_samples / vehicle_sample_count * 100 : 0
            stop_start_pct = vehicle_sample_count > 0 ? stop_start_samples / vehicle_sample_count * 100 : 0
            ramp_low_speed_pct = vehicle_sample_count > 0 ? ramp_low_speed_samples / vehicle_sample_count * 100 : 0

            printf "%s,%s,%s,%.6f,%s,%d,%.6f,%.2f,%d,%.6f,%.6f,%.6f,%.6f,%d,%d,%d,%.6f,%.6f,%.6f,%d,%.6f,%.6f,%.6f,%.6f,%.6f\n",
                run_id,
                scenario,
                demand,
                demand_multiplier,
                metering,
                steps,
                dt,
                sim_time_s,
                aggregate_rows,
                avg_mean_speed_ms,
                avg_mean_speed_ms * ms_to_mph,
                min_mean_speed_ms,
                min_mean_speed_ms * ms_to_mph,
                final_vehicle_count,
                spawned_total,
                exited_total,
                throughput_vph,
                total_co2_kg,
                co2_g_per_spawned,
                vehicle_sample_count,
                avg_vehicle_speed_ms,
                avg_vehicle_speed_ms * ms_to_mph,
                low_speed_pct,
                stop_start_pct,
                ramp_low_speed_pct
        }
    ' "${prefix}_aggregate.csv" "${prefix}_vehicle_samples.csv" >>"$SUMMARY_CSV"
}

compare_runs() {
    comparison=$1
    baseline_run=$2
    treatment_run=$3

    awk -F, \
        -v comparison="$comparison" \
        -v baseline_run="$baseline_run" \
        -v treatment_run="$treatment_run" '
        NR == 1 {
            next
        }

        $1 == baseline_run {
            for (field = 1; field <= NF; field += 1) {
                baseline[field] = $field
            }
        }

        $1 == treatment_run {
            for (field = 1; field <= NF; field += 1) {
                treatment[field] = $field
            }
        }

        function emit(metric, field, base, treat, delta, delta_pct) {
            base = baseline[field] + 0
            treat = treatment[field] + 0
            delta = treat - base

            if (base != 0) {
                delta_pct = sprintf("%.6f", delta / base * 100)
            } else if (treat == 0) {
                delta_pct = "0.000000"
            } else {
                delta_pct = "NA"
            }

            printf "%s,%s,%s,%s,%.6f,%.6f,%.6f,%s\n",
                comparison,
                baseline_run,
                treatment_run,
                metric,
                base,
                treat,
                delta,
                delta_pct
        }

        END {
            emit("avg_mean_speed_ms", 10)
            emit("avg_mean_speed_mph", 11)
            emit("avg_vehicle_speed_ms", 21)
            emit("avg_vehicle_speed_mph", 22)
            emit("throughput_vph", 17)
            emit("final_vehicle_count", 14)
            emit("spawned_total", 15)
            emit("exited_total", 16)
            emit("total_co2_kg", 18)
            emit("co2_g_per_spawned", 19)
            emit("low_speed_sample_pct", 23)
            emit("stop_start_sample_pct", 24)
            emit("ramp_low_speed_sample_pct", 25)
        }
    ' "$SUMMARY_CSV" >>"$COMPARISONS_CSV"
}

write_comparisons() {
    echo "comparison,baseline_run,treatment_run,metric,baseline,treatment,delta,delta_pct" >"$COMPARISONS_CSV"

    for scenario in $SCENARIOS; do
        compare_runs "${scenario}_unmetered_low_vs_high_demand" \
            "${scenario}_low_unmetered" \
            "${scenario}_high_unmetered"
        compare_runs "${scenario}_metered_low_vs_high_demand" \
            "${scenario}_low_metered" \
            "${scenario}_high_metered"
        compare_runs "${scenario}_low_metered_vs_unmetered" \
            "${scenario}_low_unmetered" \
            "${scenario}_low_metered"
        compare_runs "${scenario}_high_metered_vs_unmetered" \
            "${scenario}_high_unmetered" \
            "${scenario}_high_metered"
    done
}

print_tables() {
    echo
    echo "Scenario Summary"
    awk -F, '
        BEGIN {
            printf "%-34s %-6s %-9s %10s %15s %8s %12s %12s\n",
                "run_id",
                "demand",
                "metering",
                "avg_mph",
                "throughput_vph",
                "exited",
                "co2_kg",
                "low_pct"
        }

        NR == 1 {
            next
        }

        {
            printf "%-34s %-6s %-9s %10.1f %15.1f %8d %12.3f %12.1f\n",
                $1,
                $3,
                $5,
                $11,
                $17,
                $16,
                $18,
                $23
        }
    ' "$SUMMARY_CSV"

    echo
    echo "Comparisons"
    awk -F, '
        BEGIN {
            printf "%-42s %-26s %12s %12s %12s %10s\n",
                "comparison",
                "metric",
                "baseline",
                "treatment",
                "delta",
                "delta_pct"
        }

        NR == 1 {
            next
        }

        {
            pct = $8 == "NA" ? "NA" : sprintf("%.1f%%", $8)
            printf "%-42s %-26s %12.3f %12.3f %12.3f %10s\n",
                $1,
                $4,
                $5,
                $6,
                $7,
                pct
        }
    ' "$COMPARISONS_CSV"

    echo
    echo "Wrote:"
    echo "  $SUMMARY_CSV"
    echo "  $COMPARISONS_CSV"
    echo "  $RUN_DIR/*_aggregate.csv"
    echo "  $RUN_DIR/*_vehicle_samples.csv"
}

require_command cargo
require_command awk

mkdir -p "$RUN_DIR"

echo "Microscopic traffic simulator numeric scenario comparison"
echo "Output directory: $OUT_DIR"
echo "Parameters: STEPS=$STEPS DT=$DT SAMPLE_EVERY=$SAMPLE_EVERY SEED=$SEED LOW_DEMAND_FACTOR=$LOW_DEMAND_FACTOR HIGH_DEMAND_FACTOR=$HIGH_DEMAND_FACTOR LOW_SPEED_MS=$LOW_SPEED_MS STOP_SPEED_MS=$STOP_SPEED_MS"
echo

for scenario in $SCENARIOS; do
    for demand in low high; do
        factor=$(demand_factor "$demand")
        for metering in off on; do
            label=$(meter_label "$metering")
            run_scenario "${scenario}_${demand}_${label}" \
                "$scenario" \
                "$demand" \
                "$factor" \
                "$metering"
        done
    done
done

echo "run_id,scenario,demand,demand_multiplier,metering,steps,dt,sim_time_s,samples,avg_mean_speed_ms,avg_mean_speed_mph,min_mean_speed_ms,min_mean_speed_mph,final_vehicle_count,spawned_total,exited_total,throughput_vph,total_co2_kg,co2_g_per_spawned,vehicle_sample_count,avg_vehicle_speed_ms,avg_vehicle_speed_mph,low_speed_sample_pct,stop_start_sample_pct,ramp_low_speed_sample_pct" >"$SUMMARY_CSV"

for scenario in $SCENARIOS; do
    for demand in low high; do
        factor=$(demand_factor "$demand")
        for metering in off on; do
            label=$(meter_label "$metering")
            write_summary_row "${scenario}_${demand}_${label}" \
                "$scenario" \
                "$demand" \
                "$factor" \
                "$metering"
        done
    done
done

write_comparisons
print_tables
