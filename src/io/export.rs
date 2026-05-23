use crate::analytics::{AggregateRecord, AnalyticsRecorder, LaneChangeRecord, VehicleSampleRecord};
use crate::config::{LaneChangeAnalyticsFields, SimulationConfig, VehicleAnalyticsFields};
use crate::simulation::Network;
use std::fmt::Write as FmtWrite;
use std::fs;
use std::path::{Path, PathBuf};

pub struct AnalyticsExportResult {
    pub files_written: usize,
    pub aggregate_rows: usize,
    pub vehicle_rows: usize,
    pub lane_change_rows: usize,
}

/// Exports the current vehicle state as CSV.
pub fn export_vehicles_csv(network: &Network, path: &Path) -> Result<(), String> {
    let mut out = String::from(
        "id,connection_id,direction,lane,displacement_m,velocity_ms,acceleration_ms2,length_m,max_speed_ms,fuel_type,distance_m,emissions_g\n",
    );
    for vehicle in &network.traffic.vehicles {
        let connection_id = &network.road.connections[vehicle.connection].id;
        writeln!(
            out,
            "{},{},{},{},{:.3},{:.3},{:.3},{:.3},{:.3},{},{:.1},{:.3}",
            vehicle.id,
            connection_id,
            vehicle.direction.short_label(),
            vehicle.lane,
            vehicle.displacement,
            vehicle.velocity,
            vehicle.acceleration,
            vehicle.length,
            vehicle.max_speed_limit,
            vehicle.fuel_type.label(),
            vehicle.distance_m,
            vehicle.emissions_g,
        )
        .map_err(|err| err.to_string())?;
    }
    fs::write(path, out).map_err(|err| err.to_string())
}

/// Exports the recorded aggregate metrics as CSV.
pub fn export_aggregate_csv(records: &[AggregateRecord], path: &Path) -> Result<(), String> {
    let mut out = String::from(
        "step,sim_time_s,vehicle_count,mean_speed_ms,total_emissions_g,total_co2_kg,spawned_total,exited_total\n",
    );
    for record in records {
        writeln!(
            out,
            "{},{:.2},{},{:.3},{:.1},{:.3},{},{}",
            record.step,
            record.sim_time_s,
            record.vehicle_count,
            record.mean_speed_ms,
            record.total_emissions_g,
            record.total_co2_kg,
            record.spawned_total,
            record.exited_total,
        )
        .map_err(|err| err.to_string())?;
    }
    fs::write(path, out).map_err(|err| err.to_string())
}

/// Exports the recorded analytics datasets as CSV files with a shared prefix.
pub fn export_analytics_csv_bundle(
    analytics: &AnalyticsRecorder,
    config: &SimulationConfig,
    base_path: &Path,
) -> Result<AnalyticsExportResult, String> {
    let mut files_written = 0;

    if !analytics.aggregate_records.is_empty() {
        export_aggregate_csv(
            &analytics.aggregate_records,
            &analytics_path(base_path, "aggregate"),
        )?;
        files_written += 1;
    }

    let vehicle_rows = if !analytics.vehicle_samples.is_empty() {
        let count = export_vehicle_samples_csv(
            &analytics.vehicle_samples,
            &config.analytics.vehicle_fields,
            &analytics_path(base_path, "vehicle_samples"),
        )?;
        if count > 0 {
            files_written += 1;
        }
        count
    } else {
        0
    };

    let lane_change_rows = if !analytics.lane_change_records.is_empty() {
        let count = export_lane_change_csv(
            &analytics.lane_change_records,
            &config.analytics.lane_change_fields,
            &analytics_path(base_path, "lane_changes"),
        )?;
        if count > 0 {
            files_written += 1;
        }
        count
    } else {
        0
    };

    if files_written == 0 {
        return Err(String::from("No analytics data was available to export"));
    }

    Ok(AnalyticsExportResult {
        files_written,
        aggregate_rows: analytics.aggregate_records.len(),
        vehicle_rows,
        lane_change_rows,
    })
}

fn export_vehicle_samples_csv(
    records: &[VehicleSampleRecord],
    fields: &VehicleAnalyticsFields,
    path: &Path,
) -> Result<usize, String> {
    let mut columns = Vec::new();
    push_enabled_vehicle_fields(&mut columns, fields);
    if columns.is_empty() {
        return Ok(0);
    }

    let mut out = String::new();
    out.push_str(&columns.join(","));
    out.push('\n');

    for record in records {
        let mut row = Vec::with_capacity(columns.len());
        if fields.step {
            row.push(record.step.to_string());
        }
        if fields.sim_time {
            row.push(format!("{:.2}", record.sim_time_s));
        }
        if fields.vehicle_id {
            row.push(record.vehicle_id.clone());
        }
        if fields.connection_id {
            row.push(record.connection_id.clone());
        }
        if fields.direction {
            row.push(record.direction.short_label().to_string());
        }
        if fields.lane {
            row.push(record.lane.to_string());
        }
        if fields.displacement {
            row.push(format!("{:.3}", record.displacement_m));
        }
        if fields.velocity {
            row.push(format!("{:.3}", record.velocity_ms));
        }
        if fields.acceleration {
            row.push(format!("{:.3}", record.acceleration_ms2));
        }
        if fields.max_speed {
            row.push(format!("{:.3}", record.max_speed_ms));
        }
        if fields.fuel_type {
            row.push(record.fuel_type.clone());
        }
        if fields.distance {
            row.push(format!("{:.3}", record.distance_m));
        }
        if fields.emissions {
            row.push(format!("{:.3}", record.emissions_g));
        }
        if fields.leader_gap {
            row.push(format!("{:.3}", record.leader_gap_m));
        }
        if fields.follower_gap {
            row.push(format!("{:.3}", record.follower_gap_m));
        }
        if fields.desired_gap {
            row.push(format!("{:.3}", record.desired_gap_m));
        }
        if fields.lookahead {
            row.push(format!("{:.3}", record.lookahead_m));
        }
        if fields.route_progress {
            row.push(record.route_index.to_string());
            row.push(record.route_len.to_string());
        }
        out.push_str(&row.join(","));
        out.push('\n');
    }

    fs::write(path, out).map_err(|err| err.to_string())?;
    Ok(records.len())
}

fn export_lane_change_csv(
    records: &[LaneChangeRecord],
    fields: &LaneChangeAnalyticsFields,
    path: &Path,
) -> Result<usize, String> {
    let mut columns = Vec::new();
    push_enabled_lane_change_fields(&mut columns, fields);
    if columns.is_empty() {
        return Ok(0);
    }

    let mut out = String::new();
    out.push_str(&columns.join(","));
    out.push('\n');

    for record in records {
        let mut row = Vec::with_capacity(columns.len());
        if fields.step {
            row.push(record.step.to_string());
        }
        if fields.sim_time {
            row.push(format!("{:.2}", record.sim_time_s));
        }
        if fields.vehicle_id {
            row.push(record.vehicle_id.clone());
        }
        if fields.connection_id {
            row.push(record.connection_id.clone());
        }
        if fields.direction {
            row.push(record.direction.short_label().to_string());
        }
        if fields.from_lane {
            row.push(record.from_lane.to_string());
        }
        if fields.to_lane {
            row.push(record.to_lane.to_string());
        }
        if fields.displacement {
            row.push(format!("{:.3}", record.displacement_m));
        }
        if fields.velocity {
            row.push(format!("{:.3}", record.velocity_ms));
        }
        if fields.acceleration {
            row.push(format!("{:.3}", record.acceleration_ms2));
        }
        if fields.decision {
            row.push(record.decision.to_string());
        }
        if fields.incentive {
            row.push(format!("{:.3}", record.incentive));
        }
        if fields.threshold {
            row.push(format!("{:.3}", record.threshold));
        }
        if fields.leader_gaps {
            row.push(format!("{:.3}", record.current_leader_gap_m));
            row.push(format!("{:.3}", record.target_leader_gap_m));
            row.push(format!("{:.3}", record.target_follower_gap_m));
        }
        if fields.merge_flags {
            row.push(record.must_merge.to_string());
            row.push(record.should_yield.to_string());
        }
        if fields.urgencies {
            row.push(format!("{:.3}", record.merge_urgency));
            row.push(format!("{:.3}", record.yield_urgency));
        }
        if fields.lane_accelerations {
            row.push(format!("{:.3}", record.current_lane_accel_ms2));
            row.push(format!("{:.3}", record.target_lane_accel_ms2));
        }
        if fields.follower_accelerations {
            row.push(format!("{:.3}", record.old_follower_before_ms2));
            row.push(format!("{:.3}", record.old_follower_after_ms2));
            row.push(format!("{:.3}", record.new_follower_before_ms2));
            row.push(format!("{:.3}", record.new_follower_after_ms2));
        }
        out.push_str(&row.join(","));
        out.push('\n');
    }

    fs::write(path, out).map_err(|err| err.to_string())?;
    Ok(records.len())
}

fn push_enabled_vehicle_fields(columns: &mut Vec<&'static str>, fields: &VehicleAnalyticsFields) {
    if fields.step {
        columns.push("step");
    }
    if fields.sim_time {
        columns.push("sim_time_s");
    }
    if fields.vehicle_id {
        columns.push("vehicle_id");
    }
    if fields.connection_id {
        columns.push("connection_id");
    }
    if fields.direction {
        columns.push("direction");
    }
    if fields.lane {
        columns.push("lane");
    }
    if fields.displacement {
        columns.push("displacement_m");
    }
    if fields.velocity {
        columns.push("velocity_ms");
    }
    if fields.acceleration {
        columns.push("acceleration_ms2");
    }
    if fields.max_speed {
        columns.push("max_speed_ms");
    }
    if fields.fuel_type {
        columns.push("fuel_type");
    }
    if fields.distance {
        columns.push("distance_m");
    }
    if fields.emissions {
        columns.push("emissions_g");
    }
    if fields.leader_gap {
        columns.push("leader_gap_m");
    }
    if fields.follower_gap {
        columns.push("follower_gap_m");
    }
    if fields.desired_gap {
        columns.push("desired_gap_m");
    }
    if fields.lookahead {
        columns.push("lookahead_m");
    }
    if fields.route_progress {
        columns.push("route_index");
        columns.push("route_len");
    }
}

fn push_enabled_lane_change_fields(
    columns: &mut Vec<&'static str>,
    fields: &LaneChangeAnalyticsFields,
) {
    if fields.step {
        columns.push("step");
    }
    if fields.sim_time {
        columns.push("sim_time_s");
    }
    if fields.vehicle_id {
        columns.push("vehicle_id");
    }
    if fields.connection_id {
        columns.push("connection_id");
    }
    if fields.direction {
        columns.push("direction");
    }
    if fields.from_lane {
        columns.push("from_lane");
    }
    if fields.to_lane {
        columns.push("to_lane");
    }
    if fields.displacement {
        columns.push("displacement_m");
    }
    if fields.velocity {
        columns.push("velocity_ms");
    }
    if fields.acceleration {
        columns.push("acceleration_ms2");
    }
    if fields.decision {
        columns.push("decision");
    }
    if fields.incentive {
        columns.push("incentive");
    }
    if fields.threshold {
        columns.push("threshold");
    }
    if fields.leader_gaps {
        columns.push("current_leader_gap_m");
        columns.push("target_leader_gap_m");
        columns.push("target_follower_gap_m");
    }
    if fields.merge_flags {
        columns.push("must_merge");
        columns.push("should_yield");
    }
    if fields.urgencies {
        columns.push("merge_urgency");
        columns.push("yield_urgency");
    }
    if fields.lane_accelerations {
        columns.push("current_lane_accel_ms2");
        columns.push("target_lane_accel_ms2");
    }
    if fields.follower_accelerations {
        columns.push("old_follower_before_ms2");
        columns.push("old_follower_after_ms2");
        columns.push("new_follower_before_ms2");
        columns.push("new_follower_after_ms2");
    }
}

fn analytics_path(base_path: &Path, suffix: &str) -> PathBuf {
    let parent = base_path.parent().unwrap_or_else(|| Path::new("."));
    let stem = base_path
        .file_stem()
        .and_then(|stem| stem.to_str())
        .filter(|stem| !stem.is_empty())
        .unwrap_or("analytics");
    parent.join(format!("{stem}_{suffix}.csv"))
}

#[cfg(test)]
mod tests {
    use super::{
        analytics_path, export_aggregate_csv, export_analytics_csv_bundle, export_lane_change_csv,
        export_vehicle_samples_csv, export_vehicles_csv, push_enabled_lane_change_fields,
        push_enabled_vehicle_fields,
    };
    use crate::analytics::{
        AggregateRecord, AnalyticsRecorder, LaneChangeRecord, VehicleSampleRecord,
    };
    use crate::config::{LaneChangeAnalyticsFields, SimulationConfig, VehicleAnalyticsFields};
    use crate::simulation::{
        Connection, ConnectionEndpoints, ConnectionProperties, ConnectionSpec, Direction, Network,
        Node, Vehicle, VehicleSpec,
    };
    use crate::simulation::{IDMParams, LaneChangeDriverParams};
    use std::fs;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn temp_path(name: &str, ext: &str) -> std::path::PathBuf {
        let unique = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        std::env::temp_dir().join(format!("co3201_export_{name}_{unique}.{ext}"))
    }

    #[test]
    fn aggregate_export_includes_step_column() {
        let path = temp_path("stats", "csv");
        let records = vec![AggregateRecord {
            step: 12,
            sim_time_s: 1.2,
            vehicle_count: 3,
            mean_speed_ms: 4.0,
            total_emissions_g: 5.0,
            total_co2_kg: 0.005,
            spawned_total: 7,
            exited_total: 2,
        }];

        export_aggregate_csv(&records, &path).unwrap();
        let text = fs::read_to_string(&path).unwrap();

        assert!(text.starts_with("step,sim_time_s"));
        assert!(text.contains("12,1.20,3"));

        let _ = fs::remove_file(path);
    }

    #[test]
    fn vehicle_export_writes_current_network_state() {
        let path = temp_path("vehicles", "csv");
        let nodes = vec![Node::new("a", 0.0, 0.0), Node::new("b", 100.0, 0.0)];
        let connection = Connection::new(ConnectionSpec::new(
            "ab",
            ConnectionEndpoints::new(0, 1, nodes[0].position, nodes[1].position),
            ConnectionProperties::new(30.0, 10, 2, 0),
        ));
        let mut vehicle = Vehicle::new(VehicleSpec {
            id: String::from("car,with,comma"),
            connection: 0,
            direction: Direction::Forward,
            lane: 1,
            displacement: 12.3456,
            velocity: 7.89,
            max_speed_limit: 30.0,
            length: 4.5,
            idm: IDMParams::default(),
            lane_change_params: LaneChangeDriverParams::default(),
        });
        vehicle.acceleration = -0.5;
        vehicle.distance_m = 15.0;
        vehicle.emissions_g = 3.25;
        let network = Network::new(nodes, vec![connection], vec![vehicle]);

        export_vehicles_csv(&network, &path).unwrap();
        let text = fs::read_to_string(&path).unwrap();

        assert!(text.starts_with("id,connection_id,direction"));
        assert!(text.contains("car,with,comma,ab,fwd,1,12.346,7.890,-0.500"));

        let _ = fs::remove_file(path);
    }

    #[test]
    fn field_selection_helpers_emit_expected_columns() {
        let vehicle_fields = VehicleAnalyticsFields {
            step: true,
            vehicle_id: true,
            route_progress: true,
            sim_time: false,
            connection_id: false,
            direction: false,
            lane: false,
            displacement: false,
            velocity: false,
            acceleration: false,
            max_speed: false,
            fuel_type: false,
            distance: false,
            emissions: false,
            leader_gap: false,
            follower_gap: false,
            desired_gap: false,
            lookahead: false,
        };
        let mut vehicle_columns = Vec::new();
        push_enabled_vehicle_fields(&mut vehicle_columns, &vehicle_fields);
        assert_eq!(
            vehicle_columns,
            vec!["step", "vehicle_id", "route_index", "route_len"]
        );

        let lane_fields = LaneChangeAnalyticsFields {
            step: true,
            merge_flags: true,
            follower_accelerations: true,
            sim_time: false,
            vehicle_id: false,
            connection_id: false,
            direction: false,
            from_lane: false,
            to_lane: false,
            displacement: false,
            velocity: false,
            acceleration: false,
            decision: false,
            incentive: false,
            threshold: false,
            leader_gaps: false,
            urgencies: false,
            lane_accelerations: false,
        };
        let mut lane_columns = Vec::new();
        push_enabled_lane_change_fields(&mut lane_columns, &lane_fields);
        assert_eq!(
            lane_columns,
            vec![
                "step",
                "must_merge",
                "should_yield",
                "old_follower_before_ms2",
                "old_follower_after_ms2",
                "new_follower_before_ms2",
                "new_follower_after_ms2"
            ]
        );
    }

    #[test]
    fn sample_exports_respect_disabled_fields_and_empty_column_sets() {
        let vehicle_path = temp_path("vehicle_samples", "csv");
        let lane_path = temp_path("lane_changes", "csv");

        let vehicle_record = VehicleSampleRecord {
            step: 3,
            sim_time_s: 0.3,
            vehicle_id: String::from("v1"),
            connection_id: String::from("ab"),
            direction: Direction::Backward,
            lane: 1,
            displacement_m: 2.0,
            velocity_ms: 3.0,
            acceleration_ms2: 4.0,
            max_speed_ms: 5.0,
            fuel_type: String::from("Petrol"),
            distance_m: 6.0,
            emissions_g: 7.0,
            leader_gap_m: 8.0,
            follower_gap_m: 9.0,
            desired_gap_m: 10.0,
            lookahead_m: 11.0,
            route_index: 1,
            route_len: 2,
        };
        let vehicle_fields = VehicleAnalyticsFields {
            step: true,
            sim_time: true,
            vehicle_id: false,
            connection_id: false,
            direction: true,
            lane: false,
            displacement: false,
            velocity: true,
            acceleration: false,
            max_speed: false,
            fuel_type: false,
            distance: false,
            emissions: false,
            leader_gap: false,
            follower_gap: false,
            desired_gap: false,
            lookahead: false,
            route_progress: false,
        };

        assert_eq!(
            export_vehicle_samples_csv(&[vehicle_record], &vehicle_fields, &vehicle_path).unwrap(),
            1
        );
        let vehicle_text = fs::read_to_string(&vehicle_path).unwrap();
        assert_eq!(
            vehicle_text,
            "step,sim_time_s,direction,velocity_ms\n3,0.30,bwd,3.000\n"
        );

        let lane_record = LaneChangeRecord {
            step: 4,
            sim_time_s: 0.4,
            vehicle_id: String::from("v1"),
            connection_id: String::from("ab"),
            direction: Direction::Forward,
            from_lane: 0,
            to_lane: 1,
            displacement_m: 20.0,
            velocity_ms: 21.0,
            acceleration_ms2: -1.0,
            decision: "executed",
            incentive: 1.2,
            threshold: 0.3,
            current_leader_gap_m: 10.0,
            target_leader_gap_m: 11.0,
            target_follower_gap_m: 12.0,
            must_merge: true,
            should_yield: false,
            merge_urgency: 0.5,
            yield_urgency: 0.0,
            current_lane_accel_ms2: 0.1,
            target_lane_accel_ms2: 0.2,
            old_follower_before_ms2: 0.3,
            old_follower_after_ms2: 0.4,
            new_follower_before_ms2: 0.5,
            new_follower_after_ms2: 0.6,
        };
        let lane_fields = LaneChangeAnalyticsFields {
            vehicle_id: true,
            from_lane: true,
            to_lane: true,
            decision: true,
            step: false,
            sim_time: false,
            connection_id: false,
            direction: false,
            displacement: false,
            velocity: false,
            acceleration: false,
            incentive: false,
            threshold: false,
            leader_gaps: false,
            merge_flags: false,
            urgencies: false,
            lane_accelerations: false,
            follower_accelerations: false,
        };
        assert_eq!(
            export_lane_change_csv(&[lane_record], &lane_fields, &lane_path).unwrap(),
            1
        );
        assert_eq!(
            fs::read_to_string(&lane_path).unwrap(),
            "vehicle_id,from_lane,to_lane,decision\nv1,0,1,executed\n"
        );

        assert_eq!(
            export_vehicle_samples_csv(&[], &VehicleAnalyticsFields::default(), &vehicle_path)
                .unwrap(),
            0
        );
        assert_eq!(
            export_vehicle_samples_csv(
                &[],
                &VehicleAnalyticsFields {
                    step: false,
                    sim_time: false,
                    vehicle_id: false,
                    connection_id: false,
                    direction: false,
                    lane: false,
                    displacement: false,
                    velocity: false,
                    acceleration: false,
                    max_speed: false,
                    fuel_type: false,
                    distance: false,
                    emissions: false,
                    leader_gap: false,
                    follower_gap: false,
                    desired_gap: false,
                    lookahead: false,
                    route_progress: false,
                },
                &vehicle_path
            )
            .unwrap(),
            0
        );

        let _ = fs::remove_file(vehicle_path);
        let _ = fs::remove_file(lane_path);
    }

    #[test]
    fn analytics_bundle_handles_empty_and_partial_datasets() {
        let prefix = temp_path("bundle", "csv");
        let empty = AnalyticsRecorder::default();
        let config = SimulationConfig::default();
        let empty_error = match export_analytics_csv_bundle(&empty, &config, &prefix) {
            Ok(_) => panic!("empty analytics should not export"),
            Err(error) => error,
        };
        assert!(empty_error.contains("No analytics"));

        let mut analytics = AnalyticsRecorder::default();
        analytics.aggregate_records.push(AggregateRecord {
            step: 1,
            sim_time_s: 0.1,
            vehicle_count: 0,
            mean_speed_ms: 0.0,
            total_emissions_g: 0.0,
            total_co2_kg: 0.0,
            spawned_total: 0,
            exited_total: 0,
        });

        let result = export_analytics_csv_bundle(&analytics, &config, &prefix).unwrap();

        assert_eq!(result.files_written, 1);
        assert_eq!(result.aggregate_rows, 1);
        assert!(analytics_path(&prefix, "aggregate").exists());

        let _ = fs::remove_file(analytics_path(&prefix, "aggregate"));
    }

    #[test]
    fn analytics_path_uses_fallback_stem() {
        let path = analytics_path(std::path::Path::new(""), "aggregate");

        assert_eq!(path.file_name().unwrap(), "analytics_aggregate.csv");
    }
}
