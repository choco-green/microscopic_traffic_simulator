use rayon::{ThreadPool, ThreadPoolBuilder};
use std::sync::OnceLock;

#[derive(Debug, Clone, Copy)]
pub(crate) struct ParallelPolicy {
    pub(crate) serial_vehicle_threshold: usize,
    pub(crate) lane_index_parallel_vehicle_threshold: usize,
    pub(crate) lane_index_parallel_occupied_threshold: usize,
    pub(crate) route_cache_parallel_threshold: usize,
    pub(crate) chunk_size: usize,
    pub(crate) full_rebuild_fraction: f32,
}

impl Default for ParallelPolicy {
    fn default() -> Self {
        Self {
            serial_vehicle_threshold: 2_048,
            lane_index_parallel_vehicle_threshold: 4_096,
            lane_index_parallel_occupied_threshold: 512,
            route_cache_parallel_threshold: 4,
            chunk_size: 1_024,
            full_rebuild_fraction: 0.10,
        }
    }
}

impl ParallelPolicy {
    #[inline]
    pub(crate) fn use_parallel(self, vehicle_count: usize) -> bool {
        vehicle_count >= self.serial_vehicle_threshold
    }

    #[inline]
    pub(crate) fn use_parallel_lane_index(
        self,
        vehicle_count: usize,
        occupied_slots: usize,
    ) -> bool {
        vehicle_count >= self.lane_index_parallel_vehicle_threshold
            && occupied_slots >= self.lane_index_parallel_occupied_threshold
    }

    #[inline]
    pub(crate) fn use_parallel_route_cache(self, uncached_spawners: usize) -> bool {
        uncached_spawners >= self.route_cache_parallel_threshold
    }

    #[inline]
    pub(crate) fn should_full_rebuild(self, moved: usize, vehicle_count: usize) -> bool {
        vehicle_count > 0 && (moved as f32) / (vehicle_count as f32) >= self.full_rebuild_fraction
    }
}

pub(crate) fn parallel_policy() -> &'static ParallelPolicy {
    static POLICY: OnceLock<ParallelPolicy> = OnceLock::new();
    POLICY.get_or_init(ParallelPolicy::default)
}

pub(crate) fn simulation_pool() -> &'static ThreadPool {
    static POOL: OnceLock<ThreadPool> = OnceLock::new();
    POOL.get_or_init(|| {
        let threads = std::thread::available_parallelism()
            .map(|count| count.get())
            .unwrap_or(1)
            .max(1);
        ThreadPoolBuilder::new()
            .num_threads(threads)
            .thread_name(|index| format!("co3201-sim-{index}"))
            .build()
            .expect("failed to build simulation thread pool")
    })
}

pub(crate) fn install_if_parallel<R>(enabled: bool, op: impl FnOnce() -> R + Send) -> R
where
    R: Send,
{
    if enabled {
        simulation_pool().install(op)
    } else {
        op()
    }
}
