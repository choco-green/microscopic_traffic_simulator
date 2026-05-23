use super::{Direction, LaneIndex, NodeIndex, Point2, Priority};

#[derive(Debug, Clone, Copy)]
pub struct ConnectionEndpoints {
    pub from_node: NodeIndex,
    pub to_node: NodeIndex,
    pub from_position: Point2,
    pub to_position: Point2,
}

impl ConnectionEndpoints {
    pub const fn new(
        from_node: NodeIndex,
        to_node: NodeIndex,
        from_position: Point2,
        to_position: Point2,
    ) -> Self {
        Self {
            from_node,
            to_node,
            from_position,
            to_position,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct ConnectionProperties {
    pub speed_limit: f32,
    pub priority: Priority,
    pub lanes_fwd: LaneIndex,
    pub lanes_back: LaneIndex,
}

impl ConnectionProperties {
    pub const fn new(
        speed_limit: f32,
        priority: Priority,
        lanes_fwd: LaneIndex,
        lanes_back: LaneIndex,
    ) -> Self {
        Self {
            speed_limit,
            priority,
            lanes_fwd,
            lanes_back,
        }
    }
}

#[derive(Debug, Clone)]
pub struct ConnectionSpec {
    pub id: String,
    pub endpoints: ConnectionEndpoints,
    pub properties: ConnectionProperties,
}

impl ConnectionSpec {
    pub fn new(
        id: impl Into<String>,
        endpoints: ConnectionEndpoints,
        properties: ConnectionProperties,
    ) -> Self {
        Self {
            id: id.into(),
            endpoints,
            properties,
        }
    }
}

/// A road segment between two nodes.
#[derive(Debug, Clone)]
pub struct Connection {
    /// Unique identifier for this connection
    pub id: String,
    /// True when this connection represents a slip road / ramp.
    pub is_ramp: bool,
    /// Index of the starting node (forward direction enters from here)
    pub from_node: NodeIndex,
    /// Index of the ending node (forward direction exits to here)
    pub to_node: NodeIndex,
    /// Maximum allowed speed in meters per second (m/s)
    pub speed_limit: f32,
    /// Priority level for merge resolution (higher value = higher priority)
    pub priority: Priority,
    /// Physical length of the connection in meters
    pub length: f32,
    /// Number of lanes in forward direction (from_node → to_node)
    pub lanes_fwd: LaneIndex,
    /// Number of lanes in backward direction (to_node → from_node)
    pub lanes_back: LaneIndex,
}

impl Connection {
    /// Creates a connection and derives its length from the node positions.
    pub fn new(spec: ConnectionSpec) -> Self {
        let ConnectionSpec {
            id,
            endpoints,
            properties,
        } = spec;
        let dx = endpoints.to_position.x - endpoints.from_position.x;
        let dy = endpoints.to_position.y - endpoints.from_position.y;
        Self {
            is_ramp: id.starts_with("ramp_"),
            id,
            from_node: endpoints.from_node,
            to_node: endpoints.to_node,
            speed_limit: properties.speed_limit,
            priority: properties.priority,
            length: dx.hypot(dy),
            lanes_fwd: properties.lanes_fwd.max(1),
            lanes_back: properties.lanes_back,
        }
    }

    /// Returns the lane count for one direction.
    #[inline]
    pub fn lanes(&self, dir: Direction) -> LaneIndex {
        match dir {
            Direction::Forward => self.lanes_fwd,
            Direction::Backward => self.lanes_back,
        }
    }

    /// Returns the exit node for one direction.
    #[inline]
    pub fn exit_node(&self, dir: Direction) -> NodeIndex {
        match dir {
            Direction::Forward => self.to_node,
            Direction::Backward => self.from_node,
        }
    }

    /// Returns the entry node for one direction.
    #[inline]
    pub fn entry_node(&self, dir: Direction) -> NodeIndex {
        match dir {
            Direction::Forward => self.from_node,
            Direction::Backward => self.to_node,
        }
    }

    /// Creates a one-way main-road connection.
    pub fn main(
        from_node: NodeIndex,
        to_node: NodeIndex,
        from_position: Point2,
        to_position: Point2,
        lanes_fwd: LaneIndex,
    ) -> Self {
        let dx = to_position.x - from_position.x;
        let dy = to_position.y - from_position.y;
        Self {
            id: format!("main_{from_node}_{to_node}"),
            is_ramp: false,
            from_node,
            to_node,
            speed_limit: 31.2928, // ~70 mph
            priority: 100,
            length: dx.hypot(dy),
            lanes_fwd,
            lanes_back: 0,
        }
    }

    /// Creates a one-way ramp connection.
    pub fn ramp(
        from_node: NodeIndex,
        to_node: NodeIndex,
        from_position: Point2,
        to_position: Point2,
        lanes_fwd: LaneIndex,
    ) -> Self {
        let dx = to_position.x - from_position.x;
        let dy = to_position.y - from_position.y;
        Self {
            id: format!("ramp_{from_node}_{to_node}"),
            is_ramp: true,
            from_node,
            to_node,
            speed_limit: 26.8224, // ~60 mph
            priority: 50,
            length: dx.hypot(dy),
            lanes_fwd,
            lanes_back: 0,
        }
    }
}
