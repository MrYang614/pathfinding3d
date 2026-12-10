use crate::impls::Vec3;
use glam::Vec3 as Vec3F32;
use std::cmp::Ordering;

#[derive(Clone, Copy)]
pub(crate) struct KdPoint<T: Copy> {
    pub(crate) point: Vec3,
    pub(crate) item: T,
}

pub(crate) struct KdTree<T: Copy> {
    nodes: Vec<KdNode<T>>,
    subtree_bounds: Vec<SubtreeBounds>,
    root: Option<usize>,
}

#[derive(Clone, Copy)]
pub(crate) struct Aabb {
    pub(crate) min: Vec3,
    pub(crate) max: Vec3,
}

impl Aabb {
    pub(crate) fn from_triangle(vertices: &[Vec3], vertex_indices: [usize; 3]) -> Self {
        let a = vertices[vertex_indices[0]];
        let b = vertices[vertex_indices[1]];
        let c = vertices[vertex_indices[2]];
        let min = Vec3::new(
            a.x.min(b.x).min(c.x),
            a.y.min(b.y).min(c.y),
            a.z.min(b.z).min(c.z),
        );
        let max = Vec3::new(
            a.x.max(b.x).max(c.x),
            a.y.max(b.y).max(c.y),
            a.z.max(b.z).max(c.z),
        );
        Self { min, max }
    }

    pub(crate) fn contains_with_margin(&self, point: &Vec3, margin: f64) -> bool {
        point.x >= self.min.x - margin
            && point.x <= self.max.x + margin
            && point.y >= self.min.y - margin
            && point.y <= self.max.y + margin
            && point.z >= self.min.z - margin
            && point.z <= self.max.z + margin
    }

    pub(crate) fn distance_squared_to_point(&self, point: &Vec3) -> f64 {
        let dx = if point.x < self.min.x {
            self.min.x - point.x
        } else if point.x > self.max.x {
            point.x - self.max.x
        } else {
            0.0
        };
        let dy = if point.y < self.min.y {
            self.min.y - point.y
        } else if point.y > self.max.y {
            point.y - self.max.y
        } else {
            0.0
        };
        let dz = if point.z < self.min.z {
            self.min.z - point.z
        } else if point.z > self.max.z {
            point.z - self.max.z
        } else {
            0.0
        };
        dx * dx + dy * dy + dz * dz
    }
}

// Bounds are extrema of the original f32 vertices. Promote them before
// applying the query margin so the containment test retains f64 precision.
#[derive(Clone, Copy)]
struct SubtreeBounds {
    min: Vec3F32,
    max: Vec3F32,
}

impl SubtreeBounds {
    fn from_aabb(bounds: Aabb) -> Self {
        Self {
            min: bounds.min.as_vec3(),
            max: bounds.max.as_vec3(),
        }
    }

    fn union(self, other: Self) -> Self {
        // A triangle with non-finite vertices must not hide a finite sibling.
        Self {
            min: Vec3F32::new(
                self.min.x.min(other.min.x),
                self.min.y.min(other.min.y),
                self.min.z.min(other.min.z),
            ),
            max: Vec3F32::new(
                self.max.x.max(other.max.x),
                self.max.y.max(other.max.y),
                self.max.z.max(other.max.z),
            ),
        }
    }

    fn contains_with_margin(&self, point: &Vec3, margin: f64) -> bool {
        Aabb {
            min: self.min.as_dvec3(),
            max: self.max.as_dvec3(),
        }
        .contains_with_margin(point, margin)
    }
}

struct KdNode<T: Copy> {
    point: Vec3,
    item: T,
    axis: usize,
    left: Option<usize>,
    right: Option<usize>,
}

impl<T: Copy> KdTree<T> {
    /// `bounds_for` returns bounds whose extrema come from the f32 mesh vertices.
    pub(crate) fn from_points(mut points: Vec<KdPoint<T>>, bounds_for: impl Fn(T) -> Aabb) -> Self {
        let mut tree = Self {
            nodes: Vec::with_capacity(points.len()),
            subtree_bounds: Vec::with_capacity(points.len()),
            root: None,
        };
        tree.root = tree.build_nodes(&mut points, 0, &bounds_for);
        tree
    }

    pub(crate) fn nearest_matching<F>(
        &self,
        query: &Vec3,
        max_distance_squared: f64,
        predicate: F,
    ) -> Option<(T, f64)>
    where
        F: FnMut(T, f64) -> bool,
    {
        self.search::<false, _>(query, max_distance_squared, 0.0, predicate)
    }

    /// Prunes subtrees whose combined bounds cannot contain the query after
    /// expansion by `margin`. The predicate must check each candidate's bounds.
    pub(crate) fn nearest_matching_within_bounds<F>(
        &self,
        query: &Vec3,
        max_distance_squared: f64,
        margin: f64,
        predicate: F,
    ) -> Option<(T, f64)>
    where
        F: FnMut(T, f64) -> bool,
    {
        self.search::<true, _>(query, max_distance_squared, margin, predicate)
    }

    fn search<const CHECK_BOUNDS: bool, F>(
        &self,
        query: &Vec3,
        max_distance_squared: f64,
        margin: f64,
        mut predicate: F,
    ) -> Option<(T, f64)>
    where
        F: FnMut(T, f64) -> bool,
    {
        let root = self.root?;
        if CHECK_BOUNDS && !self.subtree_bounds[root].contains_with_margin(query, margin) {
            return None;
        }
        let mut best = None;
        let mut best_distance = max_distance_squared;
        self.search_nearest::<CHECK_BOUNDS, _>(
            root,
            query,
            margin,
            &mut best_distance,
            &mut best,
            &mut predicate,
        );
        best.map(|item| (item, best_distance))
    }

    fn search_nearest<const CHECK_BOUNDS: bool, F>(
        &self,
        node_idx: usize,
        query: &Vec3,
        margin: f64,
        best_distance: &mut f64,
        best: &mut Option<T>,
        predicate: &mut F,
    ) where
        F: FnMut(T, f64) -> bool,
    {
        let node = &self.nodes[node_idx];
        let delta = *query - node.point;
        let distance = delta.length_squared();
        if distance < *best_distance && predicate(node.item, distance) {
            *best_distance = distance;
            *best = Some(node.item);
        }

        let delta = axis_value(&delta, node.axis);
        let (near, far) = if delta <= 0.0 {
            (node.left, node.right)
        } else {
            (node.right, node.left)
        };

        if let Some(near_idx) = near {
            self.search_nearest::<CHECK_BOUNDS, _>(
                near_idx,
                query,
                margin,
                best_distance,
                best,
                predicate,
            );
        }
        if delta * delta < *best_distance {
            if let Some(far_idx) = far {
                // Keep the centroid traversal order so ties choose the same node.
                if !CHECK_BOUNDS || self.subtree_bounds[far_idx].contains_with_margin(query, margin)
                {
                    self.search_nearest::<CHECK_BOUNDS, _>(
                        far_idx,
                        query,
                        margin,
                        best_distance,
                        best,
                        predicate,
                    );
                }
            }
        }
    }

    fn build_nodes(
        &mut self,
        points: &mut [KdPoint<T>],
        depth: usize,
        bounds_for: &impl Fn(T) -> Aabb,
    ) -> Option<usize> {
        if points.is_empty() {
            return None;
        }

        let axis = depth % 3;
        points.sort_unstable_by(|a, b| {
            axis_value(&a.point, axis)
                .partial_cmp(&axis_value(&b.point, axis))
                .unwrap_or(Ordering::Equal)
        });

        let mid = points.len() / 2;
        let (left_points, rest) = points.split_at_mut(mid);
        let (mid_point, right_points) = rest.split_at_mut(1);
        let point = mid_point[0];
        let node_idx = self.nodes.len();
        self.nodes.push(KdNode {
            point: point.point,
            item: point.item,
            axis,
            left: None,
            right: None,
        });

        let mut bounds = SubtreeBounds::from_aabb(bounds_for(point.item));
        self.subtree_bounds.push(bounds);
        let left = self.build_nodes(left_points, depth + 1, bounds_for);
        let right = self.build_nodes(right_points, depth + 1, bounds_for);
        for child in [left, right].into_iter().flatten() {
            bounds = bounds.union(self.subtree_bounds[child]);
        }
        self.nodes[node_idx].left = left;
        self.nodes[node_idx].right = right;
        self.subtree_bounds[node_idx] = bounds;
        Some(node_idx)
    }
}

#[inline]
fn axis_value(point: &Vec3, axis: usize) -> f64 {
    match axis {
        0 => point.x,
        1 => point.y,
        _ => point.z,
    }
}
