//! Polyanya on a triangle mesh projected onto XZ (Cui, Harabor and Grastien, 2017).
//! The root is the last turn. Every point in an interval is visible from its root.

use crate::impls::{self, Edge, GroupData, Vec3, NONE};
use glam::{DVec2, Vec3Swizzles};
use std::cmp::Ordering;
use std::collections::BinaryHeap;

#[derive(Clone, Copy)]
struct Node {
    // Incoming half-edge B -> A in the destination. The interval runs A -> B.
    entry: usize,
    // Offsets from the root. Rounding a projected endpoint back to world
    // coordinates at every portal can move a tangent ray past a corner.
    interval: [DVec2; 2],
    // Half-edge beginning at the root vertex, or NONE for the query start.
    root: usize,
    g: f64,
    parent: usize,
}

#[derive(Clone, Copy, Eq, PartialEq)]
struct QueueEntry {
    index: usize,
    // Nonnegative finite priorities sort in the same order as their bits.
    priority: u64,
}

impl Ord for QueueEntry {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .priority
            .cmp(&self.priority)
            .then(self.index.cmp(&other.index))
    }
}

impl PartialOrd for QueueEntry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

#[derive(Clone)]
struct CornerState {
    cost: f64,
    // Indices of the intervals emitted directly by turns at this cost.
    successors: Vec<usize>,
}

pub(crate) struct SearchScratch {
    open: BinaryHeap<QueueEntry>,
    nodes: Vec<Node>,
    corners: Vec<CornerState>,
    touched: Vec<usize>,
    goals: Vec<bool>,
    goal_faces: Vec<usize>,
}

impl SearchScratch {
    pub(crate) fn for_group(group: &GroupData) -> Self {
        Self {
            open: BinaryHeap::new(),
            nodes: Vec::new(),
            corners: vec![
                CornerState {
                    cost: f64::INFINITY,
                    successors: Vec::new(),
                };
                group.corners
            ],
            touched: Vec::new(),
            goals: vec![false; group.len()],
            goal_faces: Vec::new(),
        }
    }

    fn clear(&mut self) {
        self.open.clear();
        self.nodes.clear();
        for i in self.touched.drain(..) {
            self.corners[i].cost = f64::INFINITY;
            self.corners[i].successors.clear();
        }
        for i in self.goal_faces.drain(..) {
            self.goals[i] = false;
        }
    }

    fn path_contains_face(&self, mut parent: usize, face: usize) -> bool {
        while parent != NONE {
            let node = &self.nodes[parent];
            if node.entry / 3 == face {
                return true;
            }
            parent = node.parent;
        }
        false
    }
}

pub(crate) struct Query<'a> {
    pub group: &'a GroupData,
    pub vertices: &'a [Vec3],
    pub start_idx: usize,
    pub start: Vec3,
    pub end_idx: usize,
    pub end: Vec3,
}

#[derive(Clone, Copy)]
struct Finish {
    node: usize,
    turn: usize,
    cost: f64,
}

// Bound roundoff relative to the products being subtracted, not to world units.
#[inline]
fn side(ray: DVec2, offset: DVec2) -> f64 {
    let a = ray.x * offset.y;
    let b = ray.y * offset.x;
    let d = a - b;
    if d.abs() <= 32.0 * f64::EPSILON * (a.abs() + b.abs()) {
        0.0
    } else {
        d
    }
}

// Preserve exact mesh vertices. For an interior hit, solve t * ray = a + s * (b - a)
// by crossing with (b - a). Scaling the ray keeps a tangent from rotating past
// a corner. The signed areas u and v have opposite signs, so v - u is stable.
#[inline]
fn project_ray(ray: DVec2, a: DVec2, b: DVec2, u: f64, v: f64) -> DVec2 {
    if u == 0.0 {
        return a;
    }
    if v == 0.0 {
        return b;
    }
    ray * (a.perp_dot(b) / (v - u))
}

// The segment endpoints are already part of the route. Only interpolate a
// crease when they lie strictly on opposite sides. The signed distances then
// have opposite signs, so their difference stays stable for shallow crossings.
fn crease_crossing(start: DVec2, end: DVec2, a: Vec3, b: Vec3) -> Option<Vec3> {
    let edge = b.xz() - a.xz();
    let start = start - a.xz();
    let end = end - a.xz();
    let u = side(edge, start);
    let v = side(edge, end);
    if u == 0.0 || v == 0.0 || u.signum() == v.signum() {
        return None;
    }
    let crossing = if u.abs() <= v.abs() {
        start + (end - start) * (u / (u - v))
    } else {
        end + (start - end) * (v / (v - u))
    };
    let t = crossing.dot(edge) / edge.length_squared();
    Some(a.lerp(b, t.clamp(0.0, 1.0)))
}

/// Minimum distance from the root through the interval to the goal, ignoring
/// intervening walls. All three points are relative to the root.
/// Mirror the goal if it is on the same side of the interval as the root.
fn lower_bound([p, q]: [DVec2; 2], mut goal: DVec2) -> f64 {
    let edge = q - p;
    let distance = edge.perp_dot(goal - p);
    if distance > 0.0 {
        goal -= edge.perp() * (2.0 * distance / edge.length_squared());
    }
    if p.perp_dot(goal) < 0.0 {
        p.length() + p.distance(goal)
    } else if q.perp_dot(goal) > 0.0 {
        q.length() + q.distance(goal)
    } else {
        goal.length()
    }
}

impl Query<'_> {
    #[inline]
    fn edge(&self, i: usize) -> Edge {
        self.group.edges[i]
    }

    #[inline]
    fn vertex(&self, i: usize) -> Vec3 {
        self.vertices[self.edge(i).vertex]
    }

    #[inline]
    fn root(&self, i: usize) -> Vec3 {
        if i == NONE {
            self.start
        } else {
            self.vertex(i)
        }
    }

    // When the goal is on a portal or vertex, only the incident faces connected
    // by portals at that point count. Overlapping floors remain separate.
    fn mark_goals(&self, scratch: &mut SearchScratch) {
        scratch.goals[self.end_idx] = true;
        scratch.goal_faces.push(self.end_idx);
        let mut index = 0;
        while index < scratch.goal_faces.len() {
            let face = scratch.goal_faces[index];
            index += 1;
            for e in 3 * face..3 * face + 3 {
                let twin = self.edge(e).twin;
                if twin == NONE || scratch.goals[twin / 3] {
                    continue;
                }
                let a = self.vertex(e).xz();
                let b = self.vertex(impls::next(e)).xz();
                if side(b - a, self.end.xz() - a) == 0.0
                    && (self.end.xz() - a).dot(self.end.xz() - b) <= 0.0
                {
                    scratch.goals[twin / 3] = true;
                    scratch.goal_faces.push(twin / 3);
                }
            }
        }
    }

    pub(crate) fn search(&self, scratch: &mut SearchScratch, points: &mut Vec<Vec3>) -> Option<()> {
        points.clear();
        if self.start == self.end {
            points.push(self.start);
            return Some(());
        }
        if self.start_idx == self.end_idx {
            points.extend([self.start, self.end]);
            return Some(());
        }
        scratch.clear();
        self.mark_goals(scratch);
        if scratch.goals[self.start_idx] {
            points.extend([self.start, self.end]);
            return Some(());
        }
        let mut best = Finish {
            node: NONE,
            turn: NONE,
            cost: f64::INFINITY,
        };
        for e in 3 * self.start_idx..3 * self.start_idx + 3 {
            let p = self.vertex(e).xz() - self.start.xz();
            let q = self.vertex(impls::next(e)).xz() - self.start.xz();
            self.add(
                scratch,
                Node {
                    entry: self.edge(e).twin,
                    interval: [p, q],
                    root: NONE,
                    g: 0.0,
                    parent: NONE,
                },
            );
        }
        let mut next = self.schedule(scratch, 0);
        loop {
            let index = if let Some(i) = next.take() {
                i
            } else {
                let Some(QueueEntry { index, priority }) = scratch.open.pop() else {
                    break;
                };
                if priority >= best.cost.to_bits() {
                    break;
                }
                index
            };
            let node = &scratch.nodes[index];
            if node.root != NONE && node.g > scratch.corners[self.edge(node.root).corner].cost {
                continue;
            }
            let root = self.root(node.root).xz();
            let [p, q] = node.interval;
            let on_edge = p == DVec2::ZERO
                || q == DVec2::ZERO
                || (node.parent == NONE && side(p, q) == 0.0 && p.dot(q) <= 0.0);
            if scratch.goals[node.entry / 3] {
                let target = self.end.xz() - root;
                let turn = if !on_edge && side(p, target) < 0.0 {
                    let a = impls::next(node.entry);
                    if p != self.vertex(a).xz() - root {
                        continue;
                    }
                    a
                } else if !on_edge && side(q, target) > 0.0 {
                    if q != self.vertex(node.entry).xz() - root {
                        continue;
                    }
                    node.entry
                } else {
                    NONE
                };
                let cost = node.g
                    + if turn == NONE {
                        target.length()
                    } else {
                        let v = self.vertex(turn).xz();
                        root.distance(v) + v.distance(self.end.xz())
                    };
                if cost < best.cost {
                    best = Finish {
                        node: index,
                        turn,
                        cost,
                    };
                }
                continue;
            }
            let first = scratch.nodes.len();
            self.expand(scratch, index, root, on_edge);
            next = self.schedule(scratch, first);
        }
        if best.node == NONE {
            return None;
        }
        self.reconstruct(scratch, best, points);
        Some(())
    }

    #[inline]
    fn add(&self, scratch: &mut SearchScratch, node: Node) {
        if node.entry == NONE
            || node.entry / 3 == self.start_idx
            || node.interval[0] == node.interval[1]
        {
            return;
        }
        // A reversed DFS range wraps around zero, selecting the parent side.
        let entry = self.edge(node.entry);
        let [lo, hi] = entry.reachable;
        if self.group.order[self.end_idx].wrapping_sub(lo) >= hi.wrapping_sub(lo) {
            return;
        }
        // A collapsed face can send a ray around a vertex and back to the
        // same face without advancing. A shortest path never needs that loop.
        if entry.face_is_degenerate && scratch.path_contains_face(node.parent, node.entry / 3) {
            return;
        }
        scratch.nodes.push(node);
    }

    // Intermediate pruning: follow a single successor directly. Only competing
    // intervals need a lower bound and a place in the heap.
    #[inline]
    fn schedule(&self, scratch: &mut SearchScratch, first: usize) -> Option<usize> {
        if scratch.nodes.len() == first + 1 {
            return Some(first);
        }
        let mut immediate = scratch.open.peek().map_or(u64::MAX, |head| head.priority);
        let mut next = None;
        for index in first..scratch.nodes.len() {
            let node = &scratch.nodes[index];
            let goal = self.end.xz() - self.root(node.root).xz();
            let f = node.g + lower_bound(node.interval, goal);
            let mut queued = QueueEntry {
                index,
                priority: f.to_bits(),
            };
            if queued.priority <= immediate {
                immediate = queued.priority;
                let Some(previous) = next.replace(queued) else {
                    continue;
                };
                queued = previous;
            }
            scratch.open.push(queued);
        }
        next.map(|entry| entry.index)
    }

    #[inline]
    fn expand(&self, scratch: &mut SearchScratch, index: usize, root: DVec2, on_edge: bool) {
        let node = scratch.nodes[index];
        let [p, q] = node.interval;
        let b_edge = node.entry;
        let a_edge = impls::next(b_edge);
        let tip = impls::prev(b_edge);
        let ac = self.edge(a_edge).twin;
        let cb = self.edge(tip).twin;
        let [world_a, world_b, world_c] = [a_edge, b_edge, tip].map(|e| self.vertex(e).xz());
        let [a, b, c] = [world_a - root, world_b - root, world_c - root];
        let emit = |scratch: &mut SearchScratch, entry, interval| {
            self.add(
                scratch,
                Node {
                    entry,
                    interval,
                    parent: index,
                    ..node
                },
            );
        };
        if on_edge {
            emit(scratch, ac, [a, c]);
            emit(scratch, cb, [c, b]);
            return;
        }

        // Project both rays onto the two exit edges A-C and C-B. When C is
        // outside the cone, both rays hit the same exit. Only a visible mesh
        // corner may start a new root in the shadow beyond either ray.
        let left = side(p, c);
        let right = side(q, c);
        if left <= 0.0 {
            let at_b = side(p, b);
            let l = project_ray(p, c, b, left, at_b);
            let r = if q == b {
                b
            } else {
                project_ray(q, c, b, right, side(q, b))
            };
            emit(scratch, cb, [l, r]);
            if p == a {
                // Rebase from the mesh vertices so exact endpoints still
                // compare equal when the next triangle is expanded.
                let c_from_a = world_c - world_a;
                let l_from_a = project_ray(p, c_from_a, world_b - world_a, left, at_b);
                self.emit_turn(
                    scratch,
                    index,
                    a_edge,
                    node.g + a.length(),
                    [(ac, [DVec2::ZERO, c_from_a]), (cb, [c_from_a, l_from_a])],
                );
            }
        } else if right >= 0.0 {
            let l = if p == a {
                a
            } else {
                project_ray(p, a, c, side(p, a), left)
            };
            let at_a = side(q, a);
            let r = project_ray(q, a, c, at_a, right);
            emit(scratch, ac, [l, r]);
            if q == b {
                let c_from_b = world_c - world_b;
                let r_from_b = project_ray(q, world_a - world_b, c_from_b, at_a, right);
                self.emit_turn(
                    scratch,
                    index,
                    b_edge,
                    node.g + b.length(),
                    [(ac, [r_from_b, c_from_b]), (cb, [c_from_b, DVec2::ZERO])],
                );
            }
        } else {
            let l = if p == a {
                a
            } else {
                project_ray(p, a, c, side(p, a), left)
            };
            let r = if q == b {
                b
            } else {
                project_ray(q, c, b, right, side(q, b))
            };
            emit(scratch, ac, [l, c]);
            emit(scratch, cb, [c, r]);
        }
    }

    #[inline]
    fn emit_turn(
        &self,
        scratch: &mut SearchScratch,
        parent: usize,
        root: usize,
        g: f64,
        exits: [(usize, [DVec2; 2]); 2],
    ) {
        let corner = self.edge(root).corner;
        if corner == NONE {
            return;
        }
        let state = &mut scratch.corners[corner];
        if g > state.cost {
            return;
        }
        if g < state.cost {
            if state.cost.is_infinite() {
                scratch.touched.push(corner);
            }
            state.cost = g;
            state.successors.clear();
        }

        // Equal-cost routes can merge at a turn. Keep each distinct exit
        // interval once per corner, without indexing every straight projection.
        let first = scratch.nodes.len();
        for (entry, interval) in exits {
            if scratch.corners[corner].successors.iter().any(|&i| {
                let previous = &scratch.nodes[i];
                previous.entry == entry && previous.interval == interval
            }) {
                continue;
            }
            self.add(
                scratch,
                Node {
                    root,
                    g,
                    entry,
                    interval,
                    parent,
                },
            );
        }
        scratch.corners[corner]
            .successors
            .extend(first..scratch.nodes.len());
    }

    // Walk the winning interval chain backwards. Turns are actual mesh
    // vertices. Interpolate crossings only where adjacent planes differ.
    fn reconstruct(&self, scratch: &SearchScratch, finish: Finish, points: &mut Vec<Vec3>) {
        points.push(self.end);
        let mut end = self.end;
        if finish.turn != NONE {
            end = self.vertex(finish.turn);
            append_point(points, end);
        }
        let mut i = finish.node;
        while i != NONE {
            let node = scratch.nodes[i];
            let root = self.root(node.root);
            if self.edge(node.entry).crease {
                let a = self.vertex(node.entry);
                let b = self.vertex(impls::next(node.entry));
                if let Some(point) = crease_crossing(root.xz(), end.xz(), a, b) {
                    append_point(points, point);
                }
            }
            i = node.parent;
            if i != NONE && scratch.nodes[i].root != node.root {
                append_point(points, root);
                end = root;
            }
        }
        append_point(points, self.start);
        points.reverse();
    }
}

fn append_point(points: &mut Vec<Vec3>, point: Vec3) {
    if let Some(last) = points.last() {
        if last.distance_squared(point) <= 1e-20 {
            return;
        }
    }
    // A tangent can touch several corners without changing direction. Keep
    // height changes by testing collinearity in 3D rather than in XZ.
    if let [.., a, b] = points.as_slice() {
        let u = *b - *a;
        let v = point - *b;
        if u.dot(v) > 0.0
            && u.cross(v).length_squared() <= 1e-26 * u.length_squared() * v.length_squared()
        {
            points.pop();
        }
    }
    points.push(point);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::builder;

    #[test]
    fn projection_preserves_a_tangent_ray_across_a_portal_in_both_directions() {
        let ray = DVec2::new(0.00001, 1.0);
        let a = DVec2::new(1.0, 1.0);
        let b = DVec2::new(-1.0, 2.0);
        for (from, to) in [(a, b), (b, a)] {
            let hit = project_ray(ray, from, to, side(ray, from), side(ray, to));
            assert_eq!(side(ray, hit), 0.0);
            assert_eq!(side(b - a, hit - a), 0.0);
        }
    }

    #[test]
    fn lower_bound_uses_visibility_endpoints_and_reflection() {
        let portal = [DVec2::new(1.0, -1.0), DVec2::new(1.0, 1.0)];
        let h = |x, y| lower_bound(portal, DVec2::new(x, y));
        assert_eq!(h(3.0, 0.0), 3.0);
        assert_eq!(h(-1.0, 0.0), 3.0);
        assert_eq!(h(2.0, 3.0), 2.0_f64.sqrt() + 5.0_f64.sqrt());
        assert_eq!(h(2.0, -3.0), h(2.0, 3.0));
    }

    #[test]
    fn equal_cost_detours_do_not_multiply_after_rejoining() {
        // Each ten-column section forces a zigzag, with two equally short
        // ways around the central hole. Both routes share the next bend.
        const SECTIONS: u32 = 8;
        let width = SECTIONS * 10 + 1;
        let mut positions = Vec::new();
        let mut indices = Vec::new();
        for x in 0..=width {
            for z in 0..=6 {
                positions.extend([x as f32, 0.0, z as f32]);
                let blocked = match x % 10 {
                    0 => z >= 1,
                    2 => z < 3,
                    4 => (2..4).contains(&z),
                    6 => z >= 3,
                    8 => z < 5,
                    _ => false,
                };
                if x < width && z < 6 && !blocked {
                    let a = x * 7 + z;
                    indices.extend([a, a + 7, a + 1, a + 7, a + 8, a + 1]);
                }
            }
        }
        let zone =
            builder::create_zone(&positions, &indices, 0.001).expect("the zigzag corridor builds");
        let group = GroupData::from_nodes(&zone.groups[0], &zone.vertices);
        let mut scratch = SearchScratch::for_group(&group);
        let mut points = Vec::new();
        let a = (0, Vec3::new(0.5, 0.0, 0.5));
        let b = (group.len() - 1, Vec3::new(f64::from(width) - 0.5, 0.0, 0.5));
        let section = 4.0 + 2.0_f64.sqrt() + 3.0 * 5.0_f64.sqrt() + 17.0_f64.sqrt();
        let expected = f64::from(SECTIONS) * section - 1.0 + 2.0_f64.sqrt();
        for ((start_idx, start), (end_idx, end)) in [(a, b), (b, a), (a, b)] {
            Query {
                group: &group,
                vertices: &zone.vertices,
                start_idx,
                start,
                end_idx,
                end,
            }
            .search(&mut scratch, &mut points)
            .expect("the corridor is connected");
            let length: f64 = points.windows(2).map(|p| p[0].distance(p[1])).sum();
            assert!((length - expected).abs() < 1e-10, "{length} != {expected}");
            assert!(
                scratch.nodes.len() < 4 * group.len(),
                "{} intervals for {} faces",
                scratch.nodes.len(),
                group.len()
            );
        }
    }

    #[test]
    fn both_triangulations_match_the_shorter_side_of_a_rectangle() {
        // The hole is [3,5] x [2,6]. All tested start/goal pairs lie between
        // the two tangents z=2 and z=6, so both candidate lengths are known.
        let mut positions = Vec::new();
        for z in 0..=8 {
            for x in 0..=8 {
                positions.extend([x as f32, 0.0, z as f32]);
            }
        }
        for flip in [0, 1] {
            let mut indices = Vec::new();
            for z in 0..8 {
                for x in 0..8 {
                    if (3..5).contains(&x) && (2..6).contains(&z) {
                        continue;
                    }
                    let a = z * 9 + x;
                    let (b, c, d) = (a + 1, a + 9, a + 10);
                    if (x + z) % 2 == flip {
                        indices.extend([a, b, c, b, d, c]);
                    } else {
                        indices.extend([a, b, d, a, d, c]);
                    }
                }
            }
            let zone = builder::create_zone(&positions, &indices, 0.001)
                .expect("a rectangular ring builds");
            let faces = &zone.groups[0];
            let group = GroupData::from_nodes(faces, &zone.vertices);
            assert_eq!(group.corners, 4);
            let mut scratch = SearchScratch::for_group(&group);
            let mut points = Vec::new();
            let locate = |p| {
                faces
                    .iter()
                    .position(|face| crate::math::is_vector_in_polygon(&p, face, &zone.vertices))
                    .expect("sample on mesh")
            };
            for z1 in [2.0, 2.125, 3.0, 4.0, 5.0, 5.875, 6.0] {
                for z2 in [2.0, 2.25, 3.0, 4.0, 5.0, 5.75, 6.0] {
                    let a = Vec3::new(1.0, 0.0, z1);
                    let b = Vec3::new(7.0, 0.0, z2);
                    let via = |z| {
                        a.distance(Vec3::new(3.0, 0.0, z))
                            + 2.0
                            + b.distance(Vec3::new(5.0, 0.0, z))
                    };
                    let expected = via(2.0).min(via(6.0));
                    for (start, end) in [(a, b), (b, a)] {
                        Query {
                            group: &group,
                            vertices: &zone.vertices,
                            start,
                            end,
                            start_idx: locate(start),
                            end_idx: locate(end),
                        }
                        .search(&mut scratch, &mut points)
                        .expect("ring is connected");
                        assert_eq!(points.first(), Some(&start));
                        assert_eq!(points.last(), Some(&end));
                        if z1 == z2 && (z1 == 2.0 || z1 == 6.0) {
                            assert_eq!(points, [start, end], "a tangent needs no extra turns");
                        }
                        let length: f64 = points
                            .windows(2)
                            .map(|pair| pair[0].distance(pair[1]))
                            .sum();
                        assert!(
                            (length - expected).abs() < 1e-10,
                            "{points:?}, expected {expected}"
                        );
                    }
                }
            }
        }
    }
}
