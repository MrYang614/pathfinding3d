use glam::Vec3Swizzles;

pub type Vec3 = glam::DVec3;

#[derive(Debug, Clone)]
pub struct PolygonInput {
    pub id: usize,
    pub group_id: i32,
    pub neighbours: Vec<usize>,
    pub portals: Vec<[usize; 2]>,
    pub vertex_indices: [usize; 3],
    pub center: Vec3,
}

impl PolygonInput {
    pub(crate) fn has_repeated_vertex(&self) -> bool {
        let [a, b, c] = self.vertex_indices;
        a == b || b == c || c == a
    }
}

#[derive(Debug, Clone)]
pub struct ZoneInput {
    pub groups: Vec<Vec<PolygonInput>>,
    pub vertices: Vec<Vec3>,
}

pub(crate) const NONE: usize = usize::MAX;

/// Counterclockwise half-edges in XZ. Each triangle occupies three consecutive slots.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Edge {
    pub vertex: usize,
    pub twin: usize,
    pub corner: usize,
    pub crease: bool,
    pub face_is_degenerate: bool,
    // DFS interval reachable across a bridge without crossing it again.
    // A reversed interval denotes the complement.
    pub reachable: [usize; 2],
}

#[inline]
pub(crate) fn next(edge: usize) -> usize {
    if edge % 3 == 2 {
        edge - 2
    } else {
        edge + 1
    }
}

#[inline]
pub(crate) fn prev(edge: usize) -> usize {
    if edge.is_multiple_of(3) {
        edge + 2
    } else {
        edge - 1
    }
}

#[derive(Debug, Clone)]
pub struct GroupData {
    pub(crate) edges: Vec<Edge>,
    pub(crate) corners: usize,
    pub(crate) order: Vec<usize>,
}

impl GroupData {
    pub fn len(&self) -> usize {
        self.edges.len() / 3
    }

    pub fn from_nodes(nodes: &[PolygonInput], vertices: &[Vec3]) -> Self {
        let mut edges = Vec::with_capacity(nodes.len() * 3);
        let mut has_degenerate_faces = false;
        for node in nodes {
            let mut ids = node.vertex_indices;
            let [a, b, c] = ids.map(|i| vertices[i].xz());
            let signed_area_twice = (b - a).perp_dot(c - a);
            if signed_area_twice < 0.0 {
                ids.swap(1, 2);
            }
            has_degenerate_faces |= signed_area_twice == 0.0;
            edges.extend(ids.map(|vertex| Edge {
                vertex,
                twin: NONE,
                corner: NONE,
                crease: false,
                face_is_degenerate: signed_area_twice == 0.0,
                reachable: [0, NONE],
            }));
        }

        if has_degenerate_faces {
            orient_collinear_faces(nodes, &mut edges);
        }

        for (i, node) in nodes.iter().enumerate() {
            if has_degenerate_faces && node.has_repeated_vertex() {
                continue;
            }
            for (&j, &portal) in node.neighbours.iter().zip(&node.portals) {
                if j <= i || j >= nodes.len() {
                    continue;
                }
                if has_degenerate_faces && nodes[j].has_repeated_vertex() {
                    continue;
                }
                let (Some(e), Some(t)) =
                    (half_edge(&edges, i, portal), half_edge(&edges, j, portal))
                else {
                    continue;
                };
                // Folds with overlapping interiors in XZ have no planar portal.
                if edges[e].vertex == edges[t].vertex
                    || edges[e].twin != NONE
                    || edges[t].twin != NONE
                {
                    continue;
                }
                let [u, v] = portal;
                let [a, b, c, d] =
                    [u, v, edges[prev(e)].vertex, edges[prev(t)].vertex].map(|id| vertices[id]);
                // A collinear bridge has no unique plane. Reconstruct its
                // crossings and let the 3D collinearity test remove flat ones.
                let crease = edges[e].face_is_degenerate
                    || edges[t].face_is_degenerate
                    || (b - a).cross(c - a).dot(d - a) != 0.0;
                edges[e].twin = t;
                edges[t].twin = e;
                edges[e].crease = crease;
                edges[t].crease = crease;
            }
        }
        // Only reflex boundary corners can force a turn. Walk each connected
        // fan independently so sectors touching at a point cannot share costs.
        let mut corners = 0;
        for first in 0..edges.len() {
            if edges[first].twin != NONE {
                continue;
            }
            if !is_reflex_fan(&edges, vertices, first) {
                continue;
            }
            let mut e = first;
            loop {
                edges[e].corner = corners;
                let twin = edges[prev(e)].twin;
                if twin == NONE {
                    break;
                }
                e = twin;
            }
            corners += 1;
        }
        let order = index_bridges(&mut edges);
        Self {
            edges,
            corners,
            order,
        }
    }

    pub fn node_by_id<'a>(&self, nodes: &'a [PolygonInput], id: usize) -> Option<&'a PolygonInput> {
        nodes.get(id)
    }
}

fn half_edge(edges: &[Edge], face: usize, [u, v]: [usize; 2]) -> Option<usize> {
    (3 * face..3 * face + 3).find(|&e| {
        let pair = [edges[e].vertex, edges[next(e)].vertex];
        pair == [u, v] || pair == [v, u]
    })
}

// A zero XZ area gives no winding. Propagate the orientation of adjacent
// walkable faces across chains of collinear triangles before pairing twins.
fn orient_collinear_faces(nodes: &[PolygonInput], edges: &mut [Edge]) {
    let mut oriented: Vec<bool> = edges
        .chunks_exact(3)
        .map(|face| !face[0].face_is_degenerate)
        .collect();
    let mut pending = Vec::new();
    for (i, node) in nodes.iter().enumerate() {
        if !oriented[i] && !node.has_repeated_vertex() {
            if let Some(&parent) = node.neighbours.iter().find(|&&j| oriented[j]) {
                pending.push(parent);
            }
        }
    }
    while let Some(i) = pending.pop() {
        let node = &nodes[i];
        for (&j, &portal) in node.neighbours.iter().zip(&node.portals) {
            if oriented[j] || nodes[j].has_repeated_vertex() {
                continue;
            }
            let (Some(e), Some(t)) = (half_edge(edges, i, portal), half_edge(edges, j, portal))
            else {
                continue;
            };
            if edges[e].vertex == edges[t].vertex {
                edges.swap(3 * j + 1, 3 * j + 2);
            }
            oriented[j] = true;
            pending.push(j);
        }
    }
}

fn is_reflex_fan(edges: &[Edge], vertices: &[Vec3], first: usize) -> bool {
    let origin = vertices[edges[first].vertex].xz();
    let initial = vertices[edges[next(first)].vertex].xz() - origin;
    let mut edge = first;
    // Each projected triangle sweeps less than 180 degrees counterclockwise.
    // A fan exceeding 180 must enter the opposite half-plane, even when its
    // last ray wraps all the way back to the first on a spiral ramp.
    loop {
        let incoming = edges[prev(edge)];
        let ray = vertices[incoming.vertex].xz() - origin;
        if initial.perp_dot(ray) < 0.0 {
            return true;
        }
        if incoming.twin == NONE {
            return false;
        }
        edge = incoming.twin;
    }
}

// A shortest path never crosses a bridge twice. Number faces in DFS order so
// the child side of each bridge is one contiguous range, even in a long strip.
fn index_bridges(edges: &mut [Edge]) -> Vec<usize> {
    let mut order = vec![NONE; edges.len() / 3];
    let mut low = vec![0; order.len()];
    let mut stack = Vec::new();
    let mut time = 0;
    for start in 0..order.len() {
        if order[start] != NONE {
            continue;
        }
        order[start] = time;
        low[start] = time;
        time += 1;
        stack.push((start, NONE, 0));
        while let Some((face, entry, slot)) = stack.pop() {
            if slot == 3 {
                if entry != NONE {
                    let reverse = edges[entry].twin;
                    let parent = reverse / 3;
                    if low[face] > order[parent] {
                        edges[entry].reachable = [order[face], time];
                        edges[reverse].reachable = [time, order[face]];
                    }
                    low[parent] = low[parent].min(low[face]);
                }
                continue;
            }
            let e = face * 3 + slot;
            stack.push((face, entry, slot + 1));
            let twin = edges[e].twin;
            if e == entry || twin == NONE {
                continue;
            }
            let other = twin / 3;
            if order[other] != NONE {
                low[face] = low[face].min(order[other]);
            } else {
                order[other] = time;
                low[other] = time;
                time += 1;
                stack.push((other, twin, 0));
            }
        }
    }
    order
}
