use crate::impls::{GroupData, Vec3};
use std::cmp::Ordering;
use std::collections::BinaryHeap;

#[derive(Clone)]
struct HeapNode {
    state: usize,
    g: f64,
    priority: i64,
}

const HEURISTIC_SCALE: f64 = 0.999;
const WORD_BITS: usize = usize::BITS as usize;

#[inline]
fn bit_position(idx: usize) -> (usize, usize) {
    (idx / WORD_BITS, 1 << (idx % WORD_BITS))
}

pub(crate) struct AstarScratch {
    open: BinaryHeap<HeapNode>,
    visited: Vec<usize>,
    dirty_words: Vec<usize>,
    g_score: Vec<f64>,
    parent: Vec<usize>,
    path: Vec<[usize; 2]>,
    reverse_path: Vec<[usize; 2]>,
}

impl AstarScratch {
    pub(crate) fn for_group(group: &GroupData) -> Self {
        let state_count = group.portal_midpoints().len() + 1;
        let word_count = state_count.div_ceil(WORD_BITS);
        Self {
            open: BinaryHeap::with_capacity(if group.tree().is_empty() {
                group.len()
            } else {
                0
            }),
            visited: vec![0; word_count],
            dirty_words: Vec::with_capacity(word_count),
            g_score: vec![0.0; state_count],
            parent: vec![0; state_count],
            path: Vec::with_capacity(group.len()),
            reverse_path: Vec::new(),
        }
    }

    fn reset(&mut self, group: &GroupData) {
        if self.g_score.len() != group.links().len() + 1 {
            *self = Self::for_group(group);
            return;
        }
        self.open.clear();
        self.path.clear();
        // The first visit initializes the state's score and parent.
        for word in self.dirty_words.drain(..) {
            self.visited[word] = 0;
        }
    }

    #[inline]
    fn visit(&mut self, idx: usize) -> bool {
        let (word, bit) = bit_position(idx);
        let visited = &mut self.visited[word];
        if *visited & bit != 0 {
            return false;
        }
        if *visited == 0 {
            self.dirty_words.push(word);
        }
        *visited |= bit;
        true
    }
}

fn priority_key(score: f64) -> i64 {
    // Apply the f64::total_cmp bit transformation once per insertion.
    let bits = score.to_bits() as i64;
    bits ^ (((bits >> 63) as u64 >> 1) as i64)
}

impl PartialEq for HeapNode {
    fn eq(&self, other: &Self) -> bool {
        self.cmp(other) == Ordering::Equal
    }
}

impl Eq for HeapNode {}

impl PartialOrd for HeapNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for HeapNode {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .priority
            .cmp(&self.priority)
            .then_with(|| self.state.cmp(&other.state))
    }
}

fn tree_path(group: &GroupData, mut start: usize, mut end: usize, scratch: &mut AstarScratch) {
    let tree = group.tree();
    let links = group.links();
    scratch.path.clear();
    scratch.reverse_path.clear();
    // Lift both ends to their common ancestor. Only visit triangles on this path.
    while start != end {
        if tree[start].depth >= tree[end].depth {
            let link = links[tree[start].parent_link];
            scratch.path.push(link.portal);
            start = link.index;
        } else {
            let link = links[tree[end].parent_link];
            scratch.reverse_path.push(link.portal);
            end = link.index;
        }
    }
    scratch.path.extend(scratch.reverse_path.iter().rev());
}

pub(crate) fn astar_search<'scratch>(
    group_data: &GroupData,
    start_idx: usize,
    start: Vec3,
    end_idx: usize,
    end: Vec3,
    scratch: &'scratch mut AstarScratch,
) -> Option<&'scratch [[usize; 2]]> {
    let len = group_data.len();
    if start_idx >= len || end_idx >= len {
        return None;
    }
    if start_idx == end_idx {
        return Some(&[]);
    }
    if !group_data.tree().is_empty() {
        tree_path(group_data, start_idx, end_idx, scratch);
        return Some(&scratch.path);
    }

    // Each directed link is a state for entering its destination triangle.
    // The start has its own state because it has no incoming link.
    let links = group_data.links();
    let midpoints = group_data.portal_midpoints();
    let start_state = links.len();
    scratch.reset(group_data);
    scratch.g_score[start_state] = 0.0;
    scratch.parent[start_state] = start_state;

    scratch.open.push(HeapNode {
        state: start_state,
        g: 0.0,
        priority: priority_key(start.distance(end) * HEURISTIC_SCALE),
    });

    while let Some(current) = scratch.open.pop() {
        if current.g > scratch.g_score[current.state] {
            continue;
        }
        let incoming = links.get(current.state);
        let current_idx = incoming.map_or(start_idx, |link| link.index);
        if current_idx == end_idx {
            let mut state = current.state;
            while state != start_state {
                scratch.path.push(links[state].portal);
                state = scratch.parent[state];
            }
            scratch.path.reverse();
            return Some(scratch.path.as_slice());
        }

        let current_position = midpoints.get(current.state).copied().unwrap_or(start);
        for state in group_data.outgoing_links(current_idx) {
            let neighbour = links[state];
            // Crossing back through the same portal cannot improve the route.
            if incoming.is_some_and(|link| {
                link.source == neighbour.index && link.portal == neighbour.portal
            }) {
                continue;
            }
            let neighbour_position = midpoints[state];
            let g = current.g + current_position.distance(neighbour_position);
            if scratch.visit(state) || g < scratch.g_score[state] {
                let distance_to_end = neighbour_position.distance(end);
                let remaining_cost = if neighbour.index == end_idx {
                    distance_to_end
                } else {
                    distance_to_end * HEURISTIC_SCALE
                };
                scratch.parent[state] = current.state;
                scratch.g_score[state] = g;
                scratch.open.push(HeapNode {
                    state,
                    g,
                    priority: priority_key(g + remaining_cost),
                });
            }
        }
    }

    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::impls::PolygonInput;

    fn cycle_with_expensive_shortcut(len: usize) -> (GroupData, Vec<Vec3>) {
        let mut nodes: Vec<_> = (0..len)
            .map(|id| {
                let mut neighbours = Vec::new();
                let mut portals = Vec::new();
                if id > 0 {
                    neighbours.push(id - 1);
                    portals.push([id - 1, id]);
                }
                if id + 1 < len {
                    neighbours.push(id + 1);
                    portals.push([id, id + 1]);
                }
                PolygonInput {
                    id,
                    group_id: 0,
                    portals,
                    neighbours,
                    vertex_indices: [0, 1, 2],
                    center: Vec3::new(id as f64, 0.0, 0.0),
                }
            })
            .collect();
        let mut vertices: Vec<_> = (0..len).map(|i| Vec3::new(i as f64, 0.0, 0.0)).collect();
        // Add a high-cost shortcut so searches still follow the chain, but use A*.
        let portal = [0, len];
        vertices.push(Vec3::new(0.0, len as f64 * 8.0, 0.0));
        nodes[0].neighbours.push(len - 1);
        nodes[0].portals.push(portal);
        nodes[len - 1].neighbours.push(0);
        nodes[len - 1].portals.push(portal);
        (GroupData::from_nodes(&nodes, &vertices), vertices)
    }

    #[test]
    fn reuses_scratch_for_reverse_path_across_word_boundaries() {
        let last = 2 * usize::BITS as usize;
        let (group, _) = cycle_with_expensive_shortcut(last + 1);
        let mut scratch = AstarScratch::for_group(&group);
        let start = Vec3::ZERO;
        let end = Vec3::new(last as f64, 0.0, 0.0);

        assert_eq!(
            astar_search(&group, 0, start, last, end, &mut scratch)
                .expect("the chain connects the start and end"),
            (0..last).map(|i| [i, i + 1]).collect::<Vec<_>>()
        );
        assert_eq!(
            astar_search(&group, last, end, 0, start, &mut scratch)
                .expect("the chain also connects in reverse"),
            (0..last).rev().map(|i| [i, i + 1]).collect::<Vec<_>>()
        );
    }

    #[test]
    fn resizes_scratch_when_node_count_grows_within_the_same_word() {
        let boundary = usize::BITS as usize;
        let (smaller_group, _) = cycle_with_expensive_shortcut(boundary + 1);
        let mut scratch = AstarScratch::for_group(&smaller_group);
        let (group, vertices) = cycle_with_expensive_shortcut(boundary + 2);

        assert_eq!(
            astar_search(
                &group,
                boundary,
                vertices[boundary],
                boundary + 1,
                vertices[boundary + 1],
                &mut scratch,
            )
            .expect("the chain connects across the old boundary"),
            [[boundary, boundary + 1]]
        );
    }

    #[test]
    fn tree_route_lifts_both_branches_to_the_common_ancestor() {
        let vertices = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
        let nodes: Vec<_> = [
            (vec![1, 2], vec![[0, 1], [0, 2]]),
            (vec![0, 3], vec![[0, 1], [1, 3]]),
            (vec![0], vec![[0, 2]]),
            (vec![1], vec![[1, 3]]),
        ]
        .into_iter()
        .enumerate()
        .map(|(id, (neighbours, portals))| PolygonInput {
            id,
            group_id: 0,
            neighbours,
            portals,
            vertex_indices: [0, 1, 2],
            center: vertices[id],
        })
        .collect();
        let group = GroupData::from_nodes(&nodes, &vertices);
        let mut scratch = AstarScratch::for_group(&group);

        let path = astar_search(&group, 3, vertices[3], 2, vertices[2], &mut scratch);
        assert_eq!(path, Some([[1, 3], [0, 1], [0, 2]].as_slice()));
        let path = astar_search(&group, 2, vertices[2], 3, vertices[3], &mut scratch);
        assert_eq!(path, Some([[0, 2], [0, 1], [1, 3]].as_slice()));
    }
}
