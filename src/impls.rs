use std::ops::Range;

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

#[derive(Debug, Clone)]
pub struct ZoneInput {
    pub groups: Vec<Vec<PolygonInput>>,
    pub vertices: Vec<Vec3>,
}

#[derive(Debug, Clone)]
pub struct Portal3 {
    pub left: Vec3,
    pub right: Vec3,
}

#[derive(Debug, Clone)]
pub struct GroupData {
    neighbour_offsets: Vec<usize>,
    links: Vec<NeighborLink>,
    portal_midpoints: Vec<Vec3>,
    tree: Vec<TreeNode>,
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct NeighborLink {
    pub(crate) index: usize,
    pub(crate) portal: [usize; 2],
    pub(crate) source: usize,
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct TreeNode {
    pub(crate) depth: usize,
    pub(crate) parent_link: usize,
}

impl GroupData {
    pub fn from_nodes(nodes: &[PolygonInput], vertices: &[Vec3]) -> Self {
        let mut neighbour_offsets = Vec::with_capacity(nodes.len() + 1);
        let mut links = Vec::new();
        neighbour_offsets.push(0);
        for (source, node) in nodes.iter().enumerate() {
            for (&index, &portal) in node.neighbours.iter().zip(&node.portals) {
                if index < nodes.len() {
                    links.push(NeighborLink {
                        index,
                        portal,
                        source,
                    });
                }
            }
            neighbour_offsets.push(links.len());
        }
        let mut group = Self {
            neighbour_offsets,
            links,
            portal_midpoints: Vec::new(),
            tree: Vec::new(),
        };
        group.tree = group.build_tree();
        if group.tree.is_empty() {
            group.portal_midpoints = group
                .links
                .iter()
                .map(|link| {
                    let [left, right] = link.portal;
                    (vertices[left] + vertices[right]) * 0.5
                })
                .collect();
        }
        group
    }

    pub fn node_by_id<'a>(&self, nodes: &'a [PolygonInput], id: usize) -> Option<&'a PolygonInput> {
        nodes.get(id)
    }

    pub(crate) fn links(&self) -> &[NeighborLink] {
        &self.links
    }

    pub(crate) fn portal_midpoints(&self) -> &[Vec3] {
        &self.portal_midpoints
    }

    pub(crate) fn tree(&self) -> &[TreeNode] {
        &self.tree
    }

    pub(crate) fn outgoing_links(&self, node_idx: usize) -> Range<usize> {
        self.neighbour_offsets[node_idx]..self.neighbour_offsets[node_idx + 1]
    }

    pub fn len(&self) -> usize {
        self.neighbour_offsets.len() - 1
    }

    fn build_tree(&self) -> Vec<TreeNode> {
        let len = self.len();
        // A group from the builder is connected and every portal contributes
        // two directed links. A connected graph with n - 1 edges is a tree.
        if len < 2 || self.links.len() != (len - 1) * 2 {
            return Vec::new();
        }

        let mut tree = vec![
            TreeNode {
                depth: 0,
                parent_link: 0
            };
            len
        ];
        let mut stack = vec![0];
        while let Some(node) = stack.pop() {
            for state in self.outgoing_links(node) {
                let link = self.links[state];
                if link.index == 0 || tree[link.index].depth != 0 {
                    continue;
                }
                let parent_link = self
                    .outgoing_links(link.index)
                    .find(|&state| self.links[state].index == node)
                    .expect("a tree portal has a link in both directions");
                tree[link.index] = TreeNode {
                    depth: tree[node].depth + 1,
                    parent_link,
                };
                stack.push(link.index);
            }
        }
        tree
    }
}
