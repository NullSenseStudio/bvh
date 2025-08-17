use std::{cmp::Ordering, collections::BinaryHeap};

use crate::{
    aabb::Bounded,
    bounding_hierarchy::BHValue,
    bvh::{Bvh, BvhNode},
    query::{Coverage, NodeState, OrderedItem, OrderedQuery, UnorderedItem, UnorderedQuery},
    utils::fast_min,
};

/// Iterator to traverse a [`Bvh`] without memory allocations.
pub struct BvhUnorderedIterator<'bvh, 'query, 'shape, T, const D: usize, Query, Shape>
where
    T: BHValue,
    Query: UnorderedQuery<'shape, T, D, Shape>,
    Shape: Bounded<T, D>,
{
    bvh: &'bvh Bvh<T, D>,
    query: &'query Query,
    shapes: &'shape [Shape],
    stack: heapless::Vec<(usize, Query::State), 32>,
}

impl<'bvh, 'query, 'shape, T, const D: usize, Query, Shape>
    BvhUnorderedIterator<'bvh, 'query, 'shape, T, D, Query, Shape>
where
    T: BHValue,
    Query: UnorderedQuery<'shape, T, D, Shape>,
    Shape: Bounded<T, D>,
{
    /// Creates a new [`BvhUnorderedIterator`].
    pub fn new(bvh: &'bvh Bvh<T, D>, query: &'query Query, shapes: &'shape [Shape]) -> Self {
        let mut stack = heapless::Vec::new();
        match bvh.nodes.first() {
            None => (), // Empty BVH = empty stack
            Some(BvhNode::Leaf { shape_index, .. }) => {
                // The BVH contains only one shape.
                // We must determine state from its AABB before testing the shape.
                let state =
                    query.aabb_match(Query::State::new_pending(), &shapes[*shape_index].aabb());
                if state.coverage() != Coverage::Excluded {
                    let _ = stack.push((0, state));
                }
            }
            Some(_) => {
                let _ = stack.push((0, Query::State::new_pending()));
            }
        }

        BvhUnorderedIterator {
            bvh,
            query,
            shapes,
            stack,
        }
    }

    /// Pushes a node on the end of the stack.
    ///
    /// # Panics
    ///
    /// Panics if the stack overflows.
    fn push_stack(&mut self, node_index: usize, state: Query::State) {
        // TODO: Prevent overflow https://github.com/svenstaro/bvh/issues/136
        self.stack
            .push((node_index, state))
            .map_err(|_| ())
            .expect("BvhUnorderedIterator stack overflow");
    }
}

impl<'shape, T, const D: usize, Query, Shape> Iterator
    for BvhUnorderedIterator<'_, '_, 'shape, T, D, Query, Shape>
where
    T: BHValue,
    Query: UnorderedQuery<'shape, T, D, Shape>,
    Shape: Bounded<T, D>,
{
    type Item = UnorderedItem<&'shape Shape, Query::Byproduct>;

    #[cfg_attr(all(test, feature = "bench"), inline(always))]
    fn next(&mut self) -> Option<Self::Item> {
        let (mut node_index, mut state) = self.stack.pop()?;
        loop {
            debug_assert_ne!(state.coverage(), Coverage::Excluded);
            match self.bvh.nodes[node_index] {
                BvhNode::Node {
                    child_l_index,
                    ref child_l_aabb,
                    child_r_index,
                    ref child_r_aabb,
                    ..
                } => {
                    // Only right child nodes are pushed so they are traversed last.
                    // This matches unordered_collect_recursive's traversal order with the same query.
                    if state.coverage() == Coverage::Included {
                        self.push_stack(child_r_index, state.clone());
                        node_index = child_l_index;
                        continue;
                    } else {
                        let child_r_state = self.query.aabb_match(state.clone(), child_r_aabb);
                        if child_r_state.coverage() != Coverage::Excluded {
                            self.push_stack(child_r_index, child_r_state);
                        }
                        let child_l_state = self.query.aabb_match(state, child_l_aabb);
                        if child_l_state.coverage() != Coverage::Excluded {
                            node_index = child_l_index;
                            state = child_l_state;
                            continue;
                        }
                    }
                }
                BvhNode::Leaf { shape_index, .. } => {
                    let shape = &self.shapes[shape_index];
                    if let Some(byproduct) = self.query.shape_match(state, shape) {
                        return Some(UnorderedItem { shape, byproduct });
                    }
                }
            }
            (node_index, state) = self.stack.pop()?;
        }
    }
}

enum IterNode<Shape, Byproduct, State> {
    Shape(Shape, Byproduct),
    BvhNode(usize, State),
}

struct DistNodePair<T: PartialOrd, Shape, Byproduct, State> {
    distance: T,
    node: IterNode<Shape, Byproduct, State>,
}

impl<T: PartialOrd, Shape, Byproduct, State> PartialEq
    for DistNodePair<T, Shape, Byproduct, State>
{
    fn eq(&self, other: &Self) -> bool {
        self.cmp(other) == Ordering::Equal
    }
}

impl<T: PartialOrd, Shape, Byproduct, State> PartialOrd
    for DistNodePair<T, Shape, Byproduct, State>
{
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl<T: PartialOrd, Shape, Byproduct, State> Eq for DistNodePair<T, Shape, Byproduct, State> {}

impl<T: PartialOrd, Shape, Byproduct, State> Ord for DistNodePair<T, Shape, Byproduct, State> {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        // Reversed comparison for a min heap
        other.distance.partial_cmp(&self.distance).unwrap()
    }
}

/// Iterator to traverse a [`Bvh`] in ascending order by distance.
pub struct BvhOrderedIterator<'bvh, 'query, 'shape, T, const D: usize, Query, Shape>
where
    T: BHValue,
    Query: OrderedQuery<'shape, T, D, Shape>,
    Shape: Bounded<T, D>,
{
    bvh: &'bvh Bvh<T, D>,
    query: &'query Query,
    shapes: &'shape [Shape],
    heap: BinaryHeap<DistNodePair<T, &'shape Shape, Query::Byproduct, Query::State>>,
}

impl<'bvh, 'query, 'shape, T, const D: usize, Query, Shape>
    BvhOrderedIterator<'bvh, 'query, 'shape, T, D, Query, Shape>
where
    T: BHValue,
    Query: OrderedQuery<'shape, T, D, Shape>,
    Shape: Bounded<T, D>,
{
    /// Creates a new [`BvhOrderedIterator`].
    pub fn new(bvh: &'bvh Bvh<T, D>, query: &'query Query, shapes: &'shape [Shape]) -> Self {
        let mut heap = BinaryHeap::new();
        match bvh.nodes.first() {
            None => (), // Empty BVH = empty heap
            Some(BvhNode::Leaf { shape_index, .. }) => {
                // The BVH contains only one shape.
                // We must determine state from its AABB before testing the shape.
                let (dist, state) =
                    query.aabb_distance(Query::State::new_pending(), &shapes[*shape_index].aabb());
                if state.coverage() != Coverage::Excluded {
                    heap.push(DistNodePair {
                        distance: *dist.start(),
                        node: IterNode::BvhNode(0, state),
                    })
                }
            }
            Some(_) => heap.push(DistNodePair {
                // Initial node's distance doesn't matter
                distance: T::zero(),
                node: IterNode::BvhNode(0, Query::State::new_pending()),
            }),
        }

        BvhOrderedIterator {
            bvh,
            query,
            shapes,
            heap,
        }
    }

    #[inline(always)]
    fn unpack_node(
        &mut self,
        mut node_index: usize,
        mut state: Query::State,
    ) -> Option<OrderedItem<T, &'shape Shape, Query::Byproduct>> {
        let mut heap_min_dist = self.heap.peek().map_or(T::infinity(), |item| item.distance);
        loop {
            debug_assert_ne!(state.coverage(), Coverage::Excluded);
            match self.bvh.nodes[node_index] {
                BvhNode::Node {
                    child_l_index,
                    ref child_l_aabb,
                    child_r_index,
                    ref child_r_aabb,
                    ..
                } => {
                    let mut children = BvhNode::sort_children(
                        self.query,
                        state,
                        child_l_index,
                        child_l_aabb,
                        child_r_index,
                        child_r_aabb,
                    );

                    if children.len() == 2 {
                        // Push second child to heap since it's further away
                        let child = children.pop().unwrap();
                        heap_min_dist = fast_min(heap_min_dist, child.1);
                        self.heap.push(DistNodePair {
                            distance: child.1,
                            node: IterNode::BvhNode(child.0, child.2),
                        });
                    }

                    if let Some(child) = children.pop() {
                        if child.1 <= heap_min_dist {
                            // Keep unpacking in loop when possible to avoid slower push & pop
                            node_index = child.0;
                            state = child.2;
                            continue;
                        } else {
                            self.heap.push(DistNodePair {
                                distance: child.1,
                                node: IterNode::BvhNode(child.0, child.2),
                            });
                        }
                    }
                    // No children with distance <= heap_min_dist
                    return None;
                }
                BvhNode::Leaf { shape_index, .. } => {
                    let shape = &self.shapes[shape_index];
                    if let Some((distance, byproduct)) = self.query.shape_distance(state, shape) {
                        if distance <= heap_min_dist {
                            return Some(OrderedItem {
                                distance: self.query.external_distance(distance),
                                shape,
                                byproduct,
                            });
                        } else {
                            self.heap.push(DistNodePair {
                                distance,
                                node: IterNode::Shape(shape, byproduct),
                            });
                        }
                    }
                    return None;
                }
            }
        }
    }
}

impl<'shape, T, const D: usize, Query, Shape> Iterator
    for BvhOrderedIterator<'_, '_, 'shape, T, D, Query, Shape>
where
    T: BHValue,
    Query: OrderedQuery<'shape, T, D, Shape>,
    Shape: Bounded<T, D>,
{
    type Item = OrderedItem<T, &'shape Shape, Query::Byproduct>;

    #[cfg_attr(all(test, feature = "bench"), inline(always))]
    fn next(&mut self) -> Option<Self::Item> {
        while let Some(DistNodePair { distance, node }) = self.heap.pop() {
            match node {
                IterNode::Shape(shape, byproduct) => {
                    return Some(OrderedItem {
                        distance: self.query.external_distance(distance),
                        shape,
                        byproduct,
                    });
                }
                IterNode::BvhNode(node_index, state) => {
                    let item = self.unpack_node(node_index, state);
                    if item.is_some() {
                        return item;
                    }
                }
            }
        }
        None
    }
}

#[cfg(all(feature = "bench", test))]
mod bench {
    use crate::{
        bench_triangle_bh_suite,
        testbase::{
            ordered_iter_intersect, ordered_iter_take_intersect, ordered_iter_take_nearest,
            unordered_iter_intersect, TBvh3,
        },
    };

    bench_triangle_bh_suite!(fn unordered_iter_intersect..bvh, TBvh3, unordered_iter_intersect);
    bench_triangle_bh_suite!(fn ordered_iter_intersect..bvh, TBvh3, ordered_iter_intersect);
    bench_triangle_bh_suite!(fn ordered_iter_1_intersect..bvh, TBvh3, ordered_iter_take_intersect::<1>);

    bench_triangle_bh_suite!(fn ordered_iter_1_nearest..bvh, TBvh3, ordered_iter_take_nearest::<1>);
    bench_triangle_bh_suite!(fn ordered_iter_10_nearest..bvh, TBvh3, ordered_iter_take_nearest::<10>);
}
