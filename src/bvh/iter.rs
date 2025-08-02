use crate::aabb::{Bounded, IntersectsAabb};
use crate::bounding_hierarchy::BHValue;
use crate::bvh::{Bvh, BvhNode};
use crate::query::{Coverage, NodeState, UnorderedItem, UnorderedQuery};

/// Iterator to traverse a [`Bvh`] without memory allocations
pub struct BvhTraverseIterator<
    'bvh,
    'shape,
    T: BHValue,
    const D: usize,
    Query: IntersectsAabb<T, D>,
    Shape: Bounded<T, D>,
> {
    /// Reference to the [`Bvh`] to traverse
    bvh: &'bvh Bvh<T, D>,
    /// Reference to the input query
    query: &'bvh Query,
    /// Reference to the input shapes array
    shapes: &'shape [Shape],
    /// Traversal stack. 4 billion items seems enough?
    stack: [usize; 32],
    /// Position of the iterator in bvh.nodes
    node_index: usize,
    /// Size of the traversal stack
    stack_size: usize,
    /// Whether or not we have a valid node (or leaf)
    has_node: bool,
}

impl<
        'bvh,
        'shape,
        T: BHValue,
        const D: usize,
        Query: IntersectsAabb<T, D>,
        Shape: Bounded<T, D>,
    > BvhTraverseIterator<'bvh, 'shape, T, D, Query, Shape>
{
    /// Creates a new [`BvhTraverseIterator`]
    pub fn new(bvh: &'bvh Bvh<T, D>, query: &'bvh Query, shapes: &'shape [Shape]) -> Self {
        BvhTraverseIterator {
            bvh,
            query,
            shapes,
            stack: [0; 32],
            node_index: 0,
            stack_size: 0,
            has_node: iter_initially_has_node(bvh, query, shapes),
        }
    }

    /// Test if stack is empty.
    fn is_stack_empty(&self) -> bool {
        self.stack_size == 0
    }

    /// Push node onto stack.
    ///
    /// # Panics
    ///
    /// Panics if `stack[stack_size]` is out of bounds.
    fn stack_push(&mut self, node: usize) {
        self.stack[self.stack_size] = node;
        self.stack_size += 1;
    }

    /// Pop the stack and return the node.
    ///
    /// # Panics
    ///
    /// Panics if `stack_size` underflows.
    fn stack_pop(&mut self) -> usize {
        self.stack_size -= 1;
        self.stack[self.stack_size]
    }

    /// Attempt to move to the left node child of the current node.
    /// If it is a leaf, or the ray does not intersect the node [`Aabb`], `has_node` will become false.
    fn move_left(&mut self) {
        match self.bvh.nodes[self.node_index] {
            BvhNode::Node {
                child_l_index,
                ref child_l_aabb,
                ..
            } => {
                if self.query.intersects_aabb(child_l_aabb) {
                    self.node_index = child_l_index;
                    self.has_node = true;
                } else {
                    self.has_node = false;
                }
            }
            BvhNode::Leaf { .. } => {
                self.has_node = false;
            }
        }
    }

    /// Attempt to move to the right node child of the current node.
    /// If it is a leaf, or the ray does not intersect the node [`Aabb`], `has_node` will become false.
    fn move_right(&mut self) {
        match self.bvh.nodes[self.node_index] {
            BvhNode::Node {
                child_r_index,
                ref child_r_aabb,
                ..
            } => {
                if self.query.intersects_aabb(child_r_aabb) {
                    self.node_index = child_r_index;
                    self.has_node = true;
                } else {
                    self.has_node = false;
                }
            }
            BvhNode::Leaf { .. } => {
                self.has_node = false;
            }
        }
    }
}

impl<'shape, T: BHValue, const D: usize, Query: IntersectsAabb<T, D>, Shape: Bounded<T, D>> Iterator
    for BvhTraverseIterator<'_, 'shape, T, D, Query, Shape>
{
    type Item = &'shape Shape;

    fn next(&mut self) -> Option<&'shape Shape> {
        loop {
            if self.is_stack_empty() && !self.has_node {
                // Completed traversal.
                break;
            }
            if self.has_node {
                // If we have any node, save it and attempt to move to its left child.
                self.stack_push(self.node_index);
                self.move_left();
            } else {
                // Go back up the stack and see if a node or leaf was pushed.
                self.node_index = self.stack_pop();
                match self.bvh.nodes[self.node_index] {
                    BvhNode::Node { .. } => {
                        // If a node was pushed, now attempt to move to its right child.
                        self.move_right();
                    }
                    BvhNode::Leaf { shape_index, .. } => {
                        // We previously pushed a leaf node. This is the "visit" of the in-order traverse.
                        // Next time we call `next()` we try to pop the stack again.
                        self.has_node = false;
                        return Some(&self.shapes[shape_index]);
                    }
                }
            }
        }
        None
    }
}

/// This computation is common to all `Bvh` traversal iterators.
///
/// It is designed to handle two extraordinary cases:
/// 1. Empty BVH. This case requires an empty iterator. This is accomplished by setting `has_node`
///    to `false` to indicate the absence of any nodes.
/// 2. Single-node BVH, in which the root node is a leaf node. This case requires returning the
///    root shape, if and only if its AABB is intersected by the ray. This is accomplished by
///    setting `has_node` based on manually checking intersection.
///
/// Finally, if the root is an interior node, that is the normal case. We set `has_node` to true so
/// the iterator can visit the root node and decide what to do next based on the root node's child
/// AABB's.
pub(crate) fn iter_initially_has_node<
    T: BHValue,
    const D: usize,
    Query: IntersectsAabb<T, D>,
    Shape: Bounded<T, D>,
>(
    bvh: &Bvh<T, D>,
    query: &Query,
    shapes: &[Shape],
) -> bool {
    match bvh.nodes.first() {
        // Only process the root leaf node if the shape's AABB is intersected.
        Some(BvhNode::Leaf { shape_index, .. }) => {
            query.intersects_aabb(&shapes[*shape_index].aabb())
        }
        Some(_) => true,
        None => false,
    }
}

/// Iterator to traverse a [`Bvh`] without memory allocations.
/// This deviates from [`BvhTraverseIterator`] by using a more flexible [`UnorderedQuery`] trait.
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

impl<'bvh, 'query, 'shape, T, const D: usize, Query, Shape> Iterator
    for BvhUnorderedIterator<'bvh, 'query, 'shape, T, D, Query, Shape>
where
    T: BHValue,
    Query: UnorderedQuery<'shape, T, D, Shape>,
    Shape: Bounded<T, D>,
{
    type Item = UnorderedItem<&'shape Shape, Query::Byproduct>;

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

// Copy of part of the BH testing in testbase.
// TODO: Once iterators are part of the BoundingHierarchy trait we can move all this to testbase.
#[cfg(test)]
mod tests {
    use crate::ray::Ray;
    use crate::testbase::{generate_aligned_boxes, TBvh3, TPoint3, TVector3, UnitBox};
    use nalgebra::{OPoint, OVector};
    use std::collections::HashSet;

    /// Creates an empty [`Bvh`].
    pub fn build_empty_bvh() -> ([UnitBox; 0], TBvh3) {
        let mut empty_array = [];
        let bvh = TBvh3::build(&mut empty_array);
        (empty_array, bvh)
    }

    /// Creates a [`Bvh`] for a fixed scene structure.
    pub fn build_some_bvh() -> (Vec<UnitBox>, TBvh3) {
        let mut boxes = generate_aligned_boxes();
        let bvh = TBvh3::build(&mut boxes);
        (boxes, bvh)
    }

    /// Given a ray, a bounding hierarchy, the complete list of shapes in the scene and a list of
    /// expected hits, verifies, whether the ray hits only the expected shapes.
    fn traverse_and_verify_vec(
        ray_origin: TPoint3,
        ray_direction: TVector3,
        all_shapes: &[UnitBox],
        bvh: &TBvh3,
        expected_shapes: &HashSet<i32>,
    ) {
        let ray = Ray::new(ray_origin, ray_direction);
        let hit_shapes = bvh.traverse(&ray, all_shapes);

        assert_eq!(expected_shapes.len(), hit_shapes.len());
        for shape in hit_shapes {
            assert!(expected_shapes.contains(&shape.id));
        }
    }

    fn traverse_and_verify_iterator(
        ray_origin: TPoint3,
        ray_direction: TVector3,
        all_shapes: &[UnitBox],
        bvh: &TBvh3,
        expected_shapes: &HashSet<i32>,
    ) {
        let ray = Ray::new(ray_origin, ray_direction);
        let it = bvh.traverse_iterator(&ray, all_shapes);

        let mut count = 0;
        for shape in it {
            assert!(expected_shapes.contains(&shape.id));
            count += 1;
        }
        assert_eq!(expected_shapes.len(), count);
    }

    fn traverse_and_verify_unordered(
        ray_origin: TPoint3,
        ray_direction: TVector3,
        all_shapes: &[UnitBox],
        bvh: &TBvh3,
        expected_shapes: &HashSet<i32>,
    ) {
        let ray = Ray::new(ray_origin, ray_direction);
        let hit_vec = bvh.unordered_vec(&ray, all_shapes);
        let hit_iter = bvh.unordered_iter(&ray, all_shapes);

        // unordered_vec and unordered_iter matches all_shapes
        // both are ordered the same as each other, but not the same as all_shapes
        assert_eq!(expected_shapes.len(), hit_vec.len());
        let mut count = 0;
        for (zip_item, vec_item) in hit_iter.zip(hit_vec.iter()) {
            assert!(expected_shapes.contains(&zip_item.shape.id));
            assert_eq!(zip_item.shape.id, vec_item.shape.id);
            count += 1;
        }
        assert_eq!(expected_shapes.len(), count);

        // unordered_first matches the same as hit_vec.first()
        let hit_first = bvh.unordered_first(&ray, all_shapes);
        assert_eq!(hit_first.is_some(), hit_vec.first().is_some());
        if hit_first.is_some() {
            assert_eq!(
                hit_first.unwrap().shape.id,
                hit_vec.first().unwrap().shape.id
            );
        }

        // unordered_inline::<_, _, N> matches the same as hit_vec[..N]
        const N: usize = 3;
        let hit_inline = bvh.unordered_inline::<_, _, N>(&ray, all_shapes);
        assert_eq!(hit_inline.len(), hit_vec.len().min(N));
        for (inline_item, vec_item) in hit_inline.iter().zip(hit_vec.iter()) {
            assert_eq!(inline_item.shape.id, vec_item.shape.id);
        }
    }

    fn traverse_and_verify_base(
        ray_origin: TPoint3,
        ray_direction: TVector3,
        all_shapes: &[UnitBox],
        bvh: &TBvh3,
        expected_shapes: &HashSet<i32>,
    ) {
        traverse_and_verify_vec(ray_origin, ray_direction, all_shapes, bvh, expected_shapes);
        traverse_and_verify_iterator(ray_origin, ray_direction, all_shapes, bvh, expected_shapes);
        traverse_and_verify_unordered(ray_origin, ray_direction, all_shapes, bvh, expected_shapes);
    }

    /// Perform some fixed intersection tests on an empty BH structure.
    pub fn traverse_empty_bvh() {
        let (empty_array, bvh) = build_empty_bvh();
        traverse_and_verify_base(
            OPoint::origin(),
            OVector::x(),
            &empty_array,
            &bvh,
            &HashSet::new(),
        );
    }

    /// Perform some fixed intersection tests on BH structures.
    pub fn traverse_some_bvh() {
        let (all_shapes, bvh) = build_some_bvh();

        {
            // Define a ray which traverses the x-axis from afar.
            let origin = TPoint3::new(-1000.0, 0.0, 0.0);
            let direction = TVector3::new(1.0, 0.0, 0.0);
            let mut expected_shapes = HashSet::new();

            // It should hit everything.
            for id in -10..11 {
                expected_shapes.insert(id);
            }
            traverse_and_verify_base(origin, direction, &all_shapes, &bvh, &expected_shapes);
        }

        {
            // Define a ray which traverses the y-axis from afar.
            let origin = TPoint3::new(0.0, -1000.0, 0.0);
            let direction = TVector3::new(0.0, 1.0, 0.0);

            // It should hit only one box.
            let mut expected_shapes = HashSet::new();
            expected_shapes.insert(0);
            traverse_and_verify_base(origin, direction, &all_shapes, &bvh, &expected_shapes);
        }

        {
            // Define a ray which intersects the x-axis diagonally.
            let origin = TPoint3::new(6.0, 0.5, 0.0);
            let direction = TVector3::new(-2.0, -1.0, 0.0);

            // It should hit exactly three boxes.
            let mut expected_shapes = HashSet::new();
            expected_shapes.insert(4);
            expected_shapes.insert(5);
            expected_shapes.insert(6);
            traverse_and_verify_base(origin, direction, &all_shapes, &bvh, &expected_shapes);
        }
    }

    #[test]
    /// Runs some primitive tests for intersections of a ray with a fixed scene given as a Bvh.
    fn test_traverse_bvh() {
        traverse_empty_bvh();
        traverse_some_bvh();
    }
}

#[cfg(all(feature = "bench", test))]
mod bench {
    use crate::{
        bench_triangle_bh_suite,
        testbase::{
            create_ray, load_sponza_scene, traverse_iterator_intersect, unordered_iter_intersect,
            TBvh3,
        },
    };

    #[bench]
    /// Benchmark the traversal of a [`Bvh`] with the Sponza scene with [`Vec`] return.
    fn bench_intersect_128rays_sponza_vec(b: &mut ::test::Bencher) {
        let (mut triangles, bounds) = load_sponza_scene();
        let bvh = TBvh3::build(&mut triangles);

        let mut seed = 0;
        b.iter(|| {
            for _ in 0..128 {
                let ray = create_ray(&mut seed, &bounds);

                // Traverse the `Bvh` recursively.
                let hits = bvh.traverse(&ray, &triangles);

                // Traverse the resulting list of positive `Aabb` tests
                for triangle in &hits {
                    std::hint::black_box(ray.intersects_triangle(
                        &triangle.a,
                        &triangle.b,
                        &triangle.c,
                    ));
                }
            }
        });
    }

    #[bench]
    /// Benchmark the traversal of a `Bvh` with the Sponza scene with [`BvhTraverseIterator`].
    fn bench_intersect_128rays_sponza_iter(b: &mut ::test::Bencher) {
        let (mut triangles, bounds) = load_sponza_scene();
        let bvh = TBvh3::build(&mut triangles);

        let mut seed = 0;
        b.iter(|| {
            for _ in 0..128 {
                let ray = create_ray(&mut seed, &bounds);

                // Traverse the `Bvh` recursively.
                let hits = bvh.traverse_iterator(&ray, &triangles);

                // Traverse the resulting list of positive `Aabb` tests
                for triangle in hits {
                    std::hint::black_box(ray.intersects_triangle(
                        &triangle.a,
                        &triangle.b,
                        &triangle.c,
                    ));
                }
            }
        });
    }

    bench_triangle_bh_suite!(
        fn traverse_iterator_intersect..bvh,
        TBvh3,
        traverse_iterator_intersect
    );

    bench_triangle_bh_suite!(
        fn unordered_iter_intersect..bvh,
        TBvh3,
        unordered_iter_intersect
    );
}
