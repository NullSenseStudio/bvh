use crate::query::NodeState;

/// Indicates to traversal functions whether a node is relevant to the query.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Coverage {
    /// All descendants can't match the query. Child nodes will not be traversed.
    Excluded,
    /// The query cannot determine whether all descendants are included or not.
    Pending,
    /// All descendants match the query. Unordered queries will skip AABB tests on descendants.
    Included,
}

impl NodeState for Coverage {
    #[inline(always)]
    fn new_pending() -> Self {
        Coverage::Pending
    }

    #[inline(always)]
    fn coverage(&self) -> Coverage {
        *self
    }
}

/// A shape match produced by an [`UnorderedQuery`].
///
/// [`UnorderedQuery`]: ../trait.UnorderedQuery.html
pub struct UnorderedItem<Shape, Byproduct> {
    /// A shape that matched the query.
    pub shape: Shape,
    /// Any additional information produced by the query.
    pub byproduct: Byproduct,
}

/// A shape match produced by an [`OrderedQuery`].
///
/// [`OrderedQuery`]: ../trait.OrderedQuery.html
pub struct OrderedItem<T, Shape, Byproduct> {
    /// The distance to the shape produced by the query.
    pub distance: T,
    /// A shape that matched the query.
    pub shape: Shape,
    /// Any additional information produced by the query.
    pub byproduct: Byproduct,
}
