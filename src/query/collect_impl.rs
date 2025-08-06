use crate::{
    bounding_hierarchy::BHValue,
    query::{OrderedCollect, OrderedItem, OrderedQuery, UnorderedCollect, UnorderedItem},
};

impl<Shape, Byproduct> UnorderedCollect<Shape, Byproduct>
    for Option<UnorderedItem<Shape, Byproduct>>
{
    #[inline(always)]
    fn new() -> Self {
        None
    }

    #[inline(always)]
    fn ingress(&mut self, item: UnorderedItem<Shape, Byproduct>) -> bool {
        *self = Some(item);
        true
    }
}

impl<T: BHValue, Shape, Byproduct> OrderedCollect<T, Shape, Byproduct>
    for Option<OrderedItem<T, Shape, Byproduct>>
{
    #[inline(always)]
    fn new() -> Self {
        None
    }

    #[inline(always)]
    fn is_distance_excluded(&self, distance: T) -> bool {
        matches!(self, Some(item) if item.distance <= distance)
    }

    #[inline(always)]
    fn ingress(&mut self, item: OrderedItem<T, Shape, Byproduct>) {
        *self = Some(item);
    }

    #[inline(always)]
    fn egress<'s, const D: usize, S>(&mut self, query: &impl OrderedQuery<'s, T, D, S>) {
        if let Some(OrderedItem {
            ref mut distance, ..
        }) = self
        {
            *distance = query.external_distance(*distance)
        }
    }
}

impl<Shape, Byproduct> UnorderedCollect<Shape, Byproduct> for Vec<UnorderedItem<Shape, Byproduct>> {
    #[inline(always)]
    fn new() -> Self {
        Vec::new()
    }

    #[inline(always)]
    fn ingress(&mut self, item: UnorderedItem<Shape, Byproduct>) -> bool {
        self.push(item);
        false
    }
}

impl<T: BHValue, Shape, Byproduct> OrderedCollect<T, Shape, Byproduct>
    for Vec<OrderedItem<T, Shape, Byproduct>>
{
    #[inline(always)]
    fn new() -> Self {
        Vec::new()
    }

    #[inline(always)]
    fn is_distance_excluded(&self, _distance: T) -> bool {
        false
    }

    #[inline(always)]
    fn ingress(&mut self, item: OrderedItem<T, Shape, Byproduct>) {
        self.push(item);
    }

    #[inline(always)]
    fn egress<'s, const D: usize, S>(&mut self, query: &impl OrderedQuery<'s, T, D, S>) {
        self.sort_unstable_by(|a, b| {
            a.distance
                .partial_cmp(&b.distance)
                .expect("Distances must be comparable.")
        });
        for item in self.iter_mut() {
            item.distance = query.external_distance(item.distance);
        }
    }
}

impl<Shape, Byproduct, const N: usize> UnorderedCollect<Shape, Byproduct>
    for heapless::Vec<UnorderedItem<Shape, Byproduct>, N>
{
    #[inline(always)]
    fn new() -> Self {
        heapless::Vec::new()
    }

    #[inline(always)]
    fn ingress(&mut self, item: UnorderedItem<Shape, Byproduct>) -> bool {
        self.push(item).is_err()
    }
}

impl<T: BHValue, Shape, Byproduct, const N: usize> OrderedCollect<T, Shape, Byproduct>
    for heapless::Vec<OrderedItem<T, Shape, Byproduct>, N>
{
    #[inline(always)]
    fn new() -> Self {
        heapless::Vec::new()
    }

    #[inline(always)]
    fn is_distance_excluded(&self, distance: T) -> bool {
        self.len() == N && self.last().map_or(true, |item| item.distance <= distance)
    }

    #[inline(always)]
    fn ingress(&mut self, item: OrderedItem<T, Shape, Byproduct>) {
        if self.len() < N {
            // Returns Err when full, already checked
            let _ = self.push(item);
            if self.len() == N {
                // Lazy sort since it's full
                self.sort_unstable_by(|a, b| {
                    a.distance
                        .partial_cmp(&b.distance)
                        .expect("Distances must be comparable.")
                });
            }
            return;
        }

        // is_distance_excluded() is always checked prior
        self.pop();

        // Find insertion sort index
        let index = self
            .iter()
            .enumerate()
            .rev()
            .find_map(|(index, iter_item)| {
                if iter_item.distance <= item.distance {
                    Some(index + 1)
                } else {
                    None
                }
            })
            .unwrap_or(0);

        // Returns Err when full, but it's already popped
        let _ = self.insert(index, item);
    }

    #[inline(always)]
    fn egress<'s, const D: usize, S>(&mut self, query: &impl OrderedQuery<'s, T, D, S>) {
        if self.len() < N {
            // Lazy sort since ingress() hasn't yet
            self.sort_unstable_by(|a, b| {
                a.distance
                    .partial_cmp(&b.distance)
                    .expect("Distances must be comparable.")
            });
        }
        for item in self.iter_mut() {
            item.distance = query.external_distance(item.distance);
        }
    }
}
