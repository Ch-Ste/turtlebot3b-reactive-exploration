# Map entropy: what is measured, and its limits

The map is an occupancy grid. Each cell has a probability `p` of being occupied,
and its uncertainty is the binary Shannon entropy

    H(p) = -(p log2 p + (1 - p) log2 (1 - p))        [bits]

Summed over the cells, this gives a scalar for how uncertain the map is (the
cell-wise form of the map entropy used for exploration by Stachniss, Grisetti
and Burgard). The mean per cell makes maps of different size comparable. Lower is better.

## Two methods in `tools/map_entropy.py`

| | Default | `--legacy` |
|---|---|---|
| Probability | `p = (255 - pixel) / 255`, pixel 205 -> `p = 0.5` | `p = pixel / 255`, pixels 251-254 -> `p = 0.5` |
| Cells counted | all | pixels < 254 only (free cells dropped) |
| Used for | new measurements | numbers in the two lab reports |

## Why there are two

I wrote the legacy version during the labs, and I only looked closely at it afterwards.

- `map_saver` writes trinary maps with three pixel values: 0 (occupied), 254 (free),
  205 (unknown). My "unknown" mask (251-254) was found by trial and error and never
  matches 205.
- With `p = pixel / 255`, an unknown cell therefore gets `p = 0.804`, which is
  0.714 bits instead of 1 bit.
- The mask `pixel < 254` then drops the free cells.

So the legacy score is mostly "number of unknown cells x 0.714". That is why the mean
per-cell values in the reports sit around 0.69. The comparisons between runs are
still a fair relative measure of how much unknown area is left, but the absolute
bit counts should not be compared with other work.

## A limit that both methods share

A trinary PGM has only three levels, so a saved map cannot carry graded
uncertainty. Known cells are almost 0 bits and unknown cells are 1 bit, which
means the metric ends up counting unknown cells. For a real per-cell estimate,
compute the entropy on the `/map` topic (`nav_msgs/OccupancyGrid`, values 0-100)
while the SLAM node is running, or from the log-odds grid inside the SLAM
back end. This is the next step I would take.

## Reference

C. Stachniss, G. Grisetti, W. Burgard, "Information Gain-based Exploration Using
Rao-Blackwellized Particle Filters", RSS 2005. doi:10.15607/RSS.2005.I.009
