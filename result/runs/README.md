# Archived run results

`result/latest_result.json` is overwritten on every mission. To compare runs,
copy it here after each run completes, using this filename convention:

```
{mode}_N{n}_rep{r}.json
```

- `mode`  — `collab` (this two-AMR workspace) or `single` (archived from the
  `Capstone__workspace_one_amr` folder)
- `N`     — number of orders in the queue for that run
- `rep`   — repetition index (run the same cell a few times for variance)

Example:

```bash
cp result/latest_result.json result/runs/collab_N2_rep1.json
```

Then build the comparison table:

```bash
python3 amr_navigation/scripts/aggregate_results.py
# -> result/comparison.csv  (chart total_processing_time_sec vs N per mode)
```

The single-AMR runs from the other workspace can be dropped in here too, as long
as their result JSON uses the same schema (same `status`, `total_processing_time_sec`,
`amr1.*` keys).
