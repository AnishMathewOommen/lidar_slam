# Why store tracking refuses matches (diagnostic, 2026-12-02)

One line per tracking match tried after the anchor, from a diagnostic copy of
`lidarslam/relocalization.py` whose `StartupRelocalization._match` appends to `$TRACK_DIAG`:
`k` (submaps so far), `outcome` (`accepted`; `gated`, registered but more than 0.20 m or 2° from
the predicted pose; `unregistered`, the registration itself failed), and for registered matches
the offset (m) and yaw difference (degrees) from the prediction. Runs: the five hold-out bags of
`holdout_track_run.sh` with `--relocalize-anywhere --detect-changes --track-store`; the product
code is unchanged and the accepted counts equal `holdout_track.json`'s less the anchor.
