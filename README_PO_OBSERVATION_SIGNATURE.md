# PO observation-signature diagnostics

This diagnostic-only patch adds the same deterministic observation signature
used by the conventional MSCKF logger to the pose-only feature records.

The signature hashes the sorted `(camera_id, timestamp)` observation sequence
with the same 64-bit FNV constants. Cross-method matching uses the composite
key `(feature_id, observation_signature)` because a timestamp-only signature
is not globally unique across features.

The patch adds these fields to each PO terminal decision:

- update ID and update timestamp
- feature ID
- observation count and camera count
- first and last observation timestamp
- 64-bit observation signature
- terminal decision and existing geometry/gating fields

It does not modify residuals, Jacobians, gating, numerical thresholds,
measurement compression, or the EKF update.

## Analysis

After producing PO CSVs, run:

```bash
python3 tools/compare_msckf_po_feature_decisions.py \
  <msckf_feature_decisions.csv> \
  <po_quality_features.csv> \
  <output_directory>
```

The report prints exact-match coverage and a conventional-decision ×
pose-only-decision cross-table. Low exact-match coverage means the updater
lifecycles produced different track populations; in that case, do not make
one-to-one causal claims.
