# Conventional MSCKF rejection diagnostics

This bundle was generated against the exact source archive supplied on
2026-08-05.

## Purpose

Instrument the conventional `UpdaterMSCKF` path without changing its estimator
policy. The diagnostic records separate:

- `too_short`
- `triangulation_fail`
- `refinement_fail`
- `chi2_reject`
- `accepted`

The feature initializer exposes the reason associated with its existing return
conditions. No threshold, triangulation equation, refinement equation,
null-space projection, covariance, chi-square threshold, compression, or EKF
update is changed.

## Log records

`[MSCKF-QUALITY]` contains one terminal record for each supplied feature.

`[MSCKF-DIAG]` contains one summary for each nonempty updater invocation and an
accounting invariant:

```text
input = too_short + triangulation_fail + refinement_fail + chi2_reject + accepted
```

An observation signature is included as a deterministic hash of sorted
`(camera_id, timestamp)` observations. This is more precise than feature ID
alone, but direct PO/baseline matching still requires the PO logger to emit the
same signature.

## Important limitation

The upstream updater calls Gauss-Newton refinement even when linear
triangulation reports failure. This bundle deliberately preserves that call
order. The terminal decision is classified as `triangulation_fail` whenever
linear triangulation failed, even if the later refinement call returned a
value.
