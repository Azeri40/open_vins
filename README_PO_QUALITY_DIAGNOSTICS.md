# Pose-only feature-quality diagnostic

This bundle adds logging only. It does not alter the estimator mathematics,
thresholds, measurement noise, feature lifecycle, compression, or EKF update.

Each successfully built feature emits one `[PO-QUALITY]` record with:

- OpenVINS feature ID;
- observation and target counts;
- selected base indices, timestamps, and camera IDs;
- base translation, parallax denominator, and recovered depth;
- residual RMS;
- chi-square, DOF, chi-square/DOF, threshold, and final gate limit;
- decision: accepted, chi-square rejected, numerical rejected, or build rejected.

Run the estimator with `VERBOSITY=ALL`; otherwise these records are suppressed.
Use `tools/analyze_po_quality_log.py` to create a CSV and summary.
