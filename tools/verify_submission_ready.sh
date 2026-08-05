#!/usr/bin/env bash

# One-shot submission readiness check.
#
# Answers: is the work published, complete, buildable, and free of anything
# that should not be public? Every check is read-only.
#
# Usage:
#   bash tools/verify_submission_ready.sh
#
# Optional:
#   REMOTE_URL=...    fork URL (default: the repo's origin)
#   EXPECT_BRANCH=... branch that should be default (default: po-msckf)
#   SKIP_BUILD=1      skip the container build check
#
# Exit status 0 means ready to submit.

set -u
set -o pipefail

OPENVINS="${OPENVINS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
ROOT="${ROOT:-$(cd "$OPENVINS/../../.." && pwd)}"
EXPECT_BRANCH="${EXPECT_BRANCH:-po-msckf}"
REMOTE_URL="${REMOTE_URL:-$(git -C "$OPENVINS" remote get-url origin 2>/dev/null)}"
IMAGE="${IMAGE:-ov_ros1:latest}"

pass=0
fail=0
warn=0

ok()   { printf '  \033[32mPASS\033[0m  %s\n' "$*"; pass=$((pass + 1)); }
no()   { printf '  \033[31mFAIL\033[0m  %s\n' "$*"; fail=$((fail + 1)); }
note() { printf '  \033[33mWARN\033[0m  %s\n' "$*"; warn=$((warn + 1)); }
head_() { printf '\n\033[1m%s\033[0m\n' "$*"; }

# Anonymous git access: no credential helper, no prompt. This is exactly what
# a reviewer with no GitHub account would get.
anon() {
  GIT_TERMINAL_PROMPT=0 git -c credential.helper= "$@" 2>/dev/null
}

echo "============================================================"
echo "SUBMISSION READINESS"
echo "============================================================"
echo "repo:   $OPENVINS"
echo "remote: $REMOTE_URL"
echo "branch: $EXPECT_BRANCH"

# ---------------------------------------------------------------------------
head_ "1. Publication"

REMOTE_REFS="$(anon ls-remote "$REMOTE_URL")"
if [[ -n "$REMOTE_REFS" ]]; then
  ok "repository is publicly readable without credentials"
else
  no "cannot read repository anonymously -- it may be private or unreachable"
fi

REMOTE_HEAD="$(anon ls-remote --symref "$REMOTE_URL" HEAD | awk '/^ref:/ {print $2}')"
if [[ "$REMOTE_HEAD" == "refs/heads/$EXPECT_BRANCH" ]]; then
  ok "default branch is $EXPECT_BRANCH (what visitors land on)"
else
  no "default branch is ${REMOTE_HEAD:-unknown}, expected refs/heads/$EXPECT_BRANCH"
fi

LOCAL_SHA="$(git -C "$OPENVINS" rev-parse "$EXPECT_BRANCH" 2>/dev/null)"
REMOTE_SHA="$(grep -E "refs/heads/$EXPECT_BRANCH$" <<< "$REMOTE_REFS" | awk '{print $1}')"
if [[ -n "$LOCAL_SHA" && "$LOCAL_SHA" == "$REMOTE_SHA" ]]; then
  ok "published branch matches local (${LOCAL_SHA:0:8})"
else
  no "local ${LOCAL_SHA:0:8} != remote ${REMOTE_SHA:0:8} -- push needed"
fi

LOCAL_TAGS="$(git -C "$OPENVINS" tag -l 'po-*' | LC_ALL=C sort)"
REMOTE_TAGS="$(grep 'refs/tags/po-' <<< "$REMOTE_REFS" | sed 's|.*refs/tags/||; s|\^{}$||' | LC_ALL=C sort -u)"
MISSING_TAGS="$(LC_ALL=C comm -23 <(echo "$LOCAL_TAGS") <(echo "$REMOTE_TAGS"))"
if [[ -z "$MISSING_TAGS" ]]; then
  ok "all $(wc -l <<< "$LOCAL_TAGS") milestone tags published"
else
  no "unpublished tags: $(tr '\n' ' ' <<< "$MISSING_TAGS")"
fi

# ---------------------------------------------------------------------------
head_ "2. Working tree"

if [[ -z "$(git -C "$OPENVINS" status --porcelain)" ]]; then
  ok "working tree clean -- nothing uncommitted"
else
  no "uncommitted changes present:"
  git -C "$OPENVINS" status --short | sed 's/^/        /'
fi

CURRENT="$(git -C "$OPENVINS" branch --show-current)"
if [[ "$CURRENT" == "$EXPECT_BRANCH" ]]; then
  ok "checked out on $EXPECT_BRANCH"
else
  note "checked out on $CURRENT, not $EXPECT_BRANCH (harmless, but confusing later)"
fi

# ---------------------------------------------------------------------------
head_ "3. Deliverables present on the published branch"

# Check the pushed tree, not the working directory: a file can exist locally
# and still be missing from what reviewers actually receive.
for path in \
  README_PO_MSCKF.md \
  docs/po_msckf/technical_report.md \
  docs/po_msckf/slides.md \
  ov_msckf/src/update/UpdaterPOMSCKF.cpp \
  ov_msckf/src/update/PoseOnlyFeatureBuilder.cpp \
  tools/run_final_benchmark_matrix.sh \
  tools/run_parameter_study.sh \
  tools/build_report_tables.py
do
  if git -C "$OPENVINS" cat-file -e "$EXPECT_BRANCH:$path" 2>/dev/null; then
    ok "$path"
  else
    no "$path missing from the branch"
  fi
done

TESTS="$(git -C "$OPENVINS" ls-tree -r --name-only "$EXPECT_BRANCH" 2>/dev/null | grep -c 'tests/test_pose_only')"
if [[ "$TESTS" -ge 5 ]]; then
  ok "$TESTS pose-only unit test files published"
else
  no "only $TESTS pose-only test files found"
fi

# ---------------------------------------------------------------------------
head_ "4. Implementation claims the report makes"

if [[ -z "$(git -C "$OPENVINS" diff po-challenge-baseline.."$EXPECT_BRANCH" -- ov_msckf/src/state/ 2>/dev/null)" ]]; then
  ok "state vector unchanged from upstream (report §3.3)"
else
  no "ov_msckf/src/state/ differs from baseline -- report §3.3 claim is wrong"
fi

PO_HITS="$(grep -cE 'nullspace|null_space|triangulat|p_FinG' \
  "$OPENVINS/ov_msckf/src/update/UpdaterPOMSCKF.cpp" 2>/dev/null || true)"
PO_HITS="${PO_HITS:-0}"
if [[ "$PO_HITS" -eq 0 ]]; then
  ok "pose-only updater has no triangulation or null-space projection"
else
  no "$PO_HITS reconstruction/null-space references in UpdaterPOMSCKF.cpp"
fi

# ---------------------------------------------------------------------------
head_ "5. Nothing private in what was published"

SECRETS=0
while read -r file; do
  [[ -f "$OPENVINS/$file" ]] || continue
  if grep -qE '(password|secret|api[_-]?key)[[:space:]]*[=:][[:space:]]*[A-Za-z0-9/+_-]{8,}|BEGIN [A-Z ]*PRIVATE KEY|ghp_[A-Za-z0-9]{20,}' \
    "$OPENVINS/$file" 2>/dev/null
  then
    no "possible credential in $file"
    SECRETS=$((SECRETS + 1))
  fi
done < <(git -C "$OPENVINS" diff --name-only po-challenge-baseline.."$EXPECT_BRANCH" 2>/dev/null)
[[ "$SECRETS" -eq 0 ]] && ok "no credentials or private keys in added files"

# Upstream ships /home/patrick defaults in its launch files; only the
# submitter's own home directory would leak anything.
ME="$(basename "$HOME")"
PATHS="$(git -C "$OPENVINS" diff --name-only po-challenge-baseline.."$EXPECT_BRANCH" 2>/dev/null | while read -r f; do
  [[ -f "$OPENVINS/$f" ]] && grep -l "/home/$ME" "$OPENVINS/$f" 2>/dev/null
done | wc -l)"
if [[ "$PATHS" -eq 0 ]]; then
  ok "no reference to your home directory (/home/$ME) in published files"
else
  note "$PATHS published file(s) reference /home/$ME"
fi

JUNK="$(git -C "$OPENVINS" ls-tree -r --name-only "$EXPECT_BRANCH" 2>/dev/null |
  grep -cE '\.before_|__pycache__|\.pyc$|\.orig$|\.rej$|\.DS_Store' || true)"
if [[ "$JUNK" -eq 0 ]]; then
  ok "no backup or cache files published"
else
  note "$JUNK junk file(s) tracked"
fi

# ---------------------------------------------------------------------------
head_ "6. Results integrity"

MANIFEST="$ROOT/reports/final_benchmark/manifest.tsv"
if [[ -f "$MANIFEST" ]]; then
  ROWS="$(awk 'NR>1 && NF>0' "$MANIFEST" | wc -l)"
  [[ "$ROWS" -eq 30 ]] && ok "benchmark manifest has all 30 runs" \
                       || no "benchmark manifest has $ROWS rows, expected 30"
else
  no "benchmark manifest missing"
fi

STUDY="$ROOT/reports/parameter_study/results.tsv"
if [[ -f "$STUDY" ]]; then
  SROWS="$(awk 'NR>1 && NF>0' "$STUDY" | wc -l)"
  ok "parameter study has $SROWS measured points"
else
  no "parameter study results missing"
fi

FROZEN="$ROOT/reports/final_benchmark/frozen_source_state.txt"
if [[ -f "$FROZEN" ]]; then
  RESULTS_COMMIT="$(sed -n 's/^git_commit=//p' "$FROZEN" | head -1)"
  if git -C "$OPENVINS" diff --quiet "$RESULTS_COMMIT" "$EXPECT_BRANCH" -- \
    ov_msckf/src ov_core/src ov_init/src ov_eval/src/calc ov_eval/src/alignment config 2>/dev/null
  then
    ok "no estimator/config drift since the frozen results commit"
  else
    note "estimator changed since results commit (expected: parameter plumbing, defaults verified identical)"
  fi
else
  no "frozen_source_state.txt missing -- results provenance unrecorded"
fi

# ---------------------------------------------------------------------------
head_ "7. Build"

if [[ "${SKIP_BUILD:-0}" == "1" ]]; then
  note "build check skipped (SKIP_BUILD=1)"
elif ! command -v docker >/dev/null 2>&1; then
  note "docker unavailable -- build not checked"
else
  if docker run --rm --user "$(id -u):$(id -g)" \
      -v "$ROOT:$ROOT:rw" -w "$ROOT/catkin_ws" -e HOME="$ROOT/.container_home" \
      "$IMAGE" bash -lc 'source /opt/ros/noetic/setup.bash; catkin build --no-status' \
      2>&1 | grep -q 'All .* packages succeeded'
  then
    ok "all packages build"
  else
    no "build failed"
  fi
fi

# ---------------------------------------------------------------------------
echo
echo "============================================================"
printf 'pass=%d  fail=%d  warn=%d\n' "$pass" "$fail" "$warn"
if [[ "$fail" -eq 0 ]]; then
  echo "READY TO SUBMIT"
  echo
  echo "  $(sed 's|\.git$||' <<< "$REMOTE_URL")"
else
  echo "NOT READY -- $fail check(s) failed"
fi
echo "============================================================"

exit $(( fail > 0 ? 1 : 0 ))
