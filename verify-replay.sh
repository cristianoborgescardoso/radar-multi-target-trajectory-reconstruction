#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")"

fail() {
  echo "REPLAY VERIFICATION FAILED: $1" >&2
  exit 1
}

command -v mvn >/dev/null 2>&1 || fail "Maven is required"
[[ -f examples/plots.json ]] || fail "examples/plots.json is missing"

echo "Building the project and running the existing tests..."
mvn clean verify || fail "project build or tests failed"

echo "Checking replay and radar simulator behavior..."
mvn -Dtest=ReplayVerificationTest test || fail "replay and simulator verification failed or is not implemented"

echo "REPLAY VERIFICATION PASSED"
