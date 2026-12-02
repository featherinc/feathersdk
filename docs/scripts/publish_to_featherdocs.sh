#!/usr/bin/env bash
# Build Sphinx docs via `make build` and sync them into a local featherdocs_v1 clone.
#
# Behaviour:
#   - Always rsyncs the new build to the repo root (the "latest" copy).
#   - Always overwrites ${VERSION}/ (from pyproject.toml). Older version
#     folders are left untouched.
#   - `make build` runs sphinx-build with -W (warnings = errors); a separate
#     verify_build.py pass certifies the output structurally before any sync.
#
# Usage (from the featheros repo root):
#   ./feathersdk/docs/scripts/publish_to_featherdocs.sh            # build + sync only
#   ./feathersdk/docs/scripts/publish_to_featherdocs.sh --push     # also commit + push
#   ./feathersdk/docs/scripts/publish_to_featherdocs.sh --push -m "fix version dropdown"
#   FEATHERDOCS=/path/to/featherdocs_v1 ./feathersdk/docs/scripts/publish_to_featherdocs.sh
#
# Environment:
#   FEATHERDOCS          Path to featherdocs_v1 repo (default: ../featherdocs_v1)
#   FEATHER_DOCS_BASEURL Origin used by versions-dropdown links
#                        (default: https://docs.feather.dev)

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DOCS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
FEATHERSDK="$(cd "${DOCS_DIR}/.." && pwd)"
FEATHEROS="$(cd "${FEATHERSDK}/.." && pwd)"
FEATHERDOCS="${FEATHERDOCS:-${FEATHEROS}/../featherdocs_v1}"
FEATHER_DOCS_BASEURL="${FEATHER_DOCS_BASEURL:-https://docs.feather.dev}"
FEATHER_DOCS_BASEURL="${FEATHER_DOCS_BASEURL%/}"

PUSH=0
COMMIT_MSG_EXTRA=""

usage() {
  echo "Usage: ${0##*/} [--push] [-m MESSAGE]"
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --push) PUSH=1; shift ;;
    -m)
      if [[ $# -lt 2 || "$2" == -* ]]; then
        echo "error: -m requires a message" >&2
        usage >&2
        exit 2
      fi
      COMMIT_MSG_EXTRA="$2"
      shift 2
      ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

if [[ -n "${COMMIT_MSG_EXTRA}" && "${PUSH}" != 1 ]]; then
  echo "error: -m requires --push" >&2
  exit 2
fi

if [[ ! -f "${FEATHERSDK}/pyproject.toml" ]]; then
  echo "error: expected feathersdk package at ${FEATHERSDK}" >&2
  exit 1
fi
if [[ ! -d "${DOCS_DIR}/source" ]]; then
  echo "error: expected Sphinx source at ${DOCS_DIR}/source" >&2
  exit 1
fi
if [[ ! -d "${FEATHERDOCS}" ]]; then
  echo "error: FEATHERDOCS not found: ${FEATHERDOCS}" >&2
  echo "Set FEATHERDOCS to a local clone of featherdocs_v1." >&2
  exit 1
fi

if ! command -v sphinx-build &>/dev/null; then
  echo "error: sphinx-build not found. pip install -r ${DOCS_DIR}/requirements.txt" >&2
  exit 1
fi

BUILD="${DOCS_DIR}/_build/html"
echo "==> Building HTML (FEATHER_DOCS_BASEURL=${FEATHER_DOCS_BASEURL})"
export FEATHER_DOCS_BASEURL
make -C "${DOCS_DIR}" build

echo "==> Verifying build output"
python3 "${SCRIPT_DIR}/verify_build.py" "${BUILD}"

VERSION="$(python3 -c "import tomllib; print(tomllib.load(open('${FEATHERSDK}/pyproject.toml', 'rb'))['project']['version'])")"
TARGET="${FEATHERDOCS}"

echo "==> Syncing latest build -> ${TARGET}/ (root)"
(
  cd "${TARGET}"
  shopt -s nullglob
  excludes=(
    --exclude='.git/'
    --exclude='README.md'
    --exclude='.gitignore'
    --exclude='CNAME'
  )
  for d in [0-9]*.[0-9]*.[0-9]*; do
    [[ -d "$d" ]] || continue
    excludes+=(--exclude="$d/")
  done
  rsync -a --delete "${excludes[@]}" "${BUILD}/" ./
  rm -rf .doctrees .buildinfo.bak 2>/dev/null || true
  touch .nojekyll
)

echo "==> Syncing ${VERSION} -> ${TARGET}/${VERSION}/"
rsync -a --delete --exclude='.git' "${BUILD}/" "${TARGET}/${VERSION}/"
rm -rf "${TARGET}/${VERSION}/.doctrees" 2>/dev/null || true
touch "${TARGET}/${VERSION}/.nojekyll"

python3 "${SCRIPT_DIR}/generate_versions_html.py" "${VERSION}" "${TARGET}"
echo "==> Done syncing files."

if [[ "${PUSH}" != 1 ]]; then
  echo "Skipping git (pass --push to commit and push)."
  exit 0
fi
if [[ ! -d "${FEATHERDOCS}/.git" ]]; then
  echo "error: ${FEATHERDOCS} is not a git repository." >&2
  exit 1
fi

(
  cd "${FEATHERDOCS}"
  git add -A
  if git diff --staged --quiet; then
    echo "No changes to commit in featherdocs_v1."
    exit 0
  fi
  commit_msg="docs: publish SDK ${VERSION}"
  if [[ -n "${COMMIT_MSG_EXTRA}" ]]; then
    commit_msg="${commit_msg}: ${COMMIT_MSG_EXTRA}"
  fi
  git commit -m "${commit_msg}"
  git push origin HEAD
  echo "==> Pushed featherdocs_v1."
)
