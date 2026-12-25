#!/bin/bash
# Add everything in OUT to the apt repository under REPO_DIR.
#
# reprepro signs the release with the key selected by SignWith in
# conf/distributions. GitHub Actions imports QUADRF_GPG_PRIVATE_KEY;
# a local maintainer build falls back to gen-key.sh in packaging/repo/.gnupg.
#
# Environment variables:
#   OUT             Directory containing .deb files (default: packaging/out)
#   SUITE           Debian codename (default: trixie)
#   CHANNEL         APT channel / Suite field: stable or beta (default: stable)
#   REPO_DIR        reprepro base directory (default: packaging/repo)
#   ALLOW_EMPTY     Set to 1 to export a validly signed empty repo when OUT has no .debs
#   CHECK_CHANGELOG Set to 0 when republishing .debs from an earlier GitHub Release
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
top="${here}/../.."
OUT="${OUT:-${here}/../out}"
SUITE="${SUITE:-trixie}"
CHANNEL="${CHANNEL:-stable}"
REPO_DIR="${REPO_DIR:-${here}}"
ALLOW_EMPTY="${ALLOW_EMPTY:-0}"
CHECK_CHANGELOG="${CHECK_CHANGELOG:-1}"
export GNUPGHOME="${GNUPGHOME:-${here}/.gnupg}"

case "${CHANNEL}" in
    stable|beta) ;;
    *)
        echo "unsupported CHANNEL '${CHANNEL}' (expected stable or beta)" >&2
        exit 1
        ;;
esac

command -v reprepro >/dev/null || { echo "reprepro is not installed" >&2; exit 1; }

if [ -n "${QUADRF_GPG_PRIVATE_KEY:-}" ]; then
    "${here}/import-key.sh"
else
    "${here}/gen-key.sh"
fi
"${here}/export-key.sh"

# Ensure reprepro configuration exists in REPO_DIR with the right Suite field.
mkdir -p "${REPO_DIR}/conf"
if [ "${REPO_DIR}" != "${here}" ] || [ "${CHANNEL}" != "stable" ]; then
    desc="QuadRF appliance packages"
    [ "${CHANNEL}" = "beta" ] && desc="QuadRF beta appliance packages"
    cat > "${REPO_DIR}/conf/distributions" <<EOF
Origin: QuadRF
Label: QuadRF
Codename: ${SUITE}
Suite: ${CHANNEL}
Architectures: arm64
Components: main
Description: ${desc}
SignWith: default
EOF
    cp -f "${here}/conf/options" "${REPO_DIR}/conf/options"
fi
if [ "${REPO_DIR}" != "${here}" ]; then
    cp -f "${here}/quadrf.gpg" "${REPO_DIR}/quadrf.gpg"
fi

shopt -s nullglob
debs=()
if [ -d "${OUT}" ]; then
    for deb in "${OUT}"/*.deb; do
        case "${deb}" in
            *-dbgsym_*.deb) continue ;;
            *) debs+=("${deb}") ;;
        esac
    done
fi
if [ ${#debs[@]} -eq 0 ]; then
    if [ "${ALLOW_EMPTY}" = "1" ]; then
        reprepro -b "${REPO_DIR}" export "${SUITE}"
        echo "exported empty signed ${CHANNEL} repo in ${REPO_DIR}"
        exit 0
    fi
    echo "no packages in ${OUT}; run make first" >&2
    exit 1
fi

# quadrf and its siblings (quadrf-common, quadrf-soapy, ...) build from one
# debian/changelog and the metapackages pin exact versions of each other
# (quadrf-soapy (= ...), etc). Publishing only some of them at a newer
# version strands the metapackage on a version this run is about to drop
# from the pool, which is exactly what apt cannot resolve. Refuse a partial
# set instead of publishing one.
if [ "${CHECK_CHANGELOG}" = "1" ]; then
    quadrf_version="$(dpkg-parsechangelog -l"${top}/debian/changelog" -SVersion)"
    mapfile -t quadrf_pkgs < <(awk '/^Package: /{print $2}' "${top}/debian/control")
    present=()
    missing=()
    for pkg in "${quadrf_pkgs[@]}"; do
        if compgen -G "${OUT}/${pkg}_${quadrf_version}_*.deb" >/dev/null; then
            present+=("${pkg}")
        else
            missing+=("${pkg}")
        fi
    done
    if [ ${#present[@]} -gt 0 ] && [ ${#missing[@]} -gt 0 ]; then
        echo "refusing to publish a partial quadrf ${quadrf_version} build:" >&2
        printf '  present: %s\n' "${present[*]}" >&2
        printf '  missing (not at %s): %s\n' "${quadrf_version}" "${missing[*]}" >&2
        echo "run 'make -C packaging quadrf' for a full rebuild before publishing" >&2
        exit 1
    fi
fi

for deb in "${debs[@]}"; do
    name="$(dpkg-deb -f "${deb}" Package)"
    # Local rebuilds keep the same version; drop the old copy first.
    reprepro -b "${REPO_DIR}" remove "${SUITE}" "${name}" >/dev/null 2>&1 || true
    reprepro -b "${REPO_DIR}" includedeb "${SUITE}" "${deb}"
done

reprepro -b "${REPO_DIR}" list "${SUITE}"
