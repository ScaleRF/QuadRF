# Building QuadRF packages

Releases are built and published by GitHub Actions (`.github/workflows/release.yml`).
Tags matching `v*` build the arm64 Debian trixie packages, sign the apt
repository with the packaging GPG key, attach `.deb` files to the GitHub
Release, write release notes on that GitHub Release, and deploy the signed apt
tree to GitHub Pages at <https://scalerf.github.io/QuadRF/>.

Two APT channels are published from that Pages site (signed with the same
`quadrf.gpg` key):

- **Stable** (default): `https://scalerf.github.io/QuadRF` (`Suite: stable`)
- **Beta** (opt-in): `https://scalerf.github.io/QuadRF/beta` (`Suite: beta`)

Publishing one channel preserves the other channel automatically from its latest
GitHub Release. If no beta pre-release is newer than Stable, an empty signed
`/beta` repository is exported so beta clients never see a 404.

Pull requests and pushes to `main` run `.github/workflows/ci.yml`, which builds
the QuadRF packages in the same trixie arm64 container without publishing.

## GitHub Actions

### Publishing a stable release

Ensure `debian/changelog` matches the tag version (e.g. `1.0.52`), then tag
`main`:

```bash
git tag v1.0.52
git push origin v1.0.52
```

### Publishing a beta pre-release

Any tag containing a hyphen (e.g. `v1.1.0-beta.1` or `v1.1.0-rc.1`) publishes to
the **Beta** channel and marks the GitHub Release as a pre-release without
touching Stable.

Use a tilde (`~`) in `debian/changelog` (e.g. `1.1.0~beta.1` for tag
`v1.1.0-beta.1`) so Debian sorts it lower than `1.1.0` and beta users upgrade
automatically when `v1.1.0` ships:

```bash
git tag v1.1.0-beta.1
git push origin v1.1.0-beta.1
```

You can also run **Actions → Release packages → Run workflow** and pick the
`stable` or `beta` channel.

The workflow:

- validates `debian/changelog` against the tag and target channel
- pulls or builds a cached `debian:trixie` arm64 builder image
  (`packaging/Dockerfile.builder`)
- runs `make -C packaging quadrf thirdparty`
- preserves the untouched channel from GitHub Releases, imports
  `QUADRF_GPG_PRIVATE_KEY`, and signs both `stable` and `beta` APT trees with
  reprepro

## Maintainer builds

The same container path used in CI:

```bash
./packaging/build-in-container.sh quadrf
./packaging/build-in-container.sh quadrf thirdparty
```

On an arm64 Debian trixie machine, without Docker:

```bash
sudo apt build-dep .
make -C packaging quadrf        # packages from this tree, into packaging/out/
make -C packaging openocd qradiolink kasmvnc ttyd
```

Artefacts land in `packaging/out/`. The builder image is tagged
`quadrf-builder:trixie-<hash>` from `Dockerfile.builder` and `debian/control`.
Override the image name with `QUADRF_BUILD_IMAGE`, or set `DEB_BUILD_OPTIONS`
(default `parallel=$(nproc)`).

## QuadRF Mesh, RF Vision, and MIMO

`packaging/pins.env` pins the third-party releases copied into the apt repo.
The `quadrf` metapackage Depends on those same versions, so `apt upgrade quadrf`
on a board installs them.

To take a new upstream release:

```bash
./packaging/thirdparty/pin-quadrf-mesh.sh          # latest GitHub release
./packaging/thirdparty/pin-quadrf-mesh.sh v0.1.6

./packaging/thirdparty/pin-quadrf-phasegaze.sh      # latest GitHub release
./packaging/thirdparty/pin-quadrf-phasegaze.sh v0.1.0

./packaging/thirdparty/pin-quadrf-mimo.sh           # latest GitHub release
./packaging/thirdparty/pin-quadrf-mimo.sh v0.1.0
```

Commit `packaging/pins.env` and tag a QuadRF release.
