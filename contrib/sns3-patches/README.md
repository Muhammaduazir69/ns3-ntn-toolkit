# SNS3 satellite module: pinned base and toolkit patch

The toolkit builds against the SNS3 `satellite` module (https://github.com/sns3/sns3-satellite), which this
repository does not vendor because its data corpus is large. This directory makes the build reproducible:
it pins the exact upstream base and carries the toolkit's changes as a patch.

```bash
# from the ns-3 root
contrib/sns3-patches/fetch-sns3.sh            # code + data (about 2 GB)
contrib/sns3-patches/fetch-sns3.sh --no-data  # code only, enough to build
```

| Item | Value |
|---|---|
| Base | sns3-satellite tag `3.48`, commit `2c0c6d4d7fd1628eda1b923a7e135749513769fa` (8 Jul 2026) |
| Data | sns3-data at the commit the base pins as its `data` submodule (`4200675f`) |
| Patch | `01-sns3-ntn-toolkit.patch`, 65 files |
| ns-3 | validated with this ns-3.49 tree; upstream tagged the base for ns-3.48 |

## What the patch changes

- Module dependency: SNS3 links and includes the companion `traffic` module; the toolkit's `ntn-traffic`
  module provides it here. `CMakeLists.txt` (`${libtraffic}` to `${libntn-traffic}`), 58 examples and one
  test (`traffic-module.h` to `ntn-traffic-module.h`).
- `model/satellite-frame-allocator.cc`, `model/satellite-bbframe-container.cc`: shuffles use
  `std::random_shuffle` where the base uses `std::shuffle` with a default-seeded `std::default_random_engine`.
  This is the state every published toolkit result was produced with; it is kept so those results reproduce.
- `stats/satellite-stats-resources-granted-helper.cc/.h`: the disconnect/reconnect of a terminal's collector
  on handover, written out once per collector type in the base, is one path that selects the collector's
  trace sink through a member pointer.
- `helper/satellite-helper.cc`: one statement that silences an unused-value warning.

## Verification

The base commit plus `01-sns3-ntn-toolkit.patch`, compared with `diff -rq --exclude=data` against the
`contrib/satellite` tree the ns-3.49 toolkit is built and tested with: 0 mismatches (29 Nov 2026). The
data files are sns3-data at the pinned commit.

The repository's `.gitignore` has a `*.patch` rule, so the patch file is tracked with `git add -f`. If
`fetch-sns3.sh` reports that no patch file was found, the checkout is missing it; do not build against
the unpatched base.

## License

SNS3 is distributed by its authors with a GPL-3.0 `LICENSE` file, while most of its source file headers
state GPL version 2. The toolkit's own code is GPL-2.0-only. The patch in this directory modifies SNS3
files and follows the SNS3 terms.

## One instruction for every module

Every module `INSTALL.md` and the top-level `INSTALL.md` (section 2.4) give this script as the way to
obtain SNS3. Do not clone upstream `sns3-satellite` HEAD in its place.
