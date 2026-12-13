# Adding a new GPSd API version

GPSd bumps `GPSD_API_MAJOR_VERSION` or `GPSD_API_MINOR_VERSION` every year or
two, and each bump needs a new `GPSDRaw<MAJOR>v<MINOR>` message and parser.
The generator handles most of the work; this guide covers the manual steps and
common pitfalls.

Read [gpsd-raw-message-structure.md](gpsd-raw-message-structure.md) and
[gpsd-quirks.md](gpsd-quirks.md) first if you have not already, as this
procedure assumes familiarity with the message layout and GPSd quirks described
there.

## Background: API versions span header changes

An API version pair covers a *range* of `gps.h` states rather than a single
snapshot. GPSd bumps the version when a breaking change begins and continues
adding fields under the same number until the next bump. For example, `nSat` is
absent at the start of API 13 and present by the end of it.

Because of this, version checks such as `API >= 13` cannot reliably tell whether
a struct field exists. Use `if constexpr` member detection
(`gpsd_has_member.hpp`) in both generated fill code and tests instead of version
comparisons.

## 1. Find the reference revision

The generator manifest pins a specific commit or tag: the **last revision at
that API pair**, so the generated message covers every field added during that
API version.

Start by checking which API pair each GPSd release tag reports (this reads one
blob per tag and takes about a second):

```bash
cd .gpsd_versions/gpsd     # clone maintained by tools/test_against_gpsd.sh
git fetch --all --tags
for tag in $(git tag -l 'release-3.*' | sort -V); do
  h=$(git show "$tag:include/gps.h" 2>/dev/null || git show "$tag:gps.h" 2>/dev/null)
  printf '%-16s %s.%s\n' "$tag" \
    "$(printf '%s' "$h" | awk '$2=="GPSD_API_MAJOR_VERSION"{print $3}')" \
    "$(printf '%s' "$h" | awk '$2=="GPSD_API_MINOR_VERSION"{print $3}')"
done
```

(`gps.h` moved into `include/` partway through GPSd's history, which is why the
command checks both paths.) If the new pair appears in the output, use the
newest tag carrying it as your reference revision.

If the pair never shipped in a tagged release (as happened with 9.1, 10.1, and
13.0), find the commit that bumped past it and take its parent. Bound the search
between the two surrounding tags so `git log` finishes quickly:

```bash
git log --oneline --reverse -G'GPSD_API_M(AJ|IN)OR_VERSION' \
    release-3.20..release-3.21 -- include/gps.h gps.h
git rev-parse --short=9 <the-bump-commit>^
```

For example, `(9, 1): "e5279ef52"` is the parent of `29991d6f`, the commit that
moved `status` into `gps_fix_t` and bumped the API to 10.0. Record the date and
rationale in a comment on the manifest entry, matching the existing entries.

## 2. Update the manifest

Update the two dictionaries near the top of
[tools/generate_raw_msgs.py](../tools/generate_raw_msgs.py):

```python
REFERENCE_REVS = {
    ...
    (18, 0): "release-3.NN",
}

EXPECTED_MAXCHANNELS = {
    ...
    (18, 0): 230,          # cross-check only; never emitted
}
```

`EXPECTED_MAXCHANNELS` is a sanity check to verify you read the intended
revision. If the generator reports a mismatch, inspect `gps.h` at that revision
instead of blindly changing the number. Note that the changelog comment at the
top of `gps.h` has occasionally listed values ahead of actual releases (185
never shipped, and 230 only shipped in 3.28), so check the `#define` directly.

The manifest drives the `.msg` files, parser headers, and CI workflow files, so
no other version list needs to be updated for generation.

## 3. Regenerate

```bash
cd <workspace>/src/gps_umd
python3 tools/generate_raw_msgs.py
git status --short          # new msg/, new parser header, new workflow
```

The generator exits with a `SystemExit` rather than guessing if it encounters:

* **An unmapped C type:** add it to the type map with a test so fields are not
  silently dropped.
* **A colliding ROS field name:** two GPSd members that `snake_case` to the same
  name.
* **An unknown `#ifdef`:** the generator only resolves conditionals it explicitly
  handles.
* **A mask constant colliding with a `gps.h` macro:** constants are named
  `SET_LATLON` instead of `LATLON_SET` (and `SET_HIGHEST_BIT` instead of
  `SET_HIGH_BIT`) to avoid macro expansion conflicts.

The generator also deletes previously emitted files that are no longer produced,
preventing stale `.msg` files from being picked up by `gps_msgs`'s directory
glob.

## 4. Handle new union arms

New ordinary struct members are handled automatically, but new union arms in
`gps_data_t`'s report union require a manual entry in `REPORT_UNION_BITS` in
[tools/generate_raw_msgs.py](../tools/generate_raw_msgs.py), mapping the arm to
its `set` mask bit.

Derive any new mapping from GPSd's writer code rather than from the arm name, so
the generated parser never reads an uninitialized union arm. (RTCM2, RTCM3, and
subframe unions are omitted from `GPSDRaw` and travel on `gpsd_json` instead.)

## 5. Add manual expectations

Add at least one test to `ManualExpectations` in
[tools/test_generated_messages.py](../tools/test_generated_messages.py) covering
the actual GPSd change that motivated the API bump. If a field moved between
structs, assert both its absence before the bump and its presence after it (see
`test_status_lives_in_gps_data_t_only_on_api_9` for an example).

## 6. Test against the real library

```bash
tools/test_against_gpsd.sh 3.NN              # builds libgps at that rev, then gpsd_client
colcon test --packages-select gps_msgs gpsd_client
```

`test_against_gpsd.sh` builds `libgps` from source at the requested revision and
runs `gpsd_client`'s tests linked against it, exercising version-specific code
paths that are compiled out against other versions.

Make sure any new or updated test fixtures are also version-aware. Past bumps
hit test compilation failures on `nSat`, `gps_clear_gst`, and `gps_unpack`'s
`const` qualification when tests assumed a field or signature existed in every
version.

### Testing with a receiver attached

If you have a GNSS receiver available, also run the hardware comparison test:

```bash
GPSD_FULL_BUILD=1 tools/test_against_gpsd.sh 3.NN   # also builds gpsd and runs gpsfake tests
source .gpsd_versions/msgs/install/setup.bash       # after sourcing your ROS 2 setup
tools/test_against_hardware.py --device /dev/ttyACM0 3.27.5 3.NN
```

This runs each version's daemon in read-only mode against the receiver and
compares `gpsd_client`'s output against GPSd's own reports. Include the previous
release to distinguish a GPSd/parser regression from a receiver issue. This is
the only test that feeds real-receiver traffic volume through `libgps` (which
is how GPSd 3.28's receive-buffer bug in [gpsd-quirks.md](gpsd-quirks.md) was
found).

### Why test-script dependencies are not in `package.xml`

`rosdep install --from-paths src --ignore-src` does not install the packages
needed by `test_against_gpsd.sh`:

| Tool | Needed for |
|---|---|
| `scons` | Building `libgps` from source (`test_against_gpsd.sh` checks for it up front) |
| `python3-serial`, `libdbus-1-dev` | `GPSD_FULL_BUILD=1`, which builds the `gpsd` daemon and the `gps` Python module for `gpsfake` |
| `python3-dev`, `python3-numpy` | `rosidl_generator_py` building `gps_msgs` Python bindings in minimal ROS base images |
| `git` | `tools/test_generated_messages.py` reading `gps.h` at pinned revisions via `git show` |

These are build dependencies of GPSd and the multi-version test harness rather
than of the ROS packages themselves. Both the `gpsfake` suite (gated on
`GPSD_E2E_PREFIX`) and the generator suites (gated on `GPSD_REPO`) skip
themselves when those variables are unset. In standard `colcon test` and ROS
buildfarm jobs (`humble.yml`, `jazzy.yml`, etc.), `gpsd_client`'s seven gtest
suites and its Python/launch tests run against the distro's `libgps` using only
the dependencies declared in `package.xml`.

The multi-version and end-to-end tool requirements are maintained in two places:
the Requirements header in `tools/test_against_gpsd.sh` and the dependency
install step in `.github/workflows/gpsd_api_shared.yml` and
`gpsd_end_to_end.yml`. Keep those in sync when adding tools.

Both workflows pass `rosdep install --skip-keys "libgps gpsd"`. Skipping
`libgps` prevents `rosdep` from installing the distro's `libgps-dev` when the
script is about to build a pinned version from source. `gpsd` is skipped as a
precaution so a mismatched system daemon is never installed for `gpsfake`.

## 7. Update documentation and CI

Commit the generated `.github/workflows/gpsd_api_<M>v<m>.yml` file from step 3.
It calls `gpsd_api_shared.yml`, which also verifies that the build selected the
expected `GPSDRaw` message type.

Update these files by hand:

* The API coverage table in [README.md](../README.md): add a row with the
  revision, message name, and workflow badge.
* The version table in
  [gpsd-raw-message-structure.md](gpsd-raw-message-structure.md): add the new
  API column with its field count and note any significant new or moved fields.
* [gpsd-quirks.md](gpsd-quirks.md): add a note if the new API version spans
  header changes or introduces notable runtime behavior.

Do not edit `CHANGELOG.rst` files by hand; they are generated from git history
during releases. Put release-worthy details in your commit messages instead.

## 8. Verify generated files

```bash
python3 tools/generate_raw_msgs.py --check   # exits non-zero on drift or orphan files
```

CI runs this check in `gpsd_generator.yml` to verify that checked-in messages,
headers, and workflows match the generator output.
