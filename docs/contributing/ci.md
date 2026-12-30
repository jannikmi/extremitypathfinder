# Continuous integration

CI (`.github/workflows/build.yml`) runs on pull requests, on pushes to `master` and weekly on `master`.
The weekly run shows changes of the runner images, Python or the tools there, not in an unrelated pull request.
The jobs print the versions of the runner image, Python, pip and tox, to compare a failing run with a passing one.

## Failures that the change did not cause

A failure that no change of the pull request explains (e.g. a Dependabot pull request that only touches `uv.lock`):

1. Re-run the failed jobs once. A single flake needs nothing else.
2. If it fails again, compare the version lines with the last passing run on `master`
   and look for the same failure on other pull requests.
3. Fix the cause in a pull request of its own, or pin what changed (e.g. the Python patch version of a job,
   with a comment that says why and when to remove the pin).
4. Never make a job non-blocking and never merge with a failing `ci-passed`:
   each job exists to catch regressions on its platform.
   Only a maintainer decides an exception: the macOS tests (`.github/workflows/macos.yml`) are one
   while its runners are scarce: `ci-passed` does not cover them. Merging without their result is allowed, but a test failure still needs a fix.
