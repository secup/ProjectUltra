# ProjectUltra v2: rules for agents

This tree is the v2 rebuild. v1's documents, workflows and habits do not apply here.

## Before any work

1. Read `docs/SPEC.md` in full. It overrides anything else, including v1's docs.
2. Read the design note of every module you touch (`docs/design/<module>.md`).
3. Check `README.md` (Owners): change a module only if you own it, or through its owner.

## Gate

```sh
cmake --build build --parallel 4 && ctest --test-dir build --output-on-failure
```

CI also runs clang-format, clang-tidy and both sanitizer builds. A PR merges into `v2` only
when CI is green on all three platforms.

## Rules that are easy to break

- No environment variables, feature flags or `#if` experiments. The checker fails the build.
- No wall-clock time in modem code. Time is `SampleTime` (`src/base/sample_time.hpp`).
- No dates, bug IDs or history in code comments. History lives in git and the PR.
- Every constant says where it comes from: physics, a derivation in code, or a probability.
- A module includes only the modules `cmake/modules.txt` allows it.
- Files at most 400 lines; functions at most 50 lines, 4 levels of nesting, 5 parameters.

## Working with v1

v1 is branch `main` in this repository: read it (`git show main:<path>`), run it as an oracle,
never copy its code. Treat its comments and constants as claims to check. The PR description,
not the code, names the v1 file an algorithm came from.

## Branches

Work on `v2-<topic>` branches and open a PR into `v2`. One purpose per PR, under about 400
changed lines excluding tests, with the design note updated in the same PR.
