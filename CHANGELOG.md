# Changelog

All notable changes to `factor-graph-core` are recorded here. The format
follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and the
crate follows [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [0.1.1] - 2026-12-30

Patch release: documentation and package metadata only. **No public API
change, no dependency added, no `unsafe`**, zero dependencies, MIT.

### Changed
- **ob-06 F9 — the README no longer says "Not yet on crates.io".** The
  published README still claimed the crate was waiting in the publish
  queue and told readers to use the git dependency; it now carries the
  `cargo add factor-graph-core` install line and a link to the API docs.
  The corrected text is the one staged in
  `.research-cache/staging/stale-readme-batch/factor-graph-core.md`.
- **ob-06 F10 — the scope is stated up front.** "Factor graph" in this
  crate means the robotics pose-graph sense (variables plus measurement
  factors over 2-D poses, GTSAM/g2o class), not a causal graph and not a
  probabilistic-graph-inference library. The introduction now says so, so
  a reader looking for a causal-graph tool is not misled by the name.

### Documentation
- **ob-06 F9 — manifest metadata.** `Cargo.toml` now carries
  `documentation = "https://docs.rs/factor-graph-core"`, so crates.io
  shows the API docs instead of `documentation: None`. The
  `repository` and `homepage` fields were checked and left pointing at
  the repository (`https://github.com/SuperInstance/factor-graph-core`);
  neither is self-referential.

### Compatibility
- **No public API break.** Every type, function and number is unchanged:
  the crate is a documentation and metadata patch, so the whole public
  surface of 0.1.0 is still the public surface of 0.1.1.

## [0.1.0]

Initial release.
