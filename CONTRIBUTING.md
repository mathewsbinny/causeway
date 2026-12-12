# Contributing to causeway

## Build and test
The toolchain is the one `rust-toolchain.toml` pins; `rustup` installs it on the first `cargo` command. nemesis comes
by git revision (pinned in the workspace `Cargo.toml`), so a clean clone builds on its own.

Run every check CI runs:

```powershell
powershell -File scripts\ci.ps1
```

It runs, in order: `cargo fmt --check`; clippy with `-D warnings` over the workspace and all features; the tests on
x86_64; the corpus, air and tactical tests again with the parallel bake; the tests on i686 for the run-time crates
and the bake goldens; and docs-check (below). Every cargo step uses the committed `Cargo.lock` (`--locked`). Tests
build optimised with debug assertions on (`[profile.test]`). Set `CARGO_TARGET_DIR` to your own build folder if
other builds share the machine.

## Working against a local nemesis
To build against a sibling `../nemesis` checkout, add a gitignored `.cargo/config.toml` with a
`[patch."https://github.com/<owner>/nemesis.git"]` table that points `nemesis-proto`, `nemesis-core`, `nemesis-nav`,
`nemesis-ai` and `nemesis-sim` at `{ path = "../nemesis/crates/<name>" }`. Never commit it, nor a `Cargo.lock`
written under it: CI fails if `.cargo/config.toml` is committed or if `cargo metadata --locked` fails in a clean
clone. `scripts\ci.ps1` drops `--locked` while such a patch is present.

## Rules for the code
- The run-time crates (`causeway-format`, `causeway-runtime`, `causeway-steer`) have no external dependencies.
  `causeway-build` may use `rayon` behind its `parallel` feature, and must write the same bytes single-threaded
  ([decision 0002](docs/decisions/0002-engine-agnostic-scope.md)).
- No engine-specific code or facts: they belong in the engine's adapter and host.
- Bakes are deterministic: integer quantisation, fixed orders, no hash-map iteration in outputs.
- A format change follows [decision 0005](docs/decisions/0005-cwnav-format-versions.md) and updates
  [file formats](docs/reference/file-formats.md) and `goldens/contract.txt`.

## Goldens
The tests compare against `goldens/*.txt` ([validation gates](docs/reference/validation-gates.md)). A change that
moves a golden fails until you re-record it with a reason:

```powershell
$env:CAUSEWAY_BLESS_REASON = "<why the output changed>"
cargo test -p causeway-build --test goldens
```

The reason lands on the file's `# change:` line. Say why in the commit too.

## Documentation
The docs follow a documentation standard: Diátaxis types (tutorial, how-to, reference, explanation) plus decision
records, each page with YAML front matter (`title`, `type`, `audience`, `status`, `owner`, `last-reviewed`), an H1
equal to the title, and lower-case kebab-case file names. `docs/README.md` lists every page.

- **Check:** docs-check (battlefield-opfor's `tools/docs-check`) checks links,
  anchors, public-text hygiene and the standard's rules. CI installs it at a pinned commit (`DOCS_CHECK_REV` in
  `.github/workflows/ci.yml`), and `scripts\ci.ps1` runs it when it is installed:

  ```powershell
  cargo install --locked --git https://github.com/<owner>/battlefield-opfor --rev <DOCS_CHECK_REV> docs-check
  docs-check --hygiene docs README.md CONTRIBUTING.md
  ```

- **Code comments** cite pages by path and section number (`docs/explanation/techniques.md 3.6.1`), so keep section
  numbers when you edit those pages.
- **New decisions** get the next free number in `docs/decisions/` and a row in its README.
- Public text carries no personal paths or e-mail addresses.

## Branches and commits
Work on a branch and open a pull request against `main`; CI must pass before it merges. The licence is MIT OR
Apache-2.0 ([decision 0001](docs/decisions/0001-mit-or-apache-2-licence.md)); contributions are accepted under the
same terms.
