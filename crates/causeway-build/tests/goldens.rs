//! The golden ratchet over the corpus bakes (docs/reference/validation-gates.md). Any byte change fails until
//! re-recorded with `CAUSEWAY_BLESS_REASON="<why>" cargo test -p causeway-build --test goldens`.

use std::collections::BTreeMap;
use std::path::PathBuf;

use causeway_build::golden::{Goldens, line};
use causeway_build::{BakeOptions, bake, corpus};

#[test]
fn corpus_bakes_match_goldens() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../goldens/corpus.txt");
    let mut current = BTreeMap::new();
    for (name, s) in corpus::all() {
        let sb = s.to_bytes();
        let (nb, r) = bake(&sb, BakeOptions::default()).unwrap();
        current.insert(name.to_string(), line(name, &sb, &nb, &r));
    }
    let text = std::fs::read_to_string(&path).unwrap_or_default();
    let g = Goldens::parse(&text);
    let diff = g.diff(&current);
    if let Ok(reason) = std::env::var("CAUSEWAY_BLESS_REASON") {
        if !diff.is_empty() {
            std::fs::write(&path, g.bless(&current, &reason)).unwrap();
        }
        return;
    }
    assert!(
        diff.is_empty(),
        "bake goldens changed ({}); if intended, re-record with CAUSEWAY_BLESS_REASON=\"<why>\":\n{}",
        path.display(),
        diff.join("\n")
    );
}
