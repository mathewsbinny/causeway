//! The `.cwnav` contract the run-time readers depend on (round BOT-CONTRACT1): the file version, which chunks a bake
//! writes and at which chunk versions, the `META` keys, and the baker's identity. battlefield-opfor's bot DLL loads
//! files baked by the suite (`bc2-causeway`), and the two pin causeway separately: this golden says what a bake at
//! this revision promises, so a pin change on either side can be checked against it.
//!
//! One-way ratchet (`goldens/contract.txt`): any change fails until re-recorded with
//! `CAUSEWAY_BLESS_REASON="<why>" cargo test -p causeway-build --test format_contract`. A change that removes a
//! chunk, changes a chunk's major version or the file's major version breaks every reader: bump `nav::MAJOR` /
//! the chunk major and say so in the reason. A new optional chunk or a minor bump is additive (readers skip what
//! they do not know). Bytes of the bakes are the bake goldens' job (`goldens/corpus.txt` and the others).

use std::collections::BTreeMap;
use std::path::PathBuf;

use causeway_build::golden::Goldens;
use causeway_build::{BAKER_VERSION, BakeOptions, acorpus, bake, conc, corpus, mcorpus, tcorpus, wcorpus};
use causeway_format::common::{META, decode_meta};
use causeway_format::{NavView, Scene, nav};

/// The bakes the contract covers: every optional layer at least once.
fn scenes() -> Vec<(&'static str, Scene)> {
    let mut v: Vec<(&'static str, Scene)> = vec![
        ("destructible_wall", corpus::destructible_wall()),
        ("mm_coast", mcorpus::mm_coast()),
        ("tactics", tcorpus::tactics()),
        ("meadow", conc::meadow()),
        ("pier", wcorpus::pier()),
    ];
    if let Some(s) = acorpus::scene("air_valley") {
        v.push(("air_valley", s));
    }
    v
}

/// The baker's algorithm tags (`BAKER_VERSION` without the crate name and version): equal tags mean equal bytes
/// for equal scenes, whatever the crate version.
fn algorithm_tags(baker: &str) -> String {
    baker.split_whitespace().skip(2).collect::<Vec<_>>().join(" ")
}

fn contract_line(name: &str, nav_bytes: &[u8]) -> String {
    let v = NavView::open(nav_bytes).expect("the bake opens");
    let h = v.container.header;
    let chunks: Vec<String> =
        v.container.chunks.iter().map(|c| format!("{}:{}.{}", c.id.as_str(), c.major, c.minor)).collect();
    let meta = v.container.chunk(META).map(|c| decode_meta(c).expect("META")).unwrap_or_default();
    let keys: Vec<&str> = meta.iter().map(|(k, _)| k.as_str()).collect();
    let baker = meta.iter().find(|(k, _)| k == "baker").map(|(_, v)| v.as_str()).unwrap_or("");
    assert_eq!(baker, BAKER_VERSION, "{name}: META's baker is the baker's identity");
    format!(
        "{name} file={}.{}.{} chunks={} meta={}",
        String::from_utf8_lossy(&h.magic),
        h.major,
        h.minor,
        chunks.join(","),
        keys.join(",")
    )
}

#[test]
fn bakes_keep_the_format_contract() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../goldens/contract.txt");
    let mut current = BTreeMap::new();
    current.insert("@reader".to_string(), format!("@reader nav={}.{}", nav::MAJOR, nav::MINOR));
    current.insert("@baker".to_string(), format!("@baker tags={}", algorithm_tags(BAKER_VERSION)));
    for (name, s) in scenes() {
        let (nb, _) = bake(&s.to_bytes(), BakeOptions::default()).expect("bake");
        current.insert(name.to_string(), contract_line(name, &nb));
    }
    let text = std::fs::read_to_string(&path).unwrap_or_default();
    let g = Goldens::parse(&text);
    let diff = g.diff(&current);
    if let Ok(reason) = std::env::var("CAUSEWAY_BLESS_REASON") {
        if !diff.is_empty() {
            let mut out = g.bless(&current, &reason);
            if g.comments.is_empty() {
                out = out.replacen(
                    "# causeway bake goldens: <scene> scene=<hash128 of .cwscene> nav=<hash128 of .cwnav> ...\n",
                    "# causeway .cwnav contract (tests/format_contract.rs): <scene> file=<magic>.<major>.<minor> \
                     chunks=<id>:<major>.<minor>,... meta=<keys>\n",
                    1,
                );
            }
            std::fs::write(&path, out).expect("write goldens");
        }
        return;
    }
    assert!(
        diff.is_empty(),
        "the .cwnav contract changed ({}); if intended, re-record with CAUSEWAY_BLESS_REASON=\"<why>\":\n{}",
        path.display(),
        diff.join("\n")
    );
}

#[test]
fn every_bake_is_written_at_the_readers_version_and_every_layer_is_covered() {
    let mut seen = BTreeMap::new();
    for (name, s) in scenes() {
        let (nb, _) = bake(&s.to_bytes(), BakeOptions::default()).expect("bake");
        let v = NavView::open(&nb).expect("open");
        assert_eq!((v.container.header.major, v.container.header.minor), (nav::MAJOR, nav::MINOR), "{name}");
        for c in &v.container.chunks {
            seen.insert(c.id.as_str(), name);
        }
    }
    // Every chunk the bot runtime reads is written by at least one contract scene.
    for id in ["CLAS", "PART", "TILE", "TCAC", "PTIL", "HPA0", "AIRF", "WATR", "TACT", "CONC", "META"] {
        assert!(seen.contains_key(id), "no contract scene writes {id}: {seen:?}");
    }
}
