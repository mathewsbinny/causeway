//! The golden ratchet (docs/reference/validation-gates.md): per corpus scene, the scene file hash, the `.cwnav` hash
//! and the bake report, plus per class the polygons, walkable area, islands and links per kind
//! ([`crate::inspect::summary`]). A bake whose bytes differ from its golden fails the tests; re-recording needs a
//! stated reason, which is appended to the file's change log, so goldens never change silently.
//!
//! Re-record: `CAUSEWAY_BLESS_REASON="why the bytes changed" cargo test -p causeway-build --test goldens`.

use std::collections::BTreeMap;

use causeway_format::NavView;
use causeway_format::hash::{hash128, hex};

use crate::bake::BakeReport;

/// The golden line of one scene.
pub fn line(name: &str, scene: &[u8], nav: &[u8], r: &BakeReport) -> String {
    let classes = NavView::open(nav).map(|v| crate::inspect::summary(&v).join(" ")).unwrap_or_default();
    format!(
        "{name} scene={} nav={} nav_bytes={} {} | {classes}",
        hex(&hash128(scene)),
        hex(&hash128(nav)),
        nav.len(),
        r.line()
    )
}

/// A parsed goldens file: the change log (comment lines) and the golden line per scene.
#[derive(Clone, Debug, Default)]
pub struct Goldens {
    /// Comment lines, in order (the header and the change log).
    pub comments: Vec<String>,
    /// Golden lines by scene name.
    pub lines: BTreeMap<String, String>,
}

impl Goldens {
    /// Parse a goldens file.
    pub fn parse(text: &str) -> Self {
        let mut g = Self::default();
        for l in text.lines() {
            let l = l.trim_end();
            if l.starts_with('#') || l.is_empty() {
                if !l.is_empty() {
                    g.comments.push(l.to_string());
                }
            } else if let Some((name, _)) = l.split_once(' ') {
                g.lines.insert(name.to_string(), l.to_string());
            }
        }
        g
    }

    /// Differences between the goldens and the current lines (empty = all match).
    pub fn diff(&self, current: &BTreeMap<String, String>) -> Vec<String> {
        let mut out = Vec::new();
        for (k, v) in current {
            match self.lines.get(k) {
                Some(g) if g == v => {}
                Some(g) => out.push(format!("changed {k}\n  golden:  {g}\n  current: {v}")),
                None => out.push(format!("new {k}: {v}")),
            }
        }
        for k in self.lines.keys() {
            if !current.contains_key(k) {
                out.push(format!("missing {k}"));
            }
        }
        out
    }

    /// The file text with `current` recorded and `reason` appended to the change log.
    pub fn bless(&self, current: &BTreeMap<String, String>, reason: &str) -> String {
        let mut s = String::new();
        if self.comments.is_empty() {
            s.push_str("# causeway bake goldens: <scene> scene=<hash128 of .cwscene> nav=<hash128 of .cwnav> ...\n");
            s.push_str("# One-way ratchet: any byte change fails the tests until re-recorded with a reason.\n");
        }
        for c in &self.comments {
            s.push_str(c);
            s.push('\n');
        }
        s.push_str("# change: ");
        s.push_str(&reason.replace('\n', " "));
        s.push('\n');
        for v in current.values() {
            s.push_str(v);
            s.push('\n');
        }
        s
    }
}
