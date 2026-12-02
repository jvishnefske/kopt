//! `Board`: an immutable board model in canonical form with its content hash.

use sha2::{Digest, Sha256};
use std::io::Write;
use std::sync::Arc;

use crate::model::Model;
use crate::route::general::Edits;
use crate::zoo::canon;

/// sha256 of the canonical serialisation (see `Board::hash`)
pub type BoardHash = [u8; 32];

/// An immutable board (`Arc<Model>` in canonical form, `zoo::canon`) and its content hash. Cloning is cheap.
/// Two boards with the same content have the same hash wherever they came from (the model's `board` path and
/// `kicad` version strings are not part of it).
#[derive(Clone)]
pub struct Board {
    m: Arc<Model>,
    hash: BoardHash,
}

struct HashW<'a>(&'a mut Sha256);
impl Write for HashW<'_> {
    fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
        self.0.update(b);
        Ok(b.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

/// Content hash of a model as it is (no canonical form applied). Every field of `Model` except `board`, `kicad`
/// and `features`; a new field of `Model` must be added here.
pub fn content_hash(m: &Model) -> BoardHash {
    let mut h = Sha256::new();
    let fields: [(&str, Box<dyn Fn(&mut HashW) -> serde_json::Result<()>>); 13] = [
        ("layers", Box::new(|w| serde_json::to_writer(w, &m.layers))),
        ("thickness", Box::new(|w| serde_json::to_writer(w, &m.thickness))),
        ("rules", Box::new(|w| serde_json::to_writer(w, &m.rules))),
        ("netclasses", Box::new(|w| serde_json::to_writer(w, &m.netclasses))),
        ("nets", Box::new(|w| serde_json::to_writer(w, &m.nets))),
        ("dru", Box::new(|w| serde_json::to_writer(w, &m.dru))),
        ("outline", Box::new(|w| serde_json::to_writer(w, &m.outline))),
        ("outline_bbox", Box::new(|w| serde_json::to_writer(w, &m.outline_bbox))),
        ("footprints", Box::new(|w| serde_json::to_writer(w, &m.footprints))),
        ("tracks", Box::new(|w| serde_json::to_writer(w, &m.tracks))),
        ("vias", Box::new(|w| serde_json::to_writer(w, &m.vias))),
        ("zones", Box::new(|w| serde_json::to_writer(w, &m.zones))),
        ("rule_areas", Box::new(|w| serde_json::to_writer(w, &m.rule_areas))),
    ];
    for (name, f) in fields.iter() {
        h.update(name.as_bytes());
        h.update([0u8]);
        f(&mut HashW(&mut h)).expect("model serialises");
        h.update([0u8]);
    }
    // fields added later: hashed only when present, so boards of older models keep their hashes
    if !m.copper.is_empty() {
        h.update(b"copper\0");
        serde_json::to_writer(&mut HashW(&mut h), &m.copper).expect("model serialises");
        h.update([0u8]);
    }
    if !m.edge_items.is_empty() {
        h.update(b"edge_items\0");
        serde_json::to_writer(&mut HashW(&mut h), &m.edge_items).expect("model serialises");
        h.update([0u8]);
    }
    h.finalize().into()
}

pub fn hex(h: &BoardHash) -> String {
    h.iter().map(|b| format!("{b:02x}")).collect()
}

impl Board {
    /// The canonical form of `m` as a board.
    pub fn new(m: Model) -> Board {
        let c = canon::canon(&m);
        let hash = content_hash(&c);
        Board { m: Arc::new(c), hash }
    }

    pub fn load(path: &std::path::Path) -> anyhow::Result<Board> {
        Ok(Board::new(Model::load(path)?))
    }

    pub fn model(&self) -> &Model {
        &self.m
    }

    /// The shared model (cheap clone of the Arc).
    pub fn arc(&self) -> Arc<Model> {
        self.m.clone()
    }

    /// Content hash, computed once at construction.
    pub fn hash(&self) -> &BoardHash {
        &self.hash
    }

    pub fn hex(&self) -> String {
        hex(&self.hash)
    }

    /// The hash recomputed from the model now (the purity guard compares it with `hash`).
    pub fn rehash(&self) -> BoardHash {
        content_hash(&self.m)
    }

    /// `Model::apply` then the canonical form.
    pub fn apply(&self, ed: &Edits) -> Board {
        Board::new(self.m.apply(ed))
    }

    pub fn try_apply(&self, ed: &Edits) -> anyhow::Result<Board> {
        Ok(Board::new(self.m.try_apply(ed)?))
    }

    /// A board from a model edited by hand (canonical form applied).
    pub fn with_model(&self, f: impl FnOnce(&mut Model)) -> Board {
        let mut m = (*self.m).clone();
        f(&mut m);
        Board::new(m)
    }
}

impl std::fmt::Debug for Board {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Board({}, {} tracks, {} vias)", &self.hex()[..12], self.m.tracks.len(), self.m.vias.len())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `edge_items` (Margin graphics) are hashed only when present: boards without them keep their hashes, and
    /// adding one changes the hash; a model without them writes no `edge_items` key and loads back with it empty.
    #[test]
    fn edge_items_hash_only_when_present() {
        let m = crate::obstacles::tests::syn_model();
        let h0 = content_hash(&m);
        let mut m2 = m.clone();
        m2.edge_items = vec![crate::model::PolyH { outer: vec![(1.0, 1.0), (2.0, 1.0), (2.0, 2.0)], holes: vec![] }];
        assert_ne!(content_hash(&m2), h0);
        let j = serde_json::to_string(&m).unwrap();
        assert!(!j.contains("edge_items"));
        let back: Model = serde_json::from_str(&j).unwrap();
        assert!(back.edge_items.is_empty());
        let back2: Model = serde_json::from_str(&serde_json::to_string(&m2).unwrap()).unwrap();
        assert_eq!(back2.edge_items.len(), 1);
        // the hash of a model with edge_items is the hash without them plus the edge_items record
        let mut m3 = back2.clone();
        m3.edge_items.clear();
        assert_eq!(content_hash(&m3), content_hash(&back));
    }
}
