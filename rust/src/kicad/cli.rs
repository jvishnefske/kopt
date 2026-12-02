//! `kicad-cli` calls: DRC (with zone refill, board save, schematic parity), position file, version.
use std::path::Path;
use std::process::Command;

use super::drc::Report;

#[derive(Clone, Debug, Default)]
pub struct DrcOpts {
    /// `--refill-zones`
    pub refill: bool,
    /// `--save-board` (with `refill`: the refilled board is written back to the input path)
    pub save_board: bool,
    /// `--schematic-parity` (needs the schematic next to the board)
    pub parity: bool,
}

/// argv of a DRC call (unit-tested).
pub fn drc_args(pcb: &Path, out: &Path, o: &DrcOpts) -> Vec<String> {
    let mut a: Vec<String> = ["pcb", "drc", "--format", "json", "--severity-all"].iter().map(|s| s.to_string()).collect();
    if o.refill {
        a.push("--refill-zones".into());
    }
    if o.save_board {
        a.push("--save-board".into());
    }
    if o.parity {
        a.push("--schematic-parity".into());
    }
    a.extend(["--output".into(), out.display().to_string(), pcb.display().to_string()]);
    a
}

pub fn drc(cli: &Path, pcb: &Path, out: &Path, o: &DrcOpts) -> anyhow::Result<Report> {
    let _ = std::fs::remove_file(out);
    let r = Command::new(cli).args(drc_args(pcb, out, o)).output().map_err(|e| anyhow::anyhow!("{}: {e}", cli.display()))?;
    if !out.exists() {
        anyhow::bail!("kicad-cli pcb drc on {} wrote no report (exit {:?}): {}", pcb.display(), r.status.code(), tail(&r.stderr, &r.stdout));
    }
    Report::load(out)
}

fn tail(a: &[u8], b: &[u8]) -> String {
    let s = format!("{}{}", String::from_utf8_lossy(a), String::from_utf8_lossy(b));
    let n = s.len();
    s[n.saturating_sub(800)..].to_string()
}

/// One row of `kicad-cli pcb export pos --format csv` (Ref, Val, Package, PosX, PosY, Rot, Side).
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct PosRow {
    pub reference: String,
    pub side: String,
}

/// Parse the CSV of `pcb export pos` (quoted fields, header row).
pub fn parse_pos(csv: &str) -> Vec<PosRow> {
    let split = |l: &str| -> Vec<String> {
        let mut v = vec![];
        let (mut cur, mut q) = (String::new(), false);
        for c in l.chars() {
            match c {
                '"' => q = !q,
                ',' if !q => v.push(std::mem::take(&mut cur)),
                _ => cur.push(c),
            }
        }
        v.push(cur);
        v
    };
    let mut lines = csv.lines().filter(|l| !l.trim().is_empty());
    let Some(h) = lines.next() else { return vec![] };
    let h = split(h);
    let (Some(ri), Some(si)) = (h.iter().position(|x| x == "Ref"), h.iter().position(|x| x == "Side")) else { return vec![] };
    lines.map(split).filter(|r| r.len() > ri.max(si)).map(|r| PosRow { reference: r[ri].clone(), side: r[si].to_lowercase() }).collect()
}

pub fn export_pos(cli: &Path, pcb: &Path, out: &Path) -> anyhow::Result<Vec<PosRow>> {
    let _ = std::fs::remove_file(out);
    let r = Command::new(cli)
        .args(["pcb", "export", "pos", "--format", "csv", "--units", "mm", "--side", "both", "--output"])
        .arg(out)
        .arg(pcb)
        .output()?;
    anyhow::ensure!(out.exists(), "kicad-cli pcb export pos wrote nothing: {}", tail(&r.stderr, &r.stdout));
    Ok(parse_pos(&std::fs::read_to_string(out)?))
}

pub fn version(cli: &Path) -> anyhow::Result<String> {
    let r = Command::new(cli).arg("version").output()?;
    Ok(String::from_utf8_lossy(&r.stdout).trim().to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn drc_argv() {
        let a = drc_args(Path::new("b.kicad_pcb"), Path::new("o.json"), &DrcOpts { refill: true, save_board: true, parity: false });
        assert_eq!(a.join(" "), "pcb drc --format json --severity-all --refill-zones --save-board --output o.json b.kicad_pcb");
        let a = drc_args(Path::new("b.kicad_pcb"), Path::new("o.json"), &DrcOpts { parity: true, ..Default::default() });
        assert!(a.contains(&"--schematic-parity".to_string()) && !a.contains(&"--refill-zones".to_string()));
    }

    #[test]
    fn pos_csv() {
        let csv = "Ref,Val,Package,PosX,PosY,Rot,Side\n\"C1\",\"100n\",\"C_0402\",1.0,2.0,0.0,top\n\"U1\",\"i.MX6, Q\",\"BGA\",3,4,180,bottom\n";
        let r = parse_pos(csv);
        assert_eq!(r, vec![PosRow { reference: "C1".into(), side: "top".into() }, PosRow { reference: "U1".into(), side: "bottom".into() }]);
        assert!(parse_pos("").is_empty());
    }
}
