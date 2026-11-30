//! The exported protocol: per object a printable HTML sheet laid out after a control sheet (the
//! head, the checklist with "in order", "not in order" and "not checked", the label, the result,
//! what the robot does not check, the evidence), a site page listing every object, and
//! `review/evidence.sha256`, the hash of every file the verdicts rest on, whose own hash each page
//! prints so that a change after export shows ([`verify`]). It is tamper evidence, not a
//! signature. Texts come from the profile's `[review] protocol` file, item texts from the
//! checklist. With a printed form (`[review] form`, [`super::form`]) each sheet is that form
//! filled: the object's data, the criteria and the result, a photo per row; `all.html` holds every
//! sheet, and where `weasyprint` is installed both become A4 PDFs beside them.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use serde::Deserialize;

use super::checklist::Item;
use super::form::{self, Form, FormResult, LabelValue, RowState};
use super::index::ImageIndex;
use super::models;
use super::rules::{Criterion, State, Verdict};
use super::store::{Site, VerdictFile, sha256};
use super::{ReviewConfig, ReviewError, ReviewFiles, read_toml};
use crate::write_atomic;

/// The language of the sheets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Lang {
    /// German, as the control sheet is published.
    De,
    /// English.
    En,
}

impl Lang {
    /// From `de` or `en`.
    #[must_use]
    pub fn parse(text: &str) -> Option<Self> {
        match text {
            "de" => Some(Self::De),
            "en" => Some(Self::En),
            _ => None,
        }
    }

    fn code(self) -> &'static str {
        match self {
            Self::De => "de",
            Self::En => "en",
        }
    }
}

/// The sheet's texts in one language; a text the file leaves out is the English one.
#[derive(Debug, Clone, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Texts {
    /// The sheet's title.
    pub title: String,
    /// The site page's title.
    pub site_title: String,
    /// Who runs the site, printed in each head.
    pub company: String,
    /// Head labels.
    pub type_label: String,
    /// Head labels.
    pub place: String,
    /// Head labels.
    pub date: String,
    /// Head labels.
    pub inspector: String,
    /// The inspector when no operator decided anything.
    pub robot: String,
    /// Column heads.
    pub number: String,
    /// Column heads.
    pub check: String,
    /// Column heads.
    pub in_order: String,
    /// Column heads.
    pub not_in_order: String,
    /// Column heads.
    pub not_checked: String,
    /// Column heads.
    pub remark: String,
    /// Section titles.
    pub label: String,
    /// Section titles.
    pub result: String,
    /// Section titles.
    pub not_inspected: String,
    /// Section titles.
    pub evidence: String,
    /// The label's due date.
    pub next_due: String,
    /// The verdicts.
    pub pass: String,
    /// The verdicts.
    pub fail: String,
    /// The verdicts.
    pub needs_review: String,
    /// Before the evidence list's hash.
    pub footer: String,
    /// Section title: the views the robot did not take, and why.
    pub unseen: String,
    /// A form field the label reading did not find.
    pub not_read: String,
    /// After a value only one source read.
    pub one_source: String,
    /// After values the sources disagree on.
    pub conflict: String,
    /// After a value only the matched library model gives.
    pub matched_model: String,
    /// The form's criteria column for this inspection.
    pub this_inspection: String,
    /// The heading of the marks' legend.
    pub legend: String,
    /// The rules' English reasons in this language, by their English wording; `{}` stands for
    /// a value (a band, a count, a date), carried over or replaced by `words`.
    pub reasons: BTreeMap<String, String>,
    /// Single words that fill a reason's `{}` (band names, confidences, flags), in this language.
    pub words: BTreeMap<String, String>,
}

impl Default for Texts {
    fn default() -> Self {
        let s = str::to_owned;
        Self {
            title: s("Inspection sheet"),
            site_title: s("Site inspection"),
            company: String::new(),
            type_label: s("Type"),
            place: s("Place in the map"),
            date: s("Inspected on"),
            inspector: s("Inspected by"),
            robot: s("the robot"),
            number: s("No."),
            check: s("Check"),
            in_order: s("in order"),
            not_in_order: s("not in order"),
            not_checked: s("not checked"),
            remark: s("Remark"),
            label: s("Label"),
            result: s("Result"),
            not_inspected: s("Not checked by the robot: check by hand"),
            evidence: s("Evidence"),
            next_due: s("Next inspection due"),
            pass: s("PASS"),
            fail: s("FAIL"),
            needs_review: s("NEEDS REVIEW"),
            footer: s("Written from the stored evidence. SHA-256 of the evidence list:"),
            unseen: s("Views not taken"),
            not_read: s("not read"),
            one_source: s("one source only"),
            conflict: s("the sources disagree: check by hand"),
            matched_model: s("from the matched model"),
            this_inspection: s("This inspection"),
            legend: s("Marks"),
            reasons: BTreeMap::new(),
            words: BTreeMap::new(),
        }
    }
}

#[derive(Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct ProtocolFile {
    #[serde(default)]
    de: Option<Texts>,
    #[serde(default)]
    en: Option<Texts>,
}

impl Texts {
    /// The texts of `lang` from the profile's protocol file, if it names one.
    ///
    /// # Errors
    ///
    /// When the file cannot be read or parsed.
    pub fn load(config: &ReviewConfig, lang: Lang) -> Result<Self, ReviewError> {
        let Some(path) = &config.protocol else {
            return Ok(Self::default());
        };
        let file: ProtocolFile = read_toml(path)?;
        Ok(match lang {
            Lang::De => file.de,
            Lang::En => file.en,
        }
        .unwrap_or_default())
    }

    /// `line`, a reason the rules wrote in English, in this language: as "<item>: <reason>" with
    /// the item's text in this language, else whole by `reasons`; unchanged when nothing matches
    /// (a model's own words stay as it gave them). The item goes first: a reason that starts with
    /// a value (`{}`) would otherwise take the item's English text as that value.
    #[must_use]
    pub fn say(&self, line: &str, items: &[Item], lang: Lang) -> String {
        for item in items {
            let rest = [&item.en, &item.id]
                .into_iter()
                .find_map(|name| line.strip_prefix(name.as_str())?.strip_prefix(": "));
            if let Some(rest) = rest {
                let text = if lang == Lang::De { &item.de } else { &item.en };
                let rest = self.reworded(rest).unwrap_or_else(|| rest.to_owned());
                return format!("{text}: {rest}");
            }
        }
        self.reworded(line).unwrap_or_else(|| line.to_owned())
    }

    /// `line` by the first of `reasons` whose shape it has.
    fn reworded(&self, line: &str) -> Option<String> {
        self.reasons.iter().find_map(|(from, to)| {
            let values = values(from, line)?;
            let mut out = String::with_capacity(to.len() + line.len());
            for (k, part) in to.split("{}").enumerate() {
                if let Some(v) = k.checked_sub(1).and_then(|k| values.get(k)) {
                    out.push_str(self.words.get(*v).map_or(*v, String::as_str));
                }
                out.push_str(part);
            }
            Some(out)
        })
    }

    fn verdict(&self, v: Verdict) -> &str {
        match v {
            Verdict::Pass => &self.pass,
            Verdict::Fail => &self.fail,
            Verdict::NeedsReview => &self.needs_review,
        }
    }
}

/// The values `{}` stands for in `template` when `text` has its shape; a template without `{}`
/// matches only itself.
fn values<'t>(template: &str, text: &'t str) -> Option<Vec<&'t str>> {
    let mut parts = template.split("{}");
    let mut rest = text.strip_prefix(parts.next()?)?;
    let parts: Vec<&str> = parts.collect();
    let Some((last, middle)) = parts.split_last() else {
        return rest.is_empty().then(Vec::new);
    };
    let mut out = Vec::with_capacity(parts.len());
    for literal in middle {
        let at = rest.find(literal)?;
        out.push(&rest[..at]);
        rest = &rest[at + literal.len()..];
    }
    out.push(rest.strip_suffix(last)?);
    Some(out)
}

/// Text made safe inside HTML.
fn esc(text: &str) -> String {
    text.chars()
        .fold(String::with_capacity(text.len()), |mut out, c| {
            match c {
                '&' => out.push_str("&amp;"),
                '<' => out.push_str("&lt;"),
                '>' => out.push_str("&gt;"),
                '"' => out.push_str("&quot;"),
                '\'' => out.push_str("&#39;"),
                c => out.push(c),
            }
            out
        })
}

/// Every file under `dir`, folders included, sorted.
fn files_under(dir: &Path, out: &mut Vec<PathBuf>) {
    let mut entries: Vec<_> = std::fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .collect();
    entries.sort_by_key(std::fs::DirEntry::path);
    for e in entries {
        let path = e.path();
        if e.file_type().is_ok_and(|t| t.is_dir()) {
            files_under(&path, out);
        } else if path.is_file() {
            out.push(path);
        }
    }
}

/// The files the verdicts of `run` rest on, each with the name it is listed by, sorted: each
/// object's evidence folder with everything under it, its findings, verdict, decisions and call
/// logs, and the checklist, rules and register the verdicts were reached with (listed as
/// `config/<file>`).
fn evidence_files(run: &Path, config: &ReviewConfig) -> Vec<(String, PathBuf)> {
    let mut files = Vec::new();
    for id in config.objects(run) {
        if let Some(folder) = config.index_path(run, &id).parent() {
            files_under(folder, &mut files);
        }
        let review = run.join("review").join(&id);
        for name in ["findings.json", "verdict.json", "decisions.json"] {
            files.push(review.join(name));
        }
        files_under(&review.join("calls"), &mut files);
    }
    let mut listed: Vec<(String, PathBuf)> = files
        .into_iter()
        .filter(|p| p.is_file())
        .filter_map(|p| Some((p.strip_prefix(run).ok()?.display().to_string(), p)))
        .collect();
    let configs = [
        Some(&config.checklist),
        Some(&config.rules),
        config.register.as_ref(),
    ];
    for path in configs.into_iter().flatten() {
        let name = path.file_name().unwrap_or_default().to_string_lossy();
        listed.push((format!("config/{name}"), path.clone()));
    }
    listed.sort();
    listed.dedup();
    listed
}

/// `sha256  path` per file, as `sha256sum` writes it.
fn hash_list(files: &[(String, PathBuf)]) -> String {
    files.iter().fold(String::new(), |mut out, (name, path)| {
        let digest = std::fs::read(path).map_or_else(|_| "missing".to_owned(), |b| sha256(&b));
        let _ = writeln!(out, "{digest}  {name}");
        out
    })
}

/// Writes `review/evidence.sha256` and returns its own hash.
///
/// # Errors
///
/// When it cannot be written.
pub fn seal(run: &Path, config: &ReviewConfig) -> Result<String, ReviewError> {
    let list = hash_list(&evidence_files(run, config));
    let path = run.join("review").join("evidence.sha256");
    write_atomic(&path, list.as_bytes()).map_err(|source| ReviewError::Read {
        path: path.display().to_string(),
        source,
    })?;
    Ok(sha256(list.as_bytes()))
}

/// The files that differ from `review/evidence.sha256`: changed, missing or added since it was
/// written; empty when nothing changed.
///
/// # Errors
///
/// When there is no list to check against.
pub fn verify(run: &Path, config: &ReviewConfig) -> Result<Vec<String>, ReviewError> {
    let path = run.join("review").join("evidence.sha256");
    let stored = super::read(&path)?;
    let now = hash_list(&evidence_files(run, config));
    let lines = |text: &str| -> BTreeMap<String, String> {
        text.lines()
            .filter_map(|l| l.split_once("  "))
            .map(|(h, f)| (f.to_owned(), h.to_owned()))
            .collect()
    };
    let (before, after) = (lines(&stored), lines(&now));
    let mut changed: Vec<String> = before
        .iter()
        .filter(|(f, h)| after.get(*f) != Some(*h))
        .map(|(f, _)| f.clone())
        .chain(after.keys().filter(|f| !before.contains_key(*f)).cloned())
        .collect();
    changed.sort();
    changed.dedup();
    Ok(changed)
}

const STYLE: &str = "body{font-family:system-ui,sans-serif;margin:24px;color:#111}\
h1{font-size:20px;margin:0 0 4px}table{border-collapse:collapse;width:100%;margin:8px 0}\
td,th{border:1px solid #999;padding:4px 6px;font-size:12px;vertical-align:top}\
th{background:#eee}.mark{text-align:center;font-weight:bold}.PASS{color:#137a4d}\
.FAIL{color:#b3261e}.NEEDS_REVIEW{color:#a35f00}img{max-height:90px;margin:2px}\
.head td{border:none;padding:2px 12px 2px 0}footer{margin-top:16px;font-size:11px;color:#555}\
.ids{font-family:monospace;font-size:10px;color:#333}\
figure{display:inline-block;margin:2px;text-align:center}figcaption{font:10px monospace}\
@media print{a{color:inherit;text-decoration:none}}";

fn page(title: &str, body: &str, seal: &str, texts: &Texts, lang: Lang) -> String {
    format!(
        "<!doctype html><html lang=\"{}\"><head><meta charset=\"utf-8\"><title>{}</title>\
         <style>{STYLE}</style></head><body>{body}<footer>{} {seal}</footer></body></html>\n",
        lang.code(),
        esc(title),
        esc(&texts.footer)
    )
}

fn class(v: Verdict) -> &'static str {
    match v {
        Verdict::Pass => "PASS",
        Verdict::Fail => "FAIL",
        Verdict::NeedsReview => "NEEDS_REVIEW",
    }
}

/// The register's entry for the object's one readable code: the site's own number and due date.
/// Two different codes name no object, so none then.
#[must_use]
pub fn register_entry<'f>(
    index: Option<&ImageIndex>,
    files: &'f ReviewFiles,
) -> Option<(String, &'f super::register::Entry)> {
    let key = index?.single_key()?;
    let entry = files.register.as_ref()?.lookup(&key)?;
    Some((key, entry))
}

/// The head of a sheet (the object, its tag and type, where, when, by whom) and the label's
/// due date from the register, if the register knows its code.
fn head(
    v: &VerdictFile,
    index: Option<&ImageIndex>,
    files: &ReviewFiles,
    texts: &Texts,
) -> (String, String) {
    let o = &v.outcome;
    let entry = register_entry(index, files);
    let keys = index.map(ImageIndex::readable_keys).unwrap_or_default();
    let tag = match &entry {
        Some((key, e)) => format!("{} ({key})", e.id),
        // Several codes: say so rather than name any one of them.
        None if keys.len() > 1 => format!("{} ({})", keys.join(" / "), texts.conflict),
        None => String::new(),
    };
    let mut body = String::new();
    let _ = write!(
        body,
        "<h1>{}</h1><p>{}</p><table class=\"head\"><tr><td><b>{}</b> {}</td><td><b>{}</b> {}</td>\
         <td><b>{}</b> {}</td></tr><tr><td><b>{}</b> {}</td><td><b>{}</b> {}</td></tr></table>",
        esc(&texts.title),
        esc(&texts.company),
        esc(&v.object),
        esc(&tag),
        esc(&texts.type_label),
        esc(confirmed_type(o).unwrap_or("?")),
        esc(&texts.place),
        index.and_then(|i| i.pose).map_or_else(
            || "?".to_owned(),
            |[x, y, _, _]| format!("x {x:.2} m, y {y:.2} m")
        ),
        esc(&texts.date),
        esc(&v.today),
        esc(&texts.inspector),
        esc(&o.decided_by.as_ref().map_or_else(
            || texts.robot.clone(),
            |by| format!("{}, {by}", texts.robot)
        )),
    );
    let due = entry
        .as_ref()
        .and_then(|(_, e)| e.next_inspection.as_deref())
        .map_or_else(String::new, |d| format!("{}: {d}", texts.next_due));
    (body, due)
}

/// The checklist table, and the checks the robot does not do (to be done by hand).
fn rows(
    o: &super::rules::Outcome,
    files: &ReviewFiles,
    (texts, lang): (&Texts, Lang),
    frames_at: &dyn Fn(&str) -> Option<String>,
) -> (String, Vec<String>) {
    let mut body = String::new();
    let _ = write!(
        body,
        "<table><tr><th>{}</th><th>{}</th><th>{}</th><th>{}</th><th>{}</th><th>{}</th><th>{}</th></tr>",
        esc(&texts.number),
        esc(&texts.check),
        esc(&texts.in_order),
        esc(&texts.not_in_order),
        esc(&texts.not_checked),
        esc(&texts.remark),
        esc(&texts.evidence)
    );
    let by_item: BTreeMap<&str, &Criterion> =
        o.criteria.iter().map(|c| (c.item.as_str(), c)).collect();
    let mut by_hand = Vec::new();
    for item in &files.checklist.items {
        let Some(c) = by_item.get(item.id.as_str()) else {
            continue;
        };
        let text = if lang == Lang::De { &item.de } else { &item.en };
        if c.state == State::NotInspected {
            by_hand.push(text.clone());
            continue;
        }
        let mark = |on: bool| if on { "X" } else { "" };
        // The first photo, and every evidence id the finding rests on, printed.
        let mut thumb =
            c.evidence
                .first()
                .and_then(|id| frames_at(id))
                .map_or_else(String::new, |src| {
                    format!(
                        "<img src=\"{}\" alt=\"{}\">",
                        esc(&src),
                        esc(&c.evidence[0])
                    )
                });
        if !c.evidence.is_empty() {
            let _ = write!(
                thumb,
                "<div class=\"ids\">{}</div>",
                esc(&c.evidence.join(", "))
            );
        }
        let _ = write!(
            body,
            "<tr><td>{}</td><td>{}</td><td class=\"mark\">{}</td><td class=\"mark\">{}</td>\
             <td class=\"mark\">{}</td><td>{}</td><td>{thumb}</td></tr>",
            esc(&item.reference),
            esc(text),
            mark(c.state == State::Ok || c.state == State::NotApplicable),
            mark(c.state == State::Defect),
            mark(c.state == State::Uncertain),
            esc(&texts.say(&c.reason, &files.checklist.items, lang))
        );
    }
    body.push_str("</table>");
    (body, by_hand)
}

/// One object's sheet.
fn sheet(
    v: &VerdictFile,
    index: Option<&ImageIndex>,
    files: &ReviewFiles,
    (texts, lang, seal): (&Texts, Lang, &str),
    frames_at: &dyn Fn(&str) -> Option<String>,
) -> String {
    let o = &v.outcome;
    let (mut body, due) = head(v, index, files, texts);
    let (table, by_hand) = rows(o, files, (texts, lang), frames_at);
    body.push_str(&table);
    let _ = write!(
        body,
        "<h2>{}</h2><p>{}</p><p>{}</p><p>{}</p>",
        esc(&texts.label),
        esc(&texts.say(&o.label_present.reason, &files.checklist.items, lang)),
        esc(&texts.say(&o.label_in_date.reason, &files.checklist.items, lang)),
        esc(&due)
    );
    // The frames the label's codes were read in, so the label too rests on named evidence.
    let read: Vec<String> = index
        .into_iter()
        .flat_map(|i| i.codes.iter())
        .filter(|c| c.readable)
        .map(|c| {
            format!(
                "{} {}",
                super::register::code_key(&c.kind, c.id, &c.payload),
                c.frame
            )
        })
        .collect();
    if !read.is_empty() {
        let _ = write!(body, "<p class=\"ids\">{}</p>", esc(&read.join(", ")));
    }
    let _ = write!(
        body,
        "<h2>{}: <span class=\"{}\">{}</span></h2><ul>",
        esc(&texts.result),
        class(o.final_verdict),
        esc(texts.verdict(o.final_verdict))
    );
    for line in o.reasons.iter().chain(o.unmet.iter().map(|u| &u.sentence)) {
        let line = texts.say(line, &files.checklist.items, lang);
        let _ = write!(body, "<li>{}</li>", esc(&line));
    }
    body.push_str("</ul>");
    if !by_hand.is_empty() {
        let _ = write!(body, "<h2>{}</h2><ul>", esc(&texts.not_inspected));
        for text in &by_hand {
            let _ = write!(body, "<li>{}</li>", esc(text));
        }
        body.push_str("</ul>");
    }
    let unseen = index.map(ImageIndex::unseen).unwrap_or_default();
    if !unseen.is_empty() {
        let _ = write!(body, "<h2>{}</h2><ul>", esc(&texts.unseen));
        for line in &unseen {
            let line = texts.say(line, &files.checklist.items, lang);
            let _ = write!(body, "<li>{}</li>", esc(&line));
        }
        body.push_str("</ul>");
    }
    if let Some(index) = index {
        let _ = write!(body, "<h2>{}</h2><p>", esc(&texts.evidence));
        for f in &index.frames {
            if let Some(src) = frames_at(&f.id) {
                let _ = write!(
                    body,
                    "<figure><img src=\"{}\" title=\"{} {} {} {}\" alt=\"{}\">\
                     <figcaption>{}</figcaption></figure>",
                    esc(&src),
                    esc(&f.id),
                    f.side.name(),
                    esc(&f.posture),
                    esc(&f.camera),
                    esc(&f.id),
                    esc(&f.id)
                );
            }
        }
        body.push_str("</p>");
    }
    page(
        &format!("{} {}", texts.title, v.object),
        &body,
        seal,
        texts,
        lang,
    )
}

/// The form's own style: A4 pages, the object's data portrait and the rest landscape, as printed.
const FORM_STYLE: &str = "@page{size:A4;margin:12mm}section{break-after:page}\
table.form{border-collapse:collapse;width:100%;margin:6px 0}\
table.form td,table.form th{border:1px solid #000;padding:3px 6px;font-size:11px;\
vertical-align:top;text-align:left}tr.grp td{background:#d9d9d9;font-weight:bold}\
td.mk{text-align:center;font-size:15px;width:16mm}td.photo{width:60mm}\
td.photo img{height:24mm;margin-right:2px}\
span.box{display:inline-block;width:10px;height:10px;border:1px solid #000;margin:0 4px 0 10px;\
font-size:9px;line-height:10px;text-align:center;vertical-align:middle}\
p.basis,p.note{font-size:10px;color:#333}";

fn form_page(title: &str, body: &str, seal: &str, texts: &Texts, lang: Lang) -> String {
    format!(
        "<!doctype html><html lang=\"{}\"><head><meta charset=\"utf-8\"><title>{}</title>\
         <style>{STYLE}{FORM_STYLE}</style></head><body>{body}<footer>{} {seal}</footer></body>\
         </html>\n",
        lang.code(),
        esc(title),
        esc(&texts.footer)
    )
}

/// The type both models named, when nothing left it unconfirmed.
#[must_use]
pub fn confirmed_type(o: &super::rules::Outcome) -> Option<&str> {
    o.agreed_type
        .as_deref()
        .filter(|_| o.unmet.iter().all(|u| u.key != "type"))
}

/// A field of the object's data as written rather than ticked: its value and a note on how sure
/// or where from, none when nothing is known. The label reading comes first, then the review and
/// the register. The printed form and the window's both draw this.
#[must_use]
pub fn field_text<'t>(
    f: &form::Field,
    v: &VerdictFile,
    index: Option<&ImageIndex>,
    label: &BTreeMap<String, LabelValue>,
    entry: Option<&(String, &super::register::Entry)>,
    texts: &'t Texts,
) -> Option<(String, Option<&'t str>)> {
    let read = |key: &str| -> Option<(String, Option<&'t str>)> {
        let l = label.get(key)?;
        let note = match l.status.as_str() {
            "confirmed" => None,
            "conflict" => Some(texts.conflict.as_str()),
            "matched" => Some(texts.matched_model.as_str()),
            _ => Some(texts.one_source.as_str()),
        };
        Some((l.value.clone(), note))
    };
    match f.from.as_str() {
        "place" => index.and_then(|i| i.pose).map(|[x, y, _, _]| {
            (
                format!("x {x:.2} m, y {y:.2} m"),
                Some(texts.place.as_str()),
            )
        }),
        "operator" => Some((
            v.outcome.decided_by.as_ref().map_or_else(
                || texts.robot.clone(),
                |by| format!("{}, {by}", texts.robot),
            ),
            None,
        )),
        "next_due" => read("next_due").or_else(|| {
            let due = entry?.1.next_inspection.clone()?;
            Some((due, None))
        }),
        "none" => Some((String::new(), None)),
        from => from.strip_prefix("label.").and_then(|key| {
            read(key).or_else(|| {
                // The site's own number from the register, when a code named the object.
                (key == "inventory")
                    .then(|| entry.map(|(code, e)| (format!("{} ({code})", e.id), None)))
                    .flatten()
            })
        }),
    }
}

/// A field of the object's data as printed: its boxes, one ticked, for a field with choices, else
/// its value with how sure it is.
fn form_value(
    f: &form::Field,
    v: &VerdictFile,
    index: Option<&ImageIndex>,
    label: &BTreeMap<String, LabelValue>,
    entry: Option<&(String, &super::register::Entry)>,
    (texts, lang): (&Texts, Lang),
) -> String {
    if !f.choices.is_empty() {
        let chosen = match f.from.as_str() {
            "type" => confirmed_type(&v.outcome).map(str::to_owned),
            "material" => form::known_material(label),
            _ => None,
        };
        return f
            .choices
            .iter()
            .map(|c| {
                let on = chosen.as_deref() == Some(c.id.as_str());
                let name = if lang == Lang::De { &c.de } else { &c.en };
                format!(
                    "<span class=\"box\">{}</span>{}",
                    if on { "X" } else { "" },
                    esc(name)
                )
            })
            .collect::<Vec<_>>()
            .join(" ");
    }
    match field_text(f, v, index, label, entry, texts) {
        Some((text, note)) => format!(
            "{}{}",
            esc(&text),
            note.map_or_else(String::new, |n| format!(" <i>({})</i>", esc(n)))
        ),
        None => format!("<i>{}</i>", esc(&texts.not_read)),
    }
}

/// An object's label reading with the facts of the library model the localizer named, or of the
/// models it matches by size close enough, where the label did not read them.
fn object_label(
    folder: &Path,
    index: Option<&ImageIndex>,
    v: &VerdictFile,
    library: &[models::ModelEntry],
    config: &ReviewConfig,
) -> BTreeMap<String, LabelValue> {
    let matched = models::object_facts(
        library,
        index
            .and_then(|i| i.matched_model.as_ref())
            .map(|m| m.name.as_str()),
        index.and_then(|i| i.size),
        v.outcome.agreed_type.as_deref(),
        config.match_max_error,
        config.match_margin,
    );
    form::with_model(
        form::label_reading(&folder.with_file_name("label.json")),
        matched.as_ref(),
    )
}

/// The inputs every page of a form sheet reads.
struct Sheet<'a> {
    form: &'a Form,
    v: &'a VerdictFile,
    index: Option<&'a ImageIndex>,
    label: &'a BTreeMap<String, LabelValue>,
    entry: Option<(String, &'a super::register::Entry)>,
    items: &'a [Item],
    texts: &'a Texts,
    lang: Lang,
    frames_at: &'a dyn Fn(&str) -> Option<String>,
}

/// One object's sheet on the profile's form, as a page body: the object's data, the criteria with
/// a mark, the reason and a photo per row, then the result with the remarks and the evidence.
fn form_sheet(
    form: &Form,
    v: &VerdictFile,
    (index, label): (Option<&ImageIndex>, &BTreeMap<String, LabelValue>),
    files: &ReviewFiles,
    (texts, lang): (&Texts, Lang),
    frames_at: &dyn Fn(&str) -> Option<String>,
) -> String {
    let filled = form::fill(form, &v.outcome, form::known_material(label).as_deref());
    let s = Sheet {
        form,
        v,
        index,
        label,
        entry: register_entry(index, files),
        items: &files.checklist.items,
        texts,
        lang,
        frames_at,
    };
    format!(
        "{}{}{}",
        data_page(&s),
        criteria_page(&s, &filled),
        result_page(&s, &filled)
    )
}

/// The form's first page: the object's data.
fn data_page(s: &Sheet<'_>) -> String {
    let (form, v, texts, lang) = (s.form, s.v, s.texts, s.lang);
    let (index, label) = (s.index, s.label);
    let entry = s.entry.as_ref();
    let t = |text: &form::Text| esc(text.get(lang));
    let mut body = String::new();
    let _ = write!(
        body,
        "<section><h1>{}</h1><p class=\"basis\">{}</p><p><b>{}</b> · {} {} · {}</p>\
         <table class=\"form\">",
        t(&form.title),
        t(&form.basis),
        esc(&v.object),
        esc(&texts.date),
        esc(&v.today),
        esc(&texts.company)
    );
    for f in &form.field {
        let name = if lang == Lang::De { &f.de } else { &f.en };
        let _ = write!(
            body,
            "<tr><th>{}</th><td>{}</td></tr>",
            esc(name),
            form_value(f, v, index, label, entry, (texts, lang))
        );
    }
    body.push_str("</table></section>");
    body
}

/// The form's criteria: a mark, the reason and a photo per row, and the marks' legend.
fn criteria_page(s: &Sheet<'_>, filled: &form::Filled) -> String {
    let (form, v, texts, lang, items, frames_at) =
        (s.form, s.v, s.texts, s.lang, s.items, s.frames_at);
    let mut body = String::new();
    let _ = write!(
        body,
        "<section><table class=\"form\"><tr><th>{}</th><th>{} {}</th><th>{}</th>\
         <th>{}</th></tr>",
        esc(&texts.check),
        esc(&texts.this_inspection),
        esc(&v.today),
        esc(&texts.remark),
        esc(&texts.evidence)
    );
    for (group, rows) in form.group.iter().zip(&filled.groups) {
        let _ = write!(body, "<tr class=\"grp\"><td colspan=\"4\">{}</td></tr>", {
            esc(if lang == Lang::De {
                &group.de
            } else {
                &group.en
            })
        });
        for (row, filled) in group.rows.iter().zip(rows) {
            let mut reasons: Vec<String> = Vec::new();
            if filled.state != RowState::Ok {
                for (_, reason) in &filled.reasons {
                    let said = texts.say(reason, items, lang);
                    if !reasons.contains(&said) {
                        reasons.push(said);
                    }
                }
            }
            let photo = filled
                .evidence
                .first()
                .and_then(|id| frames_at(id))
                .map_or_else(String::new, |src| {
                    format!(
                        "<img src=\"{}\" alt=\"{}\"><div class=\"ids\">{}</div>",
                        esc(&src),
                        esc(&filled.evidence[0]),
                        esc(&shown_ids(&filled.evidence))
                    )
                });
            let _ = write!(
                body,
                "<tr><td>{}</td><td class=\"mk\">{}</td><td>{}</td><td class=\"photo\">{photo}</td>\
                 </tr>",
                esc(if lang == Lang::De { &row.de } else { &row.en }),
                esc(&form.marks.of(filled.state).mark),
                esc(&reasons.join("; "))
            );
        }
    }
    body.push_str("</table>");
    let legend: Vec<String> = [
        RowState::Ok,
        RowState::Defect,
        RowState::Uncertain,
        RowState::ByHand,
        RowState::NotApplicable,
    ]
    .into_iter()
    .map(|s| {
        let m = form.marks.of(s);
        format!(
            "{} {}",
            esc(&m.mark),
            esc(if lang == Lang::De { &m.de } else { &m.en })
        )
    })
    .collect();
    let _ = write!(
        body,
        "<p class=\"note\"><b>{}:</b> {}</p></section>",
        esc(&texts.legend),
        legend.join(" · ")
    );
    body
}

/// The form's result: one of its three boxes or the fourth line for a person, the remarks, the
/// next inspection, the date and every photo.
fn result_page(s: &Sheet<'_>, filled: &form::Filled) -> String {
    let (form, v, texts, lang, items, frames_at) =
        (s.form, s.v, s.texts, s.lang, s.items, s.frames_at);
    let (index, label) = (s.index, s.label);
    let entry = s.entry.as_ref();
    let o = &v.outcome;
    let t = |text: &form::Text| esc(text.get(lang));
    let mut body = String::new();
    // The result: one of the form's three boxes, or the fourth line for a person.
    let tick = |r: FormResult| if filled.result == r { "X" } else { "" };
    let out = &form.outcome;
    let _ = write!(
        body,
        "<section><table class=\"form\"><tr class=\"grp\"><td colspan=\"2\">{}</td>\
         </tr><tr><td>{}</td><td class=\"mk\">{}</td></tr><tr><td>{}</td><td class=\"mk\">{}</td>\
         </tr><tr><td>{}</td><td class=\"mk\">{}</td></tr><tr><td><b>{}</b></td>\
         <td class=\"mk\">{}</td></tr>",
        t(&out.heading),
        t(&out.ok),
        tick(FormResult::Ok),
        t(&out.repair),
        tick(FormResult::Repair),
        t(&out.take_out_now),
        tick(FormResult::TakeOut),
        t(&out.needs_review),
        tick(FormResult::NeedsReview)
    );
    let mut remarks = remark_lines(o, filled, items, (texts, lang));
    let open = filled
        .groups
        .iter()
        .flatten()
        .filter(|r| r.state == RowState::Uncertain)
        .count();
    if open > 0 {
        remarks.push(out.open_rows.get(lang).replace("{}", &open.to_string()));
    }
    if filled.by_hand {
        remarks.push(out.by_hand_note.get(lang).to_owned());
    }
    let next_due = form
        .field
        .iter()
        .find(|f| f.from == "next_due")
        .map_or_else(String::new, |f| {
            form_value(f, v, index, label, entry, (texts, lang))
        });
    let _ = write!(
        body,
        "<tr><td>{}</td><td>{next_due}</td></tr><tr><td>{}</td><td>{}</td></tr></table>\
         <h2>{}</h2><ul>",
        t(&out.next_due),
        t(&out.checked_on),
        esc(&v.today),
        t(&out.remarks)
    );
    for r in &remarks {
        let _ = write!(body, "<li>{}</li>", esc(r));
    }
    body.push_str("</ul>");
    if let Some(index) = index {
        let _ = write!(body, "<h2>{}</h2><p>", esc(&texts.evidence));
        for f in &index.frames {
            if let Some(src) = frames_at(&f.id) {
                let _ = write!(
                    body,
                    "<figure><img src=\"{}\" alt=\"{}\"><figcaption>{}</figcaption></figure>",
                    esc(&src),
                    esc(&f.id),
                    esc(&f.id)
                );
            }
        }
        body.push_str("</p>");
    }
    body.push_str("</section>");
    body
}

/// The remarks a result carries: the items on no row that did not hold, the rules' reasons and
/// what the verdict still lacks (a `NEEDS_REVIEW` says why), each once.
#[must_use]
pub fn remark_lines(
    o: &super::rules::Outcome,
    filled: &form::Filled,
    items: &[Item],
    (texts, lang): (&Texts, Lang),
) -> Vec<String> {
    let mut remarks: Vec<String> = filled
        .uncovered
        .iter()
        .map(|(item, reason)| texts.say(&format!("{item}: {reason}"), items, lang))
        .collect();
    let said = o
        .reasons
        .iter()
        .chain(o.unmet.iter().map(|u| &u.sentence))
        .map(|line| texts.say(line, items, lang));
    for line in said {
        if !remarks.contains(&line) {
            remarks.push(line);
        }
    }
    remarks
}

/// The first three ids of a row's evidence, and how many more there are.
fn shown_ids(ids: &[String]) -> String {
    let mut text = ids.iter().take(3).cloned().collect::<Vec<_>>().join(", ");
    if ids.len() > 3 {
        let _ = write!(text, " +{}", ids.len() - 3);
    }
    text
}

/// Prints `html` to `pdf` with `weasyprint` when it is installed; false when it is not, or fails.
/// A PDF from an earlier export or a failed print is removed, so none is left that does not match
/// the sheet; a failure of an installed `weasyprint` is logged.
fn print_pdf(html: &Path, pdf: &Path) -> bool {
    let _ = std::fs::remove_file(pdf);
    let printed = std::process::Command::new("weasyprint")
        .arg(html)
        .arg(pdf)
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null())
        .status();
    match printed {
        Ok(status) if status.success() => true,
        Ok(status) => {
            tracing::warn!(pdf = %pdf.display(), %status, "weasyprint failed: no PDF written");
            let _ = std::fs::remove_file(pdf);
            false
        }
        Err(e) => {
            if e.kind() != std::io::ErrorKind::NotFound {
                tracing::warn!(pdf = %pdf.display(), error = %e, "weasyprint did not run");
            }
            false
        }
    }
}

/// A new, empty folder beside `out` to write an export into.
fn staging(out: &Path) -> Result<PathBuf, ReviewError> {
    let mut name = out.file_name().unwrap_or_default().to_os_string();
    name.push(".new");
    let tmp = out.with_file_name(name);
    let read = |source| ReviewError::Read {
        path: tmp.display().to_string(),
        source,
    };
    if tmp.exists() {
        std::fs::remove_dir_all(&tmp).map_err(read)?;
    }
    std::fs::create_dir_all(&tmp).map_err(read)?;
    Ok(tmp)
}

/// Replaces `out` by the finished export `tmp`, so no sheet or PDF of an earlier export stays.
fn publish(tmp: &Path, out: &Path) -> Result<(), ReviewError> {
    let read = |source| ReviewError::Read {
        path: out.display().to_string(),
        source,
    };
    if out.exists() {
        std::fs::remove_dir_all(out).map_err(read)?;
    }
    std::fs::rename(tmp, out).map_err(read)
}

/// Writes the protocol of `run` in `lang` to `<run>/review/protocol-<lang>/` (`index.html` and a
/// sheet per reviewed object; with a form, `all.html` with every sheet, and PDFs of the sheets and
/// of `all.html` where `weasyprint` is installed), sealing the evidence first; returns the site
/// page's path.
///
/// # Errors
///
/// When a file cannot be read or written.
pub fn export(
    run: &Path,
    config: &ReviewConfig,
    files: &ReviewFiles,
    lang: Lang,
) -> Result<PathBuf, ReviewError> {
    let texts = Texts::load(config, lang)?;
    let seal = seal(run, config)?;
    let library = config
        .models
        .as_deref()
        .map(models::load)
        .unwrap_or_default();
    let target = run.join("review").join(format!("protocol-{}", lang.code()));
    let out = staging(&target)?;
    let write = |name: &str, text: &str| {
        let path = out.join(name);
        write_atomic(&path, text.as_bytes()).map_err(|source| ReviewError::Read {
            path: path.display().to_string(),
            source,
        })
    };
    let site = Site::gather(run, config);
    let mut rows = String::new();
    // Every form sheet's body, for `all.html`.
    let mut all = String::new();
    for o in &site.objects {
        let why = o
            .reasons
            .first()
            .or_else(|| o.unmet.first())
            .map(|line| texts.say(line, &files.checklist.items, lang))
            .unwrap_or_default();
        // The site row says when a verdict stands no more (re-reviewed, or its files changed).
        let text = (!o.unreviewed)
            .then(|| {
                std::fs::read_to_string(run.join("review").join(&o.object).join("verdict.json"))
                    .ok()
            })
            .flatten();
        let Some(v) = text.and_then(|t| serde_json::from_str::<VerdictFile>(&t).ok()) else {
            // Listed without a sheet: a found object is never left off the protocol.
            rows.push_str(&row_without_sheet(o, files, (&texts, lang)));
            continue;
        };
        let index = ImageIndex::load(&config.index_path(run, &o.object)).ok();
        let folder = config.index_path(run, &o.object);
        let frames_at = |id: &str| -> Option<String> {
            let frame = index.as_ref()?.frame(id)?;
            let file = folder.parent()?.join(&frame.file);
            // The sheets sit two folders below the run.
            Some(format!("../../{}", file.strip_prefix(run).ok()?.display()))
        };
        let name = format!("{}.html", o.object);
        if let Some(form) = &files.form {
            let label = object_label(&folder, index.as_ref(), &v, &library, config);
            let body = form_sheet(
                form,
                &v,
                (index.as_ref(), &label),
                files,
                (&texts, lang),
                &frames_at,
            );
            let title = format!("{} {}", texts.title, v.object);
            write(&name, &form_page(&title, &body, &seal, &texts, lang))?;
            all.push_str(&body);
            print_pdf(&out.join(&name), &out.join(format!("{}.pdf", o.object)));
            continue_rows(&mut rows, o, &texts, &why);
            continue;
        }
        write(
            &name,
            &sheet(&v, index.as_ref(), files, (&texts, lang, &seal), &frames_at),
        )?;
        continue_rows(&mut rows, o, &texts, &why);
    }
    let body = format!(
        "<h1>{}</h1><p>{}</p><table><tr><th></th><th>{}</th><th>{}</th></tr>{rows}</table>",
        esc(&texts.site_title),
        esc(&texts.company),
        esc(&texts.result),
        esc(&texts.remark)
    );
    write(
        "index.html",
        &page(&texts.site_title, &body, &seal, &texts, lang),
    )?;
    if files.form.is_some() {
        let body = format!("<section>{body}</section>{all}");
        write(
            "all.html",
            &form_page(&texts.site_title, &body, &seal, &texts, lang),
        )?;
        let pdf = out.join(format!("protocol-{}.pdf", lang.code()));
        print_pdf(&out.join("all.html"), &pdf);
    }
    publish(&out, &target)?;
    Ok(target.join("index.html"))
}

/// The site page's row of an object with no sheet, with every remark (why it has no verdict, then
/// each view the patrol could not take).
fn row_without_sheet(
    o: &super::store::SiteObject,
    files: &ReviewFiles,
    (texts, lang): (&Texts, Lang),
) -> String {
    let remarks: Vec<String> = o
        .reasons
        .iter()
        .chain(&o.unmet)
        .map(|line| esc(&texts.say(line, &files.checklist.items, lang)))
        .collect();
    format!(
        "<tr><td>{}</td><td class=\"{}\">{}</td><td>{}</td></tr>",
        esc(&o.object),
        class(o.final_verdict),
        esc(texts.verdict(o.final_verdict)),
        remarks.join("<br>")
    )
}

/// The site page's row of a reviewed object, linking its sheet.
fn continue_rows(rows: &mut String, o: &super::store::SiteObject, texts: &Texts, why: &str) {
    let _ = write!(
        rows,
        "<tr><td><a href=\"{0}.html\">{0}</a></td><td class=\"{1}\">{2}</td><td>{3}</td></tr>",
        esc(&o.object),
        class(o.final_verdict),
        esc(texts.verdict(o.final_verdict)),
        esc(why)
    );
}

#[cfg(test)]
mod tests {
    use super::super::rules::Unmet;
    use super::super::store;
    use super::*;

    #[test]
    fn reasons_are_said_in_the_sheets_language() {
        let texts: Texts = toml::from_str(
            r#"
            [reasons]
            "its {} part was seen ok in {} of {} image sets" = "Bereich {}: {} von {} Bildsätzen"
            "{} was only {} sure" = "{}: nur {} Sicherheit"
            "lying" = "liegt am Boden"
            "defect, decided by {}" = "Mangel, festgestellt von {}"
            "Read {}." = "Gelesen: {}."
            [words]
            bottom = "unten"
            "#,
        )
        .unwrap();
        let items: Vec<Item> = vec![
            toml::from_str(
                r#"
            id = "feet"
            ref = "1"
            part = "Füße"
            de = "Füße da"
            en = "Feet there"
            applies_to = ["all"]
            bands = ["bottom"]
            sides_required = 1
            photo = "yes"
            mandatory = true
            review_question = "?"
            "#,
            )
            .unwrap(),
        ];
        let say = |line: &str| texts.say(line, &items, Lang::De);
        assert_eq!(
            say("its bottom part was seen ok in 1 of 2 image sets"),
            "Bereich unten: 1 von 2 Bildsätzen"
        );
        assert_eq!(say("lying"), "liegt am Boden");
        assert_eq!(say("lying down"), "lying down");
        assert_eq!(say("Read apriltag:18."), "Gelesen: apriltag:18.");
        assert_eq!(
            say("feet: defect, decided by Ana (bent)"),
            "Füße da: Mangel, festgestellt von Ana (bent)"
        );
        // A model's own words stay as it gave them, under the item's text.
        assert_eq!(
            say("Feet there: rubber worn off"),
            "Füße da: rubber worn off"
        );
        assert_eq!(
            say("Feet there: haiku was only low sure"),
            "Füße da: haiku: nur low Sicherheit"
        );
        assert_eq!(Texts::default().say("lying", &items, Lang::En), "lying");
        assert_eq!(values("a {} b {}", "a 1 b 2"), Some(vec!["1", "2"]));
        assert_eq!(values("a {} b", "a 1 c"), None);
    }

    #[test]
    fn html_is_escaped_and_a_changed_byte_fails_the_check() {
        assert_eq!(
            esc("<a href=\"x\">&'"),
            "&lt;a href=&quot;x&quot;&gt;&amp;&#39;"
        );
        let run = std::env::temp_dir().join(format!("review-protocol-{}", std::process::id()));
        let folder = run.join("evidence/L1");
        std::fs::create_dir_all(&folder).unwrap();
        std::fs::create_dir_all(run.join("review/L1")).unwrap();
        std::fs::write(folder.join("001.jpg"), b"frame").unwrap();
        std::fs::write(folder.join("index.json"), b"{}").unwrap();
        std::fs::write(run.join("review/L1/verdict.json"), b"{}").unwrap();
        let config: ReviewConfig =
            toml::from_str("runs = \"/r\"\nchecklist = \"c\"\nrules = \"r\"\nprompts = \"p\"")
                .unwrap();
        let first = seal(&run, &config).unwrap();
        assert!(verify(&run, &config).unwrap().is_empty());
        std::fs::write(folder.join("001.jpg"), b"Frame").unwrap();
        assert_eq!(verify(&run, &config).unwrap(), ["evidence/L1/001.jpg"]);
        std::fs::write(folder.join("002.jpg"), b"new").unwrap();
        assert_eq!(
            verify(&run, &config).unwrap(),
            ["evidence/L1/001.jpg", "evidence/L1/002.jpg"]
        );
        assert_ne!(seal(&run, &config).unwrap(), first);
        std::fs::remove_dir_all(run).unwrap();
    }

    #[test]
    fn a_written_field_carries_a_note_unless_confirmed() {
        let v = store::tests::passing(Vec::new());
        let texts = Texts::default();
        let field = |from: &str| -> form::Field {
            serde_json::from_value(
                serde_json::json!({ "id": "f", "from": from, "de": "d", "en": "e" }),
            )
            .unwrap()
        };
        let label = |status: &str| {
            BTreeMap::from([(
                "make".to_owned(),
                LabelValue {
                    value: "Acme".to_owned(),
                    status: status.to_owned(),
                    sources: Vec::new(),
                    evidence: Vec::new(),
                },
            )])
        };
        let text =
            |status: &str| field_text(&field("label.make"), &v, None, &label(status), None, &texts);
        assert_eq!(text("confirmed"), Some(("Acme".to_owned(), None)));
        assert_eq!(
            text("conflict"),
            Some(("Acme".to_owned(), Some(texts.conflict.as_str())))
        );
        assert_eq!(
            field_text(
                &field("label.model"),
                &v,
                None,
                &label("confirmed"),
                None,
                &texts
            ),
            None
        );
    }

    #[test]
    fn a_form_says_what_is_unmet_and_ticks_only_a_confirmed_type() {
        let mut v = store::tests::passing(Vec::new());
        v.outcome.agreed_type = Some("stehleiter".to_owned());
        assert_eq!(confirmed_type(&v.outcome), Some("stehleiter"));
        v.outcome.unmet = vec![Unmet {
            key: "type".to_owned(),
            sentence: "The second model did not confirm the type (stehleiter).".to_owned(),
        }];
        assert_eq!(confirmed_type(&v.outcome), None);
        let filled = form::Filled {
            groups: Vec::new(),
            result: FormResult::NeedsReview,
            uncovered: Vec::new(),
            by_hand: false,
        };
        let remarks = remark_lines(&v.outcome, &filled, &[], (&Texts::default(), Lang::En));
        assert_eq!(remarks, [v.outcome.unmet[0].sentence.clone()]);
    }

    #[test]
    fn an_export_leaves_no_sheet_or_pdf_of_an_earlier_one() {
        let dir = tempfile::tempdir().unwrap();
        let out = dir.path().join("protocol-en");
        std::fs::create_dir_all(&out).unwrap();
        std::fs::write(out.join("L9.html"), b"old").unwrap();
        std::fs::write(out.join("L9.pdf"), b"old").unwrap();
        let tmp = staging(&out).unwrap();
        std::fs::write(tmp.join("L1.html"), b"new").unwrap();
        publish(&tmp, &out).unwrap();
        assert_eq!(std::fs::read(out.join("L1.html")).unwrap(), b"new");
        assert!(!out.join("L9.html").exists() && !out.join("L9.pdf").exists());
        // A print that cannot happen (or fails) leaves no earlier PDF behind.
        let pdf = dir.path().join("a.pdf");
        std::fs::write(&pdf, b"old").unwrap();
        assert!(!print_pdf(&dir.path().join("missing.html"), &pdf));
        assert!(!pdf.exists());
    }

    #[test]
    fn the_seal_covers_subfolders_call_logs_and_the_review_files() {
        let dir = tempfile::tempdir().unwrap();
        let run = dir.path();
        let rules = run.join("rules.toml");
        std::fs::write(&rules, b"r").unwrap();
        let config: ReviewConfig = toml::from_str(&format!(
            "runs = \"/r\"\nchecklist = \"c\"\nrules = \"{}\"\nprompts = \"p\"",
            rules.display()
        ))
        .unwrap();
        std::fs::create_dir_all(run.join("evidence/L1/depth")).unwrap();
        std::fs::write(run.join("evidence/L1/index.json"), b"{}").unwrap();
        std::fs::write(run.join("evidence/L1/depth/001.png"), b"d").unwrap();
        std::fs::create_dir_all(run.join("review/L1/calls")).unwrap();
        std::fs::write(run.join("review/L1/calls/001.json"), b"{}").unwrap();
        seal(run, &config).unwrap();
        let listed = std::fs::read_to_string(run.join("review/evidence.sha256")).unwrap();
        for name in [
            "evidence/L1/depth/001.png",
            "review/L1/calls/001.json",
            "config/rules.toml",
        ] {
            assert!(listed.contains(name), "{name} missing from {listed}");
        }
        std::fs::write(run.join("evidence/L1/depth/001.png"), b"D").unwrap();
        assert_eq!(verify(run, &config).unwrap(), ["evidence/L1/depth/001.png"]);
    }
}
