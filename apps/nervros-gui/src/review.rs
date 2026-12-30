//! The review in the window: the Review tab (the newest run's objects with their verdicts) and
//! an object's page in place of the 3D view (why it is not a PASS, the checklist, the label,
//! every frame by side and posture, and the model calls). Everything is read from the run's
//! files, so a review run from the command line, or a recorded run, shows the same.

use std::collections::{BTreeMap, HashMap};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

mod form;

use nervros_core::profile::Profile;
use nervros_core::review::index::{Frame, ImageIndex};
use nervros_core::review::protocol::{self, Lang};
use nervros_core::review::rules::{Criterion, State, Verdict};
use nervros_core::review::rules::{Decision, DecisionKind};
use nervros_core::review::store::{
    ObjectDir, ReviewEvent, Site, SiteObject, StepState, VerdictFile,
};
use nervros_core::review::{ReviewConfig, ReviewFiles};
use nervros_ros::RobotPort;
use rerun::external::egui;
use rerun::external::egui::{Color32, CornerRadius, RichText, Stroke};
use serde_json::Value;

use crate::chat::Action;
use crate::kit::{Boxed, Group, Tile, Tone};
use crate::{icons, kit, theme};

/// How often the open run's files are read again, so a review run elsewhere shows up.
const REREAD: Duration = Duration::from_secs(2);
/// Thumbnails kept decoded; past this, those not shown for `REREAD` are dropped.
const THUMBS: usize = 96;

/// What the operator says to the agent to review `object` of `run`, which names the run so the
/// review does not land in whichever run is newest by then.
fn review_request(noun: &str, object: &str, run: &Path, again: bool) -> String {
    let name = run
        .file_name()
        .map_or_else(String::new, |n| n.to_string_lossy().into_owned());
    let again = if again { " again" } else { "" };
    format!("Review {noun} {object}{again} in run {name}")
}

/// The object whose verdict pin in `site` is number `k`.
fn object_of_pin(site: &Site, k: usize) -> Option<String> {
    nervros_core::review::live::pin_ids(site)
        .into_iter()
        .find_map(|(object, id)| (id == k).then(|| object.to_owned()))
}

/// The progress line: found on the map when the objects topic said, inspected (with an image
/// index) and reviewed.
fn tally(found: Option<usize>, inspected: usize, reviewed: usize) -> String {
    let done = format!("{inspected} inspected, {reviewed} reviewed");
    match found {
        Some(n) => format!("{n} found, {done}"),
        None => done,
    }
}

/// The pin number of the review pin an entity path draws: the viewer puts a marker layer's
/// markers at `world/layers/<layer>/<namespace>/<id>`; the review's pins are namespaces `verdict`
/// and `verdict_text` (id k, the object's `pin_id`) and `defect` and `defect_text` (id 100 k + n).
pub(crate) fn pin_number(path: &str) -> Option<usize> {
    let mut parts = path.trim_start_matches('/').split('/');
    let (Some("world"), Some("layers"), Some(_), Some(ns), Some(k)) = (
        parts.next(),
        parts.next(),
        parts.next(),
        parts.next(),
        parts.next(),
    ) else {
        return None;
    };
    let k: usize = k.parse().ok()?;
    match ns {
        "verdict" | "verdict_text" => Some(k),
        // A defect's marker is numbered 100 k + n for object k.
        "defect" | "defect_text" => Some(k / 100),
        _ => None,
    }
}

/// A verdict's colour.
pub(crate) fn colour(v: Verdict) -> Color32 {
    match v {
        Verdict::Pass => theme::good(),
        Verdict::Fail => theme::bad(),
        Verdict::NeedsReview => theme::warn(),
    }
}

/// A verdict's tone.
pub(crate) fn tone(v: Verdict) -> crate::kit::Tone {
    match v {
        Verdict::Pass => crate::kit::Tone::Good,
        Verdict::Fail => crate::kit::Tone::Bad,
        Verdict::NeedsReview => crate::kit::Tone::Warn,
    }
}

/// A verdict's word.
pub(crate) fn word(v: Verdict) -> &'static str {
    match v {
        Verdict::Pass => "PASS",
        Verdict::Fail => "FAIL",
        Verdict::NeedsReview => "NEEDS REVIEW",
    }
}

/// A word in a rounded chip: filled, or outlined (a verdict an operator gave).
pub(crate) fn chip(ui: &mut egui::Ui, text: &str, colour: Color32, filled: bool) -> egui::Response {
    let ink = if filled { theme::pan() } else { colour };
    let galley =
        ui.painter()
            .layout_no_wrap(text.to_owned(), egui::FontId::proportional(11.5), ink);
    let size = galley.size() + egui::vec2(14.0, 6.0);
    let (rect, response) = ui.allocate_exact_size(size, egui::Sense::hover());
    let round = CornerRadius::same(9);
    if filled {
        ui.painter().rect_filled(rect, round, colour);
    } else {
        ui.painter().rect_stroke(
            rect,
            round,
            Stroke::new(1.5, colour),
            egui::StrokeKind::Inside,
        );
    }
    ui.painter()
        .galley(rect.center() - galley.size() / 2.0, galley, ink);
    response
}

/// The verdict chip: "PASS (operator)" outlined when an operator turned it into a pass.
pub(crate) fn verdict_chip(ui: &mut egui::Ui, v: Verdict, by: Option<&str>) -> egui::Response {
    match by {
        Some(by) => chip(ui, &format!("{} ({by})", word(v)), colour(v), false),
        None => chip(ui, word(v), colour(v), true),
    }
}

fn state_chip(ui: &mut egui::Ui, state: State) -> egui::Response {
    let (text, colour) = match state {
        State::Ok => ("OK", theme::good()),
        State::Defect => ("DEFECT", theme::bad()),
        State::Uncertain => ("UNCERTAIN", theme::warn()),
        State::NotApplicable => ("NOT APPLICABLE", theme::faint()),
        State::NotInspected => ("NOT INSPECTED", theme::faint()),
    };
    chip(
        ui,
        text,
        colour,
        state != State::NotApplicable && state != State::NotInspected,
    )
}

/// Decoded thumbnails by file and size, each with when it was last shown (or tried).
#[derive(Default)]
pub(crate) struct Thumbs {
    cache: HashMap<(PathBuf, u32), (Option<egui::TextureHandle>, Instant)>,
}

impl Thumbs {
    /// The file as a texture at most `max_px` on its long side; none when it cannot be read,
    /// tried again after `REREAD` (a frame may still be being written).
    pub(crate) fn get(
        &mut self,
        ctx: &egui::Context,
        path: &Path,
        max_px: u32,
    ) -> Option<egui::TextureHandle> {
        let now = Instant::now();
        let key = (path.to_path_buf(), max_px);
        if let Some((texture, at)) = self.cache.get_mut(&key)
            && (texture.is_some() || at.elapsed() < REREAD)
        {
            if texture.is_some() {
                *at = now;
            }
            return texture.clone();
        }
        if self.cache.len() >= THUMBS {
            self.cache.retain(|_, (_, at)| at.elapsed() < REREAD);
        }
        let texture = thumbnail(ctx, path, max_px);
        self.cache.insert(key, (texture.clone(), now));
        texture
    }
}

/// An image file as a texture at most `max_px` on its long side.
pub(crate) fn thumbnail(
    ctx: &egui::Context,
    path: &Path,
    max_px: u32,
) -> Option<egui::TextureHandle> {
    let image = image::open(path).ok()?.thumbnail(max_px, max_px).to_rgba8();
    let size = [
        usize::try_from(image.width()).ok()?,
        usize::try_from(image.height()).ok()?,
    ];
    let pixels = egui::ColorImage::from_rgba_unmultiplied(size, image.as_raw());
    Some(ctx.load_texture(
        path.display().to_string(),
        pixels,
        egui::TextureOptions::LINEAR,
    ))
}

/// One object's files, for its page.
struct Page {
    object: String,
    verdict: Option<VerdictFile>,
    /// Why there is no verdict to show: not reviewed, or being re-reviewed.
    not_reviewed: Option<String>,
    index: Option<ImageIndex>,
    timeline: Vec<ReviewEvent>,
    /// When the verdict or the image index last changed, so the 3D view's marks follow a review.
    revision: Option<std::time::SystemTime>,
    /// A frame shown large, by its file.
    enlarged: Option<(PathBuf, String)>,
    /// The inspection form's label reading and texts, read when the page opens.
    form: form::FormData,
}

/// The newest run's review, as the window shows it.
pub struct ReviewView {
    config: ReviewConfig,
    run: Option<PathBuf>,
    /// Every run, newest first, for the picker.
    runs: Vec<PathBuf>,
    /// A run the operator picked; none follows the newest.
    picked: Option<PathBuf>,
    /// The objects with an image index, reviewed or not.
    objects: Vec<String>,
    site: Site,
    error: Option<String>,
    read: Option<Instant>,
    page: Option<Page>,
    /// Why the last decision was not kept, shown on the page until the next one.
    decision_error: Option<String>,
    thumbs: Thumbs,
    /// The review's files, for applying the rules again after a decision.
    files: Result<ReviewFiles, String>,
    /// Who decides, written on every decision.
    operator: String,
    /// Where the last protocol went, or why it did not.
    exported: Option<String>,
    /// The export under way, off the window's thread: sealing hashes every evidence file.
    exporting: Option<std::thread::JoinHandle<String>>,
    /// The site report's cards, built once per read of the run's files, not every frame.
    cards: Option<Vec<ReportCard>>,
    /// How many objects `[review] objects` lists now; none before its first message.
    found: Arc<Mutex<Option<usize>>>,
    /// Reads `found`, stopped with the view.
    watcher: Option<tokio::task::JoinHandle<()>>,
    /// The site report is open (an object's page opens over it).
    report: bool,
    /// The object models, for naming each card's closest model.
    library: Vec<nervros_core::review::models::ModelEntry>,
    /// The language of the inspection form on an object's page.
    form_lang: Lang,
}

impl Drop for ReviewView {
    fn drop(&mut self) {
        if let Some(w) = &self.watcher {
            w.abort();
        }
        // An export under way finishes its files before the window goes.
        if let Some(export) = self.exporting.take() {
            let _ = export.join();
        }
    }
}

/// The inspection form when the profile has one, then the review's own checklist collapsed below.
fn form_and_details(
    ui: &mut egui::Ui,
    (v, index, data): (&VerdictFile, Option<&ImageIndex>, &form::FormData),
    (files, lang): (Option<&ReviewFiles>, &mut Lang),
    folder: &Path,
    (thumbs, enlarged): (&mut Thumbs, &mut Option<(PathBuf, String)>),
) {
    if let Some((files, form)) = files.and_then(|f| Some((f, f.form.as_ref()?))) {
        let view = form::FormView {
            form,
            files,
            verdict: v,
            index,
            data,
            folder,
        };
        form::show(ui, &view, lang, (thumbs, enlarged));
        ui.add_space(12.0);
    }
    // Collapsed under the form, which says the same in the sheet's words.
    egui::CollapsingHeader::new(RichText::new("REVIEW DETAILS").size(11.5))
        .default_open(false)
        .show(ui, |ui| checklist(ui, v, index, folder, thumbs, enlarged));
}

/// Opens `path` in the system's viewer without waiting for it; the child is reaped off the
/// window's thread.
fn open_with_viewer(path: &Path) {
    if let Ok(mut child) = std::process::Command::new("xdg-open").arg(path).spawn() {
        std::thread::spawn(move || child.wait());
    }
}

/// A decision clicked on the page, applied after the frame is drawn.
struct Decide {
    key: String,
    kind: DecisionKind,
}

/// Now in UTC, to the minute, as decisions keep it.
fn now_utc() -> String {
    let secs = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    format!(
        "{}T{:02}:{:02}Z",
        nervros_core::review::today(),
        (secs % 86_400) / 3600,
        (secs % 3600) / 60
    )
}

impl ReviewView {
    /// The review the profile's `[review]` names; none without one.
    #[must_use]
    pub fn new(profile: &Profile) -> Option<Self> {
        let config = profile.review.clone()?.resolved(profile.dir());
        let files = ReviewFiles::load(&config).map_err(|e| e.to_string());
        let operator = config.operator.clone().unwrap_or_default();
        let library = config
            .models
            .as_deref()
            .map(nervros_core::review::models::load)
            .unwrap_or_default();
        Some(Self {
            files,
            operator,
            exported: None,
            exporting: None,
            cards: None,
            config,
            run: None,
            runs: Vec::new(),
            picked: None,
            objects: Vec::new(),
            site: Site::default(),
            error: None,
            read: None,
            page: None,
            decision_error: None,
            thumbs: Thumbs::default(),
            found: Arc::new(Mutex::new(None)),
            watcher: None,
            report: false,
            library,
            form_lang: Lang::De,
        })
    }

    /// Reads the found count from `[review] objects` on `robot` every two seconds.
    pub fn watch_found(&mut self, robot: Arc<dyn RobotPort>, runtime: &tokio::runtime::Handle) {
        let Some(topic) = self.config.objects.clone() else {
            return;
        };
        let found = Arc::clone(&self.found);
        self.watcher = Some(runtime.spawn(async move {
            loop {
                let wait = Duration::from_secs(2);
                if let Ok(msg) = robot
                    .latest_shared(&topic.topic, &topic.msg_type, wait)
                    .await
                {
                    let list = topic.list.split('.').try_fold(&*msg, |v, k| v.get(k));
                    *nervros_ros::lock(&found) = list.and_then(Value::as_array).map(Vec::len);
                }
                tokio::time::sleep(wait).await;
            }
        }));
    }

    /// Reads the newest run's files again, at most every two seconds unless `now`.
    pub fn refresh(&mut self, now: bool) {
        if !now && self.read.is_some_and(|t| t.elapsed() < REREAD) {
            return;
        }
        self.read = Some(Instant::now());
        self.cards = None;
        let runs = nervros_core::review::live::runs_newest_first(&self.config.runs)
            .map_err(|e| format!("{}: {e}", self.config.runs.display()));
        match runs {
            Ok(runs) => {
                self.error = None;
                self.run = self.picked.clone().or_else(|| runs.first().cloned());
                self.runs = runs;
            }
            Err(e) => self.error = Some(e),
        }
        let Some(run) = self.run.clone() else {
            self.objects.clear();
            self.site = Site::default();
            return;
        };
        self.objects = self.config.objects(&run);
        self.site = Site::gather(&run, &self.config);
        if let Some(object) = self.page.as_ref().map(|p| p.object.clone()) {
            let enlarged = self.page.as_mut().and_then(|p| p.enlarged.take());
            self.page = Some(Page {
                enlarged,
                ..self.load(&run, &object)
            });
        }
    }

    fn load(&self, run: &Path, object: &str) -> Page {
        let dir = ObjectDir::open(run, object);
        // A verdict that no longer stands is not shown: the site row says why.
        let row = Site::row(run, &self.config, object);
        let verdict: Option<VerdictFile> = dir.as_ref().filter(|_| !row.unreviewed).and_then(|d| {
            let text = std::fs::read_to_string(d.path().join("verdict.json")).ok()?;
            serde_json::from_str(&text).ok()
        });
        let not_reviewed = if verdict.is_some() {
            None
        } else {
            row.unmet.first().cloned()
        };
        let index = ImageIndex::load(&self.config.index_path(run, object)).ok();
        // The library model the localizer named, or the ones it matches by size, add what its
        // label did not read.
        let matched = nervros_core::review::models::object_facts(
            &self.library,
            index
                .as_ref()
                .and_then(|i| i.matched_model.as_ref())
                .map(|m| m.name.as_str()),
            index.as_ref().and_then(|i| i.size),
            verdict
                .as_ref()
                .and_then(|v| v.outcome.agreed_type.as_deref()),
            self.config.match_max_error,
            self.config.match_margin,
        );
        let form = form::FormData::load(
            self.config.index_path(run, object).parent().unwrap_or(run),
            &self.config,
            matched.as_ref(),
        );
        let modified = |p: &Path| std::fs::metadata(p).and_then(|m| m.modified()).ok();
        let revision = dir
            .as_ref()
            .and_then(|d| modified(&d.path().join("verdict.json")))
            .max(modified(&self.config.index_path(run, object)));
        Page {
            object: object.to_owned(),
            verdict,
            not_reviewed,
            index,
            revision,
            timeline: dir.map(|d| d.timeline()).unwrap_or_default(),
            enlarged: None,
            form,
        }
    }

    /// The newest run and the object whose verdict pin there is number `k` (the review's
    /// `pin_ids`): the pins are published for the newest run only.
    pub fn pinned(&mut self, k: usize) -> Option<(PathBuf, String)> {
        self.refresh(true);
        let run = self.runs.first()?.clone();
        let site = Site::gather(&run, &self.config);
        let object = object_of_pin(&site, k)?;
        Some((run, object))
    }

    /// The noun the profile calls what is reviewed.
    pub fn noun(&self) -> &str {
        &self.config.noun
    }

    /// Opens an object's page in `run`, which becomes the run shown unless it is the newest.
    pub fn open_in(&mut self, run: &Path, object: &str) {
        self.refresh(true);
        if self.run.as_deref() != Some(run) {
            self.picked =
                (self.runs.first().map(PathBuf::as_path) != Some(run)).then(|| run.to_path_buf());
            self.refresh(true);
        }
        self.open(object);
    }

    /// Opens an object's page.
    pub fn open(&mut self, object: &str) {
        self.refresh(true);
        if let Some(run) = self.run.clone() {
            self.page = Some(self.load(&run, object));
        }
    }

    /// The picked run's name while one is picked, for the top bar's chip.
    pub fn recorded(&self) -> Option<String> {
        let run = self.picked.as_ref()?;
        Some(run.file_name()?.to_string_lossy().into_owned())
    }

    /// Follows the newest run again.
    pub fn follow_newest(&mut self) {
        self.picked = None;
        self.page = None;
        self.refresh(true);
    }

    /// Whether a page or the report is open.
    pub fn is_open(&self) -> bool {
        self.page.is_some() || self.report
    }

    /// The open page's run and object, while one is open: what the 3D view beside it shows.
    pub fn paged(&self) -> Option<String> {
        let (run, page) = (self.run.as_ref()?, self.page.as_ref()?);
        let revision = page
            .revision
            .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
            .map_or(0, |d| d.as_nanos());
        Some(format!("{}/{}@{revision}", run.display(), page.object))
    }

    /// The open page's object on its model with the review's marks, for the 3D view beside the
    /// page; none without a page, a fitted box, a model for it or the library's folder.
    pub fn focus(&self) -> Option<nervros_viz::Focus> {
        let (run, page) = (self.run.as_ref()?, self.page.as_ref()?);
        let row = self.site.objects.iter().find(|o| o.object == page.object)?;
        let (pose, size) = (row.pose?, row.size?);
        let entry = row
            .model
            .as_deref()
            .and_then(|name| self.library.iter().find(|m| m.name == name))
            .or_else(|| {
                nervros_core::review::models::pick(&self.library, size, row.kind.as_deref())
            })?
            .clone();
        let bands = self.files.as_ref().ok()?.checklist.bands;
        let index = self.config.index_path(run, &page.object);
        let marks = nervros_core::review::locate::marks(
            run,
            &page.object,
            &index,
            &entry,
            pose,
            size,
            &bands,
        );
        Some(nervros_viz::Focus {
            id: page.object.clone(),
            dir: self.config.models.clone()?,
            entry,
            marks,
        })
    }

    /// Opens the site report.
    pub fn open_report(&mut self) {
        self.report = true;
        self.page = None;
        self.refresh(true);
    }

    /// The Review tab.
    #[expect(clippy::too_many_lines, reason = "the tab's groups in their order")]
    pub fn tab(&mut self, ui: &mut egui::Ui, actions: &mut Vec<Action>) {
        self.refresh(false);
        let noun = self.config.noun.clone();
        if let Some(e) = &self.error {
            ui.label(RichText::new(e).color(theme::bad()));
            return;
        }
        let Some(run) = &self.run else {
            ui.label(
                RichText::new(format!(
                    "No {noun}s reviewed yet. Ask the robot to inspect one, or open a recorded run."
                ))
                .color(theme::dim()),
            );
            return;
        };
        let name = |p: &Path| {
            p.file_name()
                .map_or_else(String::new, |n| n.to_string_lossy().into())
        };
        let mut picked = self.picked.clone();
        let (chosen, report) = (&mut picked, &mut self.report);
        let (runs, site, found, objects) = (&self.runs, &self.site, &self.found, &self.objects);
        Group::new(&icons::EVENTS, Tone::Info, "Run").show(ui, |ui| {
            egui::ComboBox::from_id_salt("review_run")
                .width(ui.available_width() - 8.0)
                .selected_text(match &chosen {
                    Some(p) => format!("{} (recorded)", name(p)),
                    None => format!("{} (newest)", name(run)),
                })
                .show_ui(ui, |ui| {
                    ui.selectable_value(chosen, None, "The newest run");
                    for r in runs {
                        ui.selectable_value(chosen, Some(r.clone()), name(r));
                    }
                });
            progress(ui, site, *nervros_ros::lock(found), objects.len());
            if ui.add(kit::primary("Open the site report")).clicked() {
                *report = true;
            }
        });
        if picked != self.picked {
            self.picked = picked;
            self.page = None;
            self.refresh(true);
        }
        let mut open = self.waiting(ui);
        let reviewed: std::collections::BTreeSet<&str> = self
            .site
            .objects
            .iter()
            .map(|o| o.object.as_str())
            .collect();
        let pending: Vec<&String> = self
            .objects
            .iter()
            .filter(|id| !reviewed.contains(id.as_str()))
            .collect();
        let title = format!("{}s", crate::chat::capitalise(&noun));
        let count = self.site.objects.len() + pending.len();
        Group::new(&icons::MARK, Tone::Warn, &title)
            .count(count)
            .show(ui, |ui| {
                let mut tiles: Vec<Tile<'_>> = self
                    .site
                    .objects
                    .iter()
                    .map(|o| {
                        let mut facts = Vec::new();
                        if let Some(by) = &o.decided_by {
                            facts.push(("Decided by", by.clone()));
                        }
                        let mut why: Vec<String> =
                            o.reasons.iter().chain(&o.unmet).cloned().collect();
                        let about = why.first().cloned().unwrap_or_default();
                        if why.len() > 1 {
                            facts.push(("Also", why.split_off(1).join("; ")));
                        }
                        Tile {
                            name: &o.object,
                            about,
                            colour: Some(colour(o.final_verdict)),
                            kind: word(o.final_verdict),
                            facts,
                            actions: vec![("Open", "Its page")],
                            ..Tile::default()
                        }
                    })
                    .collect();
                tiles.extend(pending.iter().map(|id| Tile {
                    name: id,
                    about: "not reviewed yet".to_owned(),
                    actions: vec![("Review now", "Ask the agent to review it")],
                    ..Tile::default()
                }));
                if tiles.is_empty() {
                    kit::empty(ui, "None inspected yet in this run.");
                }
                if let Some((n, _)) = kit::tiles(ui, "review_objects", &tiles) {
                    if let Some(o) = self.site.objects.get(n) {
                        open = Some(o.object.clone());
                    } else if let Some(id) = pending.get(n - self.site.objects.len()) {
                        let run = self.run.as_deref().unwrap_or(Path::new(""));
                        actions.push(Action::Begin(review_request(&noun, id, run, false)));
                    }
                }
            });
        self.protocol(ui);
        if let Some(id) = open {
            self.open(&id);
        }
    }

    /// The queue across objects: each `NEEDS_REVIEW` one with how many questions wait and the first,
    /// opening its page where the operator answers them; none shown when nothing waits. Returns
    /// the object to open.
    fn waiting(&self, ui: &mut egui::Ui) -> Option<String> {
        let waiting: Vec<&SiteObject> = self
            .site
            .objects
            .iter()
            .filter(|o| o.final_verdict == Verdict::NeedsReview && !o.unmet.is_empty())
            .collect();
        if waiting.is_empty() {
            return None;
        }
        let questions: usize = waiting.iter().map(|o| o.unmet.len()).sum();
        let mut open = None;
        let group = Group::new(&icons::QUESTION, Tone::Warn, "Needs your eyes").count(questions);
        group.show(ui, |ui| {
            for o in waiting {
                theme::row(
                    ui,
                    |ui| {
                        if ui.add(kit::primary("Answer")).clicked() {
                            open = Some(o.object.clone());
                        }
                    },
                    |ui| {
                        ui.label(theme::title(
                            format!("{}: {}", o.object, o.unmet.len()),
                            13.5,
                        ));
                        let first = o.unmet.first().map_or("", String::as_str);
                        let first = RichText::new(first).size(12.5).color(theme::dim());
                        ui.add(egui::Label::new(first).truncate());
                    },
                );
            }
        });
        open
    }

    /// Writes the run's protocol in German or English, and says where it went.
    fn protocol(&mut self, ui: &mut egui::Ui) {
        if self
            .exporting
            .as_ref()
            .is_some_and(std::thread::JoinHandle::is_finished)
            && let Some(done) = self.exporting.take()
        {
            self.exported = Some(
                done.join()
                    .unwrap_or_else(|_| "Not written: the export failed".to_owned()),
            );
        }
        let busy = self.exporting.is_some();
        let mut export = None;
        let (note, run) = (&self.exported, &self.run);
        Group::new(&icons::PROGRAM, Tone::Mind, "Protocol").show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                for (label, lang) in [("Export, Deutsch", Lang::De), ("Export, English", Lang::En)]
                {
                    if ui.add_enabled(!busy, kit::quiet(label)).clicked() {
                        export = Some(lang);
                    }
                }
                for (label, code) in [("Open PDF, Deutsch", "de"), ("Open PDF, English", "en")] {
                    let pdf = run.as_ref().map(|run| {
                        run.join("review")
                            .join(format!("protocol-{code}"))
                            .join(format!("protocol-{code}.pdf"))
                    });
                    if let Some(pdf) = pdf.filter(|p| p.exists())
                        && ui.add(kit::quiet(label)).clicked()
                    {
                        open_with_viewer(&pdf);
                    }
                }
            });
            if busy {
                ui.ctx().request_repaint_after(Duration::from_millis(200));
                kit::empty(ui, "Writing the protocol");
            } else if let Some(note) = note {
                kit::empty(ui, note);
            }
        });
        let Some(lang) = export else {
            return;
        };
        match (&self.files, &self.run) {
            (Ok(_), Some(run)) => {
                let (config, run) = (self.config.clone(), run.clone());
                // The files are read again in the thread, as the command line's export does.
                let spawned = std::thread::Builder::new()
                    .name("protocol-export".to_owned())
                    .spawn(move || {
                        ReviewFiles::load(&config)
                            .and_then(|files| protocol::export(&run, &config, &files, lang))
                            .map_or_else(
                                |e| format!("Not written: {e}"),
                                |p| p.display().to_string(),
                            )
                    });
                match spawned {
                    Ok(handle) => self.exporting = Some(handle),
                    Err(e) => self.exported = Some(format!("Not written: {e}")),
                }
            }
            (Err(e), _) => self.exported = Some(format!("Not written: {e}")),
            (Ok(_), None) => self.exported = Some("No run to export".to_owned()),
        }
    }

    /// The object's page; false once it is closed.
    pub fn page(&mut self, ui: &mut egui::Ui, actions: &mut Vec<Action>) -> bool {
        self.refresh(false);
        if self.page.is_none() {
            return self.report_page(ui);
        }
        let back = if self.report {
            "Back to the report"
        } else {
            "Back to the 3D view"
        };
        let questions = self.questions();
        let (Some(page), Some(run)) = (self.page.as_mut(), self.run.clone()) else {
            return false;
        };
        let noun = self.config.noun.clone();
        let mut close = ui.input(|i| i.key_pressed(egui::Key::Escape));
        let mut decide = None;
        let operator = &mut self.operator;
        let folder = self
            .config
            .index_path(&run, &page.object)
            .parent()
            .map(Path::to_path_buf)
            .unwrap_or_default();
        let thumbs = &mut self.thumbs;
        let decision_error = &self.decision_error;
        let form_files = self.files.as_ref().ok();
        let form_lang = &mut self.form_lang;
        egui::Frame::new()
            .fill(theme::pan())
            .inner_margin(egui::Margin::symmetric(24, 16))
            .show(ui, |ui| {
                egui::ScrollArea::vertical()
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            if ui.add(kit::quiet(back)).clicked() {
                                close = true;
                            }
                        });
                        ui.add_space(8.0);
                        decision_notice(ui, decision_error.as_deref());
                        card(ui, &noun, &run, page, &folder, thumbs, actions);
                        ui.add_space(12.0);
                        if let Some(v) = &page.verdict {
                            why_not(ui, v);
                            ui.add_space(12.0);
                            if v.outcome.final_verdict == Verdict::NeedsReview {
                                decide = queue(ui, v, &questions, operator);
                                ui.add_space(12.0);
                            }
                            form_and_details(
                                ui,
                                (v, page.index.as_ref(), &page.form),
                                (form_files, form_lang),
                                &folder,
                                (thumbs, &mut page.enlarged),
                            );
                        } else {
                            not_reviewed(ui, &noun, &run, page, actions);
                        }
                        if let Some(index) = &page.index {
                            ui.add_space(14.0);
                            gallery(ui, index, &folder, thumbs, &mut page.enlarged);
                        }
                        if !page.timeline.is_empty() {
                            ui.add_space(14.0);
                            timeline(ui, &page.timeline);
                        }
                    });
            });
        if let Some((path, caption)) = page.enlarged.clone() {
            let mut open = true;
            egui::Window::new(caption)
                .open(&mut open)
                .collapsible(false)
                .default_width(900.0)
                .show(ui.ctx(), |ui| {
                    if let Some(tex) = thumbs.get(ui.ctx(), &path, 1600) {
                        ui.add(egui::Image::new(&tex).max_width(ui.available_width()));
                    }
                });
            if !open {
                page.enlarged = None;
            }
        }
        if let Some(d) = decide {
            self.decide(&run, &d);
        }
        if close {
            self.page = None;
        }
        !close
    }

    /// Each checklist item's question for the operator, by item id.
    fn questions(&self) -> BTreeMap<String, String> {
        self.files
            .as_ref()
            .map(|f| {
                f.checklist
                    .items
                    .iter()
                    .filter(|i| !i.review_question.is_empty())
                    .map(|i| (i.id.clone(), i.review_question.clone()))
                    .collect()
            })
            .unwrap_or_default()
    }

    /// The site report: every reviewed object as a card, failures first, with the protocol's
    /// export; false once it is closed.
    fn report_page(&mut self, ui: &mut egui::Ui) -> bool {
        let Some(run) = self.run.clone() else {
            self.report = false;
            return false;
        };
        let noun = self.config.noun.clone();
        let mut close = ui.input(|i| i.key_pressed(egui::Key::Escape));
        let mut open = None;
        let cards: Vec<ReportCard> = self.cards.take().unwrap_or_else(|| {
            self.site
                .objects
                .iter()
                .map(|o| ReportCard::load(&self.config, &run, o, &self.library))
                .collect()
        });
        let item_name = |id: &str| id.replace('_', " ");
        egui::Frame::new()
            .fill(theme::pan())
            .inner_margin(egui::Margin::symmetric(24, 16))
            .show(ui, |ui| {
                egui::ScrollArea::vertical()
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            if ui.add(kit::quiet("Back to the 3D view")).clicked() {
                                close = true;
                            }
                        });
                        ui.add_space(8.0);
                        let name = run
                            .file_name()
                            .map_or_else(String::new, |n| n.to_string_lossy().into_owned());
                        ui.label(theme::title(format!("Site report, {name}"), 23.0));
                        let found = *nervros_ros::lock(&self.found);
                        progress(ui, &self.site, found, self.objects.len());
                        ui.add_space(8.0);
                        self.protocol(ui);
                        ui.add_space(14.0);
                        for (title, v) in [
                            ("Fail", Verdict::Fail),
                            ("Needs review", Verdict::NeedsReview),
                            ("Pass", Verdict::Pass),
                        ] {
                            let group: Vec<&ReportCard> =
                                cards.iter().filter(|c| c.site.final_verdict == v).collect();
                            if group.is_empty() {
                                continue;
                            }
                            let icon = match v {
                                Verdict::Fail => &icons::BAD,
                                Verdict::NeedsReview => &icons::QUESTION,
                                Verdict::Pass => &icons::OK,
                            };
                            let shown = Group::new(icon, tone(v), title).count(group.len());
                            shown.show(ui, |ui| {
                                ui.horizontal_wrapped(|ui| {
                                    ui.spacing_mut().item_spacing = egui::vec2(12.0, 12.0);
                                    for c in group {
                                        if report_card(ui, &noun, c, &mut self.thumbs, &item_name) {
                                            open = Some(c.site.object.clone());
                                        }
                                    }
                                });
                            });
                            ui.add_space(12.0);
                        }
                        if cards.is_empty() {
                            ui.label(
                                RichText::new(format!("No {noun} reviewed yet in this run."))
                                    .color(theme::dim()),
                            );
                        }
                    });
            });
        self.cards = Some(cards);
        if let Some(object) = open {
            self.page = Some(self.load(&run, &object));
        }
        if close {
            self.report = false;
        }
        !close
    }

    /// Appends the operator's decision and applies the rules again.
    fn decide(&mut self, run: &Path, d: &Decide) {
        let Some(object) = self.page.as_ref().map(|p| p.object.clone()) else {
            return;
        };
        let decision = Decision {
            key: d.key.clone(),
            decision: d.kind,
            by: self.operator.trim().to_owned(),
            at: now_utc(),
            note: String::new(),
        };
        let applied = match &self.files {
            Ok(files) => ObjectDir::create(run, &object)
                .and_then(|dir| dir.decide(decision))
                .and_then(|()| files.reevaluate(&self.config, run, &object, None))
                .map(|_| ())
                .map_err(|e| e.to_string()),
            Err(e) => Err(e.clone()),
        };
        if let Err(e) = Site::gather(run, &self.config).write(run) {
            tracing::warn!(error = %e, "the review's site summary was not written");
        }
        self.refresh(true);
        // Kept apart from `error`, which every refresh clears: the operator must see it.
        self.decision_error = applied
            .err()
            .map(|e| format!("The decision was not kept: {e}"));
    }
}

/// What a pass still lacks that a person can settle: the question, and "OK" or "Defect" once
/// the operator has given their name. A defect never turns back into a pass.
fn queue(
    ui: &mut egui::Ui,
    v: &VerdictFile,
    questions: &BTreeMap<String, String>,
    operator: &mut String,
) -> Option<Decide> {
    let decidable: Vec<_> = v
        .outcome
        .unmet
        .iter()
        .filter(|u| questions.contains_key(&u.key) || u.key.starts_with("label_"))
        .collect();
    if decidable.is_empty() {
        return None;
    }
    let mut decide = None;
    Boxed::new(
        "review_queue",
        Tone::Warn,
        &icons::QUESTION,
        "Needs your eyes",
    )
    .show(ui, |b| {
        b.body(|ui| {
            ui.spacing_mut().item_spacing.y = 7.0;
            ui.horizontal(|ui| {
                ui.label(RichText::new("Your name").color(theme::dim()));
                let id = egui::Id::new("review_operator");
                ui.allocate_ui(egui::vec2(180.0, 26.0), |ui| {
                    kit::field(ui, id, "who decides", operator);
                });
            });
            let named = !operator.trim().is_empty();
            for u in decidable {
                kit::divider(ui, theme::line());
                let question = questions.get(&u.key).unwrap_or(&u.sentence);
                ui.add(egui::Label::new(theme::title(question, 14.0)).wrap());
                if question != &u.sentence {
                    let why = RichText::new(&u.sentence).size(12.5).color(theme::dim());
                    ui.add(egui::Label::new(why).wrap());
                }
                ui.horizontal(|ui| {
                    for (label, kind) in
                        [("OK", DecisionKind::Ok), ("Defect", DecisionKind::Defect)]
                    {
                        if ui.add_enabled(named, kit::quiet(label)).clicked() {
                            decide = Some(Decide {
                                key: u.key.clone(),
                                kind,
                            });
                        }
                    }
                    if !named {
                        kit::empty(ui, "give your name first");
                    }
                });
            }
        });
    });
    decide
}

/// An object page with no verdict to show: why, and a button to review it.
fn not_reviewed(ui: &mut egui::Ui, noun: &str, run: &Path, page: &Page, actions: &mut Vec<Action>) {
    ui.label(
        RichText::new(page.not_reviewed.as_deref().unwrap_or("Not reviewed yet."))
            .color(theme::dim()),
    );
    if ui.add(kit::quiet("Review now")).clicked() {
        actions.push(Action::Begin(review_request(
            noun,
            &page.object,
            run,
            false,
        )));
    }
}

/// Why the last decision was not kept, above the object's card.
fn decision_notice(ui: &mut egui::Ui, error: Option<&str>) {
    if let Some(e) = error {
        ui.label(RichText::new(e).color(theme::bad()));
        ui.add_space(8.0);
    }
}

/// What a report card shows of one object, read from its index and verdict.
struct ReportCard {
    site: SiteObject,
    folder: PathBuf,
    photo: Option<Frame>,
    tag: Option<String>,
    date: Option<Criterion>,
    texts: Vec<String>,
    /// The model the 3D view draws and where it comes from: the label's register entry names
    /// it, else the library's closest by the fitted box and the agreed type.
    model: Option<(String, &'static str)>,
}

impl ReportCard {
    fn load(
        config: &ReviewConfig,
        run: &Path,
        site: &SiteObject,
        library: &[nervros_core::review::models::ModelEntry],
    ) -> Self {
        let index_path = config.index_path(run, &site.object);
        let index = ImageIndex::load(&index_path).ok();
        let verdict: Option<VerdictFile> = ObjectDir::open(run, &site.object)
            .filter(|_| !site.unreviewed)
            .and_then(|d| {
                let text = std::fs::read_to_string(d.path().join("verdict.json")).ok()?;
                serde_json::from_str(&text).ok()
            });
        Self {
            site: site.clone(),
            folder: index_path
                .parent()
                .map(Path::to_path_buf)
                .unwrap_or_default(),
            photo: index.as_ref().and_then(best_photo).cloned(),
            tag: index.as_ref().and_then(|i| {
                let c = i.single_code()?;
                Some(tag_name(&c.kind, c.id))
            }),
            date: verdict.as_ref().map(|v| v.outcome.label_in_date.clone()),
            texts: verdict
                .map(|v| v.texts.into_iter().map(|t| t.text).collect())
                .unwrap_or_default(),
            model: site
                .model
                .clone()
                .map(|name| (name, "from the register"))
                .or_else(|| {
                    nervros_core::review::models::pick(library, site.size?, site.kind.as_deref())
                        .map(|m| (m.name.clone(), "closest in the library"))
                }),
        }
    }
}

/// One object's card in the report: photo, verdict, label, why, defects and text read; true
/// when it was clicked.
fn report_card(
    ui: &mut egui::Ui,
    noun: &str,
    c: &ReportCard,
    thumbs: &mut Thumbs,
    item_name: &dyn Fn(&str) -> String,
) -> bool {
    let response = theme::plain_card()
        .show(ui, |ui| {
            ui.set_width(300.0);
            ui.set_min_height(330.0);
            ui.vertical(|ui| {
                if let Some(frame) = &c.photo
                    && let Some(tex) = thumbs.get(ui.ctx(), &c.folder.join(&frame.file), 640)
                {
                    ui.add(
                        egui::Image::new(&tex)
                            .uv(crop(frame))
                            .fit_to_exact_size(egui::vec2(276.0, 170.0))
                            .corner_radius(CornerRadius::same(4)),
                    );
                }
                ui.horizontal(|ui| {
                    let mut title = noun.to_owned();
                    if let Some(first) = title.get_mut(..1) {
                        first.make_ascii_uppercase();
                    }
                    ui.label(
                        RichText::new(format!("{title} {}", c.site.object))
                            .size(17.0)
                            .strong(),
                    );
                    verdict_chip(ui, c.site.final_verdict, c.site.decided_by.as_deref());
                });
                ui.horizontal(|ui| match &c.tag {
                    Some(tag) => {
                        ui.label(RichText::new(tag).strong());
                        if let Some(date) = &c.date {
                            let colour = match date.state {
                                State::Ok => theme::good(),
                                State::Defect => theme::bad(),
                                _ => theme::warn(),
                            };
                            chip(ui, date.reason.trim_end_matches('.'), colour, false);
                        }
                    }
                    None => {
                        chip(ui, "No label read", theme::faint(), false);
                    }
                });
                if let Some(why) = c.site.reasons.first().or_else(|| c.site.unmet.first()) {
                    ui.add(
                        egui::Label::new(RichText::new(why).size(12.5).color(theme::dim()))
                            .truncate(),
                    );
                }
                if !c.site.defects.is_empty() {
                    ui.horizontal_wrapped(|ui| {
                        for d in &c.site.defects {
                            chip(ui, &item_name(d), theme::bad(), true);
                        }
                    });
                }
                if let Some((model, source)) = &c.model {
                    ui.label(
                        RichText::new(format!("Model: {model} ({source})"))
                            .size(12.0)
                            .color(theme::faint()),
                    );
                }
                if let Some(text) = c.texts.first() {
                    ui.add(
                        egui::Label::new(
                            RichText::new(format!("Read: \u{201c}{text}\u{201d}"))
                                .size(12.0)
                                .italics()
                                .color(theme::faint()),
                        )
                        .truncate(),
                    );
                }
            })
        })
        .response
        .interact(egui::Sense::click())
        .on_hover_text("Open its page");
    response.clicked()
}

/// The object card: the best photo beside the id, the verdict, the stance and the label.
fn card(
    ui: &mut egui::Ui,
    noun: &str,
    run: &Path,
    page: &mut Page,
    folder: &Path,
    thumbs: &mut Thumbs,
    actions: &mut Vec<Action>,
) {
    let (object, verdict, index) = (&page.object, page.verdict.as_ref(), page.index.as_ref());
    let enlarged = &mut page.enlarged;
    ui.horizontal_top(|ui| {
        if let Some(frame) = index.and_then(best_photo) {
            photo(ui, frame, folder, thumbs, enlarged);
            ui.add_space(16.0);
        }
        ui.vertical(|ui| {
            header(ui, noun, object, verdict);
            facts(ui, verdict, index);
            if verdict.is_some() && ui.add(kit::quiet("Review again")).clicked() {
                actions.push(Action::Begin(review_request(noun, object, run, true)));
            }
        });
    });
}

/// The photo that shows the whole object best: the index's overview frame, else the sharpest
/// front frame.
fn best_photo(index: &ImageIndex) -> Option<&Frame> {
    use nervros_core::review::index::Side;
    index.frames.iter().find(|f| f.overview).or_else(|| {
        index
            .frames
            .iter()
            .filter(|f| f.side == Side::Front)
            .max_by(|a, b| a.sharpness.total_cmp(&b.sharpness))
    })
}

/// The part of a frame its object's box covers, padded by a tenth, as texture coordinates.
#[expect(
    clippy::cast_possible_truncation,
    reason = "texture coordinates lie in 0 to 1"
)]
fn crop(frame: &Frame) -> egui::Rect {
    let Some([x0, y0, x1, y1]) = frame.box_px else {
        return egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0));
    };
    let (w, h) = (
        f64::from(frame.intrinsics.width.max(1)),
        f64::from(frame.intrinsics.height.max(1)),
    );
    let pad = 0.1 * (x1 - x0).max(y1 - y0);
    let u = |x: f64| ((x / w).clamp(0.0, 1.0)) as f32;
    let v = |y: f64| ((y / h).clamp(0.0, 1.0)) as f32;
    egui::Rect::from_min_max(
        egui::pos2(u(x0 - pad), v(y0 - pad)),
        egui::pos2(u(x1 + pad), v(y1 + pad)),
    )
}

/// The card's photo: the frame cut to the object, 240 px high; a click shows the whole frame.
#[expect(
    clippy::cast_precision_loss,
    reason = "image sizes in pixels, far below f32's integer range"
)]
fn photo(
    ui: &mut egui::Ui,
    frame: &Frame,
    folder: &Path,
    thumbs: &mut Thumbs,
    enlarged: &mut Option<(PathBuf, String)>,
) {
    let path = folder.join(&frame.file);
    let Some(tex) = thumbs.get(ui.ctx(), &path, 640) else {
        return;
    };
    let uv = crop(frame);
    let (w, h) = (
        uv.width() * frame.intrinsics.width as f32,
        uv.height() * frame.intrinsics.height as f32,
    );
    let height = 240.0;
    let width = if h > 0.0 {
        (height * w / h).min(360.0)
    } else {
        height
    };
    let response = ui
        .add(
            egui::Image::new(&tex)
                .uv(uv)
                .fit_to_exact_size(egui::vec2(width, height))
                .corner_radius(CornerRadius::same(6))
                .sense(egui::Sense::click()),
        )
        .on_hover_text("The whole frame");
    if response.clicked() {
        *enlarged = Some((path, format!("{} · {} side", frame.id, frame.side.name())));
    }
}

/// A label code as people name it (`AprilTag 17`, `ArUco 10`, `QR code`).
fn tag_name(kind: &str, id: i64) -> String {
    match kind {
        "apriltag" => format!("AprilTag {id}"),
        "aruco" => format!("ArUco {id}"),
        "qr" => "QR code".to_owned(),
        other => format!("{other} {id}"),
    }
}

/// The stance, and the label with its date: green while valid, red once expired, amber when
/// unknown or unread.
fn facts(ui: &mut egui::Ui, verdict: Option<&VerdictFile>, index: Option<&ImageIndex>) {
    if index.is_some_and(|i| i.flags.iter().any(|f| f == "lying")) {
        ui.label(RichText::new("Lying on the floor").color(theme::bad()));
    }
    ui.horizontal(|ui| {
        let code = index.and_then(ImageIndex::single_code);
        let Some(code) = code else {
            chip(ui, "No label read", theme::warn(), false);
            return;
        };
        ui.label(RichText::new(tag_name(&code.kind, code.id)).strong());
        let Some(date) = verdict.map(|v| &v.outcome.label_in_date) else {
            return;
        };
        let colour = match date.state {
            State::Ok => theme::good(),
            State::Defect => theme::bad(),
            _ => theme::warn(),
        };
        chip(ui, date.reason.trim_end_matches('.'), colour, false);
    });
}

fn header(ui: &mut egui::Ui, noun: &str, object: &str, verdict: Option<&VerdictFile>) {
    ui.horizontal(|ui| {
        let mut title = noun.to_owned();
        if let Some(first) = title.get_mut(..1) {
            first.make_ascii_uppercase();
        }
        ui.label(theme::title(format!("{title} {object}"), 23.0));
        if let Some(v) = verdict {
            ui.add_space(6.0);
            verdict_chip(ui, v.outcome.final_verdict, v.outcome.decided_by.as_deref());
        }
    });
    let Some(v) = verdict else {
        return;
    };
    let mut models: Vec<&str> = v
        .outcome
        .criteria
        .iter()
        .flat_map(|c| c.models.iter().map(String::as_str))
        .filter(|m| !m.is_empty())
        .collect();
    models.sort_unstable();
    models.dedup();
    let kind = v
        .outcome
        .agreed_type
        .as_deref()
        .unwrap_or("type not agreed");
    ui.label(
        RichText::new(format!(
            "{kind}, {} model calls, ${:.3}, {:.0} s, reviewed {}, {}",
            v.calls,
            v.usd,
            v.seconds,
            v.today,
            models.join(", ")
        ))
        .size(12.5)
        .color(theme::faint()),
    );
}

/// Why it fails, or what a pass still lacks.
fn why_not(ui: &mut egui::Ui, v: &VerdictFile) {
    let o = &v.outcome;
    if o.final_verdict == Verdict::Pass {
        return;
    }
    let (title, icon) = if o.final_verdict == Verdict::Fail {
        ("Why it fails", &icons::BAD)
    } else {
        ("Why not PASS?", &icons::WARN)
    };
    Boxed::new("review_why", tone(o.final_verdict), icon, title).show(ui, |b| {
        b.body(|ui| {
            for reason in &o.reasons {
                bullet(ui, theme::bad(), reason);
            }
            for u in &o.unmet {
                bullet(ui, theme::warn(), &u.sentence);
            }
        });
    });
}

fn bullet(ui: &mut egui::Ui, colour: Color32, text: &str) {
    ui.horizontal_top(|ui| {
        let (rect, _) = ui.allocate_exact_size(egui::vec2(10.0, 16.0), egui::Sense::hover());
        ui.painter()
            .circle_filled(egui::pos2(rect.center().x, rect.top() + 8.0), 3.0, colour);
        ui.add(egui::Label::new(RichText::new(text).size(13.0)).wrap());
    });
}

/// The checklist: each item's state, how sure, the frames it was judged from, and why.
fn checklist(
    ui: &mut egui::Ui,
    v: &VerdictFile,
    index: Option<&ImageIndex>,
    folder: &Path,
    thumbs: &mut Thumbs,
    enlarged: &mut Option<(PathBuf, String)>,
) {
    let rank = |c: &Criterion| match c.state {
        State::Defect => 0,
        State::Uncertain => 1,
        _ => 2,
    };
    let mut rows: Vec<&Criterion> = v.outcome.criteria.iter().collect();
    rows.sort_by_key(|c| rank(c));
    rows.push(&v.outcome.label_present);
    rows.push(&v.outcome.label_in_date);
    let group = Group::new(&icons::OK, Tone::Good, "Checklist").count(rows.len());
    group.show(ui, |ui| {
        egui::Grid::new("review-checklist")
            .num_columns(4)
            .spacing(egui::vec2(14.0, 8.0))
            .striped(true)
            .show(ui, |ui| {
                for c in rows {
                    ui.label(RichText::new(c.item.replace('_', " ")).strong());
                    state_chip(ui, c.state);
                    #[expect(clippy::cast_possible_truncation, reason = "a share from 0 to 1")]
                    let share = c.confidence as f32;
                    ui.add(
                        egui::ProgressBar::new(share)
                            .desired_width(70.0)
                            .fill(theme::accent()),
                    );
                    ui.vertical(|ui| {
                        ui.add(
                            egui::Label::new(
                                RichText::new(&c.reason).size(12.5).color(theme::dim()),
                            )
                            .wrap(),
                        );
                        ui.horizontal(|ui| {
                            for id in c.evidence.iter().take(4) {
                                let frame = index.and_then(|i| i.frame(id));
                                if let Some(f) = frame {
                                    thumb(ui, f, folder, thumbs, 48.0, enlarged);
                                }
                            }
                        });
                    });
                    ui.end_row();
                }
            });
    });
}

/// A frame's thumbnail; a click shows it large.
fn thumb(
    ui: &mut egui::Ui,
    frame: &Frame,
    folder: &Path,
    thumbs: &mut Thumbs,
    height: f32,
    enlarged: &mut Option<(PathBuf, String)>,
) {
    let path = folder.join(&frame.file);
    let caption = format!(
        "{}, {} side, {}, {}, station {}",
        frame.id,
        frame.side.name(),
        frame.posture,
        frame.camera,
        frame.station
    );
    match thumbs.get(ui.ctx(), &path, 320) {
        Some(tex) => {
            let response = ui
                .add(
                    egui::Image::new(&tex)
                        .max_height(height)
                        .corner_radius(CornerRadius::same(4))
                        .sense(egui::Sense::click()),
                )
                .on_hover_text(&caption);
            if response.clicked() {
                *enlarged = Some((path, caption));
            }
        }
        None => {
            ui.label(RichText::new(&frame.id).size(11.0).color(theme::faint()));
        }
    }
}

/// Every frame by side (columns) and posture (rows); a side never reached is an empty column.
fn gallery(
    ui: &mut egui::Ui,
    index: &ImageIndex,
    folder: &Path,
    thumbs: &mut Thumbs,
    enlarged: &mut Option<(PathBuf, String)>,
) {
    use nervros_core::review::index::Side;
    let sides = [Side::Front, Side::Left, Side::Back, Side::Right];
    let mut postures: Vec<&str> = index.frames.iter().map(|f| f.posture.as_str()).collect();
    postures.sort_unstable();
    postures.dedup();
    let group = Group::new(&icons::CAMERA, Tone::Info, "Evidence").count(index.frames.len());
    group.show(ui, |ui| {
        egui::Grid::new("review-gallery")
            .num_columns(5)
            .spacing(egui::vec2(10.0, 8.0))
            .show(ui, |ui| {
                ui.label("");
                for side in sides {
                    ui.label(RichText::new(side.name()).strong());
                }
                ui.end_row();
                for posture in postures {
                    ui.label(RichText::new(posture.replace('_', " ")).color(theme::dim()));
                    for side in sides {
                        let frames: Vec<&Frame> = index
                            .frames
                            .iter()
                            .filter(|f| f.side == side && f.posture == posture)
                            .collect();
                        ui.horizontal(|ui| {
                            if frames.is_empty() {
                                let why = index
                                    .gaps
                                    .iter()
                                    .find(|g| !g.top_in_view && g.side == side)
                                    .map_or("not reached", |g| g.reason.as_str());
                                ui.label(RichText::new(why).size(11.5).color(theme::faint()));
                            }
                            for f in frames.iter().take(3) {
                                thumb(ui, f, folder, thumbs, 64.0, enlarged);
                            }
                        });
                    }
                    ui.end_row();
                }
            });
        if !index.codes.is_empty() {
            ui.add_space(6.0);
            for code in &index.codes {
                let read = if code.readable {
                    "readable"
                } else {
                    "not readable"
                };
                ui.label(
                    RichText::new(format!(
                        "Label: {} {} in {} ({read})",
                        code.kind, code.id, code.frame
                    ))
                    .size(12.5)
                    .color(theme::robot()),
                );
            }
        }
    });
}

/// The model calls, one line each, with what the model saw.
fn timeline(ui: &mut egui::Ui, events: &[ReviewEvent]) {
    // The last word on each call: a call's answer replaces its start.
    let mut steps: BTreeMap<usize, &ReviewEvent> = BTreeMap::new();
    for e in events {
        if let ReviewEvent::Step { n, .. } = e {
            steps.insert(*n, e);
        }
    }
    Group::new(&icons::AGENT, Tone::Mind, "Model calls")
        .count(steps.len())
        .show(ui, |ui| {
            for e in steps.values() {
                if let ReviewEvent::Step {
                    n,
                    state,
                    lines,
                    model,
                    ..
                } = e
                {
                    let (tone, icon) = match state {
                        StepState::Running => (Tone::Info, &icons::PLAY),
                        StepState::Done => (Tone::Good, &icons::OK),
                        StepState::Failed => (Tone::Bad, &icons::BAD),
                    };
                    let title = format!("{n}. {}", crate::chat::review::step_words(e));
                    let model = model.as_deref().unwrap_or("no model").to_owned();
                    Boxed::new(("review-step", n), tone, icon, &title)
                        .head(|h| h.right(model).one_row())
                        .folded()
                        .show(ui, |b| {
                            b.body(|ui| {
                                for line in lines {
                                    let line = RichText::new(line).size(12.5).color(theme::dim());
                                    ui.add(egui::Label::new(line).wrap());
                                }
                            });
                        });
                }
            }
        });
}

/// The counts by verdict and the cost so far.
fn progress(ui: &mut egui::Ui, site: &Site, found: Option<usize>, inspected: usize) {
    let count = |v: Verdict| site.objects.iter().filter(|o| o.final_verdict == v).count();
    let reviewed = site.objects.iter().filter(|o| !o.unreviewed).count();
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new(tally(found, inspected, reviewed)).color(theme::dim()));
        for v in [Verdict::Fail, Verdict::NeedsReview, Verdict::Pass] {
            kit::chip(ui, &format!("{} {}", count(v), word(v)), tone(v));
        }
    });
    let cost = format!("{} model calls, ${:.2}", site.calls, site.usd);
    if !theme::presenting() {
        ui.label(RichText::new(cost).size(12.0).color(theme::faint()));
    }
}

#[cfg(test)]
mod tests {

    use super::*;

    #[test]
    fn the_tally_names_the_found_count_once_the_topic_said() {
        assert_eq!(tally(None, 3, 2), "3 inspected, 2 reviewed");
        assert_eq!(tally(Some(14), 3, 2), "14 found, 3 inspected, 2 reviewed");
    }

    #[test]
    fn a_review_request_names_the_run() {
        let run = Path::new("/data/runs/2026-11-29_b");
        assert_eq!(
            review_request("ladder", "L3", run, false),
            "Review ladder L3 in run 2026-11-29_b"
        );
        assert_eq!(
            review_request("ladder", "L3", run, true),
            "Review ladder L3 again in run 2026-11-29_b"
        );
    }

    #[test]
    fn pins_are_known_by_their_marker_path() {
        assert_eq!(pin_number("world/layers/verdicts/verdict/3"), Some(3));
        assert_eq!(pin_number("/world/layers/verdicts/verdict_text/0"), Some(0));
        assert_eq!(pin_number("world/layers/viewpoints/viewpoint/3"), None);
        assert_eq!(pin_number("world/objects/O3"), None);
        assert_eq!(pin_number("world/layers/verdicts/verdict"), None);
        assert_eq!(pin_number("world/layers/verdicts/defect/301"), Some(3));
    }

    /// Draws the Review tab, an object's page and the site report from a reviewed run on disk, as
    /// PNGs to look at:
    /// `REVIEW_PROFILE=<nervros.toml> REVIEW_RUNS=<runs folder> REVIEW_OBJECT=L9
    /// REVIEW_OUT=<folder> cargo test -p nervros-gui review_from_a_run -- --ignored`.
    #[test]
    #[ignore = "needs a reviewed run on disk"]
    fn review_from_a_run() {
        let var = |name: &str| std::env::var(name).unwrap_or_else(|_| panic!("{name} is not set"));
        let profile = Profile::load(Path::new(&var("REVIEW_PROFILE"))).unwrap();
        let out = PathBuf::from(var("REVIEW_OUT"));
        std::fs::create_dir_all(&out).unwrap();
        let mut view = ReviewView::new(&profile).unwrap();
        view.config.runs = PathBuf::from(var("REVIEW_RUNS"));
        view.refresh(true);
        let object = var("REVIEW_OBJECT");
        let view = std::rc::Rc::new(std::cell::RefCell::new(view));
        let shown = std::rc::Rc::clone(&view);
        let mut tab = crate::testkit::harness(egui::vec2(380.0, 1100.0), move |ui| {
            egui::Frame::new()
                .fill(theme::pan())
                .inner_margin(egui::Margin::same(14))
                .show(ui, |ui| shown.borrow_mut().tab(ui, &mut Vec::new()));
        });
        tab.run();
        tab.render()
            .unwrap()
            .save(out.join("review_tab.png"))
            .unwrap();
        view.borrow_mut().open(&object);
        let shown = std::rc::Rc::clone(&view);
        let mut page = crate::testkit::harness(egui::vec2(1280.0, 2400.0), move |ui| {
            shown.borrow_mut().page(ui, &mut Vec::new());
        });
        // Thumbnails decode on the first frames.
        page.run_steps(4);
        page.render()
            .unwrap()
            .save(out.join(format!("review_{object}.png")))
            .unwrap();
        drop(page);
        // Textures belong to the context that made them: the report's harness has its own.
        view.borrow_mut().thumbs = Thumbs::default();
        view.borrow_mut().page = None;
        view.borrow_mut().open_report();
        let shown = std::rc::Rc::clone(&view);
        let mut report = crate::testkit::harness(egui::vec2(1400.0, 1600.0), move |ui| {
            shown.borrow_mut().page(ui, &mut Vec::new());
        });
        report.run_steps(4);
        report
            .render()
            .unwrap()
            .save(out.join("review_report.png"))
            .unwrap();
    }
}
