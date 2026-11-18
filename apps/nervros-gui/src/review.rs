//! The review in the window: the Review tab (the newest run's objects with their verdicts) and
//! an object's page in place of the 3D view (why it is not a PASS, the checklist, the label,
//! every frame by side and posture, and the model calls). Everything is read from the run's
//! files, so a review run from the command line, or a recorded run, shows the same.

use std::collections::{BTreeMap, HashMap};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use nervros_core::profile::Profile;
use nervros_core::review::index::{Frame, ImageIndex};
use nervros_core::review::protocol::{self, Lang};
use nervros_core::review::rules::{Criterion, State, Verdict};
use nervros_core::review::rules::{Decision, DecisionKind};
use nervros_core::review::store::{ObjectDir, ReviewEvent, Site, StepState, VerdictFile};
use nervros_core::review::{ReviewConfig, ReviewFiles};
use rerun::external::egui;
use rerun::external::egui::{Color32, CornerRadius, RichText, Stroke};
use rerun::external::re_ui::ReButton;

use crate::chat::Action;
use crate::theme;

/// How often the open run's files are read again, so a review run elsewhere shows up.
const REREAD: Duration = Duration::from_secs(2);
/// Thumbnails kept decoded; past this the cache starts over.
const THUMBS: usize = 96;

/// A verdict's colour.
pub(crate) fn colour(v: Verdict) -> Color32 {
    match v {
        Verdict::Pass => theme::SUCCESS,
        Verdict::Fail => theme::ERROR,
        Verdict::NeedsReview => theme::WARN,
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
    let ink = if filled { theme::BG } else { colour };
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
        State::Ok => ("OK", theme::SUCCESS),
        State::Defect => ("DEFECT", theme::ERROR),
        State::Uncertain => ("UNCERTAIN", theme::WARN),
        State::NotApplicable => ("NOT APPLICABLE", theme::FAINT),
        State::NotInspected => ("NOT INSPECTED", theme::FAINT),
    };
    chip(
        ui,
        text,
        colour,
        state != State::NotApplicable && state != State::NotInspected,
    )
}

/// Decoded thumbnails by file.
#[derive(Default)]
pub(crate) struct Thumbs {
    cache: HashMap<PathBuf, Option<egui::TextureHandle>>,
}

impl Thumbs {
    /// The file as a texture at most `max_px` on its long side; none when it cannot be read.
    pub(crate) fn get(
        &mut self,
        ctx: &egui::Context,
        path: &Path,
        max_px: u32,
    ) -> Option<egui::TextureHandle> {
        // ponytail: starts over when full; least recently used if the page ever thrashes it.
        if self.cache.len() >= THUMBS {
            self.cache.clear();
        }
        self.cache
            .entry(path.to_path_buf())
            .or_insert_with(|| thumbnail(ctx, path, max_px))
            .clone()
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
    index: Option<ImageIndex>,
    timeline: Vec<ReviewEvent>,
    /// A frame shown large, by its file.
    enlarged: Option<(PathBuf, String)>,
}

/// The newest run's review, as the window shows it.
pub struct ReviewView {
    config: ReviewConfig,
    run: Option<PathBuf>,
    /// The objects with an image index, reviewed or not.
    objects: Vec<String>,
    site: Site,
    error: Option<String>,
    read: Option<Instant>,
    page: Option<Page>,
    thumbs: Thumbs,
    /// The review's files, for applying the rules again after a decision.
    files: Result<ReviewFiles, String>,
    /// Who decides, written on every decision.
    operator: String,
    /// Where the last protocol went, or why it did not.
    exported: Option<String>,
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
        Some(Self {
            files,
            operator,
            exported: None,
            config,
            run: None,
            objects: Vec::new(),
            site: Site::default(),
            error: None,
            read: None,
            page: None,
            thumbs: Thumbs::default(),
        })
    }

    /// Reads the newest run's files again, at most every two seconds unless `now`.
    pub fn refresh(&mut self, now: bool) {
        if !now && self.read.is_some_and(|t| t.elapsed() < REREAD) {
            return;
        }
        self.read = Some(Instant::now());
        let newest = std::fs::read_dir(&self.config.runs)
            .map_err(|e| format!("{}: {e}", self.config.runs.display()))
            .map(|dir| {
                dir.flatten()
                    .filter(|e| e.path().is_dir())
                    .filter_map(|e| Some((e.metadata().ok()?.modified().ok()?, e.path())))
                    .max_by_key(|(at, _)| *at)
                    .map(|(_, p)| p)
            });
        match newest {
            Ok(run) => {
                self.error = None;
                self.run = run;
            }
            Err(e) => self.error = Some(e),
        }
        let Some(run) = self.run.clone() else {
            self.objects.clear();
            self.site = Site::default();
            return;
        };
        self.objects = self.config.objects(&run);
        self.site = Site::gather(&run, |id| self.config.index_path(&run, id));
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
        let verdict = dir.as_ref().and_then(|d| {
            let text = std::fs::read_to_string(d.path().join("verdict.json")).ok()?;
            serde_json::from_str(&text).ok()
        });
        Page {
            object: object.to_owned(),
            verdict,
            index: ImageIndex::load(&self.config.index_path(run, object)).ok(),
            timeline: dir.map(|d| d.timeline()).unwrap_or_default(),
            enlarged: None,
        }
    }

    /// Opens an object's page.
    pub fn open(&mut self, object: &str) {
        self.refresh(true);
        if let Some(run) = self.run.clone() {
            self.page = Some(self.load(&run, object));
        }
    }

    /// Whether a page is open.
    pub fn is_open(&self) -> bool {
        self.page.is_some()
    }

    /// The Review tab.
    pub fn tab(&mut self, ui: &mut egui::Ui, actions: &mut Vec<Action>) {
        self.refresh(false);
        let noun = self.config.noun.clone();
        if let Some(e) = &self.error {
            ui.label(RichText::new(e).color(theme::ERROR));
            return;
        }
        let Some(run) = &self.run else {
            ui.label(
                RichText::new(format!(
                    "No {noun}s reviewed yet. Ask the robot to inspect one, or open a recorded run."
                ))
                .color(theme::DIM),
            );
            return;
        };
        theme::section(ui, "Run");
        ui.label(
            RichText::new(
                run.file_name()
                    .map_or_else(String::new, |n| n.to_string_lossy().into()),
            )
            .strong(),
        );
        ui.add_space(8.0);
        self.progress(ui);
        ui.add_space(10.0);
        theme::section(ui, &format!("{noun}s"));
        ui.add_space(2.0);
        let mut open = None;
        let reviewed: BTreeMap<&str, usize> = self
            .site
            .objects
            .iter()
            .enumerate()
            .map(|(k, o)| (o.object.as_str(), k))
            .collect();
        let pending: Vec<&String> = self
            .objects
            .iter()
            .filter(|id| !reviewed.contains_key(id.as_str()))
            .collect();
        for o in &self.site.objects {
            let response = theme::card()
                .show(ui, |ui| {
                    ui.set_width(ui.available_width());
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(&o.object).strong().size(14.0));
                        verdict_chip(ui, o.final_verdict, o.decided_by.as_deref());
                    });
                    if let Some(why) = o.reasons.first().or_else(|| o.unmet.first()) {
                        ui.add(
                            egui::Label::new(RichText::new(why).size(12.5).color(theme::DIM))
                                .truncate(),
                        );
                    }
                })
                .response
                .interact(egui::Sense::click())
                .on_hover_text("Open its page");
            if response.clicked() {
                open = Some(o.object.clone());
            }
            ui.add_space(4.0);
        }
        for id in pending {
            theme::row(
                ui,
                |ui| {
                    if ui.add(ReButton::new("Review now").small()).clicked() {
                        actions.push(Action::Say(format!("Review {noun} {id}")));
                    }
                },
                |ui| {
                    ui.label(RichText::new(id).strong());
                    ui.label(RichText::new("not reviewed yet").color(theme::FAINT));
                },
            );
        }
        self.protocol(ui);
        if let Some(id) = open {
            self.open(&id);
        }
    }

    /// Writes the run's protocol in German or English, and says where it went.
    fn protocol(&mut self, ui: &mut egui::Ui) {
        ui.add_space(10.0);
        theme::section(ui, "Protocol");
        let mut export = None;
        ui.horizontal(|ui| {
            for (label, lang) in [("Export, Deutsch", Lang::De), ("Export, English", Lang::En)] {
                if ui.add(ReButton::new(label).small()).clicked() {
                    export = Some(lang);
                }
            }
        });
        if let Some(note) = &self.exported {
            ui.add(egui::Label::new(RichText::new(note).size(12.0).color(theme::DIM)).wrap());
        }
        if let Some(lang) = export {
            self.exported = Some(match (&self.files, &self.run) {
                (Ok(files), Some(run)) => protocol::export(run, &self.config, files, lang)
                    .map_or_else(|e| format!("Not written: {e}"), |p| p.display().to_string()),
                (Err(e), _) => format!("Not written: {e}"),
                (Ok(_), None) => "No run to export".to_owned(),
            });
        }
    }

    /// The counts by verdict and the cost so far.
    fn progress(&self, ui: &mut egui::Ui) {
        let count = |v: Verdict| {
            self.site
                .objects
                .iter()
                .filter(|o| o.final_verdict == v)
                .count()
        };
        ui.horizontal_wrapped(|ui| {
            ui.label(
                RichText::new(format!(
                    "{} found, {} reviewed",
                    self.objects.len(),
                    self.site.objects.len()
                ))
                .color(theme::DIM),
            );
            for v in [Verdict::Fail, Verdict::NeedsReview, Verdict::Pass] {
                chip(ui, &format!("{} {}", count(v), word(v)), colour(v), true);
            }
        });
        ui.label(
            RichText::new(format!(
                "{} model calls, ${:.2}",
                self.site.calls, self.site.usd
            ))
            .size(12.0)
            .color(theme::FAINT),
        );
    }

    /// The object's page; false once it is closed.
    pub fn page(&mut self, ui: &mut egui::Ui, actions: &mut Vec<Action>) -> bool {
        self.refresh(false);
        let (Some(page), Some(run)) = (self.page.as_mut(), self.run.clone()) else {
            return false;
        };
        let noun = self.config.noun.clone();
        let mut close = ui.input(|i| i.key_pressed(egui::Key::Escape));
        let mut decide = None;
        let operator = &mut self.operator;
        let questions: BTreeMap<String, String> = self
            .files
            .as_ref()
            .map(|f| {
                f.checklist
                    .items
                    .iter()
                    .filter(|i| !i.review_question.is_empty())
                    .map(|i| (i.id.clone(), i.review_question.clone()))
                    .collect()
            })
            .unwrap_or_default();
        let folder = self
            .config
            .index_path(&run, &page.object)
            .parent()
            .map(Path::to_path_buf)
            .unwrap_or_default();
        let thumbs = &mut self.thumbs;
        egui::Frame::new()
            .fill(theme::BG)
            .inner_margin(egui::Margin::symmetric(24, 16))
            .show(ui, |ui| {
                egui::ScrollArea::vertical()
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            if ui
                                .add(ReButton::new("Back to the 3D view").small())
                                .clicked()
                            {
                                close = true;
                            }
                        });
                        ui.add_space(8.0);
                        header(ui, &noun, page);
                        ui.add_space(12.0);
                        if let Some(v) = &page.verdict {
                            why_not(ui, v);
                            ui.add_space(12.0);
                            if v.outcome.final_verdict == Verdict::NeedsReview {
                                decide = queue(ui, v, &questions, operator);
                                ui.add_space(12.0);
                            }
                            checklist(
                                ui,
                                v,
                                page.index.as_ref(),
                                &folder,
                                thumbs,
                                &mut page.enlarged,
                            );
                        } else {
                            ui.label(RichText::new("Not reviewed yet.").color(theme::DIM));
                            if ui.add(ReButton::new("Review now")).clicked() {
                                actions.push(Action::Say(format!("Review {noun} {}", page.object)));
                            }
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
        if let Err(e) = applied {
            self.error = Some(format!("the decision was not kept: {e}"));
        }
        if let Err(e) = Site::gather(run, |id| self.config.index_path(run, id)).write(run) {
            tracing::warn!(error = %e, "the review's site summary was not written");
        }
        self.refresh(true);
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
    theme::status_card(ui, theme::WARN, |ui| {
        ui.set_width(ui.available_width());
        ui.label(RichText::new("Needs your eyes").strong().size(15.0));
        ui.horizontal(|ui| {
            ui.label(RichText::new("Your name").color(theme::DIM));
            ui.add(egui::TextEdit::singleline(operator).desired_width(160.0));
        });
        let named = !operator.trim().is_empty();
        for u in decidable {
            ui.add_space(6.0);
            let question = questions.get(&u.key).unwrap_or(&u.sentence);
            ui.add(egui::Label::new(RichText::new(question).size(14.0)).wrap());
            ui.add(
                egui::Label::new(RichText::new(&u.sentence).size(12.0).color(theme::DIM)).wrap(),
            );
            ui.horizontal(|ui| {
                for (label, kind) in [("OK", DecisionKind::Ok), ("Defect", DecisionKind::Defect)] {
                    let button = ui.add_enabled(named, ReButton::new(label).small());
                    if button.clicked() {
                        decide = Some(Decide {
                            key: u.key.clone(),
                            kind,
                        });
                    }
                }
                if !named {
                    ui.label(
                        RichText::new("give your name first")
                            .size(12.0)
                            .color(theme::FAINT),
                    );
                }
            });
        }
    });
    decide
}

/// The title, the verdict, and what the review cost.
fn header(ui: &mut egui::Ui, noun: &str, page: &Page) {
    ui.horizontal(|ui| {
        let mut title = noun.to_owned();
        if let Some(first) = title.get_mut(..1) {
            first.make_ascii_uppercase();
        }
        ui.label(
            RichText::new(format!("{title} {}", page.object))
                .size(24.0)
                .strong(),
        );
        if let Some(v) = &page.verdict {
            ui.add_space(6.0);
            verdict_chip(ui, v.outcome.final_verdict, v.outcome.decided_by.as_deref());
        }
    });
    let Some(v) = &page.verdict else {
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
            "{kind} · {} model calls · ${:.3} · {:.0} s · reviewed {} · {}",
            v.calls,
            v.usd,
            v.seconds,
            v.today,
            models.join(", ")
        ))
        .size(12.5)
        .color(theme::FAINT),
    );
}

/// Why it fails, or what a pass still lacks.
fn why_not(ui: &mut egui::Ui, v: &VerdictFile) {
    let o = &v.outcome;
    if o.final_verdict == Verdict::Pass {
        return;
    }
    theme::status_card(ui, colour(o.final_verdict), |ui| {
        ui.set_width(ui.available_width());
        let title = if o.final_verdict == Verdict::Fail {
            "Why it fails"
        } else {
            "Why not PASS?"
        };
        ui.label(RichText::new(title).strong().size(15.0));
        ui.add_space(4.0);
        for reason in &o.reasons {
            bullet(ui, theme::ERROR, reason);
        }
        for u in &o.unmet {
            bullet(ui, theme::WARN, &u.sentence);
        }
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
    theme::section(ui, "Checklist");
    ui.add_space(4.0);
    let rank = |c: &Criterion| match c.state {
        State::Defect => 0,
        State::Uncertain => 1,
        _ => 2,
    };
    let mut rows: Vec<&Criterion> = v.outcome.criteria.iter().collect();
    rows.sort_by_key(|c| rank(c));
    rows.push(&v.outcome.label_present);
    rows.push(&v.outcome.label_in_date);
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
                        .fill(theme::ACCENT),
                );
                ui.vertical(|ui| {
                    ui.add(
                        egui::Label::new(RichText::new(&c.reason).size(12.5).color(theme::DIM))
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
        "{} · {} side · {} · {} · station {}",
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
            ui.label(RichText::new(&frame.id).size(11.0).color(theme::FAINT));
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
    theme::section(ui, "Evidence");
    ui.add_space(4.0);
    let sides = [Side::Front, Side::Left, Side::Back, Side::Right];
    let mut postures: Vec<&str> = index.frames.iter().map(|f| f.posture.as_str()).collect();
    postures.sort_unstable();
    postures.dedup();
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
                ui.label(RichText::new(posture.replace('_', " ")).color(theme::DIM));
                for side in sides {
                    let frames: Vec<&Frame> = index
                        .frames
                        .iter()
                        .filter(|f| f.side == side && f.posture == posture)
                        .collect();
                    ui.horizontal(|ui| {
                        if frames.is_empty() {
                            ui.label(RichText::new("not reached").size(11.5).color(theme::FAINT));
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
                .color(theme::ROBOT),
            );
        }
    }
}

/// The model calls, one line each, with what the model saw.
fn timeline(ui: &mut egui::Ui, events: &[ReviewEvent]) {
    theme::section(ui, "Model calls");
    ui.add_space(4.0);
    // The last word on each call: a call's answer replaces its start.
    let mut steps: BTreeMap<usize, &ReviewEvent> = BTreeMap::new();
    for e in events {
        if let ReviewEvent::Step { n, .. } = e {
            steps.insert(*n, e);
        }
    }
    for e in steps.values() {
        if let ReviewEvent::Step {
            n,
            state,
            lines,
            model,
            ..
        } = e
        {
            let colour = match state {
                StepState::Running => theme::INFO,
                StepState::Done => theme::SUCCESS,
                StepState::Failed => theme::ERROR,
            };
            let id = ui.id().with(("review-step", n));
            let label = RichText::new(format!(
                "#{n} {} · {}",
                crate::chat::review::step_words(e),
                model.as_deref().unwrap_or("no model")
            ))
            .color(colour);
            theme::disclosure(ui, id, label, |ui| {
                for line in lines {
                    ui.add(
                        egui::Label::new(RichText::new(line).size(12.0).color(theme::DIM)).wrap(),
                    );
                }
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use egui_kittest::Harness;

    use super::*;

    /// Draws the Review tab and an object's page from a reviewed run on disk, as PNGs to look at:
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
        let mut tab = Harness::builder()
            .wgpu()
            .with_size(egui::vec2(380.0, 1100.0))
            .build_ui(move |ui| {
                egui::Frame::new()
                    .fill(theme::BG)
                    .inner_margin(egui::Margin::same(14))
                    .show(ui, |ui| shown.borrow_mut().tab(ui, &mut Vec::new()));
            });
        crate::testkit::style_for_tests(&tab.ctx);
        tab.run();
        tab.render()
            .unwrap()
            .save(out.join("review_tab.png"))
            .unwrap();
        view.borrow_mut().open(&object);
        let shown = std::rc::Rc::clone(&view);
        let mut page = Harness::builder()
            .wgpu()
            .with_size(egui::vec2(1280.0, 2400.0))
            .build_ui(move |ui| {
                shown.borrow_mut().page(ui, &mut Vec::new());
            });
        crate::testkit::style_for_tests(&page.ctx);
        // Thumbnails decode on the first frames.
        page.run_steps(4);
        page.render()
            .unwrap()
            .save(out.join(format!("review_{object}.png")))
            .unwrap();
    }
}
