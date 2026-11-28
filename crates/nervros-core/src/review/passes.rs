//! The review loop for one object: an overview per image set (the type), screening per height
//! band and image set, the closer looks a model asks for, and a second model's confirmation when
//! nothing failed. Each call is a fresh single-turn request with its crops, logged so `--replay`
//! answers it again without the network; the rules, not the models, give the verdict.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::time::Instant;

use async_trait::async_trait;
use image::codecs::jpeg::JpegEncoder;

use super::ask::{self, Prompts, Reply};
use super::checklist::{Band, Checklist, Item};
use super::index::{Frame, ImageIndex};
use super::register::Register;
use super::rules::{self, Finding, ImageSet, Inputs, Pass, RulesConfig, Status, TypeAnswer};
use super::select::{self, Rect};
use super::store::{
    CallLog, Findings, ObjectDir, ReviewEvent, SeenText, StepImage, StepState, VerdictFile, sha256,
};
use super::{ReviewConfig, ReviewError, models, parts};
use crate::llm::{Answer, Ask, ImageFormat, ImageInput, Llm, Shot};
use crate::providers::Role;
use crate::providers::budget::Tokens;

/// The review's one way to a model, so tests can script the answers.
#[async_trait]
pub trait Asker: Send + Sync {
    /// Runs one call for `role`, the reply bound to `schema` where the provider can enforce it.
    async fn ask(
        &self,
        role: Role,
        preamble: &str,
        prompt: &str,
        images: Vec<Shot>,
        schema: &schemars::Schema,
    ) -> Result<Answer, String>;

    /// What an answer cost, US dollars.
    fn usd(&self, answer: &Answer) -> f64;
}

#[async_trait]
impl Asker for Llm {
    async fn ask(
        &self,
        role: Role,
        preamble: &str,
        prompt: &str,
        images: Vec<Shot>,
        schema: &schemars::Schema,
    ) -> Result<Answer, String> {
        let ask = Ask {
            role,
            preamble,
            prompt,
            images,
            schema: Some(schema),
        };
        Llm::ask(self, ask).await.map_err(|e| e.to_string())
    }

    fn usd(&self, a: &Answer) -> f64 {
        let tokens = Tokens {
            input: a.input_tokens,
            cached: a.cached_tokens,
            cache_write: a.cache_write_tokens,
            output: a.output_tokens,
        };
        self.router()
            .config()
            .model(&a.model)
            .and_then(|m| m.price.as_ref())
            .map_or(0.0, |p| p.cost(tokens))
    }
}

/// One question to a decision model: its key, the question, and what yes and no mean.
#[derive(Debug, Clone)]
pub struct Question {
    /// The item's id, the answer's key.
    pub id: String,
    /// The question.
    pub text: String,
    /// What a yes means.
    pub yes: String,
    /// What a no means.
    pub no: String,
}

/// A decision model's answer as sent, the model and its cost.
#[derive(Debug, Clone)]
pub struct Decided {
    /// The answer, JSON as the API sent it, for the log and replay.
    pub raw: String,
    /// The model that answered.
    pub model: String,
    /// Its cost, US dollars.
    pub usd: f64,
    /// The input tokens it billed.
    pub tokens: u64,
}

/// The review's way to a decision model: yes/no questions over a shared intro and images, a
/// probability each.
#[async_trait]
pub trait Decider: Send + Sync {
    /// Asks every question over `intro` and `images` at once.
    async fn decide(
        &self,
        intro: &str,
        images: Vec<Shot>,
        questions: &[Question],
    ) -> Result<Decided, String>;
}

/// A decision model on Gemini's Decisions API, through the model client and its quotas.
pub struct GeminiDecider<'a> {
    /// The models.
    pub llm: &'a Llm,
    /// The model's id in the models file.
    pub model: String,
    /// The detail the photos are seen at: `low`, `medium`, `high` or `ultra_high`.
    pub resolution: String,
}

#[async_trait]
impl Decider for GeminiDecider<'_> {
    async fn decide(
        &self,
        intro: &str,
        images: Vec<Shot>,
        questions: &[Question],
    ) -> Result<Decided, String> {
        use base64::Engine as _;
        let mut input = vec![serde_json::json!({ "type": "text", "text": intro })];
        input.extend(images.iter().map(|s| {
            serde_json::json!({
                "type": "image",
                "mime_type": "image/jpeg",
                "resolution": self.resolution,
                "data": base64::engine::general_purpose::STANDARD.encode(&s.image.bytes),
            })
        }));
        let asked: serde_json::Map<String, serde_json::Value> = questions
            .iter()
            .map(|q| {
                let question = serde_json::json!({
                    "type": "noul",
                    "instructions": q.text,
                    "criteria": { "true_description": q.yes, "false_description": q.no },
                });
                (q.id.clone(), question)
            })
            .collect();
        let (answer, tokens) = self
            .llm
            .decide(&self.model, input.into(), asked.into())
            .await
            .map_err(|e| e.to_string())?;
        let usd = self
            .llm
            .router()
            .config()
            .model(&self.model)
            .and_then(|m| m.price.as_ref())
            .map_or(0.0, |p| {
                p.cost(Tokens {
                    input: tokens,
                    cached: 0,
                    cache_write: 0,
                    output: 0,
                })
            });
        Ok(Decided {
            raw: answer.to_string(),
            model: self.model.clone(),
            usd,
            tokens,
        })
    }
}

/// Each answer's probability of yes from a decision model's answer, by question key.
///
/// # Errors
///
/// When the answer is not JSON or holds no answers.
pub fn probabilities(raw: &str) -> Result<Vec<(String, f64)>, String> {
    let answer: serde_json::Value = serde_json::from_str(raw).map_err(|e| e.to_string())?;
    let answers = answer["answers"]
        .as_object()
        .ok_or_else(|| "the decision model sent no answers".to_owned())?;
    Ok(answers
        .iter()
        .filter_map(|(id, a)| Some((id.clone(), a["noul"].as_f64()?)))
        .collect())
}

/// Everything a review reads, loaded once.
pub struct Reviewer<'a> {
    /// The profile's `[review]`.
    pub config: &'a ReviewConfig,
    /// The checklist.
    pub checklist: &'a Checklist,
    /// The rules.
    pub rules: &'a RulesConfig,
    /// The prompt files.
    pub prompts: &'a Prompts,
    /// The register, if the site gave one.
    pub register: Option<&'a Register>,
    /// The way to the models.
    pub asker: &'a dyn Asker,
    /// The date the rules apply on.
    pub today: String,
    /// Answer from the call logs only, never the network.
    pub replay: bool,
    /// Hashes of the checklist, the rules and the prompts, for the verdict file.
    pub hashes: Vec<(String, String)>,
    /// Turns true to end the review before its next call; what it has not asked counts as
    /// unanswered.
    pub stop: Option<tokio::sync::watch::Receiver<bool>>,
    /// A decision model asked beside each screening, when the rules give it a `decide` rule.
    pub decider: Option<&'a dyn Decider>,
}

/// Runs the profile's `after_review` command for an object whose verdict is written: `{run}`
/// and `{object}` in its words stand for the run folder and the object's id, and its output goes
/// to the object's `after.log` in `dir`. A command that fails or cannot start is logged there,
/// never raised: it informs the protocol only.
async fn after_review(command: &[String], dir: &Path, object: &str) {
    let Some((program, args)) = command.split_first() else {
        return;
    };
    let run = dir
        .parent()
        .and_then(Path::parent)
        .unwrap_or(dir)
        .display()
        .to_string();
    let fill = |word: &String| word.replace("{run}", &run).replace("{object}", object);
    let (program, args): (String, Vec<String>) = (fill(program), args.iter().map(fill).collect());
    let done = tokio::task::spawn_blocking(move || {
        std::process::Command::new(program).args(args).output()
    })
    .await;
    let log = match done {
        Ok(Ok(out)) => format!(
            "{}\n{}{}",
            out.status,
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        ),
        Ok(Err(e)) => format!("not started: {e}\n"),
        Err(e) => format!("not finished: {e}\n"),
    };
    if let Err(e) = std::fs::write(dir.join("after.log"), log) {
        tracing::warn!(error = %e, "after-review log not written");
    }
}

/// A call's images: the frames' crops, then any closer views, each with the frame it came from.
struct Sent<'f> {
    shots: Vec<Shot>,
    steps: Vec<StepImage>,
    frames: Vec<&'f Frame>,
    rects: Vec<Rect>,
}

/// One review's running state.
struct State {
    dir: ObjectDir,
    folder: PathBuf,
    object: String,
    n: usize,
    usd: f64,
    zooms: u32,
    started: Instant,
    /// The logged calls' own time, which a replay reports as the review's.
    replayed: std::time::Duration,
    findings: Vec<Finding>,
    types: Vec<TypeAnswer>,
    texts: Vec<SeenText>,
    complete: bool,
    logs: BTreeMap<String, CallLog>,
}

impl Reviewer<'_> {
    /// Reviews `object` of `run`, reporting each step to `on_event` and writing its files.
    ///
    /// # Errors
    ///
    /// When the image index cannot be read or the review's files cannot be written; a model
    /// that fails is no error (its items count as unanswered).
    #[expect(
        clippy::too_many_lines,
        reason = "the passes in order, read top to bottom"
    )]
    pub async fn review_object(
        &self,
        run: &Path,
        object: &str,
        on_event: &(dyn Fn(&ReviewEvent) + Sync),
    ) -> Result<VerdictFile, ReviewError> {
        let path = self.config.index_path(run, object);
        let index = ImageIndex::load(&path)?;
        let dir = ObjectDir::create(run, object)?;
        dir.restart(self.replay)?;
        let logs = if self.replay {
            dir.calls()
                .into_iter()
                .map(|l| (l.key.clone(), l))
                .collect()
        } else {
            BTreeMap::new()
        };
        let mut st = State {
            dir,
            folder: path.parent().map(Path::to_path_buf).unwrap_or_default(),
            object: object.to_owned(),
            n: 0,
            usd: 0.0,
            zooms: 0,
            started: Instant::now(),
            replayed: std::time::Duration::ZERO,
            findings: Vec::new(),
            types: Vec::new(),
            texts: Vec::new(),
            complete: true,
            logs,
        };
        emit(
            &st,
            on_event,
            &ReviewEvent::Started {
                object: object.to_owned(),
                run: run.to_path_buf(),
            },
        );

        let usable = select::usable(&index, self.rules);
        let (a, b) = select::split(&usable);
        for (set, frames) in [(ImageSet::A, &a), (ImageSet::B, &b)] {
            let chosen = select::overview(frames, 3);
            if !chosen.is_empty() {
                self.call(
                    &mut st,
                    on_event,
                    Pass::Overview,
                    set,
                    None,
                    &chosen,
                    &[],
                    true,
                )
                .await;
            }
        }
        let fails = index
            .flags
            .iter()
            .any(|f| self.rules.fail_flags.contains(f));
        if !fails {
            for band in Band::ALL {
                let items: Vec<&Item> = self.checklist.asked_in(band).collect();
                for (set, frames) in [(ImageSet::A, &a), (ImageSet::B, &b)] {
                    let chosen = select::for_band(frames, band, 4);
                    if !items.is_empty() && !chosen.is_empty() {
                        self.screen(&mut st, on_event, set, band, &chosen, &items)
                            .await;
                        self.decide(&mut st, on_event, set, band, &chosen, &items)
                            .await;
                    }
                }
            }
            self.confirm(&mut st, on_event, &index, (&usable, &a, &b))
                .await;
            if self.config.part_crops {
                self.parts(&mut st, on_event, &index, (&a, &b)).await;
            }
        }

        let decisions = st.dir.decisions()?;
        let outcome = self.evaluate(&index, &st, &decisions);
        st.dir.findings(&Findings {
            findings: st.findings.clone(),
            types: st.types.clone(),
        })?;
        let seconds = if self.replay {
            st.replayed.as_secs_f64()
        } else {
            st.started.elapsed().as_secs_f64()
        };
        let verdict = VerdictFile {
            object: object.to_owned(),
            outcome: outcome.clone(),
            calls: st.n,
            usd: st.usd,
            seconds,
            today: self.today.clone(),
            hashes: self.hashes.clone(),
            texts: st.texts.clone(),
        };
        st.dir.verdict(&verdict)?;
        if !self.replay {
            after_review(&self.config.after_review, st.dir.path(), object).await;
        }
        emit(
            &st,
            on_event,
            &ReviewEvent::Verdict {
                object: object.to_owned(),
                outcome: Box::new(outcome),
            },
        );
        emit(
            &st,
            on_event,
            &ReviewEvent::Finished {
                object: object.to_owned(),
                calls: st.n,
                usd: st.usd,
                seconds,
            },
        );
        Ok(verdict)
    }

    /// The decision model's P(defect) for each item of a band in one image set: a defect
    /// vote at or above the rule's `defect_p`, an ok at or below its `ok_p`, nothing between.
    /// A failed or refused call adds nothing: the model is a voter beside the screening.
    #[expect(
        clippy::too_many_lines,
        reason = "one call: ask or replay, log, answers, event"
    )]
    async fn decide(
        &self,
        st: &mut State,
        on_event: &(dyn Fn(&ReviewEvent) + Sync),
        set: ImageSet,
        band: Band,
        chosen: &[&Frame],
        items: &[&Item],
    ) {
        let (Some(decider), Some(rule)) = (self.decider, self.rules.decide) else {
            return;
        };
        if !self.within_limits(st) {
            return;
        }
        st.n += 1;
        let n = st.n;
        let Ok(batch) = images(st, n, chosen, &[]) else {
            return;
        };
        let noun = &self.config.noun;
        let questions: Vec<Question> = items
            .iter()
            .map(|i| {
                let defect_text = if i.defect_looks_like.is_empty() {
                    i.en.clone()
                } else {
                    i.defect_looks_like.join("; ")
                };
                let sound_text = if i.ok_looks_like.is_empty() {
                    "the part is present and sound".to_owned()
                } else {
                    i.ok_looks_like.join("; ")
                };
                Question {
                    id: i.id.clone(),
                    text: format!(
                        "Does at least one photo show this {noun} defect: {defect_text}?"
                    ),
                    yes: format!("A photo clearly shows: {defect_text}."),
                    no: format!(
                        "The part looks sound ({sound_text}), or no photo shows it clearly."
                    ),
                }
            })
            .collect();
        let intro = format!(
            "Photos of one {noun}, taken by an inspection robot. Judge only this {noun}, not \
             other objects."
        );
        let asked = questions.iter().fold(String::new(), |mut out, q| {
            let _ = writeln!(out, "{}: {}", q.id, q.text);
            out
        });
        let image_hashes: String = batch.shots.iter().map(|s| sha256(&s.image.bytes)).collect();
        let key = sha256(format!("decide\n{intro}\n{asked}\n{image_hashes}").as_bytes());
        let mut step = ReviewEvent::Step {
            object: st.object.clone(),
            n,
            pass: Pass::Decide,
            band: Some(band.name().to_owned()),
            set,
            model: None,
            images: batch.steps.clone(),
            state: StepState::Running,
            lines: Vec::new(),
        };
        emit(st, on_event, &step);
        let started = Instant::now();
        let answered = if self.replay {
            st.logs
                .get(&key)
                .map(|old| {
                    st.usd += old.usd;
                    st.replayed += std::time::Duration::from_millis(old.ms);
                    Decided {
                        raw: old.raw.clone(),
                        model: old.model.clone(),
                        usd: old.usd,
                        tokens: old.input_tokens,
                    }
                })
                .ok_or_else(|| "no logged answer for this call (replay)".to_owned())
        } else {
            decider
                .decide(&intro, batch.shots.clone(), &questions)
                .await
        };
        let p = answered
            .as_ref()
            .map_err(Clone::clone)
            .and_then(|d| probabilities(&d.raw));
        if !self.replay {
            let got = answered.as_ref().ok();
            if let Some(d) = got {
                st.usd += d.usd;
            }
            let log = CallLog {
                n,
                key,
                role: "decide".to_owned(),
                pass: Pass::Decide,
                set,
                model: got.map(|d| d.model.clone()).unwrap_or_default(),
                preamble_sha256: sha256(intro.as_bytes()),
                prompt: asked,
                images: batch
                    .steps
                    .iter()
                    .cloned()
                    .zip(batch.shots.iter().map(|s| sha256(&s.image.bytes)))
                    .collect(),
                raw: got.map(|d| d.raw.clone()).unwrap_or_default(),
                reply: None,
                error: p.as_ref().err().cloned(),
                input_tokens: got.map_or(0, |d| d.tokens),
                output_tokens: 0,
                cached_tokens: 0,
                usd: got.map_or(0.0, |d| d.usd),
                ms: u64::try_from(started.elapsed().as_millis()).unwrap_or(u64::MAX),
            };
            if let Err(e) = st.dir.call(&log) {
                tracing::warn!(error = %e, "review call log not written");
            }
        }
        let model = answered.map(|d| d.model).unwrap_or_default();
        let lines = match &p {
            Ok(p) => p
                .iter()
                .map(|(id, p)| format!("{id}: p(defect) {p:.2}"))
                .collect(),
            Err(e) => vec![e.clone()],
        };
        if let ReviewEvent::Step {
            model: m,
            state,
            lines: l,
            ..
        } = &mut step
        {
            *m = (!model.is_empty()).then(|| model.clone());
            *state = if p.is_ok() {
                StepState::Done
            } else {
                StepState::Failed
            };
            *l = lines;
        }
        emit(st, on_event, &step);
        let Ok(p) = p else {
            return;
        };
        for (id, p) in p {
            let (status, confidence) = if p >= rule.defect_p {
                let sure = if p >= 0.9 {
                    rules::Confidence::High
                } else {
                    rules::Confidence::Medium
                };
                (Status::Defect, sure)
            } else if p <= rule.ok_p {
                (Status::Ok, rules::Confidence::High)
            } else {
                continue;
            };
            st.findings.push(Finding {
                band: Some(band),
                item: id,
                status,
                confidence,
                pass: Pass::Decide,
                set,
                model: model.clone(),
                sides: batch.frames.iter().map(|f| f.side).collect(),
                evidence: batch.frames.iter().map(|f| f.id.clone()).collect(),
                observation: format!("the decision model gave p(defect) {p:.2}"),
            });
        }
    }

    /// The confirming model over every band, when nothing failed yet; then, with
    /// `recheck_lone_defects`, its second look on each image set alone at a defect it alone saw.
    async fn confirm<'f>(
        &self,
        st: &mut State,
        on_event: &(dyn Fn(&ReviewEvent) + Sync),
        index: &ImageIndex,
        (usable, a, b): (&[&'f Frame], &[&'f Frame], &[&'f Frame]),
    ) {
        let interim = self.evaluate(index, st, &[]);
        if !interim.reasons.is_empty() {
            return;
        }
        let kind = interim.agreed_type.as_deref();
        let mut claimed: Vec<(Band, Vec<&Item>)> = Vec::new();
        for band in Band::ALL {
            let items: Vec<&Item> = self
                .checklist
                .asked_in(band)
                .filter(|i| i.mandatory && i.applies(kind))
                .collect();
            let chosen = select::for_band(usable, band, 6);
            if items.is_empty() || chosen.is_empty() {
                continue;
            }
            let reply = self
                .call(
                    st,
                    on_event,
                    Pass::Confirm,
                    ImageSet::All,
                    Some(band),
                    &chosen,
                    &items,
                    true,
                )
                .await;
            let Some((reply, _)) = reply else {
                continue;
            };
            let defects: Vec<&Item> = items
                .into_iter()
                .filter(|i| {
                    reply
                        .items
                        .iter()
                        .any(|x| x.item == i.id && x.status == ask::Said::Defect)
                })
                .collect();
            if !defects.is_empty() {
                claimed.push((band, defects));
            }
        }
        if !self.rules.recheck_lone_defects {
            return;
        }
        let now = self.evaluate(index, st, &[]);
        for (band, items) in claimed {
            // A defect the rules already count needs no second look.
            let lone: Vec<&Item> = items
                .into_iter()
                .filter(|i| {
                    now.criteria
                        .iter()
                        .any(|c| c.item == i.id && c.state != rules::State::Defect)
                })
                .collect();
            if lone.is_empty() {
                continue;
            }
            for (set, frames) in [(ImageSet::A, a), (ImageSet::B, b)] {
                let chosen = select::for_band(frames, band, 4);
                if !chosen.is_empty() {
                    self.call(
                        st,
                        on_event,
                        Pass::Recheck,
                        set,
                        Some(band),
                        &chosen,
                        &lone,
                        false,
                    )
                    .await;
                }
            }
        }
    }

    fn evaluate(
        &self,
        index: &ImageIndex,
        st: &State,
        decisions: &[rules::Decision],
    ) -> rules::Outcome {
        rules::evaluate(&Inputs {
            checklist: self.checklist,
            rules: self.rules,
            flags: &index.flags,
            type_hint: &index.type_hint,
            types: &st.types,
            findings: &st.findings,
            codes: &index.codes,
            model_parts: models::matched_parts(
                self.config.models.as_deref(),
                index.matched_model.as_ref(),
                self.rules.model_fit_max_error_m,
            )
            .as_ref(),
            register: self.register,
            decisions,
            today: &self.today,
            complete: st.complete,
        })
    }

    /// A screening call and the closer looks its replies ask for.
    async fn screen(
        &self,
        st: &mut State,
        on_event: &(dyn Fn(&ReviewEvent) + Sync),
        set: ImageSet,
        band: Band,
        chosen: &[&Frame],
        items: &[&Item],
    ) {
        let Some(mut reply) = self
            .call(
                st,
                on_event,
                Pass::Screening,
                set,
                Some(band),
                chosen,
                items,
                false,
            )
            .await
        else {
            return;
        };
        let mut turns = 0;
        while !reply.0.look_closer.is_empty()
            && turns < self.rules.max_zoom_turns
            && st.zooms < self.rules.max_zoom_per_object
        {
            turns += 1;
            st.zooms += 1;
            let mut closer = Vec::new();
            for look in reply.0.look_closer.iter().take(3) {
                let Some(i) = reply.1.steps.iter().position(|s| s.letter == look.image) else {
                    continue;
                };
                let frame = reply.1.frames[i];
                let rect = select::zoom_rect(
                    reply.1.rects[i],
                    look.bbox,
                    1.5,
                    256.0,
                    frame.intrinsics.width,
                    frame.intrinsics.height,
                );
                emit(
                    st,
                    on_event,
                    &ReviewEvent::Zoom {
                        object: st.object.clone(),
                        image: look.image.clone(),
                        bbox: look.bbox,
                        why: look.why.clone(),
                    },
                );
                closer.push((
                    frame,
                    rect,
                    format!("closer view of image {} ({})", look.image, look.why),
                ));
            }
            if closer.is_empty() {
                break;
            }
            let note = format!(
                "\n\nYour previous answer was:\n{}\nThe last images are the closer views you asked for. Answer every check again.",
                serde_json::to_string(&reply.0).unwrap_or_default()
            );
            match self
                .send(
                    st,
                    on_event,
                    Pass::Zoom,
                    set,
                    Some(band),
                    chosen,
                    &closer,
                    items,
                    false,
                    &note,
                )
                .await
            {
                Some(next) => reply = next,
                None => break,
            }
        }
    }

    /// Each checklist item the other passes left unsettled, asked once more per band and image
    /// set on crops of its own parts (`[review] part_crops`): the object's closest model placed at
    /// the fitted pose, each of the item's meshes cut to the band and projected into the set's
    /// frames, the frame that shows it largest. Nothing once an item failed, without a fitted box
    /// or when no model fits. The rules count the answers as closer looks: a defect is a vote, and
    /// an ok still needs the confirming model's ok to make a PASS.
    async fn parts<'f>(
        &self,
        st: &mut State,
        on_event: &(dyn Fn(&ReviewEvent) + Sync),
        index: &ImageIndex,
        (a, b): (&[&'f Frame], &[&'f Frame]),
    ) {
        let (Some(pose), Some(size)) = (index.pose, index.size) else {
            return;
        };
        let interim = self.evaluate(index, st, &[]);
        let open: std::collections::BTreeSet<&str> = interim
            .criteria
            .iter()
            .filter(|c| c.state == rules::State::Uncertain)
            .map(|c| c.item.as_str())
            .collect();
        if !interim.reasons.is_empty() || open.is_empty() {
            return;
        }
        let library = self
            .config
            .models
            .as_deref()
            .map(models::load)
            .unwrap_or_default();
        // The model the localizer named by shape, else the closest by size.
        let named = index
            .matched_model
            .as_ref()
            .and_then(|m| library.iter().find(|e| e.name == m.name));
        let Some(model) =
            named.or_else(|| models::pick(&library, size, interim.agreed_type.as_deref()))
        else {
            return;
        };
        let placement = models::placement(model, [pose[0], pose[1], pose[2]], pose[3], size);
        // Bands by height in the model's own frame, z up from its lowest point: a lying object
        // carries a fail flag and gets no band passes.
        let floor = model.min_m[2];
        let top = floor + model.size_m[2];
        let heights = &self.checklist.bands;
        let area = |r: &Rect| u64::from(r.2) * u64::from(r.3);
        for item in self
            .checklist
            .items
            .iter()
            .filter(|i| i.asked() && open.contains(i.id.as_str()))
        {
            let Some(boxes) = model.part_boxes.get(&item.id) else {
                continue;
            };
            for &band in &item.bands {
                let (lo, hi) = heights.range(band, floor, top);
                let cut: Vec<models::PartBox> = boxes
                    .iter()
                    .filter_map(|m| parts::clip_z(m, lo, hi))
                    .collect();
                for (set, frames) in [(ImageSet::A, a), (ImageSet::B, b)] {
                    let mut crops: Vec<(&'f Frame, Rect, String)> = cut
                        .iter()
                        .enumerate()
                        .filter_map(|(k, part)| {
                            frames
                                .iter()
                                .filter_map(|f| {
                                    parts::part_rect(
                                        std::slice::from_ref(part),
                                        placement,
                                        f,
                                        PART_MARGIN,
                                    )
                                    .map(|r| (*f, r))
                                })
                                .max_by_key(|(_, r)| area(r))
                                .map(|(f, r)| {
                                    let what =
                                        format!("part {} of {} for {}", k + 1, cut.len(), item.id);
                                    (f, r, what)
                                })
                        })
                        .collect();
                    crops.sort_by_key(|(_, r, _)| std::cmp::Reverse(area(r)));
                    crops.truncate(PART_CROPS);
                    if !crops.is_empty() {
                        self.send(
                            st,
                            on_event,
                            Pass::Zoom,
                            set,
                            Some(band),
                            &[],
                            &crops,
                            &[item],
                            false,
                            PART_NOTE,
                        )
                        .await;
                    }
                }
            }
        }
    }

    /// One call with no closer views.
    #[expect(clippy::too_many_arguments, reason = "one call's whole description")]
    async fn call<'f>(
        &self,
        st: &mut State,
        on_event: &(dyn Fn(&ReviewEvent) + Sync),
        pass: Pass,
        set: ImageSet,
        band: Option<Band>,
        chosen: &[&'f Frame],
        items: &[&Item],
        kinds: bool,
    ) -> Option<(Reply, Sent<'f>)> {
        self.send(st, on_event, pass, set, band, chosen, &[], items, kinds, "")
            .await
    }

    /// Sends one call (retrying once with the reason when the reply does not pass its checks),
    /// logs it and turns its answers into findings.
    #[expect(
        clippy::too_many_arguments,
        clippy::too_many_lines,
        reason = "one call's whole description and its log"
    )]
    async fn send<'f>(
        &self,
        st: &mut State,
        on_event: &(dyn Fn(&ReviewEvent) + Sync),
        pass: Pass,
        set: ImageSet,
        band: Option<Band>,
        chosen: &[&'f Frame],
        closer: &[(&'f Frame, Rect, String)],
        items: &[&Item],
        kinds: bool,
        note: &str,
    ) -> Option<(Reply, Sent<'f>)> {
        let ids: Vec<&str> = items.iter().map(|i| i.id.as_str()).collect();
        if !self.within_limits(st) {
            st.complete = false;
            let why = if self.stop.as_ref().is_some_and(|s| *s.borrow()) {
                "the review was stopped"
            } else {
                "a limit of the review was reached"
            };
            unanswered(st, &ids, (pass, set, band), why);
            return None;
        }
        st.n += 1;
        let n = st.n;
        let batch = match images(st, n, chosen, closer) {
            Ok(batch) => batch,
            Err(e) => {
                unanswered(st, &ids, (pass, set, band), &e);
                return None;
            }
        };
        let mut list = ask::items_text(items);
        if kinds {
            list += &ask::types_text(self.checklist);
        }
        let preamble = self.prompts.preamble(&self.config.noun, &list);
        let pass_text = format!("{pass:?}").to_lowercase();
        let band_text =
            band.map_or_else(String::new, |b| format!("Look at its {} part.", b.name()));
        let ask_kind = if kinds {
            "\nName its type in \"kind\": one of the ids listed, or \"unknown\"; never leave it empty."
        } else {
            ""
        };
        let prompt = self
            .prompts
            .task(&self.config.noun, &st.object, &pass_text, &band_text)
            + note
            + ask_kind;
        let role = if matches!(pass, Pass::Confirm | Pass::Recheck) {
            Role::ReviewConfirm
        } else {
            Role::Review
        };
        let image_hashes: String = batch.shots.iter().map(|s| sha256(&s.image.bytes)).collect();
        let key =
            sha256(format!("{}\n{preamble}\n{prompt}\n{image_hashes}", role.name()).as_bytes());
        let mut step = ReviewEvent::Step {
            object: st.object.clone(),
            n,
            pass,
            band: band.map(|b| b.name().to_owned()),
            set,
            model: None,
            images: batch.steps.clone(),
            state: StepState::Running,
            lines: Vec::new(),
        };
        emit(st, on_event, &step);
        let letters: Vec<String> = batch.steps.iter().map(|s| s.letter.clone()).collect();
        let kind_ids: Vec<&str> = self.checklist.types.iter().map(|t| t.id.as_str()).collect();
        let kinds_asked = kinds.then_some(kind_ids.as_slice());
        let check = |text: &str| {
            ask::parse(text)
                .and_then(|r| ask::validate(&r, &ids, &letters, kinds_asked).map(|()| r))
        };
        // The last answer's usable part, once asking again did not mend it.
        let salvaged = |text: &str, why: &str| {
            ask::parse(text)
                .ok()
                .and_then(|r| ask::salvage(r, &ids, &letters, kinds_asked))
                .ok_or_else(|| why.to_owned())
        };
        let started = Instant::now();
        let mut log = CallLog {
            n,
            key: key.clone(),
            role: role.name().to_owned(),
            pass,
            set,
            model: String::new(),
            preamble_sha256: sha256(preamble.as_bytes()),
            prompt: prompt.clone(),
            images: batch
                .steps
                .iter()
                .cloned()
                .zip(batch.shots.iter().map(|s| sha256(&s.image.bytes)))
                .collect(),
            raw: String::new(),
            reply: None,
            error: None,
            input_tokens: 0,
            output_tokens: 0,
            cached_tokens: 0,
            usd: 0.0,
            ms: 0,
        };
        let outcome = if self.replay {
            match st.logs.get(&key) {
                Some(old) => {
                    // The original cost and time, so a replayed verdict matches the live one.
                    st.usd += old.usd;
                    st.replayed += std::time::Duration::from_millis(old.ms);
                    log.model.clone_from(&old.model);
                    log.raw.clone_from(&old.raw);
                    check(&old.raw).or_else(|e| salvaged(&old.raw, &e))
                }
                None => Err("no logged answer for this call (replay)".to_owned()),
            }
        } else {
            let mut result = Err("not asked".to_owned());
            for attempt in 0..2 {
                let text = if attempt == 0 {
                    prompt.clone()
                } else {
                    format!(
                        "{prompt}\n\nYour last answer was not usable: {}. Answer again in the JSON format.",
                        result.as_ref().err().map_or("", String::as_str)
                    )
                };
                let shots = batch.shots.clone();
                // A hung call must not outlast its own limit, nor with it the object's.
                let asked = tokio::time::timeout(
                    std::time::Duration::from_secs(self.rules.call_timeout_s),
                    self.asker
                        .ask(role, &preamble, &text, shots, &ask::schema()),
                )
                .await
                .unwrap_or_else(|_| {
                    Err(format!("no answer within {} s", self.rules.call_timeout_s))
                });
                match asked {
                    Ok(answer) => {
                        let usd = self.asker.usd(&answer);
                        st.usd += usd;
                        log.usd += usd;
                        log.model.clone_from(&answer.model);
                        log.input_tokens += answer.input_tokens;
                        log.output_tokens += answer.output_tokens;
                        log.cached_tokens += answer.cached_tokens;
                        log.raw.clone_from(&answer.text);
                        result = check(&answer.text);
                        if result.is_ok() {
                            break;
                        }
                    }
                    Err(e) => {
                        result = Err(e);
                        break;
                    }
                }
            }
            match result {
                Err(e) if !log.raw.is_empty() => {
                    let kept = salvaged(&log.raw, &e);
                    if kept.is_ok() {
                        log.error = Some(format!("kept the usable part: {e}"));
                    }
                    kept
                }
                other => other,
            }
        };
        log.ms = u64::try_from(started.elapsed().as_millis()).unwrap_or(u64::MAX);
        let model = log.model.clone();
        let parsed = match outcome {
            Ok(reply) => {
                log.reply = Some(reply.clone());
                Some(reply)
            }
            Err(e) => {
                log.error = Some(e.clone());
                unanswered(st, &ids, (pass, set, band), &e);
                None
            }
        };
        // A replay leaves the original logs as they are.
        if !self.replay
            && let Err(e) = st.dir.call(&log)
        {
            tracing::warn!(error = %e, "review call log not written");
        }
        let lines = match &parsed {
            Some(reply) => reply
                .items
                .iter()
                .map(|a| {
                    format!(
                        "{}: {:?} ({:?}) {}",
                        a.item, a.status, a.confidence, a.observation
                    )
                    .to_lowercase()
                })
                .chain((!reply.kind.is_empty()).then(|| format!("type: {}", reply.kind)))
                .collect(),
            None => vec![log.error.clone().unwrap_or_default()],
        };
        if let ReviewEvent::Step {
            model: m,
            state,
            lines: l,
            ..
        } = &mut step
        {
            *m = (!model.is_empty()).then(|| model.clone());
            *state = if parsed.is_some() {
                StepState::Done
            } else {
                StepState::Failed
            };
            *l = lines;
        }
        emit(st, on_event, &step);
        let reply = parsed?;
        let missing: Vec<&str> = ids
            .iter()
            .copied()
            .filter(|id| !reply.items.iter().any(|a| a.item == *id))
            .collect();
        unanswered(st, &missing, (pass, set, band), "the model left it out");
        if kinds && !reply.kind.is_empty() {
            st.types.push(TypeAnswer {
                pass,
                set,
                kind: reply.kind.clone(),
            });
        }
        for t in &reply.text {
            let Some(frame) = letters
                .iter()
                .position(|s| *s == t.image)
                .map(|i| batch.frames[i])
            else {
                continue;
            };
            seen_text(&mut st.texts, t.text.trim(), &frame.id, &model);
        }
        // Images the reply itself calls unusable show nothing, whatever an answer cites.
        let unusable: Vec<&str> = reply
            .images
            .iter()
            .filter(|n| !n.usable)
            .map(|n| n.image.as_str())
            .collect();
        for a in &reply.items {
            let cited: Vec<&Frame> = a
                .images
                .iter()
                .filter(|l| !unusable.contains(&l.as_str()))
                .filter_map(|l| letters.iter().position(|s| s == l).map(|i| batch.frames[i]))
                .collect();
            // An answer citing no usable image keeps the batch as its evidence but is seen from
            // no side: an ok must show where it was seen to count towards the sides.
            let (sides, evidence) = if cited.is_empty() {
                (
                    std::collections::BTreeSet::new(),
                    batch.frames.iter().map(|f| f.id.clone()).collect(),
                )
            } else {
                (
                    cited.iter().map(|f| f.side).collect(),
                    cited.iter().map(|f| f.id.clone()).collect(),
                )
            };
            st.findings.push(Finding {
                band,
                item: a.item.clone(),
                status: a.status.into(),
                confidence: a.confidence,
                pass,
                set,
                model: model.clone(),
                sides,
                evidence,
                observation: a.observation.clone(),
            });
        }
        Some((reply, batch))
    }

    fn within_limits(&self, st: &State) -> bool {
        !self.stop.as_ref().is_some_and(|s| *s.borrow())
            && usize::try_from(self.rules.max_calls_per_object).is_ok_and(|max| st.n < max)
            && st.usd < self.rules.max_usd_per_object
            && st.started.elapsed().as_secs() < self.rules.object_timeout_s
    }
}

/// Adds writing read in a frame, once per text: a text read again gains the frame and the model.
fn seen_text(texts: &mut Vec<SeenText>, text: &str, frame: &str, model: &str) {
    let k = texts
        .iter()
        .position(|t| t.text == text)
        .unwrap_or_else(|| {
            texts.push(SeenText {
                text: text.to_owned(),
                evidence: Vec::new(),
                models: Vec::new(),
            });
            texts.len() - 1
        });
    let entry = &mut texts[k];
    if !entry.evidence.iter().any(|e| e == frame) {
        entry.evidence.push(frame.to_owned());
    }
    if !model.is_empty() && !entry.models.iter().any(|m| m == model) {
        entry.models.push(model.to_owned());
    }
}

fn emit(st: &State, on_event: &(dyn Fn(&ReviewEvent) + Sync), event: &ReviewEvent) {
    if let Err(e) = st.dir.event(event) {
        tracing::warn!(error = %e, "review timeline not written");
    }
    on_event(event);
}

/// Records the asked items as unanswered by this pass and set.
fn unanswered(
    st: &mut State,
    ids: &[&str],
    (pass, set, band): (Pass, ImageSet, Option<Band>),
    why: &str,
) {
    for id in ids {
        st.findings.push(Finding {
            band,
            item: (*id).to_owned(),
            status: Status::NoAnswer,
            confidence: rules::Confidence::Low,
            pass,
            set,
            model: String::new(),
            sides: std::collections::BTreeSet::new(),
            evidence: Vec::new(),
            observation: why.to_owned(),
        });
    }
}

/// Cuts and saves the crops of a call: each frame's object box, then the closer views.
fn images<'f>(
    st: &State,
    n: usize,
    chosen: &[&'f Frame],
    closer: &[(&'f Frame, Rect, String)],
) -> Result<Sent<'f>, String> {
    let mut batch = Sent {
        shots: Vec::new(),
        steps: Vec::new(),
        frames: Vec::new(),
        rects: Vec::new(),
    };
    let all = chosen
        .iter()
        .map(|f| {
            (
                *f,
                select::crop_rect(f, 0.15),
                format!("{} side, {}, {}", f.side.name(), f.posture, f.camera),
            )
        })
        .chain(closer.iter().cloned());
    for (k, (frame, rect, what)) in all.enumerate() {
        let letter = char::from(b'A' + u8::try_from(k % 26).unwrap_or(0)).to_string();
        let source = st.folder.join(&frame.file);
        let full = image::open(&source)
            .map_err(|e| format!("{}: {e}", source.display()))?
            .to_rgb8();
        let crop = image::imageops::crop_imm(&full, rect.0, rect.1, rect.2, rect.3).to_image();
        let mut bytes = Vec::new();
        JpegEncoder::new_with_quality(&mut bytes, 90)
            .encode_image(&crop)
            .map_err(|e| e.to_string())?;
        let file = st.dir.crop(n, &letter, &bytes).map_err(|e| e.to_string())?;
        let label = format!("Image {letter}: {what}");
        batch.shots.push(Shot {
            label: label.clone(),
            image: ImageInput {
                bytes,
                format: ImageFormat::Jpeg,
            },
        });
        batch.steps.push(StepImage {
            letter,
            evidence: frame.id.clone(),
            file,
            rect,
            label,
        });
        batch.frames.push(frame);
        batch.rects.push(rect);
    }
    Ok(batch)
}

/// A part crop's margin round the projected part, a share of its size on every side: the fitted
/// pose and the model may be a few centimetres off.
const PART_MARGIN: f64 = 0.2;
/// The part crops one call sends at most, the largest first: one per mesh of the item.
const PART_CROPS: usize = 6;
/// What a part pass's call adds to the task.
const PART_NOTE: &str = "\n\nThe images are crops of this check's parts, one part each, cut where the object's model, placed at the fitted pose, puts it: a part may sit a few centimetres off a crop's centre. Answer this check from them.";

#[cfg(test)]
mod tests {
    use super::super::checklist::tests::small;
    use super::super::index::{Side, tests::frame};
    use super::*;

    /// Answers every listed check ok with high confidence from every image sent, type `step`.
    struct Fake;

    #[async_trait]
    impl Asker for Fake {
        async fn ask(
            &self,
            _: Role,
            preamble: &str,
            _: &str,
            shots: Vec<Shot>,
            _: &schemars::Schema,
        ) -> Result<Answer, String> {
            let letters: Vec<String> = shots
                .iter()
                .filter_map(|s| {
                    s.label
                        .strip_prefix("Image ")?
                        .split(':')
                        .next()
                        .map(|l| format!("\"{l}\""))
                })
                .collect();
            let cited = letters.join(",");
            let items: Vec<String> = preamble
                .lines()
                .filter_map(|l| l.strip_prefix("- "))
                .filter_map(|l| l.split(':').next())
                .filter(|id| *id != "kind")
                .map(|id| format!(r#"{{"item":"{id}","observation":"looks fine here","status":"ok","defect_kind":"none","confidence":"high","images":[{cited}],"region":null}}"#))
                .collect();
            Ok(Answer {
                text: format!(
                    r#"{{"images":[],"items":[{}],"look_closer":[],"kind":"step"}}"#,
                    items.join(",")
                ),
                model: "fake".to_owned(),
                input_tokens: 10,
                output_tokens: 5,
                cached_tokens: 0,
                cache_write_tokens: 0,
            })
        }

        fn usd(&self, _: &Answer) -> f64 {
            0.0
        }
    }

    /// Fails every call: a replay must never ask.
    struct Refuse;

    #[async_trait]
    impl Asker for Refuse {
        async fn ask(
            &self,
            _: Role,
            _: &str,
            _: &str,
            _: Vec<Shot>,
            _: &schemars::Schema,
        ) -> Result<Answer, String> {
            Err("asked during a replay".to_owned())
        }

        fn usd(&self, _: &Answer) -> f64 {
            0.0
        }
    }

    /// Writes an index of eight blank frames of `L1`, two cameras on each of four sides.
    fn four_sided_index(run: &Path) {
        let folder = run.join("evidence/L1");
        std::fs::create_dir_all(&folder).unwrap();
        let mut frames = Vec::new();
        for (k, side) in [Side::Front, Side::Left, Side::Back, Side::Right]
            .into_iter()
            .enumerate()
        {
            for camera in ["front_depth", "front_optical"] {
                let mut f = frame(&format!("L1-{k}{camera}"), side, "neutral");
                camera.clone_into(&mut f.camera);
                f.intrinsics.width = 64;
                f.intrinsics.height = 48;
                f.box_px = Some([8.0, 4.0, 56.0, 44.0]);
                image::RgbImage::new(64, 48)
                    .save(folder.join(&f.file))
                    .unwrap();
                frames.push(f);
            }
        }
        let index = ImageIndex {
            object: "L1".to_owned(),
            type_hint: String::new(),
            pose: None,
            size: None,
            flags: Vec::new(),
            model: None,
            matched_model: None,
            frames,
            codes: Vec::new(),
            gaps: Vec::new(),
        };
        std::fs::write(
            folder.join("index.json"),
            serde_json::to_string(&index).unwrap(),
        )
        .unwrap();
    }

    /// A run with `four_sided_index`, prompts, a config and strict rules under `run`.
    fn fixture(run: &Path) -> (ReviewConfig, RulesConfig, Prompts) {
        four_sided_index(run);
        let prompts_dir = run.join("prompts");
        std::fs::create_dir_all(&prompts_dir).unwrap();
        std::fs::write(prompts_dir.join("system.md"), "Inspect a {noun}.\n{items}").unwrap();
        std::fs::write(
            prompts_dir.join("task.md"),
            "The {noun} {object} ({pass}). {band}",
        )
        .unwrap();
        let config: ReviewConfig = toml::from_str(&format!(
            "noun = \"ladder\"\nruns = \"{}\"\nchecklist = \"c\"\nrules = \"r\"\nprompts = \"{}\"",
            run.display(),
            prompts_dir.display()
        ))
        .unwrap();
        let rules: RulesConfig = toml::from_str(
            "min_defect_votes = 2\nmin_ok_answers = 2\nok_confidence = \"high\"\nconfirm_required = true\noperator_may_pass = true\nmax_zoom_turns = 3\nmax_zoom_per_object = 8\nmax_calls_per_object = 20\nmax_usd_per_object = 0.5\ncall_timeout_s = 60\nobject_timeout_s = 300",
        )
        .unwrap();
        (config, rules, Prompts::load(&prompts_dir).unwrap())
    }

    /// As [`Fake`], but the confirming model sees a foot without its cap.
    struct SeesFeet;

    #[async_trait]
    impl Asker for SeesFeet {
        async fn ask(
            &self,
            role: Role,
            preamble: &str,
            prompt: &str,
            shots: Vec<Shot>,
            schema: &schemars::Schema,
        ) -> Result<Answer, String> {
            let mut answer = Fake.ask(role, preamble, prompt, shots, schema).await?;
            if role == Role::ReviewConfirm {
                answer.text = answer.text.replace(
                    r#"{"item":"feet","observation":"looks fine here","status":"ok","defect_kind":"none""#,
                    r#"{"item":"feet","observation":"one foot has no cap","status":"defect","defect_kind":"missing""#,
                );
            }
            Ok(answer)
        }

        fn usd(&self, _: &Answer) -> f64 {
            0.0
        }
    }

    /// As [`Fake`], but no answer cites an image.
    struct CitesNothing;

    #[async_trait]
    impl Asker for CitesNothing {
        async fn ask(
            &self,
            role: Role,
            preamble: &str,
            prompt: &str,
            shots: Vec<Shot>,
            schema: &schemars::Schema,
        ) -> Result<Answer, String> {
            let mut answer = Fake.ask(role, preamble, prompt, shots, schema).await?;
            let mut reply: serde_json::Value =
                serde_json::from_str(&answer.text).map_err(|e| e.to_string())?;
            for item in reply["items"].as_array_mut().into_iter().flatten() {
                item["images"] = serde_json::json!([]);
            }
            answer.text = reply.to_string();
            Ok(answer)
        }

        fn usd(&self, _: &Answer) -> f64 {
            0.0
        }
    }

    /// A decision model that gives the feet 0.95 and every other item 0.02; or fails.
    struct Decides(bool);

    #[async_trait]
    impl Decider for Decides {
        async fn decide(
            &self,
            _: &str,
            _: Vec<Shot>,
            questions: &[Question],
        ) -> Result<Decided, String> {
            if !self.0 {
                return Err("asked during a replay".to_owned());
            }
            let answers: serde_json::Map<String, serde_json::Value> = questions
                .iter()
                .map(|q| {
                    let p = if q.id == "feet" { 0.95 } else { 0.02 };
                    (
                        q.id.clone(),
                        serde_json::json!({ "type": "noul", "noul": p }),
                    )
                })
                .collect();
            Ok(Decided {
                raw: serde_json::json!({ "answers": answers }).to_string(),
                model: "decider".to_owned(),
                usd: 0.0,
                tokens: 10,
            })
        }
    }

    #[tokio::test]
    async fn a_decision_models_defects_count_as_votes_and_replay() {
        let run = std::env::temp_dir().join(format!("review-decide-{}", std::process::id()));
        let (config, rules, prompts) = fixture(&run);
        let checklist = small();
        let on = RulesConfig {
            decide: Some(rules::DecideRule {
                defect_p: 0.8,
                ok_p: 0.1,
            }),
            ..rules.clone()
        };
        let reviewer = Reviewer {
            config: &config,
            checklist: &checklist,
            rules: &on,
            prompts: &prompts,
            register: None,
            asker: &Fake,
            today: "2026-11-18".to_owned(),
            replay: false,
            hashes: Vec::new(),
            stop: None,
            decider: Some(&Decides(true)),
        };
        let verdict = reviewer.review_object(&run, "L1", &|_| {}).await.unwrap();
        let feet = |v: &VerdictFile| {
            v.outcome
                .criteria
                .iter()
                .find(|c| c.item == "feet")
                .map(|c| c.state)
        };
        // Seen in set A and in set B: two votes, against the screening's oks.
        assert_eq!(feet(&verdict), Some(rules::State::Defect));
        assert_eq!(verdict.outcome.verdict, rules::Verdict::Fail);
        let replay = Reviewer {
            replay: true,
            asker: &Refuse,
            decider: Some(&Decides(false)),
            ..reviewer
        };
        let again = replay.review_object(&run, "L1", &|_| {}).await.unwrap();
        assert!(
            !run.join("after.txt").exists(),
            "a replay runs no after-review command"
        );
        assert_eq!(again.outcome.criteria, verdict.outcome.criteria);
        std::fs::remove_dir_all(run).unwrap();
    }

    #[tokio::test]
    async fn a_defect_only_the_confirming_model_sees_is_looked_at_again_set_by_set() {
        let run = std::env::temp_dir().join(format!("review-recheck-{}", std::process::id()));
        let (config, rules, prompts) = fixture(&run);
        let checklist = small();
        let feet = |v: &VerdictFile| {
            v.outcome
                .criteria
                .iter()
                .find(|c| c.item == "feet")
                .map(|c| c.state)
        };
        // Alone, the confirming model's defect stays one vote: uncertain.
        let reviewer = Reviewer {
            config: &config,
            checklist: &checklist,
            rules: &rules,
            prompts: &prompts,
            register: None,
            asker: &SeesFeet,
            today: "2026-11-18".to_owned(),
            replay: false,
            hashes: Vec::new(),
            stop: None,
            decider: None,
        };
        let verdict = reviewer.review_object(&run, "L1", &|_| {}).await.unwrap();
        assert_eq!(feet(&verdict), Some(rules::State::Uncertain));
        assert_eq!(verdict.outcome.verdict, rules::Verdict::NeedsReview);
        // Looked at again on each set, it is seen twice more: a defect, and the object fails.
        let on = RulesConfig {
            recheck_lone_defects: true,
            ..rules.clone()
        };
        let reviewer = Reviewer {
            rules: &on,
            ..reviewer
        };
        let verdict = reviewer.review_object(&run, "L1", &|_| {}).await.unwrap();
        assert_eq!(feet(&verdict), Some(rules::State::Defect));
        assert_eq!(verdict.outcome.verdict, rules::Verdict::Fail);
        let rechecks = ObjectDir::create(&run, "L1")
            .unwrap()
            .calls()
            .iter()
            .filter(|c| c.pass == Pass::Recheck)
            .count();
        assert_eq!(rechecks, 2, "one look per image set");
        std::fs::remove_dir_all(run).unwrap();
    }

    #[tokio::test]
    async fn oks_that_cite_no_image_are_seen_from_no_side() {
        let run = std::env::temp_dir().join(format!("review-cites-{}", std::process::id()));
        let (config, rules, prompts) = fixture(&run);
        let checklist = small();
        let reviewer = Reviewer {
            config: &config,
            checklist: &checklist,
            rules: &rules,
            prompts: &prompts,
            register: None,
            asker: &CitesNothing,
            today: "2026-11-18".to_owned(),
            replay: false,
            hashes: Vec::new(),
            stop: None,
            decider: None,
        };
        let verdict = reviewer.review_object(&run, "L1", &|_| {}).await.unwrap();
        let feet = verdict
            .outcome
            .criteria
            .iter()
            .find(|c| c.item == "feet")
            .unwrap();
        assert_eq!(feet.state, rules::State::Uncertain, "{feet:#?}");
        assert!(feet.reason.contains("sides"), "{}", feet.reason);
        std::fs::remove_dir_all(run).unwrap();
    }

    #[tokio::test]
    async fn a_sound_object_is_screened_confirmed_and_held_back_only_by_its_label() {
        let run = std::env::temp_dir().join(format!("review-passes-{}", std::process::id()));
        let (mut config, rules, prompts) = fixture(&run);
        config.after_review = ["sh", "-c", "echo {object} > {run}/after.txt"]
            .map(str::to_owned)
            .to_vec();
        let checklist = small();
        let reviewer = Reviewer {
            config: &config,
            checklist: &checklist,
            rules: &rules,
            prompts: &prompts,
            register: None,
            asker: &Fake,
            today: "2026-11-18".to_owned(),
            replay: false,
            hashes: Vec::new(),
            stop: None,
            decider: None,
        };
        let seen = std::sync::Mutex::new(0);
        let verdict = reviewer
            .review_object(&run, "L1", &|_| *seen.lock().unwrap() += 1)
            .await
            .unwrap();
        // The after-review command ran once the verdict was written, its words filled in.
        assert_eq!(
            std::fs::read_to_string(run.join("after.txt")).unwrap(),
            "L1\n"
        );
        let log = std::fs::read_to_string(run.join("review/L1/after.log")).unwrap();
        assert!(log.starts_with("exit status: 0"), "{log}");
        std::fs::remove_file(run.join("after.txt")).unwrap();
        let o = &verdict.outcome;
        assert_eq!(o.agreed_type.as_deref(), Some("step"));
        assert!(
            o.criteria
                .iter()
                .filter(|c| c.item != "edges")
                .all(|c| c.state == rules::State::Ok),
            "{o:#?}"
        );
        assert_eq!(o.verdict, rules::Verdict::NeedsReview);
        assert_eq!(
            o.unmet.iter().map(|u| u.key.as_str()).collect::<Vec<_>>(),
            ["label_present", "label_in_date"]
        );
        assert!(*seen.lock().unwrap() > 4);
        assert!(run.join("review/L1/verdict.json").exists());

        // The same review again from its own logs, without asking.
        let calls = std::fs::read_dir(run.join("review/L1/calls"))
            .unwrap()
            .count();
        let replay = Reviewer {
            replay: true,
            asker: &Refuse,
            ..reviewer
        };
        let again = replay.review_object(&run, "L1", &|_| {}).await.unwrap();
        assert!(
            !run.join("after.txt").exists(),
            "a replay runs no after-review command"
        );
        assert_eq!(again.outcome.criteria, verdict.outcome.criteria);
        assert_eq!(again.outcome.verdict, verdict.outcome.verdict);
        assert_eq!(again.calls, verdict.calls);
        let after = std::fs::read_dir(run.join("review/L1/calls"))
            .unwrap()
            .count();
        assert_eq!(after, calls);
        std::fs::remove_dir_all(run).unwrap();
    }
}
