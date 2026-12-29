//! The operator's standing rules, beyond zones: one thing before another ("look at the stove
//! before you leave the kitchen"), a thing not at some hours ("no picking at night"), and how a
//! thing is always done ("mugs with the left hand").
//!
//! A rule is a few fields, not a sentence for a model to weigh: code checks every plan against it
//! before the operator sees it, and again as each step starts. The first two refuse a plan that
//! breaks them, and name the rule; the third sends a plan back once, unless what the operator
//! asks for now says otherwise. Where the robot may go, with what in its hands and when, is a
//! zone's matter ([`crate::zones`]).

use std::borrow::Cow;
use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};

use async_trait::async_trait;
use rusqlite::params;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

use super::catalog::{Catalog, WALK_ROUTE};
use super::corrections::Correction;
use super::plan::{PlannedStep, Problem, World, predicate};
use super::sanity::Concern;
use super::stance;
use crate::memory::clock::Hours;
use crate::memory::{Journal, Store};
use crate::places::same_words;
use crate::text;
use crate::tools::{Assessment, KEPT, Risk, Tool, ToolOutcome, ToolSpec};
use crate::zones::Held;

/// Enough for what one operator rules, little enough to list.
const MAX_RULES: usize = 40;
/// How far back a correction counts as made before, s.
const LATELY_S: f64 = 30.0 * 24.0 * 3600.0;
/// A rule's sentence is one, not a document.
const SAID_CHARS: usize = 200;

const SCHEMA: &str = "
    CREATE TABLE IF NOT EXISTS rules (
        id INTEGER PRIMARY KEY AUTOINCREMENT,
        at REAL NOT NULL,
        said TEXT NOT NULL,
        form TEXT NOT NULL
    );
    CREATE TABLE IF NOT EXISTS corrections (
        at REAL NOT NULL,
        skill TEXT NOT NULL,
        thing TEXT NOT NULL,
        arg TEXT NOT NULL,
        value TEXT NOT NULL
    );
";

/// The hours at which steps are forbidden, by their ids, with what to say of it.
pub(super) type Forbidden = BTreeMap<String, Vec<(Hours, String)>>;

/// What a step does, as a rule means it: every field that is not empty must fit.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Doing {
    /// `go`, `pick`, `put`, `look`, `move` (whatever moves the robot), or a skill by its name.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub does: String,
    /// What it handles: an object's id, or words for it.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub thing: String,
    /// Where: a room or a place, by id or name.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub place: String,
}

/// What a rule says.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "form", rename_all = "snake_case")]
pub enum Form {
    /// `then` comes only after `first`, in the same mission.
    Before {
        /// What comes first.
        first: Doing,
        /// What needs it.
        then: Doing,
    },
    /// Not at these hours.
    NotAt {
        /// What.
        what: Doing,
        /// When not.
        hours: Hours,
    },
    /// An argument always has this value, unless the request says another.
    With {
        /// What.
        what: Doing,
        /// The skill's argument, such as `arm`.
        arg: String,
        /// Its value, such as `left`.
        value: String,
    },
}

/// A rule the operator approved.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Rule {
    /// Its number, for removing it.
    pub id: u32,
    /// The operator's sentence, which a refusal names.
    pub said: String,
    /// What is checked.
    #[serde(flatten)]
    pub form: Form,
    /// When it was made, Unix seconds.
    pub at: f64,
}

impl Doing {
    /// Whether nothing narrows it: a rule on everything is a mistake.
    fn is_anything(&self) -> bool {
        self.does.is_empty() && self.thing.is_empty() && self.place.is_empty()
    }

    /// It in words: "pick a mug in the kitchen".
    fn words(&self) -> String {
        let mut parts = vec![match self.does.as_str() {
            "" => "do anything".to_owned(),
            "move" => "move".to_owned(),
            "look" => "look".to_owned(),
            does => does.to_owned(),
        }];
        if !self.thing.is_empty() {
            let of = if self.does == "look" { "at " } else { "" };
            parts.push(format!("{of}{}", self.thing));
        }
        if !self.place.is_empty() {
            let to = if self.does == "go" { "to" } else { "in" };
            parts.push(format!("{to} {}", self.place));
        }
        parts.join(" ")
    }

    /// Whether `step` does this.
    fn fits(&self, step: &PlannedStep, world: &World, catalog: &Catalog) -> bool {
        self.does_fit(step, catalog)
            && (self.thing.is_empty() || self.handled_by(step, world))
            && (self.place.is_empty() || self.is_at(step, world))
    }

    fn does_fit(&self, step: &PlannedStep, catalog: &Catalog) -> bool {
        let leaves = |names: &[&str]| {
            step.expect
                .iter()
                .any(|e| predicate(e).is_some_and(|(name, _)| names.contains(&name)))
        };
        let moves = || {
            catalog
                .skill(&step.skill)
                .is_none_or(|s| !s.resources.is_empty())
        };
        match self.does.to_lowercase().as_str() {
            "" => true,
            "go" => stance::goes_somewhere(step) || step.skill == WALK_ROUTE,
            "pick" => leaves(&["holding"]),
            "put" => leaves(&["inside", "on"]),
            "move" => moves(),
            "look" => !moves(),
            skill => step.skill.eq_ignore_ascii_case(skill),
        }
    }

    /// Whether one of the things `step` names is this one, by its id, its name in the world
    /// model or the words the step gives for it.
    fn handled_by(&self, step: &PlannedStep, world: &World) -> bool {
        step.args.iter().any(|a| {
            let known = world.objects.iter().find(|o| o.id == a.value.trim());
            let name = known.map_or_else(|| a.value.clone(), |o| o.name.clone());
            let id = known.map(|o| o.id.clone()).unwrap_or_default();
            Held { id, name }.is(&self.thing)
        })
    }

    /// Whether `step` goes to this place, or handles something in it.
    fn is_at(&self, step: &PlannedStep, world: &World) -> bool {
        let named = |id: &str| {
            same_words(id, &self.place)
                || world
                    .rooms
                    .iter()
                    .any(|r| r.id == id && same_words(&r.name, &self.place))
        };
        let of_object = |id: &str| {
            let object = world.objects.iter().find(|o| o.id == id);
            object.is_some_and(|o| !o.room.is_empty() && named(&o.room))
        };
        let target = stance::target(step).into_iter();
        let args = step.args.iter().map(|a| a.value.trim().to_owned());
        target.chain(args).any(|id| named(&id) || of_object(&id))
    }
}

impl Rule {
    /// It as the operator reads it: what is checked, from their sentence.
    #[must_use]
    pub fn checked(&self) -> String {
        match &self.form {
            Form::Before { first, then } => {
                format!("first {}, then {}", first.words(), then.words())
            }
            Form::NotAt { what, hours } => format!("never {} {}", what.words(), hours.said()),
            Form::With { what, arg, value } => {
                format!("{}: {arg} {value}, unless you say otherwise", what.words())
            }
        }
    }

    fn named(&self) -> String {
        format!("the operator's rule {}, \"{}\"", self.id, self.said)
    }
}

/// The rules of one robot, in its memory.
#[derive(Debug)]
pub struct Rules {
    store: Arc<Store>,
    kept: Mutex<Arc<[Rule]>>,
}

impl Rules {
    /// The rules in the robot's memory `store`, their table made when missing.
    ///
    /// # Errors
    ///
    /// The table cannot be made or read.
    pub fn new(store: Arc<Store>) -> rusqlite::Result<Arc<Self>> {
        store.db().execute_batch(SCHEMA)?;
        let kept = read(&store)?;
        Ok(Arc::new(Self {
            store,
            kept: Mutex::new(kept),
        }))
    }

    /// Every rule, oldest first.
    #[must_use]
    pub fn all(&self) -> Arc<[Rule]> {
        Arc::clone(&crate::lock(&self.kept))
    }

    /// Keeps a rule.
    ///
    /// # Errors
    ///
    /// There are too many, the same is kept already, or it cannot be written.
    pub fn add(&self, said: &str, form: &Form) -> Result<Rule, String> {
        let kept = self.all();
        if let Some(same) = kept.iter().find(|r| r.form == *form) {
            return Err(format!("rule {} says that already", same.id));
        }
        if kept.len() >= MAX_RULES {
            return Err(format!(
                "{MAX_RULES} rules are kept already: remove one first"
            ));
        }
        let at = crate::now_s();
        let form_json = serde_json::to_string(form).map_err(|e| e.to_string())?;
        let id = {
            let db = self.store.db();
            db.execute(
                "INSERT INTO rules (at, said, form) VALUES (?1, ?2, ?3)",
                params![at, said, form_json],
            )
            .map_err(|e| e.to_string())?;
            u32::try_from(db.last_insert_rowid()).unwrap_or(u32::MAX)
        };
        self.read_again().map_err(|e| e.to_string())?;
        Ok(Rule {
            id,
            said: said.to_owned(),
            form: form.clone(),
            at,
        })
    }

    /// Removes a rule by its number; `false` when there is none.
    ///
    /// # Errors
    ///
    /// The file cannot be written.
    pub fn remove(&self, id: u32) -> Result<bool, String> {
        let gone = self
            .store
            .db()
            .execute("DELETE FROM rules WHERE id = ?1", [id])
            .map_err(|e| e.to_string())?;
        self.read_again().map_err(|e| e.to_string())?;
        Ok(gone > 0)
    }

    /// Notes a correction the operator made, and how often they have made it lately, this time
    /// counted.
    ///
    /// # Errors
    ///
    /// The file cannot be written.
    pub(super) fn corrected(&self, c: &Correction) -> rusqlite::Result<u32> {
        let (db, now_s) = (self.store.db(), crate::now_s());
        db.execute("DELETE FROM corrections WHERE at < ?1", [now_s - LATELY_S])?;
        db.execute(
            "INSERT INTO corrections VALUES (?1, ?2, ?3, ?4, ?5)",
            params![now_s, c.skill, c.thing, c.arg, c.value],
        )?;
        db.query_row(
            "SELECT COUNT(*) FROM corrections
             WHERE skill = ?1 AND thing = ?2 AND arg = ?3 AND value = ?4",
            params![c.skill, c.thing, c.arg, c.value],
            |r| r.get(0),
        )
    }

    /// Lets go of a correction the operator does not want as a rule.
    ///
    /// # Errors
    ///
    /// The file cannot be written.
    pub(super) fn settled(&self, c: &Correction) -> rusqlite::Result<()> {
        self.store.db().execute(
            "DELETE FROM corrections WHERE skill = ?1 AND thing = ?2 AND arg = ?3 AND value = ?4",
            params![c.skill, c.thing, c.arg, c.value],
        )?;
        Ok(())
    }

    fn read_again(&self) -> rusqlite::Result<()> {
        *crate::lock(&self.kept) = read(&self.store)?;
        Ok(())
    }

    /// The steps that break a rule now, each with the rule it breaks.
    #[must_use]
    pub(super) fn broken(
        &self,
        steps: &[PlannedStep],
        world: &World,
        catalog: &Catalog,
        now_s: f64,
    ) -> Vec<Problem> {
        let mut problems = Vec::new();
        for rule in self.all().iter() {
            for (i, step) in steps.iter().enumerate() {
                let why = match &rule.form {
                    Form::Before { first, then }
                        if then.fits(step, world, catalog)
                            && !steps[..i].iter().any(|s| first.fits(s, world, catalog)) =>
                    {
                        format!(
                            "{} breaks {}: a step to {} has to come before it",
                            step.summary,
                            rule.named(),
                            first.words()
                        )
                    }
                    Form::NotAt { what, hours }
                        if hours.hold(now_s) && what.fits(step, world, catalog) =>
                    {
                        format!(
                            "{} breaks {}: not {}. Leave it out, or tell the operator; only they \
                             can lift the rule",
                            step.summary,
                            rule.named(),
                            hours.said()
                        )
                    }
                    _ => continue,
                };
                problems.push(Problem::new(&step.id, "", why));
            }
        }
        problems
    }

    /// The hours at which a rule forbids each step, with what to say of it: for the moment a step
    /// of a running mission starts.
    pub(super) fn hours_of(
        &self,
        steps: &[PlannedStep],
        world: &World,
        catalog: &Catalog,
    ) -> Forbidden {
        let mut out = Forbidden::new();
        for rule in self.all().iter() {
            let Form::NotAt { what, hours } = &rule.form else {
                continue;
            };
            for step in steps.iter().filter(|s| what.fits(s, world, catalog)) {
                let why = format!("{} breaks {}", step.summary, rule.named());
                let forbidden = out.entry(step.id.clone()).or_default();
                forbidden.push((hours.clone(), why));
            }
        }
        out
    }

    /// Steps done another way than the operator always wants, when `request` does not ask for that.
    #[must_use]
    pub(super) fn unlike(
        &self,
        steps: &[PlannedStep],
        request: &str,
        world: &World,
        catalog: &Catalog,
    ) -> Vec<Concern> {
        let asked = request.to_lowercase();
        let said = |value: &str| {
            asked
                .split(|c: char| !c.is_alphanumeric())
                .any(|w| w.eq_ignore_ascii_case(value))
        };
        let mut found = Vec::new();
        for rule in self.all().iter() {
            let Form::With { what, arg, value } = &rule.form else {
                continue;
            };
            for step in steps {
                let Some(now) = step.arg(arg) else { continue };
                if now.eq_ignore_ascii_case(value) || said(now) || !what.fits(step, world, catalog)
                {
                    continue;
                }
                found.push(Concern::new(
                    &step.id,
                    format!(
                        "{} should have {arg} {value}: {}",
                        step.summary,
                        rule.named()
                    ),
                    Some((arg, value.clone())),
                ));
            }
        }
        found
    }
}

fn read(store: &Store) -> rusqlite::Result<Arc<[Rule]>> {
    let db = store.db();
    let mut all = db.prepare_cached("SELECT id, at, said, form FROM rules ORDER BY id")?;
    let rows: Vec<(u32, f64, String, String)> = all
        .query_map([], |r| Ok((r.get(0)?, r.get(1)?, r.get(2)?, r.get(3)?)))?
        .collect::<rusqlite::Result<_>>()?;
    Ok(rows
        .into_iter()
        .filter_map(|(id, at, said, form)| match serde_json::from_str(&form) {
            Ok(form) => Some(Rule { id, said, form, at }),
            // Another version's: said, since a rule that is not checked is no rule.
            Err(e) => {
                tracing::error!(rule = id, %said, error = %e, "a rule this version cannot read is not checked");
                None
            }
        })
        .collect())
}

/// The `rule` tool.
pub(crate) struct RuleTool {
    spec: ToolSpec,
    rules: Arc<Rules>,
    /// What the operator said: a rule is their word.
    journal: Arc<Journal>,
}

impl RuleTool {
    #[must_use]
    pub(crate) fn new(rules: Arc<Rules>, journal: Arc<Journal>) -> Self {
        let doing = |about: &str| {
            json!({"type": "object", "description": about, "properties": {
                "does": {"type": "string", "description": "go, pick, put, look, move (whatever moves the robot), or a skill's name"},
                "thing": {"type": "string", "description": "What it handles, such as mug or O12"},
                "place": {"type": "string", "description": "A room or place, by its id or name"}
            }, "additionalProperties": false})
        };
        let spec = ToolSpec::new(
            "rule",
            "Standing rules for every mission from now on, when the operator says always, never, \
             from now on or the like: before (one thing before another), not_at (a thing not at \
             some hours) and with (a thing always with one value of an argument, such as mugs with \
             the left arm). Every plan is checked against them. add one, list them, remove one when \
             the operator asks. Not for one time: just do that. Where the robot may not go, or not \
             with something in its hand, is a zone (`geofence`); a fact is a note (`memory`).",
            json!({"type": "object", "properties": {
                "action": {"type": "string", "enum": ["add", "list", "remove"]},
                "said": {"type": "string", "description": "For add: the operator's sentence, in their words."},
                "form": {"type": "string", "enum": ["before", "not_at", "with"]},
                "first": doing("For before: what has to come first."),
                "then": doing("For before: what needs it."),
                "what": doing("For not_at and with: what the rule is on."),
                "hours": {"type": "string", "description": "For not_at: such as \"22:00 to 07:00\", \"night\" or \"sunday\"."},
                "arg": {"type": "string", "description": "For with: the skill's argument, such as arm."},
                "value": {"type": "string", "description": "For with: its value, such as left."},
                "id": {"type": "integer", "description": "For remove: the rule's number."}
            }, "required": ["action"], "additionalProperties": false}),
            Risk::Annotate,
        );
        Self {
            spec,
            rules,
            journal,
        }
    }

    /// The rule `args` ask for, checked.
    fn asked_for(&self, args: &Value) -> Result<Rule, String> {
        let said = text(args, "said").split_whitespace().collect::<Vec<_>>();
        let said = said.join(" ");
        if said.is_empty() || said.chars().count() > SAID_CHARS {
            return Err(format!(
                "`said` is the operator's sentence, at most {SAID_CHARS} characters"
            ));
        }
        let doing = |key: &str| -> Result<Doing, String> {
            let doing: Doing =
                serde_json::from_value(args[key].clone()).map_err(|e| format!("`{key}`: {e}"))?;
            if doing.is_anything() {
                return Err(format!(
                    "`{key}` says neither what is done, nor to what, nor where"
                ));
            }
            Ok(doing)
        };
        let form = match text(args, "form") {
            "before" => Form::Before {
                first: doing("first")?,
                then: doing("then")?,
            },
            "not_at" => Form::NotAt {
                what: doing("what")?,
                hours: Hours::read(text(args, "hours"))?,
            },
            "with" => {
                let given = |key: &str, what: &str| {
                    let value = text(args, key).trim();
                    let missing = || format!("`{key}` is missing: {what}");
                    (!value.is_empty())
                        .then(|| value.to_owned())
                        .ok_or_else(missing)
                };
                Form::With {
                    what: doing("what")?,
                    arg: given("arg", "the skill's argument to set, such as \"arm\"")?,
                    value: given("value", "what to set it to, such as \"left\"")?,
                }
            }
            _ => return Err("`form` is before, not_at or with".to_owned()),
        };
        self.journal
            .may_keep(&said, false)
            .map_err(|e| e.to_string())??;
        Ok(Rule {
            id: 0,
            said,
            form,
            at: 0.0,
        })
    }
}

#[async_trait]
impl Tool for RuleTool {
    fn spec(&self) -> Cow<'_, ToolSpec> {
        Cow::Borrowed(&self.spec)
    }

    /// A rule's removal lets the robot do what it was kept from.
    fn always_asks(&self, args: &Value) -> bool {
        args["action"] == "remove"
    }

    async fn assess(&self, args: &Value) -> Option<Result<Assessment, ToolOutcome>> {
        let (risk, reason) = match args["action"].as_str() {
            Some("add") => match self.asked_for(args) {
                Ok(rule) => (
                    Risk::Annotate,
                    format!(
                        "keeps a rule for every mission, until you remove it: {} (\"{}\")",
                        rule.checked(),
                        rule.said
                    ),
                ),
                Err(why) => return Some(Err(ToolOutcome::failed(why))),
            },
            Some("remove") => {
                let rules = self.rules.all();
                match rules
                    .iter()
                    .find(|r| Some(u64::from(r.id)) == args["id"].as_u64())
                {
                    Some(rule) => (
                        Risk::Annotate,
                        format!("removes the rule \"{}\"", rule.said),
                    ),
                    None => {
                        return Some(Err(ToolOutcome::failed(
                            "no rule has that number: list them first",
                        )));
                    }
                }
            }
            _ => (Risk::Observe, "lists the rules".to_owned()),
        };
        Some(Ok(Assessment {
            risk,
            resources: Vec::new(),
            reason,
            args: None,
        }))
    }

    async fn call(&self, args: Value) -> ToolOutcome {
        let done = match args["action"].as_str() {
            Some("add") => self
                .asked_for(&args)
                .and_then(|rule| self.rules.add(&rule.said, &rule.form))
                .map(|rule| {
                    let mut out = ToolOutcome::ok(
                        json!({"id": rule.id, "checked": rule.checked(), "kept": KEPT}),
                    );
                    out.message = format!("kept as rule {}", rule.id);
                    out
                }),
            Some("remove") => {
                let id = args["id"].as_u64().and_then(|id| u32::try_from(id).ok());
                match self.rules.remove(id.unwrap_or(0)) {
                    Ok(true) => Ok(ToolOutcome::ok(json!({"removed": id}))),
                    Ok(false) => Err("no rule has that number: list them first".to_owned()),
                    Err(e) => Err(e),
                }
            }
            _ => {
                let rules: Vec<Value> = self
                    .rules
                    .all()
                    .iter()
                    .map(|r| json!({"id": r.id, "said": r.said, "checked": r.checked()}))
                    .collect();
                let mut out = ToolOutcome::ok(json!({ "rules": rules }));
                // Asked for their rules, the operator means these as well.
                "where the robot may not go, or goes slowly, is in the list of `geofence`"
                    .clone_into(&mut out.message);
                Ok(out)
            }
        };
        done.unwrap_or_else(ToolOutcome::failed)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::memory::journal::{Entry, Who};
    use crate::mission::plan::{StepArg, Thing};
    use crate::tools::Status;

    fn catalog() -> Catalog {
        serde_json::from_value(json!({"catalog_version": "t", "skills": [
            {"name": "GoToPlace", "resources": ["base"], "max_duration_s": 60, "template": "GoToPlace"},
            {"name": "PickObject", "resources": ["base", "left_arm"], "max_duration_s": 60, "template": "PickObject"},
            {"name": "FindInView", "max_duration_s": 5, "template": "FindInView"}]}))
        .unwrap()
    }

    fn world() -> World {
        let thing = |id: &str, name: &str, room: &str| Thing {
            id: id.into(),
            name: name.into(),
            room: room.into(),
            ..Thing::default()
        };
        World {
            rooms: vec![thing("R1", "kitchen", ""), thing("R2", "office", "")],
            objects: vec![
                thing("O12", "red mug", "R1"),
                thing("O13", "glass bowl", "R2"),
                thing("O20", "stove", "R1"),
            ],
            ..World::default()
        }
    }

    fn step(id: &str, skill: &str, args: &[(&str, &str)]) -> PlannedStep {
        let find = |name: &str| args.iter().find(|(n, _)| *n == name).map(|(_, v)| *v);
        PlannedStep {
            id: id.into(),
            skill: skill.into(),
            summary: skill.into(),
            args: args
                .iter()
                .map(|(n, v)| StepArg {
                    name: (*n).into(),
                    value: (*v).into(),
                })
                .collect(),
            target: find("place").map(Into::into),
            expect: find("object_id")
                .filter(|_| skill == "PickObject")
                .map(|o| vec![format!("holding(left, {o})")])
                .unwrap_or_default(),
            ..PlannedStep::default()
        }
    }

    fn rules(forms: &[(&str, Value)]) -> Arc<Rules> {
        let rules = Rules::new(Store::in_memory().unwrap()).unwrap();
        for (said, form) in forms {
            let form: Form = serde_json::from_value(form.clone()).unwrap();
            rules.add(said, &form).unwrap();
        }
        rules
    }

    fn broken(rules: &Rules, steps: &[PlannedStep]) -> Vec<String> {
        let found = rules.broken(steps, &world(), &catalog(), crate::now_s());
        found
            .into_iter()
            .map(|p| format!("{} {}", p.step, p.message))
            .collect()
    }

    #[test]
    fn one_thing_comes_before_another_and_only_where_the_rule_says() {
        let rules = rules(&[(
            "Look at the stove before you leave the kitchen for the office",
            json!({"form": "before", "first": {"does": "look", "thing": "stove"},
                   "then": {"does": "go", "place": "office"}}),
        )]);
        let look = step("s1", "FindInView", &[("phrase", "stove")]);
        let office = step("s2", "GoToPlace", &[("place", "R2")]);
        assert!(broken(&rules, &[look.clone(), office.clone()]).is_empty());
        let wrong = broken(&rules, &[office.clone(), look]);
        assert_eq!(wrong.len(), 1, "after it is not before it: {wrong:?}");
        assert!(
            wrong[0].contains("the operator's rule 1, \"Look at the stove before"),
            "{}",
            wrong[0]
        );
        let to_the_desk = step("s1", "GoToPlace", &[("place", "O13")]);
        assert_eq!(
            broken(&rules, &[to_the_desk]).len(),
            1,
            "a thing in that room"
        );
        let kitchen = step("s1", "GoToPlace", &[("place", "R1")]);
        assert!(
            broken(&rules, &[kitchen]).is_empty(),
            "no other walk needs it"
        );
    }

    #[test]
    fn a_thing_is_not_done_at_its_hours() {
        let always = json!({"from": 0, "to": 0});
        let pick = step("s1", "PickObject", &[("object_id", "O13"), ("arm", "left")]);
        let mug = step("s2", "PickObject", &[("object_id", "O12"), ("arm", "left")]);
        let walk = step("s3", "GoToPlace", &[("place", "R1")]);
        let steps = [pick, mug, walk];
        let glass = rules(&[(
            "Never touch glass",
            json!({"form": "not_at", "what": {"does": "pick", "thing": "glass"}, "hours": always}),
        )]);
        let wrong = broken(&glass, &steps);
        assert_eq!(wrong.len(), 1, "{wrong:?}");
        assert!(
            wrong[0].starts_with("s1") && wrong[0].contains("all day"),
            "{wrong:?}"
        );
        let moving = rules(&[(
            "No moving about then",
            json!({"form": "not_at", "what": {"does": "move"}, "hours": always}),
        )]);
        assert_eq!(broken(&moving, &steps).len(), 3);
        let look = step("s1", "FindInView", &[("phrase", "mug")]);
        assert!(broken(&moving, &[look]).is_empty(), "a look moves nothing");
        // Hours that are over: the plan may run, and each step says when it may not.
        let now = i32::from(jiff::Zoned::now().hour()) * 60;
        let hour = |plus: i32| u16::try_from((now + plus * 60).rem_euclid(1440)).unwrap();
        let later = rules(&[(
            "Not in a while",
            json!({"form": "not_at", "what": {"does": "pick"},
                   "hours": {"from": hour(2), "to": hour(3)}}),
        )]);
        assert!(broken(&later, &steps).is_empty());
        let forbidden = later.hours_of(&steps, &world(), &catalog());
        assert_eq!(forbidden.keys().collect::<Vec<_>>(), ["s1", "s2"]);
    }

    #[test]
    fn a_way_of_doing_it_is_asked_for_once_and_gives_way_to_the_request() {
        let rules = rules(&[(
            "Always take mugs with the left hand",
            json!({"form": "with", "what": {"does": "pick", "thing": "mug"},
                   "arg": "arm", "value": "left"}),
        )]);
        let mug = [step(
            "s1",
            "PickObject",
            &[("object_id", "O12"), ("arm", "right")],
        )];
        let bowl = [step(
            "s1",
            "PickObject",
            &[("object_id", "O13"), ("arm", "right")],
        )];
        let unlike = |steps: &[PlannedStep], request: &str| {
            rules.unlike(steps, request, &world(), &catalog())
        };
        let found = unlike(&mug, "fetch the mug");
        assert_eq!(found[0].fix.as_ref().unwrap().value, "left");
        assert!(unlike(&mug, "fetch the mug with your right hand").is_empty());
        assert!(unlike(&bowl, "fetch the bowl").is_empty(), "only mugs");
        assert!(broken(&rules, &mug).is_empty(), "a wish refuses nothing");
    }

    #[test]
    fn a_correction_is_counted_until_it_is_settled() {
        let rules = Rules::new(Store::in_memory().unwrap()).unwrap();
        let of = |thing: &str| Correction {
            skill: "PickObject".into(),
            thing: thing.into(),
            arg: "arm".into(),
            value: "left".into(),
        };
        assert_eq!(rules.corrected(&of("mug")).unwrap(), 1);
        assert_eq!(rules.corrected(&of("bowl")).unwrap(), 1);
        assert_eq!(rules.corrected(&of("mug")).unwrap(), 2);
        rules.settled(&of("mug")).unwrap();
        assert_eq!(rules.corrected(&of("mug")).unwrap(), 1);
    }

    #[tokio::test]
    async fn the_operator_approves_what_is_checked_and_only_what_they_meant_to_hold() {
        let rules = Rules::new(Store::in_memory().unwrap()).unwrap();
        let journal = Journal::new(Store::in_memory().unwrap()).unwrap();
        let say = |text: &str| {
            journal
                .write(&Entry {
                    at_s: crate::now_s(),
                    who: Who::Operator,
                    text: text.to_owned(),
                })
                .unwrap();
        };
        let tool = RuleTool::new(Arc::clone(&rules), Arc::clone(&journal));
        let add = json!({"action": "add", "said": "Never pick anything up at night",
            "form": "not_at", "what": {"does": "pick"}, "hours": "night"});
        say("Do not pick anything up now.");
        let refused = tool.assess(&add).await.unwrap().unwrap_err();
        assert!(
            refused.message.contains("did not say"),
            "{}",
            refused.message
        );
        say("Never pick anything up at night, please.");
        let asked = tool.assess(&add).await.unwrap().unwrap();
        assert!(
            asked.reason.contains("never pick from 22:00 to 06:00")
                && asked.reason.contains("until you remove it"),
            "{}",
            asked.reason
        );
        assert_eq!(tool.call(add.clone()).await.status, Status::Succeeded);
        assert_eq!(tool.call(add).await.status, Status::Failed, "kept already");
        let list = json!({"action": "list"});
        let listed = tool.assess(&list).await.unwrap().unwrap();
        assert_eq!(listed.risk, Risk::Observe, "nobody is asked");
        assert!(tool.call(list).await.message.contains("geofence"));
        let empty = json!({"action": "add", "said": "Never do anything", "form": "not_at",
            "what": {}, "hours": "night"});
        assert!(tool.assess(&empty).await.unwrap().is_err());
        let remove = json!({"action": "remove", "id": 1});
        assert!(tool.always_asks(&remove));
        assert_eq!(tool.call(remove).await.status, Status::Succeeded);
        assert!(rules.all().is_empty());
    }
}
