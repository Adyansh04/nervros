//! What an audience reads: in presenter mode the words leave out the world model's ids, a
//! snapshot's number and what only a model needs to be told.

use std::borrow::Cow;
use std::cell::RefCell;
use std::collections::HashMap;
use std::sync::Arc;

use crate::theme;

thread_local! {
    /// The world model's names by id: an audience reads them in the ids' place.
    static NAMES: RefCell<Arc<HashMap<String, String>>> = RefCell::default();
}

/// Takes the names an audience reads in place of ids.
pub fn know(names: &Arc<HashMap<String, String>>) {
    NAMES.with_borrow_mut(|known| {
        if !Arc::ptr_eq(known, names) {
            known.clone_from(names);
        }
    });
}

/// `text` as the present reader wants it: as it is, or without ids before an audience. What is
/// nothing but an id stays, or there would be nothing to read.
pub fn words(text: &str) -> Cow<'_, str> {
    if theme::presenting() {
        let plain = NAMES.with_borrow(|names| without_ids(text, names));
        if !plain.trim().is_empty() {
            return Cow::Owned(plain);
        }
    }
    Cow::Borrowed(text)
}

/// The robot's report as the present reader wants it: before an audience how it ended, without the
/// checks a model reads.
pub fn report(text: &str) -> Cow<'_, str> {
    if !theme::presenting() {
        return Cow::Borrowed(text);
    }
    let text = ["Goal checks: ", "Its steps found: "]
        .iter()
        .fold(how_it_ended(text), |text, opening| {
            without_sentence(&text, opening)
        });
    Cow::Owned(steps(&text))
}

/// What NervROS says of a plan's steps, as the present reader wants it: before an audience `s2` is
/// "step 2".
pub fn steps(text: &str) -> String {
    if !theme::presenting() {
        return text.to_owned();
    }
    let mut out: Vec<String> = Vec::new();
    for word in text.split(' ') {
        let id = core(word);
        let number = id.strip_prefix('s').filter(|_| is_id(id));
        out.push(match number {
            Some(n) if out.last().is_some_and(|w| w == "step") => word.replacen(id, n, 1),
            Some(n) => word.replacen(id, &format!("step {n}"), 1),
            None => word.to_owned(),
        });
    }
    words(&out.join(" ")).into_owned()
}

/// "Mission 01a2c95e (Walk to the bedroom) ended: success after 43 s." as "Walk to the bedroom:
/// success after 43 s."
fn how_it_ended(text: &str) -> String {
    let told = || {
        let (_, rest) = text.strip_prefix("Mission ")?.split_once(" (")?;
        let (intent, end) = rest.split_once(") ended: ")?;
        Some(format!("{intent}: {end}"))
    };
    told().unwrap_or_else(|| text.to_owned())
}

/// `text` without its sentence that begins with `opening`.
fn without_sentence(text: &str, opening: &str) -> String {
    let Some(at) = text.find(opening) else {
        return text.to_owned();
    };
    let after = text[at..]
        .find(". ")
        .map_or("", |end| &text[at + end + 2..]);
    format!("{}{after}", &text[..at]).trim_end().to_owned()
}

/// Whether the present reader has no use for `text`: before an audience ids alone, or `{look.id}`,
/// which an earlier step fills in.
pub fn hides(text: &str) -> bool {
    let filled_in = text.starts_with('{') && text.ends_with('}');
    let mut words = text.split([',', ' ']).filter(|w| !w.is_empty()).peekable();
    theme::presenting() && (filled_in || (words.peek().is_some() && words.all(is_id)))
}

/// `name` after the `id` it belongs to, or alone before an audience.
pub fn tagged(id: &str, name: &str) -> String {
    if hides(id) {
        name.to_owned()
    } else {
        format!("{id} {name}")
    }
}

/// `O12`, `R3`: a letter of what it is and a number; or a mission's, eight digits and letters.
fn is_id(word: &str) -> bool {
    let mut c = word.chars();
    let numbered = matches!(c.next(), Some('O' | 'R' | 's'))
        && word.len() > 1
        && c.all(|c| c.is_ascii_digit());
    let mission = word.len() >= 8
        && word
            .chars()
            .all(|c| c == '-' || matches!(c, '0'..='9' | 'a'..='f'))
        && word.chars().any(|c| c.is_ascii_digit())
        && word.chars().any(|c| c.is_ascii_lowercase());
    numbered || mission
}

/// Takes out what stands in brackets from `opening` on, `[image s3, ...]`, with the brackets
/// inside them.
fn without_part(text: &str, opening: &str, (open, close): (char, char)) -> String {
    let mut out = String::with_capacity(text.len());
    let mut rest = text;
    while let Some(at) = rest.find(opening) {
        out.push_str(rest[..at].trim_end());
        let mut deep = 0i32;
        let end = rest[at..].char_indices().find(|(_, c)| {
            deep += i32::from(*c == open) - i32::from(*c == close);
            deep == 0
        });
        rest = end.map_or("", |(end, c)| &rest[at + end + c.len_utf8()..]);
    }
    out.push_str(rest);
    out
}

/// Takes out brackets that hold nothing but ids: "4 chairs (O2, O4 and O6)".
fn without_groups(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    let mut rest = text;
    while let Some(at) = rest.find('(') {
        let end = rest[at..].find(')').map(|end| at + end);
        let only_ids = end.is_some_and(|end| {
            let mut inside = rest[at + 1..end]
                .split([',', ' ', '/'])
                .filter(|w| !w.is_empty())
                .peekable();
            inside.peek().is_some() && inside.all(|w| is_id(w) || matches!(w, "and" | "or" | "&"))
        });
        match end {
            Some(end) if only_ids => {
                out.push_str(rest[..at].trim_end_matches(' '));
                rest = &rest[end + 1..];
            }
            _ => {
                out.push_str(&rest[..=at]);
                rest = &rest[at + 1..];
            }
        }
    }
    out.push_str(rest);
    out
}

/// Whether what was said so far ends with `name`: "the desk O43" needs it no second time.
fn ends_with_name(so_far: &[String], name: &str) -> bool {
    let so_far = so_far.join(" ").to_lowercase();
    so_far
        .trim_end_matches(['*', '_', '`', ','])
        .ends_with(&name.to_lowercase())
}

/// Whether the words so far name it and go on with where it is: "the red mug at".
fn said_already(so_far: &[String], name: &str) -> bool {
    let place = so_far
        .last()
        .is_some_and(|w| matches!(w.as_str(), "at" | "on" | "in" | "near" | "by"));
    let before = so_far[..so_far.len().saturating_sub(1)].join(" ");
    place && before.to_lowercase().contains(&name.to_lowercase())
}

/// Whether what comes after the words so far starts a sentence.
fn begins(so_far: &[String]) -> bool {
    let last = so_far.last().map_or("", String::as_str);
    matches!(last, "" | "-" | "*" | "•") || last.ends_with(['.', '!', '?'])
}

/// `name` with what goes before it after the words so far: "the desk", "The desk" at the start of
/// a sentence, "desk" after an article.
fn in_place(so_far: &[String], name: &str) -> String {
    let last = so_far.last().map_or("", String::as_str);
    let article = ["the", "this", "that", "a", "an", "my", "your"]
        .iter()
        .any(|a| last.eq_ignore_ascii_case(a));
    match (begins(so_far), article) {
        (true, _) => format!("The {name}"),
        (_, true) => name.to_owned(),
        _ => format!("the {name}"),
    }
}

/// How many brackets a word opens beyond those it closes.
fn depth(word: &str) -> i32 {
    word.chars()
        .map(|c| i32::from(c == '(') - i32::from(c == ')'))
        .sum()
}

/// A word without the marks and brackets around it.
fn core(word: &str) -> &str {
    word.trim_matches(|c: char| !c.is_alphanumeric())
}

fn plural(name: &str) -> String {
    if let Some(stem) = name.strip_suffix("shelf") {
        format!("{stem}shelves")
    } else if ["s", "x", "ch", "sh"].iter().any(|end| name.ends_with(end)) {
        format!("{name}es")
    } else {
        format!("{name}s")
    }
}

/// How many of `words` from the first on are one list of what `is` takes: "O16, O17 and O18".
fn list(words: &[&str], is: impl Fn(&str) -> bool) -> usize {
    let mut len = 0;
    for (n, word) in words.iter().enumerate() {
        let id = core(word);
        if is(id) {
            len = n + 1;
            let after = word.rsplit_once(id).map_or("", |(_, after)| after);
            if !matches!(after.trim_matches('*'), "" | ",") {
                break;
            }
        } else if len == 0 || !matches!(*word, "and" | "or" | "&") {
            break;
        }
    }
    len
}

/// How many of `words` from the first on list things of one name, with that name and how many they
/// are; none for fewer than two.
fn listed<'a>(
    words: &[&str],
    names: &'a HashMap<String, String>,
) -> Option<(usize, &'a str, usize)> {
    let kind = names.get(core(words.first()?))?;
    let len = list(words, |id| is_id(id) && names.get(id) == Some(kind));
    let count = words[..len].iter().filter(|w| is_id(core(w))).count();
    (count > 1).then_some((len, kind.as_str(), count))
}

/// `line` without the numbers of snapshots: "the chair in s6" as "the chair in the picture".
fn without_snapshots(line: &str) -> String {
    let words: Vec<&str> = line.split(' ').collect();
    let mut out: Vec<String> = Vec::with_capacity(words.len());
    let mut open = "";
    let mut n = 0;
    while n < words.len() {
        let len = list(&words[n..], |id| is_id(id) && id.starts_with('s'));
        if len == 0 {
            out.push(format!("{}{}", std::mem::take(&mut open), words[n]));
            n += 1;
            continue;
        }
        let (first, last) = (words[n], words[n + len - 1]);
        n += len;
        if first.starts_with('(') && !last.contains(')') {
            // "(s5, 04:31)": the bracket goes on without it.
            open = "(";
            continue;
        }
        let after = last.rsplit_once(core(last)).map_or("", |(_, marks)| marks);
        let after = after.replace(')', if first.starts_with('(') { "" } else { ")" });
        let before = out.last().map_or("", |w| core(w)).to_ascii_lowercase();
        if ["in", "from", "of", "on"].contains(&before.as_str()) {
            let many = if len > 1 { "s" } else { "" };
            out.push(format!("the picture{many}{after}"));
        } else if let Some(said) = out.last_mut() {
            said.push_str(&after);
        }
    }
    out.join(" ")
}

/// `line` with the ids of several things of one name said once: "Chairs O16 and O17 have gone" as
/// "Chairs have gone", "that O16 and O17 are" as "that the two chairs are".
fn without_lists(line: &str, names: &HashMap<String, String>) -> String {
    let words: Vec<&str> = line.split(' ').collect();
    let mut out: Vec<String> = Vec::with_capacity(words.len());
    let mut n = 0;
    while n < words.len() {
        let Some((len, kind, count)) = listed(&words[n..], names) else {
            out.push(words[n].to_owned());
            n += 1;
            continue;
        };
        let (first, last) = (words[n], words[n + len - 1]);
        n += len;
        let before = first.split_once(core(first)).map_or("", |(marks, _)| marks);
        let after = last.rsplit_once(core(last)).map_or("", |(_, marks)| marks);
        let kinds = plural(kind);
        let sentence = out.join(" ").to_lowercase();
        let sentence = sentence.rsplit(['.', '!', '?', ':']).next().unwrap_or("");
        let told = core(sentence).ends_with(&kinds);
        let aside = sentence.ends_with(',') && sentence.contains(&kinds);
        if let Some(said) = out.last_mut().filter(|_| told || aside) {
            let after = if before.is_empty() {
                after
            } else {
                after.trim_start_matches('*')
            };
            // Between two commas it was an aside: neither is needed.
            if said.ends_with(',') {
                said.pop();
                said.push_str(after.trim_start_matches(','));
            } else {
                said.push_str(after);
            }
        } else {
            let words = ["two", "three", "four", "five", "six"];
            let many = words
                .get(count - 2)
                .map_or_else(|| count.to_string(), |w| (*w).to_owned());
            let the = if begins(&out) { "The" } else { "the" };
            out.push(format!("{before}{the} {many} {kinds}{after}"));
        }
    }
    out.join(" ")
}

fn without_ids(text: &str, names: &HashMap<String, String>) -> String {
    let text = without_part(text, "[image ", ('[', ']'));
    let text = without_part(&text, "(picked on the map:", ('(', ')'));
    let text = without_groups(&text);
    let lines: Vec<String> = text
        .split('\n')
        .map(|line| Retold::line(&without_lists(&without_snapshots(line), names), names))
        .collect();
    lines.join("\n")
}

/// Whether brackets right after the id at the head of `words` hold its `name`, "R3 (the office)";
/// where the name is not known, whether there are any.
fn bracket_names(words: &[&str], name: Option<&str>) -> bool {
    if !words.get(1).is_some_and(|w| w.starts_with('(')) {
        return false;
    }
    let rest = words[1..].join(" ").to_lowercase();
    let inside = rest.split(')').next().unwrap_or_default();
    name.is_none_or(|name| inside.contains(&name.to_lowercase()))
}

/// Whether the words after a comma name the id at the head of `words`: "R2, the living room".
fn named_next(words: &[&str], name: &str) -> bool {
    let rest = words[1..].join(" ").to_lowercase();
    let rest = rest.strip_prefix("the ").unwrap_or(&rest);
    let after = rest.strip_prefix(&name.to_lowercase());
    words[0].ends_with(',') && after.is_some_and(|a| !a.starts_with(char::is_alphanumeric))
}

/// A line as it is told again, a word at a time.
#[derive(Default)]
struct Retold {
    out: Vec<String>,
    /// "O12 (red mug)": the name that follows an id loses its brackets.
    follows: bool,
    /// Marks before an id that go with what follows it.
    open: String,
}

/// What stands around an id in its word: bold marks, and the full stop after it.
struct Around {
    before: String,
    marks: String,
    end: String,
}

impl Around {
    fn of(word: &str, id: &str) -> Self {
        let (before, after) = word.split_once(id).unwrap_or_default();
        let kept = |part: &str| part.replace(['(', ')', '[', ']', '"', '\''], "");
        let after = kept(after);
        let marks = after.trim_end_matches(|c: char| ".,;:!?".contains(c));
        Self {
            before: kept(before),
            marks: marks.to_owned(),
            end: after[marks.len()..].to_owned(),
        }
    }

    fn put(&self, said: &str) -> String {
        format!("{}{said}{}{}", self.before, self.marks, self.end)
    }
}

impl Retold {
    fn line(line: &str, names: &HashMap<String, String>) -> String {
        let words: Vec<&str> = line.split(' ').collect();
        let mut told = Self::default();
        for (n, word) in words.iter().copied().enumerate() {
            let id = core(word);
            if is_id(id) {
                let name = names.get(id).map(String::as_str);
                let told_after = bracket_names(&words[n..], name);
                if !told.name(&words[n..], id, (name, told_after)) {
                    told.leave_out(word, id, told_after);
                }
            } else {
                told.word(word);
            }
        }
        told.out.join(" ")
    }

    fn last(&self) -> &str {
        self.out.last().map_or("", |w| core(w))
    }

    /// Whether a bracket is open in what was told so far.
    fn in_brackets(&self) -> bool {
        self.out.iter().map(|w| depth(w)).sum::<i32>() > 0
    }

    fn word(&mut self, word: &str) {
        let mut word = word.to_owned();
        if self.follows && word.starts_with('(') {
            word.remove(0);
            if let Some(at) = word.rfind(')') {
                word.remove(at);
                self.follows = false;
            }
        } else if self.follows && word.contains(')') && !word.contains('(') {
            word = word.replacen(')', "", 1);
            self.follows = false;
        }
        word.insert_str(0, &std::mem::take(&mut self.open));
        self.out.push(word);
    }

    /// Tells the name of `id`, the first of `words`, where the line does not say it itself.
    fn name(&mut self, words: &[&str], id: &str, (name, after): (Option<&str>, bool)) -> bool {
        const PLACED: [&str; 8] = ["on", "in", "at", "by", "near", "of", "from", "under"];
        let next = words.get(1).filter(|_| after);
        let room = self.last().eq_ignore_ascii_case("room");
        if let (Some(next), true) = (next, room) {
            // "in room R3 (the office)", "Room R3 (office)".
            let the = if self.out.len() == 1 { "The" } else { "the" };
            self.out.pop();
            if !next.starts_with("(the") {
                self.out.push(the.to_owned());
            }
        }
        let Some(name) = name else {
            return false;
        };
        if said_already(&self.out, name) {
            // "found the red mug at O9": the mug is not at the mug.
            self.out.pop();
            return false;
        }
        // "(room C, R3)" has said it; "(on O43)" has not.
        let inside = self.in_brackets();
        let bracketed = words[0].starts_with('(') || (inside && !PLACED.contains(&self.last()));
        if next.is_some() || bracketed {
            return false;
        }
        if named_next(words, name) {
            return true;
        }
        // "in the kitchen, room R6": the word for what it is goes with the id.
        if room || self.last() == "object" {
            self.out.pop();
        }
        if ends_with_name(&self.out, name) {
            return false;
        }
        let is_a = matches!(words.get(1..3), Some(["is", "a" | "an" | "the"]));
        let said = if self.out.is_empty() && is_a {
            // "O43 is a desk": the desk is not a desk.
            "This".to_owned()
        } else {
            in_place(&self.out, name)
        };
        let close = if inside && depth(words[0]) < 0 {
            ")"
        } else {
            ""
        };
        self.out
            .push(Around::of(words[0], id).put(&format!("{said}{close}")));
        self.follows = false;
        true
    }

    /// Leaves the id out, with what stood around it where it still belongs.
    fn leave_out(&mut self, word: &str, id: &str, named: bool) {
        let Around { before, marks, end } = Around::of(word, id);
        // "(room C, R3),": the id closes a bracket that began before it.
        let closes = depth(word) < 0 && self.in_brackets();
        if let Some(last) = self.out.last_mut().filter(|_| closes) {
            last.truncate(last.trim_end_matches(',').len());
            last.push(')');
        }
        if before.is_empty() && !marks.is_empty() {
            if let Some(last) = self.out.last_mut() {
                last.push_str(&marks);
            }
        } else if before != marks {
            self.open.push_str(&before);
        }
        // "one, O28, on it": one comma is enough.
        if let Some(last) = self.out.last_mut()
            && !last.ends_with([',', ';', ':', '.'])
        {
            last.push_str(&end);
        }
        self.follows = named && end.is_empty();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_plan_is_told_by_its_steps() {
        theme::set_presenting(true);
        let told = steps("Failed at s2 PickObject: the hand does not get there from step s1.");
        theme::set_presenting(false);
        assert_eq!(
            told,
            "Failed at step 2 PickObject: the hand does not get there from step 1."
        );
    }

    #[test]
    fn a_report_keeps_how_it_ended() {
        let told = "Mission (Walk to it) ended: success after 2 s. Goal checks: at(O4) holds (0.3 m \
                    from it). Its steps found: s1_target_id = O4. Camera check: it is there.";
        let kept = ["Goal checks: ", "Its steps found: "]
            .iter()
            .fold(told.to_owned(), |text, opening| {
                without_sentence(&text, opening)
            });
        assert_eq!(
            kept,
            "Mission (Walk to it) ended: success after 2 s. Camera check: it is there."
        );
        assert_eq!(
            without_sentence("Goal checks: all hold.", "Goal checks: "),
            ""
        );
    }

    #[test]
    fn a_mission_ends_in_plain_words() {
        for (text, want) in [
            (
                "Mission 01a2c95e (Walk (slowly) to it) ended: failure after 8 s. Failed.",
                "Walk (slowly) to it: failure after 8 s. Failed.",
            ),
            ("Job 3 ended: done.", "Job 3 ended: done."),
        ] {
            assert_eq!(how_it_ended(text), want);
        }
    }

    #[test]
    fn a_name_after_its_id_is_said_once() {
        let names = HashMap::from([("R3".to_owned(), "office".to_owned())]);
        let said = without_ids("It stands in R3, the office, by the door.", &names);
        assert_eq!(said, "It stands in the office, by the door.");
    }

    #[test]
    fn a_name_stands_where_its_id_stood() {
        let names = [
            ("O43", "desk"),
            ("O12", "armchair"),
            ("R3", "office"),
            ("O16", "chair"),
            ("O17", "chair"),
        ]
        .map(|(id, name)| (id.to_owned(), name.to_owned()));
        let names = HashMap::from(names);
        for (text, want) in [
            (
                "resting on object O43 at (6.3, -5.4)",
                "resting on the desk at (6.3, -5.4)",
            ),
            (
                "**Chairs O16 and O17** have gone from the kitchen.",
                "**Chairs** have gone from the kitchen.",
            ),
            (
                "Two new chairs, O16 and O17, now stand there.",
                "Two new chairs now stand there.",
            ),
            (
                "It has two chairs in the kitchen, O16 and O17. I have not confirmed that O16 and \
                 O17 are the dining chairs.",
                "It has two chairs in the kitchen. I have not confirmed that the two chairs are \
                 the dining chairs.",
            ),
            (
                "Clear **O16** and **O17** away",
                "Clear **the two chairs** away",
            ),
            ("O16 and O43 stay", "The chair and the desk stay"),
            ("None. O16 and O17 stay", "None. The two chairs stay"),
            (
                "It is in the office, room R3, at (0.28, 1.14)",
                "It is in the office, at (0.28, 1.14)",
            ),
            ("Snapshot s1, 848x480", "Snapshot, 848x480"),
            (
                "over the office (room C, R3), which it keeps out of",
                "over the office (room C), which it keeps out of",
            ),
            (
                "Before (s5, 04:31 on 29 Dec) it stood there; after (s6) not.",
                "Before (04:31 on 29 Dec) it stood there; after not.",
            ),
            (
                "The mug in s7 and s8 is in place, the one in s8 is not.",
                "The mug in the pictures is in place, the one in the picture is not.",
            ),
            ("Looked at s5 again", "Looked at again"),
            ("A mug (on O43) stays", "A mug (on the desk) stays"),
            (
                "It stood in R3 (on O43, near (-1.5, -2.9)), long ago.",
                "It stood in the office (on the desk, near (-1.5, -2.9)), long ago.",
            ),
            (
                "Before (snapshot s5) it was there",
                "Before (snapshot) it was there",
            ),
            (
                "O43 is a desk in the office, R3, at about (6.5, -5.4)",
                "This is a desk in the office, at about (6.5, -5.4)",
            ),
            (
                "- Kitchen (R2): 4 chairs (O2, O4, O6, O11), all seen",
                "- Kitchen: 4 chairs, all seen",
            ),
            (
                "Living rooms (R8 and R7), office (R3)",
                "Living rooms, office",
            ),
            (
                "found the desk at O43, in the office",
                "found the desk, in the office",
            ),
            (
                "O43 is a desk in room R3 (the office), by O12.",
                "This is a desk in the office, by the armchair.",
            ),
            (
                "Walk to R3. O12 is there.",
                "Walk to the office. The armchair is there.",
            ),
            ("Room R3 (office) is small.", "The office is small."),
            (
                "It is in room R3, at the O43.",
                "It is in the office, at the desk.",
            ),
            ("The desk O43 and O99", "The desk and"),
            ("- **O12** (armchair)", "- armchair"),
            ("- **O12**: 3 sightings", "- **The armchair**: 3 sightings"),
            (
                "in the office (R3), at the desk (O43)",
                "in the office, at the desk",
            ),
        ] {
            assert_eq!(without_ids(text, &names), want, "{text}");
        }
    }

    #[test]
    fn ids_go_and_the_names_stay() {
        for (text, want) in [
            (
                "Walk to the office (room C, R3)",
                "Walk to the office (room C)",
            ),
            ("Go to O12 (red mug).", "Go to red mug."),
            (
                "Mission 01a2c949 (Walk to the counter) ended: success after 23 s.",
                "Mission Walk to the counter ended: success after 23 s.",
            ),
            (
                "Seen on 2026-12-31 near the desk.",
                "Seen on 2026-12-31 near the desk.",
            ),
            (
                "The mug (O12) is in the kitchen (R2).",
                "The mug is in the kitchen.",
            ),
            ("I see O4 and O5, both chairs", "I see and, both chairs"),
            (
                "It has one, O28, on the counter.",
                "It has one, on the counter.",
            ),
            (
                "- **Room H (R8)** living room, **R2** kitchen",
                "- **Room H** living room, kitchen",
            ),
            (
                "**R8 (living room):** 11 things",
                "**living room:** 11 things",
            ),
            ("This one [image s3, drawn around x 1 to 9]", "This one"),
            ("Bring it (picked on the map: O1 (mug))", "Bring it"),
            ("Take 3 cups (blue ones)", "Take 3 cups (blue ones)"),
            ("line one\n- mug O3\n- end", "line one\n- mug\n- end"),
        ] {
            assert_eq!(without_ids(text, &HashMap::new()), want, "{text}");
        }
    }
}
