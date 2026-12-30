//! Amounts in the operator's words: how far, how much of a turn, how long.

use std::sync::Arc;

use serde_json::Value;

use super::catalog::Arg;

/// The request's words, lower case, with a number glued to its unit split off ("2m", "90°").
pub(super) fn words(request: &str) -> Vec<String> {
    let mut text = String::with_capacity(request.len() + 8);
    let mut previous = ' ';
    for c in request.to_lowercase().chars() {
        match c {
            '°' => text.push_str(" degrees "),
            '-' => text.push(' '),
            c if c.is_alphabetic() && previous.is_ascii_digit() => {
                text.push(' ');
                text.push(c);
            }
            c => text.push(c),
        }
        previous = c;
    }
    text.split(|c: char| !c.is_alphanumeric() && c != '.')
        .map(|w| w.trim_matches('.'))
        .filter(|w| !w.is_empty())
        .map(str::to_owned)
        .collect()
}

/// What a distance in metres is called.
pub(super) const METRES: [&str; 5] = ["m", "metre", "metres", "meter", "meters"];
/// What a distance in centimetres is called.
pub(super) const CM: [&str; 4] = ["cm", "centimetre", "centimetres", "centimeters"];

/// The one number before one of `units`, as in "90 degrees", "two metres" or "half a metre";
/// none when there is no such number, several, or words that do not read as a single number
/// ("forty five").
pub(super) fn single(words: &[String], units: &[&str]) -> Option<f64> {
    let mut found = words
        .iter()
        .enumerate()
        .skip(1)
        .filter(|(_, w)| units.contains(&w.as_str()))
        .map(|(i, _)| {
            let word = words[i - 1].as_str();
            match i.checked_sub(2).map(|p| words[p].as_str()) {
                Some("half") if matches!(word, "a" | "an") => Some(0.5),
                Some(before) if before == "and" || is_number(before) => None,
                _ => amount(word),
            }
        });
    let first = found.next()?;
    if found.next().is_some() {
        return None;
    }
    first
}

pub(super) fn amount(word: &str) -> Option<f64> {
    match word {
        "a" | "an" | "one" => Some(1.0),
        "two" => Some(2.0),
        "three" => Some(3.0),
        "four" => Some(4.0),
        "five" => Some(5.0),
        "ten" => Some(10.0),
        "ninety" => Some(90.0),
        w => w.parse().ok().filter(|n: &f64| n.is_finite()),
    }
}

/// A word that is a number or part of one, read or not.
fn is_number(word: &str) -> bool {
    const MORE: [&str; 12] = [
        "six", "seven", "eight", "nine", "twenty", "thirty", "forty", "fifty", "sixty", "seventy",
        "eighty", "hundred",
    ];
    amount(word).is_some() || MORE.contains(&word)
}

/// What an amount is of.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Unit {
    Metres,
    Degrees,
    Seconds,
    /// A number with no unit said, or one not told apart here.
    Plain,
}

impl Unit {
    /// The unit an argument takes, by its name: `distance_m`, `degrees`, `seconds`.
    pub(super) fn of(arg: &str) -> Self {
        let has = |names: &[&str]| arg.split('_').any(|part| names.contains(&part));
        if has(&["m", "metres", "meters", "distance"]) {
            Self::Metres
        } else if has(&["deg", "degrees", "angle"]) {
            Self::Degrees
        } else if has(&["s", "sec", "seconds", "duration"]) {
            Self::Seconds
        } else {
            Self::Plain
        }
    }

    /// `value` as the operator reads it.
    pub(super) fn said(self, value: f64) -> String {
        let value = (value.abs() * 100.0).round() / 100.0;
        match self {
            Self::Metres => format!("{value} m"),
            Self::Degrees => format!("{value} degrees"),
            Self::Seconds => format!("{value} s"),
            Self::Plain => value.to_string(),
        }
    }

    /// The question for an amount nobody gave, about `step`.
    pub(super) fn question(self, arg: &str, step: &str) -> String {
        match self {
            Self::Metres => format!("How far? ({step})"),
            Self::Degrees => format!("How far round? ({step})"),
            Self::Seconds => format!("How long? ({step})"),
            Self::Plain => format!("What should `{arg}` be? ({step})"),
        }
    }

    /// Answers to choose from: what the plan has, `value`, among usual ones.
    pub(super) fn choices(self, value: f64) -> Vec<String> {
        let usual: &[f64] = match self {
            Self::Metres => &[0.5, 1.0, 2.0],
            Self::Degrees => &[45.0, 90.0, 180.0],
            Self::Seconds => &[10.0, 30.0, 60.0],
            Self::Plain => &[],
        };
        let mut all: Vec<f64> = usual.iter().copied().chain([value.abs()]).collect();
        all.sort_by(f64::total_cmp);
        all.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
        all.into_iter().map(|v| self.said(v)).collect()
    }

    /// The most a robot goes by "a little", or 0 where that says nothing.
    fn a_little(self) -> f64 {
        match self {
            Self::Metres => 0.5,
            Self::Degrees => 45.0,
            Self::Seconds => 10.0,
            Self::Plain => 0.0,
        }
    }
}

/// Every amount in the operator's words, in metres, degrees and seconds.
fn amounts(words: &[String]) -> Vec<(f64, Unit)> {
    let at = |i: usize| words.get(i).map_or("", String::as_str);
    let unit = |i: usize| -> Option<(f64, Unit)> {
        Some(match at(i) {
            w if METRES.contains(&w) => (1.0, Unit::Metres),
            w if CM.contains(&w) => (0.01, Unit::Metres),
            // The longest one: a shorter step is a part of it.
            "step" | "steps" => (1.0, Unit::Metres),
            "degree" | "degrees" | "deg" => (1.0, Unit::Degrees),
            "turn" | "turns" | "circle" | "circles" => (360.0, Unit::Degrees),
            "second" | "seconds" | "sec" | "secs" | "s" => (1.0, Unit::Seconds),
            "minute" | "minutes" | "min" | "mins" => (60.0, Unit::Seconds),
            "hour" | "hours" => (3600.0, Unit::Seconds),
            _ => return None,
        })
    };
    let half_more = |i: usize| (at(i), at(i + 1), at(i + 2)) == ("and", "a", "half");
    let mut out = Vec::new();
    let mut i = 0;
    while i < words.len() {
        // "half a metre", "half metre", "a quarter turn".
        let part = match at(i) {
            "half" => Some(0.5),
            "quarter" => Some(0.25),
            "full" | "whole" => Some(1.0),
            _ => None,
        };
        if let Some(part) = part {
            let of = i + 1 + usize::from(matches!(at(i + 1), "a" | "an"));
            if let Some((scale, kind)) = unit(of) {
                out.push((part * scale, kind));
                i = of;
            }
            i += 1;
            continue;
        }
        let Some((mut n, mut next)) = number(words, i) else {
            i += 1;
            continue;
        };
        // "one and a half metres", "a metre and a half".
        if half_more(next) {
            n += 0.5;
            next += 3;
        } else if unit(next).is_some() && half_more(next + 1) {
            n += 0.5;
        }
        match unit(next) {
            Some((scale, kind)) => out.push((n * scale, kind)),
            // An article counts only before a unit.
            None if !matches!(at(i), "a" | "an") => out.push((n, Unit::Plain)),
            None => next = i + 1,
        }
        i = next.max(i + 1);
    }
    let has = |phrase: &[&str]| words.windows(phrase.len()).any(|w| w == phrase);
    for (phrase, degrees) in [
        (&["turn", "around"][..], 180.0),
        (&["turn", "round"], 180.0),
        (&["around", "once"], 360.0),
        (&["look", "around"], 360.0),
        (&["all", "the", "way"], 360.0),
        (&["spin"], 360.0),
    ] {
        if has(phrase) {
            out.push((degrees, Unit::Degrees));
        }
    }
    out
}

/// The number at word `i`, a compound such as "forty five" read whole, and the word after it.
pub(crate) fn number<W: AsRef<str>>(words: &[W], i: usize) -> Option<(f64, usize)> {
    const TENS: [(&str, f64); 8] = [
        ("twenty", 20.0),
        ("thirty", 30.0),
        ("forty", 40.0),
        ("fifty", 50.0),
        ("sixty", 60.0),
        ("seventy", 70.0),
        ("eighty", 80.0),
        ("ninety", 90.0),
    ];
    const MORE: [(&str, f64); 15] = [
        ("zero", 0.0),
        ("six", 6.0),
        ("seven", 7.0),
        ("eight", 8.0),
        ("nine", 9.0),
        ("eleven", 11.0),
        ("twelve", 12.0),
        ("thirteen", 13.0),
        ("fourteen", 14.0),
        ("fifteen", 15.0),
        ("sixteen", 16.0),
        ("seventeen", 17.0),
        ("eighteen", 18.0),
        ("nineteen", 19.0),
        ("hundred", 100.0),
    ];
    let read = |table: &[(&str, f64)], i: usize| {
        let word = words.get(i)?.as_ref();
        table.iter().find(|(w, _)| *w == word).map(|(_, n)| *n)
    };
    let small = |i: usize| read(&MORE, i).or_else(|| amount(words.get(i)?.as_ref()));
    if let Some(tens) = read(&TENS, i) {
        return Some(match small(i + 1).filter(|n| (1.0..10.0).contains(n)) {
            Some(ones) if !matches!(words[i + 1].as_ref(), "a" | "an") => (tens + ones, i + 2),
            _ => (tens, i + 1),
        });
    }
    small(i).map(|n| (n, i + 1))
}

/// The amounts a plan may use: what the operator said, and what tools measured for the request.
pub(super) struct Given {
    /// The request's words.
    words: Vec<String>,
    said: Vec<(f64, Unit)>,
    /// What they said before it, for "again" and "now the same to the left".
    earlier: Vec<(f64, Unit)>,
    measured: Vec<(f64, Unit)>,
}

impl Given {
    /// What the operator's `request` says, all they were `heard` to say in this session, and the
    /// `results` of the request's tool calls.
    pub(super) fn new(request: &str, heard: &str, results: &[Arc<Value>]) -> Self {
        let earlier = amounts(&words(heard));
        let words = words(request);
        let mut measured = Vec::new();
        for result in results {
            measures(result, Unit::Plain, &mut measured);
        }
        Self {
            said: amounts(&words),
            earlier,
            words,
            measured,
        }
    }

    /// Whether `value` for argument `arg` was given: an amount the request says, a part of it (a
    /// long walk takes several steps) or a few times it; the very amount said before; what a tool
    /// measured, give or take an amount they said ("half a metre before the wall"). Words that
    /// leave it to the robot, as "a little" or "until you see it", give it too.
    pub(super) fn covers(&self, arg: &Arg, value: f64) -> bool {
        let value = value.abs();
        let is = |amount: f64| (value - amount).abs() <= 0.02 * amount.abs().max(0.05);
        if value == 0.0 || usual(arg).is_some_and(|d| is(d.abs())) {
            return true;
        }
        let unit = Unit::of(&arg.name);
        let said = self
            .said
            .iter()
            .filter(|(_, u)| *u == unit || *u == Unit::Plain || unit == Unit::Plain);
        // A bare number may be a count, or anything: only itself.
        let from_words = said.clone().any(|&(amount, of)| {
            is(amount)
                || (of == unit && (value < amount || (2..=10).any(|n| is(amount * f64::from(n)))))
        });
        let read = self.measured.iter().filter(|(_, u)| *u == unit);
        let from_tools = read.clone().any(|(measure, _)| {
            is(measure.abs())
                || said
                    .clone()
                    .any(|(amount, _)| is(measure.abs() - amount) || is(measure.abs() + amount))
        });
        let mut earlier = self.earlier.iter().filter(|(_, u)| *u == unit);
        from_words
            || from_tools
            || earlier.any(|(amount, _)| is(*amount))
            || left_to_the_robot(&self.words, unit, value)
    }
}

/// Adds the amounts in a tool's result to `out`: numbers whose field names a unit, as `ahead_m`
/// does, and those its text says with one.
fn measures(result: &Value, unit: Unit, out: &mut Vec<(f64, Unit)>) {
    match result {
        Value::Number(n) if unit != Unit::Plain => out.extend(n.as_f64().map(|n| (n, unit))),
        Value::String(text) => {
            let said = amounts(&words(text));
            out.extend(said.into_iter().filter(|(_, u)| *u != Unit::Plain));
        }
        Value::Array(all) => all.iter().for_each(|v| measures(v, unit, out)),
        Value::Object(fields) => {
            for (name, v) in fields {
                measures(v, Unit::of(name), out);
            }
        }
        _ => {}
    }
}

/// The value an argument has when a plan leaves it out, if its catalog says.
pub(super) fn usual(arg: &Arg) -> Option<f64> {
    arg.default.as_ref()?.trim().parse().ok()
}

/// Whether the words leave the amount to the robot, and `value` is in keeping with them.
fn left_to_the_robot(words: &[String], unit: Unit, value: f64) -> bool {
    const LEFT: [&str; 13] = [
        "until",
        "enough",
        "closer",
        "nearer",
        "far",
        "clear",
        "somewhere",
        "whatever",
        "anywhere",
        "towards",
        "toward",
        "face",
        "facing",
    ];
    const SIDES: [&str; 4] = ["left", "right", "side", "back"];
    const LITTLE: [&str; 6] = ["bit", "little", "slightly", "few", "some", "short"];
    let has = |w: &str| words.iter().any(|x| x == w);
    let pair = |a: &str, b: &str| words.windows(2).any(|p| p[0] == a && p[1] == b);
    // "Turn to the window", but not "to the left".
    let to_a_thing = words
        .windows(3)
        .any(|p| p[0] == "to" && p[1] == "the" && !SIDES.contains(&p[2].as_str()));
    LEFT.iter().any(|w| has(w))
        || (unit == Unit::Degrees && to_a_thing)
        || pair("so", "that")
        || pair("so", "you")
        || (LITTLE.iter().any(|w| has(w)) && value <= unit.a_little())
}

/// Whether `text` says an amount of anything.
pub(super) fn any(text: &str) -> bool {
    !amounts(&words(text)).is_empty()
}

/// The one amount for `arg` in an answer such as "half a metre" or "2", if it is one.
pub(super) fn answered(answer: &str, arg: &str) -> Option<f64> {
    let unit = Unit::of(arg);
    let words = words(answer);
    let mut fitting = amounts(&words)
        .into_iter()
        .filter(|(_, u)| *u == unit || *u == Unit::Plain)
        .map(|(n, _)| n);
    let first = fitting.next()?;
    fitting.next().is_none().then_some(first)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn arg(name: &str) -> Arg {
        serde_json::from_value(serde_json::json!({"name": name, "format": "number"})).unwrap()
    }

    #[test]
    fn amounts_are_read_in_the_operators_words() {
        let read = |text: &str| amounts(&words(text));
        assert_eq!(read("walk 1.5 m"), [(1.5, Unit::Metres)]);
        assert_eq!(read("go 50cm back"), [(0.5, Unit::Metres)]);
        assert_eq!(read("half a metre"), [(0.5, Unit::Metres)]);
        assert_eq!(read("one and a half metres"), [(1.5, Unit::Metres)]);
        assert_eq!(read("a metre and a half"), [(1.5, Unit::Metres)]);
        assert_eq!(read("turn forty five degrees"), [(45.0, Unit::Degrees)]);
        assert_eq!(read("a quarter turn"), [(90.0, Unit::Degrees)]);
        assert_eq!(read("wait two minutes"), [(120.0, Unit::Seconds)]);
        assert_eq!(read("turn around"), [(180.0, Unit::Degrees)]);
        assert_eq!(read("walk to the table"), []);
    }

    #[test]
    fn an_amount_nobody_gave_is_told_from_one_somebody_did() {
        let gave = |said: &str, arg: &Arg, value: f64| Given::new(said, "", &[]).covers(arg, value);
        let metres = |said: &str, value: f64| gave(said, &arg("distance_m"), value);
        assert!(!metres("Walk forward", 1.0));
        assert!(!metres("Walk to the kitchen, then a metre", 3.5));
        assert!(metres("Walk forward two metres", 2.0));
        assert!(metres("walk 3 m", 1.0), "a long walk takes several steps");
        assert!(metres("half a metre, twice", 1.0));
        assert!(metres("Go back a bit", 0.3) && !metres("Go back a bit", 2.0));
        assert!(metres("step back until you see the table", 0.7));
        let degrees = |said: &str, value: f64| gave(said, &arg("degrees"), value);
        assert!(!degrees("Turn left", 90.0));
        assert!(degrees("Turn right a quarter turn", -90.0));
        assert!(degrees("Look around", 90.0), "a turn in four");
        assert!(degrees("turn 30", 30.0) && !degrees("walk 2 m and turn", 90.0));
        assert!(degrees("turn to the window", 37.0) && !degrees("turn to the left", 37.0));
        let mut usual = arg("degrees");
        usual.default = Some("90".to_owned());
        assert!(gave("Turn left", &usual, 90.0) && !gave("Turn left", &usual, 45.0));
    }

    #[test]
    fn what_was_said_before_gives_the_very_amount_and_no_more() {
        let given = |request: &str, heard: &str, value: f64| {
            Given::new(request, heard, &[]).covers(&arg("distance_m"), value)
        };
        let before = "Walk two metres forward";
        assert!(given("And the same back", before, -2.0));
        assert!(!given("Walk back", before, -1.0), "a part of it");
        assert!(!given("Walk back", before, -4.0), "twice it");
        let left = "step back until you see the table";
        assert!(given(left, "", 0.7) && !given("Walk forward", left, 0.7));
    }

    #[test]
    fn what_a_tool_measured_is_given_too() {
        let scan = Arc::new(serde_json::json!({
            "message": "0.41 m from the desk",
            "data": {"ahead_m": 1.8, "x": 2.6, "doors": [{"bearing_deg": -37.0}]},
        }));
        let given = Given::new("stop half a metre before the wall", "", &[scan]);
        let metres = |value: f64| given.covers(&arg("distance_m"), value);
        assert!(metres(1.8) && metres(1.3) && metres(0.41));
        assert!(!metres(2.6), "a coordinate is no distance");
        assert!(!metres(1.0 + 0.1));
        assert!(given.covers(&arg("degrees"), 37.0) && !given.covers(&arg("degrees"), 40.0));
    }

    #[test]
    fn an_answer_gives_one_amount() {
        assert_eq!(answered("half a metre", "distance_m"), Some(0.5));
        assert_eq!(answered("2", "distance_m"), Some(2.0));
        assert_eq!(answered("1 m or 2 m", "distance_m"), None);
        assert_eq!(answered("to the table", "distance_m"), None);
        assert_eq!(answered("45 degrees", "distance_m"), None);
    }
}
