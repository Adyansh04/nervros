//! Times as people say them, on the computer's own clock: "yesterday afternoon", "2 h ago" and
//! "14:00 to 16:00" read into a period of the past, "friday 18:00" into a deadline, and a moment
//! written as "yesterday 14:05".

use jiff::civil::{Date, Time, Weekday};
use jiff::tz::TimeZone;
use jiff::{Span, Timestamp, ToSpan as _, Zoned};
use serde::{Deserialize, Serialize};

use crate::mission::amounts;

/// How far either way of a single time its period reaches, minutes: "at three" is not a second.
const AROUND_MIN: i64 = 30;
/// "3 h ago" reaches this share of itself either way, and at most this many seconds.
const AROUND_SHARE: f64 = 0.15;
const AROUND_MOST_S: f64 = 2700.0;
/// "A few hours" may be this many.
const A_FEW: f64 = 8.0;
const DAY_S: f64 = 86_400.0;

/// A stretch of time, seconds since 1970.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Period {
    /// Its start.
    pub from_s: f64,
    /// Its end.
    pub to_s: f64,
}

impl Period {
    /// All of time.
    pub const ALWAYS: Self = Self {
        from_s: 0.0,
        to_s: f64::MAX,
    };

    /// Whether `at_s` lies in it.
    #[must_use]
    pub fn holds(&self, at_s: f64) -> bool {
        (self.from_s..=self.to_s).contains(&at_s)
    }
}

/// `at_s` on the local clock; 1970 for what is no time.
fn local(at_s: f64) -> Zoned {
    jiff::SignedDuration::try_from_secs_f64(at_s)
        .and_then(Timestamp::from_duration)
        .unwrap_or(Timestamp::UNIX_EPOCH)
        .to_zoned(TimeZone::system())
}

#[expect(clippy::cast_precision_loss, reason = "seconds since 1970")]
fn seconds(at: &Zoned) -> f64 {
    at.timestamp().as_second() as f64
}

/// `at_s` as a person would write it now: "today 14:05", "yesterday 09:30", "tomorrow 18:00", "Mon 28
/// Dec 09:10", or with its year when that is another.
#[must_use]
pub fn said(at_s: f64, now_s: f64) -> String {
    let (at, now) = (local(at_s), local(now_s));
    let time = at.strftime("%H:%M").to_string();
    let days = (now.date() - at.date()).get_days();
    match days {
        0 => format!("today {time}"),
        1 => format!("yesterday {time}"),
        -1 => format!("tomorrow {time}"),
        _ if at.year() == now.year() => format!("{} {time}", at.strftime("%a %-d %b")),
        _ => format!("{} {time}", at.strftime("%-d %b %Y")),
    }
}

/// `at_s` in full, for a reader who does not know what day it is: "Tue 29 Dec 2026 15:20".
#[must_use]
pub fn written(at_s: f64) -> String {
    local(at_s).strftime("%a %-d %b %Y %H:%M").to_string()
}

/// Reads the period `text` names, seen from `now_s`: a day ("today", "yesterday", "monday",
/// "28 Dec", "2026-12-28"), a part of one ("yesterday afternoon", "this morning", "last night"), a
/// time or two on one ("14:00", "yesterday from 14:00 to 16:00"), a stretch up to now ("last 3 h",
/// "2 days ago", "this week", "since yesterday 18:00"), or all until one ("before monday").
///
/// # Errors
///
/// `text` names none; the message says what can be said.
pub fn period(text: &str, now_s: f64) -> Result<Period, String> {
    let now = local(now_s);
    let lower = text.trim().to_lowercase();
    let words = words(&lower);
    // A single time of day is that moment where it is an edge, and else the time around it.
    let named = |words: &[&str], edge: bool| {
        stretch(words, &now, now_s).or_else(|| {
            let (date, rest) = day(words, &now, Way::Back);
            part_of(date, &rest, &now, edge)
        })
    };
    let before = |to_s: f64| Period {
        from_s: Period::ALWAYS.from_s,
        to_s,
    };
    let found = match words.as_slice() {
        ["since" | "after", rest @ ..] => named(rest, true).map(|p| Period {
            to_s: now_s.max(p.from_s),
            ..p
        }),
        // "Before 12" is today's morning, "before yesterday" everything until then.
        ["before", rest @ ..] if times(rest).is_none() => {
            named(rest, true).map(|p| before(p.from_s))
        }
        ["until" | "till", rest @ ..] if times(rest).is_none() => {
            named(rest, true).map(|p| before(p.to_s))
        }
        all => named(all, false),
    };
    found.ok_or_else(|| {
        format!(
            "\"{text}\" names no time: say it as \"today\", \"yesterday afternoon\", \"last 3 h\", \
             \"since monday 14:00\", \"monday 14:00 to 16:00\" or \"2026-12-28\""
        )
    })
}

/// Reads when what `text` names began, seen from `now_s`: a time of day to the minute, as "since
/// yesterday 18:00" means it, and else the start of its [`period`].
///
/// # Errors
///
/// As for [`period`].
pub fn since(text: &str, now_s: f64) -> Result<f64, String> {
    period(&format!("since {text}"), now_s)
        .or_else(|_| period(text, now_s))
        .map(|p| p.from_s)
}

/// Reads until when `text` says something holds, seen from `now_s`: a day lasts to its end
/// ("today", "friday", "31 Dec"), a time comes next ("18:00", "tomorrow 9:00"), and a length runs
/// from now ("2 h", "for three days").
///
/// # Errors
///
/// `text` names no such time, or one that has passed; the message says what can be said.
pub fn deadline(text: &str, now_s: f64) -> Result<f64, String> {
    let now = local(now_s);
    let lower = text.trim().to_lowercase();
    let words = words(&lower);
    let words = match words.as_slice() {
        ["for" | "until" | "till", rest @ ..] | rest => rest,
    };
    let after = length(words)
        .filter(|(_, left)| left.is_empty() || *left == ["from", "now"])
        .map(|(length, _)| now_s + length.seconds);
    after
        .or_else(|| day_ends(words, &now).map(|until| seconds(&until)))
        .filter(|until| *until > now_s)
        .ok_or_else(|| {
            format!(
                "\"{text}\" names no time to come: say it as \"today\", \"friday 18:00\", \"2 h\" \
                 or \"2027-01-15\""
            )
        })
}

/// When the day, the part of one or the time that `words` name next is over.
fn day_ends(words: &[&str], now: &Zoned) -> Option<Zoned> {
    let (date, rest) = day(words, now, Way::Ahead);
    let on = date.unwrap_or_else(|| now.date());
    let next = on.checked_add(1.day()).ok()?;
    let rest: Vec<&str> = rest.into_iter().filter(|w| *w != "at").collect();
    Some(match rest.as_slice() {
        [] => start(date.and(Some(next))?),
        ["morning" | "noon"] => at(on, 12),
        ["afternoon"] => at(on, 18),
        ["evening"] => at(on, 23),
        ["night" | "tonight"] => at(next, 6),
        rest => {
            let (Some(time), None) = times(rest)? else {
                return None;
            };
            let today = on_clock(on, time);
            if date.is_none() && today <= *now {
                on_clock(next, time)
            } else {
                today
            }
        }
    })
}

/// Hours of the day, each day or on some: "22:00 to 07:00", "on sundays", "at night".
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Hours {
    /// Minutes since midnight.
    pub from: u16,
    /// Minutes since midnight; before `from`, the next day's; as `from`, the whole day.
    pub to: u16,
    /// The weekdays they begin on, 0 for Monday; empty for every day.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub days: Vec<u8>,
}

impl Hours {
    /// Reads hours as a person says them.
    ///
    /// # Errors
    ///
    /// `text` names none; the message says what can be said.
    pub fn read(text: &str) -> Result<Self, String> {
        let lower = text.trim().to_lowercase().replace(['-', '–'], " to ");
        // "sundays" too.
        let one = |word: &'_ str| word.strip_suffix('s').unwrap_or(word).to_owned();
        let on = |word: &str| {
            let day = weekday(word).or_else(|| weekday(&one(word)))?;
            u8::try_from(day.to_monday_zero_offset()).ok()
        };
        let mut days: Vec<u8> = Vec::new();
        let mut rest: Vec<&str> = Vec::new();
        let all = words(&lower);
        let mut i = 0;
        while i < all.len() {
            // "Monday to Friday", and over the end of the week.
            if let [from, "to" | "through" | "until" | "till", to, ..] = &all[i..]
                && let (Some(from), Some(to)) = (on(from), on(to))
            {
                days.extend((0..=(to + 7 - from) % 7).map(|n| (from + n) % 7));
                i += 3;
                continue;
            }
            match (on(all[i]), one(all[i]).as_str()) {
                (Some(day), _) => days.push(day),
                (None, "weekend") => days.extend([5, 6]),
                (None, "weekday" | "workday") => days.extend(0..5),
                (None, "at" | "every" | "each" | "day" | "and" | "during" | "daily") => {}
                (None, "night") => rest.push("night"),
                (None, "morning") => rest.push("morning"),
                (None, "afternoon") => rest.push("afternoon"),
                (None, "evening") => rest.push("evening"),
                _ => rest.push(all[i]),
            }
            i += 1;
        }
        let minutes = |t: Time| {
            u16::try_from(t.hour()).unwrap_or(0) * 60 + u16::try_from(t.minute()).unwrap_or(0)
        };
        let (from, to) = match rest.as_slice() {
            [] if !days.is_empty() => (0, 0),
            ["night"] => (22 * 60, 6 * 60),
            ["morning"] => (5 * 60, 12 * 60),
            ["afternoon"] => (12 * 60, 18 * 60),
            ["evening"] => (17 * 60, 23 * 60),
            // The rest of the night.
            ["after", "midnight"] => (0, 6 * 60),
            rest => match times(rest) {
                Some((Some(from), Some(to))) => (minutes(from), minutes(to)),
                Some((Some(from), None)) if matches!(rest[0], "after" | "since" | "from") => {
                    (minutes(from), 0)
                }
                Some((None, Some(to))) => (0, minutes(to)),
                _ => {
                    return Err(format!(
                        "\"{text}\" names no hours: say them as \"22:00 to 07:00\", \"night\" or \
                         \"sunday 12:00 to 15:00\""
                    ));
                }
            },
        };
        days.sort_unstable();
        days.dedup();
        Ok(Self { from, to, days })
    }

    /// Whether `at_s` lies in them.
    #[must_use]
    pub fn hold(&self, at_s: f64) -> bool {
        let at = local(at_s);
        let minute =
            u16::try_from(at.hour()).unwrap_or(0) * 60 + u16::try_from(at.minute()).unwrap_or(0);
        let today = u8::try_from(at.weekday().to_monday_zero_offset()).unwrap_or(0);
        let on = |day: u8| self.days.is_empty() || self.days.contains(&day);
        match self.from.cmp(&self.to) {
            std::cmp::Ordering::Less => on(today) && (self.from..self.to).contains(&minute),
            std::cmp::Ordering::Equal => on(today),
            // Over midnight: those that began today, or the ones of yesterday still running.
            std::cmp::Ordering::Greater => {
                (on(today) && minute >= self.from) || (on((today + 6) % 7) && minute < self.to)
            }
        }
    }

    /// Them in words: "from 22:00 to 07:00", "on Sun from 12:00 to 15:00".
    #[must_use]
    pub fn said(&self) -> String {
        const NAMES: [&str; 7] = ["Mon", "Tue", "Wed", "Thu", "Fri", "Sat", "Sun"];
        let clock = |m: u16| format!("{:02}:{:02}", m / 60, m % 60);
        let days: Vec<&str> = self
            .days
            .iter()
            .filter_map(|d| NAMES.get(usize::from(*d)).copied())
            .collect();
        let hours = (self.from != self.to)
            .then(|| format!("from {} to {}", clock(self.from), clock(self.to)));
        let days = (!days.is_empty()).then(|| format!("on {}", days.join(", ")));
        let said: Vec<String> = [days, hours].into_iter().flatten().collect();
        if said.is_empty() {
            "all day".to_owned()
        } else {
            said.join(" ")
        }
    }
}

/// Which way from now a day is looked for.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Way {
    Back,
    Ahead,
}

/// The words of a time that carry it, an ISO date whole.
fn words(lower: &str) -> Vec<&str> {
    let is_date = |w: &str| w.parse::<Date>().is_ok();
    lower
        .split(|c: char| c.is_whitespace() || c == ',')
        .flat_map(|w| match w.split_once('t') {
            Some((date, time)) if is_date(date) => vec![date, time],
            _ if is_date(w) => vec![w],
            _ => w.split(['-', '–']).collect(),
        })
        .filter(|w| !w.is_empty() && !matches!(*w, "the" | "on" | "in" | "of" | "o'clock" | "uhr"))
        .collect()
}

/// "last 3 h", "past two days", "3 h ago", "this week": what runs up to now, or lies a length
/// before it; "about an hour ago" and "over the last hour" are the same.
fn stretch(words: &[&str], now: &Zoned, now_s: f64) -> Option<Period> {
    let until_now = |from_s: f64| Period {
        from_s,
        to_s: now_s,
    };
    let words = match words {
        [
            "about" | "around" | "roughly" | "over" | "within" | "during",
            rest @ ..,
        ] => rest,
        all => all,
    };
    match words {
        ["last" | "past" | "previous", rest @ ..] if !rest.is_empty() => {
            if rest == ["week"] {
                return Some(until_now(seconds(&start(
                    now.date().checked_sub(7.days()).ok()?,
                ))));
            }
            let (length, left) = length(rest)?;
            left.is_empty().then(|| until_now(now_s - length.most_s()))
        }
        ["this", "week"] => {
            let monday = now
                .date()
                .checked_sub(i64::from(now.weekday().to_monday_zero_offset()).days())
                .ok()?;
            Some(until_now(seconds(&start(monday))))
        }
        [.., "ago"] => {
            let (length, left) = length(&words[..words.len() - 1])?;
            if !left.is_empty() {
                return None;
            }
            if length.vague {
                return Some(Period {
                    from_s: now_s - length.most_s(),
                    to_s: now_s - length.unit_s,
                });
            }
            let at_s = now_s - length.seconds;
            // Days ago is the whole of that day.
            if length.unit_s >= DAY_S {
                let day = local(at_s).date();
                return Some(Period {
                    from_s: seconds(&start(day)),
                    to_s: seconds(&start(day.checked_add(1.day()).ok()?)),
                });
            }
            let slack = (length.seconds * AROUND_SHARE).min(AROUND_MOST_S);
            Some(Period {
                from_s: at_s - slack,
                to_s: at_s + slack,
            })
        }
        _ => None,
    }
}

/// The length of time `text` says, s: "26h", "90 min", "two days".
///
/// # Errors
///
/// It says none.
pub fn seconds_in(text: &str) -> Result<f64, String> {
    let lower = text.trim().to_lowercase();
    length(&words(&lower))
        .filter(|(_, left)| left.is_empty())
        .map(|(length, _)| length.seconds)
        .ok_or_else(|| format!("\"{text}\" is no length of time, such as \"26h\" or \"90 min\""))
}

/// A length of time as somebody says it.
struct Length {
    seconds: f64,
    /// The unit it is counted in, s.
    unit_s: f64,
    /// "A few" or "a couple of" them.
    vague: bool,
}

impl Length {
    /// The most it may mean, s.
    fn most_s(&self) -> f64 {
        if self.vague {
            A_FEW * self.unit_s
        } else {
            self.seconds
        }
    }
}

/// The length `words` begin with, and the words after it: "3 h", "90 min", "an hour", "two days",
/// "3h", "a few hours"; a unit by itself is one of it.
fn length<'w, 'a>(words: &'w [&'a str]) -> Option<(Length, &'w [&'a str])> {
    let unit = |w: &str| -> Option<f64> {
        Some(match w.trim_end_matches('.').trim_end_matches('s') {
            "" | "sec" | "second" => 1.0,
            "m" | "min" | "minute" => 60.0,
            "h" | "hr" | "hour" => 3600.0,
            "d" | "day" => DAY_S,
            "w" | "week" => 7.0 * DAY_S,
            _ => return None,
        })
    };
    let of = |n: f64, unit_s: f64| Length {
        seconds: n * unit_s,
        unit_s,
        vague: false,
    };
    let words = match words {
        // "a few hours", "a couple of days"; "half an hour" keeps its half.
        ["a", rest @ ..] if matches!(rest.first(), Some(&"few" | &"couple")) => rest,
        all => all,
    };
    let (first, rest) = words.split_first()?;
    if matches!(*first, "few" | "couple") {
        let vague = Length {
            vague: true,
            ..of(3.0, unit(rest.first()?)?)
        };
        return Some((vague, &rest[1..]));
    }
    let number = if *first == "half" {
        Some((0.5, 1))
    } else {
        amounts::number(words, 0)
    };
    if let Some((n, next)) = number {
        let rest = match &words[next..] {
            ["a" | "an", r @ ..] | r => r,
        };
        return Some((of(n, unit(rest.first()?)?), &rest[1..]));
    }
    // "3h", "90min".
    let digits = first.find(|c: char| !c.is_ascii_digit() && c != '.');
    if let Some(at) = digits.filter(|at| *at > 0) {
        let n = first[..at].parse::<f64>().ok()?;
        return Some((of(n, unit(&first[at..])?), rest));
    }
    let one = unit(first).filter(|_| first.len() > 2)?;
    Some((of(1.0, one), rest))
}

/// The day `words` name, the nearest one that `way`, and the other words; none named leaves them
/// all.
fn day<'a>(words: &[&'a str], now: &Zoned, way: Way) -> (Option<Date>, Vec<&'a str>) {
    let today = now.date();
    let without = |used: &[usize]| {
        words
            .iter()
            .enumerate()
            .filter(|(i, _)| !used.contains(i))
            .map(|(_, w)| *w)
            .collect::<Vec<_>>()
    };
    let off = |days: i64| today.checked_add(days.days()).ok();
    for (i, w) in words.iter().enumerate() {
        if let Ok(date) = w.parse::<Date>() {
            return (Some(date), without(&[i]));
        }
        match *w {
            "today" => return (Some(today), without(&[i])),
            "tomorrow" => return (off(1), without(&[i])),
            "yesterday" if i >= 2 && words[i - 2..i] == ["day", "before"] => {
                return (off(-2), without(&[i - 2, i - 1, i]));
            }
            "yesterday" => return (off(-1), without(&[i])),
            _ => {}
        }
        if let Some(weekday) = weekday(w) {
            // Today counts, unless another one is said.
            let days = match way {
                Way::Back => -i64::from(now.weekday().since(weekday)),
                Way::Ahead => i64::from(now.weekday().until(weekday)),
            };
            let said = i.checked_sub(1).map(|j| words[j]);
            let other = matches!(said, Some("last" | "next"));
            let days = match way {
                _ if days != 0 || !other => days,
                Way::Back => -7,
                Way::Ahead => 7,
            };
            let used: &[usize] = if other { &[i - 1, i] } else { &[i] };
            return (off(days), without(used));
        }
        if let Some(month) = month(w) {
            let number = |j: Option<usize>| {
                let j = j?;
                let text = words
                    .get(j)?
                    .trim_end_matches(|c: char| !c.is_ascii_digit());
                Some((j, text.parse::<i8>().ok()?))
            };
            // "28 dec" before "dec 28": "14:00 dec 28" has a number on each side.
            if let Some((j, n)) = number(i.checked_sub(1)).or_else(|| number(Some(i + 1))) {
                let in_year = |year: i16| Date::new(year, month, n).ok();
                let this = in_year(now.year());
                let date = match way {
                    Way::Back => this
                        .filter(|d| *d <= today)
                        .or_else(|| in_year(now.year() - 1)),
                    Way::Ahead => this
                        .filter(|d| *d >= today)
                        .or_else(|| in_year(now.year() + 1)),
                };
                return (date, without(&[i, j]));
            }
        }
    }
    (None, words.to_vec())
}

fn weekday(word: &str) -> Option<Weekday> {
    const DAYS: [(&str, Weekday); 7] = [
        ("monday", Weekday::Monday),
        ("tuesday", Weekday::Tuesday),
        ("wednesday", Weekday::Wednesday),
        ("thursday", Weekday::Thursday),
        ("friday", Weekday::Friday),
        ("saturday", Weekday::Saturday),
        ("sunday", Weekday::Sunday),
    ];
    by_name(word, &DAYS)
}

fn month(word: &str) -> Option<i8> {
    const MONTHS: [(&str, i8); 12] = [
        ("january", 1),
        ("february", 2),
        ("march", 3),
        ("april", 4),
        ("may", 5),
        ("june", 6),
        ("july", 7),
        ("august", 8),
        ("september", 9),
        ("october", 10),
        ("november", 11),
        ("december", 12),
    ];
    by_name(word, &MONTHS)
}

/// What `word` names in full or by its first three letters or more.
fn by_name<T: Copy>(word: &str, names: &[(&str, T)]) -> Option<T> {
    let word = word.trim_end_matches('.');
    names
        .iter()
        .find(|(name, _)| word.len() >= 3 && name.starts_with(word))
        .map(|(_, value)| *value)
}

/// The start of `date`, on the local clock.
fn start(date: Date) -> Zoned {
    date.to_zoned(TimeZone::system())
        .unwrap_or_else(|_| local(0.0))
}

/// `time` on `date`, on the local clock.
fn on_clock(date: Date, time: Time) -> Zoned {
    date.to_datetime(time)
        .to_zoned(TimeZone::system())
        .unwrap_or_else(|_| start(date))
}

/// The full `hour` on `date`, on the local clock.
fn at(date: Date, hour: i8) -> Zoned {
    on_clock(date, Time::constant(hour, 0, 0, 0))
}

/// The part of `date` that `rest` names: all of it when it names nothing. With no date, today, or
/// yesterday for a time that has not come yet. A single time is that moment for an `edge`, and else
/// the time around it.
fn part_of(date: Option<Date>, rest: &[&str], now: &Zoned, edge: bool) -> Option<Period> {
    let on = date.unwrap_or_else(|| now.date());
    let between = |from: &Zoned, to: &Zoned| Period {
        from_s: seconds(from),
        to_s: seconds(to),
    };
    let next = on.checked_add(1.day()).ok()?;
    // With no day named it is the last one on which it has begun: at one in the night, "this
    // morning" is the day before's.
    let begun = |from: &Zoned| {
        if date.is_none() && from > now {
            on.checked_sub(1.day()).ok()
        } else {
            Some(on)
        }
    };
    let part = |from: i8, to: i8| {
        let on = begun(&at(on, from))?;
        // Until an hour of the next day for one that ends before it begins.
        let ends = if to < from {
            on.checked_add(1.day()).ok()?
        } else {
            on
        };
        Some(between(&at(on, from), &at(ends, to)))
    };
    let rest: Vec<&str> = rest
        .iter()
        .copied()
        .filter(|w| !matches!(*w, "this" | "at" | "around" | "about"))
        .collect();
    match rest.as_slice() {
        // Nothing but a day, which must have been named.
        [] => return date.map(|d| between(&start(d), &start(next))),
        ["morning"] => return part(5, 12),
        ["lunchtime"] => return part(11, 14),
        ["noon" | "midday"] if !edge => return part(11, 14),
        ["afternoon"] => return part(12, 18),
        ["evening"] => return part(17, 23),
        // The night a day ends with: "last night" is yesterday's.
        ["night" | "tonight"] => return part(20, 6),
        ["last", "night"] | ["overnight"] => {
            let before = on.checked_sub(1.day()).ok()?;
            return Some(between(&at(before, 20), &at(on, 6)));
        }
        // "Last night 22:00" is yesterday's, "last night 2:00" the last one there was.
        ["last", "night", time @ ..] => {
            let (from, to) = times(time)?;
            let late = from.or(to)?.hour() >= 12;
            let before = on.checked_sub(1.day()).ok()?;
            return part_of(late.then_some(before), time, now, edge);
        }
        _ => {}
    }
    let (from, to) = times(&rest)?;
    let on = begun(&on_clock(on, from.or(to)?))?;
    let around = Span::new().minutes(AROUND_MIN);
    Some(match (from, to) {
        (Some(from), Some(to)) if to < from => between(
            &on_clock(on, from),
            &on_clock(on.checked_add(1.day()).ok()?, to),
        ),
        (Some(from), Some(to)) => between(&on_clock(on, from), &on_clock(on, to)),
        (Some(from), None) if rest[0] == "since" => between(&on_clock(on, from), now),
        (Some(from), None) if matches!(rest[0], "after" | "from") => {
            let end = start(on.checked_add(1.day()).ok()?);
            between(&on_clock(on, from), &end.min(now.clone()))
        }
        (Some(at), None) if edge => between(&on_clock(on, at), &on_clock(on, at)),
        (Some(at), None) => {
            let at = on_clock(on, at);
            between(&at.checked_sub(around).ok()?, &at.checked_add(around).ok()?)
        }
        (None, Some(to)) => between(&start(on), &on_clock(on, to)),
        (None, None) => return None,
    })
}

/// The one or two times of day in `words`, "14:00", "2 pm", "9", with the words that join them;
/// none when a word is no part of that. After "until" or "before" a single time is the end, and the
/// first of two is on the clock's side the second's says: "2 to 4 pm", "11 to 2 pm".
fn times(words: &[&str]) -> Option<(Option<Time>, Option<Time>)> {
    let mut found: Vec<(Time, Option<i8>)> = Vec::new();
    let mut ends = false;
    let mut i = 0;
    while i < words.len() {
        let next = words.get(i + 1).copied().unwrap_or_default();
        match words[i] {
            "until" | "till" | "before" => ends = found.is_empty(),
            "from" | "between" | "since" | "after" | "to" | "and" => {}
            w => {
                let (time, half, both) = clock_time(w, next)?;
                found.push((time, half));
                i += usize::from(both);
            }
        }
        i += 1;
    }
    match found.as_slice() {
        [(at, _)] if ends => Some((None, Some(*at))),
        [(at, _)] => Some((Some(*at), None)),
        [(from, None), (to, Some(half))] if (1..=12).contains(&from.hour()) => {
            let on = |half: i8| Time::new(from.hour() % 12 + half, from.minute(), 0, 0).ok();
            let from = on(*half)
                .filter(|from| from < to)
                .or_else(|| on(12 - half))?;
            Some((Some(from), Some(*to)))
        }
        [(from, _), (to, _)] => Some((Some(*from), Some(*to))),
        _ => None,
    }
}

/// `word` as a time of day, the hours its "am" or "pm" adds (0 or 12) when it has one, and whether
/// that was `next`.
fn clock_time(word: &str, next: &str) -> Option<(Time, Option<i8>, bool)> {
    match word {
        "noon" | "midday" => return Some((Time::constant(12, 0, 0, 0), Some(12), false)),
        "midnight" => return Some((Time::midnight(), Some(0), false)),
        _ => {}
    }
    let digits = word
        .find(|c: char| !c.is_ascii_digit() && !matches!(c, ':' | '.'))
        .unwrap_or(word.len());
    let (clock, tail) = word.split_at(digits);
    let half = |w: &str| match w {
        "am" | "a.m." => Some(0),
        "pm" | "p.m." => Some(12),
        _ => None,
    };
    let (adds, both) = match (half(tail), half(next)) {
        (Some(h), _) => (Some(h), false),
        (None, Some(h)) if tail.is_empty() => (Some(h), true),
        _ if tail.is_empty() || tail == "h" => (None, false),
        _ => return None,
    };
    let mut parts = clock.split([':', '.']);
    let hour: i8 = parts.next()?.parse().ok()?;
    let minute: i8 = parts.next().map_or(Some(0), |m| m.parse().ok())?;
    let hour = match adds {
        Some(h) => hour % 12 + h,
        None => hour,
    };
    Some((Time::new(hour, minute, 0, 0).ok()?, adds, both))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Tuesday, 29 December 2026, 15:20 on the local clock.
    fn now() -> f64 {
        seconds(
            &jiff::civil::date(2026, 12, 29)
                .at(15, 20, 0, 0)
                .to_zoned(TimeZone::system())
                .unwrap(),
        )
    }

    /// The period as "29 15:20 > 29 16:00", days and times on the local clock.
    fn reads(text: &str) -> String {
        reads_at(text, now())
    }

    fn reads_at(text: &str, now_s: f64) -> String {
        match period(text, now_s) {
            Ok(p) => {
                let show = |s: f64| local(s).strftime("%-d %H:%M").to_string();
                format!("{} > {}", show(p.from_s), show(p.to_s))
            }
            Err(e) => e,
        }
    }

    #[test]
    fn days_and_their_parts_are_read_as_a_person_means_them() {
        for (text, means) in [
            ("today", "29 00:00 > 30 00:00"),
            ("yesterday", "28 00:00 > 29 00:00"),
            ("the day before yesterday", "27 00:00 > 28 00:00"),
            ("yesterday afternoon", "28 12:00 > 28 18:00"),
            ("this morning", "29 05:00 > 29 12:00"),
            ("last night", "28 20:00 > 29 06:00"),
            ("overnight", "28 20:00 > 29 06:00"),
            ("Sunday", "27 00:00 > 28 00:00"),
            ("on Monday evening", "28 17:00 > 28 23:00"),
            ("last tuesday", "22 00:00 > 23 00:00"),
            ("24 Dec", "24 00:00 > 25 00:00"),
            ("December 24th", "24 00:00 > 25 00:00"),
            ("2026-12-24", "24 00:00 > 25 00:00"),
            ("this week", "28 00:00 > 29 15:20"),
            ("since yesterday", "28 00:00 > 29 15:20"),
            ("since yesterday 18:00", "28 18:00 > 29 15:20"),
            ("since this morning", "29 05:00 > 29 15:20"),
            ("since 18:00", "28 18:00 > 29 15:20"),
            ("since 2026-12-20", "20 00:00 > 29 15:20"),
            ("yesterday after 18:00", "28 18:00 > 29 00:00"),
        ] {
            assert_eq!(reads(text), means, "{text}");
        }
        for (text, until) in [
            ("before 2026-12-24", "24 00:00"),
            ("before yesterday 18:00", "28 18:00"),
            ("until yesterday", "29 00:00"),
        ] {
            let read = period(text, now()).unwrap();
            assert!(read.from_s <= 0.0, "{text}");
            assert_eq!(
                local(read.to_s).strftime("%-d %H:%M").to_string(),
                until,
                "{text}"
            );
        }
        assert!(
            period("30 dec", now()).unwrap().to_s < now(),
            "a date to come was last year's"
        );
    }

    #[test]
    fn a_part_of_a_day_is_the_last_one_that_has_begun() {
        let past_midnight = now() + 10.0 * 3600.0; // 30 December, 01:20.
        for (text, means) in [
            ("this morning", "29 05:00 > 29 12:00"),
            ("this evening", "29 17:00 > 29 23:00"),
            ("tonight", "29 20:00 > 30 06:00"),
            ("yesterday morning", "29 05:00 > 29 12:00"),
            ("today", "30 00:00 > 31 00:00"),
        ] {
            assert_eq!(reads_at(text, past_midnight), means, "{text}");
        }
        assert_eq!(reads("this evening"), "28 17:00 > 28 23:00");
    }

    #[test]
    fn times_of_day_stand_alone_or_in_pairs() {
        for (text, means) in [
            ("14:00", "29 13:30 > 29 14:30"),
            ("around 2 pm", "29 13:30 > 29 14:30"),
            ("at 18:00", "28 17:30 > 28 18:30"),
            ("yesterday 9", "28 08:30 > 28 09:30"),
            ("yesterday from 14:00 to 16:30", "28 14:00 > 28 16:30"),
            ("last night at 22:00", "28 21:30 > 28 22:30"),
            ("since last night 22:00", "28 22:00 > 29 15:20"),
            ("last night from 23:00 to 2:00", "28 23:00 > 29 02:00"),
            ("last night 2:00", "29 01:30 > 29 02:30"),
            ("between 9 and 11", "29 09:00 > 29 11:00"),
            ("14:00-15:00", "29 14:00 > 29 15:00"),
            ("since 9:00", "29 09:00 > 29 15:20"),
            ("today before 12", "29 00:00 > 29 12:00"),
            ("yesterday 22:00 to 2:00", "28 22:00 > 29 02:00"),
            ("from 2 to 4 pm", "29 14:00 > 29 16:00"),
            ("yesterday 11 to 2 pm", "28 11:00 > 28 14:00"),
            ("yesterday 9 to 11 am", "28 09:00 > 28 11:00"),
            ("2026-12-24T14:00", "24 13:30 > 24 14:30"),
            ("2026-12-24 14:00 to 15:00", "24 14:00 > 24 15:00"),
        ] {
            assert_eq!(reads(text), means, "{text}");
        }
    }

    #[test]
    fn lengths_run_up_to_now_or_lie_before_it() {
        for (text, means) in [
            ("last 3 h", "29 12:20 > 29 15:20"),
            ("the last hour", "29 14:20 > 29 15:20"),
            ("past two days", "27 15:20 > 29 15:20"),
            ("last 90min", "29 13:50 > 29 15:20"),
            ("half an hour ago", "29 14:45 > 29 14:54"),
            ("2 hours ago", "29 13:02 > 29 13:38"),
            ("26 hours ago", "28 12:35 > 28 14:05"),
            ("a few hours ago", "29 07:20 > 29 14:20"),
            ("the last few days", "21 15:20 > 29 15:20"),
            ("a couple of minutes ago", "29 15:12 > 29 15:19"),
            ("two days ago", "27 00:00 > 28 00:00"),
            ("about an hour ago", "29 14:11 > 29 14:29"),
            ("over the last hour", "29 14:20 > 29 15:20"),
            ("the last fifteen minutes", "29 15:05 > 29 15:20"),
            ("the last forty five minutes", "29 14:35 > 29 15:20"),
        ] {
            assert_eq!(reads(text), means, "{text}");
        }
        for text in ["nan days ago", "last inf h"] {
            assert!(period(text, now()).is_err(), "{text}");
        }
        assert!(period("last 1e20 h", now()).is_ok(), "long, and no crash");
    }

    #[test]
    fn a_start_is_the_time_itself_or_where_its_period_begins() {
        for (text, means) in [
            ("yesterday 18:00", "28 18:00"),
            ("since yesterday 18:00", "28 18:00"),
            ("18:00", "28 18:00"),
            ("9 am", "29 09:00"),
            ("noon", "29 12:00"),
            ("midnight", "29 00:00"),
            ("this morning", "29 05:00"),
            ("last night", "28 20:00"),
            ("Sunday", "27 00:00"),
            ("last 3 h", "29 12:20"),
        ] {
            let read = since(text, now()).unwrap();
            assert_eq!(
                local(read).strftime("%-d %H:%M").to_string(),
                means,
                "{text}"
            );
        }
        assert!(since("the kitchen", now()).is_err());
    }

    #[test]
    fn a_deadline_lies_ahead() {
        for (text, means) in [
            ("today", "30 00:00"),
            ("tomorrow", "31 00:00"),
            ("tonight", "30 06:00"),
            ("friday", "2 00:00"),
            ("until friday 18:00", "1 18:00"),
            ("next tuesday", "6 00:00"),
            ("tomorrow morning", "30 12:00"),
            ("18:00", "29 18:00"),
            ("9:00", "30 09:00"),
            ("31 dec", "1 00:00"),
            ("5 jan", "6 00:00"),
            ("2027-01-15", "16 00:00"),
            ("for 2 h", "29 17:20"),
            ("three days", "1 15:20"),
        ] {
            let until = deadline(text, now()).map(|s| local(s).strftime("%-d %H:%M").to_string());
            assert_eq!(until.as_deref(), Ok(means), "{text}");
        }
        for text in ["yesterday", "soon", "the kitchen", "2020-01-01"] {
            assert!(deadline(text, now()).is_err(), "{text}");
        }
        assert_eq!(
            said(deadline("tomorrow 18:00", now()).unwrap(), now()),
            "tomorrow 18:00"
        );
    }

    #[test]
    fn hours_hold_over_midnight_and_on_their_days() {
        let holds = |hours: &str, text: &str| {
            let hours = Hours::read(hours).unwrap();
            // The moment itself: the middle of the half hour either way.
            hours.hold(period(text, now()).unwrap().from_s + 1800.0)
        };
        assert!(holds("22:00 to 07:00", "yesterday 23:00"));
        assert!(holds("22:00-07:00", "today 6:00"));
        assert!(!holds("22:00 to 07:00", "today 12:00"));
        assert!(holds("at night", "today 3:00"));
        // Yesterday was a Monday.
        assert!(holds("monday 22:00 to 7:00", "today 6:00"));
        assert!(!holds("sunday 22:00 to 7:00", "today 6:00"));
        assert!(holds("on sundays", "sunday 12:00") && !holds("sundays", "today 12:00"));
        assert!(holds("weekdays after 20:00", "yesterday 21:00"));
        // Today is a Tuesday.
        for days in [
            "Monday to Friday, 9 to 17",
            "mon-fri 9-17",
            "sat to tue 9 to 5 pm",
        ] {
            assert!(
                holds(days, "today 12:00") && !holds(days, "today 8:00"),
                "{days}"
            );
        }
        assert!(!holds("wednesday to friday", "today 12:00"));
        assert!(holds("every day from 22:00 to 6:00", "today 3:00"));
        assert!(holds("mornings", "today 9:00") && !holds("mornings", "today 14:00"));
        assert!(holds("after midnight", "today 3:00") && !holds("after midnight", "today 14:00"));
        assert_eq!(Hours::read("night").unwrap().said(), "from 22:00 to 06:00");
        assert_eq!(
            Hours::read("weekend 9 to 11").unwrap().said(),
            "on Sat, Sun from 09:00 to 11:00"
        );
        assert!(Hours::read("whenever").is_err());
    }

    #[test]
    fn what_names_no_time_says_what_does() {
        for text in [
            "",
            "the kitchen",
            "25:00",
            "yesterday kitchen",
            "ago",
            "soon",
        ] {
            assert!(reads(text).contains("names no time"), "{text}");
        }
    }

    #[test]
    fn a_moment_is_written_by_how_far_back_it_lies() {
        let at = |text: &str| period(text, now()).unwrap().from_s;
        assert_eq!(said(at("since 9:05"), now()), "today 09:05");
        assert_eq!(said(at("yesterday since 9:05"), now()), "yesterday 09:05");
        assert_eq!(said(at("24 dec"), now()), "Thu 24 Dec 00:00");
        assert_eq!(said(at("2025-06-01"), now()), "1 Jun 2025 00:00");
    }
}
