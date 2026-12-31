//! Two versions compared on the cases both ran: better, worse, no real difference, or too few
//! trials to say. `nervros-cli compare` does it for the runs in two folders.
//!
//! Whether they differ on these cases is an exact permutation test: were the versions alike, a
//! case's trials could be dealt to either, so its passes fall on one side as cards do. How much
//! they differ on cases like these is an interval over families of cases, since ten wordings of
//! one request are not ten requests.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use anyhow::{Result, bail};

use super::{Arm, RESULTS_FILE, Results, Tally, Trial, in_order, real};

/// A difference in the pass rate smaller than this does not matter, unless a caller says else.
pub(crate) const MARGIN: f64 = 0.03;
/// The trials each side should have of a case that differs or wavers.
const SETTLE: usize = 5;
/// A verdict of better or worse is wrong at most this often when the versions are alike.
const ALPHA: f64 = 0.05;
/// The normal quantile of a 95 % interval.
const Z: f64 = 1.96;

/// How one version did on one case.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct Score {
    passed: u32,
    trials: u32,
}

impl Score {
    fn of<'a>(trials: impl Iterator<Item = &'a Trial>) -> Self {
        trials.fold(Self::default(), |s, t| Self {
            passed: s.passed + u32::from(t.passed),
            trials: s.trials + 1,
        })
    }

    fn rate(self) -> f64 {
        f64::from(self.passed) / f64::from(self.trials.max(1))
    }

    /// Some trials passed and some failed.
    fn wavers(self) -> bool {
        self.passed > 0 && self.passed < self.trials
    }
}

/// One case as both versions ran it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct Pair {
    suite: String,
    case: String,
    /// Cases of one family count as one in the interval.
    family: String,
    before: Score,
    after: Score,
}

impl Pair {
    fn change(&self) -> f64 {
        self.after.rate() - self.before.rate()
    }

    /// More trials could change what this case says: the versions differ on it, or one wavers.
    fn unsettled(&self) -> bool {
        self.before.wavers()
            || self.after.wavers()
            || (self.before.passed == 0) != (self.after.passed == 0)
    }
}

/// What a comparison says.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Verdict {
    Better,
    Worse,
    /// Any difference is smaller than the margin.
    Same,
    /// The trials cannot say.
    Inconclusive,
}

impl Verdict {
    fn words(self) -> &'static str {
        match self {
            Self::Better => "better",
            Self::Worse => "worse",
            Self::Same => "no real difference",
            Self::Inconclusive => "inconclusive",
        }
    }
}

/// The cases both sides ran, with how each did, in the order the first ran them.
pub(super) fn pairs(before: &[&Trial], after: &[&Trial]) -> Vec<Pair> {
    in_order(before.iter().map(|t| (&t.suite, &t.case)))
        .into_iter()
        .filter_map(|(suite, case)| {
            let of = |t: &&&Trial| t.suite == *suite && t.case == *case;
            // A case may be given its family between two runs; without one it is its own.
            let mut families = before.iter().chain(after).filter(of).map(|t| &t.family);
            let family = families.rfind(|family| *family != case);
            let score = |side: &[&Trial]| Score::of(side.iter().filter(of).copied());
            let (before, after) = (score(before), score(after));
            (after.trials > 0).then(|| Pair {
                suite: suite.clone(),
                case: case.clone(),
                family: family.unwrap_or(case).clone(),
                before,
                after,
            })
        })
        .collect()
}

/// The cases of a run's `trials` worth more of them: those its arms do not agree on, or that one
/// passes only sometimes; with a single arm, those that failed.
#[cfg(feature = "ros")]
pub(super) fn unsettled(trials: &[Trial]) -> Vec<String> {
    let of = |arm: &Arm| -> Vec<&Trial> { trials.iter().filter(|t| t.arm == *arm).collect() };
    let arms = in_order(trials.iter().map(|t| &t.arm));
    let mut cases: Vec<String> = arms
        .iter()
        .flat_map(|arm| pairs(&of(arms[0]), &of(arm)))
        .filter(|p| p.unsettled() || (arms.len() == 1 && p.before.passed == 0))
        .map(|p| p.case)
        .collect();
    cases.sort();
    cases.dedup();
    cases
}

/// Two versions over the cases both ran.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Comparison {
    pub(super) verdict: Verdict,
    cases: usize,
    /// Mean pass rate of each, every case counting the same.
    before: f64,
    after: f64,
    /// The 95 % interval of `after - before` over families like these.
    low: f64,
    high: f64,
    /// How likely a difference this large is between versions that are alike.
    p: f64,
}

impl Comparison {
    /// The verdict, and the numbers it rests on.
    pub fn words(&self) -> String {
        let points = |x: f64| format!("{:+.1}", x * 100.0);
        let p = if self.p < 0.01 {
            "p < 0.01".to_owned()
        } else {
            format!("p = {:.2}", self.p)
        };
        format!(
            "{} ({:.1} % against {:.1} % over {} cases: {} points, 95 % interval {} to {}, {p})",
            self.verdict.words(),
            self.after * 100.0,
            self.before * 100.0,
            self.cases,
            points(self.after - self.before),
            points(self.low),
            points(self.high),
        )
    }
}

/// Compares two versions over `pairs`; a difference under `margin` either way does not matter.
/// `None` without a case in common.
pub(super) fn compare(pairs: &[Pair], margin: f64) -> Option<Comparison> {
    if pairs.is_empty() {
        return None;
    }
    let n = real(pairs.len());
    let mean =
        |score: &dyn Fn(&Pair) -> Score| pairs.iter().map(|p| score(p).rate()).sum::<f64>() / n;
    let (before, after) = (mean(&|p| p.before), mean(&|p| p.after));
    let p = permutation_p(pairs);
    let (low, high) = interval(pairs, n);
    let verdict = if p < ALPHA {
        if after > before {
            Verdict::Better
        } else {
            Verdict::Worse
        }
    } else if low > -margin && high < margin {
        Verdict::Same
    } else {
        Verdict::Inconclusive
    };
    Some(Comparison {
        verdict,
        cases: pairs.len(),
        before,
        after,
        low,
        high,
        p,
    })
}

/// The 95 % Wilson interval of a pass rate over `cases`.
pub(super) fn interval_of_rate(rate: f64, cases: usize) -> (f64, f64) {
    let n = real(cases.max(1));
    let d = 1.0 + Z * Z / n;
    let centre = (rate + Z * Z / (2.0 * n)) / d;
    let half = Z * (rate * (1.0 - rate) / n + Z * Z / (4.0 * n * n)).sqrt() / d;
    ((centre - half).max(0.0), (centre + half).min(1.0))
}

/// The interval of the mean change with each family as one draw. Half a case each way is added,
/// as Agresti and Min do for matched pairs: no case that differs among 26 is not proof that none
/// would.
fn interval(pairs: &[Pair], n: f64) -> (f64, f64) {
    let mut families: BTreeMap<&str, f64> = BTreeMap::new();
    for p in pairs {
        *families.entry(&p.family).or_default() += p.change();
    }
    let total: f64 = families.values().sum();
    let squares: f64 = families.values().map(|c| c * c).sum::<f64>() + 1.0;
    let n = n + 2.0;
    let centre = total / n;
    let half = Z * (squares - total * total / n).max(0.0).sqrt() / n;
    (centre - half, centre + half)
}

/// The share of ways to deal each case's trials to the two versions that differ, summed over the
/// cases, at least as much as they did. Exact: the sum's distribution is built case by case on a
/// grid fine enough for every rate.
fn permutation_p(pairs: &[Pair]) -> f64 {
    // A case all of whose trials ended alike changes nothing however it is dealt.
    let open: Vec<&Pair> = pairs
        .iter()
        .filter(|p| {
            let (passed, trials) = (
                p.before.passed + p.after.passed,
                p.before.trials + p.after.trials,
            );
            passed > 0 && passed < trials && p.before.trials > 0 && p.after.trials > 0
        })
        .collect();
    let grid = open
        .iter()
        .flat_map(|p| [p.before.trials, p.after.trials])
        .fold(1, lcm);
    let step = |p: &Pair, after: u32| {
        let before = p.before.passed + p.after.passed - after;
        i64::from(after * (grid / p.after.trials)) - i64::from(before * (grid / p.before.trials))
    };
    let seen: i64 = open.iter().map(|p| step(p, p.after.passed)).sum();
    let mut sums = BTreeMap::from([(0_i64, 1.0_f64)]);
    for p in &open {
        let deals = deals(p);
        let mut next = BTreeMap::new();
        for (sum, weight) in &sums {
            for (after, chance) in &deals {
                *next.entry(sum + step(p, *after)).or_insert(0.0) += weight * chance;
            }
        }
        sums = next;
    }
    sums.iter()
        .filter(|(sum, _)| sum.abs() >= seen.abs())
        .map(|(_, weight)| weight)
        .sum::<f64>()
        .min(1.0)
}

/// How likely each number of the case's passes falls to the after version, its trials dealt
/// blindly: the hypergeometric distribution.
fn deals(p: &Pair) -> Vec<(u32, f64)> {
    let passed = p.before.passed + p.after.passed;
    let trials = p.before.trials + p.after.trials;
    let least = passed.saturating_sub(p.before.trials);
    let most = passed.min(p.after.trials);
    let all = choose(trials, p.after.trials);
    (least..=most)
        .map(|k| {
            let ways = choose(passed, k) * choose(trials - passed, p.after.trials - k);
            (k, ways / all)
        })
        .collect()
}

/// Ways to pick `k` of `n`.
fn choose(n: u32, k: u32) -> f64 {
    (0..k).fold(1.0, |c, i| c * f64::from(n - i) / f64::from(i + 1))
}

fn gcd(a: u32, b: u32) -> u32 {
    if b == 0 { a } else { gcd(b, a % b) }
}

fn lcm(a: u32, b: u32) -> u32 {
    a / gcd(a, b.max(1)) * b.max(1)
}

/// Compares the runs in `before` with those in `after`, each a run's folder or a folder of them,
/// several with commas, and prints how they differ; a difference under `margin_points` of the pass
/// rate does not matter.
///
/// # Errors
///
/// A run cannot be read, or the two share no version and case.
pub(crate) fn run(before: &str, after: &str, margin_points: f64) -> Result<()> {
    let text = text(&read(before)?, &read(after)?, margin_points / 100.0)?;
    print!("{}", crate::printable(&text, "\n"));
    Ok(())
}

/// Every trial of the runs in `folders`, comma separated.
fn read(folders: &str) -> Result<Vec<Trial>> {
    let mut trials = Vec::new();
    for folder in folders.split(',').map(Path::new) {
        let files = results_in(folder);
        if files.is_empty() {
            bail!("no {RESULTS_FILE} in {} or its folders", folder.display());
        }
        for file in files {
            trials.extend(Results::read(&file)?.trials);
        }
    }
    Ok(trials)
}

/// The results in `folder`, or in the folders inside it.
fn results_in(folder: &Path) -> Vec<PathBuf> {
    let own = folder.join(RESULTS_FILE);
    if own.is_file() {
        return vec![own];
    }
    let mut files: Vec<PathBuf> = std::fs::read_dir(folder)
        .into_iter()
        .flatten()
        .flatten()
        .map(|e| e.path().join(RESULTS_FILE))
        .filter(|f| f.is_file())
        .collect();
    files.sort();
    files
}

/// Each version of `before` against the same one of `after`, or against the only one there is.
fn text(before: &[Trial], after: &[Trial], margin: f64) -> Result<String> {
    let arms = |side: &[Trial]| -> Vec<Arm> {
        in_order(side.iter().map(|t| &t.arm))
            .into_iter()
            .cloned()
            .collect()
    };
    let (old, new) = (arms(before), arms(after));
    let mut matched: Vec<(&Arm, &Arm)> = old
        .iter()
        .filter_map(|a| new.contains(a).then_some((a, a)))
        .collect();
    if let (true, [a], [b]) = (matched.is_empty(), old.as_slice(), new.as_slice()) {
        matched.push((a, b));
    }
    let labels = |arms: &[Arm]| arms.iter().map(Arm::label).collect::<Vec<_>>().join("; ");
    if matched.is_empty() {
        bail!(
            "the runs share no version: before has {}, after has {}",
            labels(&old),
            labels(&new)
        );
    }
    let mut out = String::new();
    for (a, b) in matched {
        one(&mut out, (before, a), (after, b), margin)?;
    }
    Ok(out)
}

/// One version before and after: the verdict, what each took, the cases that differ, and what
/// would settle a comparison that says nothing.
fn one(
    out: &mut String,
    (before, a): (&[Trial], &Arm),
    (after, b): (&[Trial], &Arm),
    margin: f64,
) -> Result<()> {
    let of = |side: &'_ [Trial], arm: &Arm| -> Vec<Trial> {
        side.iter().filter(|t| t.arm == *arm).cloned().collect()
    };
    let (before, after) = (of(before, a), of(after, b));
    let pairs = pairs(
        &before.iter().collect::<Vec<_>>(),
        &after.iter().collect::<Vec<_>>(),
    );
    let Some(c) = compare(&pairs, margin) else {
        bail!("{} and {} ran no case in common", a.label(), b.label());
    };
    let title = if a == b {
        a.label()
    } else {
        format!("{} against {}", b.label(), a.label())
    };
    let _ = writeln!(out, "## {title}\n\nAfter is {}.\n", c.words());
    let shared = |side: &[Trial]| -> Tally {
        let both = |t: &&Trial| pairs.iter().any(|p| p.suite == t.suite && p.case == t.case);
        Tally::of(&side.iter().filter(both).collect::<Vec<_>>())
    };
    costs(out, &shared(&before), &shared(&after));
    let differ: Vec<&Pair> = pairs
        .iter()
        .filter(|p| p.change().abs() > f64::EPSILON)
        .collect();
    if !differ.is_empty() {
        out.push_str("\n| Case | Before | After | What failed |\n|---|---|---|---|\n");
        for p in differ {
            let side = if p.change() < 0.0 { &after } else { &before };
            let _ = writeln!(
                out,
                "| {} | {}/{} | {}/{} | {} |",
                p.case,
                p.before.passed,
                p.before.trials,
                p.after.passed,
                p.after.trials,
                problems(side, p)
            );
        }
    }
    if c.verdict == Verdict::Inconclusive {
        out.push_str(&what_would_settle(&pairs));
    }
    out.push('\n');
    Ok(())
}

/// What went wrong in a case's failed trials, each problem once.
fn problems(side: &[Trial], p: &Pair) -> String {
    let of_case = side
        .iter()
        .filter(|t| t.suite == p.suite && t.case == p.case);
    in_order(of_case.flat_map(|t| &t.problems))
        .into_iter()
        .map(|x| x.replace(['|', '\n'], " "))
        .collect::<Vec<_>>()
        .join("; ")
}

/// What a case took on each side.
fn costs(out: &mut String, before: &Tally, after: &Tally) {
    out.push_str("| Per case | Before | After |\n|---|---|---|\n");
    let mut row = |what: &str, value: &dyn Fn(&Tally) -> f64, digits: usize| {
        let (a, b) = (value(before), value(after));
        let _ = writeln!(out, "| {what} | {a:.digits$} | {b:.digits$} |");
    };
    row("trials", &|t| real(t.trials) / real(t.cases.max(1)), 1);
    row("seconds", &|t| t.seconds, 1);
    row("model calls", &|t| t.calls, 1);
    row("model seconds", &|t| t.model_s, 1);
    // A run by an older NervROS counted no tokens per model.
    if before.fresh + before.cached > 0.0 && after.fresh + after.cached > 0.0 {
        row("prompt tokens sent fresh", &|t| t.fresh, 0);
        row("prompt tokens read from the cache", &|t| t.cached, 0);
        row("prompt tokens written to the cache", &|t| t.written, 0);
        row("reply tokens", &|t| t.output, 0);
        row("US cents", &|t| t.usd * 100.0, 3);
    }
}

/// The cases both versions should run again, as `eval` takes them.
fn what_would_settle(pairs: &[Pair]) -> String {
    let more: Vec<&Pair> = pairs.iter().filter(|p| p.unsettled()).collect();
    if more.is_empty() {
        return "\nThe versions agree on every case, but these cases are too few to rule out a \
                difference: more cases would tell.\n"
            .to_owned();
    }
    let mut out = "\nTo settle it, run both versions on the cases that differ or waver, and \
                   compare again with the new runs added:\n\n"
        .to_owned();
    for suite in in_order(more.iter().map(|p| &p.suite)) {
        let cases: Vec<&str> = more
            .iter()
            .filter(|p| p.suite == *suite)
            .map(|p| p.case.as_str())
            .collect();
        let _ = writeln!(
            out,
            "- {suite}: `--only {} --repeat {SETTLE}`",
            cases.join(",")
        );
    }
    out
}

#[cfg(test)]
mod tests {
    use super::super::tests::trial;
    use super::*;

    fn pair(id: usize, before: (u32, u32), after: (u32, u32)) -> Pair {
        let score = |(passed, trials)| Score { passed, trials };
        Pair {
            suite: "s".into(),
            case: format!("c{id}"),
            family: format!("c{id}"),
            before: score(before),
            after: score(after),
        }
    }

    fn alike(n: usize) -> Vec<Pair> {
        (0..n).map(|i| pair(i, (1, 1), (1, 1))).collect()
    }

    #[test]
    fn single_trials_are_judged_as_mcnemars_exact_test_does() {
        let mut pairs = alike(100);
        pairs.extend((100..104).map(|i| pair(i, (1, 1), (0, 1))));
        let four = compare(&pairs, 0.03).unwrap();
        assert!((four.p - 0.125).abs() < 1e-12, "4 to 0: {}", four.p);
        assert_eq!(four.verdict, Verdict::Inconclusive);
        pairs.extend((104..106).map(|i| pair(i, (1, 1), (0, 1))));
        let six = compare(&pairs, 0.03).unwrap();
        assert!((six.p - 0.03125).abs() < 1e-12, "6 to 0: {}", six.p);
        assert_eq!(six.verdict, Verdict::Worse);
    }

    #[test]
    fn a_few_cases_that_surely_broke_are_worse_and_the_other_way_round_better() {
        let mut pairs = alike(165);
        pairs.extend((165..168).map(|i| pair(i, (5, 5), (0, 5))));
        assert_eq!(compare(&pairs, 0.03).unwrap().verdict, Verdict::Worse);
        for p in &mut pairs {
            std::mem::swap(&mut p.before, &mut p.after);
        }
        assert_eq!(compare(&pairs, 0.03).unwrap().verdict, Verdict::Better);
    }

    #[test]
    fn alike_versions_are_the_same_only_over_enough_cases() {
        let many = compare(&alike(168), 0.03).unwrap();
        assert_eq!((many.verdict, many.p), (Verdict::Same, 1.0));
        assert_eq!(
            compare(&alike(26), 0.03).unwrap().verdict,
            Verdict::Inconclusive
        );
        assert!(compare(&[], 0.03).is_none());
    }

    #[test]
    fn ten_wordings_of_one_request_widen_the_interval() {
        let mut pairs = alike(150);
        pairs.extend((150..160).map(|i| pair(i, (1, 1), (0, 1))));
        let apart = compare(&pairs, 0.03).unwrap();
        for p in &mut pairs[150..] {
            p.family = "one".into();
        }
        let together = compare(&pairs, 0.03).unwrap();
        assert!(together.low < apart.low, "{together:?} {apart:?}");
    }

    #[test]
    fn uneven_trials_share_a_grid_and_the_chances_add_up() {
        let p = pair(0, (2, 3), (1, 5));
        let total: f64 = deals(&p).iter().map(|(_, c)| c).sum();
        assert!((total - 1.0).abs() < 1e-12);
        assert!(p.unsettled());
        assert!(!pair(0, (3, 3), (5, 5)).unsettled());
        let c = compare(&[p], 0.03).unwrap();
        assert!(c.p > 0.05 && c.p <= 1.0, "{}", c.p);
    }

    /// xorshift64*, so the simulated trials are the same on every run.
    struct Dice(u64);

    impl Dice {
        fn passes(&mut self, rate: f64) -> u32 {
            self.0 ^= self.0 >> 12;
            self.0 ^= self.0 << 25;
            self.0 ^= self.0 >> 27;
            let roll = u32::try_from(self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 32).unwrap();
            u32::from(f64::from(roll) < rate * f64::from(u32::MAX))
        }

        fn score(&mut self, rate: f64, trials: u32) -> Score {
            Score {
                passed: (0..trials).map(|_| self.passes(rate)).sum(),
                trials,
            }
        }
    }

    /// How often each verdict comes out of 300 comparisons of versions with these true pass rates,
    /// one trial a case and then up to `settle` for the cases that differ.
    fn verdicts(rates: &[(f64, f64)], settle: u32) -> BTreeMap<&'static str, u32> {
        let mut dice = Dice(0x9E37_79B9_7F4A_7C15);
        let mut out = BTreeMap::new();
        for _ in 0..300 {
            let pairs: Vec<Pair> = rates
                .iter()
                .enumerate()
                .map(|(i, (before, after))| {
                    let mut p = pair(i, (0, 0), (0, 0));
                    (p.before, p.after) = (dice.score(*before, 1), dice.score(*after, 1));
                    if p.unsettled() {
                        for (side, rate) in [(&mut p.before, before), (&mut p.after, after)] {
                            let more = dice.score(*rate, settle - 1);
                            side.passed += more.passed;
                            side.trials += more.trials;
                        }
                    }
                    p
                })
                .collect();
            *out.entry(compare(&pairs, MARGIN).unwrap().verdict.words())
                .or_default() += 1;
        }
        out
    }

    #[test]
    fn repeating_only_what_differs_cries_wolf_no_more_often_than_it_says() {
        // 82 cases as our suites run: most sure, some that waver, two that always fail.
        let mut rates = vec![(1.0, 1.0); 66];
        rates.extend([(0.9, 0.9); 10]);
        rates.extend([(0.5, 0.5); 4]);
        rates.extend([(0.0, 0.0); 2]);
        let alike = verdicts(&rates, 5);
        let wrong = alike.get("better").unwrap_or(&0) + alike.get("worse").unwrap_or(&0);
        assert!(
            wrong <= 24,
            "of 300 comparisons of a version with itself: {alike:?}"
        );
        // Four sure cases that pass one time in five in the version after.
        for r in rates.iter_mut().take(4) {
            r.1 = 0.2;
        }
        let broken = verdicts(&rates, 5);
        assert!(broken["worse"] >= 240, "{broken:?}");
        assert!(!broken.contains_key("better"), "{broken:?}");
    }

    #[test]
    fn the_interval_of_a_rate_holds_it() {
        let (low, high) = interval_of_rate(0.8, 10);
        assert!(
            (low - 0.490).abs() < 0.005 && (high - 0.943).abs() < 0.005,
            "{low} {high}"
        );
        let (low, high) = interval_of_rate(0.0, 5);
        assert!(low.abs() < 1e-12 && high < 0.5, "{high}");
    }

    #[test]
    fn two_runs_are_told_apart_with_what_failed_and_what_to_run_again() {
        let run = |passed: bool| -> Vec<Trial> {
            ["a", "b", "c"]
                .iter()
                .map(|case| trial(case, "m", 1, passed || *case != "b"))
                .collect()
        };
        let said = text(&run(true), &run(false), MARGIN).unwrap();
        assert!(
            said.contains("## m\n\nAfter is inconclusive (66.7 % against 100.0 %"),
            "{said}"
        );
        assert!(said.contains("| b | 1/1 | 0/1 | timed out |"), "{said}");
        assert!(said.contains("- suite: `--only b --repeat 5`"), "{said}");
        assert!(
            !said.contains("US cents"),
            "neither run counted tokens: {said}"
        );

        // Other models on each side are compared when each has only one.
        let other: Vec<Trial> = run(true)
            .into_iter()
            .map(|mut t| {
                t.arm.model = Some("n".into());
                t
            })
            .collect();
        assert!(
            text(&run(true), &other, MARGIN)
                .unwrap()
                .starts_with("## n against m")
        );
        let both: Vec<Trial> = run(true)
            .into_iter()
            .map(|mut t| {
                t.arm.without = vec!["critic".into()];
                t
            })
            .chain(other)
            .collect();
        assert!(
            text(&run(true), &both, MARGIN)
                .unwrap_err()
                .to_string()
                .contains("no version")
        );
    }

    #[test]
    fn a_case_given_its_family_between_two_runs_is_one() {
        let mut later = trial("a", "m", 2, false);
        later.family = "walks".to_owned();
        let (first, other) = (trial("a", "m", 1, true), trial("a", "n", 1, true));
        let paired = pairs(&[&first, &later], &[&other]);
        assert_eq!(paired.len(), 1);
        assert_eq!(
            (paired[0].before.trials, paired[0].family.as_str()),
            (2, "walks")
        );
    }

    #[test]
    #[cfg(feature = "ros")]
    fn the_cases_worth_more_trials_are_those_the_arms_differ_on() {
        let mut trials: Vec<Trial> = ["a", "b", "c"].map(|c| trial(c, "m", 1, c != "c")).into();
        assert_eq!(unsettled(&trials), ["c"], "alone, a case that failed");
        trials.extend(["a", "b", "c"].map(|c| trial(c, "n", 1, c == "a")));
        assert_eq!(unsettled(&trials), ["b"], "both fail c: nothing to settle");
    }
}
