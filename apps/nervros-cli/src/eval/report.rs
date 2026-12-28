//! A run's `report.md`: what each arm passed and used, which arms differ, and what went wrong
//! case by case.

use std::collections::BTreeSet;
use std::fmt::Write as _;

use super::compare::{MARGIN, Pair, interval_of_rate, pairs};
use super::{Arm, Provenance, Results, Tally, Trial, in_order, real};

/// The unbiased estimate of the chance that `k` trials all pass, from `c` passes in `n`:
/// `C(c, k) / C(n, k)`; none with fewer than `k` trials, which cannot say it.
fn pass_hat(c: usize, n: usize, k: usize) -> Option<f64> {
    (n >= k).then(|| {
        (0..k)
            .map(|i| real(c.saturating_sub(i)) / real(n - i))
            .product()
    })
}

/// The report of a run, as Markdown.
pub(super) fn text(results: &Results) -> String {
    let (provenance, trials) = (&results.provenance, &results.trials);
    let arms = results.arms();
    let cases = in_order(trials.iter().map(|t| t.case.as_str()));
    let mut out = heading(provenance);
    let name = |arm: &Arm| name(arm, provenance);
    let of = |arm: &Arm| -> Vec<&Trial> { trials.iter().filter(|t| t.arm == *arm).collect() };

    let k = provenance.repeat;
    let (k_head, k_rule) = if k > 1 {
        (format!(" pass^{k} |"), "---|")
    } else {
        (String::new(), "")
    };
    let _ = write!(
        out,
        "\n## Summary\n\n| Version | Trials | pass^1 (95 % CI) |{k_head} Calls | Model s | Fresh | Cached | Written | Reply | US cents |\n|---|---|---|{k_rule}---|---|---|---|---|---|---|\n"
    );
    for arm in &arms {
        summary_row(&mut out, &name(arm), &of(arm), &cases, k);
    }
    out.push_str(
        "\nEach case counts once, however often it ran. Calls and model seconds are the \
         conversation's; prompt tokens sent fresh, read from the cache and written to it, reply \
         tokens and cost are every model's the agent called. All are means per case.\n",
    );
    for (i, arm) in arms.iter().enumerate().skip(1) {
        let against = arms[..i]
            .iter()
            .find(|a| a.without.is_empty() && a.model == arm.model)
            .unwrap_or(&arms[0]);
        let pairs = pairs(&of(against), &of(arm));
        if i == 1 {
            out.push_str("\n## Which is better\n\n");
        }
        let _ = writeln!(out, "- {}", said(&name(arm), &name(against), &pairs));
    }

    out.push_str("\n## Cases\n\n| Case |");
    for arm in &arms {
        let _ = write!(out, " {} |", name(arm));
    }
    out.push_str(" s | Problems and notes |\n|---|");
    out.push_str(&"---|".repeat(arms.len() + 2));
    out.push('\n');
    for id in &cases {
        case_row(&mut out, id, &arms, trials);
    }
    out.push_str("\n## Last replies\n");
    for id in &cases {
        for arm in &arms {
            let mut runs = trials.iter().rev();
            if let Some(t) = runs.find(|t| t.case == *id && t.arm == **arm) {
                let reply = t.seen.replies.last().map_or("(none)", String::as_str);
                let reply = reply.replace('\n', " ");
                let _ = writeln!(out, "\n**{id}** ({}): {reply}", name(arm));
            }
        }
    }
    out
}

/// An arm's name in this run: the profile's chain reads as its models.
fn name(arm: &Arm, provenance: &Provenance) -> String {
    if arm.model.is_some() {
        return arm.label();
    }
    let chain: Vec<&str> = provenance
        .models
        .iter()
        .filter_map(|m| m["id"].as_str())
        .collect();
    let chain = Arm {
        model: Some(chain.join(" > ")),
        without: arm.without.clone(),
    };
    chain.label()
}

/// One line on how `arm` compares with `against` over the cases both ran.
fn said(arm: &str, against: &str, pairs: &[Pair]) -> String {
    super::compare::compare(pairs, MARGIN).map_or_else(
        || format!("`{arm}` against `{against}`: no case in common"),
        |c| format!("`{arm}` against `{against}`: {}", c.words()),
    )
}

/// The title, where the run came from, and the models it ran on.
fn heading(provenance: &Provenance) -> String {
    let mut out = format!("# Eval: {}\n\n", provenance.suite);
    let settled = provenance.settle.map_or_else(String::new, |n| {
        format!(", {n} for the cases that differ or waver")
    });
    let _ = writeln!(
        out,
        "Started {}, NervROS {}, profile {}, suite sha256 {}, {} trial(s) per case and version{settled}.\n",
        provenance.started,
        provenance.nervros,
        provenance.profile,
        provenance.suite_sha256,
        provenance.repeat
    );
    if !provenance.robot.is_empty() {
        let files: Vec<String> = provenance
            .robot
            .iter()
            .map(|p| p.display().to_string())
            .collect();
        let _ = writeln!(
            out,
            "On the scripted robot of {}, not the live graph: nothing moved.\n",
            files.join(" + ")
        );
    }
    for m in &provenance.models {
        let _ = writeln!(out, "- `{m}`");
    }
    out
}

/// One arm's line of the summary: its pass rate with an interval, pass^k over the cases, and what
/// a case took.
fn summary_row(out: &mut String, name: &str, mine: &[&Trial], cases: &[&str], k: usize) {
    let t = Tally::of(mine);
    let (low, high) = interval_of_rate(t.rate, t.cases);
    let per_case: Vec<f64> = cases
        .iter()
        .filter_map(|id| {
            let runs = mine.iter().filter(|t| t.case == *id);
            let passed = runs.clone().filter(|t| t.passed).count();
            pass_hat(passed, runs.count(), k)
        })
        .collect();
    // pass^1 is the column before it already.
    let pass_k = if k > 1 {
        let mean = per_case.iter().sum::<f64>() / real(per_case.len().max(1));
        format!(" {mean:.2} |")
    } else {
        String::new()
    };
    let _ = writeln!(
        out,
        "| {name} | {} | {:.2} ({low:.2}-{high:.2}) |{pass_k} {:.1} | {:.1} | {:.0} | {:.0} | {:.0} | {:.0} | {:.3} |",
        t.trials,
        t.rate,
        t.calls,
        t.model_s,
        t.fresh,
        t.cached,
        t.written,
        t.output,
        t.usd * 100.0,
    );
}

/// One case's line: passes per arm, mean seconds, and what went wrong or looked off.
fn case_row(out: &mut String, id: &str, arms: &[&Arm], trials: &[Trial]) {
    let runs: Vec<&Trial> = trials.iter().filter(|t| t.case == id).collect();
    let _ = write!(out, "| {id} |");
    for arm in arms {
        let mine: Vec<&&Trial> = runs.iter().filter(|t| t.arm == **arm).collect();
        let c = mine.iter().filter(|t| t.passed).count();
        let _ = write!(out, " {c}/{} |", mine.len());
    }
    let seconds = runs.iter().map(|t| t.seen.seconds).sum::<f64>() / real(runs.len().max(1));
    let said: BTreeSet<String> = runs
        .iter()
        .flat_map(|t| {
            let who = if arms.len() > 1 {
                format!("{}: ", t.arm.label())
            } else {
                String::new()
            };
            t.problems
                .iter()
                .chain(&t.notes)
                .map(move |p| format!("{who}{p}"))
        })
        .collect();
    let said: Vec<String> = said.into_iter().collect();
    let _ = writeln!(
        out,
        " {seconds:.0} | {} |",
        said.join("; ").replace('|', "/")
    );
}

#[cfg(test)]
mod tests {
    use super::super::tests::trial;
    use super::*;
    use nervros_core::providers::budget::{Tokens, Usage};
    use serde_json::json;

    #[test]
    fn pass_hat_k_is_unbiased() {
        let hat = |c, n, k| pass_hat(c, n, k).unwrap();
        assert!((hat(3, 3, 3) - 1.0).abs() < 1e-12);
        assert!((hat(2, 4, 2) - 1.0 / 6.0).abs() < 1e-12, "C(2,2)/C(4,2)");
        assert!(hat(1, 3, 2).abs() < 1e-12);
        assert!((hat(2, 4, 1) - 0.5).abs() < 1e-12);
        assert_eq!(pass_hat(2, 2, 3), None, "two trials cannot say pass^3");
    }

    #[test]
    fn the_report_shows_each_version_side_by_side() {
        let provenance = Provenance {
            suite: "apartment.toml".into(),
            repeat: 2,
            models: vec![json!({"id": "qwen"})],
            ..Provenance::default()
        };
        let mut trials = vec![
            trial("walk", "qwen", 1, true),
            trial("walk", "gemma", 1, false),
            trial("walk", "qwen", 2, true),
            trial("walk", "gemma", 2, true),
        ];
        for t in &mut trials {
            // An advisor's tokens count beside the conversation's.
            for (model, input) in [("qwen", 1000), ("advisor", 500)] {
                let usage = Usage {
                    calls: 1,
                    tokens: Tokens {
                        input,
                        cached: 400,
                        cache_write: 100,
                        output: 20,
                    },
                    usd: 0.0125,
                };
                t.seen.usage.insert(model.into(), usage);
            }
        }
        let results = Results { provenance, trials };
        let text = text(&results);
        assert!(
            text.contains(
                "| qwen | 2 | 1.00 (0.21-1.00) | 1.00 | 2.0 | 0.0 | 500 | 800 | 200 | 40 | 2.500 |"
            ),
            "{text}"
        );
        assert!(text.contains("| gemma | 2 | 0.50 ("), "{text}");
        assert!(text.contains("| walk | 2/2 | 1/2 |"), "{text}");
        assert!(text.contains("gemma: timed out"), "{text}");
        assert!(
            text.contains("- `gemma` against `qwen`: inconclusive"),
            "{text}"
        );
    }
}
