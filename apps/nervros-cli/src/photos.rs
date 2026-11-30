//! `nervros-cli review-photos`: photos of real objects through the review's checklist, one at a
//! time, scored against their labels (nervros-core's `review::photos`).

use std::path::{Path, PathBuf};

use anyhow::{Context as _, Result, bail};
use nervros_core::llm::{ImageInput, Llm};
use nervros_core::profile::Profile;
use nervros_core::review::photos::{self, Photo, PhotoAnswer};
use nervros_core::review::{ReviewConfig, ReviewFiles};

/// `nervros-cli review-photos`'s arguments.
#[derive(clap::Args)]
pub struct Args {
    /// The photo list: a JSON array of `id`, `file` (beside the list), `expected` and `defects`.
    list: PathBuf,
    /// Only this photo.
    #[arg(long)]
    only: Option<String>,
    /// At most this many photos.
    #[arg(long)]
    limit: Option<usize>,
    /// The most the calls may cost, US dollars; the run stops once they reach it. Required: every
    /// photo is a paid call.
    #[arg(long, default_value_t = 0.0)]
    max_usd: f64,
}

/// Asks each photo of the list, writes each answer and the score under
/// `<list folder>/review-photos/<seconds>/`, and prints them.
///
/// # Errors
///
/// No spending limit, a profile without `[review]`, an unreadable list or review file. A photo
/// that cannot be asked about is scored as failed.
pub async fn review_photos(profile_path: &Path, args: Args) -> Result<()> {
    if !args.max_usd.is_finite() || args.max_usd <= 0.0 {
        bail!("--max-usd is needed: every photo is a paid call; give the most the run may spend");
    }
    let profile = Profile::load(profile_path).context("loading the profile")?;
    let dir = profile_path.parent().unwrap_or(Path::new("."));
    let config: ReviewConfig = profile
        .review
        .clone()
        .context("the profile has no [review]")?
        .resolved(dir);
    let files = ReviewFiles::load(&config)?;
    let text = std::fs::read_to_string(&args.list)
        .with_context(|| format!("reading {}", args.list.display()))?;
    let list: Vec<Photo> = serde_json::from_str(&text).context("parsing the photo list")?;
    let folder = args.list.parent().unwrap_or(Path::new("."));
    let stamp = nervros_core::unix_secs(std::time::SystemTime::now());
    let out = folder.join("review-photos").join(stamp.to_string());
    std::fs::create_dir_all(&out).with_context(|| format!("creating {}", out.display()))?;
    let llm = Llm::new(super::router(profile_path)?);
    let mut answers = Vec::new();
    let mut spent = 0.0;
    let chosen = list
        .iter()
        .filter(|p| args.only.as_ref().is_none_or(|id| &p.id == id))
        .take(args.limit.unwrap_or(usize::MAX));
    // Checked before any call is paid for; such a photo is scored as failed and the run goes on.
    let unaskable = photos::unaskable(&list, folder);
    for photo in chosen {
        if spent >= args.max_usd {
            println!("stopped at {spent:.3} USD, the limit");
            break;
        }
        let input = if let Some(why) = unaskable.get(&photo.id) {
            Err(why.clone())
        } else {
            let path = folder.join(&photo.file);
            image::open(&path)
                .map_err(|e| format!("{}: {e}", path.display()))
                .and_then(|image| ImageInput::jpeg(&image.to_rgb8()))
        };
        let input = match input {
            Ok(input) => input,
            Err(why) => {
                println!("{} not asked: {}", photo.id, crate::printable(&why, " "));
                answers.push(PhotoAnswer::failure(&photo.id, why));
                continue;
            }
        };
        let answer = photos::ask_photo(&llm, &files, &config.noun, photo, input).await;
        spent += answer.usd;
        let log = out.join(format!("{}.json", photo.id));
        std::fs::write(&log, serde_json::to_string_pretty(&answer)?)
            .with_context(|| format!("writing {}", log.display()))?;
        println!(
            "{} {:<18} said {:?}{}",
            photo.id,
            photo.expected,
            answer.defects,
            answer
                .failed
                .as_deref()
                .map_or_else(String::new, |why| format!(
                    " (failed: {})",
                    crate::printable(why, " ")
                ))
        );
        answers.push(answer);
    }
    let score = photos::score(&list, &answers);
    std::fs::write(
        out.join("score.json"),
        serde_json::to_string_pretty(&score)?,
    )?;
    println!(
        "{} answered, {} failed; defective {}: found {}, seen sound {}; sound {}: false alarms {}; \
         {:.3} USD; {}",
        score.answered,
        score.failed,
        score.defective,
        score.found,
        score.false_ok,
        score.sound,
        score.false_alarms,
        score.usd,
        out.display()
    );
    Ok(())
}
