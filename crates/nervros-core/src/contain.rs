//! A crash inside a tool call fails that call, and a crash anywhere else ends the process at once.
//!
//! The loop that serves Stop, a task that watches a motion and the window must not go on half
//! alive: ended with the process, their heartbeat stops too, and the robot's executor stops what
//! runs. A tool call the model made has nobody relying on it, and the operator keeps the view and
//! the stop button.

use std::cell::Cell;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::task::Poll;

thread_local! {
    /// This thread runs contained work now.
    static CONTAINED: Cell<bool> = const { Cell::new(false) };
}

/// Ends the process on every panic but one in [`contained`] or [`blocking`] work; for an app to
/// call once as it starts, after any panic hook of its libraries.
pub fn end_on_panic() {
    let report = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        report(info);
        if !CONTAINED.get() {
            std::process::abort();
        }
    }));
}

/// Marks the thread for as long as it is held.
struct Marked(bool);

impl Marked {
    fn new() -> Self {
        Self(CONTAINED.replace(true))
    }
}

impl Drop for Marked {
    fn drop(&mut self) {
        CONTAINED.set(self.0);
    }
}

fn caught<T>(work: impl FnOnce() -> T) -> Result<T, String> {
    let _marked = Marked::new();
    catch_unwind(AssertUnwindSafe(work)).map_err(|payload| {
        let said = payload.downcast_ref::<&str>().map(ToString::to_string);
        said.or_else(|| payload.downcast_ref::<String>().cloned())
            .unwrap_or_else(|| "a crash without a reason".to_owned())
    })
}

/// What `work` gives, or what it panicked with.
///
/// # Errors
///
/// The panic's message. What `work` was changing may be half done.
pub async fn contained<T>(work: impl Future<Output = T>) -> Result<T, String> {
    let mut work = std::pin::pin!(work);
    std::future::poll_fn(move |cx| match caught(|| work.as_mut().poll(cx)) {
        Ok(Poll::Ready(out)) => Poll::Ready(Ok(out)),
        Ok(Poll::Pending) => Poll::Pending,
        Err(why) => Poll::Ready(Err(why)),
    })
    .await
}

/// `work` on a thread of its own, for the part of a tool that keeps one busy: a panic in it is the
/// tool's, as in [`contained`].
///
/// # Errors
///
/// The panic's message, or why the thread did not run.
pub async fn blocking<T: Send + 'static>(
    work: impl FnOnce() -> T + Send + 'static,
) -> Result<T, String> {
    tokio::task::spawn_blocking(move || caught(work))
        .await
        .map_err(|e| e.to_string())?
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn a_panic_is_given_back_and_the_thread_is_marked_only_meanwhile() {
        let inside = contained(async {
            let before = CONTAINED.get();
            tokio::task::yield_now().await;
            before && CONTAINED.get()
        });
        assert_eq!(inside.await, Ok(true));
        assert!(!CONTAINED.get());
        let crash = contained(async {
            tokio::task::yield_now().await;
            panic!("no map {}", 3);
        });
        let crashed: Result<(), String> = crash.await;
        assert_eq!(crashed, Err("no map 3".to_owned()));
        assert!(!CONTAINED.get());
        let crashed = blocking(|| panic!("no frame")).await;
        assert_eq!(crashed, Err::<(), _>("no frame".to_owned()));
        assert_eq!(blocking(|| CONTAINED.get()).await, Ok(true));
    }
}
