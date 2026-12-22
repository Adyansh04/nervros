//! A crash in contained work leaves the process running and one anywhere else ends it, each tried
//! in a process of its own.

use nervros_core::contain::{contained, end_on_panic};

/// Set in the processes the test starts: where they crash.
const CRASH: &str = "NERVROS_TEST_CRASH";

#[test]
fn only_a_crash_outside_contained_work_ends_the_process() {
    let runtime = tokio::runtime::Runtime::new().unwrap();
    match std::env::var(CRASH).as_deref() {
        Ok("inside") => {
            end_on_panic();
            let crashed = runtime.block_on(contained(async { panic!("inside") }));
            assert_eq!(crashed, Err::<(), _>("inside".to_owned()));
        }
        Ok(_) => {
            end_on_panic();
            // Tokio would keep a crash in a task to the task.
            let _ = runtime.block_on(async { tokio::spawn(async { panic!("outside") }).await });
        }
        Err(_) => {
            for (at, survives) in [("inside", true), ("outside", false)] {
                let ran = std::process::Command::new(std::env::current_exe().unwrap())
                    .env(CRASH, at)
                    .output()
                    .unwrap();
                assert_eq!(ran.status.success(), survives, "{at}: {ran:?}");
            }
        }
    }
}
