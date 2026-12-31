//! One topic as a layer: its messages read from their bytes and drawn as they come, no oftener
//! than its kind allows. Hidden, the layer reads nothing from the robot.

use std::cell::RefCell;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use futures::StreamExt as _;
use futures::stream::{BoxStream, SelectAll};
use nervros_core::profile::LayerConfig;
use nervros_ros::{RobotPort, Transform, lock};
use rerun::RecordingStream;
use serde_json::json;
use tokio::time::{Instant, MissedTickBehavior, interval, sleep_until};

use crate::blueprint::Layout;
use crate::cdr::{Reader, Types, Val};
use crate::draw::own::{Fields, Own};
use crate::draw::{Blank, Canvas, Draw, Kind, Look, kind};
use crate::spawner::{Layer, to_map};
use crate::tasks::moved;
use crate::{TOPIC_WAIT, put, put_static};

/// How long a layer that could not start waits before it tries again.
const AGAIN: Duration = Duration::from_secs(5);
/// How long a message whose frame is not placed waits before it is tried again.
const UNPLACED: Duration = Duration::from_millis(250);
/// Messages kept for a layer that needs each of them, while it draws.
const QUEUE: usize = 256;

/// What a layer's task is started with.
pub(super) struct Topic {
    pub(super) rec: RecordingStream,
    pub(super) robot: Arc<dyn RobotPort>,
    pub(super) types: Arc<Mutex<Types>>,
    pub(super) map: String,
    pub(super) config: LayerConfig,
    pub(super) look: Look,
    pub(super) layer: Layer,
    pub(super) layout: Arc<Layout>,
}

/// How a type without a drawing of its own is drawn: as often as any other, and kept.
static OWN: Kind = Kind::own();

/// Draws the topic while its layer is shown, until the bridge ends.
pub(super) async fn follow(topic: Topic) {
    let mut switched = topic.layer.layers.switched();
    loop {
        if !topic.layer.shown() {
            topic.layer.tell(None);
            if switched.changed().await.is_err() {
                return;
            }
            continue;
        }
        topic.layer.tell(Some(crate::NO_MESSAGE.to_owned()));
        let kind = kind(&topic.config.msg_type).unwrap_or(&OWN);
        let ended = run(&topic, kind).await;
        clear(&topic, kind.keeps);
        if let Err(why) = ended {
            tracing::info!(layer = topic.layer.name, %why, "a layer is not drawn");
            topic.layer.tell(Some(why));
            // Switched off and on again, it is tried at once.
            let _ = tokio::time::timeout(AGAIN, switched.changed()).await;
        }
    }
}

fn clear(topic: &Topic, keeps: bool) {
    let nothing = rerun::Clear::recursive();
    if keeps {
        put(&topic.rec, &topic.layer.path, &nothing);
    } else {
        put_static(&topic.rec, &topic.layer.path, &nothing);
    }
    topic.layout.picture(&topic.layer.name, None);
}

/// The bytes of the topic and of those beside it, each with its place in the list.
type Bytes = SelectAll<BoxStream<'static, (usize, Vec<u8>)>>;

/// The drawer with what it needs to read messages, handed to a worker thread and back.
struct Desk {
    drawer: Box<dyn Draw>,
    readers: Vec<Reader>,
    rec: RecordingStream,
    robot: Arc<dyn RobotPort>,
    map: String,
    path: String,
    keeps: bool,
    /// Where the layer was last placed, and by which frame.
    placed: Option<(String, Transform)>,
}

impl Desk {
    /// Draws the messages in order; returns those whose frame is not placed yet, and why the last
    /// could not be drawn.
    fn draw(&mut self, messages: Vec<(usize, Vec<u8>)>) -> (Vec<(usize, Vec<u8>)>, Option<Blank>) {
        let (mut unplaced, mut blank) = (Vec::new(), None);
        for (from, bytes) in messages {
            let read = self.readers[from].read(&bytes);
            let done = match read {
                Ok(msg) => self.on(|drawer, on| drawer.draw(on, msg)),
                Err(e) => Err(Blank::Nothing(format!("a message that does not read: {e}"))),
            };
            blank = done.err();
            if matches!(blank, Some(Blank::NoTransform(_))) {
                unplaced.push((from, bytes));
            }
        }
        (unplaced, blank)
    }

    /// Runs `work` with the drawer over the layer's canvas.
    fn on<T>(&mut self, work: impl FnOnce(&mut dyn Draw, &Canvas<'_>) -> T) -> T {
        let place = |frame: &str| to_map(self.robot.as_ref(), &self.map, frame);
        let on = Canvas {
            rec: &self.rec,
            path: &self.path,
            place: &place,
            keeps: self.keeps,
            placed: RefCell::new(None),
        };
        let out = work(self.drawer.as_mut(), &on);
        if let Some(placed) = on.placed.into_inner() {
            self.placed = Some(placed);
        }
        out
    }

    /// Time passed: the drawer's own work, and the layer moved with its frame.
    fn tick(&mut self, rides: bool) {
        self.on(|drawer, on| drawer.tick(on));
        if !rides {
            return;
        }
        if let Some((frame, at)) = &self.placed
            && let Some(now) = to_map(self.robot.as_ref(), &self.map, frame)
            && moved(at, &now)
        {
            let to = crate::draw::transform(&now);
            if self.keeps {
                put(&self.rec, &self.path, &to);
            } else {
                put_static(&self.rec, &self.path, &to);
            }
            self.placed = Some((frame.clone(), now));
        }
    }
}

/// Draws until the layer is hidden.
#[expect(
    clippy::too_many_lines,
    reason = "one layer from its first message to its last"
)]
async fn run(topic: &Topic, kind: &'static Kind) -> Result<(), String> {
    let config = &topic.config;
    let drawer: Box<dyn Draw> = if std::ptr::eq(kind, &raw const OWN) {
        let types = lock(&topic.types);
        let fields = Fields::of(types.registry(), config)?;
        Box::new(Own::new(topic.look.clone(), fields))
    } else {
        kind.drawer(topic.look.clone())
    };
    let mut sources = vec![(config.topic.clone(), config.msg_type.clone())];
    sources.extend(
        drawer
            .beside()
            .into_iter()
            .map(|(t, ty)| (t, ty.to_owned())),
    );
    let (mut readers, mut bytes) = (Vec::new(), Bytes::new());
    for (i, (name, ty)) in sources.iter().enumerate() {
        let reader = lock(&topic.types).reader(ty);
        let stream = match reader {
            Ok(reader) => {
                readers.push(reader);
                topic.robot.raw(name, ty).await.map_err(|e| e.to_string())
            }
            Err(e) => Err(e),
        };
        match stream {
            Ok(stream) => bytes.push(stream.map(move |b| (i, b)).boxed()),
            Err(e) if i == 0 => return Err(e),
            // What is only beside it may be missing: it keeps its place in the list.
            Err(_) if readers.len() == i => readers.push(readers[0].clone()),
            Err(_) => {}
        }
    }
    let asks = drawer.asks();
    let mut desk = Desk {
        drawer,
        readers,
        rec: topic.rec.clone(),
        robot: Arc::clone(&topic.robot),
        map: topic.map.clone(),
        path: topic.layer.path.clone(),
        keeps: kind.keeps,
        placed: None,
    };
    if let Some((service, ty)) = asks {
        let answer = topic.robot.call(&service, ty, json!({}), TOPIC_WAIT).await;
        if let Ok(answer) = answer {
            let first = Val::from(&answer);
            let blank = desk.on(|drawer, on| drawer.draw(on, first)).err();
            topic.layer.tell(blank.map(|b| b.to_string()));
        }
    }
    let mut switched = topic.layer.layers.switched();
    let mut waiting: VecDeque<(usize, Vec<u8>)> = VecDeque::new();
    let mut next = Instant::now();
    let mut pace = desk.drawer.pace();
    let mut tick = interval(pace);
    tick.set_missed_tick_behavior(MissedTickBehavior::Delay);
    let mut picture = None;
    loop {
        let due = tokio::select! {
            got = bytes.next() => {
                let Some((from, message)) = got else {
                    return Err("its subscription ended".to_owned());
                };
                if from == 0 {
                    topic.layer.came();
                }
                if !kind.every {
                    waiting.retain(|(f, _)| *f != from);
                } else if waiting.len() == QUEUE {
                    waiting.pop_front();
                }
                waiting.push_back((from, message));
                false
            }
            () = sleep_until(next), if !waiting.is_empty() => true,
            _ = tick.tick() => {
                desk = work(desk, move |d| d.tick(kind.rides)).await?.0;
                false
            }
            gone = switched.changed() => {
                if gone.is_err() || !topic.layer.shown() {
                    return Ok(());
                }
                false
            }
        };
        if !due && (waiting.is_empty() || Instant::now() < next) {
            continue;
        }
        let messages: Vec<_> = waiting.drain(..).collect();
        next = Instant::now() + kind.period;
        let (back, (unplaced, blank)) = work(desk, move |d| d.draw(messages)).await?;
        desk = back;
        topic.layer.tell(blank.map(|b| b.to_string()));
        if !unplaced.is_empty() && !kind.every {
            // Tried again, unless a newer one came: that is for the next turn to see.
            waiting.extend(unplaced);
            next = Instant::now() + UNPLACED;
        }
        if desk.drawer.picture() != picture {
            picture = desk.drawer.picture();
            topic.layout.picture(&topic.layer.name, picture.as_deref());
        }
        if desk.drawer.pace() != pace {
            pace = desk.drawer.pace();
            tick = interval(pace);
            tick.set_missed_tick_behavior(MissedTickBehavior::Delay);
        }
    }
}

/// Runs `job` on a worker thread: a cloud or a map takes milliseconds, which the runtime's own
/// threads are not for.
async fn work<T: Send + 'static>(
    mut desk: Desk,
    job: impl FnOnce(&mut Desk) -> T + Send + 'static,
) -> Result<(Desk, T), String> {
    tokio::task::spawn_blocking(move || {
        let out = job(&mut desk);
        (desk, out)
    })
    .await
    .map_err(|e| e.to_string())
}
