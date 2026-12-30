//! What the world model remembers of its objects, asked through its services: what happened to
//! them, the pictures it kept, what changed since a time, and where a person said a thing is.

use std::sync::Arc;
use std::time::Duration;

use async_trait::async_trait;
use nervros_ros::RobotPort;
use serde_json::{Value, json};

use super::clock::Period;
use crate::boundary::Grid;
use crate::mission::check::Observed;
use crate::profile::{TopicRef, WorldConfig};
use crate::stamp_s;

/// How long its topics may take to say how things stand.
const STATE_WAIT: Duration = Duration::from_secs(2);
/// How long a question about what it holds in memory may take.
const ANSWER_WAIT: Duration = Duration::from_secs(5);
/// Pictures are chosen and read from disk, and forgetting goes over them all.
const PICTURES_WAIT: Duration = Duration::from_secs(20);
/// A search has a model look at one picture after another.
pub(super) const SEARCH_WAIT: Duration = Duration::from_mins(2);

/// A picture the world model kept.
#[derive(Debug, Clone)]
pub(crate) struct View {
    /// The camera it is from.
    pub(crate) camera: String,
    /// When it was taken, Unix seconds.
    pub(crate) at_s: f64,
    pub(crate) jpeg: Vec<u8>,
    /// Where the thing asked about shows in it: `(x, y, width, height)`, pixels.
    pub(crate) roi: Option<(u32, u32, u32, u32)>,
}

/// What the operator says of one change it reported.
#[derive(Clone, Copy)]
pub(crate) struct Verdict<'a> {
    /// The changed object's id.
    pub(crate) object: &'a str,
    /// The kind of change, as reported.
    pub(crate) kind: &'a str,
    pub(crate) right: bool,
    /// The object that a new thing really is.
    pub(crate) same_as: Option<&'a str>,
}

/// The world model's memory, as far as the profile names its services.
#[derive(Clone)]
pub struct WorldMemory {
    /// None without a robot to ask, as when its files are read by themselves.
    robot: Option<Arc<dyn RobotPort>>,
    config: Option<WorldConfig>,
}

impl std::fmt::Debug for WorldMemory {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("WorldMemory")
            .field("config", &self.config)
            .finish_non_exhaustive()
    }
}

impl WorldMemory {
    /// The memory of the world model the profile's `[world]` names; one that remembers nothing
    /// for a robot without.
    #[must_use]
    pub fn new(robot: Option<Arc<dyn RobotPort>>, config: Option<WorldConfig>) -> Self {
        Self { robot, config }
    }

    /// The pictures it keeps of its things, when it does.
    pub(crate) fn pictures(&self) -> Option<Arc<dyn crate::asks::Pictures>> {
        self.has(|w| w.view.as_ref())
            .then(|| Arc::new(self.clone()) as Arc<_>)
    }

    /// The same memory, its pictures out of reach.
    #[must_use]
    pub fn without_pictures(mut self) -> Self {
        if let Some(config) = &mut self.config {
            config.view = None;
            config.search_views = None;
        }
        self
    }

    /// The service the profile names, or that it names none for what `does` says.
    fn service(
        &self,
        named: impl Fn(&WorldConfig) -> Option<&String>,
        does: &str,
    ) -> Result<&str, String> {
        self.config
            .as_ref()
            .and_then(named)
            .map(String::as_str)
            .ok_or_else(|| format!("the world model {does}"))
    }

    async fn ask(
        &self,
        (service, kind): (&str, &str),
        request: Value,
        wait: Duration,
    ) -> Result<Value, String> {
        let robot = self.robot.as_ref().ok_or("the robot is not there to ask")?;
        robot
            .call(service, kind, request, wait)
            .await
            .map_err(|e| e.to_string())
    }

    /// Unix seconds as the robot's clock stamps them.
    fn stamp(&self, at_s: f64) -> Value {
        // `builtin_interfaces/Time` takes whole seconds as an int32, not a float.
        let on_robot = at_s + self.clock_ahead();
        let sec = i32::try_from(crate::vision::millis(on_robot) / 1000).unwrap_or(0);
        json!({"sec": sec, "nanosec": 0})
    }

    /// `at_s`, Unix seconds, on the robot's clock.
    pub(crate) fn robot_s(&self, at_s: f64) -> f64 {
        at_s + self.clock_ahead()
    }

    /// The stamps of a period, zero for an end that is open; none for one that was over before the
    /// robot's clock began, as yesterday is to a simulator started today.
    fn stamps(&self, period: Period) -> Option<(Value, Value)> {
        let open = period.to_s >= Period::ALWAYS.to_s;
        if !open && self.robot_s(period.to_s) < 1.0 {
            return None;
        }
        let from = if self.robot_s(period.from_s) < 1.0 || period.from_s <= 0.0 {
            json!({})
        } else {
            self.stamp(period.from_s)
        };
        Some((
            from,
            if open {
                json!({})
            } else {
                self.stamp(period.to_s)
            },
        ))
    }

    /// A stamp of the robot's clock as Unix seconds.
    pub(crate) fn unix_s(&self, stamp: &Value) -> f64 {
        stamp_s(stamp) - self.clock_ahead()
    }

    /// How far the robot's clock is ahead of this computer's, s: a simulator's is years behind.
    fn clock_ahead(&self) -> f64 {
        self.robot
            .as_ref()
            .map_or(0.0, |robot| robot.ros_now_s() - crate::now_s())
    }

    async fn latest(&self, topic: Option<&TopicRef>) -> Option<Arc<Value>> {
        let (robot, topic) = (self.robot.as_ref()?, topic?);
        robot
            .latest_shared(&topic.topic, &topic.msg_type, STATE_WAIT)
            .await
            .ok()
    }

    /// How its rooms and objects stand now.
    pub(crate) async fn now(&self) -> Observed {
        let world = self.config.as_ref();
        let (rooms, objects) = tokio::join!(
            self.latest(world.and_then(|w| w.rooms.as_ref())),
            self.latest(world.and_then(|w| w.objects.as_ref()))
        );
        let owned = |message: Option<Arc<Value>>| message.map_or(Value::Null, Arc::unwrap_or_clone);
        Observed {
            now_s: crate::now_s() + self.clock_ahead(),
            rooms: owned(rooms),
            objects: owned(objects),
            ..Observed::default()
        }
    }

    /// The map, to say what can be seen from where; none without one.
    pub(crate) async fn map(&self) -> Option<Grid> {
        let map = self.latest(self.config.as_ref()?.map.as_ref()).await?;
        Grid::read(&map).ok()
    }

    /// What happened to the objects `query` names (all of them for an empty one) since `since_s`
    /// on the robot's clock, zero for all that is kept: its newest `most` `ObjectEvent`s, oldest
    /// first.
    ///
    /// # Errors
    ///
    /// The profile names no history service, or it did not answer.
    pub(crate) async fn events(
        &self,
        query: &str,
        since_s: f64,
        most: u32,
    ) -> Result<Vec<Value>, String> {
        let service = self.service(|w| w.history.as_ref(), "keeps no history")?;
        let sec = i32::try_from(crate::vision::millis(since_s) / 1000).unwrap_or(i32::MAX);
        let request = json!({
            "query": query,
            "since": {"sec": sec, "nanosec": 0},
            "max_events": most
        });
        let service = (service, WorldConfig::HISTORY_TYPE);
        let reply = self.ask(service, request, ANSWER_WAIT).await?;
        Ok(reply["events"].as_array().cloned().unwrap_or_default())
    }

    /// The newest of the events [`Self::events`] gives, or none when the world model does not say:
    /// for what reads them beside evidence of its own.
    pub(crate) async fn events_of(&self, query: &str, since_s: f64) -> Vec<Value> {
        const NEWEST: u32 = 30;
        self.events(query, since_s, NEWEST)
            .await
            .unwrap_or_else(|e| {
                tracing::info!(error = %e, "no object history");
                Vec::new()
            })
    }

    /// The best picture it kept of an object from a period.
    ///
    /// # Errors
    ///
    /// The profile names no such service, it did not answer, or it kept none.
    pub(crate) async fn view_of(&self, object: &str, period: Period) -> Result<View, String> {
        let (since, until) = self
            .stamps(period)
            .ok_or("that was before the robot's clock began")?;
        self.view(json!({"object_id": object, "since": since, "until": until}))
            .await
    }

    /// One of its pictures by id.
    ///
    /// # Errors
    ///
    /// As [`Self::view_of`].
    pub(crate) async fn view_named(&self, id: &str) -> Result<View, String> {
        self.view(json!({ "view_id": id })).await
    }

    async fn view(&self, request: Value) -> Result<View, String> {
        let service = self.service(|w| w.view.as_ref(), "keeps no pictures")?;
        let service = (service, WorldConfig::VIEW_TYPE);
        let reply = checked(self.ask(service, request, PICTURES_WAIT).await?)?;
        let jpeg: Vec<u8> = reply["image"]["data"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|b| b.as_u64().and_then(|b| u8::try_from(b).ok()))
            .collect();
        let view = &reply["view"];
        Ok(View {
            camera: crate::text(view, "camera").to_owned(),
            at_s: self.unix_s(&view["stamp"]),
            jpeg,
            roi: roi(&reply["roi"]),
        })
    }

    /// Looks through its pictures from a period, of one room or all, for something by its words;
    /// where it was in them is kept as a place to look at. The reply is a `SearchViews` one.
    ///
    /// # Errors
    ///
    /// The profile names no such service, it did not answer, or could not search.
    pub(crate) async fn search_views(
        &self,
        query: &str,
        room: &str,
        period: Period,
    ) -> Result<Value, String> {
        let service = self.service(|w| w.search_views.as_ref(), "searches no pictures")?;
        let (since, until) = self
            .stamps(period)
            .ok_or("that was before the robot's clock began, so it has no pictures of it")?;
        let request = json!({"query": query, "room": room, "since": since, "until": until,
                             "max_views": 0, "keep": true});
        let service = (service, WorldConfig::SEARCH_TYPE);
        checked(self.ask(service, request, SEARCH_WAIT).await?)
    }

    /// Tells it where a person says something is; what it made of that.
    ///
    /// # Errors
    ///
    /// The profile names no such service, it did not answer, or it did not take it.
    pub(crate) async fn tell_place(&self, told: Value) -> Result<Value, String> {
        let service = self.service(|w| w.tell_place.as_ref(), "is told no places")?;
        checked(
            self.ask((service, WorldConfig::TELL_TYPE), told, ANSWER_WAIT)
                .await?,
        )
    }

    /// What is different since `since_s`, or since the robot was last there with none, in one room
    /// or all: a `ChangeReport` reply.
    ///
    /// # Errors
    ///
    /// The profile names no such service, it did not answer, or could not say.
    pub(crate) async fn changes(
        &self,
        since_s: Option<f64>,
        room: &str,
        pictures: bool,
    ) -> Result<Value, String> {
        let service = self.service(|w| w.change_report.as_ref(), "reports no changes")?;
        let since = since_s.map_or_else(|| json!({}), |s| self.stamp(s));
        let request = json!({"since": since, "room": room, "pictures": pictures});
        let service = (service, WorldConfig::CHANGES_TYPE);
        checked(self.ask(service, request, PICTURES_WAIT).await?)
    }

    /// Tells it what the operator says of a change it reported; what it made of that.
    ///
    /// # Errors
    ///
    /// As [`Self::tell_place`].
    pub(crate) async fn judge(&self, verdict: Verdict<'_>) -> Result<Value, String> {
        let service = self.service(|w| w.judge_change.as_ref(), "takes no verdicts")?;
        let request = json!({"object_id": verdict.object, "kind": verdict.kind,
                             "right": verdict.right,
                             "same_as": verdict.same_as.unwrap_or_default(),
                             "said_by": "operator"});
        checked(
            self.ask((service, WorldConfig::JUDGE_TYPE), request, ANSWER_WAIT)
                .await?,
        )
    }

    /// Whether the profile names a service of its memory.
    pub(super) fn has(&self, named: fn(&WorldConfig) -> Option<&String>) -> bool {
        self.config.as_ref().and_then(named).is_some()
    }

    /// Deletes its pictures of a period, or of one room in it.
    ///
    /// # Errors
    ///
    /// The profile names no such service, it did not answer, or it refused.
    pub(crate) async fn forget(&self, period: Period, room: &str) -> Result<u64, String> {
        let service = self.service(|w| w.forget_views.as_ref(), "forgets no pictures")?;
        let everything = period == Period::ALWAYS && room.is_empty();
        let Some((since, until)) = self.stamps(period) else {
            return Ok(0);
        };
        let request = json!({"room": room, "since": since, "until": until,
                             "everything": everything});
        let service = (service, WorldConfig::FORGET_TYPE);
        let reply = checked(self.ask(service, request, PICTURES_WAIT).await?)?;
        let count = |key: &str| reply[key].as_u64().unwrap_or(0);
        Ok(count("views") + count("crops"))
    }
}

#[async_trait]
impl crate::asks::Pictures for WorldMemory {
    async fn picture(&self, id: &str) -> Option<Vec<u8>> {
        let view = self.view_of(id, Period::ALWAYS).await.ok()?;
        crate::contain::blocking(move || cut_to_it(view))
            .await
            .ok()?
    }
}

/// A view's picture, cut to the thing asked about with a little of what is round it.
fn cut_to_it(view: View) -> Option<Vec<u8>> {
    let Some((x, y, width, height)) = view.roi else {
        return Some(view.jpeg);
    };
    let whole = image::load_from_memory(&view.jpeg).ok()?.to_rgb8();
    let (beside, above) = (width / 5, height / 5);
    let cut = image::imageops::crop_imm(
        &whole,
        x.saturating_sub(beside),
        y.saturating_sub(above),
        width + 2 * beside,
        height + 2 * above,
    );
    crate::tools::vision::jpeg(&cut.to_image()).ok()
}

/// A reply that says it did what was asked, or why not.
fn checked(reply: Value) -> Result<Value, String> {
    if reply["success"].as_bool() == Some(true) {
        return Ok(reply);
    }
    Err(match crate::text(&reply, "message") {
        "" => "the world model could not".to_owned(),
        why => why.to_owned(),
    })
}

/// A `sensor_msgs/RegionOfInterest` as `(x, y, width, height)`; none for an empty one.
pub(super) fn roi(roi: &Value) -> Option<(u32, u32, u32, u32)> {
    let of = |key: &str| u32::try_from(roi[key].as_u64()?).ok();
    let (width, height) = (of("width")?, of("height")?);
    (width > 0 && height > 0).then_some((of("x_offset")?, of("y_offset")?, width, height))
}
