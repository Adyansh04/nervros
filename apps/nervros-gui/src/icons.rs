//! The window's own icons, drawn for this app: white strokes on nothing, tinted where they show.

use rerun::external::re_ui::Icon;

macro_rules! icons {
    ($($name:ident = $file:literal;)*) => {
        $(pub const $name: Icon = Icon::new(
            concat!("nervros/icons/", $file, ".svg"),
            include_bytes!(concat!("../icons/", $file, ".svg")),
        );)*
    };
}

icons! {
    ADD = "add";
    AGENT = "agent";
    APPROVALS = "approvals";
    ARM = "arm";
    BAD = "bad";
    CAMERA = "camera";
    DOCTOR = "doctor";
    DOWN = "down";
    EDITOR = "editor";
    EVENTS = "events";
    INFO = "info";
    LAYERS = "layers";
    LESS = "less";
    LIBRARY = "library";
    MARK = "mark";
    MISSION = "mission";
    OK = "ok";
    PLAY = "play";
    POINT = "point";
    PROGRAM = "program";
    QUESTION = "question";
    REVIEW = "review";
    ROBOT = "robot";
    ROOM = "room";
    SEARCH = "search";
    STAR = "star";
    STOP = "stop";
    TAUGHT = "taught";
    TOPIC = "topic";
    TRASH = "trash";
    TREE = "tree";
    UP = "up";
    WALK = "walk";
    WARN = "warn";
    WORLD = "world";
}
