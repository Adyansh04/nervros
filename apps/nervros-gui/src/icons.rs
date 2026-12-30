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
    BELL = "bell";
    CAMERA = "camera";
    COMPARE = "compare";
    DOCTOR = "doctor";
    DOWN = "down";
    EDITOR = "editor";
    EVENTS = "events";
    EXPAND = "expand";
    GHOST = "ghost";
    HAND = "hand";
    INFO = "info";
    KEYS = "keys";
    LAYERS = "layers";
    LIBRARY = "library";
    MARK = "mark";
    MIC = "mic";
    MISSION = "mission";
    OK = "ok";
    PAUSE = "pause";
    PERSON = "person";
    PLAY = "play";
    PLOT = "plot";
    POINT = "point";
    PROGRAM = "program";
    QUESTION = "question";
    RESET = "reset";
    REVIEW = "review";
    ROBOT = "robot";
    ROOM = "room";
    SCREEN = "screen";
    SEARCH = "search";
    SEND = "send";
    STAR = "star";
    STOP = "stop";
    TAUGHT = "taught";
    TOPIC = "topic";
    TRASH = "trash";
    TREE = "tree";
    UP = "up";
    VIEW = "view";
    WALK = "walk";
    WALL = "wall";
    WARN = "warn";
    WORLD = "world";
}
