//! Where things usually are in a home, for the rooms and the tables and shelves worth looking at
//! when the world model has never seen the thing. Robot-neutral.

use crate::mission::check::singular;

/// Words of a thing, and the room types it is most often in, most likely first.
const DEFAULTS: &[(&str, &[&str])] = &[
    ("key", &["hallway", "living_room", "kitchen", "bedroom"]),
    ("wallet", &["bedroom", "living_room", "hallway"]),
    ("phone", &["living_room", "bedroom", "office", "kitchen"]),
    ("remote", &["living_room", "bedroom"]),
    ("glasses", &["bedroom", "living_room", "office"]),
    ("mug", &["kitchen", "dining_room", "office", "living_room"]),
    ("cup", &["kitchen", "dining_room", "living_room", "office"]),
    ("glass", &["kitchen", "dining_room", "living_room"]),
    ("plate", &["kitchen", "dining_room"]),
    ("bowl", &["kitchen", "dining_room"]),
    ("bottle", &["kitchen", "dining_room", "office"]),
    ("book", &["living_room", "bedroom", "office"]),
    ("laptop", &["office", "living_room", "bedroom"]),
    ("towel", &["bathroom", "bedroom"]),
    ("shoe", &["hallway", "bedroom"]),
    ("toy", &["living_room", "bedroom"]),
    ("tray", &["kitchen", "dining_room", "living_room"]),
    ("pillow", &["bedroom", "living_room"]),
];

/// What things lie on.
const SURFACES: &[&str] = &[
    "table",
    "desk",
    "counter",
    "countertop",
    "shelf",
    "bookshelf",
    "nightstand",
    "cabinet",
    "dresser",
    "sideboard",
    "stand",
    "workbench",
];

/// What stands on the floor, beside the surfaces themselves.
const ON_FLOOR: &[&str] = &[
    "chair",
    "armchair",
    "stool",
    "sofa",
    "couch",
    "bed",
    "wardrobe",
    "fridge",
    "person",
    "man",
    "woman",
    "child",
    "dog",
    "cat",
    "bicycle",
    "bike",
    "shoe",
    "suitcase",
    "bin",
    "dustbin",
    "trash can",
    "bucket",
    "broom",
    "vacuum",
    "vacuum cleaner",
];

/// Whether things lie on what `label` names, as on a coffee table or a bookshelf.
#[must_use]
pub(crate) fn is_surface(label: &str) -> bool {
    ends_in(label, SURFACES)
}

/// Whether `words` name something too big to lie on a table or a shelf, or kept on the floor.
#[must_use]
pub(crate) fn stands_on_floor(words: &str) -> bool {
    is_surface(words) || ends_in(words, ON_FLOOR)
}

/// Whether the last of `words` are one of `things`: a coffee table is a table, a table lamp not.
fn ends_in(words: &str, things: &[&str]) -> bool {
    let words = words.to_lowercase();
    let words: Vec<&str> = words
        .split(|c: char| !c.is_alphanumeric())
        .filter(|w| !w.is_empty())
        .collect();
    things.iter().any(|thing| {
        let thing: Vec<&str> = thing.split(' ').collect();
        words.len().checked_sub(thing.len()).is_some_and(|from| {
            let last = words[from..].iter().zip(thing);
            last.into_iter().all(|(w, t)| *w == t || singular(w) == t)
        })
    })
}

/// The room types `words` is most often in, most likely first; none for a thing no prior
/// knows. A word matches a key as it is or with a plural `s`, punctuation aside.
#[must_use]
pub(crate) fn rooms_for(words: &str) -> Vec<String> {
    let words = words.to_lowercase();
    let hit = |key: &str| {
        words
            .split_whitespace()
            .map(|w| w.trim_matches(|c: char| !c.is_alphanumeric()))
            .any(|w| w == key || w.strip_suffix('s') == Some(key))
    };
    DEFAULTS
        .iter()
        .find(|(k, _)| hit(k))
        .map(|(_, rooms)| rooms.iter().map(|r| (*r).to_owned()).collect())
        .unwrap_or_default()
}

/// A room type as the world model writes it: "living room" is `living_room`.
#[must_use]
pub fn room_type(text: &str) -> String {
    text.trim().to_lowercase().replace([' ', '-'], "_")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_thing_finds_its_rooms_by_any_of_its_words_singular_or_plural() {
        assert_eq!(rooms_for("my keys")[0], "hallway");
        assert_eq!(rooms_for("the red Mug?")[0], "kitchen");
        assert_eq!(
            rooms_for("my glasses")[0],
            "bedroom",
            "a key that ends in s"
        );
        assert_eq!(rooms_for("a glass")[0], "kitchen");
        assert!(rooms_for("a spaceship").is_empty());
        assert_eq!(room_type("Living room"), "living_room");
    }

    #[test]
    fn what_a_thing_is_lies_in_its_last_words() {
        assert!(is_surface("coffee table") && is_surface("TV stand") && is_surface("bookshelf"));
        assert!(!is_surface("table lamp") && !is_surface("") && !is_surface("tray"));
        for floor in ["the dog", "office chairs", "trash can", "our dining table"] {
            assert!(stands_on_floor(floor), "{floor}");
        }
        for small in ["my keys", "dog food", "a can", "can"] {
            assert!(!stands_on_floor(small), "{small}");
        }
    }
}
