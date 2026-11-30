//! The register: what the site knows of each object by the code on its label (type, last and next
//! inspection), read from TOML.

use std::path::Path;

use serde::{Deserialize, Serialize};

use super::{ReviewError, is_iso_date, read_toml};

/// One known object.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Entry {
    /// The label's code as [`code_key`] writes it ("apriltag:17", "qr:<payload>").
    pub code: String,
    /// The site's own number for it.
    pub id: String,
    /// Its type, in the checklist's type ids where it has one.
    #[serde(rename = "type", default)]
    pub kind: String,
    /// The last inspection, `YYYY-MM-DD`.
    #[serde(default)]
    pub last_inspection: Option<String>,
    /// The next inspection due, `YYYY-MM-DD`.
    #[serde(default)]
    pub next_inspection: Option<String>,
    /// Its model in the library (`[review] models`), by name: the 3D view draws this one once its
    /// code is read, instead of the closest by size.
    #[serde(default)]
    pub model: Option<String>,
}

/// A register file.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Register {
    /// The objects.
    #[serde(rename = "entry", default)]
    pub entries: Vec<Entry>,
}

impl Register {
    /// Reads a register file.
    ///
    /// # Errors
    ///
    /// [`ReviewError`] when it cannot be read or parsed, two entries share a code, or a date is
    /// not `YYYY-MM-DD` (compared as text, "31.12.2025" would read as in date).
    pub fn load(path: &Path) -> Result<Self, ReviewError> {
        let register: Self = read_toml(path)?;
        for e in &register.entries {
            for (field, date) in [
                ("last_inspection", &e.last_inspection),
                ("next_inspection", &e.next_inspection),
            ] {
                if let Some(date) = date.as_deref().filter(|d| !is_iso_date(d)) {
                    return Err(ReviewError::Invalid {
                        path: path.display().to_string(),
                        message: format!("`{}`: {field} `{date}` is not a YYYY-MM-DD date", e.id),
                    });
                }
            }
        }
        let mut codes: Vec<&str> = register.entries.iter().map(|e| e.code.as_str()).collect();
        codes.sort_unstable();
        if let Some([code, _]) = codes.windows(2).find(|w| matches!(w, [a, b] if a == b)) {
            return Err(ReviewError::Invalid {
                path: path.display().to_string(),
                message: format!("two entries share the code `{code}`"),
            });
        }
        Ok(register)
    }

    /// The entry for a code key.
    #[must_use]
    pub fn lookup(&self, key: &str) -> Option<&Entry> {
        self.entries.iter().find(|e| e.code == key)
    }
}

/// The register's key for a code: `type:id` for a tag, `type:payload` for a QR code (whose id is
/// -1) or any code read as text.
#[must_use]
pub fn code_key(kind: &str, id: i64, payload: &str) -> String {
    let kind = kind.to_ascii_lowercase();
    if id >= 0 && payload.is_empty() {
        format!("{kind}:{id}")
    } else {
        format!("{kind}:{payload}")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keys_and_lookups() {
        assert_eq!(code_key("AprilTag", 17, ""), "apriltag:17");
        assert_eq!(code_key("qr", -1, r#"{"id":"L3"}"#), r#"qr:{"id":"L3"}"#);
        let register: Register = toml::from_str(
            r#"
            [[entry]]
            code = "apriltag:17"
            id = "LTR-0017"
            type = "stehleiter"
            next_inspection = "2027-05-02"
            "#,
        )
        .unwrap();
        let entry = register.lookup("apriltag:17").unwrap();
        assert_eq!(entry.next_inspection.as_deref(), Some("2027-05-02"));
        assert!(register.lookup("apriltag:18").is_none());
    }

    #[test]
    fn a_date_not_written_iso_is_refused() {
        let file = std::env::temp_dir().join(format!("register-{}.toml", std::process::id()));
        let write = |date: &str| {
            std::fs::write(
                &file,
                format!(
                    "[[entry]]\ncode = \"apriltag:1\"\nid = \"L1\"\nnext_inspection = \"{date}\"\n"
                ),
            )
            .unwrap();
        };
        write("31.12.2025");
        let err = Register::load(&file).unwrap_err().to_string();
        assert!(err.contains("31.12.2025"), "{err}");
        write("2025-12-31");
        assert!(Register::load(&file).is_ok());
        std::fs::remove_file(file).unwrap();
    }
}
