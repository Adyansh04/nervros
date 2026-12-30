//! ROS messages from their bytes, by the definitions the robot's packages install: any type, one
//! of another project's included, without code for it. Long arrays of numbers stay arrays, so a
//! point cloud or a grid costs a copy and no text.

use std::borrow::Cow;
use std::collections::HashMap;
use std::ops::Index;
use std::sync::Arc;

use rosidl_schema::{Array, FieldType, Interface, Kind, Registry, TypeName};

/// The most elements one array may have: a length past it is a message misread.
const LONGEST: usize = 1 << 28;

/// A value of a message.
#[derive(Debug, Clone, PartialEq)]
pub enum Val {
    Null,
    Bool(bool),
    Int(i64),
    Uint(u64),
    Float(f64),
    Str(String),
    /// `uint8[]`, `byte[]` and `char[]`.
    Bytes(Vec<u8>),
    /// `int8[]`, as a map's cells.
    Cells(Vec<i8>),
    /// `float32[]` and `float64[]`.
    Floats(Vec<f64>),
    /// Every other array of whole numbers.
    Ints(Vec<i64>),
    /// A list of messages that hold floats alone, such as points or colours: the names of the
    /// floats of one, then the floats of all.
    Rows(Arc<[Arc<str>]>, Vec<f64>),
    List(Vec<Val>),
    Obj(Vec<(Arc<str>, Val)>),
}

static NULL: Val = Val::Null;

impl Val {
    /// The number, whole or not.
    #[must_use]
    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Self::Float(v) => Some(*v),
            #[expect(clippy::cast_precision_loss, reason = "a coordinate or a count")]
            Self::Int(v) => Some(*v as f64),
            #[expect(clippy::cast_precision_loss, reason = "a coordinate or a count")]
            Self::Uint(v) => Some(*v as f64),
            Self::Bool(v) => Some(f64::from(u8::from(*v))),
            _ => None,
        }
    }

    #[must_use]
    pub fn as_i64(&self) -> Option<i64> {
        match self {
            Self::Int(v) => Some(*v),
            Self::Uint(v) => i64::try_from(*v).ok(),
            _ => None,
        }
    }

    #[must_use]
    pub fn as_u64(&self) -> Option<u64> {
        match self {
            Self::Uint(v) => Some(*v),
            Self::Int(v) => u64::try_from(*v).ok(),
            _ => None,
        }
    }

    #[must_use]
    pub fn as_str(&self) -> Option<&str> {
        match self {
            Self::Str(s) => Some(s),
            _ => None,
        }
    }

    #[must_use]
    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Self::Bool(b) => Some(*b),
            _ => None,
        }
    }

    /// The parts of a list; empty for anything else, and for points and colours, which are
    /// [`Self::rows`].
    #[must_use]
    pub fn list(&self) -> &[Self] {
        match self {
            Self::List(l) => l,
            _ => &[],
        }
    }

    /// The parts of any list of messages.
    #[must_use]
    pub fn entries(&self) -> Cow<'_, [Self]> {
        match self {
            Self::List(l) => Cow::Borrowed(l),
            Self::Rows(names, values) => values
                .chunks_exact(names.len().max(1))
                .map(|row| {
                    let named = names.iter().cloned().zip(row.iter().map(|v| Self::Float(*v)));
                    Self::Obj(named.collect())
                })
                .collect(),
            _ => Cow::Borrowed(&[]),
        }
    }

    /// `names` of each message of a list, 0 where it has none of that name.
    #[must_use]
    pub fn rows<const N: usize>(&self, names: [&str; N]) -> Vec<[f64; N]> {
        match self {
            Self::Rows(has, values) => {
                let at = names.map(|n| has.iter().position(|h| &**h == n));
                values
                    .chunks_exact(has.len().max(1))
                    .map(|row| at.map(|i| i.map_or(0.0, |i| row[i])))
                    .collect()
            }
            Self::List(l) => l
                .iter()
                .map(|v| names.map(|n| v[n].as_f64().unwrap_or(0.0)))
                .collect(),
            _ => Vec::new(),
        }
    }

    /// An array of numbers; empty for anything else.
    #[must_use]
    pub fn floats(&self) -> Cow<'_, [f64]> {
        match self {
            Self::Floats(v) => Cow::Borrowed(v),
            #[expect(clippy::cast_precision_loss, reason = "a coordinate or a count")]
            Self::Ints(v) => v.iter().map(|x| *x as f64).collect(),
            Self::Bytes(v) => v.iter().map(|x| f64::from(*x)).collect(),
            Self::Cells(v) => v.iter().map(|x| f64::from(*x)).collect(),
            _ => Cow::Borrowed(&[]),
        }
    }

    /// The bytes of a picture, a cloud or a mesh; empty for anything else.
    #[must_use]
    pub fn bytes(&self) -> Cow<'_, [u8]> {
        match self {
            Self::Bytes(b) => Cow::Borrowed(b),
            #[expect(clippy::cast_sign_loss, reason = "the byte, not its value")]
            Self::Cells(v) => v.iter().map(|c| *c as u8).collect(),
            Self::Ints(v) => v.iter().map(|x| u8::try_from(*x).unwrap_or(0)).collect(),
            _ => Cow::Borrowed(&[]),
        }
    }

    /// The cells of an occupancy grid; empty for anything else.
    #[must_use]
    pub fn cells(&self) -> Cow<'_, [i8]> {
        match self {
            Self::Cells(c) => Cow::Borrowed(c),
            Self::Ints(v) => v.iter().map(|x| i8::try_from(*x).unwrap_or(-1)).collect(),
            _ => Cow::Borrowed(&[]),
        }
    }

    /// A field of a message, to change.
    pub fn field_mut(&mut self, name: &str) -> Option<&mut Self> {
        match self {
            Self::Obj(fields) => fields.iter_mut().find(|(n, _)| &**n == name).map(|(_, v)| v),
            _ => None,
        }
    }

    /// Sets a field of a message, added when it has none of that name.
    #[cfg(test)]
    pub(crate) fn set(&mut self, name: &str, value: Self) {
        if let Some(field) = self.field_mut(name) {
            *field = value;
        } else if let Self::Obj(fields) = self {
            fields.push((Arc::from(name), value));
        }
    }

    /// The names of a message's fields.
    pub fn fields(&self) -> impl Iterator<Item = (&str, &Self)> {
        let fields = match self {
            Self::Obj(f) => f.as_slice(),
            _ => &[],
        };
        fields.iter().map(|(n, v)| (&**n, v))
    }

    /// The value at a path such as `pose.position` or `tracks.0.name`.
    #[must_use]
    pub fn at(&self, path: &str) -> &Self {
        path.split('.')
            .filter(|p| !p.is_empty())
            .fold(self, |v, part| match part.parse::<usize>() {
                Ok(n) => v.list().get(n).unwrap_or(&NULL),
                Err(_) => &v[part],
            })
    }
}

impl From<&serde_json::Value> for Val {
    /// What a service answered, or a message kept as JSON.
    fn from(value: &serde_json::Value) -> Self {
        use serde_json::Value;
        match value {
            Value::Null => Self::Null,
            Value::Bool(b) => Self::Bool(*b),
            Value::Number(n) => match (n.as_u64(), n.as_i64()) {
                (Some(v), _) => Self::Uint(v),
                (None, Some(v)) => Self::Int(v),
                (None, None) => Self::Float(n.as_f64().unwrap_or(f64::NAN)),
            },
            Value::String(s) => Self::Str(s.clone()),
            // What is no number in a list of them is one JSON has no digits for: NaN, infinity.
            Value::Array(a) if a.iter().any(Value::is_number) => {
                let whole: Option<Vec<i64>> = a.iter().map(Value::as_i64).collect();
                whole.map_or_else(
                    || Self::Floats(a.iter().map(|v| v.as_f64().unwrap_or(f64::NAN)).collect()),
                    Self::Ints,
                )
            }
            Value::Array(a) => Self::List(a.iter().map(Self::from).collect()),
            Value::Object(o) => {
                let fields = o.iter().map(|(n, v)| (Arc::from(n.as_str()), Self::from(v)));
                Self::Obj(fields.collect())
            }
        }
    }
}

impl Index<&str> for Val {
    type Output = Self;

    fn index(&self, name: &str) -> &Self {
        match self {
            Self::Obj(fields) => fields
                .iter()
                .find(|(n, _)| &**n == name)
                .map_or(&NULL, |(_, v)| v),
            _ => &NULL,
        }
    }
}

/// How a message lies in its bytes.
#[derive(Debug)]
struct Layout {
    fields: Vec<(Arc<str>, Shape, Array)>,
    /// The names of its fields when each is a float of the same size, and that size.
    floats: Option<(Arc<[Arc<str>]>, usize)>,
}

impl Layout {
    fn new(fields: Vec<(Arc<str>, Shape, Array)>) -> Self {
        let size = |shape: &Shape, array: &Array| match (shape, array) {
            (Shape::Plain(FieldType::F32), Array::Scalar) => Some(4),
            (Shape::Plain(FieldType::F64), Array::Scalar) => Some(8),
            _ => None,
        };
        let first = fields.first().and_then(|(_, s, a)| size(s, a));
        let alike = first.filter(|f| fields.iter().all(|(_, s, a)| size(s, a) == Some(*f)));
        let names = fields.iter().map(|(n, ..)| Arc::clone(n));
        Self {
            floats: alike.map(|size| (names.collect(), size)),
            fields,
        }
    }
}

#[derive(Debug)]
enum Shape {
    Plain(FieldType),
    Message(Arc<Layout>),
}

/// The definitions of the types read so far.
#[derive(Debug)]
pub struct Types {
    registry: Arc<Registry>,
    layouts: HashMap<TypeName, Arc<Layout>>,
}

/// Reads one type's messages.
#[derive(Debug, Clone)]
pub struct Reader(Arc<Layout>);

impl Types {
    #[must_use]
    pub fn new(registry: Arc<Registry>) -> Self {
        Self {
            registry,
            layouts: HashMap::new(),
        }
    }

    /// The definitions themselves.
    #[must_use]
    pub fn registry(&self) -> &Registry {
        &self.registry
    }

    /// What reads `msg_type`, such as `nav_msgs/msg/Path`.
    ///
    /// # Errors
    ///
    /// The type, or one it is made of, is not installed.
    pub fn reader(&mut self, msg_type: &str) -> Result<Reader, String> {
        let name: TypeName = msg_type.parse().map_err(|e| format!("{msg_type}: {e}"))?;
        self.layout(&name, 0).map(Reader)
    }

    fn layout(&mut self, name: &TypeName, depth: u8) -> Result<Arc<Layout>, String> {
        if let Some(known) = self.layouts.get(name) {
            return Ok(Arc::clone(known));
        }
        if depth > 32 {
            return Err(format!("{name}: nested too deep"));
        }
        let registry = Arc::clone(&self.registry);
        let Some(Interface::Message(message)) = registry.get(name) else {
            return Err(format!("{name} is not installed here"));
        };
        let mut fields = Vec::with_capacity(message.fields.len());
        for field in &message.fields {
            let shape = match &field.ty {
                FieldType::Nested(inner) => {
                    let inner = TypeName {
                        kind: Kind::Msg,
                        ..inner.clone()
                    };
                    Shape::Message(self.layout(&inner, depth + 1)?)
                }
                plain => Shape::Plain(plain.clone()),
            };
            fields.push((Arc::from(field.name.as_str()), shape, field.array));
        }
        let layout = Arc::new(Layout::new(fields));
        self.layouts.insert(name.clone(), Arc::clone(&layout));
        Ok(layout)
    }
}

impl Reader {
    /// The message in `bytes`, as it came over the wire.
    ///
    /// # Errors
    ///
    /// The bytes are not of this type: too short, or a length that cannot be.
    pub fn read(&self, bytes: &[u8]) -> Result<Val, String> {
        let (head, body) = bytes.split_at_checked(4).ok_or("no header")?;
        let mut cursor = Cursor {
            bytes: body,
            at: 0,
            // The second byte of the header: even is big endian.
            little: head[1] & 1 == 1,
        };
        cursor.message(&self.0)
    }
}

struct Cursor<'a> {
    bytes: &'a [u8],
    at: usize,
    little: bool,
}

macro_rules! number {
    ($name:ident, $ty:ty, $size:literal) => {
        fn $name(&mut self) -> Result<$ty, String> {
            let raw: [u8; $size] = self
                .take($size, $size)?
                .try_into()
                .map_err(|_| "too short".to_owned())?;
            Ok(if self.little {
                <$ty>::from_le_bytes(raw)
            } else {
                <$ty>::from_be_bytes(raw)
            })
        }
    };
}

impl<'a> Cursor<'a> {
    number!(i16, i16, 2);
    number!(u16, u16, 2);
    number!(i32, i32, 4);
    number!(u32, u32, 4);
    number!(i64, i64, 8);
    number!(u64, u64, 8);
    number!(f32, f32, 4);
    number!(f64, f64, 8);

    /// The next `count` bytes, from where a value of `align` bytes may begin.
    fn take(&mut self, count: usize, align: usize) -> Result<&'a [u8], String> {
        let start = self.at.next_multiple_of(align);
        let end = start.checked_add(count).ok_or("too long")?;
        let taken = self.bytes.get(start..end).ok_or("too short")?;
        self.at = end;
        Ok(taken)
    }

    fn count(&mut self, array: Array) -> Result<usize, String> {
        let n = match array {
            Array::Fixed(n) => n,
            _ => usize::try_from(self.u32()?).unwrap_or(usize::MAX),
        };
        // An element takes a byte at least: a longer array cannot be in what is left.
        if n > LONGEST || n > self.bytes.len().saturating_sub(self.at).max(1) * 8 {
            return Err(format!("an array of {n} elements"));
        }
        Ok(n)
    }

    fn message(&mut self, layout: &Layout) -> Result<Val, String> {
        if layout.fields.is_empty() {
            // A message without fields carries one byte, as no struct may be empty.
            self.take(1, 1)?;
        }
        let mut fields = Vec::with_capacity(layout.fields.len());
        for (name, shape, array) in &layout.fields {
            let value = match (shape, array) {
                (Shape::Message(inner), Array::Scalar) => self.message(inner)?,
                (Shape::Message(inner), array) => {
                    let n = self.count(*array)?;
                    if let Some((names, size)) = &inner.floats {
                        let values = self.floats(n * names.len(), *size)?;
                        fields.push((Arc::clone(name), Val::Rows(Arc::clone(names), values)));
                        continue;
                    }
                    let mut list = Vec::with_capacity(n.min(1 << 16));
                    for _ in 0..n {
                        list.push(self.message(inner)?);
                    }
                    Val::List(list)
                }
                (Shape::Plain(ty), Array::Scalar) => self.plain(ty)?,
                (Shape::Plain(ty), array) => self.array(ty, *array)?,
            };
            fields.push((Arc::clone(name), value));
        }
        Ok(Val::Obj(fields))
    }

    fn plain(&mut self, ty: &FieldType) -> Result<Val, String> {
        Ok(match ty {
            FieldType::Bool => Val::Bool(self.take(1, 1)?[0] != 0),
            FieldType::Byte | FieldType::Char | FieldType::U8 => {
                Val::Uint(self.take(1, 1)?[0].into())
            }
            FieldType::I8 => Val::Int(i8::from_ne_bytes([self.take(1, 1)?[0]]).into()),
            FieldType::I16 => Val::Int(self.i16()?.into()),
            FieldType::U16 => Val::Uint(self.u16()?.into()),
            FieldType::I32 => Val::Int(self.i32()?.into()),
            FieldType::U32 => Val::Uint(self.u32()?.into()),
            FieldType::I64 => Val::Int(self.i64()?),
            FieldType::U64 => Val::Uint(self.u64()?),
            FieldType::F32 => Val::Float(self.f32()?.into()),
            FieldType::F64 => Val::Float(self.f64()?),
            FieldType::String(_) => Val::Str(self.string()?),
            FieldType::WString(_) => Val::Str(self.wide()?),
            FieldType::Nested(name) => return Err(format!("{name} has no layout")),
        })
    }

    fn array(&mut self, ty: &FieldType, array: Array) -> Result<Val, String> {
        let n = self.count(array)?;
        Ok(match ty {
            FieldType::Byte | FieldType::Char | FieldType::U8 => {
                Val::Bytes(self.take(n, 1)?.to_vec())
            }
            FieldType::I8 => {
                let raw = self.take(n, 1)?;
                Val::Cells(raw.iter().map(|b| i8::from_ne_bytes([*b])).collect())
            }
            FieldType::F32 => Val::Floats(self.floats(n, 4)?),
            FieldType::F64 => Val::Floats(self.floats(n, 8)?),
            FieldType::Bool | FieldType::String(_) | FieldType::WString(_) => {
                Val::List((0..n).map(|_| self.plain(ty)).collect::<Result<_, _>>()?)
            }
            _ => Val::Ints(
                (0..n)
                    .map(|_| self.plain(ty).map(|v| v.as_i64().unwrap_or(i64::MAX)))
                    .collect::<Result<_, _>>()?,
            ),
        })
    }

    /// `n` floats of `size` bytes, one after the other.
    fn floats(&mut self, n: usize, size: usize) -> Result<Vec<f64>, String> {
        if n == 0 {
            return Ok(Vec::new());
        }
        let raw = self.take(n * size, size)?;
        let little = self.little;
        // One loop for each size and order: the compiler turns each into vector instructions.
        Ok(match (raw.as_chunks::<4>(), raw.as_chunks::<8>()) {
            ((fours, _), _) if size == 4 && little => {
                fours.iter().map(|b| f32::from_le_bytes(*b).into()).collect()
            }
            ((fours, _), _) if size == 4 => {
                fours.iter().map(|b| f32::from_be_bytes(*b).into()).collect()
            }
            (_, (eights, _)) if little => eights.iter().map(|b| f64::from_le_bytes(*b)).collect(),
            (_, (eights, _)) => eights.iter().map(|b| f64::from_be_bytes(*b)).collect(),
        })
    }

    fn string(&mut self) -> Result<String, String> {
        let n = usize::try_from(self.u32()?).unwrap_or(usize::MAX);
        let raw = self.take(n, 1)?;
        // The length counts the closing zero.
        let text = raw.strip_suffix(&[0]).unwrap_or(raw);
        Ok(String::from_utf8_lossy(text).into_owned())
    }

    fn wide(&mut self) -> Result<String, String> {
        let n = usize::try_from(self.u32()?).unwrap_or(usize::MAX);
        if n > LONGEST {
            return Err(format!("a string of {n} characters"));
        }
        let units: Vec<u16> = (0..n).map(|_| self.u16()).collect::<Result<_, _>>()?;
        Ok(String::from_utf16_lossy(&units))
    }
}

/// Messages of any type for tests: the same rules as the reader's, the other way round.
#[cfg(test)]
impl Reader {
    /// A message with `length` elements in every open list and `number` in every field.
    pub(crate) fn sample(&self, length: u32, number: f64) -> Vec<u8> {
        let mut body = Vec::new();
        write(&self.0, (length, number), &mut body);
        [&[0, 1, 0, 0], body.as_slice()].concat()
    }
}

#[cfg(test)]
fn write(layout: &Layout, (length, number): (u32, f64), out: &mut Vec<u8>) {
    fn put(out: &mut Vec<u8>, bytes: &[u8]) {
        out.resize(out.len().next_multiple_of(bytes.len()), 0);
        out.extend_from_slice(bytes);
    }
    if layout.fields.is_empty() {
        out.push(0);
    }
    for (_, shape, array) in &layout.fields {
        let count = match array {
            Array::Scalar => 1,
            Array::Fixed(n) => u32::try_from(*n).unwrap(),
            Array::Bounded(_) | Array::Unbounded => {
                put(out, &length.to_le_bytes());
                length
            }
        };
        #[expect(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "any number of the type will do"
        )]
        for _ in 0..count {
            match shape {
                Shape::Message(inner) => write(inner, (length, number), out),
                Shape::Plain(ty) => match ty {
                    FieldType::Bool | FieldType::Byte | FieldType::Char | FieldType::U8 => {
                        out.push(number as u8);
                    }
                    FieldType::I8 => out.push((number as i8).cast_unsigned()),
                    FieldType::I16 => put(out, &(number as i16).to_le_bytes()),
                    FieldType::U16 => put(out, &(number as u16).to_le_bytes()),
                    FieldType::I32 => put(out, &(number as i32).to_le_bytes()),
                    FieldType::U32 => put(out, &(number as u32).to_le_bytes()),
                    FieldType::I64 => put(out, &(number as i64).to_le_bytes()),
                    FieldType::U64 => put(out, &(number as u64).to_le_bytes()),
                    FieldType::F32 => put(out, &(number as f32).to_le_bytes()),
                    FieldType::F64 => put(out, &number.to_le_bytes()),
                    FieldType::String(_) => {
                        put(out, &2u32.to_le_bytes());
                        out.extend(*b"a\0");
                    }
                    FieldType::WString(_) => put(out, &0u32.to_le_bytes()),
                    FieldType::Nested(_) => unreachable!("a message has a layout"),
                },
            }
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A registry of message definitions written out, `name` as `pkg/msg/Name`.
    pub(crate) fn registry(messages: &[(&str, &str)]) -> Arc<Registry> {
        let mut registry = Registry::default();
        for (name, text) in messages {
            registry.add_source(&name.parse().unwrap(), text).unwrap();
        }
        Arc::new(registry)
    }

    fn reader(messages: &[(&str, &str)], of: &str) -> Reader {
        Types::new(registry(messages)).reader(of).unwrap()
    }

    #[test]
    fn numbers_start_where_their_size_allows() {
        let of = reader(
            &[("t/msg/M", "uint8 a\nfloat64 b\nint16 c\nstring d\nbool e")],
            "t/msg/M",
        );
        let mut bytes = vec![0, 1, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0];
        bytes.extend(1.5f64.to_le_bytes());
        bytes.extend((-3i16).to_le_bytes());
        bytes.extend([0, 0]);
        bytes.extend(3u32.to_le_bytes());
        bytes.extend(*b"ab\0");
        bytes.push(1);
        let m = of.read(&bytes).unwrap();
        assert_eq!(m["a"].as_u64(), Some(7));
        assert_eq!(m["b"].as_f64(), Some(1.5));
        assert_eq!(m["c"].as_i64(), Some(-3));
        assert_eq!(m["d"].as_str(), Some("ab"));
        assert_eq!(m["e"].as_bool(), Some(true));
        assert_eq!(m["none"], Val::Null);
    }

    #[test]
    fn lists_of_messages_and_arrays_of_numbers_read_whole() {
        let of = reader(
            &[
                ("t/msg/P", "float32 x\nfloat32 y"),
                ("t/msg/M", "P[] points\nint8[] cells\nfloat64[2] fixed"),
            ],
            "t/msg/M",
        );
        let mut bytes = vec![0, 1, 0, 0];
        bytes.extend(2u32.to_le_bytes());
        for v in [1.0f32, 2.0, 3.0, 4.0] {
            bytes.extend(v.to_le_bytes());
        }
        bytes.extend(3u32.to_le_bytes());
        bytes.extend([255, 0, 100]);
        // 27 bytes so far after the header: doubles start at the 32nd.
        bytes.extend([0; 5]);
        bytes.extend(5.0f64.to_le_bytes());
        bytes.extend(6.0f64.to_le_bytes());
        let m = of.read(&bytes).unwrap();
        assert_eq!(m["points"].rows(["y", "z", "x"]), [[2.0, 0.0, 1.0], [4.0, 0.0, 3.0]]);
        assert_eq!(m["points"].entries()[1]["y"].as_f64(), Some(4.0));
        assert_eq!(m["cells"], Val::Cells(vec![-1, 0, 100]));
        assert_eq!(&*m["fixed"].floats(), &[5.0, 6.0]);
    }

    #[test]
    fn bytes_that_are_not_the_type_are_refused() {
        let of = reader(&[("t/msg/M", "float64[] v")], "t/msg/M");
        assert!(of.read(&[]).is_err());
        assert!(of.read(&[0, 1, 0, 0]).is_err());
        let mut long = vec![0, 1, 0, 0];
        long.extend(u32::MAX.to_le_bytes());
        assert!(of.read(&long).is_err());
        let missing = Types::new(registry(&[("t/msg/M", "other_pkg/Gone x")]));
        let mut missing = missing;
        assert!(missing.reader("t/msg/M").is_err());
    }
}
