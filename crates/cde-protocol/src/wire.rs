//! wire primitives. `Wire` is a fixed size field or payload (numbers are
//! little endian), `Payload` is anything that can be a whole frame payload,
//! fixed or variable length. `FieldValue` is a generic view of the fields,
//! used for logs and for checking against the library fixtures.

/// a field with a fixed byte size
pub trait Wire: Sized {
    /// bytes on the wire
    const SIZE: usize;
    /// appends the wire bytes
    fn put(&self, out: &mut Vec<u8>);
    /// reads SIZE bytes, None if the reader runs out
    fn take(r: &mut Reader<'_>) -> Option<Self>;
    /// generic view for logs and fixture checks
    fn to_field(&self) -> FieldValue;
}

/// a whole payload, fixed or variable length
pub trait Payload: Sized {
    /// shortest payload this layout accepts
    const MIN_LEN: usize;
    /// longest payload this layout accepts
    const MAX_LEN: usize;
    fn encode(&self) -> Vec<u8>;
    /// None if the bytes don't fit this layout
    fn decode(payload: &[u8]) -> Option<Self>;
    /// (name, value) for each field in wire order
    fn fields(&self) -> Vec<(&'static str, FieldValue)>;
}

/// every fixed size struct is also a payload of exactly SIZE bytes
impl<T: Wire> Payload for T {
    const MIN_LEN: usize = T::SIZE;
    const MAX_LEN: usize = T::SIZE;

    fn encode(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(T::SIZE);
        self.put(&mut out);
        out
    }

    fn decode(payload: &[u8]) -> Option<T> {
        if payload.len() != T::SIZE {
            return None;
        }
        T::take(&mut Reader::new(payload))
    }

    fn fields(&self) -> Vec<(&'static str, FieldValue)> {
        match self.to_field() {
            FieldValue::Struct(fields) => fields,
            other => vec![("value", other)],
        }
    }
}

/// generic value of one field
#[derive(Debug, Clone, PartialEq)]
pub enum FieldValue {
    Int(i128),
    Float(f32),
    /// variable length byte tails (strings, images, card lists)
    Bytes(Vec<u8>),
    /// fixed size arrays
    List(Vec<FieldValue>),
    /// nested structs like Color inside LightModeColor
    Struct(Vec<(&'static str, FieldValue)>),
}

/// cursor over a payload
pub struct Reader<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    pub fn new(bytes: &'a [u8]) -> Reader<'a> {
        Reader { bytes, pos: 0 }
    }

    /// next N bytes, None if there aren't that many left
    pub fn array<const N: usize>(&mut self) -> Option<[u8; N]> {
        let end = self.pos.checked_add(N)?;
        let bytes: [u8; N] = self.bytes.get(self.pos..end)?.try_into().ok()?;
        self.pos = end;
        Some(bytes)
    }

    /// everything not read yet
    pub fn rest(&mut self) -> &'a [u8] {
        let rest = &self.bytes[self.pos.min(self.bytes.len())..];
        self.pos = self.bytes.len();
        rest
    }
}

// little endian numbers
macro_rules! wire_number {
    ($($ty:ty => $field:ident),* $(,)?) => {
        $(
            impl Wire for $ty {
                const SIZE: usize = std::mem::size_of::<$ty>();

                fn put(&self, out: &mut Vec<u8>) {
                    out.extend_from_slice(&self.to_le_bytes());
                }

                fn take(r: &mut Reader<'_>) -> Option<Self> {
                    r.array().map(<$ty>::from_le_bytes)
                }

                fn to_field(&self) -> FieldValue {
                    FieldValue::$field((*self).into())
                }
            }
        )*
    };
}

wire_number! {
    u8 => Int,
    i8 => Int,
    u16 => Int,
    i16 => Int,
    u32 => Int,
    u64 => Int,
    f32 => Float,
}

impl<T: Wire, const N: usize> Wire for [T; N] {
    const SIZE: usize = T::SIZE * N;

    fn put(&self, out: &mut Vec<u8>) {
        for item in self {
            item.put(out);
        }
    }

    fn take(r: &mut Reader<'_>) -> Option<Self> {
        let mut items = Vec::with_capacity(N);
        for _ in 0..N {
            items.push(T::take(r)?);
        }
        items.try_into().ok()
    }

    fn to_field(&self) -> FieldValue {
        FieldValue::List(self.iter().map(Wire::to_field).collect())
    }
}
