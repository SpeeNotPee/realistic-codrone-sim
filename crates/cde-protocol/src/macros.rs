//! small macros that keep the wire tables short: `wire_enum!` for the protocol
//! enums and `wire_struct!` for fixed layout payloads. both only generate plain
//! code, look at the expansion of one struct if anything here is unclear.

/// a protocol enum with an explicit wire value per variant.
/// gives `ALL`, `from_raw()` (None for values the library doesn't know),
/// `raw()` and `name()` (the variant name).
macro_rules! wire_enum {
    (
        $(#[$meta:meta])*
        $name:ident : $repr:ty {
            $( $(#[$vmeta:meta])* $variant:ident = $value:expr ),* $(,)?
        }
    ) => {
        $(#[$meta])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
        #[repr($repr)]
        pub enum $name {
            $( $(#[$vmeta])* $variant = $value ),*
        }

        impl $name {
            /// every variant, in declaration order
            pub const ALL: &'static [$name] = &[ $( $name::$variant ),* ];

            /// looks up a wire value, None if it isn't one of ours
            pub fn from_raw(value: $repr) -> Option<$name> {
                match value {
                    $( v if v == $value => Some($name::$variant), )*
                    _ => None,
                }
            }

            /// the wire value
            pub fn raw(self) -> $repr {
                self as $repr
            }

            /// the variant name, handy for logs
            pub fn name(self) -> &'static str {
                match self {
                    $( $name::$variant => stringify!($variant), )*
                }
            }
        }
    };
}

/// a fixed size payload or sub struct. fields go on the wire in the order
/// written here, every number little endian, no padding.
macro_rules! wire_struct {
    (
        $(#[$meta:meta])*
        $name:ident {
            $( $(#[$fmeta:meta])* $field:ident : $ty:ty ),* $(,)?
        }
    ) => {
        $(#[$meta])*
        #[derive(Debug, Clone, Copy, PartialEq, Default)]
        pub struct $name {
            $( $(#[$fmeta])* pub $field: $ty ),*
        }

        impl $crate::wire::Wire for $name {
            const SIZE: usize = 0 $( + <$ty as $crate::wire::Wire>::SIZE )*;

            fn put(&self, out: &mut Vec<u8>) {
                $( $crate::wire::Wire::put(&self.$field, out); )*
            }

            fn take(r: &mut $crate::wire::Reader<'_>) -> Option<Self> {
                Some($name {
                    $( $field: <$ty as $crate::wire::Wire>::take(r)?, )*
                })
            }

            fn to_field(&self) -> $crate::wire::FieldValue {
                $crate::wire::FieldValue::Struct(vec![
                    $( (stringify!($field), $crate::wire::Wire::to_field(&self.$field)), )*
                ])
            }
        }
    };
}

/// a payload with fixed fields followed by a variable byte tail (a string,
/// image bytes or a card list), written as `..name: [min, max]` for the
/// allowed tail length.
macro_rules! wire_tail_struct {
    (
        $(#[$meta:meta])*
        $name:ident {
            $( $(#[$fmeta:meta])* $field:ident : $ty:ty, )*
            .. $tail:ident : [$min:expr, $max:expr] $(,)?
        }
    ) => {
        $(#[$meta])*
        #[derive(Debug, Clone, PartialEq, Default)]
        pub struct $name {
            $( $(#[$fmeta])* pub $field: $ty, )*
            pub $tail: Vec<u8>,
        }

        impl $crate::wire::Payload for $name {
            const MIN_LEN: usize = 0 $( + <$ty as $crate::wire::Wire>::SIZE )* + $min;
            const MAX_LEN: usize = (0usize $( + <$ty as $crate::wire::Wire>::SIZE )*).saturating_add($max);

            fn encode(&self) -> Vec<u8> {
                let mut out = Vec::new();
                $( $crate::wire::Wire::put(&self.$field, &mut out); )*
                out.extend_from_slice(&self.$tail);
                out
            }

            fn decode(payload: &[u8]) -> Option<Self> {
                let mut r = $crate::wire::Reader::new(payload);
                $( let $field = <$ty as $crate::wire::Wire>::take(&mut r)?; )*
                let $tail = r.rest().to_vec();
                if !($min..=$max).contains(&$tail.len()) {
                    return None;
                }
                Some($name { $( $field, )* $tail })
            }

            fn fields(&self) -> Vec<(&'static str, $crate::wire::FieldValue)> {
                vec![
                    $( (stringify!($field), $crate::wire::Wire::to_field(&self.$field)), )*
                    (stringify!($tail), $crate::wire::FieldValue::Bytes(self.$tail.clone())),
                ]
            }
        }
    };
}
