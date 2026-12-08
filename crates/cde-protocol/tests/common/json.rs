//! minimal json reader for the fixture file, std only (no serde in this crate).
//! handles objects, arrays, strings with simple escapes, numbers, true/false/null.

use std::collections::BTreeMap;

#[derive(Debug, Clone, PartialEq)]
pub enum Json {
    Null,
    Bool(bool),
    /// numbers keep their source text so ints and floats stay exact
    Number(String),
    Str(String),
    Array(Vec<Json>),
    Object(BTreeMap<String, Json>),
}

impl Json {
    pub fn get(&self, key: &str) -> &Json {
        match self {
            Json::Object(map) => map.get(key).unwrap_or_else(|| panic!("missing key {key}")),
            _ => panic!("not an object, wanted {key}"),
        }
    }

    pub fn as_str(&self) -> &str {
        match self {
            Json::Str(s) => s,
            other => panic!("not a string: {other:?}"),
        }
    }

    pub fn as_array(&self) -> &[Json] {
        match self {
            Json::Array(items) => items,
            other => panic!("not an array: {other:?}"),
        }
    }

    pub fn as_object(&self) -> &BTreeMap<String, Json> {
        match self {
            Json::Object(map) => map,
            other => panic!("not an object: {other:?}"),
        }
    }

    pub fn as_i128(&self) -> i128 {
        match self {
            Json::Number(n) => n.parse().unwrap_or_else(|_| panic!("not an int: {n}")),
            other => panic!("not a number: {other:?}"),
        }
    }

    pub fn as_f64(&self) -> f64 {
        match self {
            Json::Number(n) => n.parse().unwrap_or_else(|_| panic!("not a float: {n}")),
            other => panic!("not a number: {other:?}"),
        }
    }
}

pub fn parse(text: &str) -> Json {
    let mut p = Parser {
        s: text.as_bytes(),
        i: 0,
    };
    let value = p.value();
    p.ws();
    assert_eq!(p.i, p.s.len(), "trailing junk after json");
    value
}

struct Parser<'a> {
    s: &'a [u8],
    i: usize,
}

impl Parser<'_> {
    fn ws(&mut self) {
        while self.i < self.s.len() && self.s[self.i].is_ascii_whitespace() {
            self.i += 1;
        }
    }

    fn peek(&mut self) -> u8 {
        self.ws();
        self.s[self.i]
    }

    fn eat(&mut self, c: u8) {
        assert_eq!(self.peek(), c, "json: expected {} at {}", c as char, self.i);
        self.i += 1;
    }

    fn value(&mut self) -> Json {
        match self.peek() {
            b'{' => self.object(),
            b'[' => self.array(),
            b'"' => Json::Str(self.string()),
            b't' => self.word("true", Json::Bool(true)),
            b'f' => self.word("false", Json::Bool(false)),
            b'n' => self.word("null", Json::Null),
            _ => self.number(),
        }
    }

    fn word(&mut self, w: &str, v: Json) -> Json {
        assert!(self.s[self.i..].starts_with(w.as_bytes()));
        self.i += w.len();
        v
    }

    fn object(&mut self) -> Json {
        let mut map = BTreeMap::new();
        self.eat(b'{');
        if self.peek() == b'}' {
            self.i += 1;
            return Json::Object(map);
        }
        loop {
            let key = self.string();
            self.eat(b':');
            map.insert(key, self.value());
            if self.peek() == b',' {
                self.i += 1;
            } else {
                self.eat(b'}');
                return Json::Object(map);
            }
        }
    }

    fn array(&mut self) -> Json {
        let mut items = Vec::new();
        self.eat(b'[');
        if self.peek() == b']' {
            self.i += 1;
            return Json::Array(items);
        }
        loop {
            items.push(self.value());
            if self.peek() == b',' {
                self.i += 1;
            } else {
                self.eat(b']');
                return Json::Array(items);
            }
        }
    }

    fn string(&mut self) -> String {
        self.eat(b'"');
        let mut out = String::new();
        loop {
            let c = self.s[self.i];
            self.i += 1;
            match c {
                b'"' => return out,
                b'\\' => {
                    let e = self.s[self.i];
                    self.i += 1;
                    match e {
                        b'n' => out.push('\n'),
                        b't' => out.push('\t'),
                        b'u' => {
                            let code = std::str::from_utf8(&self.s[self.i..self.i + 4]).unwrap();
                            self.i += 4;
                            out.push(
                                char::from_u32(u32::from_str_radix(code, 16).unwrap()).unwrap(),
                            );
                        }
                        other => out.push(other as char),
                    }
                }
                _ => out.push(c as char),
            }
        }
    }

    fn number(&mut self) -> Json {
        let start = self.i;
        while self.i < self.s.len()
            && matches!(
                self.s[self.i],
                b'-' | b'+' | b'.' | b'e' | b'E' | b'0'..=b'9'
            )
        {
            self.i += 1;
        }
        assert!(self.i > start, "json: bad value at {start}");
        Json::Number(String::from_utf8(self.s[start..self.i].to_vec()).unwrap())
    }
}
