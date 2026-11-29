//! Just enough JSON to read the header of a binary glTF file. Anything
//! malformed or missing panics: a half read model must never drive.

#[derive(Clone, Debug)]
pub enum Json {
  Null,
  Bool(bool),
  Num(f64),
  Str(String),
  Arr(Vec<Json>),
  Obj(Vec<(String, Json)>),
}

impl Json {
  pub fn parse(text: &str) -> Json {
    let b = text.as_bytes();
    let mut at = 0;
    let v = value(b, &mut at);
    skip(b, &mut at);
    assert!(at == b.len(), "json: trailing text at byte {at}");
    v
  }

  /// The member of an object, if it is there
  pub fn opt(&self, key: &str) -> Option<&Json> {
    match self {
      Json::Obj(m) => m.iter().find(|(k, _)| k == key).map(|(_, v)| v),
      _ => panic!("json: not an object while looking for {key}"),
    }
  }

  pub fn get(&self, key: &str) -> &Json {
    self
      .opt(key)
      .unwrap_or_else(|| panic!("json: no member {key}"))
  }

  pub fn arr(&self) -> &[Json] {
    match self {
      Json::Arr(a) => a,
      _ => panic!("json: not an array"),
    }
  }

  pub fn num(&self) -> f64 {
    match self {
      Json::Num(n) => *n,
      _ => panic!("json: not a number"),
    }
  }

  pub fn index(&self) -> usize {
    let n = self.num();
    assert!(n >= 0.0 && n.fract() == 0.0, "json: not an index: {n}");
    n as usize
  }

  pub fn text(&self) -> &str {
    match self {
      Json::Str(s) => s,
      _ => panic!("json: not a string"),
    }
  }
}

fn skip(b: &[u8], at: &mut usize) {
  while *at < b.len() && b[*at].is_ascii_whitespace() {
    *at += 1;
  }
}

fn expect(b: &[u8], at: &mut usize, c: u8) {
  skip(b, at);
  assert!(
    b.get(*at) == Some(&c),
    "json: expected '{}' at byte {}",
    c as char,
    *at
  );
  *at += 1;
}

/// True and consumed when the next character is c
fn eat(b: &[u8], at: &mut usize, c: u8) -> bool {
  skip(b, at);
  let hit = b.get(*at) == Some(&c);
  if hit {
    *at += 1;
  }
  hit
}

fn value(b: &[u8], at: &mut usize) -> Json {
  skip(b, at);
  match b.get(*at).expect("json: text ends early") {
    b'{' => {
      *at += 1;
      let mut m = Vec::new();
      if !eat(b, at, b'}') {
        loop {
          skip(b, at);
          let k = string(b, at);
          expect(b, at, b':');
          m.push((k, value(b, at)));
          if !eat(b, at, b',') {
            break;
          }
        }
        expect(b, at, b'}');
      }
      Json::Obj(m)
    }
    b'[' => {
      *at += 1;
      let mut a = Vec::new();
      if !eat(b, at, b']') {
        loop {
          a.push(value(b, at));
          if !eat(b, at, b',') {
            break;
          }
        }
        expect(b, at, b']');
      }
      Json::Arr(a)
    }
    b'"' => Json::Str(string(b, at)),
    b't' => word(b, at, "true", Json::Bool(true)),
    b'f' => word(b, at, "false", Json::Bool(false)),
    b'n' => word(b, at, "null", Json::Null),
    _ => {
      let start = *at;
      while *at < b.len() && b"+-.eE0123456789".contains(&b[*at]) {
        *at += 1;
      }
      let s = std::str::from_utf8(&b[start..*at]).expect("json: bytes");
      Json::Num(s.parse().unwrap_or_else(|_| {
        panic!("json: bad number '{s}' at byte {start}")
      }))
    }
  }
}

fn word(b: &[u8], at: &mut usize, w: &str, v: Json) -> Json {
  assert!(b[*at..].starts_with(w.as_bytes()), "json: bad literal");
  *at += w.len();
  v
}

fn hex4(b: &[u8], at: &mut usize) -> u32 {
  let s = std::str::from_utf8(&b[*at..*at + 4]).expect("json: bytes");
  *at += 4;
  u32::from_str_radix(s, 16).expect("json: bad \\u escape")
}

fn string(b: &[u8], at: &mut usize) -> String {
  expect(b, at, b'"');
  let mut out = Vec::new();
  loop {
    let c = *b.get(*at).expect("json: unterminated string");
    *at += 1;
    match c {
      b'"' => break,
      b'\\' => {
        let e = b[*at];
        *at += 1;
        match e {
          b'"' | b'\\' | b'/' => out.push(e),
          b'n' => out.push(b'\n'),
          b't' => out.push(b'\t'),
          b'r' => out.push(b'\r'),
          b'b' => out.push(8),
          b'f' => out.push(12),
          b'u' => {
            let mut code = hex4(b, at);
            if (0xD800..0xDC00).contains(&code) {
              assert!(b[*at..].starts_with(b"\\u"), "json: lone surrogate");
              *at += 2;
              let low = hex4(b, at);
              let pair = (0xDC00..0xE000).contains(&low);
              assert!(pair, "json: bad surrogate");
              code = 0x10000 + ((code - 0xD800) << 10) + (low - 0xDC00);
            }
            let c = char::from_u32(code).expect("json: bad code point");
            out.extend_from_slice(c.to_string().as_bytes());
          }
          _ => panic!("json: escape not supported at byte {}", *at),
        }
      }
      _ => out.push(c),
    }
  }
  String::from_utf8(out).expect("json: string is not utf-8")
}
