//! Triangles of named meshes in the binary glTF file that the front end
//! draws, so that what is simulated is what is rendered
use crate::json::Json;
use crate::math::*;

/// The model file as drawn by godot/main.gd
pub const CAR_GLB: &str =
  concat!(env!("CARGO_MANIFEST_DIR"), "/../godot/car.glb");

pub struct Glb {
  head: Json,
  bin: Vec<u8>,
}

impl Glb {
  pub fn read(path: &str) -> Glb {
    let data = std::fs::read(path)
      .unwrap_or_else(|e| panic!("cannot read the car model {path}: {e}"));
    let word = |o: usize| {
      u32::from_le_bytes(data[o..o + 4].try_into().unwrap()) as usize
    };
    assert!(data.starts_with(b"glTF"), "{path} is not a binary glTF");
    let json_len = word(12);
    let text = std::str::from_utf8(&data[20..20 + json_len])
      .expect("glTF header is not utf-8");
    let at = 20 + json_len;
    assert!(&data[at + 4..at + 7] == b"BIN", "glTF has no BIN chunk");
    let bin = data[at + 8..at + 8 + word(at)].to_vec();
    Glb {
      head: Json::parse(text.trim_end_matches([' ', '\0'])),
      bin,
    }
  }

  fn node_index(&self, name: &str) -> usize {
    self
      .head
      .get("nodes")
      .arr()
      .iter()
      .position(|n| n.get("name").text() == name)
      .unwrap_or_else(|| panic!("the car model has no node {name}"))
  }

  /// Triangles of one node, placed by the node's own transform. The file
  /// is exported Z up, in the chassis frame for parts fixed to the chassis
  pub fn triangles(&self, name: &str) -> Vec<[V3; 3]> {
    let nodes = self.head.get("nodes").arr();
    let me = self.node_index(name);
    for n in nodes {
      let child = n
        .opt("children")
        .is_some_and(|c| c.arr().iter().any(|k| k.index() == me));
      assert!(!child, "node {name} has a parent, which is not supported");
    }
    let node = &nodes[me];
    assert!(node.opt("matrix").is_none(), "node matrix not supported");
    let list = |key: &str, d: &[f64]| -> Vec<f64> {
      node.opt(key).map_or(d.to_vec(), |v| {
        v.arr().iter().map(Json::num).collect()
      })
    };
    let t = list("translation", &[0.0, 0.0, 0.0]);
    let r = list("rotation", &[0.0, 0.0, 0.0, 1.0]);
    let s = list("scale", &[1.0, 1.0, 1.0]);
    // glTF stores quaternions x, y, z, w
    let q = Q {
      w: r[3],
      x: r[0],
      y: r[1],
      z: r[2],
    }
    .normalized();
    let place = |p: V3| {
      v3(t[0], t[1], t[2]) + q.rot(p.mul_el(v3(s[0], s[1], s[2])))
    };
    self
      .mesh_triangles(name)
      .into_iter()
      .map(|t| t.map(place))
      .collect()
  }

  /// Triangles of a node's mesh in its own frame, the node transform left
  /// out: how the front end uses a mesh that it places itself
  pub fn mesh_triangles(&self, name: &str) -> Vec<[V3; 3]> {
    self.triangles_of(name, None)
  }

  /// The same, of the parts painted with one material only
  pub fn material_triangles(
    &self,
    name: &str,
    material: &str,
  ) -> Vec<[V3; 3]> {
    self.triangles_of(name, Some(material))
  }

  fn triangles_of(&self, name: &str, only: Option<&str>) -> Vec<[V3; 3]> {
    let node = &self.head.get("nodes").arr()[self.node_index(name)];
    let mesh = &self.head.get("meshes").arr()[node.get("mesh").index()];
    let mut out = Vec::new();
    for prim in mesh.get("primitives").arr() {
      if let Some(want) = only {
        let materials = self.head.get("materials").arr();
        let own = &materials[prim.get("material").index()];
        if own.get("name").text() != want {
          continue;
        }
      }
      let mode = prim.opt("mode").map_or(4, Json::index);
      assert!(mode == 4, "only triangle lists are supported");
      let pos =
        self.positions(prim.get("attributes").get("POSITION").index());
      let idx = self.indices(prim.get("indices").index());
      assert!(idx.len() % 3 == 0, "index count is not a multiple of 3");
      for tri in idx.chunks(3) {
        out.push([pos[tri[0]], pos[tri[1]], pos[tri[2]]]);
      }
    }
    assert!(!out.is_empty(), "node {name} has no triangles");
    out
  }

  /// Byte offset, stride and count of an accessor with the given element
  fn layout(&self, a: &Json, size: usize) -> (usize, usize, usize) {
    let view =
      &self.head.get("bufferViews").arr()[a.get("bufferView").index()];
    let base = view.opt("byteOffset").map_or(0, Json::index)
      + a.opt("byteOffset").map_or(0, Json::index);
    let stride = view.opt("byteStride").map_or(size, Json::index);
    (base, stride, a.get("count").index())
  }

  fn positions(&self, i: usize) -> Vec<V3> {
    let a = &self.head.get("accessors").arr()[i];
    assert!(
      a.get("componentType").index() == 5126
        && a.get("type").text() == "VEC3",
      "positions must be float VEC3"
    );
    let (base, stride, count) = self.layout(a, 12);
    let f = |o: usize| {
      f64::from(f32::from_le_bytes(self.bin[o..o + 4].try_into().unwrap()))
    };
    (0..count)
      .map(|k| {
        let o = base + k * stride;
        v3(f(o), f(o + 4), f(o + 8))
      })
      .collect()
  }

  fn indices(&self, i: usize) -> Vec<usize> {
    let a = &self.head.get("accessors").arr()[i];
    let size = match a.get("componentType").index() {
      5121 => 1,
      5123 => 2,
      5125 => 4,
      other => panic!("unsupported index type {other}"),
    };
    let (base, stride, count) = self.layout(a, size);
    (0..count)
      .map(|k| {
        let o = base + k * stride;
        let mut v = [0u8; 4];
        v[..size].copy_from_slice(&self.bin[o..o + size]);
        u32::from_le_bytes(v) as usize
      })
      .collect()
  }
}
