// Minimal ROS 2 bag writer for the browser: CDR message encoding + MCAP container.
// MCAP spec: https://mcap.dev/spec  (profile "ros2", message encoding "cdr", schema encoding "ros2msg")
// Output is chunked (uncompressed) with message indexes and a summary, so rosbag2 and Foxglove can seek it.

// ---------------------------------------------------------------- growable little-endian buffer
class Buf {
  constructor(cap = 1024) { this.u8 = new Uint8Array(cap); this.dv = new DataView(this.u8.buffer); this.n = 0; }
  need(k) {
    if (this.n + k <= this.u8.length) return;
    let c = this.u8.length * 2; while (c < this.n + k) c *= 2;
    const u = new Uint8Array(c); u.set(this.u8.subarray(0, this.n)); this.u8 = u; this.dv = new DataView(u.buffer);
  }
  u8w(v) { this.need(1); this.dv.setUint8(this.n, v); this.n += 1; }
  i8w(v) { this.need(1); this.dv.setInt8(this.n, v); this.n += 1; }
  u16w(v) { this.need(2); this.dv.setUint16(this.n, v, true); this.n += 2; }
  u32w(v) { this.need(4); this.dv.setUint32(this.n, v, true); this.n += 4; }
  i32w(v) { this.need(4); this.dv.setInt32(this.n, v, true); this.n += 4; }
  f32w(v) { this.need(4); this.dv.setFloat32(this.n, v, true); this.n += 4; }
  f64w(v) { this.need(8); this.dv.setFloat64(this.n, v, true); this.n += 8; }
  u64w(v) { this.need(8); this.dv.setBigUint64(this.n, BigInt(v), true); this.n += 8; }
  bytes(b) { this.need(b.length); this.u8.set(b, this.n); this.n += b.length; }
  out() { return this.u8.slice(0, this.n); }
}
const enc = new TextEncoder();

// ---------------------------------------------------------------- CDR (XCDR1, little endian)
class Cdr extends Buf {
  constructor(cap) { super(cap); this.bytes(Uint8Array.of(0, 1, 0, 0)); } // encapsulation header: CDR_LE
  align(a) { const off = (this.n - 4) % a; if (off) { const p = a - off; this.need(p); this.u8.fill(0, this.n, this.n + p); this.n += p; } }
  uint8(v) { this.u8w(v); } i8(v) { this.i8w(v); } bool(v) { this.u8w(v ? 1 : 0); }
  u16(v) { this.align(2); this.u16w(v); }
  u32(v) { this.align(4); this.u32w(v); } i32(v) { this.align(4); this.i32w(v); }
  f32(v) { this.align(4); this.f32w(v); }
  f64(v) { this.align(8); this.f64w(v); }
  str(s) { const b = enc.encode(s); this.u32(b.length + 1); this.bytes(b); this.u8w(0); }
  f64s(a) { for (const v of a) this.f64(v); }
  time(ns) { const t = typeof ns === "bigint" ? ns : BigInt(Math.round(ns)); this.i32(Number(t / 1000000000n)); this.u32(Number(t % 1000000000n)); }
  header(ns, frame) { this.time(ns); this.str(frame); }
  vec3(v) { this.f64(v[0]); this.f64(v[1]); this.f64(v[2]); }
  quat(q) { this.f64(q[0]); this.f64(q[1]); this.f64(q[2]); this.f64(q[3]); }
}

const COV9_UNKNOWN = [-1, 0, 0, 0, 0, 0, 0, 0, 0];
const diag9 = (a, b, c) => [a, 0, 0, 0, b, 0, 0, 0, c];

// sensor_msgs/PointCloud2 with the livox_ros_driver2 point layout:
// x y z intensity (float32), tag line (uint8), timestamp (float64, ns)  -> point_step 26
export const LIVOX_FIELDS = [["x", 0, 7], ["y", 4, 7], ["z", 8, 7], ["intensity", 12, 7], ["tag", 16, 2], ["line", 17, 2], ["timestamp", 18, 8]];
export const POINT_STEP = 26;
export function encPointCloud2(stampNs, frame, data, count) {
  const m = new Cdr(64 + data.length);
  m.header(stampNs, frame);
  m.u32(1); m.u32(count);
  m.u32(LIVOX_FIELDS.length);
  for (const [name, off, type] of LIVOX_FIELDS) { m.str(name); m.u32(off); m.uint8(type); m.u32(1); }
  m.bool(false); m.u32(POINT_STEP); m.u32(POINT_STEP * count);
  m.u32(count * POINT_STEP); m.bytes(data.subarray(0, count * POINT_STEP));
  m.bool(true);
  return m.out();
}
export function encImu(stampNs, frame, gyro, accel, gyroVar, accVar) {
  const m = new Cdr(400);
  m.header(stampNs, frame);
  m.quat([0, 0, 0, 1]); m.f64s(COV9_UNKNOWN);
  m.vec3(gyro); m.f64s(diag9(gyroVar, gyroVar, gyroVar));
  m.vec3(accel); m.f64s(diag9(accVar, accVar, accVar));
  return m.out();
}
// status: -1 no fix, 0 fix, 1 SBAS, 2 GBAS (RTK)
export function encNavSatFix(stampNs, frame, status, lat, lon, alt, sigmaH, sigmaV) {
  const m = new Cdr(200);
  m.header(stampNs, frame);
  m.i8(status); m.u16(1 | 2 | 4 | 8);
  m.f64(lat); m.f64(lon); m.f64(alt);
  m.f64s(diag9(sigmaH * sigmaH, sigmaH * sigmaH, sigmaV * sigmaV)); m.uint8(2); // COVARIANCE_TYPE_DIAGONAL_KNOWN
  return m.out();
}
export function encOdometry(stampNs, frame, child, pos, quat, lin, ang) {
  const m = new Cdr(800);
  m.header(stampNs, frame); m.str(child);
  m.vec3(pos); m.quat(quat); m.f64s(new Array(36).fill(0));
  m.vec3(lin); m.vec3(ang); m.f64s(new Array(36).fill(0));
  return m.out();
}
export function encTFMessage(transforms) { // [{ns, parent, child, t:[x,y,z], q:[x,y,z,w]}]
  const m = new Cdr(400);
  m.u32(transforms.length);
  for (const tf of transforms) { m.header(tf.ns, tf.parent); m.str(tf.child); m.vec3(tf.t); m.quat(tf.q); }
  return m.out();
}
export function encDiagnosticArray(stampNs, statuses) { // [{level, name, message, hw, values:[[k,v]]}]
  const m = new Cdr(400);
  m.header(stampNs, "");
  m.u32(statuses.length);
  for (const s of statuses) {
    m.uint8(s.level); m.str(s.name); m.str(s.message); m.str(s.hw);
    m.u32(s.values.length); for (const [k, v] of s.values) { m.str(k); m.str(v); }
  }
  return m.out();
}

// ---------------------------------------------------------------- message definitions (ros2msg)
const SEP = "\n================================================================================\nMSG: ";
const D = {
  "builtin_interfaces/Time": "int32 sec\nuint32 nanosec",
  "std_msgs/Header": "builtin_interfaces/Time stamp\nstring frame_id",
  "sensor_msgs/PointField": "uint8 INT8=1\nuint8 UINT8=2\nuint8 INT16=3\nuint8 UINT16=4\nuint8 INT32=5\nuint8 UINT32=6\nuint8 FLOAT32=7\nuint8 FLOAT64=8\nstring name\nuint32 offset\nuint8 datatype\nuint32 count",
  "geometry_msgs/Quaternion": "float64 x 0\nfloat64 y 0\nfloat64 z 0\nfloat64 w 1",
  "geometry_msgs/Vector3": "float64 x\nfloat64 y\nfloat64 z",
  "geometry_msgs/Point": "float64 x\nfloat64 y\nfloat64 z",
  "geometry_msgs/Pose": "Point position\nQuaternion orientation",
  "geometry_msgs/PoseWithCovariance": "Pose pose\nfloat64[36] covariance",
  "geometry_msgs/Twist": "Vector3 linear\nVector3 angular",
  "geometry_msgs/TwistWithCovariance": "Twist twist\nfloat64[36] covariance",
  "geometry_msgs/Transform": "Vector3 translation\nQuaternion rotation",
  "geometry_msgs/TransformStamped": "std_msgs/Header header\nstring child_frame_id\nTransform transform",
  "sensor_msgs/NavSatStatus": "int8 STATUS_NO_FIX=-1\nint8 STATUS_FIX=0\nint8 STATUS_SBAS_FIX=1\nint8 STATUS_GBAS_FIX=2\nint8 status\nuint16 SERVICE_GPS=1\nuint16 SERVICE_GLONASS=2\nuint16 SERVICE_COMPASS=4\nuint16 SERVICE_GALILEO=8\nuint16 service",
  "diagnostic_msgs/KeyValue": "string key\nstring value",
  "diagnostic_msgs/DiagnosticStatus": "byte OK=0\nbyte WARN=1\nbyte ERROR=2\nbyte STALE=3\nbyte level\nstring name\nstring message\nstring hardware_id\nKeyValue[] values",
};
const TOP = {
  "sensor_msgs/msg/PointCloud2": ["std_msgs/Header header\nuint32 height\nuint32 width\nPointField[] fields\nbool is_bigendian\nuint32 point_step\nuint32 row_step\nuint8[] data\nbool is_dense",
    ["std_msgs/Header", "builtin_interfaces/Time", "sensor_msgs/PointField"]],
  "sensor_msgs/msg/Imu": ["std_msgs/Header header\ngeometry_msgs/Quaternion orientation\nfloat64[9] orientation_covariance\ngeometry_msgs/Vector3 angular_velocity\nfloat64[9] angular_velocity_covariance\ngeometry_msgs/Vector3 linear_acceleration\nfloat64[9] linear_acceleration_covariance",
    ["std_msgs/Header", "builtin_interfaces/Time", "geometry_msgs/Quaternion", "geometry_msgs/Vector3"]],
  "sensor_msgs/msg/NavSatFix": ["uint8 COVARIANCE_TYPE_UNKNOWN=0\nuint8 COVARIANCE_TYPE_APPROXIMATED=1\nuint8 COVARIANCE_TYPE_DIAGONAL_KNOWN=2\nuint8 COVARIANCE_TYPE_KNOWN=3\nstd_msgs/Header header\nNavSatStatus status\nfloat64 latitude\nfloat64 longitude\nfloat64 altitude\nfloat64[9] position_covariance\nuint8 position_covariance_type",
    ["std_msgs/Header", "builtin_interfaces/Time", "sensor_msgs/NavSatStatus"]],
  "nav_msgs/msg/Odometry": ["std_msgs/Header header\nstring child_frame_id\ngeometry_msgs/PoseWithCovariance pose\ngeometry_msgs/TwistWithCovariance twist",
    ["std_msgs/Header", "builtin_interfaces/Time", "geometry_msgs/PoseWithCovariance", "geometry_msgs/Pose", "geometry_msgs/Point", "geometry_msgs/Quaternion", "geometry_msgs/TwistWithCovariance", "geometry_msgs/Twist", "geometry_msgs/Vector3"]],
  "tf2_msgs/msg/TFMessage": ["geometry_msgs/TransformStamped[] transforms",
    ["geometry_msgs/TransformStamped", "std_msgs/Header", "builtin_interfaces/Time", "geometry_msgs/Transform", "geometry_msgs/Vector3", "geometry_msgs/Quaternion"]],
  "diagnostic_msgs/msg/DiagnosticArray": ["std_msgs/Header header\ndiagnostic_msgs/DiagnosticStatus[] status",
    ["std_msgs/Header", "builtin_interfaces/Time", "diagnostic_msgs/DiagnosticStatus", "diagnostic_msgs/KeyValue"]],
};
export function msgDefinition(type) {
  const [main, deps] = TOP[type];
  return main + deps.map(d => SEP + d + "\n" + D[d]).join("");
}

// ---------------------------------------------------------------- MCAP writer
const MAGIC = Uint8Array.of(0x89, 0x4d, 0x43, 0x41, 0x50, 0x30, 0x0d, 0x0a);
const OP = { HEADER: 1, FOOTER: 2, SCHEMA: 3, CHANNEL: 4, MESSAGE: 5, CHUNK: 6, MESSAGE_INDEX: 7, CHUNK_INDEX: 8, STATISTICS: 0x0b, DATA_END: 0x0f };
function rec(buf, op, body) { buf.u8w(op); buf.u64w(body.length); buf.bytes(body); }
function str(b, s) { const e = enc.encode(s); b.u32w(e.length); b.bytes(e); }

export class McapWriter {
  constructor(chunkSize = 4 << 20) {
    this.parts = []; this.size = 0; this.chunkSize = chunkSize;
    this.schemas = []; this.channels = []; this.chunkIdx = [];
    this.stats = { count: 0, start: null, end: null, perChannel: new Map() };
    this.seq = new Map(); this.newChunk();
    const h = new Buf(64); h.bytes(MAGIC);
    const body = new Buf(64); str(body, "ros2"); str(body, "locabox-rig-sim"); rec(h, OP.HEADER, body.out());
    this.emit(h.out());
  }
  emit(u8) { this.parts.push(u8); this.size += u8.length; }
  newChunk() { this.chunk = new Buf(1 << 20); this.cStart = null; this.cEnd = null; this.cIndex = new Map(); }
  schemaRecord(s) { const b = new Buf(256); b.u16w(s.id); str(b, s.name); str(b, "ros2msg"); const d = enc.encode(s.def); b.u32w(d.length); b.bytes(d); return b.out(); }
  channelRecord(c) {
    const b = new Buf(256); b.u16w(c.id); b.u16w(c.schemaId); str(b, c.topic); str(b, "cdr");
    const m = new Buf(256); for (const [k, v] of Object.entries(c.meta)) { str(m, k); str(m, v); }
    b.u32w(m.n); b.bytes(m.out()); return b.out();
  }
  addChannel(topic, type, meta = {}) {
    let s = this.schemas.find(x => x.name === type);
    if (!s) { s = { id: this.schemas.length + 1, name: type, def: msgDefinition(type) }; this.schemas.push(s); rec(this.chunk, OP.SCHEMA, this.schemaRecord(s)); }
    const c = { id: this.channels.length, schemaId: s.id, topic, meta }; this.channels.push(c);
    rec(this.chunk, OP.CHANNEL, this.channelRecord(c));
    return c.id;
  }
  write(channelId, logTimeNs, data) {
    const t = typeof logTimeNs === "bigint" ? logTimeNs : BigInt(Math.round(logTimeNs));
    const seq = (this.seq.get(channelId) || 0) + 1; this.seq.set(channelId, seq);
    const off = this.chunk.n;
    const b = new Buf(22 + data.length); b.u16w(channelId); b.u32w(seq); b.u64w(t); b.u64w(t); b.bytes(data);
    rec(this.chunk, OP.MESSAGE, b.out());
    if (!this.cIndex.has(channelId)) this.cIndex.set(channelId, []);
    this.cIndex.get(channelId).push([t, BigInt(off)]);
    if (this.cStart === null || t < this.cStart) this.cStart = t;
    if (this.cEnd === null || t > this.cEnd) this.cEnd = t;
    const S = this.stats; S.count++; S.perChannel.set(channelId, (S.perChannel.get(channelId) || 0n) + 1n);
    if (S.start === null || t < S.start) S.start = t; if (S.end === null || t > S.end) S.end = t;
    if (this.chunk.n >= this.chunkSize) this.flushChunk();
  }
  flushChunk() {
    if (this.chunk.n === 0) return;
    const records = this.chunk.out();
    const body = new Buf(records.length + 64);
    body.u64w(this.cStart ?? 0n); body.u64w(this.cEnd ?? 0n); body.u64w(records.length); body.u32w(0); str(body, "");
    body.u64w(records.length); body.bytes(records);
    const chunkStart = BigInt(this.size);
    const cb = new Buf(body.n + 16); rec(cb, OP.CHUNK, body.out()); this.emit(cb.out());
    const chunkLen = BigInt(cb.n);
    const idxStart = BigInt(this.size), offsets = new Map();
    const ib = new Buf(4096);
    for (const [ch, entries] of [...this.cIndex.entries()].sort((a, b) => a[0] - b[0])) {
      offsets.set(ch, BigInt(this.size) + BigInt(ib.n));
      const m = new Buf(16 + entries.length * 16); m.u16w(ch); m.u32w(entries.length * 16);
      for (const [t, o] of entries) { m.u64w(t); m.u64w(o); }
      rec(ib, OP.MESSAGE_INDEX, m.out());
    }
    this.emit(ib.out());
    this.chunkIdx.push({ start: this.cStart ?? 0n, end: this.cEnd ?? 0n, chunkStart, chunkLen, offsets, idxLen: BigInt(ib.n), size: BigInt(records.length) });
    this.newChunk();
  }
  finish() {
    this.flushChunk();
    const tail = new Buf(4096);
    rec(tail, OP.DATA_END, Uint8Array.of(0, 0, 0, 0));
    const summaryStart = BigInt(this.size + tail.n);
    for (const s of this.schemas) rec(tail, OP.SCHEMA, this.schemaRecord(s));
    for (const c of this.channels) rec(tail, OP.CHANNEL, this.channelRecord(c));
    for (const ci of this.chunkIdx) {
      const b = new Buf(128);
      b.u64w(ci.start); b.u64w(ci.end); b.u64w(ci.chunkStart); b.u64w(ci.chunkLen);
      b.u32w(ci.offsets.size * 10); for (const [ch, o] of ci.offsets) { b.u16w(ch); b.u64w(o); }
      b.u64w(ci.idxLen); str(b, ""); b.u64w(ci.size); b.u64w(ci.size);
      rec(tail, OP.CHUNK_INDEX, b.out());
    }
    const S = this.stats, st = new Buf(128);
    st.u64w(S.count); st.u16w(this.schemas.length); st.u32w(this.channels.length); st.u32w(0); st.u32w(0); st.u32w(this.chunkIdx.length);
    st.u64w(S.start ?? 0n); st.u64w(S.end ?? 0n);
    st.u32w(S.perChannel.size * 10); for (const [ch, n] of S.perChannel) { st.u16w(ch); st.u64w(n); }
    rec(tail, OP.STATISTICS, st.out());
    const f = new Buf(32); f.u64w(summaryStart); f.u64w(0); f.u32w(0);
    rec(tail, OP.FOOTER, f.out());
    tail.bytes(MAGIC);
    this.emit(tail.out());
    return new Blob(this.parts, { type: "application/octet-stream" });
  }
}
