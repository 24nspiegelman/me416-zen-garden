// Convert the Onshape STEP export into the compact mesh embedded in ../index.html.
//
//   cd web/tools && npm install && node step_to_mesh.js "<path to .step>"
//
// Writes machine_mesh.txt (base64 of gzipped binary) and patches it into ../index.html
// between the MESH-BEGIN / MESH-END markers. Positions are int16 in units of 0.01 mm
// (the CAD frame: z up, origin on the stepper axis at the base floor).
//
// Binary layout, little-endian:
//   u16 partCount, then per part:
//     u8 nameLen, name (utf8), u8 r, u8 g, u8 b, u32 vertCount, u32 indexCount,
//     i16 xyz * vertCount, (u16 or u32) * indexCount   (u32 when vertCount > 65535)
const fs = require('fs'), path = require('path'), zlib = require('zlib');
const occt = require('occt-import-js');
const SKIP = new Set(['REF_steel_ball_10mm_52100_part']);   // drawn as a sphere instead

(async () => {
  const src = process.argv[2];
  if (!src) { console.error('usage: node step_to_mesh.js <file.step>'); process.exit(1); }
  const o = await occt();
  const r = o.ReadStepFile(new Uint8Array(fs.readFileSync(src)), {
    linearUnit: 'millimeter', linearDeflectionType: 'bounding_box_ratio',
    linearDeflection: 0.004, angularDeflection: 1.0,
  });
  if (!r.success) throw new Error('STEP read failed');
  const chunks = [], u16 = n => { const b = Buffer.alloc(2); b.writeUInt16LE(n); chunks.push(b); };
  const parts = r.meshes.filter(m => !SKIP.has(m.name));
  u16(parts.length);
  let tris = 0;
  for (const m of parts) {
    const name = Buffer.from(m.name.replace(/_part$/, ''), 'utf8');
    const p = m.attributes.position.array, idx = m.index.array, nv = p.length / 3;
    const c = (m.color || [0.8, 0.8, 0.8]).map(x => Math.round(x * 255));
    const h = Buffer.alloc(1 + name.length + 3 + 8);
    let o2 = h.writeUInt8(name.length, 0); name.copy(h, o2); o2 += name.length;
    c.forEach(v => { o2 = h.writeUInt8(v, o2); });
    o2 = h.writeUInt32LE(nv, o2); h.writeUInt32LE(idx.length, o2); chunks.push(h);
    const v = Buffer.alloc(nv * 6);
    for (let i = 0; i < p.length; i++) v.writeInt16LE(Math.round(p[i] * 100), i * 2);
    chunks.push(v);
    const big = nv > 65535, ib = Buffer.alloc(idx.length * (big ? 4 : 2));
    idx.forEach((x, i) => big ? ib.writeUInt32LE(x, i * 4) : ib.writeUInt16LE(x, i * 2));
    chunks.push(ib); tris += idx.length / 3;
  }
  const raw = Buffer.concat(chunks), gz = zlib.gzipSync(raw, { level: 9 }), b64 = gz.toString('base64');
  fs.writeFileSync(path.join(__dirname, 'machine_mesh.txt'), b64);
  const html = path.join(__dirname, '..', 'index.html');
  if (fs.existsSync(html)) {
    const t = fs.readFileSync(html, 'utf8');
    const re = /(<script type="application\/octet-stream" id="mesh">)[^<]*(<\/script>)/;
    if (re.test(t)) { fs.writeFileSync(html, t.replace(re, (_, a, b) => a + b64 + b)); console.log('patched index.html'); }
  }
  console.log(`${parts.length} parts, ${tris} triangles, raw ${raw.length} B, gz+b64 ${b64.length} B`);
})();
