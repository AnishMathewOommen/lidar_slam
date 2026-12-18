// Fast LiDAR scans joined into 0.1 s ones, as RKO-LIO expects them (slam_worker.js). A Livox MID-360
// can publish 50 or 100 scans a second of a few thousand points each; the odometry, tuned for
// 10 Hz sweeps, registers each alone and drifts (a 94 s office walk came out 448 m long). Clouds
// whose per-point time counts nanoseconds from their header stamp (uint32 offset_time, Livox's
// driver, or t, Ouster's) are joined in order until they cover 0.1 s: the points' times are moved
// onto the first cloud's stamp, the clouds' bytes put one after another. A cloud that covers more
// than 30 ms by itself (an ordinary 10 or 20 Hz sweep) passes at once, so such bags go through as
// before; so do clouds of any other time field, and a cloud whose fields differ from the ones held.
// bag_doctor.js says so for a LiDAR faster than 30 Hz with such a time field.
//
//   const m = ScanMerge.merger(0.1);
//   m.push(cloud) -> [clouds ready]   cloud: { sec, nsec, width, height: 1, pointStep, data, fieldsJson, parts? }
//   m.flush()     -> [the clouds held]
//   ScanMerge.relativeTime(fields) -> the per-point time field to shift, or null
/* exported ScanMerge */
const ScanMerge = (() => {
  const UINT32 = 6;
  const NAMES = ['offset_time', 't'];
  const ALONE = 0.031;  // s, covered by one cloud: an ordinary sweep (10, 20 Hz), not joined

  function relativeTime(fields) {
    return fields.find((f) => NAMES.includes(f.name) && f.datatype === UINT32 && (f.count || 1) === 1) || null;
  }

  // The times of a cloud's points (uint32 ns at field.offset), as the largest one, in seconds.
  function span(cloud, field) {
    const view = new DataView(cloud.data.buffer, cloud.data.byteOffset, cloud.data.byteLength);
    let most = 0;
    for (let i = 0, at = field.offset; i < cloud.width; i++, at += cloud.pointStep) most = Math.max(most, view.getUint32(at, true));
    return most * 1e-9;
  }

  function join(held, field) {
    if (held.length === 1) return held[0];
    const first = held[0];
    const width = held.reduce((n, c) => n + c.width, 0);
    const data = new Uint8Array(width * first.pointStep);
    const view = new DataView(data.buffer);
    let at = 0;
    for (const c of held) {
      data.set(c.data.subarray(0, c.width * c.pointStep), at);
      // ns from the first cloud's stamp; within the 0.1 s window, so uint32 holds it
      const shift = (c.sec - first.sec) * 1e9 + (c.nsec - first.nsec);
      if (shift) {
        for (let i = 0, p = at + field.offset; i < c.width; i++, p += first.pointStep) {
          view.setUint32(p, Math.min(0xffffffff, Math.max(0, view.getUint32(p, true) + shift)), true);
        }
      }
      at += c.width * first.pointStep;
    }
    return { ...first, width, height: 1, n: width, data, parts: held.reduce((n, c) => n + (c.parts || 1), 0) };
  }

  function merger(window = 0.1) {
    let held = [];
    let field = null;
    let end = 0;  // s from the first held cloud's stamp to the last held point
    const release = () => {
      const out = held.length ? [join(held, field)] : [];
      held = [];
      end = 0;
      return out;
    };
    return {
      push(cloud) {
        const time = relativeTime(JSON.parse(cloud.fieldsJson));
        const out = [];
        if (held.length && (!time || cloud.fieldsJson !== held[0].fieldsJson || cloud.pointStep !== held[0].pointStep)) out.push(...release());
        if (!time) return [...out, cloud];
        const own = span(cloud, time);
        if (!held.length && own >= ALONE) return [...out, cloud];
        if (!held.length) field = time;
        const from = held.length ? (cloud.sec - held[0].sec) + (cloud.nsec - held[0].nsec) * 1e-9 : 0;
        if (held.length && from + own > window * 1.2) out.push(...release());
        const start = held.length ? (cloud.sec - held[0].sec) + (cloud.nsec - held[0].nsec) * 1e-9 : 0;
        held.push(cloud);
        end = Math.max(end, start + own);
        // full once the clouds held cover the window
        if (end >= window * 0.95) out.push(...release());
        return out;
      },
      flush: release,
    };
  }

  return { merger, relativeTime };
})();

if (typeof module !== 'undefined') module.exports = ScanMerge;
