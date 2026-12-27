// =====================================================================
//  Worker pools (workers from Blob URLs: works from file:// without a server)
// =====================================================================
export function workerFromSource(src) {
  const url = URL.createObjectURL(new Blob([src], { type: "text/javascript" }));
  return new Worker(url);
}

// n workers, a queue; init(worker) is called for every new worker (e.g. to post the files)
export class Pool {
  constructor(src, n, init) {
    this.src = src; this.n = n; this.init = init;
    this.idle = []; this.all = []; this.queue = []; this.seq = 0; this.pending = new Map();
    for (let i = 0; i < n; i++) this.spawn();
  }
  spawn() {
    const w = workerFromSource(this.src);
    w.onmessage = (ev) => this.done(w, ev.data);
    w.onerror = (ev) => this.done(w, { id: w.job, ok: false, error: ev.message || "worker error" });
    if (this.init) this.init(w);
    this.all.push(w);
    this.idle.push(w);
  }
  run(msg, transfer = [], front = false) {      // front: ahead of the queued jobs
    return new Promise((resolve, reject) => {
      const id = ++this.seq;
      this.pending.set(id, { resolve, reject });
      this.queue[front ? "unshift" : "push"]({ msg: { ...msg, id }, transfer });
      this.pump();
    });
  }
  pump() {
    while (this.idle.length && this.queue.length) {
      const w = this.idle.pop(), j = this.queue.shift();
      w.job = j.msg.id;
      w.postMessage(j.msg, j.transfer);
    }
  }
  done(w, data) {
    const p = this.pending.get(data.id);
    this.pending.delete(data.id);
    w.job = null;
    this.idle.push(w);
    if (p) data.ok ? p.resolve(data) : p.reject(Object.assign(new Error(data.error), { data }));
    this.pump();
  }
  // drop queued jobs and restart busy workers (their jobs reject)
  cancel() {
    for (const j of this.queue) { const p = this.pending.get(j.msg.id); this.pending.delete(j.msg.id); p?.reject(new Error("cancelled")); }
    this.queue = [];
    for (const w of this.all) if (w.job) {
      const p = this.pending.get(w.job); this.pending.delete(w.job); p?.reject(new Error("cancelled"));
      w.terminate();
      this.all = this.all.filter((x) => x !== w);
      this.idle = this.idle.filter((x) => x !== w);
      this.spawn();
    }
  }
  get busy() { return this.all.length - this.idle.length + this.queue.length; }
  terminate() { for (const w of this.all) w.terminate(); this.all = []; this.idle = []; }
}
