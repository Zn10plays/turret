// Reads the server's MJPEG stream and draws it on a canvas.
//
// Not an <img>: browsers do not reliably end the connection of an <img> that
// was taken away. The leftovers use up the server's limit of streams per
// computer, and then every new one stays black. This one really ends, and it
// knows when a picture has arrived and why there is none.

// The server closes an older stream with the same id, whatever became of it.
const PAGE = Math.random().toString(36).slice(2, 12);

const END_OF_HEAD = [13, 10, 13, 10];

function indexOf(bytes, pattern, end) {
  outer: for (let i = 0; i + pattern.length <= end; i += 1) {
    for (let k = 0; k < pattern.length; k += 1) if (bytes[i + k] !== pattern[k]) continue outer;
    return i;
  }
  return -1;
}

// Splits "--frame CRLF headers CRLF CRLF image CRLF" parts by Content-Length.
export class PartReader {
  #buffer = new Uint8Array(256 * 1024);
  #size = 0;
  // Returns the pictures completed by this chunk: {bytes, note}. The note is what
  // the server says about it (docs/api.md), or null.
  push(chunk) {
    if (this.#size + chunk.length > this.#buffer.length) {
      const bigger = new Uint8Array(Math.max(this.#buffer.length * 2, this.#size + chunk.length));
      bigger.set(this.#buffer.subarray(0, this.#size));
      this.#buffer = bigger;
    }
    this.#buffer.set(chunk, this.#size);
    this.#size += chunk.length;
    const images = [];
    for (;;) {
      const head = indexOf(this.#buffer, END_OF_HEAD, Math.min(this.#size, 1024));
      if (head < 0) {
        if (this.#size >= 1024) throw new Error('the video stream is damaged');
        return images;
      }
      const text = new TextDecoder().decode(this.#buffer.subarray(0, head));
      const length = Number(/content-length: *(\d+)/i.exec(text)?.[1]);
      if (!(length > 0)) throw new Error('the video stream is damaged');
      const start = head + END_OF_HEAD.length;
      if (this.#size < start + length) return images;
      let note = null;
      try { note = JSON.parse(/x-frame: *(.+)/i.exec(text)?.[1] ?? 'null'); } catch { /* a picture without one */ }
      images.push({ bytes: this.#buffer.slice(start, start + length), note });
      this.#buffer.copyWithin(0, start + length, this.#size);
      this.#size -= start + length;
    }
  }
}

// onFrame(note) after each picture drawn; onEnd(reason) once, unless closed.
export function openMjpeg(camera, { onFrame, onEnd }) {
  const node = document.createElement('canvas');
  node.width = node.height = 1;
  node.setAttribute('role', 'img');
  node.setAttribute('aria-label', `Live view, ${camera} camera`);
  const abort = new AbortController();
  const ink = node.getContext('2d', { alpha: false });

  async function draw({ bytes, note }) {
    const picture = await createImageBitmap(new Blob([bytes], { type: 'image/jpeg' }));
    if (!abort.signal.aborted) {
      if (node.width !== picture.width || node.height !== picture.height) {
        node.width = picture.width;
        node.height = picture.height;
      }
      ink.drawImage(picture, 0, 0);
      onFrame(note);
    }
    picture.close();
  }

  async function run() {
    const r = await fetch(`/stream/${encodeURIComponent(camera)}?viewer=${PAGE}`, { signal: abort.signal, cache: 'no-store' });
    if (!r.ok) {
      const body = await r.json().catch(() => null);
      throw new Error(body?.error || `server answered ${r.status}`);
    }
    const reader = r.body.getReader();
    const parts = new PartReader();
    for (;;) {
      const { done, value } = await reader.read();
      if (done) throw new Error('the video stream ended');
      // Only the newest counts. Waiting for it slows down reading, and the
      // server then skips pictures instead of sending old ones.
      const newest = parts.push(value).pop();
      if (newest) await draw(newest);
    }
  }
  run().catch((e) => {
    if (abort.signal.aborted) return;
    abort.abort();              // also ends the connection after a damaged picture
    onEnd(e instanceof TypeError ? 'no connection' : e.message);
  });
  return { node, close() { abort.abort(); node.remove(); } };
}
