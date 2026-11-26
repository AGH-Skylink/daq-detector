"""Oscilloscope window for daq_term (key `o`): the last frames of the USB stream, M1..M6 at 48 kHz, one trace per mic.

Runs matplotlib in a separate process, so the terminal UI and the stream reader are not slowed down; daq_term sends
the newest samples about 10 times a second through a queue (old views are dropped when the window is busy).

Keys in the window:
  + / -   longer / shorter time base (2.7 ms .. 170 ms)
  t       trigger on/off (rising edge of the loudest mic at 50 % of its peak, placed at 20 % of the screen;
          off = free running, newest samples at the right edge)
  a       y scale: common for all mics (compare levels) / each mic fitted to its own signal
  space   freeze / run
Needs matplotlib (py -m pip install matplotlib).
"""
import multiprocessing as mp
import queue

import numpy as np

SPANS = (128, 256, 512, 1024, 2048, 4096, 8192)   # frames on screen
RING_FRAMES = 2 * SPANS[-1]                        # what daq_term keeps for the scope


def _run(q, rate, channels):
    import matplotlib
    import matplotlib.pyplot as plt

    state = {"span": 3, "trigger": True, "common": True, "frozen": False, "data": None}
    fig, axes = plt.subplots(channels, 1, sharex=True, figsize=(10, 8))
    fig.canvas.manager.set_window_title("daq-detector scope")
    lines, labels = [], []
    for c, ax in enumerate(axes):
        (ln,) = ax.plot([], [], lw=0.8)
        lines.append(ln)
        ax.set_ylabel(f"M{c + 1}", rotation=0, labelpad=18)
        ax.grid(True, alpha=0.3)
        labels.append(ax.text(0.995, 0.92, "", transform=ax.transAxes, ha="right", va="top", fontsize=8,
                              family="monospace"))
    axes[-1].set_xlabel("ms")
    title = fig.suptitle("")

    def on_key(ev):
        if ev.key in ("+", "="):
            state["span"] = min(state["span"] + 1, len(SPANS) - 1)
        elif ev.key == "-":
            state["span"] = max(state["span"] - 1, 0)
        elif ev.key == "t":
            state["trigger"] = not state["trigger"]
        elif ev.key == "a":
            state["common"] = not state["common"]
        elif ev.key == " ":
            state["frozen"] = not state["frozen"]

    fig.canvas.mpl_connect("key_press_event", on_key)
    plt.show(block=False)

    while plt.fignum_exists(fig.number):
        try:
            item = q.get_nowait()
            while True:                            # keep only the newest view
                try:
                    item = q.get_nowait()
                except queue.Empty:
                    break
            if item is None:
                break
            if not state["frozen"]:
                state["data"] = item
        except queue.Empty:
            pass
        if state["data"] is not None:
            first_frame, x = state["data"]          # x: (frames, channels) int16, newest last
            span = SPANS[state["span"]]
            x = x.astype(np.float32)
            x -= x.mean(axis=0)                     # AC: the DC offset is printed instead
            dc = state["data"][1].mean(axis=0)
            start = len(x) - span
            trig = ""
            if state["trigger"]:
                c = int(np.argmax(np.abs(x[-span * 2:]).max(axis=0)))
                ref = x[:, c]
                level = 0.5 * np.abs(ref[-span * 2:]).max()
                pre = int(0.2 * span)
                lo, hi = len(x) - 2 * span + pre, len(x) - span + pre      # trigger point keeps a full span after it
                idx = np.nonzero((ref[lo:hi - 1] < level) & (ref[lo + 1:hi] >= level))[0]
                if len(idx) and level > 0:
                    start = lo + 1 + int(idx[-1]) - pre
                    trig = f"trigger M{c + 1}"
                else:
                    trig = "trigger: none (free run)"
            seg = x[start:start + span]
            t = np.arange(span) / rate * 1e3
            peak = np.abs(seg).max(axis=0) + 1.0
            common = peak.max()
            for c in range(channels):
                lines[c].set_data(t, seg[:, c])
                lim = common if state["common"] else peak[c]
                axes[c].set_ylim(-1.1 * lim, 1.1 * lim)
                rms = float(np.sqrt(np.mean(seg[:, c] ** 2)))
                db = 20 * np.log10(rms / 32768 + 1e-12)
                labels[c].set_text(f"rms {db:6.1f} dBFS  peak {int(peak[c]) - 1:6d}  DC {dc[c]:7.0f}")
            axes[-1].set_xlim(0, t[-1])
            title.set_text(f"frame {first_frame + start}   {span / rate * 1e3:.1f} ms   {trig}   "
                           f"y: {'common' if state['common'] else 'per mic'}"
                           f"{'   FROZEN' if state['frozen'] else ''}   keys: + - t a space")
        fig.canvas.draw_idle()
        fig.canvas.flush_events()
        plt.pause(0.05)
    plt.close("all")


class Scope:
    """Owned by daq_term: keeps the newest RING_FRAMES frames and feeds the window process."""

    def __init__(self, rate, channels):
        self.rate, self.channels = rate, channels
        self.ring = np.zeros((RING_FRAMES, channels), dtype=np.int16)
        self.pos = 0                 # next write index
        self.frames = 0              # frames written in total
        self.q = mp.Queue(maxsize=2)
        self.proc = mp.Process(target=_run, args=(self.q, rate, channels), daemon=True)
        self.proc.start()

    def alive(self):
        return self.proc.is_alive()

    def add(self, pcm):
        """pcm: (frames, channels) int16, called by the stream reader for every packet."""
        n = len(pcm)
        end = self.pos + n
        if end <= RING_FRAMES:
            self.ring[self.pos:end] = pcm
        else:
            k = RING_FRAMES - self.pos
            self.ring[self.pos:] = pcm[:k]
            self.ring[:n - k] = pcm[k:]
        self.pos = end % RING_FRAMES
        self.frames += n

    def push(self, first_frame_of_next):
        """Sends the ring (oldest first) to the window; first_frame_of_next = capture index after the newest frame."""
        if self.frames < RING_FRAMES:
            return
        x = np.concatenate([self.ring[self.pos:], self.ring[:self.pos]])
        try:
            self.q.put_nowait((first_frame_of_next - RING_FRAMES, x))
        except queue.Full:
            pass

    def close(self):
        try:
            self.q.put_nowait(None)
        except queue.Full:
            pass
        self.proc.join(timeout=2)
        if self.proc.is_alive():
            self.proc.terminate()
