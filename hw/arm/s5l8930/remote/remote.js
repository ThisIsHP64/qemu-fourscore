// fourscore web remote page: shows the phone's screen and turns touches and buttons into messages.
// the access code comes in the link's fragment, which the browser never sends in a request; the page
// hands it over as the first websocket message instead.
"use strict";

(function () {
  const MSG_TOUCH = 1, MSG_BUTTON = 2, MSG_ROTATE = 3, MSG_ACK = 4;
  const TOUCH_UP = 0, TOUCH_DOWN = 1, TOUCH_MOVE = 2;
  const OUT_FRAME = 1, OUT_READY = 2;
  // close codes the server uses to say why it ended the session
  const CLOSE_BAD_CODE = 4001, CLOSE_REPLACED = 4002;

  const stage = document.getElementById("stage");
  const canvas = document.getElementById("screen");
  const ctx = canvas.getContext("2d");
  const statusEl = document.getElementById("status");
  const followBtn = document.getElementById("follow");

  const code = new URLSearchParams(location.hash.slice(1)).get("k") || "";

  let ws = null;
  let live = false;
  let retryMs = 1000;
  let retryTimer = 0;
  let stopped = false;
  // the last picture, kept so a resize can redraw without waiting for the next one
  let picture = null;
  let panelW = 640, panelH = 960, rotation = 0;
  // where the turned picture sits inside the canvas, in css pixels
  let view = { x: 0, y: 0, w: 0, h: 0 };
  let finger = null;
  let follow = true;

  function setStatus(text, tappable) {
    statusEl.textContent = text;
    statusEl.classList.toggle("tappable", !!tappable);
  }

  function send(bytes) {
    if (ws && live && ws.readyState === WebSocket.OPEN) {
      ws.send(bytes);
    }
  }

  // drops the session on purpose; a later connect starts afresh
  function stop(text) {
    stopped = true;
    clearTimeout(retryTimer);
    setStatus(text, true);
  }

  function connect() {
    clearTimeout(retryTimer);
    stopped = false;
    if (!code) {
      stop("This link has no access code. Scan the QR code shown on the computer.");
      return;
    }
    setStatus(picture ? "" : "Connecting...");
    ws = new WebSocket("ws://" + location.host + "/ws");
    ws.binaryType = "arraybuffer";
    ws.onopen = function () {
      ws.send(code);
    };
    ws.onmessage = function (ev) {
      if (!(ev.data instanceof ArrayBuffer) || ev.data.byteLength < 1) {
        return;
      }
      const bytes = new Uint8Array(ev.data);
      if (bytes[0] === OUT_READY) {
        live = true;
        retryMs = 1000;
        if (!picture) {
          setStatus("Waiting for the screen...");
        }
        if (follow) {
          followPhone();
        }
      } else if (bytes[0] === OUT_FRAME && bytes.length > 6) {
        onFrame(bytes);
      }
    };
    ws.onclose = function (ev) {
      const wasLive = live;
      live = false;
      ws = null;
      liftFinger();
      if (ev.code === CLOSE_BAD_CODE) {
        stop("This link's access code is no longer valid. Scan the QR code on the computer again.");
      } else if (ev.code === CLOSE_REPLACED) {
        stop("Another device took over the remote. Tap here to take it back.");
      } else if (!stopped) {
        setStatus(wasLive ? "Connection lost, reconnecting..." : "Cannot reach the phone, retrying...");
        retryTimer = setTimeout(connect, retryMs);
        retryMs = Math.min(retryMs * 2, 5000);
      }
    };
  }

  statusEl.addEventListener("click", function () {
    if (stopped) {
      connect();
    }
  });

  // pictures decode off the main thread where the browser can, then the server hears it may send more
  function onFrame(bytes) {
    const rot = (bytes[1] & 3) * 90;
    const w = bytes[2] | (bytes[3] << 8);
    const h = bytes[4] | (bytes[5] << 8);
    const blob = new Blob([bytes.subarray(6)], { type: "image/jpeg" });

    decode(blob).then(function (img) {
      if (picture && picture.close) {
        picture.close();
      }
      picture = img;
      if (rot !== rotation || w !== panelW || h !== panelH) {
        panelW = w;
        panelH = h;
        rotation = rot;
        layout();
      }
      if (statusEl.textContent && !stopped) {
        setStatus("");
      }
      draw();
    }).catch(function () {
      // a picture that does not decode is skipped; the next one replaces it anyway
    }).then(function () {
      send(new Uint8Array([MSG_ACK]));
    });
  }

  function decode(blob) {
    if (window.createImageBitmap) {
      return createImageBitmap(blob);
    }
    return new Promise(function (resolve, reject) {
      const url = URL.createObjectURL(blob);
      const img = new Image();
      img.onload = function () { URL.revokeObjectURL(url); resolve(img); };
      img.onerror = function () { URL.revokeObjectURL(url); reject(new Error("decode")); };
      img.src = url;
    });
  }

  // sizes the canvas to the stage and fits the turned picture in it, as large as it goes
  function layout() {
    const dpr = window.devicePixelRatio || 1;
    const sw = stage.clientWidth, sh = stage.clientHeight;
    const sideways = rotation === 90 || rotation === 270;
    const pw = sideways ? panelH : panelW, ph = sideways ? panelW : panelH;
    const scale = Math.min(sw / pw, sh / ph);
    const w = Math.max(1, Math.floor(pw * scale)), h = Math.max(1, Math.floor(ph * scale));

    view = { x: Math.floor((sw - w) / 2), y: Math.floor((sh - h) / 2), w: w, h: h };
    canvas.style.left = view.x + "px";
    canvas.style.top = view.y + "px";
    canvas.style.width = w + "px";
    canvas.style.height = h + "px";
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
    draw();
  }

  // draws the upright panel turned clockwise by the device rotation, as the computer's window shows it
  function draw() {
    if (!picture) {
      return;
    }
    const cw = canvas.width, ch = canvas.height;
    const sideways = rotation === 90 || rotation === 270;

    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.imageSmoothingEnabled = true;
    ctx.translate(cw / 2, ch / 2);
    ctx.rotate(rotation * Math.PI / 180);
    if (sideways) {
      ctx.drawImage(picture, -ch / 2, -cw / 2, ch, cw);
    } else {
      ctx.drawImage(picture, -cw / 2, -ch / 2, cw, ch);
    }
  }

  // a point on the canvas back to the upright panel pixel under it
  function panelPoint(ev) {
    const r = canvas.getBoundingClientRect();
    const nu = Math.min(Math.max((ev.clientX - r.left) / r.width, 0), 1);
    const nv = Math.min(Math.max((ev.clientY - r.top) / r.height, 0), 1);
    let x, y;

    switch (rotation) {
    case 90:  x = nv;     y = 1 - nu; break;
    case 180: x = 1 - nu; y = 1 - nv; break;
    case 270: x = 1 - nv; y = nu;     break;
    default:  x = nu;     y = nv;     break;
    }
    return {
      x: Math.min(Math.floor(x * panelW), panelW - 1),
      y: Math.min(Math.floor(y * panelH), panelH - 1),
    };
  }

  function touchMessage(phase, p) {
    return new Uint8Array([MSG_TOUCH, phase, p.x & 255, p.x >> 8, p.y & 255, p.y >> 8]);
  }

  function liftFinger() {
    if (finger !== null) {
      finger = null;
      send(touchMessage(TOUCH_UP, { x: 0, y: 0 }));
    }
  }

  // the panel has one finger, so only the first pointer down drives it until it lifts
  canvas.addEventListener("pointerdown", function (ev) {
    ev.preventDefault();
    askFullscreen();
    if (finger !== null) {
      return;
    }
    finger = ev.pointerId;
    canvas.setPointerCapture(ev.pointerId);
    send(touchMessage(TOUCH_DOWN, panelPoint(ev)));
  });
  canvas.addEventListener("pointermove", function (ev) {
    if (ev.pointerId !== finger) {
      return;
    }
    ev.preventDefault();
    send(touchMessage(TOUCH_MOVE, panelPoint(ev)));
  });
  function pointerEnd(ev) {
    if (ev.pointerId !== finger) {
      return;
    }
    ev.preventDefault();
    finger = null;
    send(touchMessage(TOUCH_UP, panelPoint(ev)));
  }
  canvas.addEventListener("pointerup", pointerEnd);
  canvas.addEventListener("pointercancel", pointerEnd);
  canvas.addEventListener("contextmenu", function (ev) { ev.preventDefault(); });

  // hardware buttons follow the finger on them: down while held, up when it lifts or slides off
  document.querySelectorAll("button[data-button]").forEach(function (btn) {
    const n = Number(btn.dataset.button);
    let held = null;

    function release(ev) {
      if (held === null || (ev && ev.pointerId !== held)) {
        return;
      }
      held = null;
      btn.classList.remove("held");
      send(new Uint8Array([MSG_BUTTON, n, 0]));
    }
    btn.addEventListener("pointerdown", function (ev) {
      ev.preventDefault();
      askFullscreen();
      if (held !== null) {
        return;
      }
      held = ev.pointerId;
      btn.classList.add("held");
      send(new Uint8Array([MSG_BUTTON, n, 1]));
    });
    btn.addEventListener("pointerup", release);
    btn.addEventListener("pointercancel", release);
    btn.addEventListener("pointerleave", release);
    btn.addEventListener("contextmenu", function (ev) { ev.preventDefault(); });
  });

  function sendRotation(degrees) {
    send(new Uint8Array([MSG_ROTATE, (degrees / 90) & 3]));
  }

  document.getElementById("rotate").addEventListener("click", function () {
    setFollow(false);
    sendRotation((rotation + 90) % 360);
  });

  function setFollow(on) {
    follow = on;
    followBtn.setAttribute("aria-pressed", on ? "true" : "false");
    if (on) {
      followPhone();
    }
  }

  followBtn.addEventListener("click", function () {
    setFollow(!follow);
  });

  // the phone in hand turned counter clockwise by angle is the emulated phone turned the same way
  function followPhone() {
    let angle = 0;

    if (window.screen && screen.orientation && typeof screen.orientation.angle === "number") {
      angle = screen.orientation.angle;
    } else if (typeof window.orientation === "number") {
      angle = window.orientation;
    }
    angle = ((angle % 360) + 360) % 360;
    sendRotation((360 - angle) % 360);
  }

  function onOrientation() {
    if (follow) {
      followPhone();
    }
    layout();
  }
  if (window.screen && screen.orientation && screen.orientation.addEventListener) {
    screen.orientation.addEventListener("change", onOrientation);
  } else {
    window.addEventListener("orientationchange", onOrientation);
  }
  window.addEventListener("resize", layout);

  let fullscreenAsked = false;
  function askFullscreen() {
    const el = document.documentElement;
    if (fullscreenAsked || document.fullscreenElement || !el.requestFullscreen) {
      return;
    }
    fullscreenAsked = true;
    el.requestFullscreen({ navigationUI: "hide" }).catch(function () {});
  }

  // a phone that slept drops its socket without a close; on wake it reconnects at once
  document.addEventListener("visibilitychange", function () {
    if (document.visibilityState === "visible" && !ws && !stopped) {
      retryMs = 1000;
      connect();
    }
  });

  layout();
  connect();
})();
