// curl noise particles for jit.gl.mesh
// outlet 0 -> mesh A, outlet 1 -> mesh B
// bang = one frame, drive with [metro 33]
//
// messages:
//   tilt x y          -1..1
//   shake a           0..1
//   mode 0/1          0 = curl flow, tilt is wind   1 = tilt drift
//   count n           number of particles
//   nscale, speed, timespeed    flow field settings
//   wind v            mode 0 push at full tilt
//   push v            mode 1 accel at full tilt
//   trail f           streak length in frames, 0 = points
//   edge 0/1          0 = respawn, 1 = wrap
//   life n            max age in frames, 0 = off
//   flowangle deg     0 = along contours, 90 = down the slope
//   joy x y, joydead v, colorreset
//   hue, huegap, alpha, shakehue, tilthue, huecycle
//   kick v, kdecay v
//   bulkmode 1        faster matrix fill
//   reset

autowatch = 1;
inlets = 1;
outlets = 2;

var W = 1080, H = 1080;
var OFFSET = 0.05;
var NSCALE = 0.003;
var SPEED = 2;
var TIMESPEED = 0.002;

var WIND = 2;
var KICK = 15;
var KDECAY = 0.93;
var DAMP = 0.98;
var PUSH = 0.2;

var N = 1000;
var nA = 0, nB = 0;
var matA = new JitterMatrix(3, "float32", 1);
var matB = new JitterMatrix(3, "float32", 1);

var px = [], py = [], vx = [], vy = [];
var tx = [], ty = [], age = [], span = [];
var bufA = [], bufB = [];
var bulk = 0;

var TR = 0;      // 1 / trail length, 0 = no trails
var EDGE = 0;
var LIFE = 0;

var curMode = 0;
var tiltX = 0, tiltY = 0, tgtX = 0, tgtY = 0;
var time = 0;

var COSA = 1, SINA = 0, FLOW_ANGLE = 0;

// color stuff
var HUE0 = 195 / 360;
var HUE_GAP = 60 / 360;
var ALPHA = 0.55;
var JOY_DEAD = 0.5;
var hueA = HUE0;
var SHAKE_HUE = 40;
var TILT_HUE = 0;
var TILT_DEAD = 0.15;
var HUE_DPS = 0;


// simplex noise (standard 3d version)
var grad3 = [[1,1,0],[-1,1,0],[1,-1,0],[-1,-1,0],[1,0,1],[-1,0,1],
             [1,0,-1],[-1,0,-1],[0,1,1],[0,-1,1],[0,1,-1],[0,-1,-1]];
var perm = [], permMod12 = [];

(function () {
    var p = [], i, j, t, seed = 7;
    for (i = 0; i < 256; i++) p[i] = i;
    for (i = 255; i > 0; i--) {
        seed = (seed * 1664525 + 1013904223) % 4294967296;
        j = Math.floor((seed / 4294967296) * (i + 1));
        t = p[i]; p[i] = p[j]; p[j] = t;
    }
    for (i = 0; i < 512; i++) {
        perm[i] = p[i & 255];
        permMod12[i] = perm[i] % 12;
    }
})();

var F3 = 1 / 3, G3 = 1 / 6;

function noise3(xin, yin, zin) {
    var n0, n1, n2, n3, g, t;
    var s = (xin + yin + zin) * F3;
    var i = Math.floor(xin + s), j = Math.floor(yin + s), k = Math.floor(zin + s);
    var t0 = (i + j + k) * G3;
    var x0 = xin - (i - t0), y0 = yin - (j - t0), z0 = zin - (k - t0);
    var i1, j1, k1, i2, j2, k2;

    if (x0 >= y0) {
        if (y0 >= z0)      { i1=1; j1=0; k1=0; i2=1; j2=1; k2=0; }
        else if (x0 >= z0) { i1=1; j1=0; k1=0; i2=1; j2=0; k2=1; }
        else               { i1=0; j1=0; k1=1; i2=1; j2=0; k2=1; }
    } else {
        if (y0 < z0)       { i1=0; j1=0; k1=1; i2=0; j2=1; k2=1; }
        else if (x0 < z0)  { i1=0; j1=1; k1=0; i2=0; j2=1; k2=1; }
        else               { i1=0; j1=1; k1=0; i2=1; j2=1; k2=0; }
    }

    var x1 = x0 - i1 + G3,   y1 = y0 - j1 + G3,   z1 = z0 - k1 + G3;
    var x2 = x0 - i2 + 2*G3, y2 = y0 - j2 + 2*G3, z2 = z0 - k2 + 2*G3;
    var x3 = x0 - 1 + 3*G3,  y3 = y0 - 1 + 3*G3,  z3 = z0 - 1 + 3*G3;
    var ii = i & 255, jj = j & 255, kk = k & 255;

    t = 0.6 - x0*x0 - y0*y0 - z0*z0;
    if (t < 0) n0 = 0;
    else { g = grad3[permMod12[ii + perm[jj + perm[kk]]]]; t *= t; n0 = t*t*(g[0]*x0 + g[1]*y0 + g[2]*z0); }

    t = 0.6 - x1*x1 - y1*y1 - z1*z1;
    if (t < 0) n1 = 0;
    else { g = grad3[permMod12[ii+i1 + perm[jj+j1 + perm[kk+k1]]]]; t *= t; n1 = t*t*(g[0]*x1 + g[1]*y1 + g[2]*z1); }

    t = 0.6 - x2*x2 - y2*y2 - z2*z2;
    if (t < 0) n2 = 0;
    else { g = grad3[permMod12[ii+i2 + perm[jj+j2 + perm[kk+k2]]]]; t *= t; n2 = t*t*(g[0]*x2 + g[1]*y2 + g[2]*z2); }

    t = 0.6 - x3*x3 - y3*y3 - z3*z3;
    if (t < 0) n3 = 0;
    else { g = grad3[permMod12[ii+1 + perm[jj+1 + perm[kk+1]]]]; t *= t; n3 = t*t*(g[0]*x3 + g[1]*y3 + g[2]*z3); }

    return 32 * (n0 + n1 + n2 + n3);
}

// curl of the noise field, result goes in cdx/cdy
var cdx = 0, cdy = 0;
function curl(x, y, t) {
    var up    = noise3(x, y + OFFSET, t);
    var down  = noise3(x, y - OFFSET, t);
    var right = noise3(x + OFFSET, y, t);
    var left  = noise3(x - OFFSET, y, t);
    cdx = (up - down) / (2 * OFFSET);
    cdy = (left - right) / (2 * OFFSET);
}


// particle setup
function respawn(i) {
    px[i] = Math.random() * W;
    py[i] = Math.random() * H;
    tx[i] = px[i];
    ty[i] = py[i];
    age[i] = 0;
    span[i] = LIFE * (0.5 + Math.random());
}

// trails need 2 verts per particle (lines), points need 1
function layout() {
    var m = TR > 0 ? 2 : 1;
    nA = Math.ceil(N / 2);
    nB = N - nA;
    matA.dim = [Math.max(1, nA * m)];
    matB.dim = [Math.max(1, nB * m)];
    bufA = [];
    bufB = [];
}

function reset() {
    for (var i = 0; i < N; i++) {
        respawn(i);
        vx[i] = 0;
        vy[i] = 0;
    }
    layout();
}
reset();


// max messages
function msg_int(v) { }
function msg_float(v) { }

function tilt(x, y) { tgtX = x; tgtY = y; }
function mode(m) { curMode = m ? 1 : 0; }
function count(n) { N = Math.max(2, Math.floor(n)); reset(); }

function shake(a) {
    var i, ang, k = KICK * a;
    for (i = 0; i < N; i++) {
        ang = Math.random() * 2 * Math.PI;
        vx[i] += Math.cos(ang) * k * (0.5 + Math.random());
        vy[i] += Math.sin(ang) * k * (0.5 + Math.random());
    }
    if (SHAKE_HUE !== 0) {
        hueA = ((hueA + SHAKE_HUE / 360) % 1 + 1) % 1;
        sendColors();
    }
}

function trail(f) {
    f = Math.max(0, f);
    TR = f > 0 ? 1 / f : 0;
    for (var i = 0; i < N; i++) { tx[i] = px[i]; ty[i] = py[i]; }
    layout();
    outlet(0, "draw_mode", TR > 0 ? "lines" : "points");
    outlet(1, "draw_mode", TR > 0 ? "lines" : "points");
}

function edge(m) { EDGE = m ? 1 : 0; }

function life(n) {
    LIFE = Math.max(0, n);
    for (var i = 0; i < N; i++) {
        age[i] = 0;
        span[i] = LIFE * (0.5 + Math.random());
    }
}

function flowangle(deg) {
    FLOW_ANGLE = deg;
    COSA = Math.cos(deg * Math.PI / 180);
    SINA = Math.sin(deg * Math.PI / 180);
}

function nscale(v) { NSCALE = v; }
function speed(v) { SPEED = v; }
function timespeed(v) { TIMESPEED = v; }
function wind(v) { WIND = v; }
function push(v) { PUSH = v; }
function kick(v) { KICK = v; }
function kdecay(v) { KDECAY = Math.max(0, Math.min(0.999, v)); }

function bulkmode(v) {
    if (v && typeof matA.copyarraytomatrix !== "function") {
        post("no copyarraytomatrix in this version of max, using setcell1d\n");
        bulk = 0;
        return;
    }
    bulk = v ? 1 : 0;
}


// color
function hsv2rgb(h, s, v) {
    var i, f, p, q, t;
    h = ((h % 1) + 1) % 1;
    i = Math.floor(h * 6);
    f = h * 6 - i;
    p = v * (1 - s);
    q = v * (1 - f * s);
    t = v * (1 - (1 - f) * s);
    switch (i % 6) {
        case 0: return [v, t, p];
        case 1: return [q, v, p];
        case 2: return [p, v, t];
        case 3: return [p, q, v];
        case 4: return [t, p, v];
        default: return [v, p, q];
    }
}

function sendColors() {
    var a = hsv2rgb(hueA, 1, 1);
    var b = hsv2rgb(hueA + HUE_GAP, 1, 1);
    outlet(0, "color", a[0], a[1], a[2], ALPHA);
    outlet(1, "color", b[0], b[1], b[2], ALPHA);
}

// joystick angle picks the hue, inside the deadzone it keeps the old color
function joy(x, y) {
    var mag = Math.sqrt(x * x + y * y);
    if (mag < JOY_DEAD) return;
    hueA = (Math.atan2(y, x) / (2 * Math.PI) + 1) % 1;
    sendColors();
}

function joydead(v) { JOY_DEAD = v; }
function colorreset() { hueA = HUE0; sendColors(); }
function hue(deg) { hueA = ((deg / 360) % 1 + 1) % 1; sendColors(); }
function huegap(deg) { HUE_GAP = deg / 360; sendColors(); }
function alpha(v) { ALPHA = Math.max(0, Math.min(1, v)); sendColors(); }
function shakehue(d) { SHAKE_HUE = d; }
function tilthue(v) { TILT_HUE = v ? 1 : 0; }
function huecycle(dps) { HUE_DPS = dps; }   // assumes ~60fps


// one frame
function bang() {
    var i, mag, dx, dy, wx, wy, rx, ry;
    var tw = 0, th = 0;
    var hueChanged = false;
    var tm, target, dh;

    // smooth the tilt a bit so sensor jitter doesn't show
    tiltX += (tgtX - tiltX) * 0.2;
    tiltY += (tgtY - tiltY) * 0.2;
    time += TIMESPEED;

    if (HUE_DPS !== 0) {
        hueA = ((hueA + HUE_DPS / 360 / 60) % 1 + 1) % 1;
        hueChanged = true;
    }
    if (TILT_HUE) {
        tm = Math.sqrt(tiltX * tiltX + tiltY * tiltY);
        if (tm > TILT_DEAD) {
            target = (Math.atan2(tiltY, tiltX) / (2 * Math.PI) + 1) % 1;
            dh = target - hueA;
            // go the short way around the hue wheel
            if (dh > 0.5) dh -= 1;
            else if (dh < -0.5) dh += 1;
            hueA = ((hueA + dh * 0.1) % 1 + 1) % 1;
            hueChanged = true;
        }
    }
    if (hueChanged) sendColors();

    for (i = 0; i < N; i++) {
        if (curMode === 0) {
            curl(px[i] * NSCALE, py[i] * NSCALE, time);

            if (FLOW_ANGLE !== 0) {
                rx = cdx * COSA - cdy * SINA;
                ry = cdx * SINA + cdy * COSA;
                cdx = rx;
                cdy = ry;
            }

            mag = Math.sqrt(cdx * cdx + cdy * cdy);
            if (mag > 0) { dx = cdx / mag; dy = cdy / mag; }
            else { dx = 0; dy = 0; }

            vx[i] *= KDECAY;
            vy[i] *= KDECAY;
            px[i] += dx * SPEED + tiltX * WIND + vx[i];
            py[i] += dy * SPEED - tiltY * WIND + vy[i];   // canvas y is flipped
        } else {
            vx[i] = vx[i] * DAMP + tiltX * PUSH;
            vy[i] = vy[i] * DAMP - tiltY * PUSH;
            px[i] += vx[i];
            py[i] += vy[i];
        }

        // off screen
        if (px[i] < 0 || px[i] > W || py[i] < 0 || py[i] > H) {
            if (EDGE === 1) {
                if (px[i] < 0) px[i] += W;
                else if (px[i] > W) px[i] -= W;
                if (py[i] < 0) py[i] += H;
                else if (py[i] > H) py[i] -= H;
                tx[i] = px[i];
                ty[i] = py[i];
            } else {
                respawn(i);
            }
        }

        // old particles get respawned so they don't pile up on loops
        age[i]++;
        if (LIFE > 0 && age[i] > span[i]) respawn(i);

        // tail follows the head
        if (TR > 0) {
            tx[i] += (px[i] - tx[i]) * TR;
            ty[i] += (py[i] - ty[i]) * TR;
        }

        // pixels -> -1..1
        wx = px[i] / (W / 2) - 1;
        wy = 1 - py[i] / (H / 2);
        if (TR > 0) {
            tw = tx[i] / (W / 2) - 1;
            th = 1 - ty[i] / (H / 2);
        }

        if (i < nA) write(matA, bufA, i, wx, wy, tw, th);
        else write(matB, bufB, i - nA, wx, wy, tw, th);
    }

    if (bulk) {
        matA.copyarraytomatrix(bufA);
        matB.copyarraytomatrix(bufB);
    }

    outlet(1, "jit_matrix", matB.name);
    outlet(0, "jit_matrix", matA.name);
}

// put one particle in its matrix (tail vertex first when trails are on)
function write(mat, buf, j, wx, wy, tw, th) {
    var k;
    if (TR > 0) {
        if (bulk) {
            k = j * 6;
            buf[k] = tw;     buf[k + 1] = th;     buf[k + 2] = 0;
            buf[k + 3] = wx; buf[k + 4] = wy;     buf[k + 5] = 0;
        } else {
            mat.setcell1d(j * 2, tw, th, 0);
            mat.setcell1d(j * 2 + 1, wx, wy, 0);
        }
    } else if (bulk) {
        k = j * 3;
        buf[k] = wx; buf[k + 1] = wy; buf[k + 2] = 0;
    } else {
        mat.setcell1d(j, wx, wy, 0);
    }
}
