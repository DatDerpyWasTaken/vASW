"""The IR targeting camera: a window of its own, outside the simulator.

vASW starts this as a separate program (vASW --ir-camera PORT) and sends it the
aircraft, the weather and the ships many times a second over a local socket. It
draws the same ship models as the simulator, by how warm each part would be: decks
in the sun, funnels, engine rooms, wet hulls, and a sea that mirrors the cold sky
more or less with the slope of every wave. The picture is then made as a camera
makes it, with haze, blur, noise and automatic gain, white hot or black hot.

Axes are metres: x east, y up, z north, from the camera.
"""
import ctypes
import datetime
import json
import math
import os
import socket
import sys
import time
from threading import Thread

import numpy as np

import coast
import sea_radar
import ship_models
import wind_farms

EARTH_M = 6371000.0 * 7 / 6
WAVES = 26
WAKES = 10
VIEW = (960, 720)
WIDE_FOV, NARROW_FOV = 40.0, 0.4
LAND_HALF_M = 60000.0
GREEN = (120, 255, 140)
WHOLE = {("sea", "land"), ("screen", "heat"), ("paper", "page"), ("ship", "material")}  # the rest are fractions

COMMON = """#version 330 core
uniform vec4 waves[%d];   // kx, kz, phase, height
uniform float air, sea, sky_cold, haze, sea_rough;
uniform vec3 sun; uniform float sun_heat;
float hash(vec2 p) { vec3 q = fract(vec3(p.xyx) * 0.1031); q += dot(q, q.yzx + 33.33); return fract((q.x + q.y) * q.z); }
float smooth_noise(vec2 p) {
  vec2 i = floor(p), f = fract(p); f = f * f * (3.0 - 2.0 * f);
  return mix(mix(hash(i), hash(i + vec2(1, 0)), f.x), mix(hash(i + vec2(0, 1)), hash(i + vec2(1, 1)), f.x), f.y);
}
float sky(float up) { return air - sky_cold * pow(clamp(up, 0.0, 1.0), 0.45); }
float seen(float t, float away) { return mix(air - 0.3, t, exp(-away * haze)); }
""" % WAVES

FULL_VS = "#version 330 core\nout vec2 at; void main() { at = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2) * 2.0 - 1.0; gl_Position = vec4(at, 0, 1); }"

SEA_FS = COMMON + """
in vec2 at; out vec4 colour;
uniform vec3 right, up, ahead; uniform vec2 lens; uniform float height, pixel, far, wind, when;
uniform vec2 place;       // the camera on the Earth, kept small
uniform vec4 wake_a[%d];  // x, z, sin, cos of heading
uniform vec4 wake_b[%d];  // speed m/s, length, beam
uniform sampler2D land; uniform vec2 land_shift; uniform float land_heat;
void main() {
  vec3 ray = normalize(ahead + right * at.x * lens.x + up * at.y * lens.y);
  float flatness = dot(ray.xz, ray.xz), under = ray.y * ray.y - 2.0 * flatness * height / %.1f;
  gl_FragDepth = 1.0;
  if (ray.y >= 0.0 || under < 0.0) {
    float cloud = smooth_noise(vec2(atan(ray.x, ray.z) * 9.0, ray.y * 30.0)) * 2.0 + smooth_noise(vec2(atan(ray.x, ray.z) * 31.0, ray.y * 90.0));
    colour = vec4(sky(max(ray.y, 0.0)) + cloud * sky_cold * 0.05 * smoothstep(0.0, 0.1, ray.y), 0, 0, 1);
    return;
  }
  float t = 2.0 * height / (-ray.y + sqrt(under));
  float deeper = height + sea_rough * 1.6 + 0.2;
  gl_FragDepth = log2(1.0 + dot(ray, ahead) * t * deeper / height) / log2(1.0 + far);
  vec2 p = ray.xz * t;
  float foot = t * pixel, graze = max(-ray.y, 0.002);
  if (texture(land, (p - land_shift) / %.1f * 0.5 + 0.5).r > 0.5) {
    vec2 q = p + place;
    float g = smooth_noise(q / 300.0) + 0.6 * smooth_noise(q / 70.0) + 0.35 * smooth_noise(q / 14.0) * exp(-foot / 9.0);
    colour = vec4(seen(air + land_heat + (g - 1.0) * (1.5 + abs(land_heat) * 0.5), t), 0, 0, 1);
    return;
  }
  vec2 slope = vec2(0); float lost = 0.0, crest = 0.0;
  for (int i = 0; i < %d; i++) {
    vec4 w = waves[i];
    float k = length(w.xy), stretch = abs(dot(w.xy, normalize(ray.xz))) * foot / graze + k * foot;
    float keep = exp(-stretch * stretch * 0.12), a = dot(w.xy, p) + w.z;
    slope += w.xy * w.w * cos(a) * keep;
    crest += w.w * sin(a) * keep;
    lost += k * k * w.w * w.w * 0.5 * (1.0 - keep * keep);
  }
  vec2 q = p + place;
  vec3 n = normalize(vec3(-slope.x, 1.0, -slope.y));
  float face = clamp(dot(n, -ray), 0.0, 1.0);
  face = sqrt(face * face + lost * 0.6 + 0.0004);   // waves too small to see still tilt the surface
  float mirror = 0.01 + 0.99 * pow(1.0 - min(face, 1.0), 5.0);
  vec3 bounce = reflect(ray, n);
  float t_sea = sea + 0.12 * (smooth_noise(q * vec2(0.004, 0.011)) + smooth_noise(q * 0.03) - 1.0);
  float foam = smoothstep(6.0, 18.0, wind) * smoothstep(0.62, 0.95, smooth_noise(q * 0.16 + when * 0.12) * 0.6 + smooth_noise(q * 0.9) * 0.2 + 0.35 * crest / (sea_rough * 0.7 + 0.1));
  for (int i = 0; i < %d; i++) {
    float speed = wake_b[i].x; if (speed < 0.5) continue;
    vec2 d = p - wake_a[i].xy, h = wake_a[i].zw;
    float behind = -dot(d, h) - wake_b[i].y * 0.42, side = abs(dot(d, vec2(h.y, -h.x)));
    float bow = -dot(d, h) + wake_b[i].y * 0.48;
    if (behind > 0.0) {
      float wide = wake_b[i].z * (0.42 + 0.10 * sqrt(behind / wake_b[i].z)), old = exp(-behind / (speed * 150.0));
      float in_it = smoothstep(wide * 1.25, wide * 0.7, side) * old;
      t_sea -= 0.35 * in_it;                         // cooler water stirred up from below
      foam = max(foam, in_it * exp(-behind / (speed * 14.0)) * (0.45 + 0.55 * smooth_noise(q * 1.1)) * min(1.0, speed / 6.0));
      mirror *= 1.0 - 0.45 * in_it;
    }
    if (bow > 0.0) {
      float arm = abs(side - wake_b[i].z * 0.35 - bow * 0.32) / (0.8 + bow * 0.035);
      foam = max(foam, exp(-arm * arm) * exp(-bow / (speed * 16.0)) * 0.6 * min(1.0, speed / 8.0));
    }
  }
  float warm = mix(t_sea, sky(max(bounce.y, 0.02) + 0.35 * sqrt(lost)), mirror);
  warm = mix(warm, t_sea - 0.25, clamp(foam, 0.0, 1.0) * 0.85);
  colour = vec4(seen(warm, t), 0, 0, 1);
}
""" % (WAKES, WAKES, EARTH_M, LAND_HALF_M, WAVES, WAKES)

SHIP_VS = """#version 330 core
layout(location=0) in vec3 point; layout(location=1) in vec3 normal; layout(location=2) in float kind;
uniform mat3 turn; uniform vec3 offset; uniform vec3 right, up, ahead; uniform vec2 lens; uniform float far;
out vec3 world, n, body; flat out int k; out float w;
void main() {
  body = point; world = turn * point + offset;
  world.y -= dot(world.xz, world.xz) / %.1f;
  n = turn * normal; k = int(kind + 0.5); w = dot(world, ahead);
  gl_Position = vec4(dot(world, right) / lens.x, dot(world, up) / lens.y, 0.0, w);
}
""" % (2 * EARTH_M)

SHIP_FS = COMMON + """
in vec3 world, n, body; flat in int k; in float w; out vec4 colour;
uniform vec3 size; uniform vec4 funnel; uniform float running, height, far; uniform int material;  // 0 ship, 1 submarine, 2 turbine
void main() {
  float away = length(world), lift = 0.0;
  vec3 ray = world / away;
  for (int i = 0; i < 8; i++) lift += waves[i].w * sin(dot(waves[i].xy, world.xz) + waves[i].z);
  float over = world.y + height + dot(world.xz, world.xz) / %.1f - lift;
  if (over < 0.0) discard;
  gl_FragDepth = log2(1.0 + w) / log2(1.0 + far);
  vec3 m = normalize(n); if (dot(m, ray) > 0.0) m = -m;
  float t = air + 0.4 + sun_heat * (0.25 + max(dot(m, sun), 0.0)) - 0.05 * sky_cold * max(m.y, 0.0);
  t += (smooth_noise(body.xz * 0.35 + body.y * 0.8) - 0.5) * 0.7 + (hash(floor(vec2(body.z / 6.0, body.y / 3.0))) - 0.5) * 0.35;
  if (material == 0) {
    vec2 room = vec2((body.z / size.z + 0.22) / 0.13, (body.y - 0.12 * size.y) / (0.16 * size.y + 1.0));
    t += running * 3.5 * exp(-dot(room, room));
    if (body.y > size.y * 0.3 && abs(body.z) < size.z * 0.4) t += 1.2;          // heated rooms
    vec3 f = (body - funnel.xyz) / funnel.w;
    t += running * 45.0 * exp(-dot(f, f) * 1.6);
    if (k == 1) t += 10.0 + running * 40.0;
  } else if (material == 1) {
    t = mix(t, sea + 0.4, 0.7) + (k == 1 ? running * 30.0 : 0.0);
  } else if (k == 1) t += 3.0;
  if (k == 2) t = mix(t + 1.0, sky(max(reflect(ray, m).y, 0.05)), 0.35);
  t = mix(sea - 0.2, t, smoothstep(0.0, 0.5 + 0.03 * size.y, over));               // wet by the waves
  t = mix(t, sky(max(reflect(ray, m).y, 0.0)), 0.06 + 0.4 * pow(1.0 - abs(dot(m, ray)), 4.0));
  colour = vec4(seen(t, away), 0, 0, 1);
}
""" % (2 * EARTH_M)

SMOKE_VS = """#version 330 core
uniform vec4 puff; uniform vec3 right, up, ahead; uniform vec2 lens; uniform float far; out vec2 at; out float w;
void main() {
  at = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2) * 2.0 - 1.0;
  vec3 world = puff.xyz + (right * at.x + up * at.y) * puff.w; w = dot(world, ahead);
  gl_Position = vec4(dot(world, right) / lens.x, dot(world, up) / lens.y, 0.0, w);
}"""
SMOKE_FS = """#version 330 core
in vec2 at; in float w; out vec4 colour; uniform float heat, thick, far;
void main() { float r = dot(at, at); if (r > 1.0) discard; gl_FragDepth = log2(1.0 + w) / log2(1.0 + far); colour = vec4(heat, 0, 0, thick * exp(-3.0 * r) * (1.0 - r)); }"""

SCREEN_FS = """#version 330 core
in vec2 at; out vec4 colour; uniform sampler2D heat; uniform vec2 span; uniform float black, seed, grain; uniform vec2 size;
float hash(vec2 p) { vec3 q = fract(vec3(p.xyx) * 0.1031); q += dot(q, q.yzx + 33.33); return fract((q.x + q.y) * q.z); }
void main() {
  vec2 uv = at * 0.5 + 0.5, d = 1.0 / size; float t = 0.0;
  t += texture(heat, uv).r * 0.36;
  t += (texture(heat, uv + vec2(d.x, 0)).r + texture(heat, uv - vec2(d.x, 0)).r + texture(heat, uv + vec2(0, d.y)).r + texture(heat, uv - vec2(0, d.y)).r) * 0.11;
  t += (texture(heat, uv + d).r + texture(heat, uv - d).r + texture(heat, uv + vec2(d.x, -d.y)).r + texture(heat, uv - vec2(d.x, -d.y)).r) * 0.05;
  vec2 cell = floor(uv * size);
  t += (hash(cell + seed) + hash(cell * 1.7 + seed * 1.3) - 1.0) * grain + (hash(vec2(cell.x, 3.0)) - 0.5) * grain * 0.5;
  float v = clamp((t - span.x) / (span.y - span.x), 0.0, 1.0);
  v = mix(v, 1.0 - v, black);
  colour = vec4(vec3(0.03 + 0.95 * v), 1);
}"""
PAPER_FS = "#version 330 core\nin vec2 at; out vec4 colour; uniform sampler2D page; void main() { colour = texture(page, vec2(at.x * 0.5 + 0.5, 0.5 - at.y * 0.5)); }"


def sun_place(lat, lon, utc):
    """(east, up, north) towards the sun."""
    when = datetime.datetime.fromtimestamp(utc, datetime.timezone.utc)
    day = when.timetuple().tm_yday + (when.hour + when.minute / 60) / 24
    tilt = math.radians(-23.44) * math.cos(2 * math.pi * (day + 9.5) / 365.25)
    hour = math.radians(((when.hour + when.minute / 60 + when.second / 3600) - 12) * 15 + lon)
    la = math.radians(lat)
    return np.array([
        -math.cos(tilt) * math.sin(hour), math.sin(la) * math.sin(tilt) + math.cos(la) * math.cos(tilt) * math.cos(hour),
        math.cos(la) * math.sin(tilt) - math.sin(la) * math.cos(tilt) * math.cos(hour)])


def ship_waves(wind_ms, wind_from_deg):
    """The radar's swell, then ripples it is too coarse to see."""
    long = sea_radar.swell(wind_ms, wind_from_deg, 12)
    rng = np.random.default_rng(8)
    lengths = np.geomspace(max(1.5, 2 * math.pi / math.hypot(*long[-1, :2]) * 0.7), 0.35, WAVES - len(long))
    k = 2 * math.pi / lengths
    way = np.radians(wind_from_deg + 180 + rng.normal(0, 38, len(k)))
    size = (0.02 + 0.0045 * min(wind_ms, 18)) / k
    return np.concatenate([long, np.column_stack([k * np.sin(way), k * np.cos(way), np.sqrt(9.81 * k), size])])


def guess_funnel(mesh):
    """Where the exhaust probably is, and how big: named parts if the model has them, else the top of the works aft of the middle."""
    middle = mesh.points[mesh.triangles].mean(axis=1)
    hot = middle[mesh.kinds == ship_models.HOT]
    if len(hot):
        return np.array([*hot.mean(axis=0), 0.012 * mesh.length + 0.3])
    p = mesh.points[mesh.triangles]
    area = np.linalg.norm(np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]), axis=1)
    where = (middle[:, 2] - mesh.low[2]) / mesh.length
    pick = (where > 0.12) & (where < 0.5) & (middle[:, 1] > 0)
    if not pick.any():
        return np.array([0, mesh.height * 0.5, -0.2 * mesh.length, 0.02 * mesh.length])
    order = np.argsort(middle[pick, 1])
    total = np.cumsum(area[pick][order])
    top = middle[pick][order][min(np.searchsorted(total, 0.96 * total[-1]), len(order) - 1)]
    return np.array([0.0, top[1], top[2], 0.022 * mesh.length + 0.3])


class Picture:
    """Everything the graphics card does. Needs a current OpenGL 3.3 context."""

    def __init__(self, size=VIEW):
        import OpenGL
        OpenGL.USE_ACCELERATE = False  # it must match numpy's version, and is not needed
        from OpenGL import GL
        self.gl, self.size = GL, size
        self.programs = {name: self._program(*code) for name, code in {
            "sea": (FULL_VS, SEA_FS), "ship": (SHIP_VS, SHIP_FS), "smoke": (SMOKE_VS, SMOKE_FS), "screen": (FULL_VS, SCREEN_FS), "paper": (FULL_VS, PAPER_FS)}.items()}
        self.places = {}
        self.empty = GL.glGenVertexArrays(1)
        self.heat = self._texture(GL.GL_RGBA16F, *size, GL.GL_RGBA, GL.GL_FLOAT)
        self.depth = GL.glGenRenderbuffers(1)
        GL.glBindRenderbuffer(GL.GL_RENDERBUFFER, self.depth)
        GL.glRenderbufferStorage(GL.GL_RENDERBUFFER, GL.GL_DEPTH_COMPONENT32F, *size)
        self.frame = GL.glGenFramebuffers(1)
        GL.glBindFramebuffer(GL.GL_FRAMEBUFFER, self.frame)
        GL.glFramebufferTexture2D(GL.GL_FRAMEBUFFER, GL.GL_COLOR_ATTACHMENT0, GL.GL_TEXTURE_2D, self.heat, 0)
        GL.glFramebufferRenderbuffer(GL.GL_FRAMEBUFFER, GL.GL_DEPTH_ATTACHMENT, GL.GL_RENDERBUFFER, self.depth)
        if GL.glCheckFramebufferStatus(GL.GL_FRAMEBUFFER) != GL.GL_FRAMEBUFFER_COMPLETE:
            raise RuntimeError("the graphics card cannot draw to the camera's picture")
        self.page = self._texture(GL.GL_RGBA8, 4, 4, GL.GL_RGBA, GL.GL_UNSIGNED_BYTE)
        self.land = self._texture(GL.GL_R8, 4, 4, GL.GL_RED, GL.GL_UNSIGNED_BYTE)
        self.set_land(np.zeros((4, 4), np.uint8))
        self.models, self.span = {}, None
        self.funnels = {}

    def _program(self, vertex, fragment):
        GL = self.gl
        program = GL.glCreateProgram()
        for kind, code in ((GL.GL_VERTEX_SHADER, vertex), (GL.GL_FRAGMENT_SHADER, fragment)):
            shader = GL.glCreateShader(kind)
            GL.glShaderSource(shader, code)
            GL.glCompileShader(shader)
            if not GL.glGetShaderiv(shader, GL.GL_COMPILE_STATUS):
                raise RuntimeError(GL.glGetShaderInfoLog(shader))
            GL.glAttachShader(program, shader)
        GL.glLinkProgram(program)
        if not GL.glGetProgramiv(program, GL.GL_LINK_STATUS):
            raise RuntimeError(GL.glGetProgramInfoLog(program))
        return program

    def _texture(self, inner, wide, high, layout, kind):
        GL = self.gl
        name = GL.glGenTextures(1)
        GL.glBindTexture(GL.GL_TEXTURE_2D, name)
        GL.glTexImage2D(GL.GL_TEXTURE_2D, 0, inner, wide, high, 0, layout, kind, None)
        for key, value in ((GL.GL_TEXTURE_MIN_FILTER, GL.GL_LINEAR), (GL.GL_TEXTURE_MAG_FILTER, GL.GL_LINEAR),
                           (GL.GL_TEXTURE_WRAP_S, GL.GL_CLAMP_TO_EDGE), (GL.GL_TEXTURE_WRAP_T, GL.GL_CLAMP_TO_EDGE)):
            GL.glTexParameteri(GL.GL_TEXTURE_2D, key, value)
        return name

    def set_land(self, mask):
        """mask: rows from south to north, 255 for land."""
        GL = self.gl
        mask = np.ascontiguousarray(mask, np.uint8)
        GL.glBindTexture(GL.GL_TEXTURE_2D, self.land)
        GL.glPixelStorei(GL.GL_UNPACK_ALIGNMENT, 1)
        GL.glTexImage2D(GL.GL_TEXTURE_2D, 0, GL.GL_R8, mask.shape[1], mask.shape[0], 0, GL.GL_RED, GL.GL_UNSIGNED_BYTE, mask)

    def use(self, program, **values):
        GL = self.gl
        GL.glUseProgram(self.programs[program])
        self.current = program
        self.put(**values)

    def put(self, **values):
        GL = self.gl
        for name, value in values.items():
            key = (self.current, name)
            if key not in self.places:
                self.places[key] = GL.glGetUniformLocation(self.programs[self.current], name)
            at = self.places[key]
            if at < 0:
                continue
            if key in WHOLE:
                GL.glUniform1i(at, value)
            elif np.isscalar(value):
                GL.glUniform1f(at, float(value))
            else:
                value = np.ascontiguousarray(value, np.float32)
                if value.shape == (3, 3):
                    GL.glUniformMatrix3fv(at, 1, GL.GL_TRUE, value)
                elif value.ndim == 2:
                    GL.glUniform4fv(at, len(value), value)
                else:
                    (GL.glUniform2fv, GL.glUniform3fv, GL.glUniform4fv)[len(value) - 2](at, 1, value)

    def model(self, mesh):
        GL = self.gl
        if id(mesh) not in self.models:
            corners = mesh.points[mesh.triangles]
            normal = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
            normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-12)
            data = np.concatenate([corners, np.repeat(normal[:, None], 3, 1), np.repeat(mesh.kinds[:, None, None], 3, 1)], axis=2).astype(np.float32)
            array, buffer = GL.glGenVertexArrays(1), GL.glGenBuffers(1)
            GL.glBindVertexArray(array)
            GL.glBindBuffer(GL.GL_ARRAY_BUFFER, buffer)
            GL.glBufferData(GL.GL_ARRAY_BUFFER, data.nbytes, data, GL.GL_STATIC_DRAW)
            for index, (count, start) in enumerate(((3, 0), (3, 12), (1, 24))):
                GL.glEnableVertexAttribArray(index)
                GL.glVertexAttribPointer(index, count, GL.GL_FLOAT, False, 28, ctypes.c_void_p(start))
            self.models[id(mesh)] = (array, len(mesh.triangles) * 3, mesh)
            self.funnels[id(mesh)] = guess_funnel(mesh)
        return self.models[id(mesh)]

    def draw_heat(self, scene):
        """scene: see Camera.scene(). Fills the heat picture."""
        GL = self.gl
        GL.glBindFramebuffer(GL.GL_FRAMEBUFFER, self.frame)
        GL.glViewport(0, 0, *self.size)
        GL.glEnable(GL.GL_DEPTH_TEST)
        GL.glDepthFunc(GL.GL_LEQUAL)
        GL.glDisable(GL.GL_BLEND)
        GL.glClear(GL.GL_DEPTH_BUFFER_BIT)
        view = {name: scene[name] for name in ("right", "up", "ahead", "lens", "far")}
        world = {name: scene[name] for name in ("waves", "air", "sea", "sky_cold", "haze", "sea_rough", "sun", "sun_heat", "height")}
        GL.glActiveTexture(GL.GL_TEXTURE0)
        GL.glBindTexture(GL.GL_TEXTURE_2D, self.land)
        GL.glBindVertexArray(self.empty)
        self.use("sea", **view, **world, land=0, **{name: scene[name] for name in ("pixel", "wind", "when", "place", "wake_a", "wake_b", "land_shift", "land_heat")})
        GL.glDrawArrays(GL.GL_TRIANGLES, 0, 3)
        self.use("ship", **view, **world)
        for thing in scene["things"]:
            array, count, mesh = self.model(thing["mesh"])
            GL.glBindVertexArray(array)
            self.put(turn=thing["turn"], offset=thing["offset"], size=(mesh.beam, mesh.height, mesh.length), funnel=self.funnels[id(mesh)],
                     running=float(thing.get("running", 0)), material=int(thing.get("material", 0)))
            GL.glDrawArrays(GL.GL_TRIANGLES, 0, count)
        GL.glBindVertexArray(self.empty)
        GL.glEnable(GL.GL_BLEND)
        GL.glBlendFunc(GL.GL_SRC_ALPHA, GL.GL_ONE_MINUS_SRC_ALPHA)
        GL.glDepthMask(False)
        self.use("smoke", **view)
        for puff, heat, thick in scene["smoke"]:
            self.put(puff=puff, heat=heat, thick=thick)
            GL.glDrawArrays(GL.GL_TRIANGLES, 0, 3)
        GL.glDepthMask(True)
        GL.glDisable(GL.GL_BLEND)
        GL.glDisable(GL.GL_DEPTH_TEST)

    def set_gain(self, hold=False):
        """Automatic gain, from the picture itself."""
        GL = self.gl
        if hold and self.span is not None:
            return
        GL.glBindTexture(GL.GL_TEXTURE_2D, self.heat)
        GL.glGenerateMipmap(GL.GL_TEXTURE_2D)
        level = 4
        small = np.frombuffer(GL.glGetTexImage(GL.GL_TEXTURE_2D, level, GL.GL_RED, GL.GL_FLOAT), np.float32)
        small = small[np.isfinite(small)]
        low, middle, high = np.percentile(small, (1, 50, 99.6))
        low, high = max(low, middle - 9), min(high, middle + 11)
        spare = max(0.0, 2.6 - (high - low)) / 2
        wanted = np.array([low - spare - 0.12 * (high - low), high + spare + 0.12 * (high - low)])
        self.span = wanted if self.span is None else self.span + 0.2 * (wanted - self.span)

    def draw_screen(self, view, black_hot, seed, target=0):
        GL = self.gl
        GL.glBindFramebuffer(GL.GL_FRAMEBUFFER, target)
        GL.glViewport(*view)
        GL.glBindVertexArray(self.empty)
        GL.glBindTexture(GL.GL_TEXTURE_2D, self.heat)
        self.use("screen", heat=0, span=self.span, black=float(black_hot), seed=float(seed % 977), grain=0.045, size=self.size)
        GL.glDrawArrays(GL.GL_TRIANGLES, 0, 3)

    def draw_page(self, view, pixels, size):
        """Lettering over the picture."""
        GL = self.gl
        GL.glViewport(*view)
        GL.glBindTexture(GL.GL_TEXTURE_2D, self.page)
        if pixels is not None:
            GL.glTexImage2D(GL.GL_TEXTURE_2D, 0, GL.GL_RGBA8, *size, 0, GL.GL_RGBA, GL.GL_UNSIGNED_BYTE, pixels)
        GL.glEnable(GL.GL_BLEND)
        GL.glBlendFunc(GL.GL_SRC_ALPHA, GL.GL_ONE_MINUS_SRC_ALPHA)
        GL.glBindVertexArray(self.empty)
        self.use("paper", page=0)
        GL.glDrawArrays(GL.GL_TRIANGLES, 0, 3)
        GL.glDisable(GL.GL_BLEND)


def heading_turn(heading_deg, pitch=0.0, roll=0.0):
    """Turns a mesh (right, up, forward) to east, up, north."""
    h = math.radians(heading_deg)
    turn = np.array([[math.cos(h), 0, math.sin(h)], [0, 1, 0], [-math.sin(h), 0, math.cos(h)]])
    tip = np.array([[1, 0, 0], [0, math.cos(pitch), math.sin(pitch)], [0, -math.sin(pitch), math.cos(pitch)]])
    lean = np.array([[math.cos(roll), math.sin(roll), 0], [-math.sin(roll), math.cos(roll), 0], [0, 0, 1]])
    return turn @ tip @ lean


class Camera:
    """Where the camera is and looks, and what is out there."""

    def __init__(self, library):
        self.library = library
        self.state, self.got_at = None, 0.0
        self.azimuth, self.down, self.fov = 0.0, 5.0, 12.0
        self.mode, self.locked = "FREE", None  # FREE, POINT (lat, lon) or SHIP (id)
        self.black_hot = False
        self.waves_for, self.waves = None, None
        self.turbines, self.loading = {}, set()

    # --- from vASW ---
    def take(self, state, now=None):
        now = time.time() if now is None else now
        slew = state.get("slew")
        if slew and slew[0] != (self.state or {}).get("slew", [None])[0]:
            self.mode, self.locked = "POINT", (slew[1], slew[2])
            self.fov = min(self.fov, 4.0)
        if self.state is None and not slew:
            self.azimuth = float(state["hdg"])
        self.state, self.got_at = state, now

    def metres(self, lat, lon):
        s = self.state
        return (lon - s["lon"]) * 111195.0 * math.cos(math.radians(s["lat"])), (lat - s["lat"]) * 111195.0

    def height(self):
        return max(4.0, self.state["alt_m"])

    def ship_place(self, ship, now):
        """East and north, carried on from the last report."""
        x, z = self.metres(ship["lat"], ship["lon"])
        run = ship["kt"] * 0.514444 * min(5.0, max(0.0, now - self.got_at))
        h = math.radians(ship["hdg"])
        own = self.state.get("kt", 0) * 0.514444 * min(1.0, max(0.0, now - self.got_at))
        o = math.radians(self.state.get("track", self.state["hdg"]))
        return x + run * math.sin(h) - own * math.sin(o), z + run * math.cos(h) - own * math.cos(o)

    # --- pointing ---
    def aim(self, now):
        """Keep on the point or ship that is locked."""
        if self.mode == "SHIP":
            ship = next((ship for ship in self.state["ships"] if ship["id"] == self.locked), None)
            if ship is None:
                self.mode = "FREE"
                return
            x, z = self.ship_place(ship, now)
            mesh = self.mesh_for(ship)
            aim_up = mesh.height * 0.3 if mesh else 3.0
        elif self.mode == "POINT":
            x, z = self.metres(*self.locked)
            aim_up = 0.0
        else:
            return
        away = max(1.0, math.hypot(x, z))
        self.azimuth = math.degrees(math.atan2(x, z)) % 360
        self.down = math.degrees(math.atan2(self.height() - aim_up + away * away / (2 * EARTH_M), away))

    def look_point(self):
        """Slant range and (lat, lon) under the crosshair, or None above the horizon."""
        d, h = math.radians(self.down), self.height()
        under = math.sin(d) ** 2 - 2 * math.cos(d) ** 2 * h / EARTH_M
        if d <= 0 or under < 0:
            return None
        slant = 2 * h / (math.sin(d) + math.sqrt(under))
        x, z = (slant * math.cos(d) * f(math.radians(self.azimuth)) for f in (math.sin, math.cos))
        s = self.state
        return slant, (s["lat"] + z / 111195.0, s["lon"] + x / (111195.0 * math.cos(math.radians(s["lat"]))))

    def steer(self, right, up):
        """Move by a share of the picture."""
        self.mode, self.locked = "FREE", None
        self.azimuth = (self.azimuth + right * self.fov / max(0.2, math.cos(math.radians(self.down)))) % 360
        self.down = min(89.0, max(-10.0, self.down - up * self.fov * 0.75))

    def zoom(self, factor):
        self.fov = min(WIDE_FOV, max(NARROW_FOV, self.fov * factor))

    def track(self, now):
        """Lock the ship in the crosshair, or the place if there is none. Again lets go."""
        if self.mode != "FREE":
            self.mode, self.locked = "FREE", None
            return
        look = np.array(self.axes()[2])
        best = None
        for ship in self.state["ships"]:
            x, z = self.ship_place(ship, now)
            away = math.hypot(x, z, self.height())
            to = np.array([x, 4 - self.height() - away * away / (2 * EARTH_M), z]) / away
            off = math.degrees(math.acos(max(-1, min(1, float(look @ to)))))
            if off < max(self.fov * 0.06, math.degrees((mesh.length if (mesh := self.mesh_for(ship)) else 60) * 0.6 / away)) and away < math.sqrt(2 * EARTH_M * self.height()) + 25000:
                if best is None or off < best[0]:
                    best = (off, ship["id"])
        if best:
            self.mode, self.locked = "SHIP", best[1]
        elif self.look_point():
            self.mode, self.locked = "POINT", self.look_point()[1]

    def axes(self):
        a, d = math.radians(self.azimuth), math.radians(self.down)
        ahead = np.array([math.sin(a) * math.cos(d), -math.sin(d), math.cos(a) * math.cos(d)])
        right = np.array([math.cos(a), 0, -math.sin(a)])
        return right, np.array([math.sin(a) * math.sin(d), math.cos(d), math.cos(a) * math.sin(d)]), ahead

    # --- what there is to draw ---
    def mesh_for(self, ship):
        """The model, loaded in the background the first time. Until then, None."""
        key = (str(ship["model"] or "").strip().lower(), str(ship["kind"] or "").lower())
        if key in self.library.meshes:
            return self.library.meshes[key]
        if key not in self.loading:
            self.loading.add(key)
            Thread(target=self.library.get, args=key, daemon=True).start()
        return None

    def scene(self, now, wait=False):
        s = self.state
        self.aim(now)
        right, up, ahead = self.axes()
        lens = np.array([math.tan(math.radians(self.fov / 2)), math.tan(math.radians(self.fov / 2)) * VIEW[1] / VIEW[0]])
        height, wind = self.height(), max(0.5, s["wind_ms"])
        key = (round(wind * 2), round(s["wind_from"] / 5))
        if self.waves_for != key:
            self.waves_for, self.waves = key, ship_waves(wind, s["wind_from"])
        east, north = s["lon"] * 111195.0 * math.cos(math.radians(s["lat"])), s["lat"] * 111195.0
        when = s["utc"] + (now - self.got_at)
        w = self.waves
        phase = (w[:, 0] * east + w[:, 1] * north - w[:, 2] * (when % 86400)) % (2 * math.pi)
        waves = np.column_stack([w[:, 0], w[:, 1], phase, w[:, 3]])
        sun = sun_place(s["lat"], s["lon"], s["utc"])
        clear = 1.0 - 0.7 * s.get("cloud", 0.3)
        sun_heat = 11.0 * clear * max(0.0, sun[1]) ** 0.5
        see_m = max(300.0, s.get("vis_m", 30000))
        scene = {
            "right": right, "up": up, "ahead": ahead, "lens": lens, "far": 250000.0, "height": height, "pixel": 2 * lens[0] / VIEW[0],
            "waves": waves, "air": s["air_c"], "sea": s["sea_c"], "sky_cold": 45.0 * clear, "haze": 0.00004 + 1.3 / see_m + 0.0002 * s.get("rain", 0),
            "sea_rough": sea_radar.wave_height(wind) / 2, "sun": sun, "sun_heat": sun_heat, "wind": wind, "when": when % 3600,
            "place": (east % 20000.0, north % 20000.0), "land_shift": self.metres(*s.get("land_at", (s["lat"], s["lon"]))),
            "land_heat": 5.0 * sun_heat / 11.0 - 2.5, "things": [], "smoke": [], "wake_a": np.zeros((WAKES, 4)), "wake_b": np.zeros((WAKES, 4)),
        }
        look = np.array([math.sin(math.radians(self.azimuth)), math.cos(math.radians(self.azimuth))])
        edge = math.radians(self.fov * 0.75)
        horizon = math.sqrt(2 * EARTH_M * height) + math.sqrt(2 * EARTH_M * 60)

        def in_view(x, z, size):
            away = math.hypot(x, z)
            if away > horizon or away < 1:
                return away < 300
            if self.down > 60:
                return True
            off = abs((math.atan2(x, z) - math.atan2(*look) + math.pi) % (2 * math.pi) - math.pi)
            return off < edge / math.cos(math.radians(self.down)) + math.atan2(size, away)

        blow = np.array([-math.sin(math.radians(s["wind_from"])), -math.cos(math.radians(s["wind_from"]))]) * wind
        wakes = []
        for ship in s["ships"]:
            x, z = self.ship_place(ship, now)
            if not in_view(x, z, 600):
                continue
            mesh = self.library.get(ship["model"], ship["kind"]) if wait else self.mesh_for(ship)
            if mesh is None:
                continue
            h = math.radians(ship["hdg"])
            forward, side = np.array([math.sin(h), math.cos(h)]), np.array([math.cos(h), -math.sin(h)])
            below = ship["kind"] == "mast"
            heave = pitch = roll = 0.0
            for kx, kz, ph, size in waves[:12]:  # waves longer than the ship lift it; shorter ones do not
                along, over = kx * forward[0] + kz * forward[1], kx * side[0] + kz * side[1]
                a = kx * x + kz * z + ph
                soft = math.exp(-(along * mesh.length / 5) ** 2 - (over * mesh.beam / 4) ** 2)
                heave += size * soft * math.sin(a)
                pitch += size * soft * along * math.cos(a)
                roll += size * soft * over * math.cos(a)
            if below:
                heave = pitch = roll = 0.0
            speed = ship["kt"] * 0.514444
            sub = ship["kind"] in ("submarine", "mast")
            turn = heading_turn(ship["hdg"], pitch, -roll)
            offset = np.array([x, heave - height, z])
            running = 0.0 if ship["kind"] == "submarine" else min(1.0, 0.35 + speed / 8)
            scene["things"].append({"mesh": mesh, "turn": turn, "offset": offset, "running": running, "material": 1 if sub else 0})
            wakes.append((math.hypot(x, z), x, z, h, speed, mesh.length, mesh.beam))
            if not sub and mesh.length > 9:
                stack = guess_funnel(mesh) if id(mesh) not in self.turbines else self.turbines[id(mesh)]
                self.turbines[id(mesh)] = stack
                start = turn @ stack[:3] + offset
                drift = blow - forward * speed
                for index in range(12):
                    age = (index + (when * 1.6) % 1) * 0.6
                    size = max(stack[3] * (0.6 + 0.9 * age ** 0.7), min(1.0, age) * 0.45 * math.hypot(*drift))
                    rise = 5.0 * (1 - math.exp(-age / 2.5)) * (1 + stack[3] / 3)
                    puff = (start[0] + drift[0] * age, start[1] + rise - math.hypot(x, z) ** 2 / (2 * EARTH_M), start[2] + drift[1] * age, size * 1.6)
                    scene["smoke"].append((puff, s["air_c"] + 26.0 * running * math.exp(-age / 1.6), 0.4 * math.exp(-age / 2.6)))
        wakes.sort()
        for index, (_, x, z, h, speed, length, beam) in enumerate(wakes[:WAKES]):
            scene["wake_a"][index] = (x, z, math.sin(h), math.cos(h))
            scene["wake_b"][index] = (speed, length, beam, 0)
        for x, z, tip, rotor in wind_farms.near(s["lat"], s["lon"], min(horizon, 45000.0), 700):
            if not in_view(x, z, rotor):
                continue
            key = (round(tip / 10) * 10, round(rotor / 10) * 10)
            if key not in self.turbines:
                self.turbines[key] = ship_models.turbine_parts(*key)
            tower, blades, hub, front = self.turbines[key]
            turn = heading_turn(s["wind_from"])
            scene["things"].append({"mesh": tower, "turn": turn, "offset": np.array([x, -height, z]), "material": 2})
            rate = 0.0 if wind < 3 else min(1.0, wind / 11) * 85.0 / (rotor / 2)
            a = rate * (when % 86400) + x * 0.37 + z * 0.11 if rate else 0.6
            spin = np.array([[math.cos(a), math.sin(a), 0], [-math.sin(a), math.cos(a), 0], [0, 0, 1]])
            hub_at = turn @ np.array([0, hub, front])
            scene["things"].append({"mesh": blades, "turn": turn @ spin, "offset": hub_at + (x, -height, z), "material": 2})
        return scene


# --- the window ------------------------------------------------------------

HELP = "DRAG OR ARROWS: STEER   WHEEL: ZOOM   CLICK: TRACK   B: WHITE/BLACK HOT   G: HOLD GAIN   H: HIDE THIS"


def degrees_text(lat, lon):
    out = []
    for value, letters, wide in ((lat, "NS", 2), (lon, "EW", 3)):
        whole = int(abs(value))
        out.append(f"{whole:0{wide}d} {(abs(value) - whole) * 60:06.3f}{letters[value < 0]}")
    return "  ".join(out)


class Window:
    def __init__(self):
        import pygame
        self.pg = pygame
        pygame.display.init()
        pygame.font.init()
        for key, value in ((pygame.GL_CONTEXT_MAJOR_VERSION, 3), (pygame.GL_CONTEXT_MINOR_VERSION, 3),
                           (pygame.GL_CONTEXT_PROFILE_MASK, pygame.GL_CONTEXT_PROFILE_CORE), (pygame.GL_DOUBLEBUFFER, 1)):
            pygame.display.gl_set_attribute(key, value)
        pygame.display.set_mode(VIEW, pygame.OPENGL | pygame.DOUBLEBUF | pygame.RESIZABLE)
        pygame.display.set_caption("vASW IR CAMERA")
        self.font = pygame.font.SysFont("consolas,couriernew,dejavusansmono", 16, bold=True)
        self.page = pygame.Surface(VIEW, pygame.SRCALPHA)
        self.picture = Picture()
        self.buttons, self.help, self.hold, self.page_at, self.press = [], True, False, 0.0, None
        self.land_at = None

    def view(self):
        """The part of the window the picture fills."""
        wide, high = self.pg.display.get_window_size()
        scale = min(wide / VIEW[0], high / VIEW[1])
        w, h = max(1, int(VIEW[0] * scale)), max(1, int(VIEW[1] * scale))
        return (wide - w) // 2, (high - h) // 2, w, h

    def at(self, position):
        x, y, w, h = self.view()
        return (position[0] - x) * VIEW[0] / w, (position[1] - y) * VIEW[1] / h

    def letter(self, text, x, y, colour=GREEN, right=False):
        for shift, shade in ((1, (0, 0, 0)), (0, colour)):
            made = self.font.render(text, True, shade)
            self.page.blit(made, (x - made.get_width() * right + shift, y + shift))

    def button(self, x, label, action, lit=False):
        made = self.font.render(label, True, (0, 0, 0) if lit else GREEN)
        box = self.pg.Rect(x, VIEW[1] - 62, made.get_width() + 18, 26)
        self.pg.draw.rect(self.page, (*GREEN, 230) if lit else (0, 20, 0, 150), box)
        self.pg.draw.rect(self.page, GREEN, box, 1)
        self.page.blit(made, (box.x + 9, box.y + 5))
        self.buttons.append((box, action))
        return box.right + 8

    def write_page(self, camera, linked, now):
        pg, page = self.pg, self.page
        page.fill((0, 0, 0, 0))
        self.buttons = []
        if camera.state is None:
            self.letter("WAITING FOR vASW", 390, 340)
            return
        if not linked:
            self.letter("NO DATA FROM vASW", 385, 60, (255, 170, 60))
        s, (cx, cy) = camera.state, (VIEW[0] // 2, VIEW[1] // 2)
        for a, b in (((-60, 0), (-14, 0)), ((14, 0), (60, 0)), ((0, -60), (0, -14)), ((0, 14), (0, 60))):
            pg.draw.line(page, (0, 0, 0), (cx + a[0] + 1, cy + a[1] + 1), (cx + b[0] + 1, cy + b[1] + 1), 2)
            pg.draw.line(page, GREEN, (cx + a[0], cy + a[1]), (cx + b[0], cy + b[1]), 2)
        if camera.mode != "FREE":
            for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                corner = (cx + 80 * sx, cy + 60 * sy)
                pg.draw.line(page, GREEN, corner, (corner[0] - 18 * sx, corner[1]), 2)
                pg.draw.line(page, GREEN, corner, (corner[0], corner[1] - 18 * sy), 2)
        self.letter(f"{'BLK' if camera.black_hot else 'WHT'} HOT   FOV {camera.fov:.1f}", 16, 14)
        self.letter(datetime.datetime.fromtimestamp(s["utc"] + now - camera.got_at, datetime.timezone.utc).strftime("%H:%M:%SZ"), VIEW[0] - 16, 14, right=True)
        self.letter({"FREE": "", "POINT": "TRACK POINT", "SHIP": "TRACK SHIP"}[camera.mode], 16, 34)
        self.letter(f"AZ {camera.azimuth:05.1f}  EL {-camera.down:+05.1f}", 16, 54)
        self.letter(f"ALT {s['alt_m'] * 3.28084:,.0f} FT", VIEW[0] - 16, 34, right=True)
        state = sea_radar.sea_state(sea_radar.wave_height(s["wind_ms"]))
        self.letter(f"SEA STATE {state:.0f}  WIND {s['wind_from']:03.0f}/{s['wind_ms'] * 1.94384:.0f}", VIEW[0] - 16, 54, right=True)
        point = camera.look_point()
        if point:
            self.letter(f"{degrees_text(*point[1])}   RNG {point[0] / 1852:.2f} NM", VIEW[0] - 16, VIEW[1] - 90, right=True)
        x = self.button(16, "WHITE HOT", lambda: setattr(camera, "black_hot", False), not camera.black_hot)
        x = self.button(x, "BLACK HOT", lambda: setattr(camera, "black_hot", True), camera.black_hot)
        x = self.button(x, "TRACK", lambda: camera.track(time.time()), camera.mode != "FREE")
        x = self.button(x, "HOLD GAIN", self.hold_gain, self.hold)
        x = self.button(x, "ZOOM -", lambda: camera.zoom(1.5))
        self.button(x, "ZOOM +", lambda: camera.zoom(1 / 1.5))
        if self.help:
            small = pg.transform.smoothscale_by(self.font.render(HELP, True, GREEN), 0.88)
            pg.draw.rect(page, (0, 20, 0, 150), (8, VIEW[1] - 29, small.get_width() + 16, 22))
            page.blit(small, (16, VIEW[1] - 26))

    def hold_gain(self):
        self.hold = not self.hold

    def events(self, camera, dt):
        """False when the window is closed."""
        pg = self.pg
        for event in pg.event.get():
            if event.type == pg.QUIT or (event.type == pg.KEYDOWN and event.key == pg.K_ESCAPE):
                return False
            if camera.state is None:
                continue
            if event.type == pg.MOUSEBUTTONDOWN and event.button == 1:
                spot = self.at(event.pos)
                action = next((action for box, action in self.buttons if box.collidepoint(spot)), None)
                if action:
                    action()
                else:
                    self.press = [spot, 0.0]
            elif event.type == pg.MOUSEMOTION and self.press and event.buttons[0]:
                _, _, w, h = self.view()
                self.press[1] += abs(event.rel[0]) + abs(event.rel[1])
                if self.press[1] > 4:
                    camera.steer(-event.rel[0] / w, event.rel[1] / h)
            elif event.type == pg.MOUSEBUTTONUP and event.button == 1 and self.press:
                (x, y), moved = self.press
                self.press = None
                if moved <= 4:  # a click puts the crosshair there and tracks
                    camera.steer(x / VIEW[0] - 0.5, 0.5 - y / VIEW[1])
                    camera.track(time.time())
            elif event.type == pg.MOUSEWHEEL:
                camera.zoom(0.85 ** event.y)
            elif event.type == pg.KEYDOWN:
                if event.key == pg.K_SPACE:
                    camera.track(time.time())
                elif event.key == pg.K_b:
                    camera.black_hot = not camera.black_hot
                elif event.key == pg.K_g:
                    self.hold_gain()
                elif event.key == pg.K_h:
                    self.help = not self.help
                elif event.unicode in ("+", "="):
                    camera.zoom(1 / 1.3)
                elif event.unicode == "-":
                    camera.zoom(1.3)
        if camera.state is not None:
            keys = pg.key.get_pressed()
            right, up = keys[pg.K_RIGHT] - keys[pg.K_LEFT], keys[pg.K_UP] - keys[pg.K_DOWN]
            if right or up:
                camera.steer(right * dt * 0.7, up * dt * 0.7)
        return True

    def draw(self, camera, linked, now, wait=False):
        view = self.view()
        gl = self.picture.gl
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, 0)
        gl.glViewport(0, 0, *self.pg.display.get_window_size())
        gl.glClearColor(0, 0, 0, 1)
        gl.glClear(gl.GL_COLOR_BUFFER_BIT)
        if camera.state is not None:
            s = camera.state
            if self.land_at is None or max(abs(v) for v in camera.metres(*self.land_at)) > LAND_HALF_M / 3:
                self.land_at = (s["lat"], s["lon"])
                mask = coast.mask(*self.land_at, LAND_HALF_M, 1024)
                self.picture.set_land(np.zeros((4, 4)) if mask is None else mask * 255)
            s["land_at"] = self.land_at
            self.picture.draw_heat(camera.scene(now, wait))
            self.picture.set_gain(self.hold)
            self.picture.draw_screen(view, camera.black_hot, int(now * 30))
        fresh = now - self.page_at > 0.1
        if fresh:
            self.page_at = now
            self.write_page(camera, linked, now)
        self.picture.draw_page(view, self.pg.image.tobytes(self.page, "RGBA") if fresh else None, VIEW)


def main(port):
    link = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    link.bind(("127.0.0.1", 0))
    link.setblocking(False)
    host, packages = ("127.0.0.1", port), []
    camera = Camera(ship_models.Library(lambda: packages))
    window = Window()
    clock = window.pg.time.Clock()
    started = heard = time.time()
    said = 0.0
    while True:
        dt = clock.tick(30) / 1000
        now = time.time()
        if now - said > 0.25:
            said = now
            point = camera.look_point() if camera.state else None
            try:
                link.sendto(json.dumps({"ir": 1, "need": not packages, "look": point and point[1], "fov": camera.fov}).encode(), host)
            except OSError:
                pass
        newest = None
        while True:
            try:
                data, sender = link.recvfrom(65535)
            except (BlockingIOError, ConnectionResetError):  # Windows reports a closed vASW this way
                break
            if sender == host:
                newest = data
        if newest:
            try:
                state = json.loads(newest)
            except ValueError:
                state = None
            if state:
                packages[:] = state.pop("packages", packages)
                camera.take(state, now)
                heard = now
        if now - heard > 20 and now - started > 20:
            break  # vASW has gone
        if not window.events(camera, min(dt, 0.1)):
            break
        window.draw(camera, now - heard < 3, now)
        window.pg.display.flip()
    try:
        link.sendto(b'{"ir": 1, "closed": true}', host)
    except OSError:
        pass
    window.pg.quit()


if __name__ == "__main__":  # for trying it alone; vASW calls main() itself
    main(int(sys.argv[1]))
