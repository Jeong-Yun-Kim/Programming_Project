"""Pygame presentation rendering; consumes values, never ROS or CARLA actors."""

from datetime import datetime, timezone
import math
from pathlib import Path
import queue
import threading
import time

import numpy as np
import pygame


WHITE = (237, 241, 247)
MUTED = (160, 174, 190)
GREEN = (71, 211, 145)
AMBER = (246, 188, 75)
RED = (248, 91, 98)
BLUE = (70, 155, 255)
PURPLE = (184, 131, 247)
YELLOW = (250, 215, 91)


def number(value, suffix='', digits=1):
    if value is None or not math.isfinite(value):
        return '--'
    return f'{value:.{digits}f}{suffix}'


def degrees(value):
    return number(math.degrees(value) if value is not None else None, '°')


class CaptureWriter(threading.Thread):
    """Bounded asynchronous PNG writer for screenshots/optional frame sequences."""

    def __init__(self, directory):
        super().__init__(name='demo-hud-capture')
        self.directory = Path(directory)
        self.queue = queue.Queue(maxsize=2)
        self.stop_event = threading.Event()
        self.error = None

    def capture(self, surface, prefix='screenshot'):
        if self.queue.full():
            return
        name = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
        self.queue.put_nowait((surface.copy(), f'{prefix}_{name}.png'))

    def run(self):
        while not self.stop_event.is_set() or not self.queue.empty():
            try:
                surface, name = self.queue.get(timeout=0.1)
            except queue.Empty:
                continue
            try:
                self.directory.mkdir(parents=True, exist_ok=True)
                pygame.image.save(surface, str(self.directory / name))
            except (OSError, pygame.error) as exc:
                self.error = str(exc)

    def close(self):
        self.stop_event.set()
        if self.ident is not None:
            self.join()


class HudRenderer:
    """1920x1080 logical canvas, scaled to the configured display size."""

    def __init__(self, config):
        self.config = config
        pygame.display.init()
        pygame.font.init()
        size = (config['window']['width'], config['window']['height'])
        flags = pygame.FULLSCREEN if config['window']['fullscreen'] else 0
        self.screen = pygame.display.set_mode(size, flags)
        pygame.display.set_caption('CARLA Demo HUD | ' + config['hud']['title'])
        self.canvas = pygame.Surface((1920, 1080))
        self.enabled = config['hud']['enabled']
        self.minimal = False
        self.minimap = config['hud']['minimap']
        self.fonts = {}
        self.camera_key = None
        self.background = None
        self.camera_wall = None
        self.notice = ''
        self.notice_until = 0.0

    def font(self, size, bold=False):
        key = (size, bold)
        if key not in self.fonts:
            self.fonts[key] = pygame.font.SysFont(self.config['theme']['font'], size, bold)
        return self.fonts[key]

    def text(self, value, x, y, size=26, color=WHITE, bold=False, width=None, right=False):
        value = str(value)
        font = self.font(size, bold)
        if width:
            while font.size(value)[0] > width and size > 19:
                size -= 1
                font = self.font(size, bold)
            while font.size(value)[0] > width and len(value) > 4:
                value = value[:-4] + '...'
        image = font.render(value, True, color)
        self.canvas.blit(image, (x - image.get_width() if right else x, y))

    def panel(self, rect, title=None, accent=None):
        x, y, w, h = rect
        surface = pygame.Surface((w, h), pygame.SRCALPHA)
        pygame.draw.rect(surface, (12, 18, 26, int(255 * self.config['theme']['opacity'])),
                         surface.get_rect(), border_radius=12)
        pygame.draw.rect(surface, (105, 122, 143, 75), surface.get_rect(), 1, border_radius=12)
        self.canvas.blit(surface, (x, y))
        if accent:
            pygame.draw.line(self.canvas, accent, (x + 2, y + 24), (x + 2, y + h - 24), 3)
        if title:
            self.text(
                title,
                x + 24,
                y + 18,
                self.config['layout']['title_size'],
                accent or MUTED,
                True)

    def rows(self, x, y, title, values, accent=None, footer=None):
        w, step = self.config['layout']['panel_width'], self.config['layout']['row_height']
        self.panel((x, y, w, 68 + step * len(values) + (28 if footer else 0)), title, accent)
        for i, row in enumerate(values):
            label, value, *color = row
            self.text(label, x + 24, y + 59 + i * step, 22, MUTED)
            self.text(value, x + w - 24, y + 56 + i * step,
                      self.config['layout']['font_size'], color[0] if color else WHITE,
                      width=w - 166, right=True)
        if footer:
            self.text(footer, x + 24, y + 62 + step * len(values), 17, MUTED)

    def camera(self, frame):
        if frame is not None:
            wall, image = frame
            key = (wall, image.frame)
            self.camera_wall = wall
            if key != self.camera_key:
                # CARLA BGRA -> RGB. Only the rendering thread converts pixels.
                pixels = np.frombuffer(
                    image.raw_data, dtype=np.uint8).reshape(
                    image.height, image.width, 4)
                surface = pygame.surfarray.make_surface(
                    pixels[:, :, :3][:, :, ::-1].swapaxes(0, 1))
                factor = min(1920 / image.width, 1080 / image.height)
                self.background = pygame.transform.scale(
                    surface, (int(image.width * factor), int(image.height * factor)))
                self.camera_key = key
        else:
            self.background = None
            self.camera_wall = None

    def draw_minimap(self, d, x, y):
        w, h = self.config['layout']['panel_width'], 292
        self.panel((x, y, w, h), 'ROUTE PREVIEW')
        route, pose = d['route'], d['pose']
        if not route or pose is None:
            self.text('Waiting for active route', x + 24, y + 116, 22, MUTED)
            return
        points = [(p['x'], p['y']) for p in route]
        points += [(p['x'], p['y']) for p in d['parking_boundary']]
        points += [pose[:2]]
        xs, ys = zip(*points)
        xmin, xmax, ymin, ymax = min(xs), max(xs), min(ys), max(ys)
        scale = min((w - 54) / max(xmax - xmin, 1), (h - 115) / max(ymax - ymin, 1))
        cx, cy = x + w / 2, y + 58 + (h - 115) / 2

        def xy(a, b):
            return round(cx + (a - (xmin + xmax) / 2) *
                         scale), round(cy - (b - (ymin + ymax) / 2) * scale)

        clip = self.canvas.get_clip()
        self.canvas.set_clip(pygame.Rect(x + 15, y + 50, w - 30, h - 95))
        pygame.draw.lines(self.canvas, GREEN, False, [xy(p['x'], p['y']) for p in route], 3)
        if len(d['trajectory']) > 1:
            pygame.draw.lines(self.canvas, BLUE, False, [
                              xy(p['x'], p['y']) for p in d['trajectory']], 3)
        if d['parking_boundary']:
            pygame.draw.lines(self.canvas, YELLOW, True, [
                              xy(p['x'], p['y']) for p in d['parking_boundary']], 2)
        for p in d['npc_poses']:
            pygame.draw.circle(self.canvas, PURPLE, xy(*p[:2]), 4)
        ex, ey = xy(*pose[:2])
        heading = pose[2]
        triangle = [(ex + 10 * math.cos(heading), ey - 10 * math.sin(heading)),
                    (ex + 7 * math.cos(heading + 2.5), ey - 7 * math.sin(heading + 2.5)),
                    (ex + 7 * math.cos(heading - 2.5), ey - 7 * math.sin(heading - 2.5))]
        pygame.draw.polygon(self.canvas, WHITE, triangle)
        self.canvas.set_clip(clip)
        for label, color, dx in [('Route', GREEN, 24), ('Local', BLUE, 105),
                                 ('Target', YELLOW, 182), ('NPC', PURPLE, 273)]:
            self.text(label, x + dx, y + h - 36, 18, color)

    def draw_recording(self, d):
        """Compact display of the existing snapshot; no inferred control values."""
        self.panel((36, 30, 620, 130))
        self.text(d['controller'], 60, 45, 32, WHITE, True, width=572)
        self.text(f'{d["phase"]}  /  {d["state"]}', 60, 96, 25, GREEN, width=572)
        a = d.get('adaptive') or {}
        rows = [('Speed', number(d['speed'], ' m/s')),
                ('Target', number(d.get('target'), ' m/s')),
                ('CTE', number(d.get('cte'), ' m', 2)),
                ('Gear', d['gear'] or '--')]
        if a:
            rows += [('α', number(a.get('alpha'), '', 2)),
                     ('β', number(a.get('beta'), '', 2)),
                     ('Solver', number(a.get('solver_time_ms'), ' ms')),
                     ('Segment', str(a.get('segment_id', '--')))]
        self.rows(36, 180, 'LIVE', rows, BLUE)
        if d['signal']:
            s = d['signal']
            self.rows(1454, 30, 'SIGNAL', [(str(s['id']), s['color']),
                      ('Stop line', number(s['distance'], ' m'))], AMBER)
        if d['phase'] == 'PARKED':
            # The static scene yaw describes the forward slot, not the reverse
            # maneuver's body heading. Keep it out of the compact filming view.
            self.rows(1454, 210, 'PARKED', [
                ('Position', number(d['parking_distance'], ' m', 2))], GREEN)
        stale_camera = (self.camera_wall is not None and
                        time.monotonic() - self.camera_wall > self.config['hud']['stale_s'])
        if d['stale'] or stale_camera:
            self.panel((680, 30, 600, 60))
            self.text('DATA UNAVAILABLE' if d['stale'] else 'CAMERA STALE',
                      704, 44, 28, AMBER)

    def render(self, d, frame=None, view='CHASE', overlay=True, fps=0.0):
        self.camera(frame)
        self.canvas.fill((18, 25, 34))
        if self.background:
            self.canvas.blit(self.background, self.background.get_rect(center=(960, 540)))
        else:
            self.text('Waiting for CARLA camera', 685, 510, 32, MUTED)
            self.text('Start the existing simulation interface', 719, 565, 21, MUTED)
        if self.enabled and self.config['hud'].get('recording_layout', False):
            self.draw_recording(d)
            pygame.transform.scale(self.canvas, self.screen.get_size(), self.screen)
            pygame.display.flip()
            return self.screen
        if self.enabled:
            cfg = self.config['hud']
            margin, width = self.config['layout']['margin'], self.config['layout']['panel_width']
            right = 1920 - margin - width
            accent = {'FAILED': RED, 'SIGNAL': AMBER, '--': MUTED}.get(d['phase'], GREEN)
            self.panel((585, 30, 750, 106))
            self.text(cfg['title'], 616, 42, 33, WHITE, True, width=690)
            subtitle = f'{d["phase"]}   /   {cfg["subtitle"]}' if self.minimal else cfg['subtitle']
            self.text(subtitle, 617, 93, 20, MUTED, width=690)
            if cfg['mission'] and not self.minimal:
                self.rows(margin, 155, 'MISSION', [
                    ('Phase', d['phase'], accent), ('Controller', d['controller']),
                    ('State', d['state'], accent), ('Route', d['route_name'])], accent,
                    'Phase inferred from live context' if d['inferred'] else None)
            if cfg['driving']:
                percentage = number(
                    d['progress']['ratio'] * 100,
                    '%',
                    0) if d['progress'] else '--'
                driving = [('Speed', number(d['speed'], ' m/s')),
                           ('Target', number(d.get('target'), ' m/s'), BLUE)]
                if not self.minimal:
                    driving += [('Steering', degrees(d['steering'])),
                                ('Gear', d['gear'] or '--'), ('Progress', percentage)]
                self.rows(right, 155, 'DRIVING', driving)
            parking_context = d['phase'] in ('PARKING APPROACH', 'PARKING', 'PARKED')
            if cfg['context'] and not self.minimal:
                if d.get('adaptive'):
                    a = d['adaptive']
                    context = [('Alpha', number(a.get('alpha'), '', 2)),
                               ('Beta', number(a.get('beta'), '', 2)),
                               ('Solver', number(a.get('solver_time_ms'), ' ms', 1)),
                               ('Segment', str(a.get('segment_id', '--')))]
                    color = BLUE
                elif parking_context:
                    context = [('Target dist', number(d['parking_distance'], ' m', 2)),
                               ('Yaw error', degrees(d['parking_yaw'])),
                               ('Vehicle gap', number(d['min_gap'], ' m', 2)),
                               ('Gear', d['gear'] or '--')]
                    color = YELLOW
                elif d['signal']:
                    s = d['signal']
                    color = {'RED': RED, 'AMBER': AMBER, 'GREEN': GREEN}.get(s['color'], MUTED)
                    context = [(f'Signal {s["id"]}', s['color'], color),
                               ('Stop line', number(s['distance'], ' m'))]
                else:
                    color = PURPLE if d['phase'] == 'NPC FOLLOW' else MUTED
                    context = [('Lead NPC', number(d['lead_gap'], ' m')),
                               ('Objects', '--' if d['objects']
                                is None else str(len(d['objects']))),
                               ('Min gap', number(d['min_gap'], ' m'))]
                self.rows(right, 485, 'CONTEXT', context, color)
            if cfg['metrics']:
                self.panel((490, 916, 940, 120), 'TRACKING')
                collision_text = '--' if d['collisions'] is None else str(d['collisions'])
                metrics = [('CTE', number(d.get('cte'), ' m', 2)),
                           ('Yaw error', degrees(d.get('yaw_error'))),
                           ('Accel', number(d['acceleration'], ' m/s²', 2)),
                           ('Jerk', number(d['jerk'], ' m/s³', 2)),
                           ('Collision*', collision_text)]
                for index, (label, value) in enumerate(metrics):
                    x = 516 + index * 182
                    self.text(label, x, 957, 18, MUTED)
                    self.text(value, x, 983, 25, RED if index ==
                              4 and d['collisions'] else WHITE, width=170)
            if self.minimap and not self.minimal:
                self.draw_minimap(d, margin, 744)
            if d['phase'] == 'PARKED' and not self.minimal:
                collision_text = '--' if d['collisions'] is None else str(d['collisions'])
                self.rows(right, 787, 'PARKED', [
                    ('Position err', number(d['parking_distance'], ' m', 2)),
                    ('Yaw error', degrees(d['parking_yaw'])),
                    ('Collision*', collision_text)], GREEN)
            stale_camera = self.camera_wall is not None and time.monotonic() - \
                self.camera_wall > cfg['stale_s']
            if d['stale'] or stale_camera:
                self.panel((650, 152, 620, 45))
                self.text('DATA UNAVAILABLE' if d['stale']
                          else 'CAMERA STALE', 795, 159, 20, AMBER)
            self.panel((0, 1040, 1920, 40))
            self.text(
                'F1 HUD   F2 Layout   F3 Camera   F4 Overlay   F5 Map   F9 Capture   ESC Exit',
                margin,
                1049,
                17,
                MUTED)
            self.text(
                f'{view}  ·  {fps:.0f} FPS  ·  Overlay {"ON" if overlay else "OFF"}',
                1884,
                1049,
                17,
                MUTED,
                right=True)
            if cfg['metrics']:
                self.panel((490, 882, 940, 34))
                self.text(
                    '*Collision events since HUD sensor attach  /  Accel & jerk delayed 0.4 s',
                    514,
                    889,
                    16,
                    MUTED)
            if self.notice and time.monotonic() < self.notice_until:
                self.panel((640, 817, 640, 48))
                self.text(self.notice, 660, 828, 20, AMBER, width=600)
        pygame.transform.scale(self.canvas, self.screen.get_size(), self.screen)
        pygame.display.flip()
        return self.screen

    def close(self):
        pygame.quit()
