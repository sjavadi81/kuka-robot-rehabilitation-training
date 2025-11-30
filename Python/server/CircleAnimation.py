import math
import threading
import sys
import pygame
import pygame.gfxdraw as gfx

from UDP import UdpDoubleReceiver   # your existing UDP class


# ====== VISUAL CONSTANTS ======
BG_COLOR = (15, 15, 25)
GRID_COLOR = (40, 40, 60)
AXIS_COLOR = (80, 120, 200)
CIRCLE_COLOR = (220, 220, 220)

ANIM_DOT_COLOR = (255, 90, 90)      # Reference animated dot
UDP_DOT_COLOR = (90, 255, 90)       # UDP-driven dot
CENTER_DOT_COLOR = (120, 200, 255)

EXIT_BTN_COLOR = (255, 60, 60)
FULL_BTN_COLOR = (60, 160, 255)
TEXT_COLOR = (255, 255, 255)

GRID_SPACING = 50
ANIM_DOT_RADIUS = 10
UDP_DOT_RADIUS = 10


def draw_centered_grid(surface, width, height, center):
    cx, cy = center

    # Vertical lines
    x = cx
    while x < width:
        pygame.draw.line(surface, GRID_COLOR, (x, 0), (x, height))
        x += GRID_SPACING
    x = cx
    while x >= 0:
        pygame.draw.line(surface, GRID_COLOR, (x, 0), (x, height))
        x -= GRID_SPACING

    # Horizontal lines
    y = cy
    while y < height:
        pygame.draw.line(surface, GRID_COLOR, (0, y), (width, y))
        y += GRID_SPACING
    y = cy
    while y >= 0:
        pygame.draw.line(surface, GRID_COLOR, (0, y), (width, y))
        y -= GRID_SPACING

    # Center axes
    pygame.draw.line(surface, AXIS_COLOR, (cx, 0), (cx, height), width=2)
    pygame.draw.line(surface, AXIS_COLOR, (0, cy), (width, cy), width=2)


def draw_aa_circle_outline(surface, center, radius, color, width=2):
    """
    Anti-aliased circle outline using gfxdraw.
    width is outline thickness in pixels.
    """
    cx, cy = center
    # Draw multiple AA circles for a thicker line
    for r in range(radius - width + 1, radius + 1):
        if r > 0:
            gfx.aacircle(surface, cx, cy, r, color)


class CircleAnimation:
    """
    Starts fullscreen at 1920x1080.

    Draws:
      - Centered grid
      - Reference circle (anti-aliased)
      - Reference animated dot (on the circle)
      - UDP dot
      - Legend (2 entries: Reference circle, UDP circle)
      - EXIT + FULLSCREEN/WINDOWED buttons

    Circle radius is in pixels (anim_radius) and does NOT depend on window size.
    """

    def __init__(
        self,
        udp_port: int = 30001,
        window_size: tuple[int, int] = (1280, 720),  # windowed size
        fps: int = 120,
        anim_radius: int = 300,
        anim_speed: float = 2 * math.pi,  # rad/s
        udp_scale: float = 1.0,           # UDP units → pixels
    ):
        self.fps = fps
        self.anim_radius = anim_radius
        self.anim_speed = anim_speed
        self.udp_scale = udp_scale
        self.window_size = window_size

        self.angle = 0.0
        self.running = True
        self.animation_started = False

        pygame.init()
        pygame.display.set_caption("UDP Circle Animation")

        self.font = pygame.font.SysFont("Arial", 28)
        self.legend_font = pygame.font.SysFont("Arial", 20)

        # Start in fullscreen mode (1920x1080)
        self.fullscreen = True
        self.screen = self._create_screen(fullscreen=True)

        self.clock = pygame.time.Clock()

        # UDP receiver
        self.receiver = UdpDoubleReceiver(port=udp_port)
        self.thread = threading.Thread(target=self.receiver.start, daemon=True)
        self.thread.start()

    # ------------------------- Screen helpers -------------------------

    def _create_screen(self, fullscreen: bool):
        if fullscreen:
            width, height = 1920, 1080
            flags = pygame.FULLSCREEN | pygame.DOUBLEBUF
        else:
            width, height = self.window_size
            flags = pygame.RESIZABLE | pygame.DOUBLEBUF

        return pygame.display.set_mode((width, height), flags)

    def _toggle_fullscreen(self):
        self.fullscreen = not self.fullscreen
        self.screen = self._create_screen(self.fullscreen)

    # ------------------------- Event handling -------------------------

    def _handle_events(self, exit_btn, fs_btn):
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                self.running = False

            if event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
                self.running = False

            if event.type == pygame.MOUSEBUTTONDOWN:
                if exit_btn.collidepoint(event.pos):
                    self.running = False
                if fs_btn.collidepoint(event.pos):
                    self._toggle_fullscreen()

    # ------------------------- Legend -------------------------

    def _draw_legend(self, width):
        legend_w = 220
        legend_h = 80
        x = width - legend_w - 20
        y = 20

        pygame.draw.rect(
            self.screen,
            (30, 30, 40),
            (x, y, legend_w, legend_h),
            border_radius=6
        )
        pygame.draw.rect(
            self.screen,
            (80, 80, 100),
            (x, y, legend_w, legend_h),
            width=2,
            border_radius=6
        )

        # Reference circle (animated dot)
        pygame.draw.circle(self.screen, ANIM_DOT_COLOR, (x + 20, y + 20), 7)
        self.screen.blit(
            self.legend_font.render("Reference circle", True, TEXT_COLOR),
            (x + 40, y + 12)
        )

        # UDP circle
        pygame.draw.circle(self.screen, UDP_DOT_COLOR, (x + 20, y + 50), 7)
        self.screen.blit(
            self.legend_font.render("UDP circle", True, TEXT_COLOR),
            (x + 40, y + 42)
        )

    # ------------------------- UI buttons -------------------------

    def _draw_buttons(self, exit_btn, fs_btn):
        # EXIT
        pygame.draw.rect(self.screen, EXIT_BTN_COLOR, exit_btn, border_radius=8)
        exit_label = self.font.render("EXIT", True, TEXT_COLOR)
        self.screen.blit(exit_label, exit_label.get_rect(center=exit_btn.center))

        # FULLSCREEN/WINDOWED
        pygame.draw.rect(self.screen, FULL_BTN_COLOR, fs_btn, border_radius=8)
        label_text = "WINDOWED" if self.fullscreen else "FULLSCREEN"
        fs_label = self.font.render(label_text, True, TEXT_COLOR)
        self.screen.blit(fs_label, fs_label.get_rect(center=fs_btn.center))

    # ------------------------- Main loop -------------------------

    def run(self):
        while self.running:
            w, h = self.screen.get_size()
            center = (w // 2, h // 2)

            exit_btn = pygame.Rect(20, 20, 120, 50)
            fs_btn = pygame.Rect(160, 20, 180, 50)

            # Events
            self._handle_events(exit_btn, fs_btn)

            # UDP data
            data = self.receiver.get()
            udp_ok = data is not None and len(data) >= 2

            # Start animation on first packet
            if udp_ok and not self.animation_started:
                self.animation_started = True

            # Time step + orbit update
            dt = self.clock.tick(self.fps) / 1000.0
            if self.animation_started:
                self.angle = (self.angle + self.anim_speed * dt) % (2 * math.pi)

            # --- Drawing ---
            self.screen.fill(BG_COLOR)
            draw_centered_grid(self.screen, w, h, center)

            # Reference circle (anti-aliased outline)
            draw_aa_circle_outline(self.screen, center, self.anim_radius, CIRCLE_COLOR, width=2)

            # Reference animated dot
            if self.animation_started:
                ax = center[0] + self.anim_radius * math.cos(self.angle)
                ay = center[1] + self.anim_radius * math.sin(self.angle)
                pygame.draw.circle(self.screen, ANIM_DOT_COLOR, (int(ax), int(ay)), ANIM_DOT_RADIUS)

            # UDP dot
            if udp_ok:
                x_val, y_val = data[0], data[1]
                px = int(center[0] + x_val * self.udp_scale)
                py = int(center[1] - y_val * self.udp_scale)  # invert y
                pygame.draw.circle(self.screen, UDP_DOT_COLOR, (px, py), UDP_DOT_RADIUS)

            # Center dot
            pygame.draw.circle(self.screen, CENTER_DOT_COLOR, center, 6)

            # Buttons + legend
            self._draw_buttons(exit_btn, fs_btn)
            self._draw_legend(w)

            pygame.display.flip()

        pygame.quit()
        sys.exit()
