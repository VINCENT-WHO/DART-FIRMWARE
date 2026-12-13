"""Light desktop theme for the PWM panel. Uses only Tk and the standard library."""

import math
import struct
import tkinter as tk
from tkinter import ttk
import zlib


CANVAS = "#F4F6F5"
PAPER = "#FFFFFF"
INK = "#182823"
MUTED = "#586A62"
ACCENT = "#13735E"
LINE = "#DBE4DE"
MINT = "#E1F3EA"
FONT = "Microsoft YaHei UI"


def _rgb(color):
    return tuple(bytes.fromhex(color.lstrip("#")))


def _rounded_image(root, width, height, radius, fill, outline, stroke=1, inset_y=0):
    """Render one small, transparent, antialiased tile for a native ttk element."""
    body = _rgb(fill)
    edge = _rgb(outline)
    half_width = width / 2
    half_height = height / 2 - inset_y
    pixels = bytearray()
    for y in range(height):
        pixels.append(0)  # PNG row filter
        for x in range(width):
            dx = abs(x + 0.5 - half_width) - (half_width - radius)
            dy = abs(y + 0.5 - height / 2) - (half_height - radius)
            distance = math.hypot(max(dx, 0), max(dy, 0)) + min(max(dx, dy), 0) - radius
            opacity = min(1, max(0, 0.5 - distance))
            interior = min(1, max(0, 0.5 - stroke - distance))
            blend = interior / opacity if opacity else 0
            pixels.extend(round(a + (b - a) * blend) for a, b in zip(edge, body))
            pixels.append(round(255 * opacity))

    def chunk(kind, data):
        payload = kind + data
        return struct.pack(">I", len(data)) + payload + struct.pack(">I", zlib.crc32(payload))

    header = struct.pack(">IIBBBBB", width, height, 8, 6, 0, 0, 0)
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header) + chunk(b"IDAT", zlib.compress(pixels)) + chunk(b"IEND", b"")
    return tk.PhotoImage(master=root, data=png, format="png")


def install_theme(root):
    """Install the panel styles and keep ttk image elements alive with their window."""
    style = ttk.Style(root)
    style.theme_use("clam")
    if hasattr(root, "_pwm_theme_images"):
        return style
    root._pwm_theme_images = {}
    dpi_scale = max(1, root.winfo_fpixels("1i") / 96)

    def px(n):
        return max(1, round(n * dpi_scale))

    def tile(width, height, radius, fill, outline, stroke=1, inset_y=0):
        key = (width, height, radius, fill, outline, stroke, inset_y)
        if key not in root._pwm_theme_images:
            root._pwm_theme_images[key] = _rounded_image(
                root, px(width), px(height), radius * dpi_scale, fill, outline,
                stroke * dpi_scale, inset_y * dpi_scale,
            )
        return root._pwm_theme_images[key]

    style.configure(".", background=PAPER, foreground=INK, font=(FONT, 10),
                    bordercolor=LINE, lightcolor=LINE, darkcolor=LINE, focuscolor=ACCENT)
    style.configure("TFrame", background=PAPER)
    style.configure("TLabel", background=PAPER, foreground=INK)
    style.configure("TSeparator", background=LINE)
    style.configure("TScrollbar", background="#CAD7CF", troughcolor="#F3F6F4",
                    arrowcolor=MUTED, borderwidth=0, gripcount=0)

    # The image elements paint the surface, while the native TButton owns focus,
    # keyboard invocation, mouse grabs, and disabled behavior.
    palettes = {
        # variant: normal fill, normal edge, hover, pressed, label
        "Primary": (ACCENT, ACCENT, "#106751", "#0A5343", PAPER),
        "Soft":    (MINT, "#D2E9DB", "#D4EBDE", "#BFDDCD", "#225841"),
        "Quiet":   (PAPER, LINE, "#F0F5F1", "#E0E8E2", INK),
        "Mini":    ("#F1F5F2", "#E6ECE7", "#E2ECE5", "#CFDFD4", INK),
        "Stop":    (PAPER, "#E5DBD7", "#F7EFEB", "#EFDFD8", "#845043"),
    }
    for variant, (fill, edge, hover, pressed, ink) in palettes.items():
        name = variant + ".TButton"
        element = "Pwm" + variant + ".surface"
        radius = 7 if variant == "Mini" else 9
        span = (radius + 2) * 2 + 1

        def surface(color, line, thickness=1):
            return tile(span, span, radius, color, line, thickness)

        style.element_create(
            element, "image", surface(fill, edge),
            ("disabled", surface("#F0F3F1", "#E7ECE8")),
            ("pressed", surface(pressed, pressed)),
            ("focus", "active", surface(hover, "#388773", 2)),
            ("active", surface(hover, edge)),
            ("focus", surface(fill, "#388773", 2)),
            border=px(radius + 1), padding=0, sticky="nswe",
        )
        style.layout(name, [(element, {"sticky": "nswe", "children": [
            ("Button.padding", {"sticky": "nswe", "children": [
                ("Button.label", {"sticky": "nswe"})]})]})])
        padding = (px(6), px(2)) if variant == "Mini" else (px(12), px(5))
        style.configure(name, padding=padding, foreground=ink, font=(FONT, 10), anchor="center")
        style.map(name, foreground=[("disabled", "#87978E")])

    def field(color, outline, stroke=1):
        return tile(19, 19, 6, color, outline, stroke)

    style.element_create("Pwm.field", "image", field(PAPER, LINE),
                         ("disabled", field("#F1F4F2", LINE)),
                         ("focus", field(PAPER, ACCENT, 2)),
                         ("active", field(PAPER, "#ABBEB1")),
                         border=px(7), padding=(px(5), px(3)), sticky="nswe")
    for name, base in (("Field.TEntry", "TEntry"), ("Number.TEntry", "TEntry"),
                       ("Field.TCombobox", "TCombobox"), ("Field.TSpinbox", "TSpinbox")):
        # Keep the platform's textarea and arrows so the usual bindings still apply.
        layout = style.layout(base)
        field_options = next(options.copy() for element, options in layout if element.endswith(".field"))
        siblings = [(element, options) for element, options in layout if not element.endswith(".field")]
        field_options["children"] = siblings + field_options["children"]
        style.layout(name, [("Pwm.field", field_options)])
        pad = (px(3), px(1))
        style.configure(name, foreground=INK, fieldbackground=PAPER, background=PAPER,
                        insertcolor=INK, arrowcolor=MUTED, arrowsize=px(12), padding=pad,
                        selectbackground="#CFE6D8", selectforeground=INK)
        style.map(name, foreground=[("disabled", MUTED)],
                  arrowcolor=[("disabled", "#AAB7AF"), ("active", ACCENT)])

    scale = "Mint.Horizontal.TScale"
    style.element_create("Mint.Horizontal.Scale.trough", "image",
                         tile(9, 22, 2, "#DBE6DF", "#DBE6DF", 0, 9),
                         border=(px(4), 0, px(4), 0), sticky="ew")
    style.element_create("Mint.Horizontal.Scale.slider", "image",
                         tile(18, 18, 9, PAPER, ACCENT, 2),
                         ("disabled", tile(18, 18, 9, "#EFF3F0", "#A9B6AD", 2)),
                         ("pressed", tile(18, 18, 9, "#BCDCCB", ACCENT, 2)),
                         ("focus", tile(18, 18, 9, MINT, ACCENT, 3)),
                         ("active", tile(18, 18, 9, MINT, ACCENT, 2)))
    style.layout(scale, [("Mint.Horizontal.Scale.trough", {"sticky": "ew", "children": [
        ("Mint.Horizontal.Scale.slider", {"side": "left", "sticky": ""})]})])
    return style
