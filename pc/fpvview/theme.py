"""The HEX Launcher look: greens and grays on near-black.

This palette is an accessibility requirement, not a style preference. It is built
around one colour family plus neutrals so that nothing depends on telling two hues
apart. State is carried by words ("done", "fail", "have"), by shape, or by lightness.

Never red. Red against GRAY is a lightness ratio of 1.29, and pure #ff0000 against
GRAY is 1.16 - once the hue is gone there is nothing left to see. Never blue.

YELLOW is the one loud colour, for a genuine error and nothing else. It works
because it is bright, not because it is yellow: 15.18:1 on BG, and 1.90x the
lightness of GREEN, so it still shouts in greyscale. Use it with the word ERROR,
never on its own, and never for anything routine - a colour that shows up every
run stops meaning anything.

Measured against BG #0a0a0a: GRAY 5.73:1, GRAY_LT 9.13:1, GREEN 7.98:1,
GREEN_GLOW 10.46:1, YELLOW 15.18:1. GREEN_DIM at 3.82:1 is for borders and fills
only, never text.

Palette values are copied verbatim from hex-launcher/hex_launcher.py so the two
windows sit next to each other without a seam. hex-launcher draws on a raw tk
canvas; this app needs ttk widgets, so `apply` restyles those to match.

ttk only lets you repaint the built-in themes properly under `clam`, and
combobox popdowns are plain tk listboxes that ignore ttk styling entirely -
they have to be set through option_add before any widget is created.
"""

from __future__ import annotations

import tkinter as tk
from tkinter import ttk


class Theme:
    BLACK = "#000000"
    BG = "#0a0a0a"
    BG_PANEL = "#141414"
    BG_HEX = "#1a1a1a"
    BG_HEX_HOVER = "#222a22"
    BG_HEX_ACTIVE = "#1e331e"
    BORDER = "#2a2a2a"
    GRAY = "#8a8a8a"
    GRAY_LT = "#b0b0b0"
    GREEN = "#5cb85c"
    GREEN_DK = "#2d5a2d"
    GREEN_DIM = "#3d7a3d"
    GREEN_GLOW = "#7dcf7d"
    YELLOW = "#ffe066"      # errors only - see the note at the top

    FONT = ("Segoe UI", 9)
    FONT_BOLD = ("Segoe UI", 9, "bold")
    FONT_TITLE = ("Segoe UI", 16, "bold")
    FONT_SMALL = ("Segoe UI", 8)
    MONO = ("Consolas", 9)


def apply(root: tk.Misc) -> ttk.Style:
    """Repaint ttk to match. Call once, before building any widgets."""
    T = Theme

    # Popdowns and any classic tk widget. Must precede widget creation.
    root.option_add("*TCombobox*Listbox.background", T.BG_PANEL)
    root.option_add("*TCombobox*Listbox.foreground", T.GRAY_LT)
    root.option_add("*TCombobox*Listbox.selectBackground", T.GREEN_DK)
    root.option_add("*TCombobox*Listbox.selectForeground", T.GREEN_GLOW)
    root.option_add("*Listbox.background", T.BG_PANEL)
    root.option_add("*Listbox.foreground", T.GRAY_LT)
    root.option_add("*Menu.background", T.BG_PANEL)
    root.option_add("*Menu.foreground", T.GRAY_LT)
    root.option_add("*Menu.activeBackground", T.GREEN_DK)
    root.option_add("*Menu.activeForeground", T.GREEN_GLOW)
    # Entry-type ttk widgets otherwise use TkTextFont, a size larger than labels.
    for cls in ("TCombobox", "TSpinbox", "TEntry"):
        root.option_add(f"*{cls}.font", T.FONT)

    try:
        root.configure(bg=T.BG)
    except tk.TclError:
        pass

    style = ttk.Style(root)
    style.theme_use("clam")

    style.configure(".", background=T.BG, foreground=T.GRAY_LT,
                    fieldbackground=T.BG_PANEL, bordercolor=T.BORDER,
                    lightcolor=T.BORDER, darkcolor=T.BORDER,
                    focuscolor=T.GREEN_DK, font=T.FONT)

    style.configure("TFrame", background=T.BG)
    style.configure("Panel.TFrame", background=T.BG_PANEL)
    style.configure("TLabelframe", background=T.BG, bordercolor=T.BORDER)
    style.configure("TLabelframe.Label", background=T.BG, foreground=T.GRAY)

    style.configure("TLabel", background=T.BG, foreground=T.GRAY_LT)
    style.configure("Dim.TLabel", background=T.BG, foreground=T.GRAY)
    style.configure("Panel.TLabel", background=T.BG_PANEL, foreground=T.GRAY_LT)
    style.configure("Status.TLabel", background=T.BG, foreground=T.GREEN)
    style.configure("Head.TLabel", background=T.BG, foreground=T.GREEN,
                    font=T.FONT_BOLD)
    style.configure("Alert.TLabel", background=T.BG, foreground=T.YELLOW,
                    font=T.FONT_BOLD)

    style.configure("TButton", background=T.BG_HEX, foreground=T.GRAY_LT,
                    bordercolor=T.BORDER, relief="flat", padding=(10, 4))
    style.map(
        "TButton",
        background=[("disabled", T.BG_PANEL), ("pressed", T.BG_HEX_ACTIVE),
                    ("active", T.BG_HEX_HOVER)],
        foreground=[("disabled", T.BORDER), ("active", T.GREEN_GLOW)],
        bordercolor=[("active", T.GREEN_DK)],
    )
    style.configure("Go.TButton", background=T.GREEN_DK, foreground=T.GREEN_GLOW)
    style.map(
        "Go.TButton",
        background=[("disabled", T.BG_PANEL), ("active", T.BG_HEX_ACTIVE)],
        foreground=[("disabled", T.BORDER), ("active", T.GREEN_GLOW)],
    )
    style.configure("Chip.TButton", padding=(6, 2), font=T.FONT_SMALL)

    # Tabs: selected tab is lighter AND green text, so it never rides on hue alone.
    style.configure("TNotebook", background=T.BG, bordercolor=T.BORDER,
                    lightcolor=T.BORDER, darkcolor=T.BORDER, tabmargins=(0, 2, 0, 0))
    style.configure("TNotebook.Tab", background=T.BG_HEX, foreground=T.GRAY,
                    bordercolor=T.BORDER, lightcolor=T.BORDER, darkcolor=T.BORDER,
                    padding=(14, 5), font=T.FONT)
    style.map("TNotebook.Tab",
              background=[("selected", T.BG_HEX_ACTIVE), ("active", T.BG_HEX_HOVER)],
              foreground=[("selected", T.GREEN_GLOW), ("active", T.GRAY_LT)])

    style.configure("TEntry", fieldbackground=T.BG_PANEL, foreground=T.GRAY_LT,
                    insertcolor=T.GREEN, bordercolor=T.BORDER, padding=3)
    # clam draws a light-blue focus ring from lightcolor/darkcolor unless both are set.
    style.configure("TEntry", lightcolor=T.BORDER, darkcolor=T.BORDER)
    style.map("TEntry",
              fieldbackground=[("disabled", T.BG)],
              bordercolor=[("focus", T.GREEN_DK)],
              lightcolor=[("focus", T.GREEN_DK)],
              darkcolor=[("focus", T.GREEN_DK)])

    # clam paints a readonly combobox field light grey unless it is mapped.
    style.configure("TCombobox", fieldbackground=T.BG_PANEL, foreground=T.GRAY_LT,
                    background=T.BG_HEX, arrowcolor=T.GRAY,
                    bordercolor=T.BORDER, padding=3)
    style.map("TCombobox",
              fieldbackground=[("disabled", T.BG), ("readonly", T.BG_PANEL)],
              foreground=[("disabled", T.GRAY), ("readonly", T.GRAY_LT)],
              selectbackground=[("readonly", T.BG_PANEL)],
              selectforeground=[("readonly", T.GREEN_GLOW)],
              background=[("active", T.BG_HEX_HOVER)],
              arrowcolor=[("disabled", T.BORDER), ("active", T.GREEN)],
              bordercolor=[("focus", T.GREEN_DK)])

    style.configure("TSpinbox", fieldbackground=T.BG_PANEL, foreground=T.GRAY_LT,
                    background=T.BG_HEX, arrowcolor=T.GRAY,
                    bordercolor=T.BORDER, insertcolor=T.GREEN)
    style.map("TSpinbox", arrowcolor=[("active", T.GREEN)])

    style.configure("TCheckbutton", background=T.BG, foreground=T.GRAY_LT,
                    indicatorbackground=T.BG_PANEL, indicatorforeground=T.GREEN,
                    focuscolor=T.BG, padding=2)
    style.map(
        "TCheckbutton",
        background=[("active", T.BG)],
        foreground=[("disabled", T.BORDER), ("active", T.GREEN_GLOW)],
        indicatorbackground=[("selected", T.GREEN_DK), ("alternate", T.GREEN_DIM),
                             ("active", T.BG_HEX_HOVER)],
        indicatorforeground=[("selected", T.GREEN_GLOW)],
    )
    style.configure("Panel.TCheckbutton", background=T.BG_PANEL, focuscolor=T.BG_PANEL)
    style.map("Panel.TCheckbutton", background=[("active", T.BG_HEX_HOVER)])
    style.configure("Mono.TCheckbutton", background=T.BG_PANEL, font=Theme.MONO,
                    focuscolor=T.BG_PANEL)
    style.map("Mono.TCheckbutton", background=[("active", T.BG_HEX_HOVER)])

    style.configure("Treeview", background=T.BG_PANEL, fieldbackground=T.BG_PANEL,
                    foreground=T.GRAY_LT, bordercolor=T.BORDER, borderwidth=0,
                    rowheight=21, font=T.FONT)
    style.map("Treeview",
              background=[("selected", T.GREEN_DK)],
              foreground=[("selected", T.GREEN_GLOW)])
    style.configure("Treeview.Heading", background=T.BG_HEX, foreground=T.GRAY,
                    bordercolor=T.BORDER, relief="flat", font=T.FONT_SMALL)
    style.map("Treeview.Heading",
              background=[("active", T.BG_HEX_HOVER)],
              foreground=[("active", T.GREEN)])

    style.configure("TScrollbar", background=T.BG_HEX, troughcolor=T.BG,
                    bordercolor=T.BG, arrowcolor=T.GRAY, relief="flat")
    style.map("TScrollbar",
              background=[("active", T.BG_HEX_HOVER)],
              arrowcolor=[("active", T.GREEN)])

    style.configure("TPanedwindow", background=T.BG)
    style.configure("Sash", background=T.BORDER, sashthickness=6, gripcount=0)

    # clam draws the separator line from lightcolor, which defaults near white.
    style.configure("TSeparator", background=T.BORDER, lightcolor=T.BORDER,
                    darkcolor=T.BORDER)
    style.configure("TProgressbar", background=T.GREEN_DK, troughcolor=T.BG_PANEL,
                    bordercolor=T.BORDER, lightcolor=T.GREEN_DK,
                    darkcolor=T.GREEN_DK)

    # Sliders. clam paints the thumb light grey with a blue-ish bevel unless
    # light/dark colours are pinned too.
    for orient in ("Horizontal", "Vertical"):
        # Thumb is GREEN_DK with a GREEN_DIM edge so it reads against the trough
        # by lightness; disabled drops to the panel greys.
        style.configure(f"{orient}.TScale", background=T.GREEN_DK, troughcolor=T.BG_PANEL,
                        bordercolor=T.GREEN_DIM, lightcolor=T.GREEN_DK,
                        darkcolor=T.GREEN_DK, gripcount=0, sliderlength=14)
        style.map(f"{orient}.TScale",
                  background=[("disabled", T.BG_HEX), ("pressed", T.GREEN_DIM),
                              ("active", T.GREEN_DIM)],
                  lightcolor=[("disabled", T.BG_HEX), ("pressed", T.GREEN_DIM),
                              ("active", T.GREEN_DIM)],
                  darkcolor=[("disabled", T.BG_HEX), ("pressed", T.GREEN_DIM),
                             ("active", T.GREEN_DIM)],
                  bordercolor=[("disabled", T.BORDER), ("active", T.GREEN)])

    style.configure("TRadiobutton", background=T.BG, foreground=T.GRAY_LT,
                    indicatorbackground=T.BG_PANEL, indicatorforeground=T.GREEN,
                    focuscolor=T.BG, padding=2)
    style.map("TRadiobutton",
              background=[("active", T.BG)],
              foreground=[("disabled", T.BORDER), ("active", T.GREEN_GLOW)],
              indicatorbackground=[("selected", T.GREEN_DK), ("active", T.BG_HEX_HOVER)],
              indicatorforeground=[("selected", T.GREEN_GLOW)])

    # Segmented choice: Radiobutton/Checkbutton with style="Toolbutton".
    # Selected is lighter AND green text, so it never rides on hue alone.
    style.configure("Toolbutton", background=T.BG_HEX, foreground=T.GRAY_LT,
                    bordercolor=T.BORDER, lightcolor=T.BG_HEX, darkcolor=T.BG_HEX,
                    relief="flat", padding=(8, 3), anchor="center", focuscolor=T.BG_HEX)
    style.map("Toolbutton",
              background=[("disabled", T.BG_PANEL), ("selected", T.GREEN_DK),
                          ("active", T.BG_HEX_HOVER)],
              foreground=[("disabled", T.BORDER), ("selected", T.GREEN_GLOW),
                          ("active", T.GREEN_GLOW)],
              lightcolor=[("selected", T.GREEN_DK)],
              darkcolor=[("selected", T.GREEN_DK)],
              bordercolor=[("selected", T.GREEN_DIM), ("active", T.GREEN_DK)])
    return style


def dark_titlebar(root: tk.Misc) -> None:
    """Ask Windows 10/11 for a dark title bar. No-op elsewhere or if refused."""
    import sys
    if sys.platform != "win32":
        return
    try:
        import ctypes
        root.update_idletasks()
        hwnd = int(root.wm_frame(), 16)
        on = ctypes.c_int(1)
        for attr in (20, 19):            # DWMWA_USE_IMMERSIVE_DARK_MODE, pre-20H1 id
            if ctypes.windll.dwmapi.DwmSetWindowAttribute(
                    hwnd, attr, ctypes.byref(on), ctypes.sizeof(on)) == 0:
                break
    except Exception:
        pass
