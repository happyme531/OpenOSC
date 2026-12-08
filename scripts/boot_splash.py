"""Compose and pack the boot screens. Only the application reads boot_credits.json."""
from functools import lru_cache
import json
from pathlib import Path
import struct
import unicodedata
import zlib

WIDTH, HEIGHT = 320, 240
ART_ROWS, LOGO_ROWS = 87, 63
COLUMNS, ROWS = 2, 8
GROUP_X, COLUMN_WIDTH, PITCH = (12, 168), 70, 17
CREDIT_BASELINE = 12
BACKGROUND, INK = 0x0A1929, 0xEAF3FC
PANELS, DIVIDERS = (0x10263A, 0x14263D), (0x2B495C, 0x344B69)


def rgb565(color):
    return (color & 0xf80000) >> 8 | (color & 0xfc00) >> 5 | (color & 0xf8) >> 3


def load_credits(path):
    data = json.loads(path.read_text(encoding="utf-8"))
    keys = ("contributors", "donors")
    if not isinstance(data, dict) or set(data) != set(keys):
        raise ValueError(f"{path.name}: expected contributors and donors arrays")
    groups = []
    for key in keys:
        names = data[key]
        if not isinstance(names, list) or len(names) > COLUMNS * ROWS:
            raise ValueError(f"{key}: expected an array of up to {COLUMNS * ROWS} names")
        if any(not isinstance(name, str) or not name.strip() or any(ord(c) < 32 for c in name) for name in names):
            raise ValueError(f"{key}: expected nonempty names on one line")
        groups.append(tuple(unicodedata.normalize("NFC", name.strip()) for name in names))
    return tuple(groups)


@lru_cache(maxsize=None)
def blend(background, ink, alpha):
    color = 0
    for shift, mask in ((11, 31), (5, 63), (0, 31)):
        a, b = background >> shift & mask, ink >> shift & mask
        color |= ((a * (3 - alpha) + b * alpha + 1) // 3) << shift
    return color


class Frame:
    def __init__(self, artwork):
        self.pixels = [rgb565(BACKGROUND)] * (WIDTH * HEIGHT)
        self.pixels[:len(artwork)] = artwork

    def rect(self, x, y, width, height, color):
        line = [rgb565(color)] * width
        for row in range(y, y + height):
            start = row * WIDTH + x
            self.pixels[start:start + width] = line

    def name(self, x, baseline, name, glyphs):
        for char in name:
            if char not in glyphs:
                raise ValueError(f"unsupported character U+{ord(char):04X} in {name!r}")
        advance = lambda text: sum(glyphs[char][0] for char in text)
        limit = (COLUMN_WIDTH - 10) * 4
        if advance(name) > limit:
            width, end = advance("…"), 0
            for char in name:
                width += glyphs[char][0]
                if width > limit:
                    break
                end += 1
            name = name[:end] + "…"
        left = (x + 5) * 4
        ink = rgb565(INK)
        for char in name:
            step, dx, dy, width, height, mask = glyphs[char]
            gx, gy = (left + 2) // 4 + dx, baseline + dy
            for index, alpha in enumerate(bytes.fromhex(mask)):
                if alpha:
                    px = gx + index % width
                    if x + 1 <= px < x + COLUMN_WIDTH - 1:
                        position = (gy + index // width) * WIDTH + px
                        self.pixels[position] = blend(self.pixels[position], ink, alpha)
            left += step


def credit_font(assets):
    return json.loads(zlib.decompress((assets / "plex.font.json.z").read_bytes()))


def compose(assets, credits):
    source = zlib.decompress((assets / "signal.rgb565.z").read_bytes())
    artwork = struct.unpack(f"<{WIDTH * ART_ROWS}H", source)
    if credits is None:
        # The second stage shows just the artwork. Its binary is independent of the credits file.
        return Frame(artwork[:WIDTH * LOGO_ROWS]).pixels
    frame = Frame(artwork)
    glyphs = credit_font(assets) if any(credits) else None
    for x, names, panel, divider in zip(GROUP_X, credits, PANELS, DIVIDERS):
        group_width, group_height = COLUMNS * COLUMN_WIDTH, ROWS * PITCH
        frame.rect(x, ART_ROWS, group_width, group_height, panel)
        frame.rect(x + COLUMN_WIDTH, ART_ROWS, 1, group_height, divider)
        for index, name in enumerate(names):
            row, column = divmod(index, COLUMNS)
            frame.name(x + column * COLUMN_WIDTH, ART_ROWS + CREDIT_BASELINE + row * PITCH,
                       name, glyphs)
    return frame.pixels


def credit_group(background, glyphs, x, names):
    """Bake the changed pixels of each name in the panel's first slot."""
    starts, positions, colors, palette = [0], [], [], {}
    frame = Frame(background)
    origin = ART_ROWS * WIDTH + x
    for name in names:
        frame.name(x, ART_ROWS + CREDIT_BASELINE, name, glyphs)
        for y in range(PITCH):
            row = y * WIDTH
            start = origin + row
            for dx in range(COLUMN_WIDTH):
                color = frame.pixels[start + dx]
                if color != background[start + dx]:
                    positions.append(row + dx)
                    colors.append(palette.setdefault(color, len(palette)))
            frame.pixels[start:start + COLUMN_WIDTH] = background[start:start + COLUMN_WIDTH]
        starts.append(len(positions))
    if len(palette) > 256:
        raise ValueError("boot credits palette exceeds 256 colors")
    return starts, positions, colors, palette, origin


def pack(pixels):
    """Each command covers 1–64 pixels: literals, a repeated palette entry, or the previous scanline."""
    palette = tuple(dict.fromkeys(pixels))
    lookup = {color: index for index, color in enumerate(palette)}
    indices = bytes(lookup[color] for color in pixels)
    commands = bytearray()
    size = len(indices)

    def simple_run(at):
        if at + 2 >= size:
            return False
        if indices[at] == indices[at + 1] == indices[at + 2]:
            return True
        return at >= WIDTH and indices[at:at + 3] == indices[at - WIDTH:at - WIDTH + 3]

    at = 0
    while at < size:
        limit = min(size, at + 64)
        above = at
        while at >= WIDTH and above < limit and indices[above] == indices[above - WIDTH]:
            above += 1
        repeat = at + 1
        while repeat < limit and indices[repeat] == indices[at]:
            repeat += 1
        if above - at >= 3 and above >= repeat:
            commands.append(0x80 | (above - at - 1))
            at = above
        elif repeat - at >= 3:
            commands.extend((0x40 | (repeat - at - 1), indices[at]))
            at = repeat
        else:
            end = at + 1
            while end < limit and not simple_run(end):
                end += 1
            commands.append(end - at - 1)
            commands.extend(indices[at:end])
            at = end
    return palette, commands


def array(name, kind, values, digits):
    rows = []
    for i in range(0, len(values), 24):
        rows.append("    " + ", ".join(f"0x{n:0{digits}x}" for n in values[i:i + 24]) + ",")
    return f"inline constexpr {kind} {name}[] = {{\n" + "\n".join(rows) + "\n};\n"


def generate(root: Path, destination: Path, application: bool):
    config = root / "config"
    assets = config / "boot_splash"
    credits = load_credits(config / "boot_credits.json") if application else None
    parts = ["// Generated by scripts/boot_splash.py.\n#pragma once\nnamespace openosc::boot_splash {\n"]
    background = compose(assets, ((), ()) if application else None)
    palette, commands = pack(background)
    parts.append(array("SplashColors", "uint16_t", palette, 4))
    parts.append(array("SplashPixels", "uint8_t", commands, 2))
    parts.append("inline constexpr Image Splash{SplashColors, SplashPixels, sizeof SplashPixels};\n")
    if application:
        glyphs = credit_font(assets) if any(credits) else None
        groups = []
        for i, (x, names) in enumerate(zip(GROUP_X, credits)):
            if not names:
                groups.append("    {},\n")
                continue
            prefix = f"Credits{i}"
            starts, positions, colors, palette, origin = credit_group(background, glyphs, x, names)
            parts.append(array(prefix + "Starts", "uint16_t", starts, 4))
            parts.append(array(prefix + "Positions", "uint16_t", positions or [0], 4))
            parts.append(array(prefix + "Colors", "uint8_t", colors or [0], 2))
            parts.append(array(prefix + "Palette", "uint16_t", list(palette) or [0], 4))
            groups.append(f"    {{{prefix}Starts, {prefix}Positions, {prefix}Colors, "
                          f"{prefix}Palette, {origin}, {len(names)}}},\n")
        parts.append(f"inline constexpr unsigned CreditSlots = {COLUMNS * ROWS}, CreditColumns = {COLUMNS},\n"
                     f"    CreditColumnWidth = {COLUMN_WIDTH}, CreditRowStride = {PITCH * WIDTH};\n")
        parts.append("inline constexpr CreditGroup Credits[] = {\n")
        parts.extend(groups)
        parts.append("};\n")
    parts.append("}\n")
    output = "".join(parts)
    destination.parent.mkdir(parents=True, exist_ok=True)
    if not destination.exists() or destination.read_text(encoding="utf-8") != output:
        destination.write_text(output, encoding="utf-8")
