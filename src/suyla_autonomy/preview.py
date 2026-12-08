"""Uçmadan önizleme: `python -m suyla_autonomy.preview gorevler/ornek-alan.yaml`.

Görev dosyasından rotayı üretir, uçuş sınırlarıyla denetler ve üstten görünüşü SVG resmi olarak
yazar (tarayıcıda açılır). Araca bağlanmaz. Haritadan çizilen alanda kalkış noktası
`--kalkis enlem,boylam` ile verilir (Mission Planner'da "Home Location").

Çıkış kodları: 0 rota uygun, 2 dosya/ayar hatası ya da rota uçuş sınırlarına uymuyor (sınır
sorununda resim yine yazılır).
"""

from __future__ import annotations

import argparse
import io
import logging
import math
import sys
from collections.abc import Sequence
from pathlib import Path
from xml.sax.saxutils import escape

from suyla_autonomy.config import ConfigError, MissionConfig, load_config
from suyla_autonomy.mission import check_plan, fence_radius_limit
from suyla_autonomy.planner import ScanPlan, plan_scan
from suyla_autonomy.safety import load_expected_params
from suyla_autonomy.scan_file import LatLon, Point, ScanArea, ScanFileError, load_scan

logger = logging.getLogger("suyla_autonomy.preview")

# Süre tahmini: yol / hız + sabit pay. Pay (kalkış, iniş, hızlanma) Aşama 4 ve gösteri rotasının
# simülatör koşularında 40-49 sn çıktı; noktalarda bekleme yoktur. Gerçek helikopter için değil.
OVERHEAD_S = 45.0
DEFAULT_CONFIG = Path("config.yaml")
DEFAULT_OUTPUT_DIR = Path("logs")

PIXELS = 900  # kare çizim alanı
HEADER_PIXELS = 130
MARGIN_M = 8.0
GRID_M = 10.0


def estimate_duration_s(plan: ScanPlan, mission: MissionConfig) -> float:
    return plan.length_m / mission.scan_speed_m_s + OVERHEAD_S


def summary_lines(plan: ScanPlan, area: ScanArea, mission: MissionConfig) -> list[str]:
    minutes, seconds = divmod(round(estimate_duration_s(plan, mission)), 60)
    lap = "çevre turu var" if plan.perimeter_lap else "çevre turu yok"
    return [
        f"{plan.strip_count} şerit, aralık {plan.spacing_m:.1f} m, "
        f"yön {plan.angle_deg:.0f}°, {lap}",
        f"İrtifa {plan.altitude_m:g} m, hız {mission.scan_speed_m_s:g} m/sn, "
        f"yol {plan.length_m:.0f} m",
        f"Tahmini süre {minutes} dk {seconds} sn (simülatör verisinden; batarya hesaba katılmadı)",
        f"Yeşil alan: çapı {area.view_width_m:g} m görüş VARSAYIMI (kamerayla ölçülmedi)",
    ]


def render_svg(
    area: ScanArea,
    plan: ScanPlan,
    lines: Sequence[str],
    fence_radius_m: float,
    problems: Sequence[str] = (),
) -> str:
    """Üstten görünüş: kuzey yukarıda, kalkış noktası (0, 0)."""
    reach = max(math.hypot(*p) for p in (*area.corners, *plan.points)) + area.view_width_m / 2
    if math.isfinite(fence_radius_m):
        reach = max(reach, fence_radius_m)
    reach += MARGIN_M
    scale = PIXELS / (2 * reach)

    def xy(point: Point) -> str:
        north, east = point
        return f"{(east + reach) * scale:.1f},{HEADER_PIXELS + (reach - north) * scale:.1f}"

    def line(a: Point, b: Point, style: str) -> str:
        (x1, y1), (x2, y2) = xy(a).split(","), xy(b).split(",")
        return f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" {style}/>'

    def circle(centre: Point, radius_px: float, style: str) -> str:
        x, y = xy(centre).split(",")
        return f'<circle cx="{x}" cy="{y}" r="{radius_px:.1f}" {style}/>'

    def text(x: float, y: float, content: str, style: str = "") -> str:
        return f'<text x="{x:.1f}" y="{y:.1f}" {style}>{escape(content)}</text>'

    height = HEADER_PIXELS + PIXELS
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{PIXELS}" height="{height}" '
        f'viewBox="0 0 {PIXELS} {height}" font-family="sans-serif" font-size="15">',
        f'<rect width="{PIXELS}" height="{height}" fill="white"/>',
    ]
    steps = int(reach // GRID_M)
    for i in range(-steps, steps + 1):
        offset = i * GRID_M
        style = 'stroke="#e4e4e4" stroke-width="1"'
        parts.append(line((offset, -reach), (offset, reach), style))
        parts.append(line((-reach, offset), (reach, offset), style))
    # Görülen yer: yol boyunca görüş çapında, uçları yuvarlak kalın çizgi (planlayıcının modeli).
    path = " ".join(xy(p) for p in plan.points)
    parts.append(
        f'<polyline points="{path}" fill="none" stroke="#7fcf8a" stroke-opacity="0.45" '
        f'stroke-width="{area.view_width_m * scale:.1f}" stroke-linecap="round" '
        'stroke-linejoin="round"/>'
    )
    corners = " ".join(xy(c) for c in area.corners)
    parts.append(f'<polygon points="{corners}" fill="none" stroke="#1d6f2b" stroke-width="2.5"/>')
    if math.isfinite(fence_radius_m):
        parts.append(
            circle(
                (0, 0),
                fence_radius_m * scale,
                'fill="none" stroke="#d58a00" stroke-width="2" stroke-dasharray="10 6"',
            )
        )
    home: Point = (0.0, 0.0)
    transit = 'stroke="#888888" stroke-width="2" stroke-dasharray="6 5"'
    parts.append(line(home, plan.points[0], transit))
    parts.append(line(plan.points[-1], home, transit))
    parts.append(f'<polyline points="{path}" fill="none" stroke="#c0262c" stroke-width="2.5"/>')
    for number, point in enumerate(plan.points, start=1):
        parts.append(circle(point, 4, 'fill="#c0262c"'))
        # Aynı yere dönen noktanın numarası üst üste yazılmaz.
        if all(math.dist(point, earlier) > 1.0 for earlier in plan.points[: number - 1]):
            x, y = (float(v) for v in xy(point).split(","))
            parts.append(text(x + 6, y - 6, str(number), 'fill="#7a1417" font-size="13"'))
    parts.append(circle(home, 7, 'fill="#1457c0"'))
    x, y = (float(v) for v in xy(home).split(","))
    parts.append(text(x + 11, y + 5, "kalkış", 'fill="#1457c0"'))
    for number, content in enumerate(lines):
        parts.append(text(14, 22 + 20 * number, content))
    footer = "UYGUN DEĞİL: " + "; ".join(problems) if problems else "Uçuş sınırı denetimi: uygun"
    colour = "#c0262c" if problems else "#1d6f2b"
    parts.append(text(14, 22 + 20 * len(lines), footer, f'fill="{colour}" font-weight="bold"'))
    parts.append(
        text(
            14,
            height - 14,
            f"Kuzey yukarıda; kare {GRID_M:g} m. Kesikli turuncu: uçuş sınırı. "
            "Kesikli gri: gidiş ve eve dönüş. Kırmızı: tarama yolu.",
        )
    )
    parts.append("</svg>")
    return "\n".join(parts) + "\n"


def _latlon(text: str) -> LatLon:
    try:
        lat, lon = (float(part) for part in text.split(","))
    except ValueError:
        raise argparse.ArgumentTypeError(f"biçim enlem,boylam olmalı: {text!r}") from None
    return lat, lon


def main(argv: Sequence[str] | None = None) -> int:
    for stream in (sys.stdout, sys.stderr):
        if isinstance(stream, io.TextIOWrapper):
            stream.reconfigure(encoding="utf-8", errors="replace")
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    parser = argparse.ArgumentParser(prog="suyla_autonomy.preview", description="Tarama önizleme")
    parser.add_argument("gorev", type=Path, help="tarama görev dosyası (YAML)")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG, help="config.yaml yolu")
    parser.add_argument("--cikti", type=Path, help="SVG yolu (varsayılan: logs/<ad>-onizleme.svg)")
    parser.add_argument(
        "--kalkis",
        type=_latlon,
        metavar="ENLEM,BOYLAM",
        help="haritadan çizilen alan için kalkış noktası; yazımı: --kalkis=-35.36,149.16",
    )
    args = parser.parse_args(argv)
    try:
        config = load_config(args.config)
        expected = load_expected_params(Path(config.safety.param_file))
        area = load_scan(args.gorev, args.kalkis)
    except (ConfigError, ScanFileError) as exc:
        logger.error("%s", exc)
        return 2
    plan = plan_scan(area)
    limit = fence_radius_limit(expected)
    problems = check_plan(plan.to_route(args.gorev.stem), config.mission, config.safety, limit)
    lines = summary_lines(plan, area, config.mission)
    fence = expected.get("FENCE_RADIUS", math.inf) if math.isfinite(limit) else math.inf
    output: Path = args.cikti or DEFAULT_OUTPUT_DIR / f"{args.gorev.stem}-onizleme.svg"
    try:
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(render_svg(area, plan, lines, fence, problems), encoding="utf-8")
    except OSError as exc:
        logger.error("Resim yazılamadı: %s (%s)", output, exc)
        return 2
    for content in lines:
        logger.info("%s", content)
    for problem in problems:
        logger.error("%s", problem)
    logger.info("Resim: %s", output.resolve())
    return 2 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
