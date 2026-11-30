"""Kamera açısı hesabı: hangi eğim ve irtifada bir insan görüntüde kaç piksel kalır.

Görüntü işleme modeli küçük nesneleri kaçırıyor; bu yüzden asıl soru "insan en az kaç piksel
olmalı ve bu hangi mesafeye kadar sağlanır". Araç iki tablo verir:

1. Lens tablosu: her lens için açısal çözünürlük (piksel/derece) ve insanın en az `--min-piksel`
   kaldığı en uzak eğik mesafe.
2. Eğim tablosu: seçilen lensle, her irtifa ve eğimde görüntünün dikey orta çizgisi boyunca yerde
   görülen şerit ve insanın algılanabildiği bölüm.

Varsayımlar (hepsi komut satırından değiştirilebilir; gerçek kamerayla ölçülmeli):
- Caddx Ant: 1,8 mm lens, 1/3" sensör; görüş açısı köşegen 165° (tek satıcı verisi, doğrulanmadı).
  Geniş açı için eşit uzaklıklı balık gözü modeli kullanılır (açı ile piksel doğru orantılı).
- Görüntü yakalama kartından PAL 720x576 gelir; analog bulanıklık hesaba katılmaz (iyimser).
- İnsanın görülen kısa boyutu 0,5 m (yukarıdan omuz genişliği).
- Eğim: optik eksenin ufkun ne kadar altında olduğu (90° = tam aşağı).

    .venv\\Scripts\\python.exe tools\\kamera_acisi.py
    .venv\\Scripts\\python.exe tools\\kamera_acisi.py --gorus-acisi 150 --min-piksel 12
"""

from __future__ import annotations

import argparse
import math
import sys
from collections.abc import Sequence
from dataclasses import dataclass

SENSOR_DIAGONAL_MM = 6.0  # 1/3" sensör (4,8 x 3,6 mm)
DEFAULT_LENSES_MM = (2.1, 2.5, 2.8, 3.6)  # karşılaştırma için düz (rectilinear) lensler
GRID_DEG = 0.1
MAX_LISTED_M = 999.0


@dataclass(frozen=True)
class Camera:
    """Görüntü boyutu ve lens modeli. `focal_px`: merkezde radyan başına piksel."""

    name: str
    width_px: int
    height_px: int
    focal_px: float
    fisheye: bool

    @classmethod
    def from_diagonal_fov(cls, name: str, fov_deg: float, width: int, height: int) -> Camera:
        """Köşegen görüş açısından eşit uzaklıklı balık gözü kamera."""
        half_diagonal_px = math.hypot(width, height) / 2
        return cls(name, width, height, half_diagonal_px / math.radians(fov_deg / 2), True)

    @classmethod
    def from_focal_mm(cls, name: str, focal_mm: float, width: int, height: int) -> Camera:
        """Düz lens: odak uzaklığı ve 1/3" sensörden."""
        pixel_mm = SENSOR_DIAGONAL_MM / math.hypot(width, height)
        return cls(name, width, height, focal_mm / pixel_mm, False)

    def off_axis_deg(self, offset_px: float) -> float:
        """Merkezden `offset_px` uzaklıktaki pikselin eksenle yaptığı açı."""
        ratio = offset_px / self.focal_px
        return math.degrees(ratio if self.fisheye else math.atan(ratio))

    def pixels_per_rad(self, off_axis_deg: float) -> float:
        """Eksenden `off_axis_deg` açıda, radyal yönde radyan başına piksel."""
        if self.fisheye:
            return self.focal_px
        return self.focal_px / math.cos(math.radians(off_axis_deg)) ** 2

    @property
    def half_fov_deg(self) -> tuple[float, float]:
        """(yatay, dikey) yarım görüş açısı."""
        return self.off_axis_deg(self.width_px / 2), self.off_axis_deg(self.height_px / 2)

    def max_range_m(self, target_m: float, min_px: float) -> float:
        """Görüntü merkezinde hedefin `min_px` kaldığı en uzak eğik mesafe."""
        return target_m * self.focal_px / min_px


@dataclass(frozen=True)
class Strip:
    """Görüntünün dikey orta çizgisinin yerde gördüğü şerit (helikopterin önüne doğru metre).

    `near_m`/`far_m`: görülen şeridin uçları (eksi: arkası; `inf`: ufuk).
    `detect_near_m`/`detect_far_m`: insanın en az `min_px` olduğu bölüm (yoksa None).
    """

    near_m: float
    far_m: float
    centre_range_m: float | None
    centre_px: float | None
    detect_near_m: float | None
    detect_far_m: float | None


def strip(
    camera: Camera, altitude_m: float, tilt_deg: float, target_m: float, min_px: float
) -> Strip:
    _, half_v = camera.half_fov_deg
    near_dep, far_dep = tilt_deg + half_v, tilt_deg - half_v

    def ground(depression: float) -> float:
        return altitude_m / math.tan(math.radians(depression))

    near = ground(near_dep) if near_dep < 180 else -math.inf
    far = ground(far_dep) if far_dep > 0 else math.inf
    centre_range = centre_px = None
    if tilt_deg > 0:
        centre_range = altitude_m / math.sin(math.radians(tilt_deg))
        centre_px = target_m / centre_range * camera.pixels_per_rad(0)
    detected: list[float] = []
    steps = int(2 * half_v / GRID_DEG)
    for index in range(steps + 1):
        offset = -half_v + index * GRID_DEG  # artı: eksenin altında
        depression = tilt_deg + offset
        if not 0 < depression < 180:
            continue
        slant = altitude_m / math.sin(math.radians(depression))
        if target_m / slant * camera.pixels_per_rad(abs(offset)) >= min_px:
            detected.append(ground(depression))
    return Strip(
        near,
        far,
        centre_range,
        centre_px,
        min(detected) if detected else None,
        max(detected) if detected else None,
    )


def _metres(value: float | None) -> str:
    if value is None:
        return "-"
    if math.isinf(value) or abs(value) > MAX_LISTED_M:
        return "ufuk" if value > 0 else "arka"
    return f"{value:.1f}"


def lens_table(cameras: Sequence[Camera], target_m: float, thresholds: Sequence[float]) -> str:
    head = " | ".join(f"en uzak (≥{t:g} px) m" for t in thresholds)
    lines = [
        f"| Kamera | Yatay / dikey görüş | Piksel/derece (merkez) | {head} |",
        "| --- | --- | --- | " + " | ".join("---" for _ in thresholds) + " |",
    ]
    for camera in cameras:
        half_h, half_v = camera.half_fov_deg
        ranges = " | ".join(f"{camera.max_range_m(target_m, t):.1f}" for t in thresholds)
        lines.append(
            f"| {camera.name} | {2 * half_h:.0f}° / {2 * half_v:.0f}° | "
            f"{math.radians(1) * camera.focal_px:.1f} | {ranges} |"
        )
    return "\n".join(lines)


def tilt_table(
    camera: Camera,
    altitudes: Sequence[float],
    tilts: Sequence[float],
    target_m: float,
    min_px: float,
) -> str:
    lines = [
        f"Kamera: {camera.name}. Hedef {target_m:g} m, en az {min_px:g} piksel. Mesafeler yerde, "
        "helikopterin önüne doğru (eksi: arkası).",
        "",
        "| İrtifa m | Eğim ° | Görülen şerit m | Merkez: uzaklık m | Merkez: insan px | "
        "Algılanabilir şerit m |",
        "| --- | --- | --- | --- | --- | --- |",
    ]
    for altitude in altitudes:
        for tilt in tilts:
            s = strip(camera, altitude, tilt, target_m, min_px)
            seen = f"{_metres(s.near_m)} … {_metres(s.far_m)}"
            detect = "yok"
            if s.detect_near_m is not None:
                detect = f"{_metres(s.detect_near_m)} … {_metres(s.detect_far_m)}"
            centre_px = "-" if s.centre_px is None else f"{s.centre_px:.0f}"
            lines.append(
                f"| {altitude:g} | {tilt:g} | {seen} | {_metres(s.centre_range_m)} | "
                f"{centre_px} | {detect} |"
            )
    return "\n".join(lines)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="kamera_acisi", description="Kamera açısı hesabı")
    parser.add_argument("--gorus-acisi", type=float, default=165.0, help="köşegen, derece")
    parser.add_argument("--genislik", type=int, default=720)
    parser.add_argument("--yukseklik", type=int, default=576)
    parser.add_argument("--hedef", type=float, default=0.5, help="hedefin kısa boyutu, m")
    parser.add_argument("--min-piksel", type=float, default=16.0)
    parser.add_argument("--irtifa", type=float, nargs="+", default=[10.0, 20.0, 30.0])
    parser.add_argument("--egim", type=float, nargs="+", default=[90.0, 75.0, 60.0, 45.0, 30.0])
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    args = build_parser().parse_args(argv)
    if not (0 < args.gorus_acisi < 360 and args.hedef > 0 and args.min_piksel > 0):
        print("Geçersiz değer: görüş açısı 0-360, hedef ve piksel sıfırdan büyük", file=sys.stderr)
        return 2
    size = (args.genislik, args.yukseklik)
    ant = Camera.from_diagonal_fov(
        f"Caddx Ant ({args.gorus_acisi:g}°, balık gözü)", args.gorus_acisi, *size
    )
    others = [Camera.from_focal_mm(f"{mm:g} mm düz lens", mm, *size) for mm in DEFAULT_LENSES_MM]
    print("## Lensler\n")
    print(lens_table([ant, *others], args.hedef, (10, args.min_piksel)))
    print("\n## Eğim ve irtifa\n")
    print(tilt_table(ant, args.irtifa, args.egim, args.hedef, args.min_piksel))
    return 0


if __name__ == "__main__":
    sys.exit(main())
