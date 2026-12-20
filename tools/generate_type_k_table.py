# SPDX-License-Identifier: MPL-2.0
"""Generate the Type K reference table from NIST Monograph 175, Table 7.3.1.

Burns, Scroger, Strouse, Croarkin, and Guthrie (1993), NIST Monograph 175,
https://doi.org/10.6028/NIST.MONO.175, printed page 157.
Republished courtesy of the National Institute of Standards and Technology.
"""

import argparse
from decimal import Decimal, ROUND_HALF_UP, localcontext
from pathlib import Path
import re


SOURCE = Path(__file__).resolve().parents[1] / "src/type_k.cpp"
TEMPERATURES = (*range(-270, 1371, 5), 1372)
OFFSET_UV = 6500

# Coefficients in ascending degree order. The equations give microvolts
# relative to a 0 °C reference junction.
NONPOSITIVE = tuple(map(Decimal, (
    "0", "3.9450128025e1", "2.3622373598e-2", "-3.2858906784e-4",
    "-4.9904828777e-6", "-6.7509059173e-8", "-5.7410327428e-10",
    "-3.1088872894e-12", "-1.0451609365e-14", "-1.9889266878e-17", "-1.6322697486e-20",
)))
POSITIVE = tuple(map(Decimal, (
    "-1.7600413686e1", "3.8921204975e1", "1.8558770032e-2", "-9.9457592874e-5",
    "3.1840945719e-7", "-5.6072844889e-10", "5.6075059059e-13", "-3.2020720003e-16",
    "9.7151147152e-20", "-1.2104721275e-23",
)))


def emf_uv(degrees_c):
    emf = Decimal(0)
    for coefficient in reversed(NONPOSITIVE if degrees_c <= 0 else POSITIVE):
        emf = emf * degrees_c + coefficient
    if degrees_c > 0:
        distance = degrees_c - Decimal("126.9686")
        emf += Decimal("1.185976e2") * (Decimal("-1.183432e-4") * distance ** 2).exp()
    return emf


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--write", action="store_true", help="replace the table in src/type_k.cpp")
    args = parser.parse_args()

    with localcontext() as context:
        context.prec = 50
        generated = [int(emf_uv(t).to_integral_value(rounding=ROUND_HALF_UP)) + OFFSET_UV
                     for t in TEMPERATURES]

    source = SOURCE.read_text(encoding="utf-8")
    table = re.search(r"constexpr uint16_t Reference\[\] = \{\n([\d,\s]+?)\n\};", source)
    if table is None:
        parser.exit(1, f"Could not find the Type K reference table in {SOURCE}\n")
    current = [int(value) for value in table[1].split(",") if value.strip()]

    if current == generated:
        print(f"All {len(generated)} Type K entries match Monograph 175 exactly after rounding to microvolts.")
    else:
        if len(current) != len(generated):
            print(f"Table length: current {len(current)}, generated {len(generated)}.")
        for t, old, new in zip(TEMPERATURES, current, generated):
            if old != new:
                print(f"{t} °C: current {old - OFFSET_UV} µV, generated {new - OFFSET_UV} µV.")
        if not args.write:
            return 1

    if args.write:
        rows = ["    " + ", ".join(map(str, generated[i:i + 12])) + "," for i in range(0, len(generated), 12)]
        updated = source[:table.start(1)] + "\n".join(rows) + source[table.end(1):]
        if updated != source:
            SOURCE.write_text(updated, encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
