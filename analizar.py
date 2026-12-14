"""Resume la comparación por ensayo. Python 3, sin bibliotecas adicionales."""

import argparse
import csv
import math
from collections import Counter
from pathlib import Path


FIELDS = ("R_trasera_g", "R_delantera_g", "fijo", "difuso")


def percentage(value, total):
    return 100 * value / total if total else None


def display(value):
    return "sin estimar" if value is None else f"{value:.1f} %"


def run(path):
    outcomes = {name: Counter() for name in ("fijo", "difuso")}
    errors, used, pending = [], 0, 0
    with path.open(encoding="utf-8-sig", newline="") as stream:
        sample = stream.readline()
        stream.seek(0)
        rows = csv.DictReader(stream, delimiter=";" if ";" in sample else ",")
        if not set(FIELDS).issubset(rows.fieldnames or []):
            raise SystemExit("Usa el encabezado de plan_ensayos.csv.")
        for line, row in enumerate(rows, start=2):
            values = [(row.get(key) or "").strip() for key in FIELDS]
            if not any(values):
                pending += 1
                continue
            try:
                rear, front = (float(v.replace(",", ".")) for v in values[:2])
                fixed, fuzzy = (int(v) for v in values[2:])
                if (not math.isfinite(rear + front) or rear < 0 or front < 0
                        or rear + front == 0 or {fixed, fuzzy} - {0, 1}):
                    raise ValueError
            except ValueError:
                errors.append(line)
                continue
            label = rear / (rear + front) <= 0.15
            for name, prediction in (("fijo", fixed), ("difuso", fuzzy)):
                outcomes[name][(label, bool(prediction))] += 1
            used += 1
    print(f"Ensayos analizados: {used} | Sin datos: {pending} | Filas inválidas: {len(errors)}")
    if errors:
        print("Revisa las líneas:", ", ".join(map(str, errors)))
    for name, matrix in outcomes.items():
        tp, fp = matrix[True, True], matrix[False, True]
        tn, fn = matrix[False, False], matrix[True, False]
        sen = percentage(tp, tp + fn)
        spe = percentage(tn, tn + fp)
        bal = (sen + spe) / 2 if sen is not None and spe is not None else None
        print(f"\n{name.upper()}  VP={tp}  FP={fp}  VN={tn}  FN={fn}")
        print("Sensibilidad:", display(sen))
        print("Tasa de falsas alarmas:", display(percentage(fp, fp + tn)))
        print("Exactitud balanceada:", display(bal))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    run(parser.parse_args().csv)
