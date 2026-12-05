#!/usr/bin/env python3
"""Analiza la prueba de escucha MUSHRA simplificada de MT417.
Uso: python analizar_escucha.py resultados_prueba_escucha.csv CLAVE_NO_MOSTRAR_A_OYENTES.csv
Lee los puntajes (0 a 100), los une con la condicion oculta y calcula media, desviacion
e intervalo de confianza del 95 % (t de Student) por condicion y por item.
Marca a los oyentes que puntuaron la referencia oculta por debajo de 90 en algun item.
Con pocos oyentes el intervalo es ancho: informarlo asi."""
import csv, sys, math, collections, statistics as st

T95 = {1:12.706,2:4.303,3:3.182,4:2.776,5:2.571,6:2.447,7:2.365,8:2.306,9:2.262,10:2.228,
       11:2.201,12:2.179,13:2.160,14:2.145,15:2.131,20:2.086,30:2.042}
def t95(df):
    for k in sorted(T95):
        if df <= k: return T95[k]
    return 1.96

def leer(path):
    with open(path, newline="", encoding="utf-8") as f: return list(csv.DictReader(f))

res = [r for r in leer(sys.argv[1]) if r["puntaje_0_a_100"].strip() != ""]
clave = {r["archivo"]: r["condicion_oculta"] for r in leer(sys.argv[2])}
if not res: sys.exit("No hay puntajes llenados todavia.")
datos = collections.defaultdict(list); por_item = collections.defaultdict(list); oyentes = set()
for r in res:
    p = float(r["puntaje_0_a_100"])
    if not 0 <= p <= 100: sys.exit("Puntaje fuera de 0 a 100: %s" % r)
    cond = clave[r["archivo"]]; item = r["archivo"].rsplit("_E", 1)[0]
    datos[cond].append(p); por_item[(item, cond)].append(p); oyentes.add(r["oyente"])

def resumen(v):
    n = len(v); m = st.mean(v); s = st.stdev(v) if n > 1 else float("nan")
    ic = t95(n-1) * s / math.sqrt(n) if n > 1 else float("nan")
    return n, m, s, ic

print("Oyentes con datos:", len(oyentes))
print("\nPor condicion (todas las muestras):")
for c in ["referencia_oculta", "codec_128k", "codec_64k", "ancla_3k5"]:
    if c in datos:
        n, m, s, ic = resumen(datos[c]); print("  %-18s n=%2d media=%5.1f desv=%5.1f IC95=+-%5.1f" % (c, n, m, s, ic))
print("\nPor item y condicion:")
for (item, c) in sorted(por_item):
    n, m, s, ic = resumen(por_item[(item, c)]); print("  %-13s %-18s n=%2d media=%5.1f IC95=+-%5.1f" % (item, c, n, m, ic))
print("\nControl de oyentes (referencia oculta debe quedar sobre 90):")
bajos = collections.defaultdict(list)
for r in res:
    if clave[r["archivo"]] == "referencia_oculta" and float(r["puntaje_0_a_100"]) < 90:
        bajos[r["oyente"]].append(r["archivo"])
print("  ninguno" if not bajos else "\n".join("  %s: %s" % (o, ", ".join(a)) for o, a in sorted(bajos.items())))
